// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT3658U touchscreen driver
 *
 * Found on the Realme GT Neo 3T (RMX3371, "spartan"). The register layout,
 * report format and power sequence follow the OPLUS downstream driver
 * (oplus_touchscreen/Focal/ft3658u). The controller runs its firmware from
 * its own flash, so nothing is loaded or flashed here.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define FT3658U_REG_POINTS		0x01
#define FT3658U_REG_CHIP_ID2		0x9f
#define FT3658U_REG_CHIP_ID		0xa3
#define FT3658U_REG_POWER_MODE		0xa5
#define FT3658U_REG_FW_VER		0xa6

#define FT3658U_CHIP_ID			0x56
#define FT3658U_CHIP_ID2		0x52
#define FT3658U_POWER_MODE_SLEEP	0x03

#define FT3658U_MAX_POINTS		10
#define FT3658U_POINT_LEN		6
/* Status byte, point count, then 6 bytes per point */
#define FT3658U_BUF_LEN			(2 + FT3658U_MAX_POINTS * FT3658U_POINT_LEN)
/* First read: header, three points and the first byte of the fourth */
#define FT3658U_FIRST_LEN		21

#define FT3658U_EVENT_DOWN		0
#define FT3658U_EVENT_CONTACT		2

/* Positions carry three sub-pixel bits: 8x the 1080x2400 display */
#define FT3658U_MAX_X			(1080 * 8 - 1)
#define FT3658U_MAX_Y			(2400 * 8 - 1)

#define FT3658U_POWERUP_TO_RESET_MS	10
#define FT3658U_RESET_TO_NORMAL_MS	200
#define FT3658U_RECOVERY_INTERVAL_MS	1000

struct ft3658u_data {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties props;
	struct gpio_desc *reset_gpio;
	struct regulator *vdd;		/* 3.0 V analog */
	struct regulator *vcc;		/* 1.8 V I/O */
	struct work_struct resume_work;
	unsigned long last_recovery;
	bool irq_disabled;
	u8 buf[FT3658U_BUF_LEN];
};

static int ft3658u_read(struct ft3658u_data *ts, u8 reg, u8 *buf, u16 len)
{
	struct i2c_msg msgs[] = {
		{
			.addr = ts->client->addr,
			.len = 1,
			.buf = &reg,
		}, {
			.addr = ts->client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret;

	ret = i2c_transfer(ts->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;

	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static void ft3658u_hw_reset(struct ft3658u_data *ts)
{
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(FT3658U_RESET_TO_NORMAL_MS);
}

static int ft3658u_power_on(struct ft3658u_data *ts)
{
	int ret;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);

	ret = regulator_enable(ts->vdd);
	if (ret)
		return ret;

	ret = regulator_enable(ts->vcc);
	if (ret) {
		regulator_disable(ts->vdd);
		return ret;
	}

	msleep(FT3658U_POWERUP_TO_RESET_MS);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(FT3658U_RESET_TO_NORMAL_MS);

	return 0;
}

static void ft3658u_power_off(void *data)
{
	struct ft3658u_data *ts = data;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	regulator_disable(ts->vcc);
	regulator_disable(ts->vdd);
}

static void ft3658u_release_all(struct ft3658u_data *ts)
{
	int i;

	for (i = 0; i < FT3658U_MAX_POINTS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_inactive(ts->input);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void ft3658u_recover(struct ft3658u_data *ts)
{
	if (time_before(jiffies, ts->last_recovery +
			msecs_to_jiffies(FT3658U_RECOVERY_INTERVAL_MS)))
		return;

	ts->last_recovery = jiffies;
	dev_warn(&ts->client->dev, "controller reported an abnormal state, resetting\n");
	ft3658u_release_all(ts);
	ft3658u_hw_reset(ts);
}

static irqreturn_t ft3658u_irq(int irq, void *dev_id)
{
	struct ft3658u_data *ts = dev_id;
	struct input_dev *input = ts->input;
	u8 *buf = ts->buf;
	int i, ret;

	memset(buf, 0xff, sizeof(ts->buf));

	ret = ft3658u_read(ts, FT3658U_REG_POINTS, buf, FT3658U_FIRST_LEN);
	if (ret) {
		dev_err_ratelimited(&ts->client->dev,
				    "failed to read touch data: %d\n", ret);
		return IRQ_HANDLED;
	}

	if (buf[0] == 0xff && buf[2] == 0xff) {
		/* ff 00 ff: idle-to-active transition, no data */
		if (buf[1] == 0xff)
			ft3658u_recover(ts);
		return IRQ_HANDLED;
	}

	if (buf[FT3658U_FIRST_LEN - 1] != 0xff) {
		ret = ft3658u_read(ts, FT3658U_REG_POINTS + FT3658U_FIRST_LEN,
				   buf + FT3658U_FIRST_LEN,
				   FT3658U_BUF_LEN - FT3658U_FIRST_LEN);
		if (ret) {
			dev_err_ratelimited(&ts->client->dev,
					    "failed to read touch data: %d\n", ret);
			return IRQ_HANDLED;
		}
	}

	if (buf[1] > FT3658U_MAX_POINTS) {
		dev_dbg(&ts->client->dev, "invalid point count %u\n", buf[1]);
		return IRQ_HANDLED;
	}

	for (i = 0; i < FT3658U_MAX_POINTS; i++) {
		const u8 *p = &buf[2 + i * FT3658U_POINT_LEN];
		unsigned int id = p[2] >> 4;
		unsigned int event = p[0] >> 6;
		unsigned int x, y;

		if (id >= FT3658U_MAX_POINTS)
			break;

		input_mt_slot(input, id);

		if (event != FT3658U_EVENT_DOWN && event != FT3658U_EVENT_CONTACT) {
			input_mt_report_slot_inactive(input);
			continue;
		}

		x = ((p[0] & 0x0f) << 11) | (p[1] << 3) | ((p[4] >> 5) & 0x07);
		y = ((p[2] & 0x0f) << 11) | (p[3] << 3) | ((p[4] >> 2) & 0x07);

		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(input, &ts->props, x, y, true);
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, p[5]);
	}

	input_mt_sync_frame(input);
	input_sync(input);

	return IRQ_HANDLED;
}

static void ft3658u_resume_work(struct work_struct *work)
{
	struct ft3658u_data *ts = container_of(work, struct ft3658u_data,
					       resume_work);

	/* Sleep mode is only left through a reset */
	ft3658u_hw_reset(ts);

	if (ts->irq_disabled) {
		enable_irq(ts->client->irq);
		ts->irq_disabled = false;
	}
}

static void ft3658u_cancel_work(void *data)
{
	struct ft3658u_data *ts = data;

	cancel_work_sync(&ts->resume_work);
}

static int ft3658u_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ft3658u_data *ts;
	struct input_dev *input;
	int id, id2, fw_ver;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C |
						      I2C_FUNC_SMBUS_BYTE_DATA))
		return -ENODEV;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	ts->last_recovery = jiffies -
			    msecs_to_jiffies(FT3658U_RECOVERY_INTERVAL_MS);
	INIT_WORK(&ts->resume_work, ft3658u_resume_work);
	i2c_set_clientdata(client, ts);

	ts->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(dev, PTR_ERR(ts->vdd), "failed to get vdd\n");

	ts->vcc = devm_regulator_get(dev, "vcc");
	if (IS_ERR(ts->vcc))
		return dev_err_probe(dev, PTR_ERR(ts->vcc), "failed to get vcc\n");

	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "failed to get reset gpio\n");

	ret = ft3658u_power_on(ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = devm_add_action_or_reset(dev, ft3658u_power_off, ts);
	if (ret)
		return ret;

	id = i2c_smbus_read_byte_data(client, FT3658U_REG_CHIP_ID);
	if (id < 0)
		return dev_err_probe(dev, id, "failed to read chip id\n");

	id2 = i2c_smbus_read_byte_data(client, FT3658U_REG_CHIP_ID2);
	if (id2 < 0)
		return dev_err_probe(dev, id2, "failed to read chip id\n");

	fw_ver = i2c_smbus_read_byte_data(client, FT3658U_REG_FW_VER);

	if (id != FT3658U_CHIP_ID || id2 != FT3658U_CHIP_ID2)
		dev_warn(dev, "unexpected chip id %02x%02x, firmware may not be running\n",
			 id, id2);
	else
		dev_info(dev, "FT3658U, firmware version %#x\n",
			 fw_ver < 0 ? 0 : fw_ver);

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = "FocalTech FT3658U Touchscreen";
	input->id.bustype = BUS_I2C;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, FT3658U_MAX_X, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, FT3658U_MAX_Y, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	touchscreen_parse_properties(input, true, &ts->props);

	ret = input_mt_init_slots(input, FT3658U_MAX_POINTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ts->input = input;
	input_set_drvdata(input, ts);

	ret = input_register_device(input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, client->irq, NULL, ft3658u_irq,
					IRQF_ONESHOT, "ft3658u", ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	/* Runs before the IRQ is freed on unbind */
	return devm_add_action_or_reset(dev, ft3658u_cancel_work, ts);
}

static int ft3658u_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct ft3658u_data *ts = i2c_get_clientdata(client);
	int ret;

	cancel_work_sync(&ts->resume_work);

	if (!ts->irq_disabled) {
		disable_irq(client->irq);
		ts->irq_disabled = true;
	}

	ft3658u_release_all(ts);

	ret = i2c_smbus_write_byte_data(client, FT3658U_REG_POWER_MODE,
					FT3658U_POWER_MODE_SLEEP);
	if (ret)
		dev_warn(dev, "failed to enter sleep mode: %d\n", ret);

	return 0;
}

static int ft3658u_resume(struct device *dev)
{
	struct ft3658u_data *ts = i2c_get_clientdata(to_i2c_client(dev));

	/* The 200 ms reset settle time is kept off the resume path */
	schedule_work(&ts->resume_work);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft3658u_pm_ops, ft3658u_suspend, ft3658u_resume);

static const struct of_device_id ft3658u_of_match[] = {
	{ .compatible = "focaltech,ft3658u" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft3658u_of_match);

static const struct i2c_device_id ft3658u_id[] = {
	{ "ft3658u" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ft3658u_id);

static struct i2c_driver ft3658u_driver = {
	.driver = {
		.name = "focaltech_ft3658u",
		.of_match_table = ft3658u_of_match,
		.pm = pm_sleep_ptr(&ft3658u_pm_ops),
	},
	.probe = ft3658u_probe,
	.id_table = ft3658u_id,
};
module_i2c_driver(ft3658u_driver);

MODULE_DESCRIPTION("FocalTech FT3658U touchscreen driver");
MODULE_LICENSE("GPL");
