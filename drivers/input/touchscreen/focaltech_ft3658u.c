// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT3658U touchscreen driver
 *
 * Found on the Realme GT Neo 3T (RMX3371, "spartan"). The register layout,
 * report format, power sequence and screen-off gesture setup follow the
 * OPLUS downstream driver (oplus_touchscreen/Focal/ft3658u). The controller
 * runs its firmware from its own flash, so nothing is loaded or flashed here.
 *
 * Screen-off gestures use the OPLUS userspace interface: the gesture mask
 * is written to /proc/touchpanel/double_tap_enable_indep (bit n enables
 * OPLUS gesture n), and gestures are reported as KEY_WAKEUP for double tap
 * or KEY_GESTURE_START + n otherwise. Game mode is
 * /proc/touchpanel/game_switch_enable. The panel driver reports screen
 * state through ft3658u_notify_screen_state().
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/ft3658u_notify.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/proc_fs.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#define FT3658U_REG_POINTS		0x01
#define FT3658U_REG_CHIP_ID2		0x9f
#define FT3658U_REG_CHIP_ID		0xa3
#define FT3658U_REG_POWER_MODE		0xa5
#define FT3658U_REG_FW_VER		0xa6
#define FT3658U_REG_GAME_MODE		0xc3
#define FT3658U_REG_GESTURE_EN		0xd0
#define FT3658U_REG_GESTURE_CONFIG1	0xd1
#define FT3658U_REG_GESTURE_CONFIG2	0xd2
#define FT3658U_REG_GESTURE_OUTPUT	0xd3
#define FT3658U_REG_GESTURE_CONFIG4	0xd6

#define FT3658U_CHIP_ID			0x56
#define FT3658U_CHIP_ID2		0x52
#define FT3658U_POWER_MODE_SLEEP	0x03

/* Gesture ID, point count and coordinates; only the ID is used */
#define FT3658U_GESTURE_DATA_LEN	26
#define FT3658U_GESTURE_RETRIES		5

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
#define FT3658U_DOUBLE_TAP_DEBOUNCE_MS	100

/* OPLUS gesture IDs, shared with the userspace touch HAL */
#define KEY_GESTURE_START		246
#define GESTURE_DOUBLE_TAP		1
#define GESTURE_UP_VEE			2
#define GESTURE_DOWN_VEE		3
#define GESTURE_LEFT_VEE		4
#define GESTURE_RIGHT_VEE		5
#define GESTURE_CIRCLE			6
#define GESTURE_DOUBLE_SWIPE		7
#define GESTURE_LEFT_TO_RIGHT		8
#define GESTURE_RIGHT_TO_LEFT		9
#define GESTURE_UP_TO_DOWN		10
#define GESTURE_DOWN_TO_UP		11
#define GESTURE_M			12
#define GESTURE_W			13
#define GESTURE_SINGLE_TAP		16
#define GESTURE_HEART			17
#define GESTURE_MAX_ID			18

/* Controller gesture codes, from register 0xd3 */
static const u8 ft3658u_gesture_map[][2] = {
	{ 0x20, GESTURE_RIGHT_TO_LEFT },
	{ 0x21, GESTURE_LEFT_TO_RIGHT },
	{ 0x22, GESTURE_DOWN_TO_UP },
	{ 0x23, GESTURE_UP_TO_DOWN },
	{ 0x24, GESTURE_DOUBLE_TAP },
	{ 0x25, GESTURE_DOUBLE_SWIPE },
	{ 0x27, GESTURE_SINGLE_TAP },
	{ 0x30, GESTURE_CIRCLE },	/* anticlockwise */
	{ 0x31, GESTURE_W },
	{ 0x32, GESTURE_M },
	{ 0x51, GESTURE_RIGHT_VEE },
	{ 0x52, GESTURE_LEFT_VEE },
	{ 0x53, GESTURE_DOWN_VEE },
	{ 0x54, GESTURE_UP_VEE },
	{ 0x55, GESTURE_HEART },	/* anticlockwise */
	{ 0x57, GESTURE_CIRCLE },	/* clockwise */
	{ 0x59, GESTURE_HEART },	/* clockwise */
};

/* Enable bits in the gesture config registers, as set by the OPLUS driver */
static const struct {
	u8 gesture;
	u8 reg;
	u8 bit;
} ft3658u_gesture_bits[] = {
	{ GESTURE_RIGHT_TO_LEFT, 1, 0 },
	{ GESTURE_LEFT_TO_RIGHT, 1, 1 },
	{ GESTURE_DOWN_TO_UP, 1, 2 },
	{ GESTURE_UP_TO_DOWN, 1, 3 },
	{ GESTURE_DOUBLE_TAP, 1, 4 },
	{ GESTURE_DOUBLE_SWIPE, 1, 5 },
	{ GESTURE_CIRCLE, 2, 0 },
	{ GESTURE_W, 2, 1 },
	{ GESTURE_M, 2, 2 },
	{ GESTURE_RIGHT_VEE, 4, 1 },
	{ GESTURE_LEFT_VEE, 4, 2 },
	{ GESTURE_DOWN_VEE, 4, 3 },
	{ GESTURE_UP_VEE, 4, 4 },
};

enum ft3658u_mode {
	FT3658U_MODE_ACTIVE,
	FT3658U_MODE_SLEEP,
	FT3658U_MODE_GESTURE,
};

struct ft3658u_data {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties props;
	struct gpio_desc *reset_gpio;
	struct regulator *vdd;		/* 3.0 V analog */
	struct regulator *vcc;		/* 1.8 V I/O */
	struct work_struct mode_work;
	struct mutex mode_lock;		/* mode, irq_disabled, game_mode */
	enum ft3658u_mode mode;
	bool screen_notified;		/* the panel driver reports screen state */
	bool screen_on;
	bool pm_slept;			/* put to sleep by system suspend */
	bool irq_disabled;
	bool irq_wake;
	bool game_mode;
	u32 gesture_mask;
	unsigned long last_recovery;
	unsigned long last_double_tap;
	struct proc_dir_entry *proc_dir;
	struct proc_dir_entry *proc_gesture;
	struct proc_dir_entry *proc_game;
	u8 buf[FT3658U_BUF_LEN];
};

static struct ft3658u_data *ft3658u_instance;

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

static int ft3658u_write(struct ft3658u_data *ts, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(ts->client, reg, val);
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

static void ft3658u_set_irq(struct ft3658u_data *ts, bool enable)
{
	if (enable && ts->irq_disabled) {
		enable_irq(ts->client->irq);
		ts->irq_disabled = false;
	} else if (!enable && !ts->irq_disabled) {
		disable_irq(ts->client->irq);
		ts->irq_disabled = true;
	}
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

static int ft3658u_enter_gesture_mode(struct ft3658u_data *ts)
{
	u8 config[5] = { 0, 0x50, 0xf8, 0, 0xc1 };
	int i, ret = 0;

	for (i = 0; i < ARRAY_SIZE(ft3658u_gesture_bits); i++) {
		u8 *cfg = &config[ft3658u_gesture_bits[i].reg];
		u8 bit = BIT(ft3658u_gesture_bits[i].bit);

		if (ts->gesture_mask & BIT(ft3658u_gesture_bits[i].gesture))
			*cfg |= bit;
		else
			*cfg &= ~bit;
	}

	for (i = 0; i < FT3658U_GESTURE_RETRIES; i++) {
		ft3658u_write(ts, FT3658U_REG_GESTURE_CONFIG1, config[1]);
		ft3658u_write(ts, FT3658U_REG_GESTURE_CONFIG2, config[2]);
		ft3658u_write(ts, FT3658U_REG_GESTURE_CONFIG4, config[4]);
		ft3658u_write(ts, FT3658U_REG_GESTURE_EN, 1);
		usleep_range(1000, 2000);

		ret = i2c_smbus_read_byte_data(ts->client, FT3658U_REG_GESTURE_EN);
		if (ret == 1)
			return 0;
	}

	return ret < 0 ? ret : -EIO;
}

static void ft3658u_apply_game_mode(struct ft3658u_data *ts)
{
	int ret;

	ret = ft3658u_write(ts, FT3658U_REG_GAME_MODE, ts->game_mode);
	if (ret)
		dev_warn(&ts->client->dev, "failed to set game mode: %d\n", ret);
}

/* Moves the controller to the mode the screen state asks for */
static void ft3658u_mode_work(struct work_struct *work)
{
	struct ft3658u_data *ts = container_of(work, struct ft3658u_data,
					       mode_work);
	struct device *dev = &ts->client->dev;
	bool on = !READ_ONCE(ts->screen_notified) || READ_ONCE(ts->screen_on);
	int ret;

	mutex_lock(&ts->mode_lock);

	if (on) {
		if (ts->mode != FT3658U_MODE_ACTIVE) {
			ft3658u_set_irq(ts, false);
			/* Sleep and gesture mode are only left through a reset */
			ft3658u_hw_reset(ts);
			WRITE_ONCE(ts->mode, FT3658U_MODE_ACTIVE);
			if (ts->game_mode)
				ft3658u_apply_game_mode(ts);
		}
		ft3658u_set_irq(ts, true);
		goto out;
	}

	ft3658u_set_irq(ts, false);
	ft3658u_release_all(ts);

	if (ts->gesture_mask) {
		if (ts->mode == FT3658U_MODE_SLEEP)
			ft3658u_hw_reset(ts);

		ret = ft3658u_enter_gesture_mode(ts);
		if (ret) {
			dev_warn(dev, "failed to enter gesture mode: %d\n", ret);
		} else {
			if (ts->mode != FT3658U_MODE_GESTURE)
				dev_dbg(dev, "gesture mode, mask %#x\n",
					ts->gesture_mask);
			WRITE_ONCE(ts->mode, FT3658U_MODE_GESTURE);
			ft3658u_set_irq(ts, true);
			goto out;
		}
	}

	if (ts->mode != FT3658U_MODE_SLEEP) {
		ret = ft3658u_write(ts, FT3658U_REG_POWER_MODE,
				    FT3658U_POWER_MODE_SLEEP);
		if (ret)
			dev_warn(dev, "failed to enter sleep mode: %d\n", ret);
		WRITE_ONCE(ts->mode, FT3658U_MODE_SLEEP);
	}

out:
	mutex_unlock(&ts->mode_lock);
}

void ft3658u_notify_screen_state(bool on)
{
	struct ft3658u_data *ts = READ_ONCE(ft3658u_instance);

	if (!ts)
		return;

	WRITE_ONCE(ts->screen_on, on);
	WRITE_ONCE(ts->screen_notified, true);
	schedule_work(&ts->mode_work);
}
EXPORT_SYMBOL_GPL(ft3658u_notify_screen_state);

static void ft3658u_handle_gesture(struct ft3658u_data *ts)
{
	u8 data[FT3658U_GESTURE_DATA_LEN];
	unsigned int gesture = 0, key;
	int i, ret;

	ret = i2c_smbus_read_byte_data(ts->client, FT3658U_REG_GESTURE_EN);
	if (ret != 1)
		return;

	ret = ft3658u_read(ts, FT3658U_REG_GESTURE_OUTPUT, data, sizeof(data));
	if (ret) {
		dev_err_ratelimited(&ts->client->dev,
				    "failed to read gesture data: %d\n", ret);
		return;
	}

	for (i = 0; i < ARRAY_SIZE(ft3658u_gesture_map); i++) {
		if (ft3658u_gesture_map[i][0] == data[0]) {
			gesture = ft3658u_gesture_map[i][1];
			break;
		}
	}

	if (!gesture || !(READ_ONCE(ts->gesture_mask) & BIT(gesture))) {
		dev_dbg(&ts->client->dev, "ignoring gesture %#x\n", data[0]);
		return;
	}

	if (gesture == GESTURE_DOUBLE_TAP) {
		if (time_before(jiffies, ts->last_double_tap +
				msecs_to_jiffies(FT3658U_DOUBLE_TAP_DEBOUNCE_MS)))
			return;
		ts->last_double_tap = jiffies;
		key = KEY_WAKEUP;
	} else {
		key = KEY_GESTURE_START + gesture;
	}

	pm_wakeup_event(&ts->client->dev, 1000);
	input_report_key(ts->input, key, 1);
	input_sync(ts->input);
	input_report_key(ts->input, key, 0);
	input_sync(ts->input);
}

static irqreturn_t ft3658u_irq(int irq, void *dev_id)
{
	struct ft3658u_data *ts = dev_id;
	struct input_dev *input = ts->input;
	u8 *buf = ts->buf;
	int i, ret;

	if (READ_ONCE(ts->mode) == FT3658U_MODE_GESTURE) {
		ft3658u_handle_gesture(ts);
		return IRQ_HANDLED;
	}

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

static int ft3658u_proc_parse(const char __user *ubuf, size_t count, u32 *val)
{
	char kbuf[16];

	if (count == 0 || count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, ubuf, count))
		return -EFAULT;
	kbuf[count] = '\0';

	return kstrtou32(strim(kbuf), 0, val);
}

static ssize_t ft3658u_proc_gesture_read(struct file *file, char __user *buf,
					 size_t count, loff_t *ppos)
{
	struct ft3658u_data *ts = pde_data(file_inode(file));
	char tmp[16];
	int len;

	len = scnprintf(tmp, sizeof(tmp), "%x\n", READ_ONCE(ts->gesture_mask));
	return simple_read_from_buffer(buf, count, ppos, tmp, len);
}

static ssize_t ft3658u_proc_gesture_write(struct file *file,
					  const char __user *buf,
					  size_t count, loff_t *ppos)
{
	struct ft3658u_data *ts = pde_data(file_inode(file));
	u32 val;
	int ret;

	ret = ft3658u_proc_parse(buf, count, &val);
	if (ret)
		return ret;

	WRITE_ONCE(ts->gesture_mask, val & GENMASK(GESTURE_MAX_ID, 0));
	if (READ_ONCE(ts->screen_notified) && !READ_ONCE(ts->screen_on))
		schedule_work(&ts->mode_work);

	return count;
}

static const struct proc_ops ft3658u_proc_gesture_ops = {
	.proc_read = ft3658u_proc_gesture_read,
	.proc_write = ft3658u_proc_gesture_write,
	.proc_lseek = default_llseek,
};

static ssize_t ft3658u_proc_game_read(struct file *file, char __user *buf,
				      size_t count, loff_t *ppos)
{
	struct ft3658u_data *ts = pde_data(file_inode(file));
	char tmp[4];
	int len;

	len = scnprintf(tmp, sizeof(tmp), "%d\n", READ_ONCE(ts->game_mode));
	return simple_read_from_buffer(buf, count, ppos, tmp, len);
}

static ssize_t ft3658u_proc_game_write(struct file *file,
				       const char __user *buf,
				       size_t count, loff_t *ppos)
{
	struct ft3658u_data *ts = pde_data(file_inode(file));
	u32 val;
	int ret;

	ret = ft3658u_proc_parse(buf, count, &val);
	if (ret)
		return ret;

	mutex_lock(&ts->mode_lock);
	ts->game_mode = val != 0;
	if (ts->mode == FT3658U_MODE_ACTIVE)
		ft3658u_apply_game_mode(ts);
	mutex_unlock(&ts->mode_lock);

	return count;
}

static const struct proc_ops ft3658u_proc_game_ops = {
	.proc_read = ft3658u_proc_game_read,
	.proc_write = ft3658u_proc_game_write,
	.proc_lseek = default_llseek,
};

static void ft3658u_proc_init(struct ft3658u_data *ts)
{
	/*
	 * The fingerprint driver may already own /proc/touchpanel; add the
	 * nodes to it and only create the directory if it is absent.
	 */
	ts->proc_gesture = proc_create_data("touchpanel/double_tap_enable_indep",
					    0666, NULL,
					    &ft3658u_proc_gesture_ops, ts);
	if (ts->proc_gesture) {
		ts->proc_game = proc_create_data("touchpanel/game_switch_enable",
						 0666, NULL,
						 &ft3658u_proc_game_ops, ts);
	} else {
		ts->proc_dir = proc_mkdir("touchpanel", NULL);
		if (!ts->proc_dir)
			goto err;
		ts->proc_gesture = proc_create_data("double_tap_enable_indep",
						    0666, ts->proc_dir,
						    &ft3658u_proc_gesture_ops, ts);
		ts->proc_game = proc_create_data("game_switch_enable",
						 0666, ts->proc_dir,
						 &ft3658u_proc_game_ops, ts);
	}

	if (ts->proc_gesture && ts->proc_game)
		return;
err:
	dev_warn(&ts->client->dev, "failed to create /proc/touchpanel nodes\n");
}

static void ft3658u_teardown(void *data)
{
	struct ft3658u_data *ts = data;

	if (READ_ONCE(ft3658u_instance) == ts)
		WRITE_ONCE(ft3658u_instance, NULL);

	proc_remove(ts->proc_game);
	proc_remove(ts->proc_gesture);
	proc_remove(ts->proc_dir);

	cancel_work_sync(&ts->mode_work);
}

static int ft3658u_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ft3658u_data *ts;
	struct input_dev *input;
	int id, id2, fw_ver;
	int i, ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C |
						      I2C_FUNC_SMBUS_BYTE_DATA))
		return -ENODEV;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	ts->last_recovery = jiffies -
			    msecs_to_jiffies(FT3658U_RECOVERY_INTERVAL_MS);
	ts->last_double_tap = jiffies;
	ts->mode = FT3658U_MODE_ACTIVE;
	INIT_WORK(&ts->mode_work, ft3658u_mode_work);
	ret = devm_mutex_init(dev, &ts->mode_lock);
	if (ret)
		return ret;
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

	input_set_capability(input, EV_KEY, KEY_WAKEUP);
	for (i = GESTURE_UP_VEE; i <= GESTURE_MAX_ID; i++)
		input_set_capability(input, EV_KEY, KEY_GESTURE_START + i);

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

	device_init_wakeup(dev, true);
	ft3658u_proc_init(ts);
	WRITE_ONCE(ft3658u_instance, ts);

	/* Runs before the IRQ is freed on unbind */
	return devm_add_action_or_reset(dev, ft3658u_teardown, ts);
}

static void ft3658u_remove(struct i2c_client *client)
{
	device_init_wakeup(&client->dev, false);
}

static int ft3658u_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct ft3658u_data *ts = i2c_get_clientdata(client);
	int ret;

	flush_work(&ts->mode_work);

	mutex_lock(&ts->mode_lock);

	switch (ts->mode) {
	case FT3658U_MODE_GESTURE:
		if (device_may_wakeup(dev) && !enable_irq_wake(client->irq))
			ts->irq_wake = true;
		break;
	case FT3658U_MODE_ACTIVE:
		/* No screen-off from the panel driver: sleep here */
		ft3658u_set_irq(ts, false);
		ft3658u_release_all(ts);
		ret = ft3658u_write(ts, FT3658U_REG_POWER_MODE,
				    FT3658U_POWER_MODE_SLEEP);
		if (ret)
			dev_warn(dev, "failed to enter sleep mode: %d\n", ret);
		WRITE_ONCE(ts->mode, FT3658U_MODE_SLEEP);
		ts->pm_slept = true;
		break;
	case FT3658U_MODE_SLEEP:
		break;
	}

	mutex_unlock(&ts->mode_lock);

	return 0;
}

static int ft3658u_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct ft3658u_data *ts = i2c_get_clientdata(client);

	mutex_lock(&ts->mode_lock);

	if (ts->irq_wake) {
		disable_irq_wake(client->irq);
		ts->irq_wake = false;
	}

	/* The 200 ms reset settle time is kept off the resume path */
	if (ts->pm_slept) {
		ts->pm_slept = false;
		schedule_work(&ts->mode_work);
	}

	mutex_unlock(&ts->mode_lock);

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
	.remove = ft3658u_remove,
	.id_table = ft3658u_id,
};
module_i2c_driver(ft3658u_driver);

MODULE_DESCRIPTION("FocalTech FT3658U touchscreen driver");
MODULE_LICENSE("GPL");
