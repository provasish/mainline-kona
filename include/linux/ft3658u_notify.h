/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_FT3658U_NOTIFY_H
#define _LINUX_FT3658U_NOTIFY_H

#include <linux/types.h>

#if IS_REACHABLE(CONFIG_TOUCHSCREEN_FOCALTECH_FT3658U)
void ft3658u_notify_screen_state(bool on);
#else
static inline void ft3658u_notify_screen_state(bool on) {}
#endif

#endif /* _LINUX_FT3658U_NOTIFY_H */
