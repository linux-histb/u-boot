/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef CM311_H
#define CM311_H

#include <linux/types.h>

#define COUNTER_HZ	24000000
#define TIMER_LOAD	0xf8002000
#define TIMER_VALUE	(TIMER_LOAD + 4)
#define TIMER_CTRL	(TIMER_LOAD + 8)

u64 cm311_counter(void);

#endif
