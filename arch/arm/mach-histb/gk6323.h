/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef GK6323_H
#define GK6323_H

#include <linux/types.h>

#define COUNTER_HZ	24000000
#define TIMER_LOAD	0xf8002000
#define TIMER_VALUE	(TIMER_LOAD + 4)
#define TIMER_CTRL	(TIMER_LOAD + 8)

u64 gk6323_counter(void);

#endif
