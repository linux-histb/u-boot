// SPDX-License-Identifier: GPL-2.0+
#include <dm.h>
#include <init.h>
#include <time.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <div64.h>
#include "gk6323.h"

DECLARE_GLOBAL_DATA_PTR;

u64 gk6323_counter(void)
{
	u32 lo, hi;

	asm volatile("isb; mrrc p15, 0, %0, %1, c14" : "=r" (lo), "=r" (hi));
	return ((u64)hi << 32) | lo;
}

int timer_init(void)
{
	u64 start;
	u32 down;
	int i;

	gd->arch.timer_rate_hz = COUNTER_HZ;
	if (!of_machine_is_compatible("goke,gk6323v100c"))
		return 0;

	/* Use the full SP804 clock, including after a prescaled loader. */
	writel(0, TIMER_CTRL);
	writel(~0U, TIMER_LOAD);
	writel(BIT(7) | BIT(6) | BIT(1), TIMER_CTRL);
	asm volatile("mcr p15, 0, %0, c14, c0, 0; isb" : : "r" (COUNTER_HZ));

	/* CNTFRQ describes the clock but does not start the counter. */
	down = readl(TIMER_VALUE);
	start = gk6323_counter();
	for (i = 0; i < 1024; i++) {
		if (gk6323_counter() != start)
			return 0;
	}

	if (down == readl(TIMER_VALUE))
		return -EIO;

	gd->arch.lastinc = 1;
	return 0;
}

u64 get_ticks(void)
{
	u32 count;

	if (!gd->arch.lastinc)
		return gk6323_counter();
	count = ~readl(TIMER_VALUE);
	if (count < gd->arch.tbl)
		gd->arch.tbu++;
	gd->arch.tbl = count;

	return ((u64)gd->arch.tbu << 32) | count;
}

ulong get_tbclk(void)
{
	return COUNTER_HZ;
}

ulong timer_get_boot_us(void)
{
	return lldiv(get_ticks(), COUNTER_HZ / 1000000);
}
