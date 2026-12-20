/* SPDX-License-Identifier: GPL-2.0+ */
/* No stack, global data, absolute code pointers or timer until ROM exit. */
#include <config.h>
#include <linux/linkage.h>

#define UART0		0xf8b00000
#define UARTFR		0x18
#define BUSY		0x08
#define SYSCTRL		0xf8000000
#define BOOT_FLAG	0xf8ab01cc

	.syntax unified
	.arm
	.section .vectors, "ax", %progbits

ENTRY(save_boot_params)
	mrs	r7, cpsr
	cpsid	if

	ldr	r8, =UART0

	/* Finish the ROM transmission before switching to our divisors. */
	mov	r1, #0x10000
1:	ldr	r2, [r8, #UARTFR]
	tst	r2, #BUSY
	beq	2f
	subs	r1, r1, #1
	bne	1b
2:	mov	r0, #0
	str	r0, [r8, #0x30]
	mov	r0, #40
	str	r0, [r8, #0x24]
	mov	r0, #44
	str	r0, [r8, #0x28]
	mov	r0, #0x70
	str	r0, [r8, #0x2c]
	movw	r0, #0x301
	str	r0, [r8, #0x30]
	dsb	sy

	/* Tell the ROM where this copy of the vectors is running. */
	adr	r6, save_boot_params
	ldr	r3, .Lstart_offset
	add	r6, r6, r3
	mrc	p15, 0, r10, c1, c0, 0

	ldr	r3, =SYSCTRL
	/* Keep the ROM mailbox check bounded even if it is read-only. */
	mov	r0, #1
3:	str	r0, [r3, #0x84]
	ldr	r1, [r3, #0x84]
	cmp	r1, r0
	beq	4f
	add	r0, r0, #1
	cmp	r0, #256
	blo	3b
4:	str	r6, [r3, #0xb8]
	dsb	sy

	/* AArch32 Hyp is a different handoff. Never enter Monitor there. */
	and	r0, r7, #0x1f
	cmp	r0, #0x1a
	beq	.Lcache
	cps	#0x13
	ldr	r3, =BOOT_FLAG
	ldr	r1, [r3]
	tst	r1, #1
	bne	.Lcache

	/* Mirror the secure CPU0 path, preserving the caller's SCR. */
	mrc	p15, 0, r1, c1, c0, 1
	orr	r1, r1, #3
	mcr	p15, 0, r1, c1, c0, 1
	cps	#0x16
	mrc	p15, 0, r2, c1, c1, 0
	orr	r1, r2, #1
	mcr	p15, 0, r1, c1, c1, 0
	isb
	mrc	p15, 4, r1, c1, c0, 1
	orr	r1, r1, #3
	mcr	p15, 4, r1, c1, c0, 1
	mcr	p15, 0, r2, c1, c1, 0
	isb
	cps	#0x13

.Lcache:
	/* With an identity mapping, finish outstanding writes before M=0. */
	tst	r10, #4
	blne	__v7_flush_dcache_all
	dsb	sy
	mrc	p15, 0, r0, c1, c0, 0
	bic	r0, r0, #5
	bic	r0, r0, #0x1000
	mcr	p15, 0, r0, c1, c0, 0
	isb
	mov	r0, #0
	mcr	p15, 0, r0, c8, c7, 0
	mcr	p15, 0, r0, c7, c5, 0
	mcr	p15, 0, r0, c7, c5, 6
	dsb	sy
	isb
	b	save_boot_params_ret

	.align 2
.Lstart_offset:
	.word	_start - save_boot_params
	.ltorg
ENDPROC(save_boot_params)
