// SPDX-License-Identifier: MPL-2.0
/*
 * armctrl_dispatch.c - the block's server on INTB_EXTER, in file-scope assembly, and the storm
 * guard it calls. Its own translation unit, compiled without LTO: file-scope asm() carries no IR.
 *
 * armctrl_dispatch - serve every line of the block that rings and that this module let through.
 *
 * In, as Exec calls an interrupt server:
 *   A1 = the module's base (struct ArmctrlBase): is_Data of the server on INTB_EXTER.
 *
 * Out, as a server answers:
 *   Z clear, D0 = 1, when at least one of the module's lines rang: Exec ends the chain of level 6.
 *   Z set, D0 = 0, when none did: the interrupt was somebody else's, Exec goes on.
 *   D1, A0, A1, A5 and A6 are changed; every other register is as it was.
 *
 * What it does:
 *   1. With no line let through it returns at once, and reads no register.
 *   2. A pass: read bank 0's pending register. It has the lines 0 to 7, and says whether a
 *      line of bank 1 or bank 2 is pending; only then is that bank's register read. Of what a
 *      register shows only the lines this module let through count: another line is somebody
 *      else's to serve.
 *   3. For each such line, from the lowest: call its target as Exec calls a server (A1 =
 *      is_Data, A5 = is_Code, A6 = SysBase) and with the line in D0. The target is a driver's
 *      server, or interrupt.library's routine for a line with several.
 *   4. If the target answered "not mine" (Z set) and the line is guarded, tell the storm guard.
 *   5. While a pass found a line, do another, up to ARMCTRL_PASSES_MAX: a line that rings while
 *      the others are served is served in the same interrupt, which saves a level 6 exception
 *      with Exec's reads on the Amiga's bus. A line still high after the last pass raises the
 *      interrupt again as soon as Exec leaves level 6: nothing is lost.
 *
 * The block has nothing to acknowledge and nothing to end: a line is pending while its device
 * asks, and the server's write to the device is what drops it.
 *
 * Reading a register. The block's registers are little-endian and the 68k reads big-endian:
 * three instructions turn the four bytes round.
 *
 * Barriers. The one barrier (NOP is dsb sy on Emu68) sits before a pass is repeated, so that
 * the servers' writes have reached their devices before the pending registers are read again.
 *
 * Kept in registers that a server must not change, so they last over the calls:
 *   A2 = the block's registers, A3 = the table of targets, A4 = SysBase,
 *   D2 = whether a line rang in this pass, D3 = the lines of the bank still to look at,
 *   D4 = the base, D5 = the line, D6 = bank 0's pending register, D7 = the passes that found a line.
 */
#include <stddef.h>

#include "armctrl.h"

#include <debug.h>
#include <iomem.h>

/*
 * The lines of one bank: D3 has a bit for each that rings, bit 0 the line in D5. Each bit is
 * shifted out in turn, and the line's target called where it was set. Three copies, one a
 * bank, and no subroutine: the build checks every rts of the routine for the answer in Z.
 *
 * The labels: 6 the next bit, 7 the step to the next line, 8 the storm guard's way.
 */
#define SERVE_BANK                                                                                                   \
	"	moveq	#1,%%d2\n"						/* a line rang in this pass */                                            \
	"6:	lsr.l	#1,%%d3\n"						/* the line's bit into the carry */                                       \
	"	bcc.s	7f\n"							/* clear: this line does not ring */                                       \
	"	move.l	0(%%a3,%%d5.l*4),%%d1\n"		/* D1 = the line's target */                                           \
	"	beq.s	7f\n"							/* NULL: let through, but no target yet or any more */                     \
	"	movea.l	%%d1,%%a0\n"					/* A0 = the target's struct Interrupt */                               \
	"	movea.l	%c[data](%%a0),%%a1\n"			/* A1 = its is_Data */                                                 \
	"	movea.l	%c[code](%%a0),%%a5\n"			/* A5 = its is_Code */                                                 \
	"	movea.l	%%a4,%%a6\n"					/* A6 = SysBase */                                                     \
	"	move.l	%%d5,%%d0\n"					/* D0 = the line */                                                    \
	"	jsr	(%%a5)\n"                                                                                                \
	"	bne.s	7f\n"							/* Z clear: claimed */                                                     \
	/* "Not mine": a guarded line is counted, and held back after too many */                                       \
	"	movea.l	%%d4,%%a0\n"					/* A0 = the base */                                                    \
	"	lea	%c[guard](%%a0),%%a1\n"				/* A1 = the table of guard bytes, one a line */                        \
	"	btst	#%c[guardon],0(%%a1,%%d5.l)\n"	/* is ARMCTRL_GUARD_ON set in the line's byte? */                      \
	"	beq.s	7f\n"							/* no: the line is not watched */                                          \
	"	move.l	%%d5,%%d0\n"					/* D0 = the line */                                                    \
	"	jsr	_armctrl_unclaimed\n"				/* armctrl_unclaimed(A0 = the base, D0 = the line), in C below */      \
	"7:	addq.l	#1,%%d5\n"						/* the next line */                                                       \
	"	tst.l	%%d3\n"                                                                                              \
	"	bne.s	6b\n"							/* while a line of the bank is left */

/* A register as the 68k read it, in D0, turned into the register's own value */
#define SWAP_D0                                                                                                      \
	"	ror.w	#8,%%d0\n"                                                                                           \
	"	swap	%%d0\n"                                                                                              \
	"	ror.w	#8,%%d0\n"

#ifndef __INTELLISENSE__ /* no file-scope extended asm there */
__asm__(
	"	.section .text.isr.armctrl_dispatch,\"ax\"\n"
	"	.even\n"
	"	.globl	_armctrl_dispatch\n"
	"_armctrl_dispatch:\n"
	/* Has this module let any line through? If not, the interrupt is not its own */
	"	move.l	%c[enabled0](%%a1),%%d0\n"
	"	or.l	%c[enabled1](%%a1),%%d0\n"
	"	or.l	%c[enabled2](%%a1),%%d0\n"
	"	beq.w	5f\n"

	/* Save what is used of the registers a server must keep, and load what stays the same */
	"	movem.l	%%d2-%%d7/%%a2-%%a4,-(%%sp)\n"
	"	move.l	%%a1,%%d4\n"					/* D4 = the base, from A1, which each call below loads anew */
	"	movea.l	%c[registers](%%a1),%%a2\n"		/* A2 = the block's registers */
	"	lea	%c[targets](%%a1),%%a3\n"			/* A3 = the table of targets, a pointer a line */
	"	movea.l	%c[sysbase](%%a1),%%a4\n"		/* A4 = SysBase */
	"	moveq	#0,%%d7\n"						/* D7 = 0: no pass has found a line yet */

	/* A pass. Bank 0's register first: its own lines, and what it says of the two others */
	"1:	moveq	#0,%%d2\n"						/* D2 = 0: no line rang in this pass yet */
	"	movea.l	%%d4,%%a0\n"					/* A0 = the base */
	"	move.l	%c[pending0](%%a2),%%d0\n"
	SWAP_D0
	"	move.l	%%d0,%%d6\n"					/* D6 = bank 0's pending register */

	/* Bank 0: lines 0 to 7 */
	"	moveq	#0,%%d3\n"
	"	move.b	%%d6,%%d3\n"					/* the eight lines */
	"	and.l	%c[enabled0](%%a0),%%d3\n"		/* of them those this module let through */
	"	beq.s	2f\n"
	"	moveq	#0,%%d5\n"						/* D5 = the bank's first line */
	SERVE_BANK

	/* Bank 1: read only if the module has a line there and bank 0 says one is pending */
	"2:	movea.l	%%d4,%%a0\n"
	"	move.l	%c[enabled1](%%a0),%%d3\n"
	"	beq.s	3f\n"
	"	move.l	%%d6,%%d0\n"
	"	andi.l	#%c[bank1],%%d0\n"
	"	beq.s	3f\n"
	"	move.l	%c[pending1](%%a2),%%d0\n"
	SWAP_D0
	"	and.l	%%d0,%%d3\n"
	"	beq.s	3f\n"
	"	moveq	#%c[banklines],%%d5\n"
	SERVE_BANK

	/* Bank 2, the same way */
	"3:	movea.l	%%d4,%%a0\n"
	"	move.l	%c[enabled2](%%a0),%%d3\n"
	"	beq.s	4f\n"
	"	move.l	%%d6,%%d0\n"
	"	andi.l	#%c[bank2],%%d0\n"
	"	beq.s	4f\n"
	"	move.l	%c[pending2](%%a2),%%d0\n"
	SWAP_D0
	"	and.l	%%d0,%%d3\n"
	"	beq.s	4f\n"
	"	moveq	#2*%c[banklines],%%d5\n"
	SERVE_BANK

	/* The pass is over. If it found a line, look again, unless that was the last pass allowed */
	"4:	tst.l	%%d2\n"
	"	beq.s	9f\n"
	"	addq.l	#1,%%d7\n"
	"	nop\n"									/* the barrier: the servers' writes have reached their devices */
	"	cmpi.l	#%c[passes],%%d7\n"
	"	bcs.w	1b\n"

	/* Did any pass find a line? D7 says so */
	"9:	move.l	%%d7,%%d0\n"
	"	movem.l	(%%sp)+,%%d2-%%d7/%%a2-%%a4\n"	/* movem changes no flag, but the flags are old here... */
	"	tst.l	%%d0\n"							/* ...so set them last */
	"	beq.s	5f\n"
	"	moveq	#1,%%d0\n"						/* D0 = 1, Z clear: the interrupt was the block's */
	"	rts\n"

	/* None of the module's lines rang: nothing was served */
	"5:	moveq	#0,%%d0\n"						/* D0 = 0, Z set: Exec goes on down the chain */
	"	rts\n"
	"	.text\n"
	:
	: [registers] "i"(offsetof(struct ArmctrlBase, registers)),
	  [enabled0] "i"(offsetof(struct ArmctrlBase, enabled[0])),
	  [enabled1] "i"(offsetof(struct ArmctrlBase, enabled[1])),
	  [enabled2] "i"(offsetof(struct ArmctrlBase, enabled[2])),
	  [targets] "i"(offsetof(struct ArmctrlBase, targets)),
	  [guard] "i"(offsetof(struct ArmctrlBase, guard)),
	  [sysbase] "i"(offsetof(struct ArmctrlBase, sysBase)),
	  [data] "i"(offsetof(struct Interrupt, is_Data)),
	  [code] "i"(offsetof(struct Interrupt, is_Code)),
	  [pending0] "i"(ARMCTRL_PENDING0),
	  [pending1] "i"(ARMCTRL_PENDING1),
	  [pending2] "i"(ARMCTRL_PENDING2),
	  [bank1] "i"(ARMCTRL_PENDING0_BANK1),
	  [bank2] "i"(ARMCTRL_PENDING0_BANK2),
	  [banklines] "i"(ARMCTRL_BANK_LINES),
	  [passes] "i"(ARMCTRL_PASSES_MAX),
	  [guardon] "i"(0)); /* the bit of ARMCTRL_GUARD_ON */
#endif

_Static_assert(ARMCTRL_GUARD_ON == 1u << 0, "the dispatcher tests bit 0");
_Static_assert(2 * ARMCTRL_BANK_LINES <= 127, "the dispatcher loads a bank's first line with moveq");

/**
 * armctrl_unclaimed() - Count a ring that no server claimed, and stop a storm.
 * @base: module base (A0).
 * @line: the line, which is guarded (D0).
 *
 * Called by the dispatcher, in the interrupt. A line that nobody clears stays pending, and the
 * 68k would not leave level 6 again. After INT_STORM_LIMIT such rings within
 * INT_STORM_WINDOW_US the line is held back; INTA_Enabled gives it back.
 */
__attribute__((used)) void armctrl_unclaimed(struct ArmctrlBase *base asm("a0"), ULONG line asm("d0"))
{
	struct ArmctrlStorm *storm = &base->storms[line];
	u32 now = le32(*base->time);

	if (storm->count == 0 || now - storm->start > INT_STORM_WINDOW_US)
	{
		storm->start = now;
		storm->count = 1;
		return;
	}
	if (++storm->count < INT_STORM_LIMIT)
		return;

	armctrl_line_off(base, line);
	base->guard[line] |= ARMCTRL_GUARD_STORMED;
	Kprintf("[armctrl] line %ld: %ld interrupts that no server claimed: held back\n", line, storm->count);
}
