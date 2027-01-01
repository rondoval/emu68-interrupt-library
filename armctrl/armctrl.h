/* SPDX-License-Identifier: MPL-2.0 */
/*
 * armctrl.h - bcm2836-armctrl-ic.intc's own: the ARM control block of the BCM2837 (Pi 3, CM3,
 * Zero 2), a controller of interrupt.library.
 *
 * The SoC of this family has no GIC. Its peripherals' interrupts arrive at the ARM control
 * block ("brcm,bcm2836-armctrl-ic"), which collects them into one interrupt, the "GPU IRQ".
 * The local controller of the cores ("brcm,bcm2836-l1-intc") sends that one to a core, and
 * Emu68 makes an interrupt of core 0 a level 6 interrupt of the 68k:
 *
 *     device --> ARM control block --> local controller --> core 0 --> the 68k's level 6
 *
 * The block has three banks of lines, and a specifier of the device tree is <bank line>:
 *
 *     bank 0   lines 0 to 7     the ARM's own: its timer, the mailbox, the doorbells
 *     bank 1   lines 0 to 31    the "GPU" interrupts 0 to 31: the system timer, USB, the AUX block
 *     bank 2   lines 0 to 31    the "GPU" interrupts 32 to 63: GPIO, I2C, SPI, the UART, SDHOST
 *
 * A line here is bank * 32 + line, so the controller has 96 lines of which 8 to 31 do not
 * exist. All are level lines, high when the device asks: the block has no trigger to set, no
 * priorities and nothing to acknowledge. A line is let through or held back, and that is all.
 *
 * Emu68 owns the local controller, and the FIQ register of this block: neither is written
 * here. The lines that somebody else enabled are left alone too, and never served: a driver
 * with a server of its own on level 6, or arm-intc.library, works beside this module.
 *
 * The register facts are those of Linux's drivers/irqchip/irq-bcm2835.c and irq-bcm2836.c; no
 * code was taken from either. The way of serving the lines is arm-intc.library's, which runs
 * on a Pi 3B and a Pi 3A+.
 */
#ifndef ARMCTRL_H
#define ARMCTRL_H

#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */

#include <exec/types.h>
#include <exec/execbase.h>
#include <exec/interrupts.h>
#include <exec/libraries.h>
#include <exec/semaphores.h>

#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#else
#include <proto/exec.h>
#endif

#include <libraries/interrupt.h>

#include <types.h>
#include <byteorder.h>
#include <reset_guard.h>

/* These come from CMake */
#if !defined(LIBRARY_NAME) || !defined(LIBRARY_IDSTRING) || !defined(LIBRARY_VERSION) || !defined(LIBRARY_REVISION)
#error "LIBRARY_NAME, LIBRARY_IDSTRING, LIBRARY_VERSION and LIBRARY_REVISION come from CMake"
#endif

/* As the other modules: above every driver that opens an interrupt library when it starts */
#define LIBRARY_PRIORITY 126

/*
 * The registers of the block, as offsets from the address of its "reg". An enable or disable
 * register takes a 1 for each line to change, and a 0 changes nothing: one write changes one
 * line, with no read of the others and no Disable(). An enable register reads the lines that
 * are let through.
 */
#define ARMCTRL_PENDING0 0x00u /* bank 0: lines 0 to 7, and the summary bits below */
#define ARMCTRL_PENDING1 0x04u /* bank 1 */
#define ARMCTRL_PENDING2 0x08u /* bank 2 */
#define ARMCTRL_ENABLE1 0x10u
#define ARMCTRL_ENABLE2 0x14u
#define ARMCTRL_ENABLE0 0x18u
#define ARMCTRL_DISABLE1 0x1Cu
#define ARMCTRL_DISABLE2 0x20u
#define ARMCTRL_DISABLE0 0x24u

/*
 * What bank 0's pending register says of the two others: a bit for "a line of that bank is
 * pending", and the shortcuts, which show some of their lines in bank 0 directly. Either one
 * has the dispatcher read the bank's own register.
 */
#define ARMCTRL_PENDING0_LINES 0x000000FFUL
#define ARMCTRL_PENDING0_BANK1 0x00007D00UL /* bit 8, and the shortcuts in bits 10 to 14 */
#define ARMCTRL_PENDING0_BANK2 0x001F8200UL /* bit 9, and the shortcuts in bits 15 to 20 */

/* The local controller: the register that says which core gets the block's interrupt */
#define LOCAL_GPU_ROUTING 0x0Cu
#define LOCAL_GPU_IRQ_CORE_MASK 0x03UL /* the core of the IRQ; 0 is the one the 68k runs on */

#define ARMCTRL_BANKS 3u
#define ARMCTRL_BANK_LINES 32u
#define ARMCTRL_BANK0_LINES 8u /* bank 0 has lines 0 to 7 only */
#define ARMCTRL_LINES (ARMCTRL_BANKS * ARMCTRL_BANK_LINES)

/* How often the dispatcher reads the pending registers in one level 6 interrupt, at most */
#define ARMCTRL_PASSES_MAX 8u

/* A line's byte in ArmctrlBase.guard */
#define ARMCTRL_GUARD_ON 0x01u		/* count the rings no server claims (bit 0: the dispatcher tests it) */
#define ARMCTRL_GUARD_STORMED 0x80u /* the storm guard disabled the line. Says nothing about ARMCTRL_GUARD_ON */

/* What the storm guard keeps for a line */
struct ArmctrlStorm
{
	u32 start; /* the time in us of the first unclaimed ring of the window */
	u32 count; /* unclaimed rings since; 0 when no window is open */
};

struct ArmctrlBase
{
	struct Library libNode;
	ULONG segList;					 /* the segment list; 0 for a copy in ROM */
	struct ExecBase *sysBase;		 /* from LibInit()'s A6 */
	struct Library *interruptBase;	 /* interrupt.library; NULL before the first open */
	struct SignalSemaphore openLock; /* serialises LibOpen(), whose first run may wait */
	BOOL registered;				 /* interrupt.library has the controller */

	UBYTE *registers;				  /* the 68k address of the block; the dispatcher reads it */
	ULONG enabled[ARMCTRL_BANKS];	  /* the lines this module let through, as the enable registers have them */
	const volatile __le32 *time;	  /* a counter in us, for the storm guard. NULL: no line is guarded */

	struct Interrupt *targets[ARMCTRL_LINES]; /* a line's target, NULL without one. Written under Disable() */
	UBYTE guard[ARMCTRL_LINES];				  /* a line's ARMCTRL_GUARD_ bits. Written under Disable() and by the dispatcher */
	struct ArmctrlStorm storms[ARMCTRL_LINES]; /* a line's storm window. Written by the dispatcher */

	struct Interrupt dispatcher;		   /* the server on INTB_EXTER */
	struct reset_guard resetGuard;		   /* holds every line back before AmigaOS restarts */
	BOOL guarded;						   /* the reset guard is installed */
	struct InterruptController controller; /* what interrupt.library gets */
};

/* armctrl_controller.c */
LONG armctrl_register(struct ArmctrlBase *base);
void armctrl_line_off(struct ArmctrlBase *base, ULONG line);

/* armctrl_dispatch.c */
extern ULONG armctrl_dispatch(void);
void armctrl_unclaimed(struct ArmctrlBase *base asm("a0"), ULONG line asm("d0"));

#endif /* ARMCTRL_H */
