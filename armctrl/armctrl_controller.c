// SPDX-License-Identifier: MPL-2.0
/*
 * armctrl_controller.c - the ARM control block of a Pi 3 as a controller of interrupt.library:
 * where it is, its start, and the functions the library calls.
 *
 * What is read from the device tree:
 *
 *     "brcm,bcm2836-armctrl-ic"     the block's node, and the first entry of its "reg"
 *     "brcm,bcm2836-l1-intc"        the local controller's first "reg", to read which core gets
 *                                   the block's interrupt
 *     "brcm,bcm2835-system-timer"   a counter in us for the storm guard; without it no line is
 *                                   guarded
 *
 * Nothing of the block is set up at the start: it has no control register, and the lines
 * found enabled are somebody else's (armctrl.h).
 */
#include <hardware/intbits.h>

#include "armctrl.h"

#include <debug.h>
#include <devtree.h>
#include <iomem.h>

#include <resources/devicetree.h>

#ifdef __INTELLISENSE__
#include <clib/interrupt_protos.h>
#else
#include <proto/interrupt.h>
#endif

static const char controllerName[] = "BCM2836 ARM control block";
static const char dispatcherName[] = "BCM2836 ARM control block dispatcher";
static const char compatibleName[] = "brcm,bcm2836-armctrl-ic"; /* what the block's node says in the device tree */
static const char localName[] = "brcm,bcm2836-l1-intc";
static const char timerName[] = "brcm,bcm2835-system-timer";

/* The Pi's system timer counts in us. This is the low word of its counter */
#define SYSTEM_TIMER_CLO 0x04u

#define DEVICETREE_CALLS_VERSION 2 /* devicetree.resource has the calls used here from this version on */

#define DISPATCHER_PRIORITY 100 /* on INTB_EXTER, ahead of the CIA's */

/* The block's interrupt specifier: <bank line> */
#define ARMCTRL_CELLS 2u
#define ARMCTRL_CELL_BANK 0u
#define ARMCTRL_CELL_LINE 1u

/* The registers of each bank */
static const UBYTE bankPending[ARMCTRL_BANKS] = {ARMCTRL_PENDING0, ARMCTRL_PENDING1, ARMCTRL_PENDING2};
static const UBYTE bankEnable[ARMCTRL_BANKS] = {ARMCTRL_ENABLE0, ARMCTRL_ENABLE1, ARMCTRL_ENABLE2};
static const UBYTE bankDisable[ARMCTRL_BANKS] = {ARMCTRL_DISABLE0, ARMCTRL_DISABLE1, ARMCTRL_DISABLE2};

/**
 * line_bank() - Tell which bank a line is in.
 * @line: the line.
 *
 * Return: the bank, 0 to 2.
 */
static inline ULONG line_bank(ULONG line)
{
	return line / ARMCTRL_BANK_LINES;
}

/**
 * line_bit() - Give a line's bit in the registers of its bank.
 * @line: the line.
 *
 * Return: the mask.
 */
static inline ULONG line_bit(ULONG line)
{
	return 1UL << (line % ARMCTRL_BANK_LINES);
}

/**
 * line_exists() - Tell whether the block has a line.
 * @line: the line, below ARMCTRL_LINES.
 *
 * Return: FALSE for 8 to 31, which bank 0 does not have.
 */
static inline BOOL line_exists(ULONG line)
{
	return line < ARMCTRL_BANK0_LINES || line >= ARMCTRL_BANK_LINES;
}

/**
 * armctrl_line_on() - Let a line through.
 * @base: module base.
 * @line: the line.
 *
 * The copy of the enables first, then the block, so that the dispatcher serves the line from
 * its first ring. The copy changes with one instruction, which no interrupt splits: from a
 * task or an interrupt, with no Disable().
 */
static void armctrl_line_on(struct ArmctrlBase *base, ULONG line)
{
	ULONG bank = line_bank(line);
	ULONG bit = line_bit(line);

	__asm__ volatile("or.l %1,%0" : "+m"(base->enabled[bank]) : "d"(bit) : "cc");
	mmio_write32(bit, base->registers + bankEnable[bank]);
}

/**
 * armctrl_line_off() - Hold a line back.
 * @base: module base.
 * @line: the line.
 *
 * The copy of the enables first here too, so that the dispatcher stops serving the line at
 * once. From a task or an interrupt, with no Disable().
 */
void armctrl_line_off(struct ArmctrlBase *base, ULONG line)
{
	ULONG bank = line_bank(line);
	ULONG bit = line_bit(line);

	__asm__ volatile("and.l %1,%0" : "+m"(base->enabled[bank]) : "d"(~bit) : "cc");
	mmio_write32(bit, base->registers + bankDisable[bank]);
}

/**
 * armctrl_prepare_reset() - Hold back every line this module let through, before AmigaOS restarts.
 * @user: module base.
 *
 * The reset guard calls this once, maybe in an interrupt. Under Emu68 the Pi does not restart
 * with AmigaOS, so a line left enabled would ring in the next session before a server is there
 * to clear its device, and the 68k would not leave level 6. The lines of others are not touched.
 */
static void armctrl_prepare_reset(APTR user)
{
	const struct ArmctrlBase *base = user;

	for (ULONG bank = 0; bank < ARMCTRL_BANKS; bank++)
	{
		ULONG lines = base->enabled[bank];

		if (lines != 0)
			mmio_write32(lines, base->registers + bankDisable[bank]);
	}
}

/**
 * armctrl_find() - Find the block's registers and the system timer in the device tree.
 * @base: module base; receives the node, the block's address and that of the timer's counter.
 *
 * The block is the node that says "brcm,bcm2836-armctrl-ic", as interrupt.library finds this
 * module for it. Its interrupt reaches the 68k only when the local controller sends it to
 * core 0, which is read there and never changed.
 *
 * Return: INTERR_OK, or INTERR_DEVTREE when the tree has no block the 68k reaches, or the
 * block's interrupt goes to another core.
 */
static LONG armctrl_find(struct ArmctrlBase *base)
{
	struct ExecBase *SysBase = base->sysBase;
	APTR DeviceTreeBase = OpenResource((CONST_STRPTR) "devicetree.resource");

	if (DeviceTreeBase == NULL || ((const struct Library *)DeviceTreeBase)->lib_Version < DEVICETREE_CALLS_VERSION)
		return INTERR_DEVTREE;

	APTR key = DT_FindKeyByCompatible(NULL, (CONST_STRPTR)compatibleName);
	APTR localKey = DT_FindKeyByCompatible(NULL, (CONST_STRPTR)localName);
	APTR registers, local, timer;

	if (DT_GetRegAddress(key, 0, &registers, NULL) != DTERR_OK || DT_GetRegAddress(localKey, 0, &local, NULL) != DTERR_OK)
		return INTERR_DEVTREE;

	ULONG core = mmio_read32((UBYTE *)local + LOCAL_GPU_ROUTING) & LOCAL_GPU_IRQ_CORE_MASK;
	if (core != 0)
	{
		Kprintf("[armctrl] the block's interrupt goes to core %ld, not to the 68k's\n", core);
		return INTERR_DEVTREE;
	}

	base->controller.ic_Key = key;
	base->registers = registers;

	APTR timerKey = DT_FindKeyByCompatible(NULL, (CONST_STRPTR)timerName);

	if (DT_GetRegAddress(timerKey, 0, &timer, NULL) == DTERR_OK)
		base->time = (const volatile __le32 *)((UBYTE *)timer + SYSTEM_TIMER_CLO);
	return INTERR_OK;
}

/**
 * armctrl_decode() - Decode <bank line>.
 * @controller: the block (A0).
 * @specifier: the two cells (A1).
 * @cells: how many there are (D0).
 * @route: receives the line; the trigger is always the high level (A2).
 *
 * Return: INTERR_OK, or INTERR_DEVTREE for a specifier that is not the block's.
 */
static LONG armctrl_decode(struct InterruptController *controller asm("a0"), CONST ULONG *specifier asm("a1"),
						   ULONG cells asm("d0"), struct InterruptRoute *route asm("a2"))
{
	(void)controller;
	if (cells != ARMCTRL_CELLS)
		return INTERR_DEVTREE;

	ULONG bank = specifier[ARMCTRL_CELL_BANK];
	ULONG line = specifier[ARMCTRL_CELL_LINE];

	if (bank >= ARMCTRL_BANKS || line >= (bank == 0 ? ARMCTRL_BANK0_LINES : ARMCTRL_BANK_LINES))
		return INTERR_DEVTREE;

	route->ir_Number = bank * ARMCTRL_BANK_LINES + line;
	route->ir_Flags = 0;
	return INTERR_OK;
}

/**
 * armctrl_guard_bits() - Say whether the storm guard watches a line.
 * @base: module base.
 * @flags: the line's INTF_ flags.
 *
 * Return: ARMCTRL_GUARD_ON, or 0 for a line whose servers may answer wrongly, or without a clock.
 */
static UBYTE armctrl_guard_bits(const struct ArmctrlBase *base, ULONG flags)
{
	return base->time != NULL && (flags & INTF_UNCHECKED) == 0 ? ARMCTRL_GUARD_ON : 0;
}

/**
 * armctrl_startup() - Give a line its target and let it through.
 * @controller: the block (A0).
 * @line: the line (D0).
 * @flags: its INTF_ flags (D1).
 * @target: what the dispatcher calls for it (A1).
 *
 * The first line also installs the reset guard, which opens keyboard.device: here, from a
 * driver's task, and not when the module starts, which may be before that device exists.
 * Where it cannot be installed the line starts all the same, and the next one tries again.
 *
 * Return: INTERR_OK; INTERR_BAD_NUMBER for a line the block does not have; INTERR_UNSUPPORTED
 * for an edge or a low level, as every line of the block is a high level.
 */
static LONG armctrl_startup(struct InterruptController *controller asm("a0"), ULONG line asm("d0"),
							ULONG flags asm("d1"), struct Interrupt *target asm("a1"))
{
	struct ArmctrlBase *base = controller->ic_Data;
	struct ExecBase *SysBase = base->sysBase;

	if (!line_exists(line))
		return INTERR_BAD_NUMBER;
	if ((flags & (INTF_EDGE | INTF_ACTIVE_LOW)) != 0)
		return INTERR_UNSUPPORTED;

	if (!base->guarded)
		base->guarded = reset_guard_install(&base->resetGuard, SysBase, armctrl_prepare_reset, base,
											(CONST_STRPTR)controllerName);

	Disable();
	base->targets[line] = target;
	base->guard[line] = armctrl_guard_bits(base, flags);
	base->storms[line].count = 0;
	armctrl_line_on(base, line);
	Enable();
	return INTERR_OK;
}

/**
 * armctrl_shutdown() - Hold a line back and forget its target.
 * @controller: the block (A0).
 * @line: the line (D0).
 */
static void armctrl_shutdown(struct InterruptController *controller asm("a0"), ULONG line asm("d0"))
{
	struct ArmctrlBase *base = controller->ic_Data;
	struct ExecBase *SysBase = base->sysBase;

	Disable();
	armctrl_line_off(base, line);
	base->targets[line] = NULL;
	base->guard[line] = 0;
	Enable();
}

/**
 * armctrl_retarget() - Call another target for a running line.
 * @controller: the block (A0).
 * @line: the line (D0).
 * @flags: its INTF_ flags (D1).
 * @target: what the dispatcher calls from now on (A1).
 */
static void armctrl_retarget(struct InterruptController *controller asm("a0"), ULONG line asm("d0"),
							 ULONG flags asm("d1"), struct Interrupt *target asm("a1"))
{
	struct ArmctrlBase *base = controller->ic_Data;
	struct ExecBase *SysBase = base->sysBase;

	Disable();
	base->targets[line] = target;
	base->guard[line] = (UBYTE)((base->guard[line] & ARMCTRL_GUARD_STORMED) | armctrl_guard_bits(base, flags));
	Enable();
}

/**
 * armctrl_get_attr() - Read an attribute of a line.
 * @controller: the block (A0).
 * @line: the line (D0).
 * @tag: the INTA_ tag (D1).
 * @value: receives the value (A1).
 *
 * INTA_Enabled is what the block has, so it also tells of a line that somebody else let
 * through. The block does not say which line is being served, and has no priorities and no
 * choice of CPUs.
 *
 * Return: FALSE, @value untouched, for an attribute a line of the block does not have, and for
 * a line the block does not have.
 */
static BOOL armctrl_get_attr(struct InterruptController *controller asm("a0"), ULONG line asm("d0"),
							 ULONG tag asm("d1"), ULONG *value asm("a1"))
{
	const struct ArmctrlBase *base = controller->ic_Data;

	if (!line_exists(line))
		return FALSE;

	switch (tag)
	{
	case INTA_Enabled:
		*value = (mmio_read32(base->registers + bankEnable[line_bank(line)]) & line_bit(line)) != 0;
		return TRUE;
	case INTA_Pending:
		*value = (mmio_read32(base->registers + bankPending[line_bank(line)]) & line_bit(line)) != 0;
		return TRUE;
	case INTA_Unclaimed:
		*value = base->storms[line].count;
		return TRUE;
	case INTA_Stormed:
		*value = (base->guard[line] & ARMCTRL_GUARD_STORMED) != 0;
		return TRUE;
	default:
		return FALSE;
	}
}

/**
 * armctrl_set_enabled() - Let a line through or hold it back.
 * @base: module base.
 * @line: the line.
 * @enable: TRUE to let it through, which also ends a storm.
 *
 * A driver may call this for every interrupt, so the storm guard's state is reset under
 * Disable() only when there is some: after a ring that nobody claimed.
 */
static void armctrl_set_enabled(struct ArmctrlBase *base, ULONG line, BOOL enable)
{
	struct ExecBase *SysBase = base->sysBase;

	if (!enable)
	{
		armctrl_line_off(base, line);
		return;
	}
	if ((base->guard[line] & ARMCTRL_GUARD_STORMED) != 0 || base->storms[line].count != 0)
	{
		Disable();
		/* ARMCTRL_GUARD_ON stays as it is: an unchecked server may have joined since */
		base->guard[line] &= (UBYTE)~ARMCTRL_GUARD_STORMED;
		base->storms[line].count = 0;
		Enable();
	}
	armctrl_line_on(base, line);
}

/**
 * armctrl_set_attr() - Change an attribute of a line.
 * @controller: the block (A0).
 * @line: the line (D0).
 * @tag: the INTA_ tag (D1).
 * @value: its value (D2).
 *
 * Return: FALSE for all but INTA_Enabled: the block cannot ring a line by software, and has
 * nothing else to set. FALSE also for a line the block does not have.
 */
static BOOL armctrl_set_attr(struct InterruptController *controller asm("a0"), ULONG line asm("d0"),
							 ULONG tag asm("d1"), ULONG value asm("d2"))
{
	struct ArmctrlBase *base = controller->ic_Data;

	if (tag != INTA_Enabled || !line_exists(line))
		return FALSE;

	armctrl_set_enabled(base, line, value != 0);
	return TRUE;
}

static const struct InterruptControllerOps armctrlOps = {
	armctrl_decode, armctrl_startup, armctrl_shutdown, armctrl_retarget, armctrl_get_attr, armctrl_set_attr,
	NULL,			NULL, /* no message interrupts */
};

/**
 * armctrl_register() - Find the block, hook into level 6 and hand the block to interrupt.library.
 * @base: module base; interruptBase is open.
 *
 * The dispatcher goes on level 6 before the controller is registered, so that a line works
 * from the moment a driver can start one. It stays there when the library refuses the
 * controller, with no line to serve, and the next open registers again.
 *
 * The block's lines get their numbers from the library: the range from 0 is the GIC's.
 *
 * Return: INTERR_OK, INTERR_DEVTREE, or the error of AddInterruptController().
 */
LONG armctrl_register(struct ArmctrlBase *base)
{
	struct ExecBase *SysBase = base->sysBase;
	struct Library *InterruptBase = base->interruptBase;

	if (base->registers == NULL)
	{
		LONG result = armctrl_find(base);

		if (result != INTERR_OK)
			return result;

		base->dispatcher.is_Node.ln_Type = NT_INTERRUPT;
		base->dispatcher.is_Node.ln_Pri = DISPATCHER_PRIORITY;
		base->dispatcher.is_Node.ln_Name = (char *)dispatcherName;
		base->dispatcher.is_Data = base;
		base->dispatcher.is_Code = (void (*)(void))armctrl_dispatch;
		AddIntServer(INTB_EXTER, &base->dispatcher);
		Kprintf("[armctrl] %ld lines, registers %08lx\n", (ULONG)ARMCTRL_LINES, base->registers);
	}

	base->controller.ic_Node.ln_Name = (char *)controllerName;
	base->controller.ic_Lines = ARMCTRL_LINES;
	base->controller.ic_FirstNumber = INTC_ANY_NUMBER;
	base->controller.ic_Ops = &armctrlOps;
	base->controller.ic_Data = base;
	return AddInterruptController(&base->controller);
}
