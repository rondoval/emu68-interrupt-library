// SPDX-License-Identifier: MPL-2.0
/*
 * armctrl_main.c - bcm2836-armctrl-ic.intc as a module: the resident tag and the library's own four vectors. It
 * has no calls of its own: interrupt.library opens it for a "brcm,bcm2836-armctrl-ic" node and
 * finds the controller it registered.
 */
#include <exec/memory.h>
#include <exec/resident.h>

#include "armctrl.h"

LONG __attribute__((used, section(".text.entry"))) doNotExecute(void);

/**
 * doNotExecute() - What runs when somebody starts the file as a program: the first code of the module.
 *
 * Return: -1.
 */
LONG __attribute__((used, section(".text.entry"))) doNotExecute(void)
{
	return -1;
}

extern const UBYTE endOfCode;
static const char libraryName[] = LIBRARY_NAME;
static const char libraryIdString[] = LIBRARY_IDSTRING;
static const APTR initTable[4];

const struct Resident armctrlResident __attribute__((used, section(".text.modhdr"))) = {
	RTC_MATCHWORD,
	(struct Resident *)&armctrlResident,
	(APTR)&endOfCode,
	RTF_AUTOINIT | RTF_COLDSTART,
	LIBRARY_VERSION,
	NT_LIBRARY,
	LIBRARY_PRIORITY,
	(APTR)&libraryName,
	(APTR)&libraryIdString,
	(APTR)initTable,
};

/**
 * LibInit() - Set up the base. No hardware is touched before the first open.
 * @library: the base MakeLibrary() built (D0).
 * @segList: the segment list, 0 for a copy in ROM (A0).
 * @SysBase: exec.library (A6).
 *
 * Return: @library.
 */
static struct Library *LibInit(struct Library *library asm("d0"), ULONG segList asm("a0"),
							   struct ExecBase *SysBase asm("a6"))
{
	struct ArmctrlBase *base = (struct ArmctrlBase *)library;

	base->segList = segList;
	base->sysBase = SysBase;
	base->libNode.lib_Revision = (UWORD)LIBRARY_REVISION;
	InitSemaphore(&base->openLock);
	return library;
}

/**
 * ensure_registered() - Register the block with interrupt.library, unless an earlier open has.
 * @base: module base, its openLock held.
 *
 * A board without the block, or whose Emu68 gives no 68k address for it, is no error here:
 * interrupt.library sees for itself whether the open brought the controller it wants. Each
 * later open tries again, as a failure can pass: memory, for one.
 *
 * Return: TRUE, registered or not; FALSE without interrupt.library.
 */
static BOOL ensure_registered(struct ArmctrlBase *base)
{
	struct ExecBase *SysBase = base->sysBase;

	if (base->interruptBase == NULL)
		base->interruptBase = OpenLibrary((CONST_STRPTR)INTERRUPTNAME, INTERRUPT_VERSION);
	if (base->interruptBase == NULL)
		return FALSE;

	if (!base->registered)
		base->registered = armctrl_register(base) == INTERR_OK;
	return TRUE;
}

/**
 * LibOpen() - Count an opener, and register the block if no earlier open has.
 * @version: the version asked for, which exec has checked (D0).
 * @base: module base (A6).
 *
 * Return: @base, or NULL, with no opener counted, without interrupt.library.
 */
static struct ArmctrlBase *LibOpen(ULONG version asm("d0"), struct ArmctrlBase *base asm("a6"))
{
	struct ExecBase *SysBase = base->sysBase;

	(void)version;
	/* Exec calls this under Forbid(), which OpenLibrary() breaks if it has to load. The
	 * semaphore makes a second opener wait until the first has registered the block */
	ObtainSemaphore(&base->openLock);
	BOOL ready = ensure_registered(base);
	if (ready)
		base->libNode.lib_OpenCnt++;
	ReleaseSemaphore(&base->openLock);

	return ready ? base : NULL;
}

/**
 * LibClose() - Count a closer.
 * @base: module base (A6).
 *
 * Return: 0: the module stays, see LibExpunge().
 */
static ULONG LibClose(struct ArmctrlBase *base asm("a6"))
{
	base->libNode.lib_OpenCnt--;
	return 0;
}

/**
 * LibExpunge() - Refuse to leave memory.
 * @base: module base (A6).
 *
 * interrupt.library keeps the controller this module registered, and the dispatcher stays on
 * level 6.
 *
 * Return: 0, nothing to unload.
 */
static ULONG LibExpunge(struct ArmctrlBase *base asm("a6"))
{
	(void)base;
	return 0;
}

/**
 * LibReserved() - Answer exec's reserved vector.
 *
 * Return: 0.
 */
static ULONG LibReserved(void)
{
	return 0;
}

static const APTR funcTable[] = {
	(APTR)LibOpen, (APTR)LibClose, (APTR)LibExpunge, (APTR)LibReserved, (APTR)-1,
};

static const APTR initTable[4] = {
	(APTR)sizeof(struct ArmctrlBase),
	(APTR)funcTable,
	NULL,
	(APTR)LibInit,
};
