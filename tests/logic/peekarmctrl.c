// SPDX-License-Identifier: MPL-2.0
/*
 * peekarmctrl.c - what bcm2836-armctrl-ic.intc keeps for a line, for LogicInterrupt. Its own
 * file, as peekgic.c: it is built with the module's name.
 */
#include "armctrl/armctrl.h"

#include "model.h"

/**
 * armctrl_base() - Give the module's base.
 *
 * Return: the base, or NULL when the module has not started.
 */
static const struct ArmctrlBase *armctrl_base(void)
{
	return (const struct ArmctrlBase *)loader_base(LIBRARY_NAME);
}

/**
 * peek_armctrl_target() - Tell what the dispatcher calls for a line.
 * @line: the line.
 *
 * Return: the target, or NULL without one.
 */
struct Interrupt *peek_armctrl_target(ULONG line)
{
	const struct ArmctrlBase *base = armctrl_base();

	return base != NULL && line < ARMCTRL_LINES ? base->targets[line] : NULL;
}

/**
 * peek_armctrl_guard() - Tell a line's storm guard bits.
 * @line: the line.
 *
 * Return: its ARMCTRL_GUARD_ bits.
 */
ULONG peek_armctrl_guard(ULONG line)
{
	const struct ArmctrlBase *base = armctrl_base();

	return base != NULL && line < ARMCTRL_LINES ? base->guard[line] : 0;
}

/**
 * peek_armctrl_let_through() - Tell which lines of a bank the module let through itself.
 * @bank: the bank.
 *
 * Return: a bit a line, as the bank's enable register has them.
 */
ULONG peek_armctrl_let_through(ULONG bank)
{
	const struct ArmctrlBase *base = armctrl_base();

	return base != NULL && bank < ARMCTRL_BANKS ? base->enabled[bank] : 0;
}
