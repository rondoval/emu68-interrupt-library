/* SPDX-License-Identifier: MPL-2.0 */
/*
 * registers-armctrl.h - included before each of bcm2836-armctrl-ic.intc's sources in
 * LogicInterrupt, as registers.h is before the other modules'. The addresses the tree gives for
 * the ARM control block and for the local controller of the cores become those of two pages of
 * RAM (model.c), and the system timer is the model's. A write goes to the model, which knows
 * the registers where a 1 lets a line through or holds it back. A read needs no help, and
 * neither does the assembly, which reads the pages.
 */
#ifndef INTERRUPT_LOGIC_REGISTERS_ARMCTRL_H
#define INTERRUPT_LOGIC_REGISTERS_ARMCTRL_H

#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* as the module's own header says, before the first exec header */

#include <devtree.h>
#include <iomem.h>
#include <proto/devicetree.h>
#include <resources/devicetree.h>

#include "model.h"

/**
 * registers_of_armctrl() - DT_GetRegAddress() for bcm2836-armctrl-ic.intc.
 * @DeviceTreeBase: devicetree.resource.
 * @key: the node: the block's, the local controller's or the system timer's.
 * @index: the entry of its "reg".
 * @address: receives the model's address, on success only.
 * @size: receives the size, or NULL.
 *
 * Return: the resource's answer; DTERR_NOT_FOUND for a timer the test has taken away.
 */
static inline LONG registers_of_armctrl(APTR DeviceTreeBase, APTR key, ULONG index, APTR *address, ULONG *size)
{
	APTR found = NULL;
	LONG result = DT_GetRegAddress(key, index, &found, size);

	if (result != DTERR_OK)
		return result;
	if (DT_IsCompatible(key, (CONST_STRPTR) "brcm,bcm2836-armctrl-ic"))
		found = model_map_armctrl(MODEL_ARMCTRL_BLOCK, found);
	else if (DT_IsCompatible(key, (CONST_STRPTR) "brcm,bcm2836-l1-intc"))
		found = model_map_armctrl(MODEL_ARMCTRL_LOCAL, found);
	else
		found = model_map_timer();
	if (found == NULL)
		return DTERR_NOT_FOUND;
	*address = found;
	return DTERR_OK;
}

#undef DT_GetRegAddress
#define DT_GetRegAddress(key, index, address, size) \
	registers_of_armctrl(DeviceTreeBase, (key), (index), (address), (size))

#undef mmio_write32
#define mmio_write32(value, address) model_write32((value), (address))

#endif /* INTERRUPT_LOGIC_REGISTERS_ARMCTRL_H */
