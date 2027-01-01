// SPDX-License-Identifier: MPL-2.0
/*
 * model.c - the registers under LogicInterrupt's modules (registers.h): a GIC's distributor and
 * CPU interface, the interrupt blocks of two RP1s, two MIP blocks and the two blocks of a Pi 3 (its
 * ARM control block and the local controller of its cores), each a page of RAM, and a clock.
 *
 * What the model knows of the hardware:
 *
 *     the GIC's distributor   the banks where a 1 written sets or clears a line's bit, and
 *                             both banks read the state
 *     an RP1's line register  the copies where a 1 written sets or clears a bit; the
 *                             acknowledge bit is never stored
 *     a Pi 3's control block  the enable and disable registers of its three banks, where a 1
 *                             written lets a line through or holds it back, and the enable
 *                             register reads the state; the summary of banks 1 and 2 in bank
 *                             0's pending register
 *
 * The GIC's acknowledge register is RAM that the test fills (model_ring()); a test server
 * says when a line is served (model_served()), and the next line of the pass appears.
 *
 * A line of the control block rings from model_armctrl_ring() until a test server claims it
 * (model_armctrl_served()): a level line, which its device drops when it is served. The
 * pending registers show it only while the block lets it through: a Pi 3B showed that for the
 * ARM timer's line of bank 0, and the model takes it for the three banks.
 */
#include <string.h>

#include <exec/types.h>

#include <byteorder.h>

#include <emu68test/logic.h>

#include "model.h"

#define GICD_TYPER 0x004u
#define GICD_BANK_BYTES 0x80u /* a bank of bits, one a line */
#define GICC_IAR 0x00Cu
#define GICC_EOIR 0x010u
#define EOIR_UNWRITTEN 0xFFFFFFFFu /* the dispatcher has not ended the line yet */
#define RP1_SET 0x800u
#define RP1_CLEAR 0xC00u
#define RP1_COPY_MASK 0x3FFu /* a register within the block or within one of its copies */
#define RP1_FIRST_LINE_REGISTER 0x008u
#define RP1_ACK (1UL << 2)
#define RP1_TARGET_SHIFT 8 /* a recorded write's target: the RP1 above, the line below */
#define OFFSET_MASK (MODEL_PAGE_BYTES - 1)
#define LINES_PER_TYPER_STEP 32u

/* A Pi 3's ARM control block */
#define ARMCTRL_PENDING0 0x00u
#define ARMCTRL_BANKS 3u
#define ARMCTRL_BANK_LINES 32u
#define ARMCTRL_SUMMARY_BANK1 (1UL << 8) /* in bank 0's pending register: a line of bank 1 is pending */
#define ARMCTRL_SUMMARY_BANK2 (1UL << 9)
#define ARMCTRL_BANK0_MASK 0xFFUL		 /* bank 0's own lines there */
#define ARMCTRL_NO_FIRST_NUMBER 0xFFFFFFFFUL

/* The registers of each bank, as offsets from the block */
static const UBYTE armctrlPending[ARMCTRL_BANKS] = {0x00, 0x04, 0x08};
static const UBYTE armctrlEnable[ARMCTRL_BANKS] = {0x18, 0x10, 0x14};
static const UBYTE armctrlDisable[ARMCTRL_BANKS] = {0x24, 0x1C, 0x20};

/* The distributor's banks of bits, the one that sets and the one that clears. */
static const UWORD bitBanks[][2] = {{0x100, 0x180}, {0x200, 0x280}, {0x300, 0x380}};

UBYTE model_gicd[MODEL_PAGE_BYTES];
UBYTE model_gicc[MODEL_PAGE_BYTES];
UBYTE model_rp1[MODEL_RP1S][MODEL_PAGE_BYTES];
UBYTE model_mip[MODEL_MIPS][MODEL_PAGE_BYTES];
UBYTE model_armctrl[MODEL_ARMCTRL_BLOCKS][MODEL_PAGE_BYTES];

static ULONG gicAddress[2];			 /* what the tree gave for the distributor and the CPU interface */
static ULONG rp1Address[MODEL_RP1S]; /* and for each RP1's block */
static ULONG rp1Count;
static ULONG mipAddress[MODEL_MIPS]; /* and for each MIP block */
static ULONG mipCount;
static __le32 systemTimer[2];		 /* the system timer: a control word, then its counter, in us */
static BOOL clockPresent = TRUE;
static ULONG queue[MODEL_QUEUE + 1]; /* the lines of this pass, then MODEL_NO_LINE */
static ULONG queueNext;				 /* the next of them to appear */
static BOOL lineServed;				 /* the line that rings has made the next one appear */
static ULONG armctrlAddress[MODEL_ARMCTRL_BLOCKS]; /* what the tree gave for the two blocks of a Pi 3 */
static ULONG armctrlOffset[MODEL_ARMCTRL_BLOCKS];  /* where each starts in its page */
static ULONG armctrlRinging[ARMCTRL_BANKS]; /* the lines whose devices ask, let through or not */
static ULONG armctrlFirstNumber = ARMCTRL_NO_FIRST_NUMBER; /* the number of the block's line 0 in the library */

/**
 * model_read() - Read a register of a page.
 * @page: the page.
 * @offset: the register.
 *
 * Return: its value.
 */
ULONG model_read(const UBYTE *page, ULONG offset)
{
	return le32(*(const __le32 *)(page + offset));
}

/**
 * model_poke() - Write a register of a page as it is, the way the hardware's state is set.
 * @page: the page.
 * @offset: the register.
 * @value: its value.
 */
void model_poke(UBYTE *page, ULONG offset, ULONG value)
{
	*(__le32 *)(page + offset) = le32(value);
}

/**
 * model_reset() - Bring the registers to their state before a module starts.
 */
void model_reset(void)
{
	memset(model_gicd, 0, sizeof(model_gicd));
	memset(model_gicc, 0, sizeof(model_gicc));
	memset(model_rp1, 0, sizeof(model_rp1));
	memset(model_mip, 0, sizeof(model_mip));
	memset(model_armctrl, 0, sizeof(model_armctrl));
	memset(armctrlRinging, 0, sizeof(armctrlRinging));
	model_poke(model_gicd, GICD_TYPER, MODEL_GIC_LINES / LINES_PER_TYPER_STEP - 1);
	model_poke(model_gicc, GICC_IAR, MODEL_NO_LINE);
}

/**
 * model_map_gic() - Give the page for one of the GIC's two blocks.
 * @index: 0 the distributor, 1 the CPU interface.
 * @address: what the tree gave.
 *
 * Return: the page, or NULL when the tree gave none.
 */
APTR model_map_gic(ULONG index, APTR address)
{
	gicAddress[index] = (ULONG)address;
	if (address == NULL)
		return NULL;
	return index == 0 ? model_gicd : model_gicc;
}

/**
 * model_map_rp1() - Give the page for the next RP1's interrupt block.
 * @address: what the tree gave.
 *
 * Return: the address in the page, or NULL when the tree gave none or the model has no more.
 */
APTR model_map_rp1(APTR address)
{
	if (address == NULL || rp1Count == MODEL_RP1S)
		return NULL;
	rp1Address[rp1Count] = (ULONG)address;
	return model_rp1[rp1Count++] + ((ULONG)address & OFFSET_MASK);
}

/**
 * model_map_mip() - Give the page for the next MIP block.
 * @address: what the tree gave.
 *
 * Return: the address in the page, or NULL when the tree gave none or the model has no more.
 */
APTR model_map_mip(APTR address)
{
	if (address == NULL || mipCount == MODEL_MIPS)
		return NULL;
	mipAddress[mipCount] = (ULONG)address;
	return model_mip[mipCount++] + ((ULONG)address & OFFSET_MASK);
}

/**
 * model_mip_address() - Tell where the tree has a MIP block's registers.
 * @mip: which block, in the order they were asked for.
 *
 * Return: the address.
 */
ULONG model_mip_address(ULONG mip)
{
	return mipAddress[mip];
}

/**
 * model_mip_count() - Tell how many MIP blocks have asked for their registers.
 *
 * Return: the count.
 */
ULONG model_mip_count(void)
{
	return mipCount;
}

/**
 * model_gic_address() - Tell where the tree has one of the GIC's blocks.
 * @index: 0 the distributor, 1 the CPU interface.
 *
 * Return: the address a module asked the page for; 0 for none.
 */
ULONG model_gic_address(ULONG index)
{
	return gicAddress[index];
}

/**
 * model_rp1_address() - Tell where the tree has an RP1's interrupt block.
 * @rp1: which RP1, in the order they were asked for.
 *
 * Return: the address.
 */
ULONG model_rp1_address(ULONG rp1)
{
	return rp1Address[rp1];
}

/**
 * model_rp1_count() - Tell how many RP1s have asked for their block.
 *
 * Return: the count.
 */
ULONG model_rp1_count(void)
{
	return rp1Count;
}

/**
 * gicd_write() - A write to the distributor.
 * @offset: the register.
 * @value: what is written.
 *
 * Return: FALSE for a register that is plain memory.
 */
static BOOL gicd_write(ULONG offset, ULONG value)
{
	for (ULONG bank = 0; bank < sizeof(bitBanks) / sizeof(bitBanks[0]); bank++)
	{
		ULONG set = bitBanks[bank][0];
		ULONG clear = bitBanks[bank][1];
		BOOL sets = offset - set < GICD_BANK_BYTES;

		if (!sets && offset - clear >= GICD_BANK_BYTES)
			continue;

		ULONG word = offset & (GICD_BANK_BYTES - 1);
		ULONG state = model_read(model_gicd, set + word);

		state = sets ? state | value : state & ~value;
		model_poke(model_gicd, set + word, state);
		model_poke(model_gicd, clear + word, state);
		return TRUE;
	}
	return FALSE;
}

/**
 * rp1_write() - A write to an RP1's block, recorded.
 * @rp1: which RP1.
 * @offset: the register.
 * @value: what is written.
 */
static void rp1_write(ULONG rp1, ULONG offset, ULONG value)
{
	UBYTE *page = model_rp1[rp1];
	ULONG copy = offset & (RP1_SET | RP1_CLEAR);
	ULONG reg = offset & RP1_COPY_MASK;
	APTR target = (APTR)(rp1 << RP1_TARGET_SHIFT | (reg - RP1_FIRST_LINE_REGISTER) / sizeof(ULONG));

	if (copy == RP1_CLEAR)
	{
		model_poke(page, reg, model_read(page, reg) & ~value);
		logic_record(MODEL_RP1_CLEAR, target, value);
	}
	else if (copy == RP1_SET)
	{
		model_poke(page, reg, model_read(page, reg) | (value & ~RP1_ACK));
		logic_record(MODEL_RP1_SET, target, value);
	}
	else
	{
		model_poke(page, reg, value);
		logic_record(MODEL_RP1_WHOLE, target, value);
	}
}

/**
 * armctrl_at() - Give the address of a register of one of a Pi 3's two blocks.
 * @block: which block.
 * @offset: the register, from the block's start.
 *
 * Return: where it is in the block's page.
 */
static UBYTE *armctrl_at(ULONG block, ULONG offset)
{
	return model_armctrl[block] + armctrlOffset[block] + offset;
}

/**
 * armctrl_show() - Set the three pending registers: the lines that ring and are let through,
 * and in bank 0's what it says of the two other banks.
 */
static void armctrl_show(void)
{
	ULONG shown[ARMCTRL_BANKS];

	for (ULONG bank = 0; bank < ARMCTRL_BANKS; bank++)
		shown[bank] = armctrlRinging[bank] & model_read(armctrl_at(MODEL_ARMCTRL_BLOCK, armctrlEnable[bank]), 0);
	shown[0] &= ARMCTRL_BANK0_MASK;
	if (shown[1] != 0)
		shown[0] |= ARMCTRL_SUMMARY_BANK1;
	if (shown[2] != 0)
		shown[0] |= ARMCTRL_SUMMARY_BANK2;
	for (ULONG bank = 0; bank < ARMCTRL_BANKS; bank++)
		model_poke(armctrl_at(MODEL_ARMCTRL_BLOCK, armctrlPending[bank]), 0, shown[bank]);
}

/**
 * armctrl_write() - A write to the ARM control block.
 * @pageOffset: where in the block's page.
 * @value: what is written.
 *
 * Return: FALSE for a register that is plain memory.
 */
static BOOL armctrl_write(ULONG pageOffset, ULONG value)
{
	ULONG offset = pageOffset - armctrlOffset[MODEL_ARMCTRL_BLOCK];

	for (ULONG bank = 0; bank < ARMCTRL_BANKS; bank++)
	{
		BOOL enables = offset == armctrlEnable[bank];

		if (!enables && offset != armctrlDisable[bank])
			continue;

		UBYTE *state = armctrl_at(MODEL_ARMCTRL_BLOCK, armctrlEnable[bank]);

		model_poke(state, 0, enables ? model_read(state, 0) | value : model_read(state, 0) & ~value);
		armctrl_show();
		return TRUE;
	}
	return FALSE;
}

/**
 * model_write32() - A module's write to a register.
 * @value: what is written.
 * @address: where, in one of the pages.
 */
void model_write32(ULONG value, volatile void *address)
{
	UBYTE *at = (UBYTE *)address;

	for (ULONG rp1 = 0; rp1 < MODEL_RP1S; rp1++)
	{
		if ((ULONG)(at - model_rp1[rp1]) < MODEL_PAGE_BYTES)
		{
			rp1_write(rp1, (ULONG)(at - model_rp1[rp1]), value);
			return;
		}
	}
	if ((ULONG)(at - model_gicd) < MODEL_PAGE_BYTES && gicd_write((ULONG)(at - model_gicd), value))
		return;
	if ((ULONG)(at - model_armctrl[MODEL_ARMCTRL_BLOCK]) < MODEL_PAGE_BYTES &&
		armctrl_write((ULONG)(at - model_armctrl[MODEL_ARMCTRL_BLOCK]), value))
		return;
	*(__le32 *)at = le32(value);
}

/**
 * model_clock_set() - Set the clock, or take it away.
 * @present: whether the tree names a clock.
 * @now: the time in us.
 */
void model_clock_set(BOOL present, ULONG now)
{
	clockPresent = present;
	systemTimer[1] = le32(now);
}

/**
 * model_map_timer() - Give the registers of the system timer.
 *
 * Return: the registers, or NULL when the tree is to have no timer.
 */
APTR model_map_timer(void)
{
	return clockPresent ? systemTimer : NULL;
}

/**
 * model_ring() - Have lines ring at the GIC, for one pass of its dispatcher.
 * @lines: the lines, in the order the GIC presents them.
 * @count: how many, at most MODEL_QUEUE.
 */
void model_ring(const ULONG *lines, ULONG count)
{
	for (ULONG index = 0; index < count; index++)
		queue[index] = lines[index];
	queue[count] = MODEL_NO_LINE;
	queueNext = 1;
	lineServed = FALSE;
	model_poke(model_gicc, GICC_IAR, queue[0]);
	model_poke(model_gicc, GICC_EOIR, EOIR_UNWRITTEN);
}

/**
 * model_served() - A server ran: the line it serves has been acknowledged, the next appears.
 *
 * The dispatcher ends a line after its servers, so a written end of interrupt tells that this
 * is the first server of another line.
 */
void model_served(void)
{
	if (model_read(model_gicc, GICC_EOIR) != EOIR_UNWRITTEN)
	{
		model_poke(model_gicc, GICC_EOIR, EOIR_UNWRITTEN);
		lineServed = FALSE;
	}
	if (lineServed)
		return;
	lineServed = TRUE;
	model_poke(model_gicc, GICC_IAR, queue[queueNext]);
	if (queue[queueNext] != MODEL_NO_LINE)
		queueNext++;
}

/**
 * model_map_armctrl() - Give the page for one of a Pi 3's two blocks.
 * @block: which block.
 * @address: what the tree gave.
 *
 * Return: the address in the page, or NULL when the tree gave none.
 */
APTR model_map_armctrl(ULONG block, APTR address)
{
	armctrlAddress[block] = (ULONG)address;
	if (address == NULL)
		return NULL;
	armctrlOffset[block] = (ULONG)address & OFFSET_MASK;
	return armctrl_at(block, 0);
}

/**
 * model_armctrl_address() - Tell where the tree has one of a Pi 3's two blocks.
 * @block: which block.
 *
 * Return: the address a module asked the page for; 0 for none.
 */
ULONG model_armctrl_address(ULONG block)
{
	return armctrlAddress[block];
}

/**
 * model_armctrl_register() - Read a register of one of a Pi 3's two blocks.
 * @block: which block.
 * @offset: the register, from the block's start.
 *
 * Return: its value.
 */
ULONG model_armctrl_register(ULONG block, ULONG offset)
{
	return model_read(armctrl_at(block, offset), 0);
}

/**
 * model_armctrl_preset() - Set a register of one of a Pi 3's two blocks, as somebody left it before the module starts.
 * @block: which block.
 * @offset: the register, from where the block starts on a Pi 3: the module has not asked for it yet.
 * @value: its value.
 */
void model_armctrl_preset(ULONG block, ULONG offset, ULONG value)
{
	static const UWORD starts[MODEL_ARMCTRL_BLOCKS] = {0x200, 0x000}; /* of 0x7e00b200 and 0x40000000 */

	armctrlOffset[block] = starts[block];
	model_poke(armctrl_at(block, offset), 0, value);
}

/**
 * model_armctrl_first_number() - Tell the model the number the library gave the block's line 0.
 * @first: the number.
 *
 * A server of a line with several is called with the line's number in the library, one alone
 * with the line itself: model_armctrl_served() takes both.
 */
void model_armctrl_first_number(ULONG first)
{
	armctrlFirstNumber = first;
}

/**
 * armctrl_pend() - Have a line of the block ring, or drop it.
 * @line: the line.
 * @pending: which of the two.
 */
static void armctrl_pend(ULONG line, BOOL pending)
{
	ULONG bit = 1UL << (line % ARMCTRL_BANK_LINES);

	if (pending)
		armctrlRinging[line / ARMCTRL_BANK_LINES] |= bit;
	else
		armctrlRinging[line / ARMCTRL_BANK_LINES] &= ~bit;
	armctrl_show();
}

/**
 * model_armctrl_ring() - Have lines of the block ring: each is pending until a server claims it.
 * @lines: the lines.
 * @count: how many.
 */
void model_armctrl_ring(const ULONG *lines, ULONG count)
{
	for (ULONG index = 0; index < count; index++)
		armctrl_pend(lines[index], TRUE);
}

/**
 * model_armctrl_served() - A server ran: if it claims, its device drops the line.
 * @number: what the server got in D0: the line, or the line's number in the library.
 * @claimed: the server's answer.
 */
void model_armctrl_served(ULONG number, BOOL claimed)
{
	if (!claimed)
		return;
	if (armctrlFirstNumber != ARMCTRL_NO_FIRST_NUMBER && number - armctrlFirstNumber < MODEL_ARMCTRL_LINES)
		number -= armctrlFirstNumber;
	if (number < MODEL_ARMCTRL_LINES)
		armctrl_pend(number, FALSE);
}

/**
 * model_armctrl_enabled() - Tell whether the block lets a line through.
 * @line: the line.
 *
 * Return: the line's bit in its bank's enable register.
 */
BOOL model_armctrl_enabled(ULONG line)
{
	ULONG state = model_armctrl_register(MODEL_ARMCTRL_BLOCK, armctrlEnable[line / ARMCTRL_BANK_LINES]);

	return (state >> (line % ARMCTRL_BANK_LINES) & 1) != 0;
}

/**
 * model_armctrl_pending() - Tell whether a line's device still asks.
 * @line: the line.
 *
 * Return: TRUE from its ring until a server claims it, whether the block lets it through or not.
 */
BOOL model_armctrl_pending(ULONG line)
{
	return (armctrlRinging[line / ARMCTRL_BANK_LINES] >> (line % ARMCTRL_BANK_LINES) & 1) != 0;
}
