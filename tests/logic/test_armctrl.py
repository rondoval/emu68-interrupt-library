# SPDX-License-Identifier: MPL-2.0
"""bcm2836-armctrl-ic.intc under interrupt.library, on a Pi 3's tree with 68k addresses: where the module finds the
ARM control block, what adding and removing servers does to a line, how its dispatcher serves the lines that ring,
the lines of others, the attributes, the storm guard and what happens before AmigaOS restarts."""
from __future__ import annotations

import pytest

from emu68test.devices import DEVICES

from conftest import (ACTIVE_LOW, BAD_NUMBER, DEVTREE, EDGE, FIRST_FREE_NUMBER, GUARD_ON, GUARD_STORMED, NOT_FOUND,
                      NO_CONTROLLER, OK, STORM_LIMIT, STORM_WINDOW_US, UNCHECKED, UNSUPPORTED, result)

pytestmark = pytest.mark.logic

TREE = "pi3-guest"
NODE = "interrupt-controller@7e00b200"
START = ("find=brcm,bcm2836-armctrl-ic", "specifier=2,25")  # any question to the block starts its module
LINES, BANK_LINES = 96, 32
PASSES = 8                                  # how often the dispatcher looks in one interrupt, at most
MAILBOX, USB, UART = 1, 41, 89              # <0 1>, <1 9> and <2 25>: a line of each bank
BLOCK, LOCAL = 0, 1                         # block-preset's blocks
ENABLE1, GPU_ROUTING = 0x10, 0x0C           # a register of each


def number(line: int) -> int:
    """A line's number in the library: the block's range is the first the library gives out."""
    return FIRST_FREE_NUMBER + line


def state(step: dict[str, str]) -> tuple:
    """A line at the block: let through, its target, its guard bits."""
    return (step["enabled"], step["target"], int(step["guard"]))


def test_the_module_finds_the_block_and_hooks_into_level_6(run):
    steps = run(TREE, *START, "controllers", "map", "held")
    assert steps[2]["controller.0"] == f"BCM2836 ARM control block|{NODE}|{FIRST_FREE_NUMBER}|{LINES}"
    assert steps[2]["controllers"] == "1"
    assert (int(steps[3]["block"], 0), int(steps[3]["local"], 0)) == (0xF200B200, 0xF3000000)
    assert steps[4]["level6"] == "yes"


def test_a_specifier_is_bank_and_line(run):
    step = run(TREE, *START)[1]
    assert (result(step), int(step["number"]), step["flags"]) == (OK, number(UART), "0"), "a high level, always"


@pytest.mark.parametrize("specifier", [
    "2",            # one cell
    "2,25,4",       # three: a GIC's
    "3,0",          # a bank the block does not have
    "0,8",          # bank 0 has lines 0 to 7
    "1,32",
])
def test_a_specifier_that_is_not_the_blocks_is_refused(run, specifier):
    assert result(run(TREE, START[0], f"specifier={specifier}")[1]) == DEVTREE


def test_every_device_of_the_tree_resolves_to_its_line(run):
    units = [unit for unit in DEVICES[TREE] if unit.lines]
    steps = run(TREE, *(step for unit in units for step in (unit.find, "resolve=0")))
    wanted = [number(unit.lines[0].specifier[0] * BANK_LINES + unit.lines[0].specifier[1]) for unit in units]
    assert units and [(result(step), int(step["number"])) for step in steps[1::2]] == [(OK, line) for line in wanted]


def test_a_server_lets_its_line_through(run):
    """And is itself what the dispatcher calls: nothing of the library stands in between."""
    steps = run(TREE, *START, f"block-line={UART}", f"add={number(UART)},0,0", f"block-line={UART}", "block-enables")
    assert state(steps[2]) == ("no", "none", 0)
    assert result(steps[3]) == OK
    assert state(steps[4]) == ("yes", "server0", GUARD_ON)
    assert [int(steps[5][f"bank.{bank}"], 0) for bank in range(3)] == [0, 0, 1 << 25], "one line, and no other"


def test_the_last_server_gone_holds_the_line_back(run):
    steps = run(TREE, *START, f"add={number(UART)},0,0", f"rem={number(UART)},0", f"block-line={UART}",
                f"rem={number(UART)},0")
    assert result(steps[3]) == OK
    assert state(steps[4]) == ("no", "none", 0)
    assert result(steps[5]) == NOT_FOUND


@pytest.mark.parametrize("flags", [EDGE, ACTIVE_LOW, EDGE | ACTIVE_LOW])
def test_the_block_has_high_levels_alone(run, flags):
    steps = run(TREE, *START, f"add={number(UART)},{flags},0", f"block-line={UART}")
    assert result(steps[2]) == UNSUPPORTED
    assert state(steps[3]) == ("no", "none", 0)


@pytest.mark.parametrize("line", [8, 31])
def test_bank_0_has_no_line_above_7(run, line):
    steps = run(TREE, *START, f"add={number(line)},0,0", "block-enables", f"get={number(line)}")
    assert result(steps[2]) == BAD_NUMBER
    assert int(steps[3]["bank.0"], 0) == 0
    assert "enabled" not in steps[4] and "pending" not in steps[4]


def test_a_line_that_rings_is_served(run):
    """The server gets the line in D0; Exec learns that the interrupt was the block's."""
    step = run(TREE, *START, f"add={number(UART)},0,0", f"block-ring={UART}")[3]
    assert (step["claimed"], step["ran"], step["left"]) == ("yes", f"0:{UART}", "0")


def test_every_line_that_rings_is_served_in_one_interrupt(run):
    """From the lowest up, whatever the bank, and each once: a served line is not pending at the next look."""
    steps = run(TREE, *START, f"add={number(MAILBOX)},0,0", f"add={number(USB)},0,1", f"add={number(UART)},0,2",
                f"block-ring={UART},{MAILBOX},{USB}")
    assert (steps[5]["claimed"], steps[5]["ran"]) == ("yes", f"0:{MAILBOX} 1:{USB} 2:{UART}")
    assert (steps[5]["calls.0"], steps[5]["calls.1"], steps[5]["calls.2"], steps[5]["left"]) == ("1", "1", "1", "0")


def test_without_a_line_the_interrupt_is_not_the_blocks(run):
    """Exec then goes on to the next server of level 6."""
    assert run(TREE, *START, f"add={number(UART)},0,0", "none")[3]["claimed"] == "no"


def test_a_line_nobody_let_through_here_is_not_served(run):
    """Its device asks, but the block holds it back and does not even show it as pending: it is not this module's."""
    step = run(TREE, *START, f"add={number(UART)},0,0", f"block-ring={USB}")[3]
    assert (step["claimed"], step["ran"], step["left"]) == ("no", "", "1")


def test_a_line_somebody_else_let_through_is_left_alone(run):
    """A driver with its own server on level 6, or arm-intc.library: the interrupt is theirs, and so is the line."""
    steps = run(TREE, f"block-preset={BLOCK},{ENABLE1},{1 << 9}", *START, f"add={number(UART)},0,0",
                f"block-ring={USB}", f"block-ring={USB},{UART}", f"rem={number(UART)},0", "block-enables")
    assert (steps[4]["claimed"], steps[4]["ran"], steps[4]["left"]) == ("no", "", "1")
    assert (steps[5]["claimed"], steps[5]["ran"], steps[5]["left"]) == ("yes", f"0:{UART}", "1")
    assert (int(steps[7]["bank.1"], 0), int(steps[7]["module.1"], 0)) == (1 << 9, 0)
    assert int(steps[7]["bank.2"], 0) == 0


def test_two_servers_share_a_line(run):
    """interrupt.library's runner calls both, the higher priority first, each with the line's number in the library."""
    steps = run(TREE, *START, "server=1,5,1", f"add={number(UART)},0,0", f"add={number(UART)},0,1",
                f"block-line={UART}", f"block-ring={UART}", f"get={number(UART)}")
    assert (result(steps[3]), result(steps[4])) == (OK, OK)
    assert steps[5]["target"] == "runner"
    assert (steps[6]["claimed"], steps[6]["ran"], steps[6]["left"]) == ("yes", f"1:{number(UART)} 0:{number(UART)}", "0")
    assert steps[7]["servers"] == "2"


def test_the_attributes_of_a_line_are_what_the_block_has(run):
    """Let through and pending; no priorities, no choice of CPUs, and no word on which line is being served."""
    steps = run(TREE, *START, "server=0,0,0", f"add={number(UART)},0,0", f"block-ring={UART}", f"get={number(UART)}",
                f"set={number(UART)},pending,0", f"set={number(UART)},priority,0", f"set={number(UART)},enabled,0",
                f"get={number(UART)}")
    attributes = steps[5]
    assert (attributes["controller"], attributes["line"]) == ("BCM2836 ARM control block", str(UART))
    assert (attributes["enabled"], attributes["pending"], attributes["stormed"]) == ("1", "1", "0")
    assert not {"active", "priority", "cpus"} & set(attributes)
    assert (steps[6]["changed"], steps[7]["changed"], steps[8]["changed"]) == ("0", "0", "1")
    assert steps[9]["enabled"] == "0"


def test_a_line_nobody_claims_is_looked_at_again_and_the_interrupt_ends(run):
    """The dispatcher returns after its last pass: the line raises level 6 again, and nothing is lost."""
    steps = run(TREE, *START, "server=0,0,0", f"add={number(UART)},0,0", f"block-ring={UART}", f"get={number(UART)}")
    assert (steps[4]["claimed"], steps[4]["calls.0"], steps[4]["left"]) == ("yes", str(PASSES), "1")
    assert int(steps[5]["unclaimed"]) == PASSES


def storm(run, rings: int = STORM_LIMIT * 2, flags: int = 0, before: tuple[str, ...] = ()):
    """A line whose server never claims rings again and again: the storm step, the line and its attributes."""
    steps = run(TREE, *before, *START, "server=0,0,0", f"add={number(UART)},{flags},0", f"block-storm={UART},{rings}",
                f"block-line={UART}", f"get={number(UART)}")
    return steps[-3], steps[-2], steps[-1]


def test_a_line_that_nobody_claims_is_held_back(run):
    """After the limit, which it reaches in the interrupts it takes at some passes each."""
    rung, line, attributes = storm(run)
    assert int(rung["rings"]) == STORM_LIMIT // PASSES
    assert state(line) == ("no", "server0", GUARD_ON | GUARD_STORMED)
    assert (attributes["stormed"], attributes["enabled"]) == ("1", "0")


def test_fewer_rings_than_the_limit_are_no_storm(run):
    rung, line, attributes = storm(run, rings=STORM_LIMIT // PASSES - 1)
    assert (line["enabled"], attributes["stormed"], int(attributes["unclaimed"])) == ("yes", "0", STORM_LIMIT - PASSES)


def test_the_count_starts_again_when_the_window_is_over(run):
    rings = STORM_LIMIT // PASSES - 1
    steps = run(TREE, *START, "server=0,0,0", f"add={number(UART)},0,0", f"block-storm={UART},{rings}",
                f"time={STORM_WINDOW_US + 1}", f"block-storm={UART},{rings}", f"get={number(UART)}")
    assert (steps[7]["enabled"], int(steps[7]["unclaimed"])) == ("1", STORM_LIMIT - PASSES)


def test_enabling_the_line_ends_the_storm(run):
    steps = run(TREE, *START, "server=0,0,0", f"add={number(UART)},0,0", f"block-storm={UART},2000",
                f"enable={number(UART)}", f"block-line={UART}", f"get={number(UART)}", f"block-storm={UART},2000")
    assert state(steps[6]) == ("yes", "server0", GUARD_ON)
    assert (steps[7]["stormed"], steps[7]["unclaimed"]) == ("0", "0")
    assert int(steps[8]["rings"]) == STORM_LIMIT // PASSES, "the guard is on again"


def test_enabling_and_disabling_a_quiet_line_takes_no_disable(run):
    """A driver may do both for every interrupt, and each Disable() is a write on the Amiga's bus."""
    steps = run(TREE, *START, f"add={number(UART)},0,0", f"disable={number(UART)}", f"enable={number(UART)}",
                f"block-line={UART}")
    assert (steps[3]["disables"], steps[4]["disables"]) == ("0", "0")
    assert (result(steps[3]), result(steps[4]), steps[5]["enabled"]) == (OK, OK, "yes")


def test_a_line_held_back_is_not_shown_as_pending(run):
    """As a Pi 3B showed with its ARM timer: the pending registers have the lines that are let through, and no other.
    INTA_Pending of a line its driver holds back is 0 while the device asks."""
    steps = run(TREE, *START, f"add={number(UART)},0,0", f"disable={number(UART)}", f"block-ring={UART}",
                f"get={number(UART)}", f"block-line={UART}", f"enable={number(UART)}", f"get={number(UART)}")
    assert (steps[5]["enabled"], steps[5]["pending"], steps[6]["pending"]) == ("0", "0", "yes")
    assert (steps[8]["enabled"], steps[8]["pending"]) == ("1", "1"), "let through again, and nobody has served it yet"


def test_a_line_held_back_by_its_driver_is_served_once_it_is_let_through(run):
    """Its device goes on asking meanwhile: a level line, which only its device drops."""
    steps = run(TREE, *START, f"add={number(UART)},0,0", f"disable={number(UART)}", f"block-ring={UART}",
                f"enable={number(UART)}", f"block-ring={UART}")
    assert (steps[4]["claimed"], steps[4]["ran"], steps[4]["left"]) == ("no", "", "1")
    assert (steps[6]["claimed"], steps[6]["ran"], steps[6]["left"]) == ("yes", f"0:{UART}", "0")


def test_an_unchecked_server_takes_the_guard_off_its_line(run):
    rung, line, attributes = storm(run, rings=STORM_LIMIT // PASSES + 50, flags=UNCHECKED)
    assert (int(rung["rings"]), line["enabled"], int(line["guard"])) == (STORM_LIMIT // PASSES + 50, "yes", 0)
    assert attributes["stormed"] == "0"


def test_without_a_clock_no_line_is_guarded(run):
    rung, line, _ = storm(run, rings=STORM_LIMIT // PASSES + 50, before=("clock=off",))
    assert (int(rung["rings"]), line["enabled"], int(line["guard"])) == (STORM_LIMIT // PASSES + 50, "yes", 0)


@pytest.mark.parametrize("reset, told", [("cold-reboot", "replaced"), ("reset-warning", "handler")])
def test_before_amigaos_restarts_the_modules_lines_are_held_back(run, reset, told):
    """The Pi does not restart with AmigaOS: a line left through would ring before its next server is there."""
    steps = run(TREE, f"block-preset={BLOCK},{ENABLE1},{1 << 9}", *START, f"add={number(UART)},0,0",
                f"add={number(MAILBOX)},0,1", reset, "block-enables")
    assert steps[5][told] == "yes"
    assert [int(steps[6][f"bank.{bank}"], 0) for bank in range(3)] == [0, 1 << 9, 0], "the line of another stays"


def test_without_keyboard_device_a_line_starts_all_the_same(run):
    """The reset guard cannot be installed then. The next line's start tries again."""
    steps = run(TREE, "no-keyboard", *START, f"add={number(UART)},0,0", f"block-line={UART}", "cold-reboot")
    assert (result(steps[3]), steps[4]["enabled"], steps[5]["replaced"]) == (OK, "yes", "no")


def test_a_block_whose_interrupt_goes_to_another_core_gets_no_controller(run):
    """Emu68 makes an interrupt of core 0 the 68k's. The local controller is read, and never written."""
    steps = run(TREE, f"block-preset={LOCAL},{GPU_ROUTING},1", *START, "controllers", "held")
    assert result(steps[2]) == NO_CONTROLLER
    assert (steps[3]["controllers"], steps[4]["level6"]) == ("0", "no")


def test_a_tree_without_68k_addresses_gets_no_controller(run):
    """An older Emu68: the module asks the tree, gets no address and touches no register."""
    steps = run("pi3", *START, "controllers", "map", "held")
    assert result(steps[1]) == NO_CONTROLLER
    assert steps[2]["controllers"] == "0"
    assert (int(steps[3]["block"], 0), int(steps[3]["local"], 0), steps[4]["level6"]) == (0, 0, "no")


def test_on_a_board_with_a_gic_the_module_opens_and_changes_nothing(run):
    steps = run("cm4-guest", "library=bcm2836-armctrl-ic.intc", "controllers", "map", "held")
    assert (steps[0]["opened"], steps[1]["controllers"]) == ("yes", "0")
    assert (int(steps[2]["block"], 0), steps[3]["level6"]) == (0, "no")
