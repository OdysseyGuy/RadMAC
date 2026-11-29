# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

"""RadMAC-1x1 Rev A comprehensive pin-level Cocotb regression.

This suite targets the original Rev A architecture:
  * unsigned 8-bit iterative shift-and-add MAC
  * 16-bit modulo-2^16 accumulator
  * modulo-3 CED
  * checkpoint / rollback and three retries
  * Normal, Protected and Fault-Injection modes
  * GPIO command protocol and two-byte result readback
  * the agreed VALID re-arm update in io_protocol

Only public Tiny Tapeout pins are accessed. No internal DUT hierarchy is read.
The FI matrix includes a Python reference model of the documented Rev A
injection convention; it checks whether a selected injected event should be
noticed by modulo-3 CED, and whether the resulting output should be recovered
or remain residue-neutral. It does not claim complete fault tolerance.

Required RTL interface update:
  io_protocol must have REARM=1 by default (or equivalent logic), with READY
  qualified by armed_q, armed_q cleared on accept, and re-armed only when
  VALID is sampled low while rd_state == RD_IDLE. The top-level project may
  leave REARM unconnected because the module parameter defaults to 1.

Top-level build defaults expected by this suite:
  MAX_RETRIES=3, CHK_PARITY=0, STRICT_CFG=0, FI_IN_NORMAL=0.
"""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer


# =============================================================================
# Pin protocol encodings
# =============================================================================
VALID = 0x80
CLASS_CFG = 0b00 << 5
CLASS_CTRL = 0b01 << 5
CLASS_RESERVED_10 = 0b10 << 5
CLASS_RESERVED_11 = 0b11 << 5

CFG_A = 0x00
CFG_B = 0x01
CFG_ACC_LO = 0x02
CFG_ACC_HI = 0x03
CFG_MODE = 0x04
CFG_FI_TARGET = 0x05
CFG_FI_CYCLE = 0x06
CFG_FI_MASK_LO = 0x07
CFG_FI_MASK_HI = 0x08
CFG_FI_CONTROL = 0x09

CTRL_START = 0x00
CTRL_READ_RESULT = 0x01
CTRL_CLEAR_STATUS = 0x02

MODE_NORMAL = 0b00
MODE_PROTECTED = 0b01
MODE_FAULT_INJECTION = 0b10
MODE_RESERVED = 0b11

STATUS_READY = 1 << 0
STATUS_RETRY_SHIFT = 1
STATUS_RETRY_MASK = 0b11 << STATUS_RETRY_SHIFT
STATUS_RETRY_ACTIVE = 1 << 3
STATUS_ERROR = 1 << 4
STATUS_DONE = 1 << 5
STATUS_BUSY = 1 << 6
STATUS_FATAL = 1 << 7
STATUS_TERMINAL = STATUS_DONE | STATUS_FATAL

CLOCK_PERIOD_NS = 40  # info.yaml: 25 MHz


# =============================================================================
# Basic pin / status helpers
# =============================================================================
def status(dut):
    return int(dut.uo_out.value)


def retry_count(dut):
    return (status(dut) & STATUS_RETRY_MASK) >> STATUS_RETRY_SHIFT


def ready(dut):
    return bool(status(dut) & STATUS_READY)


def busy(dut):
    return bool(status(dut) & STATUS_BUSY)


def bit_is_set(dut, bit):
    return bool(status(dut) & bit)


async def tick(dut, cycles=1):
    """Advance whole rising edges and allow nonblocking assignments to settle."""
    for _ in range(cycles):
        await RisingEdge(dut.clk)
        await Timer(5, unit="ns")


async def setup_dut(dut):
    dut.clk.value = 0
    dut.ena.value = 1
    cocotb.start_soon(Clock(dut.clk, CLOCK_PERIOD_NS, unit="ns").start())
    await reset_dut(dut)


async def reset_dut(dut):
    """Apply the documented synchronous active-low reset."""
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await tick(dut, 3)
    dut.rst_n.value = 1
    await tick(dut, 1)
    assert status(dut) == STATUS_READY, (
        f"reset defaults wrong: expected READY only, got 0x{status(dut):02X}"
    )
    assert int(dut.uio_oe.value) == 0x00, "reset must return uio bus to host" 
    assert int(dut.uio_out.value) == 0x00, "uio_out must be zero after reset"


async def wait_ready(dut, timeout=100):
    for _ in range(timeout):
        if ready(dut):
            return
        await tick(dut)
    raise AssertionError(f"READY timeout, status=0x{status(dut):02X}")


async def wait_terminal(dut, timeout=80):
    for _ in range(timeout):
        st = status(dut)
        if st & STATUS_TERMINAL:
            return st
        await tick(dut)
    raise AssertionError(f"DONE/FATAL timeout, status=0x{status(dut):02X}")


def assert_status_fields(st, *, ready_bit=None, busy_bit=None, done=None,
                          error=None, fatal=None, retry_active=None,
                          retries=None):
    checks = [
        (ready_bit, STATUS_READY, "READY"),
        (busy_bit, STATUS_BUSY, "BUSY"),
        (done, STATUS_DONE, "DONE"),
        (error, STATUS_ERROR, "ERROR_DETECTED"),
        (fatal, STATUS_FATAL, "FATAL"),
        (retry_active, STATUS_RETRY_ACTIVE, "RETRY_ACTIVE"),
    ]
    for expected, mask, name in checks:
        if expected is not None:
            actual = bool(st & mask)
            assert actual == expected, (
                f"{name}: expected {expected}, got {actual}; status=0x{st:02X}"
            )
    if retries is not None:
        actual = (st & STATUS_RETRY_MASK) >> STATUS_RETRY_SHIFT
        assert actual == retries, (
            f"RETRY_COUNT: expected {retries}, got {actual}; status=0x{st:02X}"
        )


def assert_done(st, *, error=False, retries=0):
    assert_status_fields(
        st, ready_bit=True, busy_bit=False, done=True, error=error,
        fatal=False, retry_active=False, retries=retries,
    )


def expected_mac(a, b, acc0):
    return (int(acc0) + int(a) * int(b)) & 0xFFFF


# =============================================================================
# Host command helpers
# =============================================================================
async def send_byte_transaction(dut, control_byte, data_byte=0, *, wait=True):
    """One VALID assertion, followed by a clocked VALID-low re-arm sample."""
    if wait:
        await wait_ready(dut)
    dut.ui_in.value = data_byte & 0xFF
    dut.uio_in.value = control_byte & 0xFF
    await tick(dut)                  # command acceptance edge, if READY
    dut.uio_in.value = 0             # host releases VALID
    await tick(dut)                  # low sample; RD_IDLE re-arms the interface


async def send_pulse_while_not_ready(dut, control_byte, data_byte=0):
    """Present one-cycle VALID pulse while READY is low; then release it."""
    assert not ready(dut), "test precondition: interface must not be READY"
    dut.ui_in.value = data_byte & 0xFF
    dut.uio_in.value = control_byte & 0xFF
    await tick(dut)
    dut.uio_in.value = 0
    await tick(dut)


async def write_cfg(dut, address, value):
    await send_byte_transaction(dut, VALID | CLASS_CFG | (address & 0x1F), value)


async def issue_control(dut, opcode):
    await send_byte_transaction(dut, VALID | CLASS_CTRL | (opcode & 0x1F), 0)


async def configure_mac(dut, a, b, acc0, mode):
    await write_cfg(dut, CFG_A, a)
    await write_cfg(dut, CFG_B, b)
    await write_cfg(dut, CFG_ACC_LO, acc0 & 0xFF)
    await write_cfg(dut, CFG_ACC_HI, (acc0 >> 8) & 0xFF)
    await write_cfg(dut, CFG_MODE, mode)


async def configure_fi(dut, target, cycle, mask, control=0x01):
    await write_cfg(dut, CFG_FI_TARGET, target)
    await write_cfg(dut, CFG_FI_CYCLE, cycle)
    await write_cfg(dut, CFG_FI_MASK_LO, mask & 0xFF)
    await write_cfg(dut, CFG_FI_MASK_HI, (mask >> 8) & 0xFF)
    await write_cfg(dut, CFG_FI_CONTROL, control)


async def start_operation(dut):
    await wait_ready(dut)
    dut.ui_in.value = 0
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_START
    await tick(dut)                  # E0 START accepted
    dut.uio_in.value = 0
    await tick(dut)                  # host VALID-low; also allows first RUN edge


async def start_and_wait(dut, timeout=80):
    await start_operation(dut)
    return await wait_terminal(dut, timeout)


async def read_result(dut, *, stale_read_command=False):
    """Read result low then high; emulate shared-pad feedback during output."""
    await wait_ready(dut)
    dut.ui_in.value = 0
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_READ_RESULT
    await tick(dut)                  # READ accepted -> RD_GAP
    assert int(dut.uio_oe.value) == 0x00
    assert int(dut.uio_out.value) == 0x00
    assert busy(dut) and not ready(dut), "incorrect status during RD_GAP"

    dut.uio_in.value = 0
    await tick(dut)                  # RD_LO
    assert int(dut.uio_oe.value) == 0xFF
    assert busy(dut) and not ready(dut), "incorrect status during RD_LO"
    low = int(dut.uio_out.value)
    dut.uio_in.value = low           # physical pad feedback while chip drives

    await tick(dut)                  # RD_HI
    assert int(dut.uio_oe.value) == 0xFF
    assert busy(dut) and not ready(dut), "incorrect status during RD_HI"
    high = int(dut.uio_out.value)
    dut.uio_in.value = high

    await tick(dut)                  # RD_TURN
    assert int(dut.uio_oe.value) == 0x00
    assert int(dut.uio_out.value) == 0x00
    assert busy(dut) and not ready(dut), "incorrect status during RD_TURN"

    if stale_read_command:
        dut.uio_in.value = VALID | CLASS_CTRL | CTRL_READ_RESULT
    else:
        dut.uio_in.value = 0

    await tick(dut)                  # RD_IDLE, but previous state was RD_TURN
    assert not busy(dut)
    assert not ready(dut), "interface must wait for a VALID-low sample in RD_IDLE"

    if stale_read_command:
        await tick(dut)              # stale VALID must not start another read
        assert not busy(dut)
        assert int(dut.uio_oe.value) == 0x00
        assert not ready(dut)
        dut.uio_in.value = 0

    await tick(dut)                  # VALID low sampled in RD_IDLE
    await wait_ready(dut)
    return (high << 8) | low


async def run_mac_case(dut, a, b, acc0, mode, *, expected=None):
    await configure_mac(dut, a, b, acc0, mode)
    st = await start_and_wait(dut)
    assert_done(st)
    got = await read_result(dut)
    exp = expected_mac(a, b, acc0) if expected is None else expected
    assert got == exp, (
        f"MAC mismatch A={a}, B={b}, ACC0=0x{acc0:04X}: "
        f"expected 0x{exp:04X}, got 0x{got:04X}"
    )
    return st


# =============================================================================
# Software model of the frozen Rev A fault-injection convention
# =============================================================================
def residue3(value):
    return int(value) % 3


def model_one_shot_injection(a, b, acc0, target, cycle, mask):
    """Return (faulty_result, ced_mismatch) for one injected attempt.

    Mirrors the documented *physical working-register bit* convention:
      target 0: mcand[7:0] D path
      target 1: mult[7:0] D path
      target 2: acc[7:0] D path
      target 3: acc[15:8] D path
      target 4: expected-residue register D path / CHECK comb
      target 5: wrap D path / actual-residue and wrap CHECK comb
    """
    mcand = a & 0xFF
    mult = b & 0xFF
    acc = acc0 & 0xFFFF
    wrap_seen = 0
    r_expected_work = (residue3(acc0) + residue3(a) * residue3(b)) % 3

    for iteration in range(8):
        partial = mcand if (mult & 1) else 0
        total = acc + partial
        carry = 1 if total > 0xFFFF else 0
        acc_next = total & 0xFFFF

        inj_acc = 0
        if target == 2 and cycle == iteration:
            inj_acc = mask & 0x00FF
        elif target == 3 and cycle == iteration:
            inj_acc = mask & 0xFF00

        if target == 0 and cycle == iteration:
            inj_a = mask & 0x00FF
        else:
            inj_a = 0
        if target == 1 and cycle == iteration:
            inj_b = mask & 0x00FF
        else:
            inj_b = 0

        if target == 4 and cycle == iteration:
            r_expected_work ^= (mask & 0x03)

        inj_wrap = 1 if (target == 5 and cycle == iteration and (mask & 0x04)) else 0

        acc = acc_next ^ inj_acc
        mcand = ((mcand << 1) & 0xFFFF) ^ inj_a
        mult = ((mult >> 1) & 0xFF) ^ inj_b
        wrap_seen = (wrap_seen | carry) ^ inj_wrap

    # CHECK-cycle combinational injection (FI_CYCLE == 8).
    exp_eff = r_expected_work
    act_eff = residue3(acc)
    wrap_eff = wrap_seen
    if cycle == 8:
        if target == 4:
            exp_eff ^= (mask & 0x03)
        elif target == 5:
            act_eff ^= (mask & 0x03)
            if mask & 0x04:
                wrap_eff ^= 1

    exp_invalid = (exp_eff == 0x03)
    act_invalid = (act_eff == 0x03)
    exp_value = (exp_eff - wrap_eff) % 3
    mismatch = exp_invalid or act_invalid or (act_eff != exp_value)
    return acc, bool(mismatch)


async def run_fi_model_case(dut, a, b, acc0, target, cycle, mask):
    """Run one-shot FI case and compare status/result against the FI model."""
    await reset_dut(dut)
    await configure_mac(dut, a, b, acc0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target, cycle, mask, control=0x01)

    faulty_result, mismatch = model_one_shot_injection(
        a, b, acc0, target, cycle, mask
    )
    st = await start_and_wait(dut, timeout=60)
    expected_retries = 1 if mismatch else 0
    assert_done(st, error=mismatch, retries=expected_retries)

    got = await read_result(dut)
    expected_after_recovery = expected_mac(a, b, acc0) if mismatch else faulty_result
    assert got == expected_after_recovery, (
        f"FI mismatch target={target} cycle={cycle} mask=0x{mask:04X}: "
        f"model mismatch={mismatch}, expected output=0x{expected_after_recovery:04X}, "
        f"got=0x{got:04X}"
    )
    return mismatch, faulty_result


async def run_fi_model_case_preconfigured(dut, a, b, acc0, target, cycle, mask):
    """Run FI using already-programmed target/cycle/control; update mask only."""
    await write_cfg(dut, CFG_FI_MASK_LO, mask & 0xFF)
    await write_cfg(dut, CFG_FI_MASK_HI, (mask >> 8) & 0xFF)
    faulty_result, mismatch = model_one_shot_injection(
        a, b, acc0, target, cycle, mask
    )
    st = await start_and_wait(dut, timeout=60)
    assert_done(st, error=mismatch, retries=(1 if mismatch else 0))
    got = await read_result(dut)
    expected_after_recovery = expected_mac(a, b, acc0) if mismatch else faulty_result
    assert got == expected_after_recovery, (
        f"FI target={target} cycle={cycle} mask=0x{mask:04X}: "
        f"model mismatch={mismatch}, expected 0x{expected_after_recovery:04X}, "
        f"got 0x{got:04X}"
    )
    return mismatch, faulty_result


# =============================================================================
# 1. Reset, idle pins and default configuration
# =============================================================================
@cocotb.test()
async def test_01_reset_defaults_and_zero_mac(dut):
    await setup_dut(dut)
    assert_status_fields(status(dut), ready_bit=True, busy_bit=False, done=False,
                         error=False, fatal=False, retry_active=False, retries=0)
    st = await start_and_wait(dut)
    assert_done(st)
    assert await read_result(dut) == 0
    await reset_dut(dut)


# =============================================================================
# 2. Directed arithmetic boundaries
# =============================================================================
@cocotb.test()
async def test_02_normal_mac_directed_boundaries(dut):
    await setup_dut(dut)
    vectors = [
        (0x00, 0x00, 0x0000),
        (0x00, 0xFF, 0xFFFF),
        (0xFF, 0x00, 0xA55A),
        (0x01, 0x01, 0x0000),
        (0xFF, 0x01, 0x00FF),
        (0xFF, 0xFF, 0x0000),
        (0xFF, 0xFF, 0xFFFF),
        (0x80, 0x02, 0x7FFF),
        (0x7F, 0x7F, 0x8000),
        (0x55, 0xAA, 0xFF00),
        (0xAA, 0x55, 0x00FF),
        (0xFE, 0x03, 0xFFF1),
        (0x11, 0x13, 0x8000),
        (0x01, 0xFF, 0xFF00),
        (0xFF, 0x02, 0xFFFE),
    ]
    for a, b, acc0 in vectors:
        await run_mac_case(dut, a, b, acc0, MODE_NORMAL)


# =============================================================================
# 3. Broad operand sweep: every A value across representative B values
# =============================================================================
@cocotb.test()
async def test_03_normal_mac_all_A_values_representative_B_and_accumulators(dut):
    """Sweep all 256 A values for B={0,1,0x55,0xAA,0xFF}, ACC0={0,FFFF}."""
    await setup_dut(dut)
    for b in (0x00, 0x01, 0x55, 0xAA, 0xFF):
        for acc0 in (0x0000, 0xFFFF):
            for a in range(256):
                await run_mac_case(dut, a, b, acc0, MODE_NORMAL)


# =============================================================================
# 4. Deterministic randomized normal arithmetic
# =============================================================================
@cocotb.test()
async def test_04_normal_mac_randomized(dut):
    await setup_dut(dut)
    rng = random.Random(0x5241444D)
    for _ in range(160):
        a = rng.randrange(256)
        b = rng.randrange(256)
        acc0 = rng.randrange(65536)
        await run_mac_case(dut, a, b, acc0, MODE_NORMAL)


# =============================================================================
# 5. Protected-mode arithmetic and all modulo-3 operand residues
# =============================================================================
@cocotb.test()
async def test_05_protected_mac_residue_classes_and_randomized(dut):
    await setup_dut(dut)
    # Exercise A, B and ACC0 residue classes {0,1,2}; use representative values
    # with each residue, including byte/word boundaries.
    vals8 = {0: (0, 3, 255), 1: (1, 4, 253), 2: (2, 5, 254)}
    vals16 = {0: (0, 3, 65535), 1: (1, 4, 65533), 2: (2, 5, 65534)}
    for ra in range(3):
        for rb in range(3):
            for racc in range(3):
                a = vals8[ra][(ra + rb) % 3]
                b = vals8[rb][(rb + racc) % 3]
                acc0 = vals16[racc][(ra + 2 * rb) % 3]
                st = await run_mac_case(dut, a, b, acc0, MODE_PROTECTED)
                assert not (st & STATUS_ERROR)

    rng = random.Random(0xCED003)
    for _ in range(128):
        a = rng.randrange(256)
        b = rng.randrange(256)
        acc0 = rng.randrange(65536)
        st = await run_mac_case(dut, a, b, acc0, MODE_PROTECTED)
        assert not (st & STATUS_ERROR), "clean Protected operation flagged an error"
        assert retry_count(dut) == 0


# =============================================================================
# 6. Exact normal / protected completion latency and busy/status transitions
# =============================================================================
@cocotb.test()
async def test_06_exact_normal_and_protected_latency(dut):
    await setup_dut(dut)

    async def measure(mode, expected_edge):
        await configure_mac(dut, 7, 11, 0x0123, mode)
        await wait_ready(dut)
        dut.ui_in.value = 0
        dut.uio_in.value = VALID | CLASS_CTRL | CTRL_START
        await tick(dut)              # E0
        dut.uio_in.value = 0
        # VALID-low is sampled during the first RUN interval; READY remains low
        # because the core is busy.
        for edge in range(1, expected_edge):
            await tick(dut)
            assert not (status(dut) & STATUS_DONE), f"DONE early at E{edge}"
            assert busy(dut), f"BUSY low early at E{edge}"
            assert not ready(dut), f"READY high while executing at E{edge}"
        await tick(dut)
        st = status(dut)
        assert_done(st)
        assert not (st & STATUS_FATAL)

    await measure(MODE_NORMAL, 8)
    await read_result(dut)
    await measure(MODE_PROTECTED, 9)
    await read_result(dut)


# =============================================================================
# 7. Independent configuration byte-lane and register retention
# =============================================================================
@cocotb.test()
async def test_07_configuration_register_byte_lane_independence(dut):
    await setup_dut(dut)
    await write_cfg(dut, CFG_A, 0x12)
    await write_cfg(dut, CFG_B, 0x34)
    await write_cfg(dut, CFG_ACC_HI, 0xAB)
    await write_cfg(dut, CFG_ACC_LO, 0xCD)
    await write_cfg(dut, CFG_ACC_LO, 0xEF)  # must not alter high byte
    await write_cfg(dut, CFG_MODE, MODE_NORMAL)
    exp = expected_mac(0x12, 0x34, 0xABEF)
    st = await start_and_wait(dut)
    assert_done(st)
    assert await read_result(dut) == exp

    await write_cfg(dut, CFG_ACC_HI, 0x56)  # must not alter low byte
    st = await start_and_wait(dut)
    assert_done(st)
    assert await read_result(dut) == expected_mac(0x12, 0x34, 0x56EF)


# =============================================================================
# 8. Reserved addresses, classes and control opcodes are no-ops
# =============================================================================
@cocotb.test()
async def test_08_all_reserved_classes_addresses_and_control_opcodes(dut):
    await setup_dut(dut)
    await configure_mac(dut, 3, 7, 0x1200, MODE_NORMAL)

    # Reserved configuration addresses 0x0A..0x1F.
    for address in range(0x0A, 0x20):
        await send_byte_transaction(dut, VALID | CLASS_CFG | address,
                                    (address * 13) & 0xFF)
        assert not busy(dut)
        assert not (status(dut) & (STATUS_DONE | STATUS_ERROR | STATUS_FATAL))

    # Reserved control opcodes 0x03..0x1F.
    for opcode in range(0x03, 0x20):
        await send_byte_transaction(dut, VALID | CLASS_CTRL | opcode, opcode)
        assert not busy(dut)
        assert not (status(dut) & (STATUS_DONE | STATUS_ERROR | STATUS_FATAL))

    # Both reserved command classes, every 5-bit code.
    for command_class in (CLASS_RESERVED_10, CLASS_RESERVED_11):
        for code in range(32):
            await send_byte_transaction(dut, VALID | command_class | code,
                                        (code * 7) & 0xFF)
            assert not busy(dut)

    st = await start_and_wait(dut)
    assert_done(st)
    assert await read_result(dut) == expected_mac(3, 7, 0x1200)


# =============================================================================
# 9. Invalid MODE=11 is stored but START is rejected
# =============================================================================
@cocotb.test()
async def test_09_reserved_mode_rejects_start_then_valid_mode_runs(dut):
    await setup_dut(dut)
    await configure_mac(dut, 9, 11, 0x0100, MODE_RESERVED)
    await issue_control(dut, CTRL_START)
    st = status(dut)
    assert_status_fields(st, ready_bit=True, busy_bit=False, done=False,
                         error=False, fatal=False, retries=0)

    await write_cfg(dut, CFG_MODE, MODE_NORMAL)
    st = await start_and_wait(dut)
    assert_done(st)
    assert await read_result(dut) == expected_mac(9, 11, 0x0100)


# =============================================================================
# 10. VALID re-arm: each accepted command assertion is consumed only once
# =============================================================================
@cocotb.test()
async def test_10_valid_rearm_for_configuration_and_control_commands(dut):
    await setup_dut(dut)

    # Held configuration VALID: data changes but only the first value is stored.
    await wait_ready(dut)
    dut.ui_in.value = 0x09
    dut.uio_in.value = VALID | CLASS_CFG | CFG_A
    await tick(dut)
    assert not ready(dut)
    dut.ui_in.value = 0x0D
    await tick(dut, 4)
    assert not ready(dut)
    dut.uio_in.value = 0
    await tick(dut)
    assert ready(dut)

    await write_cfg(dut, CFG_B, 7)
    await write_cfg(dut, CFG_ACC_LO, 0)
    await write_cfg(dut, CFG_ACC_HI, 0)
    await write_cfg(dut, CFG_MODE, MODE_NORMAL)

    # Held START, then change opcode while VALID remains high. START must not be
    # accepted again and CLEAR_STATUS must not be interpreted as a new command.
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_START
    dut.ui_in.value = 0
    await tick(dut)
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_START
    st = await wait_terminal(dut)
    assert st & STATUS_DONE
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_CLEAR_STATUS
    await tick(dut, 3)
    assert status(dut) & STATUS_DONE, "held VALID caused unintended CLEAR_STATUS"
    assert not busy(dut)
    assert not ready(dut)
    dut.uio_in.value = 0
    await tick(dut)
    await wait_ready(dut)
    assert await read_result(dut) == 0x003F, "held CFG changed operand A after first write"


# =============================================================================
# 11. One-cycle commands while BUSY are dropped, not queued
# =============================================================================
@cocotb.test()
async def test_11_commands_pulsed_while_busy_are_ignored(dut):
    await setup_dut(dut)
    # Use a one-shot checker fault to extend execution through the retry path
    # (18 cycles), leaving enough BUSY time for all five two-edge command pulses.
    await configure_mac(dut, 2, 3, 0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=5, cycle=8, mask=1, control=0x01)
    await start_operation(dut)
    assert busy(dut) and not ready(dut)

    # The VALID-low sample after START re-armed the input while core is busy.
    # These are one-edge pulses; each must be dropped because READY=0.
    busy_commands = [
        (VALID | CLASS_CFG | CFG_A, 0x63),
        (VALID | CLASS_CTRL | CTRL_START, 0),
        (VALID | CLASS_CTRL | CTRL_READ_RESULT, 0),
        (VALID | CLASS_CTRL | CTRL_CLEAR_STATUS, 0),
        (VALID | CLASS_CFG | CFG_FI_CONTROL, 0x03),
    ]
    for control, data in busy_commands:
        await send_pulse_while_not_ready(dut, control, data)
        assert busy(dut), "BUSY command pulse disturbed active operation"
        assert not ready(dut)

    st = await wait_terminal(dut)
    assert_done(st, error=True, retries=1)
    assert await read_result(dut) == 6, "busy command changed config or interrupted MAC"


# =============================================================================
# 12. READ_RESULT gating before DONE, during BUSY and in FATAL
# =============================================================================
@cocotb.test()
async def test_12_read_result_gating_before_done_during_busy_and_fatal(dut):
    await setup_dut(dut)

    # Before DONE: command is consumed but must not start the readback FSM.
    await issue_control(dut, CTRL_READ_RESULT)
    assert int(dut.uio_oe.value) == 0
    assert not busy(dut)
    assert not (status(dut) & STATUS_DONE)

    # During execution: a one-edge read request is ignored.
    await configure_mac(dut, 5, 9, 0, MODE_NORMAL)
    await start_operation(dut)
    await send_pulse_while_not_ready(dut, VALID | CLASS_CTRL | CTRL_READ_RESULT)
    assert int(dut.uio_oe.value) == 0
    st = await wait_terminal(dut)
    assert_done(st)
    assert int(dut.uio_oe.value) == 0

    # FATAL: READ_RESULT is rejected because core_fatal blocks rd_go.
    await reset_dut(dut)
    await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=5, cycle=8, mask=1, control=0x03)
    st = await start_and_wait(dut, timeout=60)
    assert st & STATUS_FATAL
    await issue_control(dut, CTRL_READ_RESULT)
    assert status(dut) & STATUS_FATAL
    assert int(dut.uio_oe.value) == 0
    assert not busy(dut)


# =============================================================================
# 13. Readback data patterns and ownership
# =============================================================================
@cocotb.test()
async def test_13_readback_byte_patterns_and_repeated_reads(dut):
    await setup_dut(dut)
    patterns = [
        0x0000, 0x0001, 0x00FF, 0xFF00, 0xFFFF,
        0x7F80, 0x807F, 0x80FF, 0xFF80, 0x5555,
        0xAAAA, 0x1234, 0xABCD, 0x0100, 0x0080,
    ]
    for word in patterns:
        await configure_mac(dut, 0, 0, word, MODE_NORMAL)
        st = await start_and_wait(dut)
        assert_done(st)
        assert await read_result(dut) == word
        # READ_RESULT must not clear DONE; a second read should return same data.
        assert status(dut) & STATUS_DONE
        assert await read_result(dut) == word


# =============================================================================
# 14. Readback reset aborts each FSM phase and releases the bus
# =============================================================================
@cocotb.test()
async def test_14_reset_during_every_readback_phase(dut):
    await setup_dut(dut)
    phases = ("RD_GAP", "RD_LO", "RD_HI", "RD_TURN")
    for target_phase in phases:
        await reset_dut(dut)
        await configure_mac(dut, 0, 0, 0xA55A, MODE_NORMAL)
        st = await start_and_wait(dut)
        assert_done(st)
        await wait_ready(dut)
        dut.uio_in.value = VALID | CLASS_CTRL | CTRL_READ_RESULT
        await tick(dut)              # RD_GAP
        dut.uio_in.value = 0
        if target_phase != "RD_GAP":
            await tick(dut)          # RD_LO
        if target_phase in ("RD_HI", "RD_TURN"):
            await tick(dut)          # RD_HI
        if target_phase == "RD_TURN":
            await tick(dut)          # RD_TURN
        assert int(dut.uio_oe.value) == (0xFF if target_phase in ("RD_LO", "RD_HI") else 0)
        await reset_dut(dut)
        assert int(dut.uio_oe.value) == 0
        assert int(dut.uio_out.value) == 0


# =============================================================================
# 15. Status stickiness, CLEAR_STATUS, and new START
# =============================================================================
@cocotb.test()
async def test_15_status_sticky_clear_and_new_start_semantics(dut):
    await setup_dut(dut)
    await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=5, cycle=8, mask=1, control=1)
    st = await start_and_wait(dut)
    assert_done(st, error=True, retries=1)
    assert await read_result(dut) == 2
    st = status(dut)
    assert st & STATUS_DONE and st & STATUS_ERROR
    assert retry_count(dut) == 1

    # Clear FI before the next new START. New START itself clears old flags.
    await write_cfg(dut, CFG_FI_CONTROL, 0)
    await start_operation(dut)
    st = status(dut)
    assert not (st & (STATUS_DONE | STATUS_ERROR))
    assert retry_count(dut) == 0
    st = await wait_terminal(dut)
    assert_done(st)
    assert await read_result(dut) == 2

    await issue_control(dut, CTRL_CLEAR_STATUS)
    st = status(dut)
    assert_status_fields(st, ready_bit=True, busy_bit=False, done=False,
                         error=False, fatal=False, retry_active=False, retries=0)


# =============================================================================
# 16. Held CLEAR_STATUS is not replayed as another command
# =============================================================================
@cocotb.test()
async def test_16_held_clear_status_requires_new_valid_assertion(dut):
    await setup_dut(dut)
    await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=5, cycle=8, mask=1, control=1)
    st = await start_and_wait(dut)
    assert_done(st, error=True, retries=1)

    await wait_ready(dut)
    dut.ui_in.value = 0
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_CLEAR_STATUS
    await tick(dut)
    st = status(dut)
    assert not (st & (STATUS_DONE | STATUS_ERROR))
    assert not ready(dut)

    # Change the command code while VALID remains high. This must not launch START.
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_START
    await tick(dut, 3)
    assert not busy(dut)
    assert not (status(dut) & STATUS_DONE)
    assert not ready(dut)

    dut.uio_in.value = 0
    await tick(dut)
    assert ready(dut)


# =============================================================================
# 17. One-shot CED fault recovers exactly at E18; persistent fault reaches E36
# =============================================================================
@cocotb.test()
async def test_17_one_shot_and_persistent_recovery_exact_latency(dut):
    await setup_dut(dut)

    # One-shot actual-residue corruption in CHECK: mismatch at E9, clean retry,
    # and commit at E18.
    await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=5, cycle=8, mask=1, control=1)
    await wait_ready(dut)
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_START
    await tick(dut)                  # E0
    dut.uio_in.value = 0
    for edge in range(1, 18):
        await tick(dut)
        assert not (status(dut) & STATUS_DONE), f"one-shot DONE early at E{edge}"
        assert not (status(dut) & STATUS_FATAL)
        if edge == 9:
            assert retry_count(dut) == 1
            assert status(dut) & STATUS_ERROR
            assert status(dut) & STATUS_RETRY_ACTIVE
    await tick(dut)                  # E18
    assert_done(status(dut), error=True, retries=1)
    assert await read_result(dut) == 2

    # Persistent identical CHECK fault is injected on all four attempts.
    await reset_dut(dut)
    await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=5, cycle=8, mask=1, control=3)
    await wait_ready(dut)
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_START
    await tick(dut)                  # E0
    dut.uio_in.value = 0
    checkpoints = {9: 1, 18: 2, 27: 3}
    for edge in range(1, 36):
        await tick(dut)
        assert not (status(dut) & STATUS_FATAL), f"FATAL early at E{edge}"
        assert not (status(dut) & STATUS_DONE), f"DONE early at E{edge}"
        if edge in checkpoints:
            assert retry_count(dut) == checkpoints[edge]
            assert status(dut) & STATUS_ERROR
            assert status(dut) & STATUS_RETRY_ACTIVE
    await tick(dut)                  # E36
    st = status(dut)
    assert_status_fields(st, ready_bit=True, busy_bit=False, done=False,
                         error=True, fatal=True, retry_active=False, retries=3)


# =============================================================================
# 18. FATAL policy: sticky, CLEAR ignored, START/READ rejected, config allowed
# =============================================================================
@cocotb.test()
async def test_18_fatal_policy_and_configuration_writes(dut):
    await setup_dut(dut)
    await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=5, cycle=8, mask=1, control=3)
    st = await start_and_wait(dut, timeout=60)
    assert st & STATUS_FATAL

    await issue_control(dut, CTRL_CLEAR_STATUS)
    st = status(dut)
    assert st & STATUS_FATAL and st & STATUS_ERROR
    assert retry_count(dut) == 3

    # Config writes are accepted in FATAL because READY is specified high there.
    await write_cfg(dut, CFG_A, 0x12)
    await write_cfg(dut, CFG_B, 0x03)
    await issue_control(dut, CTRL_START)
    st = status(dut)
    assert st & STATUS_FATAL
    assert not (st & (STATUS_DONE | STATUS_BUSY))

    await issue_control(dut, CTRL_READ_RESULT)
    assert int(dut.uio_oe.value) == 0
    assert status(dut) & STATUS_FATAL

    await reset_dut(dut)


# =============================================================================
# 19. Reset at every active MAC execution offset
# =============================================================================
@cocotb.test()
async def test_19_reset_during_each_mac_iteration_window(dut):
    await setup_dut(dut)
    for offset in range(8):
        await reset_dut(dut)
        await configure_mac(dut, 0xFF, 0xFE, 0xFFFF, MODE_PROTECTED)
        await wait_ready(dut)
        dut.uio_in.value = VALID | CLASS_CTRL | CTRL_START
        dut.ui_in.value = 0
        await tick(dut)              # E0
        dut.uio_in.value = 0
        if offset:
            await tick(dut, offset)
        assert busy(dut), f"expected active operation at reset offset {offset}"
        await reset_dut(dut)
        assert status(dut) == STATUS_READY

    # Reset during CHECK (after the eighth iteration, before the E9 decision).
    await reset_dut(dut)
    await configure_mac(dut, 0x55, 0xAA, 0xFFFF, MODE_PROTECTED)
    await wait_ready(dut)
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_START
    dut.ui_in.value = 0
    await tick(dut)                  # E0
    dut.uio_in.value = 0
    await tick(dut, 8)                # E1..E8; now in S_CHECK
    assert busy(dut), "expected BUSY in protected CHECK phase"
    await reset_dut(dut)

    # Reset during a recovery attempt after a detected one-shot mismatch.
    await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=5, cycle=8, mask=1, control=1)
    await wait_ready(dut)
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_START
    await tick(dut)                  # E0
    dut.uio_in.value = 0
    await tick(dut, 9)                # E1..E9; retry 1 has started
    assert retry_count(dut) == 1
    assert status(dut) & STATUS_RETRY_ACTIVE
    await reset_dut(dut)

    st = await start_and_wait(dut)
    assert_done(st)
    assert await read_result(dut) == 0


# =============================================================================
# 20. FI targets 0/1: exhaustive 8-bit mask space for every RUN cycle
# =============================================================================
@cocotb.test()
async def test_20_fi_multiplicand_multiplier_all_masks_all_cycles(dut):
    """Targets 0/1: 256 masks x 8 RUN cycles per target, plus CHECK no-op."""
    await setup_dut(dut)
    a, b, acc0 = 0xA5, 0xD3, 0x1357
    await configure_mac(dut, a, b, acc0, MODE_FAULT_INJECTION)
    await write_cfg(dut, CFG_FI_CONTROL, 0x01)  # one-shot
    await write_cfg(dut, CFG_FI_MASK_HI, 0)

    for target in (0, 1):
        await write_cfg(dut, CFG_FI_TARGET, target)
        for cycle in range(8):
            await write_cfg(dut, CFG_FI_CYCLE, cycle)
            for mask in range(256):
                await run_fi_model_case_preconfigured(
                    dut, a, b, acc0, target, cycle, mask
                )
        # D-path targets have no event in CHECK cycle 8.
        await write_cfg(dut, CFG_FI_CYCLE, 8)
        await run_fi_model_case_preconfigured(dut, a, b, acc0, target, 8, 0xFF)


# =============================================================================
# 21. FI targets 2/3: exhaustive 8-bit mask space for every RUN cycle
# =============================================================================
@cocotb.test()
async def test_21_fi_accumulator_all_masks_all_cycles(dut):
    """Targets 2/3: all 256 selected-byte masks x 8 RUN cycles per target."""
    await setup_dut(dut)
    a, b, acc0 = 0x25, 0xB7, 0x7F31
    await configure_mac(dut, a, b, acc0, MODE_FAULT_INJECTION)
    await write_cfg(dut, CFG_FI_CONTROL, 0x01)

    for target in (2, 3):
        await write_cfg(dut, CFG_FI_TARGET, target)
        for cycle in range(8):
            await write_cfg(dut, CFG_FI_CYCLE, cycle)
            for mask_byte in range(256):
                mask = mask_byte if target == 2 else (mask_byte << 8)
                await run_fi_model_case_preconfigured(
                    dut, a, b, acc0, target, cycle, mask
                )
        # Accumulator targets have no event in CHECK cycle 8.
        await write_cfg(dut, CFG_FI_CYCLE, 8)
        await run_fi_model_case_preconfigured(dut, a, b, acc0, target, 8, 0xFFFF)

# =============================================================================
# 22. FI target 4/5 checker-state masks across RUN and CHECK cycles
# =============================================================================
@cocotb.test()
async def test_22_fi_expected_actual_residue_and_wrap_masks_all_cycles(dut):
    await setup_dut(dut)
    a, b, acc0 = 0x31, 0x59, 0xFF20

    # Target 4 has a two-bit mask. Sweep all four encodings for cycles 0..8.
    for cycle in range(9):
        for mask in range(4):
            await run_fi_model_case(dut, a, b, acc0, 4, cycle, mask)

    # Target 5 uses mask[2] for wrap and mask[1:0] for actual residue. Sweep
    # all eight possible masks over all eight RUN cycles and the CHECK cycle.
    for cycle in range(9):
        for mask in range(8):
            await run_fi_model_case(dut, a, b, acc0, 5, cycle, mask)


# =============================================================================
# 23. FI gating, disabled mode, reserved targets and reserved cycles
# =============================================================================
@cocotb.test()
async def test_23_fi_gating_reserved_targets_and_cycles(dut):
    await setup_dut(dut)
    clean_cases = []

    # FI disabled in FI mode.
    clean_cases.append((MODE_FAULT_INJECTION, 5, 8, 0x0001, 0x00))
    # Persistent bit set while enable is clear must still leave FI disabled.
    clean_cases.append((MODE_FAULT_INJECTION, 5, 8, 0x0001, 0x02))
    # FI enable asserted but not in the FI operating mode.
    clean_cases.append((MODE_NORMAL, 5, 8, 0x0001, 0x01))
    clean_cases.append((MODE_PROTECTED, 5, 8, 0x0001, 0x01))
    # Reserved targets 6 and 7, every supported event phase.
    for target in (6, 7):
        for cycle in range(9):
            clean_cases.append((MODE_FAULT_INJECTION, target, cycle, 0xFFFF, 0x01))
    # Reserved cycles 9..15 for every implemented target.
    for target in range(6):
        for cycle in range(9, 16):
            clean_cases.append((MODE_FAULT_INJECTION, target, cycle, 0xFFFF, 0x01))

    for mode, target, cycle, mask, control in clean_cases:
        await reset_dut(dut)
        await configure_mac(dut, 0, 0, 0, mode)
        await configure_fi(dut, target, cycle, mask, control)
        st = await start_and_wait(dut)
        assert_done(st, error=False, retries=0)
        assert await read_result(dut) == 0


# =============================================================================
# 24. FI_CONTROL reserved bits reject the entire write, preserving old setting
# =============================================================================
@cocotb.test()
async def test_24_fi_control_reserved_bits_reject_write_entirely(dut):
    await setup_dut(dut)
    for reserved_bit in range(2, 8):
        await reset_dut(dut)
        await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
        await configure_fi(dut, target=5, cycle=8, mask=1, control=0x01)
        # The invalid write must be ignored, not interpreted as enable=0 or
        # persistent=1. Existing one-shot enable therefore remains programmed.
        await write_cfg(dut, CFG_FI_CONTROL, (1 << reserved_bit) | 0x00)
        st = await start_and_wait(dut)
        assert_done(st, error=True, retries=1)
        assert await read_result(dut) == 2

        # Repeat with VALID control bit 0 set alongside the reserved bit; it is
        # still an invalid write and must not partially update the control reg.
        await reset_dut(dut)
        await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
        await configure_fi(dut, target=5, cycle=8, mask=1, control=0x01)
        await write_cfg(dut, CFG_FI_CONTROL, (1 << reserved_bit) | 0x01)
        st = await start_and_wait(dut)
        assert_done(st, error=True, retries=1)
        assert await read_result(dut) == 2


# =============================================================================
# 25. FI register field truncation and mask-byte independence
# =============================================================================
@cocotb.test()
async def test_25_fi_target_cycle_and_mask_field_mapping(dut):
    await setup_dut(dut)

    # Target field stores wdata[2:0]; cycle stores wdata[3:0]. Upper bits are
    # ignored. Target 5 and cycle 8 must still be selected by 0xFD and 0xF8.
    await reset_dut(dut)
    await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
    await write_cfg(dut, CFG_FI_TARGET, 0xFD)  # low 3 bits = 5
    await write_cfg(dut, CFG_FI_CYCLE, 0xF8)   # low 4 bits = 8
    await write_cfg(dut, CFG_FI_MASK_LO, 0x01)
    await write_cfg(dut, CFG_FI_MASK_HI, 0x00)
    await write_cfg(dut, CFG_FI_CONTROL, 0x01)
    st = await start_and_wait(dut)
    assert_done(st, error=True, retries=1)
    assert await read_result(dut) == 2

    # Target 3 uses only mask[15:8], not mask[7:0]. Low-byte-only mask must not
    # inject into accumulator high byte.
    await reset_dut(dut)
    await configure_mac(dut, 0, 0, 0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=3, cycle=0, mask=0x0001, control=1)
    st = await start_and_wait(dut)
    assert_done(st, error=False, retries=0)
    assert await read_result(dut) == 0

    # The corresponding high-byte mask bit is connected and should be modeled.
    await run_fi_model_case(dut, 0, 0, 0, 3, 0, 0x0100)

    # Unconnected mask bits are ignored for their respective targets: high mask
    # byte for targets 0/1/2, low mask byte for target 3, and bits above [1:0]
    # or [2:0] for checker targets 4/5.
    for target, cycle, mask in (
        (0, 0, 0x0100),
        (1, 0, 0x0100),
        (2, 0, 0x0100),
        (3, 0, 0x0001),
        (4, 8, 0x00FC),
        (5, 8, 0xFFF8),
    ):
        await run_fi_model_case(dut, 0, 0, 0, target, cycle, mask)


# =============================================================================
# 26. Configuration and FI writes while BUSY do not alter the active operation
# =============================================================================
@cocotb.test()
async def test_26_configuration_and_fi_writes_while_busy_are_ignored(dut):
    await setup_dut(dut)
    await configure_mac(dut, 4, 5, 0x0100, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=5, cycle=8, mask=1, control=0x01)

    # A one-shot checker fault gives an 18-cycle operation. Split the ten
    # attempted writes into two groups so each five-command group fits entirely
    # inside one BUSY window (five VALID pulses, each followed by a low sample).
    write_groups = [
        [
            (CFG_A, 0xFF), (CFG_B, 0xEE), (CFG_ACC_LO, 0xDD),
            (CFG_ACC_HI, 0xCC), (CFG_MODE, MODE_NORMAL),
        ],
        [
            (CFG_FI_TARGET, 0), (CFG_FI_CYCLE, 0),
            (CFG_FI_MASK_LO, 0), (CFG_FI_MASK_HI, 0),
            (CFG_FI_CONTROL, 0x03),
        ],
    ]

    for group_index, group in enumerate(write_groups, start=1):
        await start_operation(dut)
        assert busy(dut) and not ready(dut)

        for address, data in group:
            await send_pulse_while_not_ready(dut, VALID | CLASS_CFG | address, data)
            assert busy(dut) and not ready(dut), (
                f"configuration write {address:#04x} was not held off during BUSY"
            )

        st = await wait_terminal(dut)
        assert_done(st, error=True, retries=1)
        got = await read_result(dut)
        assert got == expected_mac(4, 5, 0x0100), (
            f"BUSY write group {group_index} changed staged MAC configuration: "
            f"expected 0x{expected_mac(4, 5, 0x0100):04X}, got 0x{got:04X}"
        )

    # A third run verifies that attempted FI writes did not replace the
    # original one-shot checker configuration with the attempted target/cycle/
    # mask/control values. It must still recover once and commit.
    st = await start_and_wait(dut)
    assert_done(st, error=True, retries=1)
    got = await read_result(dut)
    assert got == expected_mac(4, 5, 0x0100), (
        "BUSY FI writes changed the staged FI or MAC configuration"
    )


# =============================================================================
# 27. FI mode gating: FI enable does not affect Normal or Protected modes
# =============================================================================
@cocotb.test()
async def test_27_fault_injection_is_restricted_to_mode_10(dut):
    await setup_dut(dut)
    for mode in (MODE_NORMAL, MODE_PROTECTED):
        await reset_dut(dut)
        await configure_mac(dut, 1, 2, 0, mode)
        await configure_fi(dut, target=5, cycle=8, mask=1, control=1)
        st = await start_and_wait(dut)
        assert_done(st, error=False, retries=0)
        assert await read_result(dut) == 2


# =============================================================================
# 28. FI registers reset to disabled / zero configuration
# =============================================================================
@cocotb.test()
async def test_28_reset_clears_fault_injection_configuration(dut):
    await setup_dut(dut)
    await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=5, cycle=8, mask=1, control=1)
    await reset_dut(dut)

    # Re-enter FI mode but do not reprogram FI. Reset should have disabled it.
    await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
    st = await start_and_wait(dut)
    assert_done(st, error=False, retries=0)
    assert await read_result(dut) == 2


# =============================================================================
# 29. Re-arm does not occur from readback pad feedback in any output phase
# =============================================================================
@cocotb.test()
async def test_29_readback_pad_feedback_never_rearms_command_interface(dut):
    await setup_dut(dut)
    await configure_mac(dut, 0, 0, 0x80FF, MODE_NORMAL)
    st = await start_and_wait(dut)
    assert_done(st)

    got = await read_result(dut, stale_read_command=True)
    assert got == 0x80FF
    assert ready(dut)
    assert int(dut.uio_oe.value) == 0
    assert int(dut.uio_out.value) == 0


# =============================================================================
# 30. FATAL status remains sticky across commands until reset
# =============================================================================
@cocotb.test()
async def test_30_fatal_sticky_across_all_control_opcodes(dut):
    await setup_dut(dut)
    await configure_mac(dut, 1, 2, 0, MODE_FAULT_INJECTION)
    await configure_fi(dut, target=5, cycle=8, mask=1, control=3)
    st = await start_and_wait(dut, timeout=60)
    assert st & STATUS_FATAL

    # START, READ_RESULT and CLEAR_STATUS must not leave FATAL or alter evidence.
    for opcode in (CTRL_START, CTRL_READ_RESULT, CTRL_CLEAR_STATUS):
        await issue_control(dut, opcode)
        st = status(dut)
        assert st & STATUS_FATAL
        assert st & STATUS_ERROR
        assert retry_count(dut) == 3
        assert not (st & (STATUS_DONE | STATUS_BUSY))
        assert int(dut.uio_oe.value) == 0

    await reset_dut(dut)
    assert status(dut) == STATUS_READY


# =============================================================================
# 31. Complete B-byte sweep across representative multiplicands
# =============================================================================
@cocotb.test()
async def test_31_normal_mac_all_B_values_representative_A_and_accumulators(dut):
    """Sweep every B value for A={0,1,0x55,0xAA,0xFF}, ACC0={0,FFFF}."""
    await setup_dut(dut)
    for a in (0x00, 0x01, 0x55, 0xAA, 0xFF):
        for acc0 in (0x0000, 0xFFFF):
            for b in range(256):
                await run_mac_case(dut, a, b, acc0, MODE_NORMAL)


# =============================================================================
# 32. Exhaustive byte-pattern sweeps for both ACC0 input lanes
# =============================================================================
@cocotb.test()
async def test_32_accumulator_low_and_high_byte_sweeps(dut):
    await setup_dut(dut)
    a, b = 0x39, 0xA7
    for byte_value in range(256):
        await run_mac_case(dut, a, b, byte_value, MODE_NORMAL)
    for byte_value in range(256):
        await run_mac_case(dut, a, b, byte_value << 8, MODE_NORMAL)


# =============================================================================
# 33. Commands presented during every readback state cannot change state
# =============================================================================
@cocotb.test()
async def test_33_commands_during_readback_are_ignored(dut):
    await setup_dut(dut)
    await configure_mac(dut, 1, 2, 0x80FF, MODE_NORMAL)
    st = await start_and_wait(dut)
    assert_done(st)

    await wait_ready(dut)
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_READ_RESULT
    await tick(dut)                  # RD_GAP
    assert busy(dut) and not ready(dut)

    # RD_GAP still has host ownership, but READY is low. This configuration
    # write must be dropped rather than changing the staged multiplicand.
    dut.ui_in.value = 0xEE
    dut.uio_in.value = VALID | CLASS_CFG | CFG_A
    await tick(dut)                  # RD_LO
    assert int(dut.uio_oe.value) == 0xFF
    assert status(dut) & STATUS_DONE

    # While the chip owns uio, emulate actual pad feedback rather than driving
    # an impossible simultaneous host command. This also tests bit-7-high data.
    dut.uio_in.value = int(dut.uio_out.value)
    await tick(dut)                  # RD_HI
    assert int(dut.uio_oe.value) == 0xFF
    assert status(dut) & STATUS_DONE

    dut.uio_in.value = int(dut.uio_out.value)
    await tick(dut)                  # RD_TURN
    assert int(dut.uio_oe.value) == 0
    assert busy(dut)

    # The host owns the bus again, but RD_TURN has only just advanced to
    # RD_IDLE. A one-cycle START pulse here is ignored (READY was low at edge).
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_START
    await tick(dut)                  # RD_IDLE; previous state RD_TURN
    assert not busy(dut)
    assert not ready(dut)

    # Keep the same VALID assertion high: it must not be accepted on the next
    # RD_IDLE edge because the earlier transaction already consumed the arm.
    await tick(dut)
    assert not busy(dut)
    assert status(dut) & STATUS_DONE  # CLEAR_STATUS was not accepted in RD_GAP
    assert not ready(dut)
    dut.uio_in.value = 0
    await tick(dut)
    await wait_ready(dut)

    # A valid later readback must still return the original result; the
    # configuration write attempted in RD_GAP did not take effect.
    assert await read_result(dut) == 0x8101
    st = await start_and_wait(dut)
    assert_done(st)
    assert await read_result(dut) == 0x8101


# =============================================================================
# 34. VALID-low must be sampled in RD_IDLE, not merely pulsed during readback
# =============================================================================
@cocotb.test()
async def test_34_valid_low_only_during_readback_does_not_rearm(dut):
    await setup_dut(dut)
    await configure_mac(dut, 0, 0, 0x1234, MODE_NORMAL)
    st = await start_and_wait(dut)
    assert_done(st)

    await wait_ready(dut)
    dut.uio_in.value = VALID | CLASS_CTRL | CTRL_READ_RESULT
    await tick(dut)                  # RD_GAP, armed clears
    # VALID-low throughout RD_GAP/RD_LO/RD_HI/RD_TURN is not enough until the
    # FSM is back in RD_IDLE and samples it on a rising edge.
    dut.uio_in.value = 0
    await tick(dut)                  # RD_LO
    assert not ready(dut)
    await tick(dut)                  # RD_HI
    assert not ready(dut)
    await tick(dut)                  # RD_TURN
    assert not ready(dut)
    await tick(dut)                  # RD_IDLE, old state RD_TURN
    assert not ready(dut)
    await tick(dut)                  # RD_IDLE samples VALID low
    assert ready(dut)


# =============================================================================
# 35. READ_RESULT command while DONE is sticky but after CLEAR_STATUS is rejected
# =============================================================================
@cocotb.test()
async def test_35_read_result_after_clear_status_is_ignored(dut):
    await setup_dut(dut)
    await configure_mac(dut, 0, 0, 0x4567, MODE_NORMAL)
    st = await start_and_wait(dut)
    assert_done(st)
    await issue_control(dut, CTRL_CLEAR_STATUS)
    assert not (status(dut) & STATUS_DONE)

    # READ_RESULT is accepted as a bus transaction but rd_go is false because
    # core_done has been cleared. It must not enter the readback FSM.
    await issue_control(dut, CTRL_READ_RESULT)
    assert not busy(dut)
    assert int(dut.uio_oe.value) == 0
    assert ready(dut)
