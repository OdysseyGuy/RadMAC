![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg)

# RadMAC

RadMAC is a compact 8-bit multiply-accumulate (MAC) unit with modulo-3 concurrent error detection (CED), checkpoint-based recovery, and configurable hardware fault injection. It is implemented as a 1x1 Tiny Tapeout design targeting the SKY130 process.

The project demonstrates how a small arithmetic datapath can detect selected computation errors, restore a saved operation state, and retry the calculation autonomously. It is a functional hardware demonstrator, not a complete radiation-hardened processor or a guarantee of detection for every possible fault.

- **Datapath:** 8-bit unsigned iterative shift-and-add MAC
- **Accumulator/result:** 16 bits, with modulo-\(2^{16}\) result semantics
- **Execution:** 8 MAC iterations
- **Error detection:** modulo-3 residue checking
- **Recovery:** checkpoint and rollback with up to 3 retries after the initial attempt
- **Fault injection:** configurable XOR mask, target and injection cycle
- **Tiny Tapeout configuration:** SKY130, 1x1 tile, 25 MHz initial clock target

## How it works

The datapath computes

```text
RESULT = (ACC0 + A * B) mod 2^16
```

The multiplier processes the 8-bit multiplier iteratively. During each of the eight execution cycles, the datapath conditionally adds the current multiplicand to the accumulator and shifts the working operands. The final 16-bit result is retained internally and read through the bidirectional GPIO bus as two bytes.

In the protected execution path, RadMAC saves the initial operands and accumulator state and maintains an independent modulo-3 reference residue. After the arithmetic pass, the checker compares the computed result's residue with the expected residue. If a mismatch is detected, the recovery controller restores the saved state and retries the operation. A maximum of three retries are permitted after the initial attempt. If the retry limit is exhausted, `FATAL_FAULT` is asserted and remains set until hardware reset.

### Operating modes

The mode is selected through configuration register `0x04`.

| Mode | Name | Behaviour |
|---|---|---|
| `00` | Normal | Runs the MAC without the protected residue-check and retry sequence. |
| `01` | Protected | Runs the MAC with modulo-3 checking and checkpoint-based retry. |
| `10` | Fault Injection | Enables the configured fault-injection event to exercise detection and recovery. |
| `11` | Reserved | `START` is rejected. |

Fault injection applies configured XOR masks to selected datapath or checker targets at a selected execution or checking cycle. One-shot injection affects the first attempt, allowing a subsequent retry to execute without the injected event. Repeated injection applies the XOR event on each attempt; this is a verification stimulus, not a physical stuck-at fault model.

Modulo-3 checking can detect a single-bit inversion in the checked 16-bit result word, provided the reference and checker logic are operating correctly. It does not detect every multi-bit error or every possible fault in the datapath, control logic, reference path or checker. See [the project datasheet](docs/info.md) for the detailed fault-injection map, command protocol and limitations.

## Tiny Tapeout interface

RadMAC uses the standard Tiny Tapeout GPIO interface.

| Signal | Direction / use | Description |
|---|---|---|
| `ui_in[7:0]` | Input | Configuration data byte. |
| `uio_in[7:0]` | Bidirectional | Host command byte while the host owns the bus. |
| `uo_out[7:0]` | Output | Status byte. |
| `uio_out[7:0]` | Bidirectional | Result byte during chip-driven readback. |
| `uio_oe[7:0]` | Output | `8'h00` releases the bus to the host; `8'hFF` means RadMAC drives it. |
| `clk` | Input | System clock. |
| `rst_n` | Input | Active-low reset. |
| `ena` | Input | Standard Tiny Tapeout enable. |

The command byte on `uio_in` is organised as follows.

| Bits | Field | Description |
|---|---|---|
| `[7]` | `VALID` | Qualifies a command. |
| `[6:5]` | `CLASS` | `00` for configuration writes; `01` for control commands. |
| `[4:0]` | `CODE` | Register address or control opcode. |

For configuration writes, the corresponding data byte is driven on `ui_in[7:0]`. A command is accepted on a rising clock edge when `VALID` and `READY` are both asserted. Each accepted command consumes that VALID assertion. The host must deassert VALID and allow it to be sampled low on a rising edge while the readback interface is idle before issuing the next command. `READY` indicates when another command can be accepted.

The control opcodes are `0x00` (`START`), `0x01` (`READ_RESULT`) and `0x02` (`CLEAR_STATUS`). The status byte on `uo_out` reports `READY`, `RETRY_COUNT`, `RETRY_ACTIVE`, `ERROR_DETECTED`, `DONE`, `BUSY` and `FATAL_FAULT`.

After a completed operation, the host issues `READ_RESULT`. RadMAC performs a bus-turnaround interval and then drives the result low byte followed by the high byte on `uio_out`. The host must not drive the bidirectional pins while `uio_oe` is `8'hFF`. The full configuration-register map, status-bit assignments and readback sequence are documented in [docs/info.md](docs/info.md).

## Verification

The project includes a pin-level Cocotb regression in `test/test.py`. It exercises the public Tiny Tapeout pins rather than relying on internal DUT hierarchy, so the same tests can be used for RTL and gate-level simulations.

The 35 tests cover:

- Reset defaults, command acceptance, reserved commands and configuration-register behaviour.
- Normal and Protected MAC arithmetic, accumulator wraparound, directed boundaries, operand sweeps and deterministic randomized vectors.
- VALID re-arm behaviour, READY/BUSY transitions, status stickiness and result-readback bus ownership.
- Fault-injection targets, masks, execution/check cycles, mode gating and invalid configuration writes.
- One-shot recovery, repeated-fault retry exhaustion, fatal-state behaviour and reset during execution or readback.

### Run the RTL regression

From the project root in the Tiny Tapeout development container:

```bash
cd test
make clean
make
```

### Run the gate-level regression

After generating the design's Tiny Tapeout submission and gate-level netlist, stage the generated Verilog netlist in the test directory and run:

```bash
cp ../tt_submission/*.v gate_level_netlist.v
make clean
GATES=yes make
```

The gate-level test requires the SKY130 standard-cell simulation models and the generated `gate_level_netlist.v`. The Tiny Tapeout GitHub Actions flow stages this file from the GDS job's `tt_submission` artifact.

A passing regression demonstrates that the tested scenarios match the documented pin-level behaviour. It is not a formal proof, an exhaustive enumeration of all operand combinations, or a claim of complete fault coverage.

## Project files

- `src/project.v` — Tiny Tapeout top-level wrapper and design integration.
- `src/radmac_mac.v` — iterative shift-and-add MAC datapath.
- `src/radmac_mod3_ced.v` — modulo-3 residue checker.
- `src/radmac_checkpoint.v` — saved operation state for rollback.
- `src/radmac_fault_injector.v` — configurable XOR fault injection.
- `src/radmac_recovery_fsm.v` — detection, retry and fatal-state control.
- `src/radmac_io_protocol.v` — GPIO command, configuration and result-readback interface.
- `test/test.py` — Cocotb functional regression.
- `docs/info.md` — Tiny Tapeout project datasheet and detailed pin-level usage guide.

## Build and documentation

The project targets the SKY130 PDK and uses Tiny Tapeout's LibreLane-based hardening flow. The project metadata and documentation are maintained in [info.yaml](info.yaml) and [docs/info.md](docs/info.md). For local physical implementation, use the [Tiny Tapeout local hardening guide](https://tinytapeout.com/guides/local-hardening/).
