# MiSTer MultiSystem 2: 60–150 MHz stress sweep (experimental)

**Implementation status (29 November 2026): RTL preparation only. NOT AN RBF.**
No Quartus compiler, gate-level timing reports, hardware run, or board-issued
UART log is available in this workspace. Do not program a board with these
fragments directly. This branch is distinct from `main`, `ms2-140-bootdiag`,
`ms2-140-smart-ram`, and the CRT 15-kHz work.

## Goal and clocks

19 requested FPGA-fabric/DDR-client clocks: **60, 65, 70, ..., 140, 145, 150 MHz**.
The Cyclone V fractional PLL's output is reconfigured in safe 5-MHz steps.
The HPS physical DDR/LPDDR memory clock is **not** reconfigured; the exercise
is the **FPGA DDRAM bridge/client timing**. External single-module SDRAM
requires its own drive, capture, phase calibration and memory test; it is not
stress-tested by the current RTL fragments. Neither are the HPS ARM CPUs.

`rtl/probe/ms2_sweep_pll.sv`: 19 explicit PLL register settings, VCO about
600–1200 MHz. Static decoder and VCO checker: `python3 tools/probe/verify_ms2_sweep.py`.

`rtl/probe/ms2_sweep_manager.sv`: the 19-step protocol, default **300 seconds
per step (95 minutes + startup/drain)**, lock settling of 20 milliseconds,
and 30-second watchdogs for missing PLL acknowledgement, lock, DDR activity,
or draining. On a test error it stops the progression and preserves the
first failing frequency. `window_complete_toggle` is a CDC toggle, not a
one-cycle pulse. Before any PLL change the traffic generator MUST stop
issuing requests and certify the DDR bridge fully idle. Never cut its clock
with transactions in flight. The controller still needs wiring into the
existing DDR probe; this handshake is a **must-pass** integration gate.

`rtl/probe/ms2_cpu_fabric_stress.sv`: simultaneous 32-bit FPGA-fabric
multiplications, independent partial-product checks, carry-chain/ALU
identities, signatures, error counters and cycle counts. This is a synthetic
ALM/DSP load; passing it cannot certify the original PowerPC603 CPU pipeline
or the Real3D renderer. Those need their own application/timing tests.

| Clock domain / resource | Target | Current implementation |
|---|---|---|
| FPGA fabric clock | 60–150 MHz, 5-MHz steps | PLL register table checked mathematically; board not tested |
| CPU-like ALM/DSP fabric | Same clock as active step | RTL stress module, not wired into RBF |
| HPS DDRAM interface | Read/write patterns and bandwidth at each FPGA client clock | Existing `ddr3_probe` engine available, integration pending |
| Single SDR SDRAM | Read/write, phase and error margins at each frequency | Pending, separate path and clock |
| Original CPU and Real3D GPU | Actual Model 3 datapaths at 140 MHz | Pending, not equivalent to synthetic stress |

## Protocol for final integrated RBF

1. Confirm HPS has enabled the DDRAM port; wait for all outstanding commands
   to finish before changing the PLL; assert test logic reset.
2. Program the next PLL setting and **wait for acknowledgement**; require
   20 ms continuous PLL lock and perform readback verification.
3. Run the DDRAM patterns (walking 1/0, address lines, pseudorandom,
   sequential/random bursts, 1–32 outstanding requests, independent read and
   write traffic), synthetic CPU ALM/DSP, and later SDRAM patterns concurrently.
   Record errors, slowest/median/max latency, MB/s, pattern seed, and request
   address. Confine all DDRAM writes to the core's reserved 8-MiB test region
   based at HPS physical `0x30000000`; never write arbitrary system RAM.
4. Maintain each frequency for five minutes, with a minimum complete set of
   memory test windows. A missing heartbeat, PLL unlock, or data error is a
   **FAIL**, not a timeout to be silently ignored. Preserve the first failure.
5. Pause new memory requests, drain responses, save a result, and then move
   upward by 5 MHz. Stop after 150 MHz or the first failure.

Recommended run sequence after real timing closure and RBF generation:

- 5-minute steps: entire 19-step sweep **95+ minutes**; useful threshold map.
- Repeat 140 MHz for **2 hours** with DDRAM+SDRAM+CPU fabric simultaneous.
- Run **6–12 hours** at the intended stable 140-MHz profile, cold and warm.
- Sign off only after multiple builds/seeds, timing closure, and real Model 3
  gameplay; a synthetic RBF passing alone never guarantees a working game.

## Logging

`tools/probe/log_ms2_stress.py` captures the existing probe's `C`, `M` and
`D` UART lines into timestamped JSONL and a **19-row CSV**, one frequency
per row, recording actual observed DDR windows and errors. For example:

```sh
python3 tools/probe/log_ms2_stress.py \
  --serial /dev/ttyUSB0 --baud 115200 \
  --board 'MiSTer MultiSystem 2' --sdram 'single 128 MB' \
  --hps-ram '1 GB LPDDR (exact part unknown)' --output-dir ./logs
```

For a saved capture, use `--input capture.txt` instead of `--serial` (or pipe
the capture to standard input). The script cannot identify a memory chip
part number magically: board and RAM type are **operator metadata** unless
a dedicated EEPROM/SPD/HPS hardware query can actually establish them.
The RBF itself has no portable direct access to Linux files; UART logging
requires a physical connection and `pyserial` for the host program. If no
UART is accessible on a board, implement an HPS-bridge log transport in the
RBF first. Untested CPU or SDRAM rows are explicitly `NOT_TESTED`.

**Important:** The current `ddr3_probe` test UART supports just four legacy
clock choices. The 19-step controller is *not connected to the probe* in this
commit. A CSV row at a frequency is only evidence when it actually appears
in captured UART; an empty row is `NOT_TESTED`. Never manufacture a passing
report from this source code or the static PLL check.

## Double verification before hardware testing

```sh
python3 tools/probe/verify_ms2_sweep.py
python3 -m unittest discover -s tools/probe -p 'test_ms2_stress.py' -v
```

These validate the 19 register combinations, PLL VCO range and the CPU math
identities, and exercise raw-log/CSV generation with **synthetic** UART lines.
Still required: integrate the traffic drain handshake, build the Quartus 17
RBF with single-SDRAM pins, perform TimeQuest multi-corner analysis at **150
MHz**, simulate PLL reload/reset, and test on actual MultiSystem 2,
SuperStation One and DE10-Nano configurations as applicable. Every board is
qualified individually, not assumed compatible by model name alone.
