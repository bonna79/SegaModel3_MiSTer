# MiSTer MultiSystem 2: 60–150 MHz stress sweep (experimental)

## DQ0–DQ15 targeted diagnostic — new source branch (30 November 2026)

Branch `ms2-dqline-150-diagnostic` extends the *already independent*
`ms2-multiboard-stress-lab` experiment; it does not change `main`, CRT 15-kHz
work, the 140-MHz Model 3 core or previous stress RBF artifacts. **This branch
is new RTL and is not qualified until its own Quartus 17.0.2 GitHub Actions
RBF and strict 150-MHz all-clock multicorner timing gate pass. No physical
verification of this new RBF has yet been reported.**

### Actual MS2 observations motivating the change

The operator tested the previous multi-board RBF with one 128-MB SDRAM on
MultiSystem 2: 140 and 145 MHz each completed five minutes without reported
SDRAM, DDRAM or synthetic CPU errors. At 150 MHz, SDRAM failed immediately in
three independent runs, including a direct 150-MHz startup. First captured
64-bit readback XOR values were:

| Observed phase | XOR | Bad 64-bit index | Physical 16-bit SDRAM DQ candidate |
|---|---|---|---|
| PROBE CAP 2 | `0002000000000000` | 49 | DQ1 |
| DATA CAP 2 | `0000000000000002` | 1 | DQ1 |
| DATA CAP 2, direct 150-MHz start | `0000000200000000` | 33 | DQ1 |

All three bits are index `1 mod 16`, strongly implicating DQ1 *timing/data
path* at 150 MHz. **This does not prove a defective SDRAM module or distinguish
incorrect electrical writes from reads or capture timing.** Passing synthetic
tests at 140 MHz does not prove the real Sega Model 3 CPU/GPU/timing is stable.

### New diagnostics to verify on physical boards

- After capture training and 32/64/128-MB capacity detection, run 16 walking
  ones and 16 walking zeros over all SDRAM `DQ0..DQ15`, with four 16-bit
  writes and a 64-bit readback per pattern, before the usual full-memory load.
  The stage tests both physical chip-select halves on a detected 128-MB
  module, but only the present lower half on 32/64-MB geometries. It reports
  UART `KIND 5` and OSD phase `DQBIT` on a terminal error.
- Accumulate **16 independent hexadecimal two-digit hit counters** on the
  fixed 100-MHz video clock. The `DQ0-F` row lists counts for DQ0, DQ1, …,
  DQ15, **left to right**; counts survive all PLL/attempt resets and DONE/FAIL.
  One readback fault counts each affected DQ lane at most once; it is **not**
  an exhaustive count of all failing SDRAM beats.
- First error at a frequency now schedules three full five-minute
  confirmations (`TRY 1/3`…`3/3`), even if the SDRAM engine halted at the
  first mismatch. Any failed confirmation stops the sweep after all three;
  `STATE FAIL` preserves the first failed retry reason even if TRY3 passed.
- Retries vary the **capture-training candidate priority**, while baseline
  retains the exact previous order `[1,0,2,3]`: TRY1 `[0,2,3,1]`, TRY2
  `[2,3,1,0]`, TRY3 `[3,1,0,2]`. Capture choices that fail calibration are
  still rejected. This can reveal phase-dependent faults without silently
  accepting a corrupt memory read.
- The final screen freezes the last reported SDRAM capacities, pass/error
  counters, capture phase and synthetic CPU counters **before** the test reset.
  `STATE ERRS` means the sweep reached the end *with errors*; a failing
  confirmation terminates as `STATE FAIL`. UART `E` records gain the
  machine-readable SDRAM `dq_mask_hex`/`dq_bits` fields in log CSV/JSONL.

For safety, the unchanged **8-MiB HPS DDRAM region at byte base
`0x30000000` remains destructive and is not yet verified free on every MiSTer
Linux runtime**. Check this before long experiments; the SDRAM is also
deliberately overwritten. One physical MS2 SDRAM of 128 MB is the operator's
known configuration; no second slot or other board type is assumed.

**Latest confirmed Quartus 17.0.2 build #37 (30 November 2026): PASS**
at the strict internal 150-MHz all-clock multicorner timing gate (overall
setup **+0.062 ns**, hold **+0.038 ns**). The archived RBF has SHA-256
`fd77dea4d1fef456006f8fc24d9c260b45ba91d69cab8add9f7fb2535ce5dc3b`.
See [GitHub Actions #37](https://github.com/bonna79/SegaModel3_MiSTer/actions/runs/46481709888).
This qualifies **FPGA internal timing only**; external SDRAM pin margins,
DDRAM safety and real board function remain unverified. These results do not
apply to any new RBF until its own Quartus fit passes.

## Unified multi-board laboratory branch — source experiment (30 November 2026)

**Earlier experimental branch: `ms2-multiboard-stress-lab`. Now compiled in
[GitHub Actions run 46490408213](https://github.com/bonna79/SegaModel3_MiSTer/actions/runs/46490408213),
with internal 150-MHz multicorner setup +0.110 ns and hold +0.019 ns, and
tested by the operator on MS2 as described above; external SDRAM I/O timing
remains unqualified.** The previous
stress RBF from CI **#37**, fitter seed 6, passed the internal 150-MHz all-clock
TimeQuest gate (+0.062 ns setup, +0.038 ns hold), but still requires physical
verification. Its last known downloadable build is
https://github.com/bonna79/SegaModel3_MiSTer/actions/runs/46481709888 .
Those measurements do **not** apply to a new RBF until its own Quartus fit
passes. Keep #37 available for comparisons.

The **single source project** runs the 60–150 MHz 5-MHz sweep with selectable
OSD start (Auto 60 or 65..150), five-minute dwell, three full rechecks after
the additional-failure trigger in the older baseline (any first error in the
new DQ branch), first/latest SDRAM1 details on video, and
SDRAM1/SDRAM2 32/64/128-MB address-alias capacity detection. It tests:

- FPGA DDRAM *bridge/client* traffic, readback patterns, arbitration and
  outstanding requests. Its swept MHz does not change the HPS physical DDR3
  clock. The tested region is 8 MiB starting at DDR byte base `0x30000000`;
  it must be confirmed unallocated on the actual HPS runtime before the RBF
  is used. **Never test outside a proven-safe allocation.**
- The independent SDRAM1 and (if enabled and physically connected) SDRAM2
  controllers, address aliases, dynamic read phase and stress readback.
- FPGA fabric ALU and multiplication pipelines. This is **not** the PPC603 CPU,
  the Real3D GPU, or an HPS ARM stress test.

### New serial fault records

UART 115200 baud now emits one `E` record for the **first failed readback per
subsystem per attempt**, in addition to the `C`, `D`, `M` and step-summary
`S` records. The address and expected/observed data are preserved across the
clock domain crossing; DDRAM (slot `0`), SDRAM1 (slot `1`), SDRAM2 (slot `2`)
can report independently. Example **synthetic format only, not hardware data**:

```text
E CLK 145 TRY 0 SLOT 1 KIND 4 CAP 2 ADDR 0100ABCD EXP FFFFFFFFFFFFFFFF GOT FFFFFFFEFFFFFFFF
```

`KIND`: 1 capture training, 2 geometry probe, 3 address alias, 4 normal
stress-data readback. `ADDR` for SDRAM is the controller's word address;
The DQ diagnostic branch also uses `KIND 5` for walking-bit readback.
for DDRAM it is a 64-bit-word offset from byte base `0x30000000`. A single
`E` record cannot prove whether the **write**, the **read**, the bridge,
the memory device or the external pin timing produced the wrong data. It is
a first-failure snapshot, **not** every corrupt word; the counters remain
authoritative for aggregate mismatches. If UART is unavailable, the on-screen
first/latest SDRAM1 views remain usable, but no CSV/JSON can be captured
automatically by the RBF alone.

### Hardware names and machine-readable logs

The compiled FPGA device target is `5CSEBA6U23I7`. **This is not an FPGA chip
ID read from the hardware.** On a MiSTer Linux host, the optional device-tree
inspection can identify a board only if the device-tree strings explicitly
name it. Generic Cyclone V / MiSTer device trees remain `unknown`; specify
the board yourself. On a PC with a UART adapter, never use
`--probe-target-host`, since it would inspect the PC instead.

Record an MS2 run with an actual, physically connected UART:

```bash
python3 tools/probe/log_ms2_stress.py --serial /dev/ttyUSB0 \
  --board 'MultiSystem 2' --sdram 'one 128 MB SDRAM' \
  --expected-sdram1-mb 128 --expected-sdram2-mb 0 \
  --output-dir records/ms2
```

Or run it directly on supported MiSTer Linux hardware with the serial UART
physically accessible and add `--probe-target-host`. The logger creates raw
JSONL, 19-step frequency CSV (missing rows are **NOT_TESTED**), per-attempt
CSV (TRY 0..3 kept separate), first-fault CSV (frequency, subsystem, address,
expected, actual, XOR), and cause-*hypothesis* JSON. Stop capture with
Ctrl+C. No SD-card log file is produced merely by loading the RBF; this
standalone utility writes the files on the machine capturing UART.

Compare independent board runs:

```bash
python3 tools/probe/compare_ms2_stress.py \
  --run MS2=records/ms2/ms2_stress_RUN.csv \
  --run SS1=records/ss1/ms2_stress_RUN.csv \
  --faults MS2=records/ms2/ms2_faults_RUN.csv \
  --faults SS1=records/ss1/ms2_faults_RUN.csv \
  --output-dir records/compare
```

The tool generates `comparison_60_150.csv` and `comparison_60_150.json`.
It reports a difference at 145 MHz **only if both boards have a complete
reported result at that frequency**. A missing, incomplete, unrun or skipped
frequency cannot be counted as a pass. No SS1 145-MHz measurement has been
received, so the hypothetical difference is **not yet an observation**.

### Hardware-profile and release gates

The **source** is shared; board-specific FPGA part, pin constraints, SDRAM
electrical profile, HPS memory-map reservations and hardware pass/fail must
be checked before distributing **board-specific RBFs**. MultiSystem 2 is
known to the tester as one 128-MB SDRAM; do not infer a second slot is fitted.
SuperStation One and original DE10-Nano may be MiSTer-compatible, but that
does not validate their pinouts or make one RBF safe for all three. Obtain
the actual FPGA device, board constraints and DDRAM/HPS mapping for each.
Each target build must pass Quartus fit, full multicorner 150-MHz timing,
SDRAM external I/O timing review, safe DDRAM memory-region verification and
*real-board* warm/cold tests before qualification.

**Earlier implementation status (30 November 2026): Quartus Lite 17.0.2 build #33
produced a diagnostic RBF and passed the strict design-wide multicorner
FPGA timing gate at 150 MHz: worst-case setup +0.051 ns, hold +0.078 ns;
stress PLL setup +0.051 ns, hold +0.118 ns.** Build #32 had previously
passed with overall setup +0.117 ns, hold +0.086 ns. Both downloaded
TimeQuest reports were checked independently, and each RBF's SHA-256
matches its GitHub artifact manifest. This is **FPGA internal
timing closure only**. External SDRAM pin setup/hold, physical DDRAM and
SDRAM tests, PLL retune/drain handshakes and real board function remain
unverified. Earlier builds identified these timing hazards:
Setup/hold margins (ns): seed 1 **#16 −0.089/+0.087**, seed 2
**#17 −0.484/+0.070**, seed 3 **#18 −0.946/+0.088**. **#19** attempted
LogicLock placement next to the SDRAM input DDIO; Quartus Lite reported
that LogicLock requires a subscription license and discarded the region:
setup/hold returned to **−0.089/+0.087 ns**. **#20** removed LogicLock and
used a targeted TimeQuest `set_max_delay 6.550` for the SDRAM1 capture
path; the input-register collections were accepted, but the result was
**setup −0.358 ns / hold +0.029 ns**. All five results are from FPGA timing
analysis only, **not** real MultiSystem 2 memory measurements. The worst
measured #17 SDRAM input path had **4.670 ns of interconnect delay**
between a DDIO register at X82 and a fabric register at X46, with no
combinational logic; placement/routing was a major limiting factor. Those
early builds could not pass their 150-MHz FPGA setup gate; build #32 now
passes internal timing, while external SDRAM tAC/tOH/tSU/tH and real-board
testing are still unverified.
Physical-board video observations of #32 confirm a controlled stop at
145 MHz after all three failed confirmations; 150 MHz was not reached,
and no board-issued UART log has been received.
**Do not load the older RBF as a qualified test.** This branch is distinct from
`main`, `ms2-140-bootdiag`,
`ms2-140-smart-ram`, and the CRT 15-kHz work.

## Goal and clocks

19 requested FPGA-fabric/DDR-client clocks: **60, 65, 70, ..., 140, 145, 150 MHz**.
The Cyclone V fractional PLL's output is reconfigured in safe 5-MHz steps.
The HPS physical DDR/LPDDR memory clock is **not** reconfigured; the exercise
is the **FPGA DDRAM bridge/client timing**. The standalone RBF contains an
independent SDR-SDRAM stress engine per slot (up to **two slots**), bus
patterns, four read-capture trials and address-alias capacity detection.
Each enabled slot is tested for **32, 64 or 128 MB** automatically; the user
currently has **one 128-MB module in slot 1**. The second-slot enable is
MiSTer's `SDRAM2_EN` input. With that signal low, all SDRAM2 pins remain
high impedance and the report records no second module.
The second SDRAM's pins overlap with analog VGA/audio/I/O; the project uses
`sys_dual_sdram.tcl` instead of `sys_analog.tcl`. Check the board's SW3 and
analog-daughterboard arrangement before using the second slot. A defective
*upper chip* of a physical 128-MB module may be misidentified as 64 MB:
the alias probe is not a physical SPD/EEPROM identifier. An unresponsive lower
chip is `unknown` and `FAIL`, never silently called absent.
The HPS ARM CPUs are **not** tested.

`rtl/probe/ms2_sweep_pll.sv`: 19 explicit PLL register settings, VCO about
600–1200 MHz. Static decoder and VCO checker: `python3 tools/probe/verify_ms2_sweep.py`.

`rtl/probe/ms2_sweep_manager.sv`: the 19-step protocol, default **300 seconds
per step (95 minutes + startup/drain)**, lock settling of 20 milliseconds,
and 30-second watchdogs for missing PLL acknowledgement, lock, DDR activity,
or draining. The policy is **first data error: record and continue**;
**additional error: run three 5-minute confirmation attempts at that MHz**.
This trigger occurs either when a second mismatch is observed during the
same attempt or when a later sweep frequency fails after a previous failure.
The three retests are **always completed** unless a fatal safety condition
intervenes; if even one of the three fails, stop after reporting the third.
If all three pass, resume the sweep at the next frequency. Each attempt is
identified as `TRY 0` (initial) or `TRY 1`, `TRY 2`, `TRY 3` (retests).
DDRAM and CPU stress continue for the full five-minute dwell (unless a
watchdog intervenes). An SDRAM engine may hold after a failed access; it
is reinitialized on the next attempt, even when MHz is unchanged.
The sticky `any_failed` indication drives the core's internal `LED_USER`
signal once any attempt has failed; `FAIL` in each UART `S` row applies to
**that attempt only**. On a dual-SDRAM build this internal signal does not
reach an external LED, so the on-video scoreboard and UART are the reliable
indications. The **OSD is for settings only**, including Restart Sweep.
A missing PLL
acknowledgement, loss of PLL lock, invalid PLL configuration or DDR drain
timeout remains a fatal stop because safe clock switching is not assured.
`window_complete_toggle` is a CDC toggle, not a
one-cycle pulse. Before any PLL change the traffic generator MUST stop
issuing requests and certify the DDR bridge fully idle. Never cut its clock
with transactions in flight. The controller is wired into the existing DDR
probe via `SWEEP19` in `ms2_stress_emu.sv`; its drain handshake is still a
**must-pass on-board verification gate**.

**MultiSystem 2 observation:** the older build displayed `PASS 00000`,
`ERR 00000`, `SDR1 000MB`, `I1048576 ... S8` indefinitely. `S8` is the
*DDRAM engine* state `S_PAUSE`, not the manager state or proof of defective
memory. `I1048576` means its 8-MiB pattern initialization completed; the
actual test windows had not started. In a `MISTER_DUAL_SDRAM` build the
physical `LED_USER` output is excluded from `sys_top`, so an unlit external
LED cannot be used to infer manager failure status. The video screen is now
an **always-live 21-row scoreboard**, designed after the *presentation
approach* of `ika-musume/MiSTerSH3Test-CV1k`. It is written on the fixed
100-MHz video clock, independently of DDR activity, while OSD provides only
controls. The scoreboard displays:

- `FREQ`, `STEP 01/19`, `TRY 0/3` and a real **elapsed timer** derived from
  the stable 50-MHz reference, counting only time spent running a test step.
- Controller `STATE`: `WAIT`, `REQ`, `ACK`, `LOCK`, `TEST`, `DRAIN`, `REPORT`,
  `DONE` or `FAIL`, along with PLL lock, HPS readiness, combined idle, and
  latched error flag. This is **not** the old DDR engine `S8`.
- DDRAM completed-window PASS/ERR and bytes (hexadecimal); detected SDRAM1
  and SDRAM2 capacities and their respective pass/error counters; CPU fabric
  multiplication and ALU error counters (hexadecimal). The display indicates
  `HEX` where relevant. An all-zero counter before testing is **not PASS**.
- `HISTORY` across 19 steps: `P` reported pass, `F` observed fail, `R`
  current step, `.` not yet tested. A failed baseline remains `F` even if
  all three retries pass.
- Reason (`0` none; `1` PLL ack timeout; `2` unlock; `3` data/CPU mismatch;
  `4` unsafe DDR drain timeout; `5` PLL configuration or lock timeout;
  `6` DDR window timeout; `7` SDRAM pass missing).

This video is an instrumentation aid, not proof that DDRAM and SDRAM pass
timing. The detailed per-case DDR results are still sent over UART for the
logger, even though the 17-case table is no longer the video layout.

**Timing investigation after CI #6:** TimeQuest's worst 150-MHz setup path
ran from `ms2_sdram_stress.passes[25]` through two cascaded DSP multipliers
to `m2_sdram.wr_din_p[11]`: 11.655 ns of data delay, -5.339 ns setup slack
(50 worst setup paths all violated). The SDRAM stress pattern now uses a
register-free, reversible xorshift mix in place of the constant multiplier,
both when writing and when computing expected readback values. Its 16-bit
projection is a tested permutation over each 64K-word SDRAM address span,
so this change removes the identified DSP bottleneck without reducing the
number of distinct word patterns in a pass. This is a **timing experiment**;
the resulting RBF requires its *own* Quartus/TimeQuest and board validation.

**Timing investigation after CI #7:** The SDRAM fix improved the worst
150-MHz setup slack from -5.339 ns to -1.853 ns, with the stress-clock Fmax
moving from 69.41 to 97.82 MHz. The new failing path is from the HPS's
`f2sdram.cmd_ready` to `m3_ddr3p.c_t`, through the internal command enqueue
logic. The isolated stress top now instantiates the production `m3_avl_reg`
command output register with skid buffering (`SKF=1`), already used by the
Model 3 system's 140-MHz work, between `dp_core` and HPS `DDRAM_*` pins.
The buffer's output and skid slot **both** participate in the manager's
safe-drain handshake before any PLL frequency change. The registered stage
preserves command order and throughput under backpressure; read data and
valid still arrive directly from HPS to the probe. This is also a **timing
experiment**, not a certified build until TimeQuest and board testing pass.

**Timing investigation after CI #8:** The registered DDRAM output improved
the worst 150-MHz setup slack from -1.853 to -1.298 ns; the stress-clock
Fmax rose from 97.82 to 104.64 MHz. The next two classes of setup violation
are (a) `m2_sdram.pb_r -> cmd[0]`, with a long route to the SDRAM's DDIO
output pin, and (b) the FPGA CPU fabric's `product_parts -> multiply_errors`
through a 32-bit comparison and increment. The isolated SDRAM stress engine
now uses the original project's `m3_sdr_opipe` one-clock registered output
stage with matching `m2_sdram.XLAT(1)` to preserve read capture timing;
both SDRAM slots use the same module. The CPU stress engine registers its
multiply/ALU mismatch flags before adding to counters and drains the last
flag when disabled. Neither change modifies the production m2_sdram or
PPC603 CPU pipeline. Quartus sign-off and physical board testing remain open.

**Timing investigation after CI #9:** The SDRAM output and FPGA CPU flag
registers improved setup slack to **−0.959 ns** and Fmax to **109.29 MHz**.
The new worst path was `dp_eng.rbeat[2] -> dp_eng.af_h[19]`: the burst-last
calculation, FIFO read-pointer increment, MLAB lookup and forwarding mux were
all on one 6.666-ns path. This branch now registers the terminal burst beat
when `blen` changes and maintains a parallel `af_rp_plus` pointer, so the
head-address selection requires no increment or subtract on the beat path.
The next important violations were `m2_sdram.dq_r[8] -> dl_data[24]` and
`dq_r[8] -> cap[1][8]`. The isolated SDRAM engine enables the original
controller's `DLSEL` option to deliver from registered capture slots rather
than the parallel direct `dq_r -> dl_data` mux. The other pin/capture timing
and physical board constraints still require validation.

**Timing investigation after CI #10:** The fitter selected a different
critical path despite the registered FIFO pointer and `DLSEL`. Setup slack
regressed to **−2.392 ns**, now from `dp_eng.sweep_i2[0]` to `wcnt[26]`.
The original per-frequency window count, `60,000,000 + index*5,000,000`,
had been multiplied and decremented combinationally in `S_CASE`. The next
revision uses a pre-registered 19-row table of exact `window_cycles−1`
values. The unrelated four-frequency legacy probe's `WIN0..3` parameters
retain their original behavior. **CI #10's RBF is not qualified.** A new
fit and TimeQuest report are required to assess the next revision.

**Timing investigation after CI #11:** The registered exact window count
improved the worst setup slack from −2.392 ns to **−0.438 ns** at 150 MHz;
45 of the 50 reported worst setup paths still violated. The largest path is
from `m2_sdram.dq_r[8]` (the SDRAM I/O capture flop) to `cap[2][8]`
or `cap[0][8]`. The isolated stress controller therefore now enables
the existing `m2_sdram.CAPPIPE(1)` option as well as `XLAT(1)` and
`DLSEL(1)`, adding a single register after the I/O flop. The controller's
`XP` parameter compensates the extra read-capture cycle automatically.
This is not yet verified in Quartus or on a real board. The remaining DDRAM
`c_wr -> rq`, HPS bridge and hold paths also require reinspection.

**Coverage correction prepared after CI #11:** The old probe's conservative
`MAXQ=1` default was accidentally inherited by the stress core. It skipped
all DDRAM window cases with 2, 4, 8, 16 or 32 outstanding requests, giving
an incomplete DDRAM stress test. For `SWEEP19=1` only, `MAXQ` is now 32
(`QB=5` supports up to 32), so the full 17-case suite actually runs.
The legacy probes retain their original `PROBE_MAXQ` setting. The stress
core also selects the original, production-used `m3_ddr3p.RLF` registered
last-beat flag to keep the enlarged DDR read queue's timing manageable.
This increases test load substantially and **must not be considered proven
until recompiled and tested on the actual board**.

**Timing investigation after CI #12 and #13:** CAPPIPE reduced the worst
150-MHz setup slack from −0.438 to **−0.359 ns** with MAXQ=1; the newly
complete 32-in-flight DDRAM sweep with RLF returned **−0.497 ns** (#13).
The leading #13 path is now `ms2_cpu_fabric_stress.product_full[20]` to
`mul_bad_q`, a 32-bit XOR/reduction compare; the HPS DDR read-head and
the DDRAM beat FIFO follow at roughly −0.27 and −0.18 ns. The stress CPU
checker now compares four 8-bit slices into separate registered flags and
ORs those registered flags before counting errors, retaining the same
per-sample error count and flush latency. A new Quartus build must validate
these changes. The CPU load remains synthetic, not a Model 3 PPC603 proof.

**Timing experiment used in CI #15:** the HPS read-return
`DDRAM_DOUT` and `DDRAM_DOUT_READY` are sampled in a matching register pair
at the stress-clock boundary before entering `m3_ddr3p`. This isolates the
HPS `f2sdram` valid signal from the read-head queue selection, while keeping
the data/valid association intact and all in-flight beats included in the
drain check. Measured DDRAM read latency will increase by one fabric clock;
the physical DDR clock itself is unchanged. Quartus #15 measured this
revision, but real hardware verification remains required.

**Further #14 bottleneck:** `m3_ddr3p.rq_rp -> rl_q` spends seven logic
levels selecting a read-queue head and then comparing its burst length with
the next beat index (slow setup **−0.513 ns**). The stress-only `RLPRE`
option compares *both* queue candidates first and selects the three
comparison bits afterward. This algebraic mux/compare transformation is
tested against the original for 100,000 randomized inputs; normal Model 3
instantiations retain `RLPRE=0`. No cycle is added to the read queue. CI #15
shows the read-pointer path no longer leads, but setup is still negative.

**Timing investigation after CI #15:** registered HPS return, `RLPRE` and
the new multicorner gate compiled; the RBF was uploaded before the timing
gate failed as designed. Multicorner setup improved **−0.544 → −0.359 ns**;
the worst path moved to the SDRAM input pipeline from `dq_c` to `dq_r`,
while HPS BUSY to the DDRAM command-stage data register followed at
approximately −0.251 ns. The isolated SDRAM controller now enables its
existing `CAPX(1)` option, with the controller's `XP` adjusting capture-tag
latency automatically. Both physical SDRAM slots get the same treatment.
Timing and real-board read alignment must be checked again; a new input
register does not certify external SDRAM pin setup/hold.

**Timing investigation after CI #16:** `CAPX(1)` reduced multicorner setup
from −0.359 to **−0.089 ns**, with 49 of the 50 worst slow setup samples
meeting the 6.666-ns stress constraint. The sole remaining violation is
`m2_sdram.g_dqp.dq_c[8] -> g_dqp.dq_x[1][8]`. With the remaining setup miss under 0.1 ns, the subsequent #17 build
changed only `quartus/ms2_stress/ms2_stress.qsf`'s fitter seed to 2.
Multiple seeds cannot replace per-board pin timing or hardware stress.

**Timing investigation after CI #17:** seed 2 did not close timing:
multicorner setup **−0.484 ns**, hold **+0.070 ns**, slow-model Fmax
**116.89 MHz**. Two of the sampled slow-corner paths violated setup;
both `dq_c -> dq_x[1]` paths consist of one register-to-register connection
without any logic. The worst route alone took **4.670 ns** and connected
a DDIO cell at X82 to a fabric flop at X46. The #18 build then tried seed 3 under the same timing requirements,
before the #19–#20 constraint experiments.

**Timing investigation after CI #18–#20:** #18 changed fitter seed only;
setup worsened to **−0.946 ns** (hold **+0.088 ns**). #19's LogicLock
constraint was **ignored** by the free Lite license (warning 140003), so
that build is not placement evidence. #20 uses a targeted SDC maximum delay
instead; no unsupported LogicLock assignments remain, but its setup
**−0.358 ns** and hold **+0.029 ns** still fail the 150-MHz setup gate.
Each RBF and its synthesis/fit/STA evidence are archived in its GitHub
Actions run; until the missing timing evidence is corrected, do not treat
these as a qualified physical stress test for the MultiSystem 2.

**Automated timing qualification:** `tools/probe/check_ms2_timing.py` reads
both the stress PLL clock and **design-wide** setup, hold, recovery, removal
and minimum-pulse-width slacks from Quartus's *multicorner* `.sta.rpt`.
The CI job saves the RBF and TimeQuest reports first, then **fails** if
either setup or hold is not covered or any reported slack is negative.
A passing gate is only an FPGA-fabric milestone: external SDRAM pin
setup/hold and board tests remain unverified.

`rtl/probe/ms2_cpu_fabric_stress.sv`: simultaneous 32-bit FPGA-fabric
multiplications, independent partial-product checks, carry-chain/ALU
identities, signatures, error counters and cycle counts. This is a synthetic
ALM/DSP load; passing it cannot certify the original PowerPC603 CPU pipeline
or the Real3D renderer. Those need their own application/timing tests.

`rtl/probe/dp_eng.sv`: the slow-corner TimeQuest report for the earlier
build identified the worst endpoint at the DDR background period counter
`pc_s`, with a ~24-ns data path. This revision replaces runtime division
with precomputed integer limits **equivalent for all nineteen frequencies**,
held in registers. The unit test checks all 38 limits against the former
integer arithmetic; equivalence is proven numerically, not yet on hardware.

| Clock domain / resource | Target | Current implementation |
|---|---|---|
| FPGA fabric clock | 60–150 MHz, 5-MHz steps | PLL table checked mathematically; 150-MHz FPGA timing gate passed in #32; board not tested |
| CPU-like ALM/DSP fabric | Same clock as active step | RTL integrated and timing-closed in #32; hardware validation pending |
| HPS DDRAM interface | Read/write patterns and bandwidth at each FPGA client clock | Existing `ddr3_probe` integrated with drain/PLL handshake; hardware untested |
| 1–2 SDR SDRAM slots | Physical read/write, four capture-depth candidates, 32/64/128 MB alias probes | RTL integrated; dual-slot gating and detection not board-tested |
| Original CPU and Real3D GPU | Actual Model 3 datapaths at 140 MHz | Pending, not equivalent to synthetic stress |

## Using SH3Test's timing method without its overclock target

The reference is [ika-musume/MiSTerSH3Test-CV1k](https://github.com/ika-musume/MiSTerSH3Test-CV1k),
in particular `SH3Test.sdc`, `SH3Test.qsf` and `verify/seed_sweep.sh`.
The SH3 project's **166-MHz manual overdrive setting is not a 166-MHz
TimeQuest timing closure**: its source constrains the CPU PLL to **102.8 MHz**
(`create_clock -period 9.727`). We must not infer that an observed 166-MHz
watchdog-reset loop proves either an SDRAM failure or a stable 166-MHz CPU.

This MS2 stress build targets **150 MHz maximum, never 166 MHz**. We adopt
SH3Test's useful idea of constraining the *actual PLL output pin* to the
desired clock, but with a **6.666-ns period**, while retaining the explicit
6.666-ns fabric datapath maximum. The fitter's nominal starting PLL clock
remains 125 MHz and is reconfigured at runtime in 5-MHz steps; it must not
be mistaken for the sign-off frequency. The pin match is checked and treated
as a fatal SDC error when missing. Clock setup/hold, recovery/removal and
minimum-pulse checks remain multicorner across **−40 °C and +100 °C**;
SH3Test's benchmark disables multicorner reporting, which we do not copy.

For fitting, reuse the **existing `Model3.qsf` synthesis/physical optimization
profile**, most of which overlaps SH3Test's performance options. Keep Model 3's
`HIGH PERFORMANCE EFFORT` and register-packing choices rather than silently
switching to SH3Test's `AGGRESSIVE PERFORMANCE` / `LOW` packing combination.
Compare seeds only after this profile is measured: a fitter seed is not a
hardware fix and a green RBF build is not equivalent to SDRAM pin timing
closure. The benchmark's original SH3 CPU core/program is **not** copied:
the synthetic Model 3 stress uses its own CPU-like DSP/ALM, both SDRAM ports
and HPS DDRAM read/write clients.

For repeatable fitter comparisons, go to GitHub **Actions → MS2 60-150 MHz
stress - Quartus RBF → Run workflow**, choose branch
`ms2-60-150-stress-sweep` and select `fitter_seed` 1–6. Each run uses the
same RTL and 150-MHz SDC; only the Fitter seed changes. The workflow puts
the selected seed in the RBF artifact name. Ordinary pushes use the seed
committed in `ms2_stress.qsf` (usually seed 1; controlled comparisons can
temporarily commit another seed).
Compare the reported *worst multicorner setup AND hold slack* before
considering a build; do not select a seed only on slow-100C Fmax.

**Measured #21–#23:** #21 and its diagnostic rerun #22 retained the
single SDRAM1 FF placement (`dq_x[1][8]`); the worst multicorner setup was
**−0.705 ns**, hold **+0.120 ns**. The new cold-corner reports show that
the real bottleneck was the synthetic CPU product-parts/carry chain feeding
the registered mismatch detector; SDRAM2 input capture followed at −0.202 ns
and the DDRAM read-head flag at −0.182 ns. SDRAM1's specifically placed
bit-8 capture path was **+0.894 ns**: removing that placement on intuition
would discard evidence of improvement.

#23 applied the original Model 3's physical synthesis settings, SH3Test's
explicit PLL output clock technique with a **6.666-ns period (150.02 MHz)**,
and the manual seed selection facility. The worst multicorner setup improved
to **−0.086 ns**, hold remained positive at **+0.079 ns**, and all twenty
reported SDRAM capture paths met cold setup (worst **+0.260 ns**). The
remaining worst 150-MHz path is now `m3_ddr3p.c_v[0] -> dp_eng.af_h`, through
the late MLAB read-address select and FIFO head forwarding. #24 prepares
both read-head candidates *in parallel* in stress-only `SWEEP19` mode before
the late select, mirroring the existing two-candidate read-head method in
`m3_ddr3p.RQREG`. Randomized equivalence tests cover read/write forwarding,
pointer wrap and both pop choices. The original DDR probe's FIFO stays
unchanged. Synthesis may choose to replicate memory or logic; Quartus timing,
area, and real hardware still have to validate this experiment.

**Measured #24:** both candidate FIFO head reads compiled, and the former
`c_v[0] -> af_h` DDRAM bottleneck disappeared from the worst-50 paths.
However, the altered placement moved the worst cold setup to SDRAM2
`dq_c[13] -> dq_x[1][13]`: **−0.233 ns** (also −0.194 ns at +100 °C),
with the synthetic CPU multiply checker next at **−0.089 ns**. Multicorner
hold was **+0.101 ns**. The 150-MHz gate still fails, so the #24 RBF is
not qualified. The next controlled comparison changes **only Fitter seed**,
keeping the dual-head RTL, 150-MHz SDC and Model 3 optimization profile
unchanged. A seed trial is an experiment in placement, not a proof of
SDRAM hardware quality.
The #25 / #26 experiments compare Fitter seeds 2 and 3 respectively against
the same #24 dual-head RTL and 150-MHz SDC; each GitHub artifact names its
actual seed. Preserve the best *multicorner* setup/hold result, not the
highest single-corner Fmax or the last build produced.

**Measured #25 and #26:** with identical dual-head RTL, seed 2 measured
**setup −0.225 ns / hold +0.059 ns**, limited mainly by the synthetic CPU
product-parts checker. Seed 3 measured **setup −0.090 ns / hold +0.111 ns**,
with only three of the 50 reported cold setup paths violating; the worst
was `m3_ddr3p.c_wr[0] -> dp_eng.oc[5]`. A detailed path trace showed the
late `r_done` decision feeding a 7-bit ALM carry chain before the outstanding
request counter's flip-flop. #27 keeps the dual-head RTL and seed 3, but
precomputes `oc+1` and `oc−1` from the registered count and selects a result
only if precisely one of `took` and `r_done` is true. Exhaustive 128×4
arithmetic equivalence checks protect the counter wrap/hold behavior. Legacy
DDRAM probe mode retains the original update equation. Timing and physical
board checks are still open; this is another measured RTL experiment.

**Measured #27:** seed 3 with precomputed outstanding-count alternatives
improved the 150-MHz stress PLL from **−0.090 ns to +0.028 ns** setup;
multicorner hold was **+0.052 ns**, and the RBF was archived by GitHub.
The overall FPGA report still lists seven 100-MHz setup violations (worst
**−0.158 ns**), all among the reporter's `ti -> dd` template lookup paths.
These are a separate video/UART clock domain and cannot be accepted as
globally timing-closed merely because the 150-MHz stress domain passes.
The stress-only `PIPE_TEMPLATE` option adds one prefetch clock per text
element and registers the large template ROM output before the numeric
formatter. Legacy probe instantiations keep their previous combinational
template path. A new strictly all-clock timing gate requires **both** the
stress PLL and design-wide worst-case multicorner setup/hold to be
nonnegative. #28 must remeasure all clock domains; any new negative path
keeps its RBF unqualified.

**Measured #28:** the reporter's previously failing 100-MHz timing improved
from **−0.158 ns to +1.571 ns**. The same seed 3, with this new reporter
register, shifted placement and caused two fresh cold setup violations:
150-MHz synthetic CPU DSP-output through 32-bit product-parts carry chain
to byte mismatch flag **−0.274 ns**, and HDMI scaler `ascal.o_div[0][20]`
to `o_div[1][20]` **−0.336 ns**. Multicorner hold remained positive
(overall **+0.070 ns**). Quartus and RBF generation succeeded; the now
strict design-wide timing gate failed correctly. #29 changes **only** the
Fitter seed from 3 to 4, retaining the same pipelined RTL and constraints,
to measure a reproducible placement alternative before risking any further
CPU or HDMI logic changes. #27 remains the best demonstrated stress-PLL
timing result (+0.028 ns), but its reporter misses the all-clock gate.

**Measured #29:** seed 4 keeps reporter timing comfortably positive
(+1.555 ns), improves HDMI setup from −0.336 to **−0.057 ns**, but the
same DSP-output / CPU product-parts path still misses 150 MHz setup at
**−0.275 ns**; hold is positive **+0.080 ns** overall. Quartus produced
an RBF but the strict gate correctly remained red. #30 compares seed 5
with identical RTL, 150-MHz PLL and all-clock gate. The persistent CPU
path suggests a future stress-only arithmetic staging experiment if seeds
cannot close timing; no actual PPC603 or Real3D GPU timing claim follows
from this synthetic checker.

**Measured #30:** seed 5 closed HDMI scaler setup (**+0.136 ns**) and
reporter setup (**+1.818 ns**), but 150-MHz stress setup was still
**−0.272 ns**, now from synthetic CPU DSP `product_full` output into
`mul_bad_byte_q` (with smaller DDRAM command stage misses near −0.054 ns).
Multicorner hold remained positive (**+0.071 ns**). Three controlled fits
with the reporter pipeline and seeds 3, 4, 5 all exposed a CPU checker
path near −0.27 ns, so #31 introduces a **stress-only registered copy**
of the full/decomposed CPU results before their byte comparators. This
adds one clock to the checker and a `cpu_idle` drain signal to the PLL
manager's existing combined idle handshake; pending comparison flags
must flush before the next frequency. The physical PPC603 pipeline and
Real3D GPU remain unmodified. #31 retains seed 5 to isolate the RTL
change. Compile, TimeQuest, on-board counters and pause-drain behavior
must be measured anew; no previous RBF is globally timing qualified.

**Measured #31:** adding the CPU-result stage and its synchronized idle
drain eliminated the earlier synthetic CPU comparator path from the
50 worst setup samples. The next limiting 150-MHz path is in the *first
SDRAM stress engine*, `read_good -> word_index[1]`, at **−0.306 ns hot**
and **−0.210 ns cold**; the next DDRAM read queue path is about −0.070 ns.
Reporter/HDMI timing stayed positive (hot/cold overall hold **+0.078 ns**),
and Quartus produced an RBF, but the global gate correctly failed. #32
precomputes `word_index+4` one cycle before the late SDRAM read-good
branch; the READ REQ/ACK/GAP state sequence ensures the value has settled
after every previous address update. The second SDRAM slot uses the same
RTL. Validate capacity 32/64/128 MB, per-slot data comparison and the
150-MHz all-clock gate anew. This is a timing experiment, not hardware
memory-fault evidence.

**Measured #32:** seed 5 with registered `word_index+4` eliminated the
late SDRAM read-good/address-adder setup failure. The downloaded Quartus
17.0.2 multicorner report shows **overall setup +0.117 ns**, **overall
hold +0.086 ns**, **stress PLL setup +0.117 ns** and **stress PLL hold
+0.088 ns**. Both hot (+100 °C) and cold (−40 °C) worst-50 setup reports
list **zero violations**; the hottest worst setup path is now the HPS
`f2sdram` bridge into `m3_avl_reg` at +0.117 ns. The GitHub workflow
[run #32](https://github.com/bonna79/SegaModel3_MiSTer/actions/runs/46369189288)
passed its final strict timing gate. Its archived `ms2_stress.rbf` has
SHA-256 `2711a7cd3e4a4532221ed9ccc345cda9edb6ddd1119e0381d0b76f667b2cd729`.
At the time of the Quartus #32 result, no external SDRAM pin timing model
or physical MultiSystem 2 test had been completed; a positive internal
setup slack cannot diagnose damaged RAM or guarantee clean boot/gameplay.
The sweep continues to stop at **150 MHz**.

**First physical MultiSystem 2 observation (30 November 2026):** The user
loaded build #32 with one known-good 128-MB SDRAM module. The live video
scoreboard progressed normally at 60 MHz: DDRAM completed windows with
zero reported errors, CPU synthetic counters stayed at zero, and SDRAM1
capacity correctly read **128 MB**, with SDRAM2 absent. However, the SDRAM1
data engine recorded **one** error very early at 60 MHz (`REASON 3`), then
held its own readback loop with zero completed passes. At 65 MHz, roughly
1:58 into that step, SDRAM1 was completing many passes with **zero
current-step SDRAM errors** (`CAPTURE 2` at both frequencies); DDRAM/CPU
errors also remained zero. The top-line `ERR 1` is a sticky *previous*
failure, and `HISTORY FR...` means 60 MHz failed and 65 MHz was still
running. Later images of this same #32 sweep show PASS at every intervening
step through **140 MHz**, including 130, 135 and 140 MHz. In particular,
the controller reached 145 MHz after the full 140-MHz dwell with zero
current-step SDRAM1, DDRAM and synthetic CPU errors. At **145 MHz** the
initial attempt (`TRY 0/3`) then recorded one terminal SDRAM1 error
(`REASON 3`, capture 2), triggering confirmation retries; `TRY 1/3`
also recorded a terminal SDRAM1 error. A later image shows `TRY 2/3`
also reporting `SDRAM1 ERROR 00000001` within 13 seconds, with zero
current-step DDRAM and synthetic CPU errors. A later `TRY 3/3` screenshot
at 3:45 shows **another SDRAM1 error** with 128 MB detected and no
DDRAM/CPU errors. The final screenshot at `TIME 5:00`, `STATE FAIL`,
`ERR 1`, `REASON 3` confirms the intended stop at 145 MHz. At this point
the SDRAM1 capacity display changes to `000MB` and `CAPTURE 1` as the
test engine has been reset/disabled; it is not evidence that the real
module changed size. An actual 150-MHz board test has **not** occurred. The
60-MHz outlier, intervening passes and 145-MHz repeats make *readback
timing/capture margin* an important hypothesis, not a diagnosis of faulty
hardware. The installed 128-MB module passes independent RAM tests.

**First-failure diagnostic revision (Quartus #33 passed; board test pending):**
The SDRAM engine now latches the *first terminal* read error per attempt,
including controller **word** address, 64-bit expected/actual read blocks,
capture choice and failure stage (`TRAIN`, `PROBE`, `ALIAS`, `DATA`). The
fixed-clock video scoreboard synchronizes the stable payload and remembers
the first failure across later frequency changes, displaying the full block
and XOR mismatch even when a later step passes. The unconnected upper chip
of a 64-MB module and unsuccessful intermediate calibration trials do not
count as terminal failures. The display labels indicate the **test stage**,
not a confirmed hardware/timing root cause. GitHub
[#33](https://github.com/bonna79/SegaModel3_MiSTer/actions/runs/46458028460)
passed the strict 150-MHz all-clock timing gate (overall setup
**+0.051 ns**, hold **+0.078 ns**), with 31 offline tests passing. Both
hot/cold worst-50 setup reports show zero violations. The archived
RBF's SHA-256 is
`4124ef347fba2c3b56fe0a359b6b522dd8d92b06042a1aae662f13631eac408f`.
This new diagnostic RBF has **not yet** been tested on the real board.

**#34 diagnostic source revision (FPGA timing gate failed; not board-tested):**
The FPGA now detects the *rising edge* of each synchronized SDRAM1
`first_fail_valid` indication. Each attempt re-arms the SDRAM producer,
so the video logic records a new terminal mismatch at another frequency
**or another confirmation retry**. Two full read-error snapshots are kept
until an explicit restart: the **first** global mismatch and the **latest**
one. `FIRST` and `LAST` summaries show MHz, attempt number, stage and
capture; `DETAIL` displays the selectable 26-bit controller word
address, expected/actual 64-bit reads and XOR. OSD setting `Failure detail`
selects `Latest` (default) or `First` for the video details **without
resetting or changing any DDR/SDRAM test settings**. This is deliberately
two retained snapshots, *not* a complete log of all intermediate faults;
frequency-level PASS/FAIL remains in `HISTORY` and detailed per-case DDR
measurements remain on UART. A full hardware UART capture is still needed
for trustworthy correlation. No production Model 3 CPU or Real3D GPU
datapath is exercised by this standalone synthetic RBF.

**Quartus #34 result (30 November 2026):** The compiled RBF **failed**
the strict 150-MHz multicorner FPGA gate: the worst cold setup slack is
**-0.023 ns**, overall hold **+0.076 ns**, stress-PLL hold **+0.121 ns**.
This is an internal SDRAM read-compare path from `word_index[1]` to
`read_good`, *not* a measured fault of the physical SDRAM module. The
#34 RBF is therefore **not released for board testing**.

**Next RTL experiment (compile and board validation pending):** During
`S_R_REQ`, register the four 16-bit expected SDRAM read words into a
64-bit value. During the subsequent read `S_R_ACK`, compare the returned
data against the registered expected value and use that same value for
the error snapshot. The request/ack states guarantee at least one clock
of separation, including when read acknowledgement is immediate. This
aims to remove the last pattern-generator-plus-compare path at 150 MHz.

**Quartus #35 result:** The registered SDRAM compare eliminated the
read-pattern path from the worst reports, but a different design-wide
150-MHz path is now critical: `m3_ddr3p.rq_rp[0]` to read-last-beat
`rl_q`, **-0.335 ns cold** and **-0.196 ns hot**. Overall hold remained
**+0.049 ns**. The build produced an RBF but **failed** the strict gate,
so it is *not* a board-testing candidate. The next controlled fit uses
the exact same RTL with Quartus Fitter **seed 4** instead of seed 5,
to test placement sensitivity before changing the shared DDRAM read
queue architecture.

**Quartus #36 result (seed 4):** The DDRAM queue's previous failing
`rq_rp`→`rl_q` path is no longer among the 50 cold worst setup paths.
Only the SDRAM1 capture-register path `g_dqp.dq_c[11]`→`g_dqp.dq_x[1][11]`
missed the gate: **-0.023 ns hot**, **-0.006 ns cold**; global multicorner
hold **+0.073 ns**. The RBF remains **unqualified**. Try the same RTL and
SDRAM timing constraints with seed **6**, preserving comparable evidence
and making no memory-interface protocol change.

**Quartus #37 (seed 6) verification:** The new placement cleared both the
SDRAM capture and DDR queue critical paths: measured multicorner
**setup +0.062 ns, hold +0.038 ns** overall. The workflow completed its
Quartus compilation, RBF archival and strict TimeQuest timing gate. Its
2.5-MB RBF has SHA-256
`fd77dea4d1fef456006f8fc24d9c260b45ba91d69cab8add9f7fb2535ce5dc3b`.
This has not yet been board-tested; previous #34–#36 RBFs failed their
respective internal timing gates and must not replace the #37 candidate.

**Selectable sweep start (compile and board verification pending):**
The OSD has a `Sweep start` selector: `Auto 60` (default) or any starting
step 65, 70, ..., 150 MHz. Changing the selector **does not affect an
active test**; press `Restart selected sweep` to apply it. The controller
then begins at that step and still advances in 5-MHz increments to 150,
subject to the existing fatal/retry-stop policy. Entries below the start
frequency remain `.` in `HISTORY`; they are **not** counted as passing.
An invalid setting safely falls back to 60 MHz. Because the first data
error is recorded and allowed to continue while a *later* error triggers
three confirmations, starting directly at 145 MHz can change whether
that MHz triggers retests compared with the full 60-MHz sweep. This
does not select a different physical DDRAM clock or bypass PLL drain.

## Protocol for final integrated RBF

1. Confirm HPS has enabled the DDRAM port; wait for all outstanding commands
   to finish before changing the PLL; assert test logic reset.
2. Program the next PLL setting and **wait for acknowledgement**; require
   20 ms continuous PLL lock. Full PLL register readback remains unimplemented.
3. Run the existing DDRAM probe cases, synthetic CPU ALM/DSP and SDRAM
   patterns concurrently. The isolated sweep sets `MAXQ=32` so the
   1/2/4/8/16/32-outstanding-read cases are **included** rather than skipped;
   physical coverage still needs confirmation from an actual board log.
   Capture DDR errors, latency, bandwidth and SDRAM/CPU
   error counters. DDRAM writes target an 8-MiB HPS physical region at
   `0x30000000`; confirm that this region is safe on the running HPS image
   before using the test on hardware.
4. Maintain each frequency for five minutes, with a minimum complete set of
   DDR windows and at least one complete write/read pass on **each enabled
   SDRAM slot**. A missing heartbeat, PLL unlock, or data error is a
   **FAIL**, not a timeout to be silently ignored. Preserve the first failure
   reason **within each attempt**; continue after recoverable data errors.
5. Pause new memory requests, drain responses, save a result, and then move
   upward by 5 MHz even after the first error. If an additional error has
   been observed, keep this frequency and run three independent five-minute
   retests. At least one failed retest ends the sweep after the third report.
   A step with no DDR completed window may advance/retry only after a safe
   drain; otherwise stop immediately. Complete the sweep after 150 MHz or
   abort on fatal PLL/drain faults. Missing subsequent rows remain `NOT_TESTED`.

Recommended run sequence after real timing closure and RBF generation:

- 5-minute steps: entire 19-step sweep **95+ minutes** without confirmations;
  each triggered sequence adds **15 minutes**, plus PLL and log overhead.
- Repeat 140 MHz for **2 hours** with DDRAM+SDRAM+CPU fabric simultaneous.
- Run **6–12 hours** at the intended stable 140-MHz profile, cold and warm.
- Sign off only after multiple builds/seeds, timing closure, and real Model 3
  gameplay; a synthetic RBF passing alone never guarantees a working game.

## Logging

`tools/probe/log_ms2_stress.py` captures the probe's `C`, `M`, `D` and new
`S` (per-frequency summary) UART lines into timestamped JSONL and a **19-row
CSV**, one frequency per row, recording actual DDR windows and errors, the
detected capacities (`S1_MB`, `S2_MB`), secondary errors (`S2_ERR`) and
secondary completed passes (`S2_SP`). A separate `ms2_attempts_*.csv` keeps
every `TRY 0` through `TRY 3` individually, including the error count, size,
reason and PASS/FAIL. **The 19-row CSV retains earlier errors even if the
three confirmations later pass.** For example:

```sh
python3 tools/probe/log_ms2_stress.py \
  --serial /dev/ttyUSB0 --baud 115200 \
  --board 'MiSTer MultiSystem 2' --sdram 'single 128 MB' \
  --expected-sdram1-mb 128 --expected-sdram2-mb 0 \
  --hps-ram '1 GB LPDDR (exact part unknown)' --output-dir ./logs
```

For a saved capture, use `--input capture.txt` instead of `--serial` (or pipe
the capture to standard input). The script cannot identify a memory chip
part number magically: board and RAM type are **operator metadata** unless
a dedicated EEPROM/SPD/HPS hardware query can actually establish them.
The RBF itself has no portable direct access to Linux files; UART logging
requires a physical connection and `pyserial` for the host program. If no
UART is accessible on a board, implement an HPS-bridge log transport in the
RBF first. Untested CPU or SDRAM rows are explicitly `NOT_TESTED`;
disabled SDRAM2 is `NOT_PRESENT` after a complete `S` report.

The logger also writes `ms2_diagnosis_<timestamp>.json` with a **hypothesis,
not a verdict**, for each subsystem. A fresh failure above a previously
verified passing frequency suggests FPGA clock/CDC/SDRAM capture timing margin;
a failure from 60 MHz with no lower-frequency pass suggests baseline memory,
slot, supply, wiring, controller or read-capture trouble. An occasional higher
PASS after a lower FAIL is treated as intermittent rather than a clean
frequency threshold. `--expected-sdram1-mb` and `--expected-sdram2-mb` enable
comparison with physically known module sizes; mismatches or changing detected
sizes are flagged, but cannot alone prove a bad memory chip. Never infer that
HPS DDR silicon is defective from failures of the FPGA DDRAM client clock.
The JSON additionally contains `cross_subsystem_events`: a DDRAM-only fault
points towards the FPGA DDR bridge; an SDRAM-only fault points towards that
slot/read-capture path; simultaneous DDRAM/SDRAM/CPU failures call for checking
the shared PLL, power and timing before suspecting multiple defective parts.
To confirm a hardware defect, repeat a cold/warm test and compare with a
known-good module on the same controller and frequency.
The diagnosis JSON also has `retest_events` and `results_by_try`; it reports
`RETEST_FAILED_STOP`, `RETESTS_PASSED_CONTINUE` or `RETESTS_INCOMPLETE`.
In the continuing sweep, e.g. PASS at 130/140 MHz and FAIL at 150 MHz
provides a frequency-threshold clue; FAIL at 135 MHz followed by PASS at
140 MHz highlights intermittence. **Do not count an isolated 150-MHz FAIL
as proof that the physical SDRAM chip is defective**: the FPGA clock and
the DDRAM client are also being pushed. The first failure within each step
is preserved as `REASON`, while the per-resource error counts remain visible.

**Important:** The *legacy* `ddr3_probe` still supports four clocks; the
separate `ms2_stress` build enables nineteen clocks and the `S` summary.
A CSV row at a frequency is evidence only when it appears in captured UART;
an absent row is `NOT_TESTED`. Never manufacture a passing report from RTL.

## Double verification before hardware testing

```sh
python3 tools/probe/verify_ms2_sweep.py
python3 -m unittest discover -s tools/probe -p 'test_ms2_stress.py' -v
python3 tools/probe/check_ms2_project.py
```

These validate the 19 register combinations, PLL VCO range and the CPU math
identities, and exercise raw-log/CSV generation with **synthetic** UART lines.
Still required: build the Quartus 17 RBF in GitHub Actions, fix any synthesis
issues, verify both capacity detectors, the drain handshake and HPS DDRAM
reserved-region safety,
perform TimeQuest multi-corner analysis at **150 MHz** (including SDRAM pin
setup/hold), simulate PLL reload/reset, and test on actual MultiSystem 2,
SuperStation One and DE10-Nano configurations as applicable. Every board is
qualified individually, not assumed compatible by model name alone.

## Separate GitHub compilation

Pushes affecting stress code on branch `ms2-60-150-stress-sweep` trigger
`.github/workflows/ms2-stress-build.yml`. The workflow runs static checks,
then attempts Quartus 17.0.2 Lite synthesis inside a pinned third-party
container with network disabled, and archives any resulting compressed `.rbf`
plus timing reports. A CI job existing does **not** mean an RBF has been built;
check its *success status*, artifact and timing report before downloading.
