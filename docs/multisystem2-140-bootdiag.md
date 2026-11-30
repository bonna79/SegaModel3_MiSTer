# MultiSystem 2: Sega Model 3 at 140 MHz

This is a **diagnostic experiment**, not a timing-closed or released RBF.
The branch is based on `main` and retains its 140 MHz PLL, SDRAM capture
calibration, DDRAM interface, CPU and Real3D implementation. It builds for
**one SDRAM** (`sys/sys_analog.tcl`), as supplied on MultiSystem 2. Do not
enable dual SDRAM, the CRT work or unrelated performance experiments.

## First test: unchanged RBF, both boards

1. Use the *same exact* 140 MHz RBF file on the SuperStation One and the
   MultiSystem 2, with the same MRA and ROM set. Record the RBF SHA-256 and
   MiSTer firmware versions. Never compare a release RBF with a debug RBF.
2. Do a real power-off/power-on on each board. In the core OSD select
   **SDRAM capture phase = Auto**, **SDRAM calibration = Show**; reset the
   core to re-run calibration. Record the calibration result: offset, code,
   passing-window width and last step. The calibration display alternates
   with the FPS display in its usual box.
3. Re-test after a warm restart. Record whether the OSD and core video both
   appear, whether the game's ROM download/progress occurs, and whether a
   game starts at all. The OSD alone does not establish that the CPU runs.

The calibration codes (from `m3_system.ccode`) are: 0 centred, 1 clamped,
2 outside permitted phase band, 3 narrow window, 4 no passing window,
5 all phases passed (ambiguous), 6 final verification failed. Values 2,
4, 5 and 6 require investigation; **a code 0 alone is not proof that
SDRAM is stable for game traffic**.

## Diagnostic RBF from this branch

The `M3_MS2_BOOTDIAG=1` build flag in `Model3.qsf` changes only the *existing*
debug overlay's **row 5** (counting from row zero). The game is still held
in reset by the original logic; this patch deliberately does **not** force
calibration done, ignore DDRAM readiness or alter PLL phases. The overlay
is enabled by default in a non-release build, and can be hidden or shown
with the usual overlay option.

**Bootscope build variant:** `M3_NO_XCAP=1` removes the extended CPU exception
capture circuitry (overlay rows 8–11 read as zero) to reduce FPGA resource use.
It does not change CPU, Real3D GPU, SDRAM or DDRAM functional logic. The first
build with exception capture enabled failed to fit: 4,260 LABs required versus
4,191 available. This lean variant must still pass fitting and TimeQuest
checks before it can produce a usable diagnostic RBF. If row 5 shows all gates
ready but the game hangs, exception/CPU progress instrumentation will require
a separately sized build.

| Row 5 column | Hex value | Meaning |
| --- | --- | --- |
| 0 | `0xxxxxxx` | Count of bytes received by the game loader |
| 1 | `140000XX` | 8 boot gates, bit meanings below |
| 2 | `0xxxxxxx` | Raw first-SDRAM calibration status, below |
| 3 | `140100XX` | 8 loader/reset bits, below |

`140000XX`, low byte:

| Bit | Mask | When set |
| --- | --- | --- |
| 7 | `80` | PLL/memory reset released (`mem_rst_n`) |
| 6 | `40` | SDRAM controller initialized (`mem_ready`) |
| 5 | `20` | Read-capture calibration finished (`k_done`) |
| 4 | `10` | SDRAM usable (`mem_ready && k_done`) |
| 3 | `08` | HPS DDRAM marked ready (`ddr_ok`) |
| 2 | `04` | DDRAM bridge requests enabled (`ddr_go`) |
| 1 | `02` | ROMs fully loaded (`rom_loaded`) |
| 0 | `01` | ROM loader busy (`loader_busy`) |

When fully initialized and idle, expect **`140000FE`**. At the beginning
of a transfer, the loader-busy bit can be one and the ROM-loaded bit zero.
If `k_done=0`, inspect SDRAM calibration/PLL first. If `ddr_ok=0`, inspect
the HPS DDRAM handshake. If both are one but the byte count is stuck,
inspect loader/ROM and DDRAM traffic. If `140000FE` is present with the
game still frozen, inspect CPU reset/PC, SDRAM data integrity and core
timing. These are *diagnostic branches*, not proof of a single cause.

Calibration word at column 2:

- Bits `[24:19]`: flags `{verify, out, clamped, all, narrow, none}`.
- Bits `[18:12]`: width of passing phase window (0–48).
- Bits `[11:6]`: last passing phase (0–47).
- Bits `[5:0]`: selected capture phase (0–47).

`140100XX`, low byte: bit 7 reserved; bit 6 `ioctl_download`, bit 5
`ioctl_wr`, bit 4 `ioctl_wait`, bit 3 `ld_ovf`, bit 2 system reset
`rst`, bit 1 `sd2_ok` (normally one with the single-SDRAM build), bit 0
external reset request. An idle running core ordinarily shows `14010002`.

Decode a photo/transcription of the three right-hand words with:

```sh
python3 tools/ms2_140_decode.py 140000FE 00023506 14010002
```

This example means all startup gates are released, 35 passing steps,
last step 20, capture phase 6, no calibration error flags, no loader
activity and no reset request. The three words are diagnostic readings,
not a complete test of memory correctness or timing margin.

## Verification gate before any merge

- Quartus Prime Lite **17.0.0 Build 595**: compile the one-SDRAM RBF,
  preserve `Model3.fit.rpt` and all setup/hold/recovery timing reports.
- Confirm the diagnostic overlay appears on *both* boards, record all four
  row-5 values and calibration status across at least three cold boots.
- Run Daytona USA 2 and Sega Rally 2 on the unchanged 140 MHz baseline
  first; compare the exact same RBF/ROM across boards. No 130 MHz fallback.
- Do not merge until the failure is localized, corrected, independently
  checked, and the full build meets the required timing margins. The
  upstream project explicitly reports that 140 MHz timing is **not closed**.

No hardware result, timing closure or successful MultiSystem 2 game boot is
claimed by this branch.
