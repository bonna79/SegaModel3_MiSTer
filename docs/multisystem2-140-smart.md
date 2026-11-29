# Experimental Auto 140 for MultiSystem 2

**Do not merge or distribute as a release until synthesized, timing-checked
and tested on hardware.** This branch builds the single-SDRAM core at the
original 140 MHz and leaves CPU, Real3D, SDRAM output clock, DDRAM fabric
clock and the HPS physical memory controller at their original settings.

## OSD

- **SDRAM read capture: Auto 140** — new default on this branch.
- **SDRAM capture phase: Auto** — keep this on Auto for each startup test.
  Smart mode always uses its verified Auto phase even if an old saved manual
  phase remains selected in the OSD.
- **SDRAM calibration: Show** — displays the existing fine-calibration
  result in the FPS box; the debug overlay's row 5 additionally identifies
  which read latency was selected (0=CL+2, 1=CL+1, 2=CL+3).
- CL+2, CL+1 and CL+3 remain as explicit diagnostic overrides. Reload the
  RBF after changing the read latency; an OSD reset alone does not restart
  the full calibration and changing it while running can spoil the picture.

MiSTer's **Save Settings** command persists the *Auto 140 selection*, not
the chosen 149 ps PLL offset; that offset must be measured again after the
next FPGA configuration. There is no automatic SD-card write from this RTL.

## Startup sequence

1. Initialize the single SDRAM as before, with the core at 140 MHz.
2. Try CL+2. The original `m3_sdr_cal` writes 64 test lines, performs four
   48-step capture-clock sweeps (~149 ps each), checking multiple reads per
   step with turnaround traffic, then verifies the final selected phase.
3. Require at least 18 passing phase steps and none of these flags: no
   window, narrow window, all steps pass, outside safe timing band, or
   final verification failed. A clamped safe-band choice may pass.
4. If a **completed** calibration fails, reset only its test engine and
   repeat with CL+1, then CL+3. The loader is still blocked while trying.
5. If one passes, retain its capture depth and fine phase until the FPGA
   is reconfigured. The loader may then write the ROMs into SDRAM/DDR.
6. If every candidate fails, hold ROM loading and show a MiSTer OSD error
   instead of deliberately booting from an unverified SDRAM read path.
   A 3-second watchdog also reports a stuck memory transaction; this does
   **not** force a reset while a write/read remains in flight.

Only *read-capture latency/phase* is tuned. The write-clock phase is fixed
and verified indirectly by reading back the written test patterns. A
failing write path cannot be corrected by this mode. MiSTer's `DDRAM_*`
port already observes `DDRAM_BUSY`, `DDRAM_DOUT_READY` and the HPS startup
gate; it cannot program the ISSI LPDDR controller's physical timings.
Do not mistake a passed standalone SDRAM/DDR memory test for whole-core
140 MHz timing closure: original TimeQuest setup slack is negative, and
CPU/Real3D routing may still corrupt a game despite successful training.

## Two independent checks still required

1. Run the existing RTL regression suite and Quartus 17.0 full-chip
   synthesis/TimeQuest (all corners, several seeds); record setup and hold
   slack. None was run in this development environment.
2. Test the same RBF on SuperStation One and MultiSystem 2 with the same
   ROMs, capture the boot diagnostic overlay and the calibration status on
   multiple cold boots, then exercise Daytona USA 2 / Sega Rally 2.

The baseline diagnostic branch must be tested **before** this one:
[`ms2-140-bootdiag`](https://github.com/bonna79/SegaModel3_MiSTer/tree/ms2-140-bootdiag).
The tracked list of pending tests is `docs/multisystem2-140-tests.md`.
