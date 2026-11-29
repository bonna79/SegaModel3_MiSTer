# MultiSystem 2 — test list (140 MHz only)

All hardware tests are **pending**. Use one 128 MB SDRAM and the same MRA,
ROMs and MiSTer firmware on both machines. Do not modify `main`, the CRT 15
kHz work or a known-working SuperStation One RBF.

## 1. [ ] `ms2-140-bootdiag` — scheduled for Emanuele to test later

Branch: https://github.com/bonna79/SegaModel3_MiSTer/tree/ms2-140-bootdiag

- [ ] Compile its 140 MHz single-SDRAM RBF with Quartus Lite 17.0.0.
- [ ] Compare exactly the same RBF on SuperStation One and MultiSystem 2;
      record the RBF SHA-256 and firmware version.
- [ ] Set **SDRAM capture phase: Auto**, **SDRAM calibration: Show**.
- [ ] Record the four hex values on overlay row 5 (three cold boots per
      board), plus calibration offset, status code, width and last step.
- [ ] Record whether Daytona USA 2 / Sega Rally 2 reach the game or hang
      with OSD visible; photograph the result.
- [ ] Supply `Model3.sta.summary`, `Model3.sta.rpt` and `Model3.fit.rpt`.

Do not mark it passed until the real board has run it. Diagnostic branch
`ms2-140-bootdiag` does not attempt to fix the loading issue.

## 2. [ ] `ms2-140-smart-ram` — build and validation pending

This separate experiment retains 140 MHz. OSD **SDRAM read capture: Auto
140** tries capture depths CL+2, CL+1 and CL+3, each with the existing fine
phase sweep and read/write verification. Loader remains blocked until one
candidate has a sufficiently wide, verified window. If all three fail or
the calibration hangs, MiSTer reports a failure and the core does *not*
download a ROM into memory whose read path has not passed training.

- [ ] Simulation/regression against the original SDRAM and loader tests.
- [ ] A Quartus 17.0 single-SDRAM 140 MHz fit with all-corner timing reports.
- [ ] Three cold boots and one warm boot on each board; compare readout.
- [ ] Check MiSTer OSD **Save Settings** persists the choice **Auto 140**;
      verify that the electrical phase is *retrained* after RBF reload.
- [ ] Verify no ROM downloads precede successful SDRAM calibration.
- [ ] Verify the error message and loader block for failed calibration.
- [ ] Verify gameplay and visual integrity of Daytona 2 and Sega Rally 2.

The FPGA cannot retime the physical HPS DDR/LPDDR controller at runtime.
Its `DDRAM_*` interface remains clocked by the 140 MHz core clock and
honours the HPS ready/busy handshake. A real DDRAM read/write stress test,
independent from SDRAM training, remains an additional task.

## 3. [ ] Final 140 MHz timing closure and hardware validation

- [ ] Check CPU, Real3D/GPU, SDRAM capture/setup/hold and DDRAM interface
      paths in every TimeQuest corner, on several fitter seeds.
- [ ] Repeat on the MultiSystem 2; distinguish a RAM training failure from
      an FPGA internal timing failure with the diagnostic overlay.
- [ ] Merge only after correct game startup, no graphical corruption and
      successful timing closure. No lower-frequency fallback.
