# Handoff

## Update (2027-01-01): bgBL at 120 MHz board-tested, not closed; close120-bgbl in main as the new base

`main` takes branch `close120-bgbl` (study R264-R273, D-103 - D-108). It carries the design of bgBL, which I ran on the
board at 120 MHz on 2027-01-01: k20a + the rebuilt cycle-savings bank (r47f) + the four geometry forms (M3_R3OVL / FTT /
MDL / CUT, the collaborator's savings rebuilt exact) + M3_R3EMPTY + M3_R3LATE. Daytona 2's light sections are back to
58 fps. **It is a board-test build, not closed**: system setup fails by 2.18 ns at slow 100. It replaces k20a as the base
(D-108), and the target stays 120 MHz with 140 as the OSD overclock (D-103).

**The board-tested build**
- RBF `sm3-builds/close-today/f120/rbf/Model3_bgBL_s2.rbf`, 4,649,104 bytes, md5 **9ddbfeff59af24afb131b41996a17ec9**.
  Fit `sm3-builds/close-today/f120/fits/bgBL_s2` (database kept; rtl.md5 lists its files), tree
  `sm3-builds/close-today/f120/v/bgBL` (v/bgB + M3_R3LATE; bgB = r47f + r45p3's geometry files + EMPTY; the tree's rtl
  matches the fit's rtl.md5 but for the unused rtl/cpu/new the fit script copies in). Map `fits/bgBL_map`.
- Timing (Quartus 17.0): **system setup -2.184 ns (slow 100, TNS -2,079.6, 4,399 endpoints) / -2.128 (slow -40, TNS
  -1,479.7, 3,372 endpoints)**; at slow 100 1,911 of the endpoints in the CPU core, 389 in the I-cache, 247 in the geometry,
  168 in the D-cache; fast corners positive. Least hold +0.078 ns (fast -40), MLAB +0.195; HDMI +0.623 / +0.411, clk_hps
  +0.478 / +0.673. Recovery >= +0.458, removal >= +0.348. ALM 41,425 / 41,910, LABs 4,190 / 4,191, M10K 536 / 553, DSP
  85 / 112. First retiming pass 0 ps (k20a's very-low mode).
- The board (2027-01-01, 120 MHz; installed as Model3.rbf, bgL kept as Model3.rbf.bgL2, the bank alone as
  Model3.rbf.r43k10, k20a as Model3.rbf.k20a):
  - bgBL: Daytona 2's light sections peak at 58 again.
  - bgL (the same without the bank): Sega Rally 2 mostly full speed, the start line at 39 for about a second, 1-2 slowdowns
    a track to 48-55, about 55-56 on average; Daytona 2 track 1 mostly 30; VF3 full speed; Scud Race track 1 mostly full
    speed, the bridge at 49 (was 30), track 2 about 50 (was about 42).
  - r43k_s10 (the bank alone): Daytona 2, the bank plainly noticeable, peaks of 57-58.
- Cycles against k20a: the bank -3.090 % D2 4302, -2.061 % D2 7348, -2.692 % SR2 busy cycles (closed-loop replay, exact);
  the geometry forms -7.66 % of D2's geometry clocks (17 -> 3 census frames over a 120 MHz vblank); with EMPTY on too, the
  four are -7.69 % against EMPTY alone (8 -> 1 frames over).

**A build from main is the board-tested design** once the fit's own settings are set (made by f120/tools/mapm120.sh /
fitm120.sh, not in main's qsf): `source sys/sys_dual_sdram.tcl` for sys_analog.tcl, `VERILOG_MACRO "M3_RELEASE=1"`, SEED
2. The tree's sdc carries the stopped rebuild's double-unit block and the CPU bar, which the fit script turns off; main has
neither. Main's qsf now turns on M3_R3LATE, M3_R3EMPTY and the four geometry macros.

**What close120-bgbl brings in** (fuller entries in the study):
- the bank (R267, R270), all in the SDRAM controllers and the Real3D intake, m3_system parameters on by default:
  - e1x: the second 8E copy in another bank (r3d_mem E1X, m3_system cb_sdr);
  - g2b + ng + pfq: r3d_mem's taking / written group pair (G2, with gce's copy), the next request a clock sooner (NGAP),
    r3d_cmd's FIFO limit 28 (PFQ);
  - B2: the work RAM over both chips' banks (m2_sdram BXC, m3_sdr2 / SDR2_BXC, with r5b's eight-bank forms on SDRAM2);
  - pwx: an 8E group's two copies as one pair write (m2_sdram PW2 / PW2_X, r3d_mem PW2, with psw / dnr);
  - wrt, eak, wta (with tbe, wrr v3, xfa): the write's tWR-only wait, its early acknowledge, a write 3 clocks after the
    last READ, on both SDRAMs;
  - RFD and CSW are built in and off (SDR_RFD 0, SDR_CSW 0: measured slower / mixed);
  - sim/system sdram_dev.h / tb_m3_system.cpp: the device model's BXC / CSW and the 8E dump's e1x address;
- the four geometry forms (R269): r3d_geo, r3d_vpu, r3d_ucode_su / r3d_ucode_pkg and the generated r3d_ucode.h, gen_ucode.py's
  MODELS / CULLTS kernels, the new bench sim/real3d/tb_r3d_short.cpp; plants OVL_PLANT / FTT_PLANT / MDL_PLANT / CUT_PLANT;
- Model3.qsf: M3_R3LATE, M3_R3EMPTY and the four macros on;
- sim/system/tb_m3_system.vlt: one comment reworded so Verilator doesn't read it as a metacomment (the system bench
  builds from main again);
- README: the collaborator's credit for the geometry savings (D-84, D-105). THIRD_PARTY unchanged: the geometry forms are
  my own implementation.

**Verification of the merge** (f120/mrg2, f120/v/mrg_bgbl and mrg_bgbl_p; lines "mrg2" in f120/log.md):
- bgBL's tree differs from k20a's (the tree main's last merge came from) in 14 files plus the new tb_r3d_short.cpp; the
  sdc, Model3.sv, sys/ and every CPU file are k20a's. Each was merged three-way into main over k20a's tree (git merge-file),
  so main's comment clean-up and conventions stay; three conflicts (m2_sdram, r3d_mem, m3_sdr2) were comment tags only, taken
  as bgBL's code in main's tag style, and the new lines' round prefixes go ("(f120 r43 wta)" -> "(wta)"). Strip-and-compare
  (comments and strings removed) against bgBL: every file code-identical but m3_system (no CPU_NEW generate), main's bench
  paths (tb_m3_system.cpp, prof2.h, system.mk, Makefile), the qsf's CPU instance names, the sdc (main's, as before) and the
  plants' names (r3d_geo / r3d_vpu). sys/ is equal.
- Nothing of main's is lost: every file main changed since k20a's tree is either untouched by bgBL or merged over it;
  tb_m3_system.vlt and tb_r3d_rast.vlt (main only) stay.
- Left out as fit-only: M3_RELEASE=1, the dual-SDRAM tcl line, SEED 2, the sdc's double-unit / bar block (main has none).
  bgBL has no hrg pad (that was r44's trees only).
- quartus_map --analyze_file (Quartus 17.0) on the 9 changed RTL files, in the map's folder: 0 errors, 0 warnings each.
- quartus_map with the board settings (fits/mrg_bgbl_map): 41,389 ALMs, 53,699 registers, 3,700,000 block memory bits,
  85 DSP, 324 warnings, as bgBL_map; the Resource Usage Summary, entity, RAM and DSP tables IDENTICAL to bgBL's once
  g_cpuo.u_cpu reads u_cpu.
- Lint (Verilator -Wall): the geometry unit with the four + EMPTY and with the four alone, 116 warnings each, the same lines
  as bgB's; the bank's modules (m2_sdram 31, r3d_cmd 10, r3d_mem 14, m3_sdr2 47), the same lines as bgBL's.
- tb_r3d_short: adversarial and inside the guard, 200,000 cases each, IDENTICAL to r45's v3 runs (MODELS 0 words different
  where the guard holds, CULLTS 0; flags 0 wrong).
- Geometry bench: the four, VF3 6ff3c79a / D2 4a7ffedb, fatal 0, IDENTICAL to bgB's g4B; OVL_PLANT, FTT_PLANT, MDL_PLANT and
  CUT_PLANT each stop on their own check. The four + EMPTY with --empty: VF3 d8bad428, D2 6743ad65, Scud DX a3238380,
  IDENTICAL to bgB's g5B logs.
- Rasteriser bench: 37cd3642 / c74ea75c / 9dc6326c / 134758dd, fatal 0, IDENTICAL (rasteriser RTL unchanged since d5).
- No CPU file changed, so the clean tree, cpub / cpux, fpub and the differential are k20a's by construction (not re-run).
- The closed-loop replay (r43/rbuild43b.sh, r47f's flags) built from the merge's proof tree (v/k20a_p + the branch's files)
  and the merge tree: D2 4302 / D2 7348 / SR2 output md5 IDENTICAL to rep_r47fc (7737e1ff / b4d5ed75 / d0b893ca), busy
  cycles +0, r3dw equal, no check fired.
- main's sim/system/tb_m3_system.vlt did not build under Verilator 5.054: a comment line beginning "// Verilator" (3412baf's
  clean-up) is read as a metacomment. The branch rewords it; the system bench builds again.
- sysb24b of the merge tree (DIRN 2048, --sd2-bxc, the four + EMPTY, no LATE, as bgB's run): 0 diff lines against sys_bgB
  (wall-clock removed), fatal 0, 80 frames, bus records 1,078,786, second SDRAM missing 0. LATE is not in either run; it is
  r45-checked logic in r3d_cmd and board-tested in bgL / bgBL.

**What remains**
1. **Area recovery on bgBL, next.** The base is full and fragile. On fresh seeds (lane r48, Part B, R271) bgBL meets the
   board-test rule on s14 only at the four-seed mark: s15 is a broken placement (-9.605 ns, u_geo's cnt -> MLAB path; hold
   fast -40 -0.019), s16 fails HDMI (-0.159 / -0.431), s17 could not fit (routing failed after 2 h 44 min; LABs 4,190 / 4,191
   on the others). After the mark s18 fails HDMI and s19 meets the rule (-3.170 ns). I chose bgBL on the board results.
2. The rest of the fresh-seed re-test (s18-s21, s22 spare). At s14-s17, paired against k20a, r47f -37 ns s100 TNS (SE 315),
   r44d -41 (SE 261), r45p3 -98 (SE 189): level within noise, none better. k20a's own fresh-seed mean is -1,792 against
   -1,597 on its selection seeds, so the "costs slack against k20a" verdicts of R264-R270 were partly k20a's luck there.
3. Closure at 120 MHz on bgBL: no seed closed (-2.184 ns best so far).
4. The Real3D's dependence on the CPU netlist (D-104): the margin forms of r41 / r44 halve it but are not in the base.
5. Scud Race DX's census frames f006120 / f006150 differ between the RTL and the model (R273). Open.
6. The README's speed section still gives older board figures.
7. Rules in force: D-96 - D-108; judge on eight paired seeds, fresh ones where the base was chosen (R271); the retime mode
   read from a map in four minutes (R270); replays only from a proof tree, on the closed loop for anything touching the
   intake or the SDRAMs (R267); at most 2 Quartus jobs on the machine.

**Findings since k20a, the wrong ones included** (full entries in the study, R264-R273)
- R264: wcn cut the MMU / SPR bank enables two levels and took the FPU / I-cache terms out; held (k20a -227 ns, r37c level).
  Its v1 forgot that a misaligned lfs is a small-unit result.
- R265: the geometry main machine's depth is synthesis's shared enable; only parallel_case cut it (not provable).
- R266: Daytona 2 is CPU-bound at 120 (4302 needs 8.6 %, 7348 1.3-1.8 %); Sega Rally 2 is Real3D-bound.
- R267: the replay bench lacked M3_DMADIR (since 2026-11-27), DSPC / HRL / DLSEL and the real intake; the bank is exact.
- R268: the retime mode is not what moves the Real3D (corr -0.03 over 53 fits); retiming off fits and costs; margin forms
  halve the netlist dependence, not the level.
- R269: the collaborator's geometry forms rebuilt register-fed and exact under guards; EMPTY exact on three games.
- R270: the bank costs slack as fitted (-288 ns), the rebuild moves the loss (-247 ns); gce was a wrong turn; a SIGSTOP inside
  qgo held the Quartus lock.
- R271: the k20a seeds favour k20a; on fresh seeds r47f / r44d / r45p3 are level with k20a, and bgBL is full and
  fragile (1 of 4 fresh seeds at the mark meets the board rule, one broken placement, one that does not fit).
- R272: bgBL on the board; R273: Scud DX's two frames.

| Work | Where | State |
|---|---|---|
| bgBL (board-tested, 120 MHz, not closed) | `main` (from close120-bgbl); tree f120/v/bgBL, fit f120/fits/bgBL_s2, RBF f120/rbf | merged; board OK 2027-01-01 |
| bgL / bgE / bgB (board builds) | f120/v/bgL etc., fits/*_s2, rbf | bgL board-tested (SR2, D2, VF3, Scud) |
| The bank r47f / r43k | f120/v/r47f(_p), v/r43k(_p); rbf/Model3_r43k_s10.rbf | in bgBL; r43k_s10 board-tested |
| The geometry forms v3 | f120/v/r45a (macros off), v/r45p3 (on) | in bgBL |
| Real3D margin stacks (r41s / r41u / r44d) | f120/v/r41*, v/r44* | proven, held |
| wcn / r37c; mxh / mxr probes | f120/v/r37, r37c; v/r38a-e | held |
| The fresh-seed re-test | f120/fits/*_s14 ... s22, r48/ | s14-s17 in (R271); the rest running |
| The merge's checks | f120/mrg2, v/mrg_bgbl(_p), fits/mrg_bgbl_map | see above |
| k20a (the previous base, fallback) | f120/v/k20a, fits/k20a_s2, rbf (md5 0274a558) | superseded |

## Update (2026-12-30): k20a at 120 MHz board-tested, not closed; close120-k20a in main as the new base

`main` takes branch `close120-k20a` (study R251-R263, D-99 - D-102). It carries the design of k20a, which I ran on the
board at 120 MHz on 2026-12-30: Daytona 2 works but often drops to 30 fps (it needs about 140 MHz), VF3 runs mostly at
full speed, Scud Race works. **It is a board-test build, not closed**: system setup fails by 1.96 ns at slow 100. It
replaces rq33 as the base, and the work stays at 120 MHz (D-99).

**The board-tested build**
- RBF `sm3-builds/close-today/f120/rbf/Model3_k20a_s2.rbf`, 4,642,716 bytes, md5 **0274a558aa2e3a12b7a1127129cc5703**
  (quartus_asm on the fit's database). Fit `sm3-builds/close-today/f120/fits/k20a_s2` (database kept; rtl.md5 lists its
  files), tree `sm3-builds/close-today/f120/v/k20a` (k15 + RH v2 + idiv4 / mds + dirn2k, Model3.sdc 6b394e68; the tree's
  rtl matches the fit's rtl.md5 but for the unused rtl/cpu/new the fit script copies in). CPU proof tree `v/k20a_p` (k15's
  proof tree r31C_s1_p + the three CPU files): the replays and every CPU bench are built from it, never from the fit tree.
- Timing (Quartus 17.0): **system setup -1.960 ns (slow 100, TNS -1,361.9, 3,066 endpoints) / -1.854 (slow -40, TNS
  -906.1, 2,208 endpoints)**; 1,740 of the slow-100 endpoints in the CPU core, 314 in the tile fetcher, 216 / 143 in the
  I- / D-cache, the rest spread; fast corners positive. Least hold +0.116 ns (fast -40), every clock and corner positive.
  HDMI +0.492 / +0.273, clk_hps +0.233 / +0.490 (slow 100 / slow -40). Recovery >= +2.379, removal >= +0.270. ALM 41,303 /
  41,910, LABs 4,191 / 4,191, M10K 536 / 553, DSP 85 / 112. Retime mode 462 (u_rast 237, u_geo 102).
- k20a's eight seeds (s2 s3 s5-s7 s10-s12): s100 means -2.134 / -1,597 / 3,458 failing (sd 0.209 / 271), sn40 -2.029 /
  -1,141; seed 2 is the best worst slack, seed 3 the best TNS (-1,176). 0 of 8 closed. Paired against k15 (the last 120 MHz
  base): TNS +96 ns (SE 137, 6 of 8 better), worst +0.053; HDMI passes on all eight; the least hold over every clock +0.076 (s3, fast -40).
- Cycles against k15 (exact, replays on the proof tree): D2 -0.081 %, SR2 -1.293 % busy cycles.
- The board: I installed it as Model3.rbf (rq33 s5 kept as Model3.rbf.rq33s5) and returned the board to the menu.

**Main now carries the 120 MHz clock lines** (until this merge it kept 140 MHz, and each board build swapped them). A
build from main is the board-tested design once the fit settings below are set. The lines that changed:

| file | line | before (140 MHz) | main now (120 MHz) |
|---|---|---|---|
| Model3.sv | SYS_HZ | 140_000_000 | 120_000_000 |
| Model3.sdc | capture band, setup / hold | 2.083 / 1.190 | 2.431 / 1.389 (14 / 8 steps of 173.6 ps) |
| Model3.sdc | VCO period check | 1.190 (840 MHz) | 1.389 (720 MHz) |
| Model3.sdc | the three fitter-only set_max_delay at period - 0.200 (fcm2r2: the CPU's census families; fcm2r3: the Real3D / system pairs; mx1's CPU endpoints) | 6.943 | 8.133 |
| rtl/pll/pll_0002.v | the PLL | 140 MHz (VCO 840) | c120's file, md5 6df5c026667ac1e739b0029e1966d6ec: M 72 / N 5, VCO 720 MHz, 48 steps of 173.6 ps, outclk_1-5 120 MHz, SDRAM pins 3819 ps, capture clocks 1736 / 1388 ps, clk_hps 60 MHz, outclk_0 20 MHz |
| rtl/pll.v, rtl/pll.qip | IP retrieval data | 140 MHz | the IP tool's 120 MHz files from the same generation (c120/pllgen; md5 35716c3f55060b077266319934ab44a9 / 77b61d0e0f2382916bef9563a87855a1). The tested tree kept 100 MHz retrieval files; the fit reads only pll_0002.v |

The fit's own settings, made by the fit script (f120/tools/mapm120.sh / fitm120.sh, from cpu100's fitm24a.sh), not in
main's qsf:
- `source sys/sys_dual_sdram.tcl` in place of sys_analog.tcl (the second SDRAM);
- `VERILOG_MACRO "M3_RELEASE=1"`;
- SEED 2;
- the tree's sdc carries the stopped rebuild's double-unit multi-clock block and the CPU's 6.667 ns bar, which the fit
  script turns off (`&& 0`); main has neither block. The script copies the stopped rebuild's CPU files into rtl/cpu/new
  (unused: CPU_NEW is 0, and main has no CPU_NEW generate). Main's sdc names the CPU `ppc_cpu:u_cpu` where the tree has
  `g_cpuo.u_cpu`.
- Model3.qsf's M3_DIRN is 2048 in both: ppc_cpu builds the 2048-entry direction table whenever M3_DIRN is defined (dirn2k,
  R260), so benches that still pass 1024 build the board's table.

**What close120-k20a brings in** (each part proved with its own plants and the full chain; fuller entries in the study):
- the move to 120 and round 25 (R251): q1e, sxd, hxe, qts, pgs (fetch queue), rsq, pnx, fen, fsc (FPU), swb (r3d_fp_add's
  equal-exponent swap in stage B, set in r3d_vpu and r3d_face), d5 (the texel's stage-6 difference in stage 5b); round 26:
  szc, fkd; round 27: fimm (R252);
- round 28 (R253): qnz, ism, fkl, fzx, dpc, dvl / dvl2, fsw (the pin swap), pwc, hxc; esx, fcl, kcp, sgx, xfe;
- round 29 (R254): FPU-121 parts A (fcap: the operand registers without EX's hold; ppc_fpu_ldst's stfs_q) and B (fsx);
- round 31 (R256): S0 (per-group bank enables, fw_we per FPR MLAB, rst_cpu copies for the core, I-cache and D-cache in
  m3_system) and S1 v3 (MEM's commits without WB's wait);
- rounds 33-34 (R258-R261): RH v2 (the registered serialise / sync waits, +0.161 % D2), idiv4 with mds (divw at radix 4, 19
  cycles; the start into d_busy alone), dirn2k (2048 direction counters, one M10K); BTB_N stays 64;
- Model3.sdc: the hold pads htw and twe (the I-cache tag write data and enable into the tag M10Ks) and hla (sys/'s
  pll_hdmi_adj line counter to itself; sdc only). No setup margin, no timing exception (D-96);
- Model3.qsf: M3_DIRN=2048;
- sim/fpu/fpu_tb_top.sv: the FPU bench makes pnx's NaN terms as the core does;
- THIRD_PARTY.md: r3d_fp_add's changes since the Model 2 copy (DSP_AL, EZ_IN / ad9, and now SWB).

**Verification of the merge** (sm3-builds/close120-k20a/, logs/):
- k20a's tree differs from rq33's fit tree (cpu100/v/r24B_rq33, the tree main's rq33 merge came from) in 22 files. Each was
  merged three-way into main over that tree, so main's comment clean-up and conventions stay, and the new lines' tags lose
  their round prefixes in the same style. Strip-and-compare (comments and strings removed) against k20a: every rtl and
  sim file is code-identical but m3_system (no CPU_NEW generate), pll_0002.v (the clock), and main's own bench paths
  (prof2.h, tb_m3_system.cpp: `u_cpu` for `g_cpuo.u_cpu`); Model3.sv differs only in SYS_HZ; Model3.sdc only in the clock
  lines, the three margins, the double-unit / bar block and the CPU instance name; the qsf only in the order of two scaler
  location lines. sys/ is equal. Every other file of k20a's equals rq33's tree, where main is code-identical already.
- Nothing of main's is lost: main's changes since rq33's tree (the comment clean-up, the instance
  name, tb_m3_system.vlt and tb_r3d_rast.vlt, the newer Makefile / system.mk / prof2.h / tb_fpu.cpp) are all kept; m2_sdram
  and m3_cab_inputs (pdl) are rq33's in both.
- quartus_map --analyze_file (Quartus 17.0) on the 17 changed RTL files: 0 errors, 1 warning each
  (NUM_PARALLEL_PROCESSORS).
- The benches on the merged files, against k20a: lint as k20a's (3 WIDTHTRUNC, no new class); the clean tree, sub0 and
  the nine directed sets, every cycle count equal; cpub / cpux all results equal against r11base and k20a, cycles +0,
  sums 0 diff lines; fpub 3 / 3 (152,317 cases); the d2r / sr2r replays rebuilt from the merged tree, md5 equal to
  k20a's, busy cycles +0. quartus_map at 120 MHz with the board settings: the Resource Usage Summary, entity, RAM and
  DSP tables identical to k20a's map (41,044 ALMs, 53,239 registers, 85 DSP) once g_cpuo.u_cpu reads u_cpu. The full
  chain on k20a itself (p20: plants, the differential, the FPU and idiv miters, sysb24b with only timing lines
  different from k15's) is in R261.

**What remains**
1. Closure at 120 MHz is not done: no k20a seed closed (best -1.960 ns). Five forms in a row cleared their own family and lost
   the chip (C, qkc, dcr, hh, and hh + mxc + fdr; R254, R262), and the retime mode now takes three levels (474 / 1,000 /
   1,320). The next round needs a method that survives the re-cut, not another single-family form.
2. Daytona 2 needs about 140 MHz for full speed: an overclock option if there is room, or a core per hardware type or per
   game to save room. Later.
3. The first release is still a closed 110 MHz build (R220).
4. Rules in force: D-96 - D-102; judge on eight paired seeds (R253, R261); a probe map before any fit tree, with the
   control fan-in into new registers read, not only the datapath (R259, R261); replays only from a proof tree; at most 2
   Quartus jobs on the machine.

**Findings since rq33, the wrong ones included** (full entries in the study, R251-R263)
- R251: at 120 MHz every family fails on every fit; the CPU forms flip the Real3D's retime mode, not additively, and the high
  mode costs MEM / SPR placement. x100q1e (rq33 + q1e) became the 100 MHz working base, uncommitted.
- R252: every proven form, screened alone, cleared its family and lost the chip; no hundreds of ALMs of safe room; Lite 17.0
  drops all LogicLock regions (I re-tested before reading R173 / R197).
- R253: screening against the stack's best seed is regression to the mean; every netlist change re-cuts 350-720 rows in
  untouched blocks; k02 and k04 were void on their forms' own checks.
- R254: no FPU stage pair can merge at 120; a stage costs +0.56 to +1.50 % D2.
- R255 / R256: the Real3D forms and S6 cleared their rows and lost; S0 / S1 went in as k15.
- R257 / R259 / R261: the probes were right about the recurrences and wrong about the fits: div4's reset fan-in and idiv4's
  start capture added rows; div4 and btb256 are dropped; k20's first replays were built on the fit trees and were void.
- R262: CPI 1.8 is out of reach under the rules (D2 about 2.33 is reachable); fdr's first form crashed quartus_map's
  elaboration although analyze_file passed.

| Work | Where | State |
|---|---|---|
| k20a (board-tested, 120 MHz, not closed) | `main` (from close120-k20a); tree f120/v/k20a, proof tree v/k20a_p, fit f120/fits/k20a_s2, RBF f120/rbf | merged; board OK 2026-12-30 |
| k20a's other seeds; k20b (btb256, dropped) | f120/fits/k20a_s*, k20b_s* | not loaded |
| k15 (the previous 120 MHz base, fallback) | f120/v/k15, fits k15_s* | superseded |
| Rounds 25-36 at 120 MHz | sm3-builds/close-today/f120 (BRIEF_R25 / R27 / R28, F120, R25A / R25B / R25O, R27A / R27F, R28S, R28B, FPU120 / FPU121, R30R, CPU120, CYC120, SV120, RH120, FIX120, CPI120, F35, F36, log.md) | write-ups; trees, fits, tools kept |
| Held forms (C, qkc, dcr, cbu / dra / fcp / fcm, S6, hh, mxc, fdr, qxs, m6x, div4 / dvr, btb256 / pvc) | f120/v/* | kept, not in main |
| x100q1e (100 MHz working base, rq33 + q1e) | f120/v/x100q1e, fits x100q1e_s* | not board-tested, not in main as such (q1e is in k20a) |
| The merge's checks | sm3-builds/close120-k20a (qa.sh, logs/) | see above |
| rq33 (the previous base, 100 MHz) | cpu100/v/r24B_rq33, fits/r24Brq33_s5, rbf (md5 fa39a744...) | board OK 2026-12-25; superseded as base |
| The 95.238 MHz closed build | r3d8/v/s2, fits/s2_s7, rbf (md5 e27fcf60...) | board OK 2026-12-15; still the last build closed at every corner |

## Update (2026-12-25): rq33 at 100 MHz board-tested, not closed; close100-rq33 in main as the new base

`main` takes branch `close100-rq33` (study R243-R250). It carries the design of rq33, which I ran on the board at
100 MHz on 2026-12-25: VF3 and Daytona 2 work. **It is a board-test build, not closed**: system setup fails by 0.4 ns
at slow 100, every failing endpoint in the CPU core. It replaces cmb2 as the base for further fixes.

**The board-tested build**
- RBF `sm3-builds/close-today/cpu100/rbf/r24Brq33_s5.rbf` (the same file as the fit's output_files/Model3.rbf),
  4,664,668 bytes, md5 **fa39a7446e25504d2f5e774459480a6a**. Fit `sm3-builds/close-today/cpu100/fits/r24Brq33_s5`
  (database kept; rtl.md5 lists its files), tree `sm3-builds/close-today/cpu100/v/r24B_rq33` (rq31's RTL + Model3.sdc
  1f40fe39, the lfp hold pad; the tree's rtl matches the fit's rtl.md5).
- Timing (Quartus 17.0): **system setup -0.403 ns (slow 100, TNS -7.2, 31 endpoints) / -0.256 (slow -40, TNS -1.2, 5
  endpoints)**, all in the CPU core; fast corners positive. Least hold +0.109 ns (fast -40), every corner positive.
  HDMI +0.389 / +0.314 (slow 100 / slow -40). Recovery >= +2.003, removal >= +0.181. ALM 41,195 / 41,910, LABs 4,187 /
  4,191, M10K 536 / 553, DSP 85 / 112. The fitter's Real3D retiming in its low mode (583 registers, R247).
- rq33's other seeds: s4 -0.522, s6 -0.984, s7 -0.473 (mean of four -0.596; rq31, the same RTL, -0.769). 0 of 4 closed.
- Against cmb2 s5 (the last base): -0.509 -> -0.403 ns, TNS -7.3 -> -7.2, M10K 535 -> 536.

**Main is that design with main's 140 MHz clock lines.** A build from main is not the board-tested build until the
clock lines and the fit settings below are set. To rebuild it:

| file | line | main (140 MHz) | board-tested build (100 MHz) |
|---|---|---|---|
| Model3.sv | SYS_HZ | 140_000_000 | 100_000_000 |
| Model3.sdc | capture band, setup / hold | 2.083 / 1.190 | 2.917 / 1.667 (14 / 8 steps of 208.3 ps) |
| Model3.sdc | VCO period check | 1.190 | 1.667 |
| Model3.sdc | the three fitter-only set_max_delay at period - 0.200 (the CPU's census families, the Real3D / system pairs, mx1's CPU endpoints) | 6.943 | 9.800 |
| rtl/pll/pll_0002.v | the PLL | 140 MHz (VCO 840) | rq33's file, md5 e59a0294cee1acfeb886d7bf6f1ae4a4 (byte for byte cmb8's and cmb2's): M 60 / N 5, VCO 600 MHz, 48 steps of 208.3 ps, outclk_1 100 MHz, SDRAM pins 4583 ps, capture clocks 2083 / 1666 ps, clk_hps 50 MHz, outclk_0 20 MHz |
| rtl/pll.v, rtl/pll.qip | IP retrieval data | 140 MHz | rq33's, md5 33980693c6d8f6a69bcaa8a0aedf9c7c / 2bbbd04ef88c51d8152fe97461ae95b7 (the fit reads pll_0002.v) |

The fit's own settings, made by the fit script (cpu100/tools/fitm24a.sh / fitm24b.sh), not in main's qsf:
- `source sys/sys_dual_sdram.tcl` in place of sys_analog.tcl (the second SDRAM);
- `VERILOG_MACRO "M3_RELEASE=1"`;
- SEED 5;
- the tree's sdc carries the stopped rebuild's double-unit multi-clock block and the CPU's 6.667 ns bar, which the fit
  script turns off (`&& 0`); main has neither block, so main matches the fit. The fit script copies the stopped
  rebuild's CPU files into rtl/cpu/new (unused: CPU_NEW is 0, and main has no CPU_NEW generate in m3_system). Main's
  qsf and sdc name the CPU `ppc_cpu:u_cpu` where the tree has `g_cpuo.u_cpu`; that now includes mlp2's eleven CPU
  MLAB keepers in the sdc.

**What close100-rq33 brings in** (each form zero cycles and bit-identical, proved on the benches at DIRN 1024; fuller
entries in the study):
- from before round 24 (R243): CPU rounds 19-22 on cmb3 (s1b / s4 with mkc, spc, fmp; ptx / igm; cyl, mhc2, pwq,
  fbl) and the outside rounds r3d11-r3d18 (s2w, wbg, dak, bpt, rqn2, csb, cpd, ycp, mlp2, hdb, hvm, lfr, ob1-ob4,
  tgs, rmp), which together made cstf;
- round 24 (R249): the CPU lanes' forms from rq3o to rq31 (lane A rpq, wmg, spr, fos, ope, sbw, hcp, rsk, xvs, xvr,
  hpk, msq2, hpv, duk2, okm, otc, fsi, ldw2, lql; lane B ida, fsf, crx, fsl, rse, mft, uap / uac / usp, rpv, mfh2,
  vxc, qee, fhz / fhk2, qem, mcf, lqp, fdq, hxm / hxp, unc, ras, qxm, dpa, okw, mvb, hxb, vpx, fby, lpk) and the
  outside's (rhg, hen / hen2, hsl, ppg, wbx, hrb, mrc, bhi / bhx, tsi, cs9, lpk, d1f / d1f2 / pdl, r3e, vue, twq, tpq,
  rfn, hdh, s15c);
- Model3.sdc: hdo, and the hold pads hfb, rpa, tbp, lfp, hvv, hcb, hvd, hav, hdv, hpx's clk_hps margin; no new setup
  margin (R244). Model3.qsf: cpk1 (bit 2's capture registers moved), fmp's ALWAYS ALLOW line. Model3.sv: csb, mrc,
  M3_VIDQ on;
- dlh and pm2's tilegen pair (flagged in R242) are out;
- THIRD_PARTY.md: m2_sdram's list now has rhg, cs9, bhi / bhx, bpt, hrb, dak, tsi, wbx, lpk, d1f / d1f2 (dlh gone);
  m3_cab_inputs' entry has pdl;
- benches: the system bench drives m3_system's new mem_rst_un (mrc) and tb_m3_system.vlt names ppc_core's redirect
  and ppc_dcache's x_v (both fixed-cell outputs now, which Verilator would fold); eq.sv, gen_ucode.py (vue's end
  bits) and the host bench (hdh) follow the RTL.

**Verification of the merge** (sm3-builds/close100-rq33/, logs/):
- a three-way merge of rq33 into main over cmb2's tree, so main's comment clean-up stays, then strip-and-compare
  (comments and strings removed) against the fit's files: of 175 rtl files in the fit's rtl.md5 (excluding the unused
  rtl/cpu/new), 123 byte-identical, 50 code-identical, and the two others are pll_0002.v (the clock) and m3_system
  (no CPU_NEW generate); the 19 non-Verilog rtl files equal the fit's but pll.qip; sys/ equals the fit's (rtl.md5);
  Model3.sv differs only in SYS_HZ, Model3.sdc only in the clock lines, the double-unit / bar block and the CPU
  instance name, the qsf only in the instance name and the order of two scaler location lines;
- quartus_map --analyze_file (Quartus 17.0) on the 36 changed RTL files (Model3.sv included): 0 errors, 1 warning
  each (NUM_PARALLEL_PROCESSORS);
- the benches were not run on main's merged files (the machine had 8 GB free beside two fits); the RTL is
  code-identical to the tree whose 80-frame system bench ran clean, and the bench sources differ from the tree's only
  in the CPU's instance path.

**What remains**
1. Closure at 100 MHz is not done: no rq33 seed closed, and at the end of round 24 every open CPU family was a floor,
   a distance or a held form (R249).
2. Next: a 120 MHz run of this design, to show which failing families are bigger than seed noise (R245) and so worth
   a form; then back to closing 100, then 110 (the first release target, R220, D-95).
3. Rules in force: no new timing exceptions (D-96); a seed search is not a fix (D-97); the node rule on every form
   (D-98); no new fitter-only setup margins or location pins without a multi-seed A/B, hold pads allowed (R244);
   judge on four-seed means (R245); check the inferred RAM type before fitting a memory change (R246); a probe map
   before any fit tree (R249); at most 2 Quartus jobs on the machine.

**Findings since cmb2, the wrong ones included** (full entries in the study, R243-R250)
- R244: fitter-only setup margins and location pins cost placement: rq16 (hos / spg margins, xva pins) against rq17
  (rq14's sdc + one hold pair), four seeds each, system worst mean -1.30 -> -0.897 ns, TNS -31 -> -16.7.
- R245: identical RTL moves 0.3-1.0 ns between seeds; an sdc-only change re-rolls like a seed (rq31 -> rq33 +0.17 ns
  mean; rq32 / rq32u, same netlist and seed, 0.5 ns apart).
- R246: the placer assertion (DP_1D::hpwl_cost) was ldw's fill buffer inferred as an MLAB altdpram (4 of 171 fits
  before, 5 of 9 after); ldw2 reads it byte-wise and places. My first reading, RAM pressure, was wrong.
- R247: the fitter's Real3D retiming mode is fixed per build (583 against about 1,416 retimed), about 135 ALMs, not
  CPU slack; ulq's netlist flips it, an sdc change does not.
- R248: post-map timing can be several ns optimistic on long routes (lql's predecode leg +2.871 post-map, -0.810
  placed on rq31 s5).
- R249 wrong turns: hdo taken out on two seeds and put back (5 of 8 seeds failed HDMI without it, 3 of 20 with it); r3e
  not bit-identical at power-up until it stored "not empty"; cvr (+17 ALMs) and P1 (+103) against my estimates; plants
  run over 2 frames ended in boot code. Held with their numbers: hrh, tdc, tvh, zcr, rmx, ibx / ibx2, emq, oxf, flq,
  lqz, lqa, vpy, ulq, fcm; dvr and rcp out.

| Work | Where | State |
|---|---|---|
| rq33 (board-tested, 100 MHz, not closed) | `main` (from close100-rq33); tree cpu100/v/r24B_rq33, fit cpu100/fits/r24Brq33_s5, RBF cpu100/rbf | merged; board OK 2026-12-25 |
| rq33's other seeds, rq31 / rq32 | cpu100/fits/r24Brq33_s4 / s6 / s7, r24Brq31_s*, r24Brq32_s* | not loaded |
| Round 24 (two CPU lanes) | sm3-builds/close-today/cpu100 (CPU100.md §66, notes/r24/logA.md, notes/r24b/log.md, RESUME_R24A.md / RESUME_R24B.md) | write-ups; trees, fits, tools kept |
| Outside rounds r3d11-r3d21 | sm3-builds/close-today/r3d11 (R3D11.md - R3D19.md, AREA_OUT_R24.md) | write-ups; held forms' trees kept |
| CPU rounds 19-22 | sm3-builds/close-today/cpu100 (CPU100.md §62-65) | in rq33 |
| The merge's checks | sm3-builds/close100-rq33 (qa.sh, logs/) | see above |
| cmb2 (the previous base, 100 MHz) | r3d10/v/cmb2, fits/cmb2_s5, rbf (md5 d95f96b7...) | board OK 2026-12-19; superseded as base |
| The 95.238 MHz closed build | r3d8/v/s2, fits/s2_s7, rbf (md5 e27fcf60...) | board OK 2026-12-15; still the last build closed at every corner |

## Update (2026-12-19): cmb2 at 100 MHz board-tested, not closed; cmb2-100 in main as the new base

`main` takes branch `cmb2-100` (R238-R242). It carries the design of r3d10's cmb2, which I ran on the board at 100 MHz
on 2026-12-19: VF3 and Daytona 2 work. **It is a board-test build, not closed**: system setup fails by half a
nanosecond at the slow corners. It is the base for further fixes.

**The board-tested build**
- RBF `sm3-builds/close-today/r3d10/rbf/Model3_cmb2_s5.rbf`, 4,652,956 bytes, md5
  **d95f96b7205fb8ae3abf22557ff7a023**. Fit `sm3-builds/close-today/r3d10/fits/cmb2_s5` (database kept), tree
  `sm3-builds/close-today/r3d10/v/cmb2` (the fit's rtl.md5 matches the tree).
- Timing (Quartus 17.0): **system setup -0.509 ns (slow 100, TNS -7.3, 34 endpoints) / -0.412 (slow -40, TNS -2.9, 16
  endpoints)**, fast corners positive; 25 / 11 of the failing endpoints in the CPU core, the rest u_dc, u_sdram, u_zband,
  u_geo, u_ic. Least hold +0.059 ns (fast -40), every corner positive. HDMI +0.091 / +0.004 (slow 100 / slow -40).
  Recovery >= +3.367, removal >= +0.259. ALM 41,371 / 41,910, LABs 4,191 / 4,191, M10K 535 / 553, DSP 85 / 112.
- cmb2's other seeds: s3 -0.892 (and an HDMI-clock hold miss, hdmi_osd rdout -> d[2], -0.267), s6 -0.925, s7 -0.483,
  s8 -0.792. 0 of 5 closed.
- The 95.238 MHz closed build (r3d8 s2 s7, md5 e27fcf60..., R237) stays the last build closed at every corner.

**Main is that design with main's 140 MHz clock lines.** A build from main is not the board-tested build until the
clock lines and the fit settings below are set. To rebuild it:

| file | line | main (140 MHz) | board-tested build (100 MHz) |
|---|---|---|---|
| Model3.sv | SYS_HZ | 140_000_000 | 100_000_000 |
| Model3.sdc | capture band, setup / hold | 2.083 / 1.190 | 2.917 / 1.667 (14 / 8 steps of 208.3 ps) |
| Model3.sdc | VCO period check | 1.190 | 1.667 |
| Model3.sdc | fitter-only set_max_delay at period - 0.200 (the CPU's census families, the four Real3D / system pairs, mx1's CPU endpoints) | 6.943 | 9.800 |
| rtl/pll/pll_0002.v | the PLL | 140 MHz (VCO 840) | cmb8's 100 MHz file byte for byte (md5 e59a0294cee1acfeb886d7bf6f1ae4a4): M 60 / N 5, VCO 600 MHz, 48 steps of 208.3 ps, outclk_1 100 MHz, SDRAM pins 4583 ps, capture clocks 2083 / 1666 ps, clk_hps 50 MHz, outclk_0 20 MHz |
| rtl/pll.v, rtl/pll.qip | IP retrieval data | 140 MHz | cmb8's (md5 33980693c6d8f6a69bcaa8a0aedf9c7c / 2bbbd04ef88c51d8152fe97461ae95b7; the fit reads pll_0002.v) |

The fit's own settings, made by the fit script (r3d10/tools/fit10.sh), not in main's qsf:
- `source sys/sys_dual_sdram.tcl` in place of sys_analog.tcl (the second SDRAM);
- `VERILOG_MACRO "M3_RELEASE=1"`;
- SEED 5;
- the trees' sdc carries the stopped rebuild's double-unit multi-clock block and the CPU's 6.667 ns bar, which the fit
  script turns off (`&& 0`); main has neither block, so main matches the fit. The fit script also copies the stopped
  rebuild's CPU files into rtl/cpu/new (unused: the trees' CPU_NEW is 0, and main has no CPU_NEW generate). Main's qsf
  names the CPU `ppc_cpu:u_cpu` where the trees have `g_cpuo.u_cpu`.

**What cmb2-100 brings in** (each zero cycles and bit-identical, proved on the benches at DIRN 1024; fuller entries in
the study):
- Real3D / system, r3d8 (R237, R238): wab (MLAB write addresses through identity cells: r3d_ram WABUF, r3d_mstream,
  r3d_geo), odz (out_data's flat-polygon zero chosen last), ft1 (ft_rq's column select from a register of its own);
- r3d9 (R239): pqb2 with ysh (pqb's copies under their own s_dv; the sort's y registers as a shift), sws (swr_r from
  the MAC's sum), dcr (dcur's read index a clock ahead), edw5 (w_last under an enable);
- r3d10 (R241): hpc (m3_xmem's issue head, the acknowledge last), tvm (the texel's thermometers as a table), rh5c
  (sd_a's dispatch word through the row hit's cells, with per-group copies of the hit halves), cst (the dispatch's
  column step the same way; column only), cin / cinb8r's no-reset capture / cinbe (the capture slots' enables, one
  register a slot and chip edge), kc2 / kc3 (copies of the calibration engine's done, request and command for the
  first port), trc (texup's t_ready from copies), oc3 (the DDR3 arbiter's own1 copies), dlh (the delivery's port
  one-hot);
- the CPU, c5b (R233, R236, R240): c3 (oxd, rpd, dc3 = xvf / rpc / dvl), qen, fsc, fhr2, xcs, occ3, dcp2, bwe, fsa,
  ulq3 (ubc, lqc, ulq2, ulq3), fcr2 / fcr2b. fen is not in it;
- Model3.sdc, fitter only: the f2sdram -> u_ddr3 dout hold pair (in place of ddb), the interpolator's m2 -> m0 pair and
  A1's eight register -> DSP input groups (set_min_delay 0.05), pm2's two setup pairs (the FPS overlay's ci -> dig_p,
  tilegen's name RAM -> p_addr), and mx1's CPU endpoints. No timing exception added: R226's io_ix_q / io_a_q hold
  exception is still the only one (D-96);
- Model3.qsf: the 20 side-memory anchors (x15). They are part of the tested placement, so they go in, with a comment;
- THIRD_PARTY.md's m2_sdram entry now lists every Model 3 change to it (rhf, rh5 / rh5c, cst, cin, cinbe, the
  no-reset capture, dlh). cmb2's own tree lacked the cst and dlh lines.

**What is flagged and comes out next round**
- dlh: on cmb2 s6 a row into its own node (cap[3][11] -> pd_q[4][27]) leads the seed at -0.866, 0.87 ns worse than the
  base (R242);
- pm2's tilegen pair: a setup row in the same fetcher on cmb2 s8 (u_fetch mn_q -> st.S_NREQ, -0.072). The FPS pair
  stays.
- cmb3 = cmb2 - dlh - pm2's tilegen pair + tgs (the tile fetcher's held-name test, stale picked last) + rmp (r3d_mem's
  run FIFO not-empty as a register) is in fits (r3d10/v/cmb3, chain59); its whole-system bench is still to run, and no
  RBF is made from it before that.

**Verification of the merge** (sm3-builds/cmb2-100/, logs/):
- strip-and-compare (comments, $fatal / $display strings and post_message text removed) against r3d10/v/cmb2: 207
  design files, 159 byte-identical, every other rtl/ and sys/ file code-identical except the clock files
  (pll_0002.v, pll.qip) and m3_system's CPU_NEW generate, which main has never carried; Model3.sv differs only in
  SYS_HZ; Model3.sdc only in the capture band, the VCO check, the three 6.943 / 9.800 margins and the trees'
  double-unit / bar block; the qsf only in main's CPU instance name and the order of two scaler location lines
  (logs/bytecheck.txt);
- quartus_map --analyze_file (Quartus 17.0) on the 21 changed RTL files: 0 errors, 1 warning each
  (NUM_PARALLEL_PROCESSORS);
- main's system bench (sim/system/system.mk with its tb_m3_system.vlt; DIRN 1024, INP_LEAN, the SDR / BUS parameters
  from Model3.sv, CLK_HZ 100 MHz, as r3d10's sysb10.sh; VF3 80 frames from cold; Verilator 5.054): 0 lines against
  r3d10's runs/sys_cmb2_od, fatal 0, 170,199,210 cycles, 1,078,787 bus records, second SDRAM 3,364,348 reads, missing 0;
- no bench file needed porting: main's tb_m3_system.vlt and tb_r3d_rast.vlt are r3d10's pub6.vlt / rpub10.vlt but for
  comments, and the host bench (used for cmb3's rmp only) builds from main's own sim files.

**What remains**
1. cmb3's fits and bench; take dlh and pm2's tilegen pair out.
2. Close 100 MHz on this base (the CPU sets the worse corner on every cmb2 seed), then 110 MHz, the first release target (R220,
   D-95).
3. Rules in force: no new timing exceptions (D-96); a seed search is not a fix (D-97); the node rule on every form,
   sdc and qsf included (D-98); at most 2 Quartus jobs on the machine; every form outside the CPU near area-neutral
   (4,191 of 4,191 LABs at the fit).

**Findings since close95, the wrong ones included** (full entries in the study, R238-R242)
- r3d8 at 100 MHz (R238): odz, ft1 clear their families; ddb's 64 cells drew the CPU worse (-1.48 against -0.86) and a
  fitter-only hold pair replaced it; rhr empty at the map; pqb flagged on one fit (the u_po read it loads).
- r3d9 (R239): pqb2, sws, dcr, edw take the outside's mean worst from -1.33 to -0.41 ns; any Real3D edit re-rolls the
  CPU's synthesis (so the ddb reading is confounded); rgm (a named fitter margin on the route draws) wrong by the node
  rule; sws flagged on one fit.
- CPU round 18 (R240): the forms above stand; fen was a wrong premise (a driver's fan-out read as the destination's);
  occ and occ2 wrong by the node rule (occ3 stands); fcr wrong as built (fcr2 / fcr2b stand); oce empty; sbl wrong by
  the node rule; pwf wrong at the map; stn / qfh's own families rose; tdw held (not bit-identical by the register
  reading); the FPU bench ran at CLI = 0 and never reached fsc / fsa until a CLI = 1 miter was added.
- r3d10 (R241): the outside's failing families are route trees from one register into several hard blocks; copies
  whose source cannot follow fail (swc, swp; bwc re-cuts the cone; the lean test put swc, tsp and xmc2 out); placing
  the side memories (x15) cures swr_r's family; hmc crowded u_cb; xmc split by the fitter; rh2 / rh4 / rh4s / rh5 /
  rh5b each flagged or too big before rh5c; cst2 / cst2b wrong (tag_v's cells pulled to the bottom edge); cin flagged,
  cinb kept a LUT, cinb8r's per-byte enables did not fit the pinned capture LABs, cinbe stands; HDMI misses are the
  fit's draw (x13po cost 2.2 ns); the SDRAM unit bench had run without its defines (every run before rh4's); three
  plants never fired on the benches used (trc twice, cst's plant a, rmp's) and one gate stop sat idle for six and a half hours.
- cmb1 / cmb2 (R242): cmb1's CPU mean -0.671, s3 closed outside the CPU; cmb2 s5 board-tested; dlh and pm2's tilegen
  pair flagged.

| Work | Where | State |
|---|---|---|
| cmb2 (board-tested, 100 MHz, not closed) | `main` (from cmb2-100); tree r3d10/v/cmb2, fit r3d10/fits/cmb2_s5, RBF r3d10/rbf | merged; board OK 2026-12-19 |
| cmb1 (cst2b + c5b) | r3d10/v/cmb1, rbf/Model3_cmb1_s3.rbf (md5 5abd2c76...) | not loaded; cst2 flagged |
| cmb3 (cmb2 - dlh - tilegen pair + tgs + rmp) | r3d10/v/cmb3, chain59 | fits running; bench to run |
| Outside-the-CPU rounds at 100 MHz | sm3-builds/close-today/r3d8 (R3D8.md §6-8), r3d9 (R3D9.md), r3d10 (R3D10.md) | write-ups; trees, fits, tools kept |
| CPU round 18 | sm3-builds/close-today/cpu100 (CPU100.md §61), v/r18_*, patches/r18 | c5b in main; c6 / c7 (fbq, sbl / sbl2, e0r) on that side, not in main |
| The merge's checks | sm3-builds/cmb2-100 (verify.sh, logs/) | see above |
| The 95.238 MHz closed build | r3d8/v/s2, fits/s2_s7, rbf (md5 e27fcf60...) | board OK 2026-12-15; superseded as base |

## Update (2026-12-15): 95.238 MHz closed and board-tested; close95 in main

`main` takes branch `close95` (R228-R237, D-96-D-98). It carries the design of the first build I have closed at every
corner and run on the board: r3d8's s2, fitted at 95.238 MHz on seed 7.

**The board-tested build**
- RBF `sm3-builds/close-today/r3d8/rbf/Model3_r3d8_s2_s7.rbf`, 4,658,880 bytes, md5
  **e27fcf60230abbbd7f5ac693f95174b4**. Fit `sm3-builds/close-today/r3d8/fits/s2_s7` (database kept), tree
  `sm3-builds/close-today/r3d8/v/s2`.
- Timing (Quartus 17.0, every corner): 172 slacks, 0 negative. Least: system setup +0.026 ns (slow 100), hold +0.095
  (fast -40), HDMI +0.091 (slow -40); recovery >= +3.546, removal >= +0.222. ALM 41,193 / 41,910, LABs 4,189 / 4,191,
  M10K 535 / 553, DSP 85 / 112.
- Board, 2026-12-15: VF3, Daytona 2, the download path and the picture all work.
- Seeds 2, 3, 5, 6 of the same tree do not close (-0.887, -0.059, -0.020, -0.558 ns; R237).

**Main is that design with main's 140 MHz clock lines.** A build from main is not the board-tested build until the
clock lines and the fit settings below are set. To rebuild it:

| file | line | main (140 MHz) | board-tested build (95.238 MHz) |
|---|---|---|---|
| Model3.sv | SYS_HZ | 140_000_000 | 95_238_095 |
| Model3.sdc | capture band, setup / hold | 2.083 / 1.190 | 3.063 / 1.750 (14 / 8 steps of 218.75 ps) |
| Model3.sdc | VCO period check | 1.190 | 1.750 |
| Model3.sdc | fitter-only CPU families and the two Real3D pairs (set_max_delay, period - 0.200) | 6.943 | 10.300 (100 MHz: 9.800) |
| rtl/pll/pll_0002.v | the PLL | 140 MHz (VCO 840) | s2's file: M 80 / N 7, VCO 1142.9 behind the post-divider 2, counters 571.4 MHz, outclk 95.238095, SDRAM pins 4812 ps, capture 2187 / 1750 ps, clk_hps 47.619047, outclk_0 19.704433 |
| rtl/pll.v, rtl/pll.qip | IP retrieval data | 140 MHz | s2's (cmb8's 100 MHz files; the fit reads pll_0002.v) |

The fit's own settings, made by the fit script (r3d8/tools/fit8.sh), not in main's qsf:
- `source sys/sys_dual_sdram.tcl` in place of sys_analog.tcl (the second SDRAM);
- `VERILOG_MACRO "M3_RELEASE=1"`;
- SEED 7.
- The trees' sdc carries the double unit's multi-clock block and the CPU's 6.667 ns bar from the stopped rebuild; every
  close-today fit script turns the bar off (`&& 0`), so the board-tested fit ran with no bar. Main has neither block, so
  main matches it. Main's qsf names the CPU `ppc_cpu:u_cpu` where the trees have `g_cpuo.u_cpu` (main has no CPU_NEW
  generate); its NEVER / ALWAYS ALLOW lines are the trees' otherwise.

**What close95 brings in** (each zero cycles, bit-identical, proved on the benches at DIRN 1024):
- fcp + fcm (ppc_fpu_misc: the FP compare's flags and the CR value as fixed cells of the six operand tests; CPU round
  15, R232);
- xmq (m3_xmem: q_full / q_issue and the issue head as registers; r3d6, R234);
- ucl (r3d_rast_colour: hi2 as LUT partial products, 3 DSP fewer), pqb (r3d_geo: pq_wb_d's per-side copies), rhf
  (m2_sdram: each bank's row hit as two levels of fixed cells) (r3d8, R237);
- Model3.sdc, all read by quartus_fit only: the named hold pairs (hmd, hmd2, hmd3, fh5, fh6, fh7b: set_min_delay 0.05),
  0.30 ns setup on the HDMI clock (fth), the CPU's census families and two Real3D pairs at period - 0.200 (fcm2r2,
  fcm2r3) (R234-R236). No exception added: R226's io_ix_q / io_a_q hold exception is still the only one (D-96);
- the benches under Verilator 5.054: 12 more public_flat_rd names in sim/system/tb_m3_system.vlt and tb_q's `__Vdly__`
  line out of tb_m3_system.cpp (R234); sim/real3d/tb_r3d_rast.vlt, 49 names, in both rasteriser bench rules of the
  Makefile (R237).
- Source comments and $fatal strings carry the forms' short names without the round folders, as before; the code is
  s2's (strip-and-compare equal on every file).

**What remains**
1. 100 MHz. r3d8's t100 (s2 + wab at 100.000 MHz, margins 9.800) closes 0 of 5 (-0.736 to -1.076 ns; 489 CPU rows
   against 47 outside). CPU round 18 is running in cpu100 (v/r18_*). wab (r3d_ram WABUF, r3d_mstream, r3d_geo: MLAB
   write addresses through identity cells) is proved on the benches and in r3d8/v/s3 and v/t100, **not in main**.
2. Then 110 MHz, the first release target (VF3 full speed there; R220, D-95).
3. Rules in force: no new timing exceptions (D-96); a seed search is not a fix (D-97); the node rule on every form,
   sdc blocks included (D-98); at most 2 Quartus jobs on the machine.

**Findings since cmb8, the wrong ones included** (full entries in the study, R228-R237)
- CPU rounds 13-14 at 100 MHz (R228, R229): no stack of rounds 11-13's forms beats cmb8 on its placement; a duplicate
  register is never free (it loads a source of its own next value); map depth does not predict the fits; two
  RTL-set mechanisms (a D LUT shared by two registers, a chained test) removed on every seed without lifting the
  aggregates; PEM 10 shortens hops but lifts no form. Verilator went 5.052 -> 5.054 on 2026-12-11 and the CPU chain
  was re-proved under it.
- c95 / c90b (R230): 95.000 MHz is not reachable with 48 steps a period (the IP tool refuses M 57 / N 5), so 95.238
  (2000 / 21). cmb8 at 95.238 closes 0 of 5 (the D-cache's hit family); at 90 MHz seed 6 closes (md5 eab8cd37, not
  loaded). Seed 1's crash at 95 is the fitter's, not memory. Wrong: a path printer that swapped from and to.
- ocsel (R231): an OSD clock choice is one PLL reconfigured at game load, about 300 ALM, the overclocks unverified by
  timing. Desk study only. Wrong: run-time dividers (2,930 ALM), Naomi's 600 ALM figure.
- CPU round 15 at 95.238 (R232): xvf, rpc, fcp, fcm and stacks each remove their mechanism; 0 of 49 fits close; a seed
  number does not carry its placement across an RTL change, so only five-seed aggregates are fair (SE about 0.11 ns).
- CPU round 16 (R233): fxd, rpd, fcm, fxh, 0 of 20; fcm s15 two CPU endpoints and a vq -> vh hold short.
- r3d6 (R234): **the sys-timing block's fitter-only hold uncertainty never reached a path** (0 uncertainty with or
  without it); a per-path set_min_delay does, worth 0.05 + 0.08 + 0.1 = 0.23 ns to the fitter. fhx (fcm + xmq + hmd2)
  closed seed 15 (md5 bfdcd07d, not loaded). gmd (a 9.7 ns fitter bar on the geometry) dropped. Verilator 5.054 broke
  the system bench; the first xmq "verdict" was a diff of two missing executables.
- r3d7 (R235): fhx closes 1 of 11 seeds; its HDMI loss (8 of 11) is the scaler's placement, cleared by fth; hrc
  (regional HDMI clock), anc15 (hard-block anchors) and hmd4 (a catch-all min-delay) are wrong by the node rule. The
  hold misses are register -> hard-block input pairs that move with the seed.
- CPU round 17 (R236): a census of 1,187 CPU rows over 56 fits; every new RTL form wrong or empty; a fitter-only margin
  on the census families moved the CPU mean -0.550 -> -0.190. A hold pair's set_min_delay can turn its source into a
  setup failure (swr_r, c_op: taken out). The ioctl_dout -> io_do_q hold exception was written and rejected (D-96); the
  seed search stopped (D-97). The fix recommended for the clk_hps <-> clk_sys crossings is a falling-edge stage
  (M3_VIDQ + io_do_q, 46 registers), benched, not fitted.
- r3d8 (R237): a census of 102 fits outside the CPU (geometry route-only detours 27, HDMI 31, m2_sdram row hit 14);
  ucl, pqb, rhf, wab; s2 seed 7 closes and runs on the board. Wrong: s2 seed 2's rows first read as min-delay padding
  (routing showed +3 ns of hold); the census's hold rows came from fast -40 only.

**Verification of the merge** (sm3-builds/close95/, logs/):
- strip-and-compare (comments, $fatal strings and post_message text removed) against r3d8/v/s2: every rtl/ and sys/
  file is code-identical except the clock files (pll_0002.v, pll.qip) and m3_system's CPU_NEW generate, which main
  has never carried; Model3.sv differs only in SYS_HZ; Model3.sdc only in the capture band, the VCO check, the two
  6.943 / 10.300 margins and the trees' double-unit / bar blocks; the qsf only in main's CPU instance name and the
  order of two scaler location lines (logs/bytecheck.txt);
- quartus_map --analyze_file (Quartus 17.0) on the five changed RTL files: 0 errors, 1 warning each
  (NUM_PARALLEL_PROCESSORS);
- main's system bench (sim/system/system.mk with the new tb_m3_system.vlt; DIRN 1024, INP_LEAN, the SDR / BUS
  parameters from Model3.sv, CLK_HZ 100 MHz, as r3d6's sysb6.sh; VF3 80 frames from cold; Verilator 5.054): 0 lines
  against r3d6's sys_fhx_od and against fcp's sys_base_od, fatal 0, second SDRAM 3,364,348 reads, missing 0;
- the rasteriser bench (Makefile rastm rule with tb_r3d_rast.vlt): builds; 20 VF3 frames, 0 pixels wrong, 0 port-rule
  violations. Main's RAST_TOP_RTL lacked r3d_rast_zq.sv (since a4d6234); added.

## Update (2026-12-11): cmb8 in main; 110 MHz is the first release target

`main` takes branch `cmb8-closure` (R226, R227): cmb6 + three Real3D forms from round 5 (zbp, rfi, sor) + a hold-only
exception in Model3.sdc on the download port's fields (hps_io ioctl_index / ioctl_addr -> io_ix_q / io_a_q; every
reader is gated by ioctl_wr / ioctl_download, so the racing edge's value is never used; setup and the strobes stay
timed). Board: cmb8 seed 1 (md5 5804da21) is Model3.rbf; VF3 and Daytona 2 load and run.

At 100 MHz, six seeds: worse-corner mean -0.896 (cmb6 -1.038), CPU -0.805 (-1.008), system TNS -128.1 / -78.8 ns
(-137.2 / -85.5). Not closed. Watch: ring B rq_b -> u_col s1 hold (under +0.05 on 4 of 24 fits), the texel fu4b
copies' skew (-0.010 on s7).

Clock tests of cmb6 on the board: at 120 MHz VF3 full speed, Daytona 2 mostly 29, SR2 mostly full, Scud about 70 %;
at 110 MHz VF3 still full speed. First release = a build closed at 110 MHz. Order: close 100, then 105 / 110.
Long term: about 135 MHz (Daytona 2), with the OSD safe / overclock choice.

Held, not merged: CPU rounds 11-12 (cpu100/v/r12_stk4; R227): forms worth 0.3-0.35 ns on cleanly placed seeds that do
not add on top of the Real3D forms (cmb7). Branch `cpu-r10-forms` holds rounds 9-10's.

Running: CPU round 13 on r3d5c's / cmb8's tree (nxs2 first, then the forms re-stacked one at a time).

Housekeeping 2026-12-11: about 95 GB of old Quartus databases, Verilator objects and waveforms deleted (lists in
sm3-builds/cleanup-2026-12-11/); 315 unreferenced folders older than 20 Nov archived as tars to
/run/media/ssddata/SegaModel3_backup/sm3-archive/ and removed here.

## Update (2026-12-10, evening): cmb6 in main

`main` takes branch `cmb6-closure` (R224, R225). Board: cmb6 seed 2 (md5 08ad9be8) is the board's Model3.rbf;
Daytona 2 and VF3 as before (cmb4 kept as Model3.rbf.cmb4). In it: the lean driving block (M3_INP_LEAN on: the OSD's
Steering, Steering smoothing and Analog control are gone), the multiplier's products packed into the DSPs (ppc_mdp
with ALWAYS ALLOW on it alone), dvr, lru, the fetch queue as an MLAB ring, two rasteriser memories in M10K (535 of
553), rea, and xmd2i2 (an untranslated fetch no longer fills page 0 into the I-cache; micro-TLB 2 entries).

At 100 MHz: 6 of 6 seeds fit (cmb4 5 of 6); system TNS -114.0 / -66.8 ns on cmb4's five seeds (cmb4 -237.3 / -117.4);
every seed between -16.5 and -27.4 ns at slow 100; CPU failing 440 / 261 (630 / 376). Not closed: the CPU's worst
rows are single route-heavy paths (-0.9 to -1.3 ns). D2 0.8 % fewer cycles. Map 40,844 ALM at 100 MHz.

**Bench finding:** no bench built the CPU with the board's direction table (M3_DIRN=1024) until now. Main's system
bench (sim/system/system.mk) now does. The sm3-builds bench scripts still need it: cpubench / cpuext `-GDIRN=1024`,
sub0 / sub1, the differential's dtb_top and the replays' rbuild.sh `+define+M3_DIRN=1024`; check a build by
`g_dir__DOT__dt_f` in its headers. The system bench's reference is now cmb5/runs/sys_cmb4_od (DIRN 1024).

Held: branch `cpu-r10-forms` (stk35, rounds 9-10's remaining forms; its R224 is now in main too).

Next: the CPU's route-heavy worsts; the bench scripts at DIRN 1024; then the count at 110 MHz.

## Update (2026-12-10): CPU rounds 9-10 on a branch; cmb5 and the front end started

Branch `cpu-r10-forms` (pushed, not merged; R224 is on it): stk35 = cmb4 + stk30's forms (mdo, stc2, rkl2, nxa, mfl3,
ybc3, msk, ilf) + mdp (the multiplier's products in their own instance ppc_mdp, ALWAYS ALLOW on it alone: 98 registers
in the DSPs, the divider closed) + dvr, lru, oce (-63 ALM) + hcp4 (ex_hold's copies from first-level sources). Fully
proved; map 41,289 ALM against cmb4's 41,367; but 3 of 5 seeds fit and the aggregate is no better than cmb4, so it is
held. Rule-wrong and out: wsp, mfl2, sten, kxf, fsl, fsl2, hcp, hcp2. fsel cannot be had at zero slack cost.

The chip is at the LAB limit: 14 fit runs over the two rounds did not fit or crashed. Decided 2026-12-10: the lean
driving block (M3_INP_LEAN) and part of the 15 kHz M10K spare (up to about 8 blocks) for room; direct video stays.

Running:
- cmb5 (close-today/cmb5): cmb4 + lean + mdp, lru, dvr, oce + today's fetch queue as an MLAB ring (proved zero-cycle
  end to end, intmerge) + M10K moves; six seeds against cmb4, judged first on seeds that fit.
- The front end (close-today/front): the rebuild's fetch features priced one at a time on the replay bench against
  today's core (its front-end bucket measured -4.1 % / -1.0 % cycles; -480 to -650 ALM by census, +4-5 M10K), then a
  design note for a go. The rebuild's back end is not portable without rewriting today's FP issue (R224's correction
  to R223).

## Update (2026-12-09, night): cmb4 in main

`main` takes branch `cmb4-closure` (R223). Board: cmb4 seed 5 (md5 c8a72169) good, now the board's Model3.rbf (cmb3
kept as Model3.rbf.cmb3). Every bench identical to today's core: CPU chain, FPU 3 x 400k, differential, replays, the
geometry (VF3 3b5b220a / D2 24b0dda6) and rasteriser (4 of 4), and the whole-system bench under the board's options
(0 lines different from cmb3's run). Port checked: a synthesis run of the branch (0 errors, both NEVER ALLOW
instances present as ppc_cpu:u_cpu and m3_xmem:g_xmem.u_xmem, map 41,351 ALM).

cmb4 at 100 MHz on seeds 1, 3, 5, 6, 7 (s2 does not fit): system TNS -237.3 ns (cmb2 -232.1), CPU failing endpoints
630 (875). Seed 5: Real3D closed at slow -40, system 0.02-0.16 ns short, CPU -0.805 / -0.796. The Real3D worsts on
s1 / s3 / s7 are single 8-11 ns route hops: the full chip.

Area: the audit (close-today/area2/AREA2.md) found no zero-cycle saving clear of the failing paths; the space left
is in the CPU's own failing logic. fsel goes to the CPU round as a fixed-cell form (fsl, -264 ALMs needed at map for
plain fsel), dlru / ilru after it. Choices left: direct video (~620), video_calc (316, used for vsync_adjust), the
lean driving block (~110).

Running:
- CPU round 9 (close-today/cpu100, CPU100.md sections 32-34): stk28 (mfl3 for mfl2, wsp dropped) with the
  multiplier's output registers packed by ALWAYS ALLOW on ppc_muldiv (seed 1: multiplier family 0, CPU -0.948 ->
  -0.691, +97 ALM; mdo3's hand-placed atoms pack too but did not fit on two seeds); fsl next.

## Update (2026-12-09): cmb4 on a branch, chip at the LAB limit

Branch `cmb4-closure` (pushed, not merged) carries everything since cmb2 that was only in the git-ignored
close-today trees: the CPU stacks stk13 and stk19 and the Real3D / system stacks r3a and r3d (crq, pdl, cfq, xwqb, wbq,
calw, rfk), plus NEVER ALLOW on m3_xmem. Its code is identical to the cmb4 tree (comments aside, checked file by file).
Benches on cmb4: cpubench, cpuext, FPU 3 x 400k, differential SAME (tlbx 92 / 100 as today), replays D2 8f04444d /
SR2 8817de97 identical; the Real3D and whole-system benches were still running. Still to do before a merge: a synthesis
run on the branch (the qsf's instance paths) and a board test.

cmb3 (cmb2 + stk13 + r3a) ran on the board (seed 5, md5 1d994adc, now the board's Model3.rbf) but was worse than cmb2
on five seeds (TNS -379 ns, CPU failing 1,174), so it was not merged on its own; stk19 (round 8) more than recovers
that (CPU failing 505 / 389, TNS -174 / -104 on the same seeds).

cmb4 at 100 MHz: s1 CPU -0.646, Real3D -2.058, system -0.872 ns, hold +0.078, 4,191 / 4,191 LABs, 41,370 ALM;
s2 did not fit (4,195 LABs). s3, s5, s6, s7 fitting. The chip is full: an area audit (close-today/area2, AREA2.md) is
looking for room under one rule, that no recovered space may make slack worse; helpful timing forms stay at any ALM.

Found and dropped this session: the frozen CPU (.qxp, close-today/pin/PIN.md) keeps the CPU's cells identical but
costs about 200 ALM and fitted far worse (one seed no fit, -5.4 ns on another): shelved. The 160 / 80 split (x21) does
not run on the board; its benches equal a single 119 MHz clock because memory at 80 MHz lengthens every CPU read, so
the core is memory-latency bound. CPU round 9 (stk25) is worse than stk19 on four seeds; its mfl2 broke the node rule
(op_x to m.valid 5 -> 6 levels) and is redesigned as mfl3 (stk28).

## Update (2026-12-08): the second combined 100 MHz tree in main

`main` takes branch `cmb2-closure` (R222): every fix node-checked against the paths it sits on (a fix on both its own
path and the new worst is wrong and redesigned). lup, ofy, opt are replaced by lup2, ofy4, opt5; ddra by ddrb. New CPU
forms isr, dcs3, fis, mkp, bnc3, brc4, tbw, svf3, mcr; Real3D / system ezr, tcf + tcq, smr, bqe, rf, scb, sdb, sdc.
Zero cycles; every bench identical to today's core, the whole-system bench now with the board's own SDRAM / DDR3
options (they had been missing since R216's round; main's merged forms re-proved with them). The clock in main is
unchanged. Port checked on main's tree: a synthesis run (the CPU at ppc_cpu:u_cpu) and the whole-system bench builds.

At 100 MHz (board tree `close-today/cmb2/v/cmb2`), five seeds: system TNS -232 ns (cmb1 -261), CPU failing 875 (920),
533 M10K, 40,536 MLAB bits, hold +0.047 to +0.081 at each seed's worst corner. Not closed: the CPU is -0.8 to -1.24 ns
on every seed. r2g (the Real3D / system stack alone) had seed 3 at 0 | 0 on both slow corners. The HDMI clock fails on
three of cmb2's five seeds (scaler placement), a new item. Board: cmb2 seed 2 (md5 2489341d), everything as before; cmb1
and rak are kept on the board as Model3.rbf.cmb1 / .rak.

Running, each on cmb2:
- CPU round 7 (close-today/cpu100, CPU100.md after section 24): ctk3 / ctk4 (MEM's SPR write kinds from the queue's
  predecoded fields), clp5 (a zero bit in the FP class), cvq (the conversion result chosen last), qvd, lap, lut, fhd2;
  stack stk11 next on five seeds.
- Real3D / system (close-today/r3d3, R3D3.md): wbq kept (the DDR3 count's take chosen last); rc (rfk, calw, xwp) fitting.
- The 160 / 80 MHz experiment (close-today/split160, DESIGN.md / BUILD.md): CPU and Real3D at 160, the rest at 80, one
  PLL, synchronous 2:1 adapters; a board-test build only, never for main.

Next: close 100, then fit the closed tree at 110 and count what fails before choosing between clock and CPI (first CPI
candidate: the Real3D DMA wait). After closure: Model 2's 15 kHz mode (about 20 M10K) and a Naomi-style OSD clock
choice (a safe signed-off clock plus overclocks).

## Update (2026-12-07): the combined 100 MHz tree in main

Fix (branch `fix-cpu-path`): main's CPU is `m3_system`'s plain `u_cpu`, but the port took the trees' `g_cpuo.u_cpu`
into the qsf's NEVER ALLOW line and two bench files, so in main the setting named no node and tb_m3_system did not
compile (a collaborator building main found it). The line now names `ppc_cpu:u_cpu`, the bench files are back to
main's names, and `sim/system/tb_m3_system.vlt` keeps the signals the bench reads public, so a plain system build
compiles. The close-today trees still carry `g_cpuo`: every later port checks qsf targets and the bench build
against main's hierarchy.

`main` takes branch `cmb1-closure` (R221): the CPU's forms (icv, opt, fse, lup, mdu, ofy, cn3, cn4), every Real3D and
system logic family's form (ad9, oc, wbs, edg, calr, kc, str, s2c), the reset tree (rst4: the game domain leaves reset
one clock later, bus trace byte-identical), the DDR3 port's count chosen last (ddra), and no physical synthesis inside
the CPU (`ADV_NETLIST_OPT_ALLOWED "NEVER ALLOW"` on its instance in the qsf). Zero cycles; every bench identical to
today's core (CPU chain, FPU bench, replays, differential, geometry, rasteriser, the whole-system bench equal to the
line). The clock in main is unchanged.

At 100 MHz (board tree `close-today/cmb1/v/cmb1`), five seeds: system TNS -261 ns (rak -399), chip about 41,040 ALM,
533 M10K, hold +0.064 or more at every corner, HDMI passing. Not closed: the CPU is -0.94 to -1.60 ns at slow 100 on
seeds 1-3; the Real3D is clean on seed 3 and the system on seed 2 (seed 3's system 8 endpoints at -0.005). Board:
cmb1 seed 2 (md5 b0dcc056) at 100 MHz, everything as before; rak is kept on the board as Model3.rbf.rak.

Running, each on cmb1 as its base:
- CPU (close-today/cpu100, CPU100.md sections 16 on): dcs2, the D-cache's lookup with the compare chosen last by fixed
  cells (proved; on three seeds the CPU's worst -1.153 -> -0.970 mean); register copies for the highest-load drivers
  (cp1b); tr12.
- Real3D/system (close-today/r3d2, R3D2.md): the texture cache (tcf), the edge front (ezr), the store's request (smr),
  and r3dsys100's proved bqe / rf, as one batch r2b.
- Fitter-only setup margin (FITU 0.5) on cmb1 seeds 1-3 (close-today/cmb1). Correction: the fit scripts' clock
  pattern does match the system clock, so FITU has always applied; the fitter-only hold margin (ddrh) still gave
  byte-identical fits, cause open.

Findings this round (R221): synthesis itself re-shares kept copies, and only fixed cells fed from existing nets hold
a structure; no per-instance synthesis option stops it. The fitter never duplicates near loads here. Physical
synthesis hurts the CPU and helps the geometry. The CPU sits in the chip's bottom band under the HPS, the framework
and the Real3D; placement alone would not close it.

Next: close 100, then fit the closed tree at 110 MHz and count what fails before choosing between clock and CPI
(first CPI candidate: the Real3D DMA wait, measured with a design and an ALM price). After closure: Model 2's 15 kHz
mode (about 20 M10K, all the spare).

## Update (2026-12-06): rak in main, 100 MHz closing

`main` takes branch `rak-closure` (R220): the zero-cycle timing forms of the 100 MHz work, every bench identical to
today's core. The clock in main is unchanged. At 100 MHz (board tree, close-today/restructure/v/rak) the system clock's
TNS over the seeds fitted is -399 ns against main-before's -748, failing endpoints 1,514 against 2,284. Not closed:
the CPU is 0.9-1.4 ns short on every seed; the Real3D's route-only hops set the worst on two seeds of five. Board, rak
at 100 MHz seed 2 (md5 6889433a): everything looks right.

Running: the CPU's remaining families on a copy of rak (close-today/cpu100, CPU100.md): EX's shared hold term first
(synthesis pulls one term out of all sixteen hold copies), then the FP result cone and the operand forward. The
Real3D geometry's congestion is measured and its options costed in close-today/r3d100/R3D100.md, held for a decision.

Rules learned (R219, R220): free area does not buy slack; seed noise is about 0.3 ns at the worst path, so forms are
judged by their family on every seed and by the netlist, not the worst path; follow failing paths in the full chip's
netlist, where synthesis shares terms the CPU's own map does not. No release until a closed build of 110 MHz or more
runs a game at full speed.

## Update (2026-12-05): the first closed build, at 90 MHz

`main` takes branch `fp-class-record` (R219): the FP operands' class record and the FP compare as two key chains,
zero cycles, every bench identical to today's core. The clock in main is unchanged; the clock is the board tree's
setting.

**Closed at 90 MHz:** main's RTL in `sm3-builds/close-today/close90/tree90f2` (the 90 MHz PLL: VCO 1,080 MHz behind the
post-divider so the calibration keeps 48 steps a period; SYS_HZ 90 M; the capture band 3.241 / 1.852 ns), seed 2: setup
+0.033 ns, hold +0.063 ns at the least, no failing endpoint, chip 40,719 ALM. RBF md5 f1993a3a (close90/fits/
f2_s2_f1993a3a.rbf). Board: Daytona 2 and VF3 run and look right, about 28 FPS. Not in `releases/` yet: the other games
and the calibration readout to check.

What the night established (R219): free area does not set the slack (5,600 ALM off moved it +0.16 +- 0.29 ns); the
CPU's logic families do, and a zero-cycle form clears one family while the next surfaces at the same slack; seed
noise is about 0.3 ns. Next: 95 MHz on main's RTL (close-today/close95, fitting), then 5 MHz steps.

sys/ changes are listed in docs/framework-patches/README.md (not yet committed): video_calc's stub and the scaler's
filter bits are measured and to go in behind macros; HDMI must keep working.

## Update (2026-12-05, night): the HDMI clock closed; the 100 MHz closure one family at a time

`main` takes branch `hdmi-dsp-pairs` (R218): the scaler's 13 DSP sites in the qsf re-paired so each adder's two
polyphase products share a column. qsf only, no sys/ file touched. At 100 MHz HDMI went from -0.02 / -0.33 to passing
on all three seeds (+0.075 to +0.414 at slow 100).

The first 100 MHz round (R218, sm3-builds/close-today/close100/CLOSE100.md): best fit c0 (batch B + the pairing),
system clock -0.874 / -1.372 / -1.346 at slow 100 on seeds 1-3, hold positive, chip 40,664-40,788 ALM. Stacked RTL
forms (steps 1 and 2) each cleared their family but did not beat c0 and cost about 300 ALM; the fitter's effort
settings are at their ceiling. Now: one form at a time on c0, each fitted on three seeds and kept only if the
three-seed worst improves by 0.1 ns for its area.

Board (2026-12-04, close-today/BOARD.md): batch B at 135 MHz runs Daytona 2 at about 58 FPS (one corner slows), Sega
Rally 2 with a clean start line and small slowdowns on the track, VF3 a steady 58. At 100 MHz: Scud Race half its race
at 58 FPS and the rest 29-39, VF3 almost full speed, some tile overruns on the menu (the tile generator's line budget
at the low clock; to watch at each step). The sound server is `/media/fat/games/arcsnd/arcsnd`, started by hand; the
`arcsnd_test/arcsnd` binary is an old build without Sega Rally 2.

## Update (2026-12-04, evening): batch B in main

`main` takes branch `area-batch-b` (R217): the texture cache's tags a way at a time, the scaler's INTER / DOWNSCALE /
PALETTE off on the instance from the qsf (sys/ untouched; the 13 scaler DSP pins renamed to the new adder numbers),
the double unit's stopper as two one-hots, the interpolants' riders on a second line tap. Every bench identical to
today's core. Chip at 135 MHz 40,614 / 40,528 / 40,561 ALM (-868 on the mean against the core before batch A), M10K
533, hold positive. At 100 MHz setup -1.03 to -1.57 ns. Board: batch B at 135 MHz, seed 2 (md5 32045ff0) runs
Daytona 2 at about 58 FPS, one corner slowing; the speed-ups already in main reach the board now that it fits.

Building main: the committed Model3.qsf has release off and sources sys_analog.tcl; board builds add
`M3_RELEASE=1` and source `sys/sys_dual_sdram.tcl` (the build script does both). A plain build of the committed qsf
does not place.

Next: the 100 MHz closure on this base (sm3-builds/close-today/close100, CLOSE100.md), then 5 MHz steps (D-95).

## Update (2026-12-04): the rebuild stopped, closure through today's core

`main` takes branch `area-batch-a` (R216, D-95): four zero-cycle area items, every bench identical to the core before
them. zc2 (R204), fctiw / fctiwz out of the double unit, R205 A2's rest, R215 V1-V4. At 135 MHz on refT's flow: chip
41,271 / 41,289 / 41,270 ALM against 41,405 / 41,468 / 41,422 (mean -155), M10K 539, hold positive on all three
seeds. With it the core places at 100 MHz (it did not before). Board: the 100 MHz build (with iuc as well, md5
fbdc6056) runs Daytona 2 correctly, 29 FPS in most scenes, 60 in some. The merged set (without iuc) is being built at
main's own settings for a board check: sm3-builds/build-main-c5d65c9.

The CPU rebuild (D-89) is stopped (D-95): +13.1 % / +10.7 % cycles against today's core at the same clock, the CPU
13,1xx ALM against 13,528, and -2.6 to -3.3 ns at 135 after the closure loop. It stays on branch cpu-rebuild-work-wip.

Closure now (D-95): all zero-cycle, no-timing-risk area items first, then close at 100 MHz, then 5 MHz steps, each
closed on one seed of three with hold positive, priced in ALM, its SDRAM capture checked and board-tested.

| Work | Where | State |
|---|---|---|
| Batch A | `main` | merged; 100 MHz build board-tested (with iuc) |
| Batch B: texture cache tags a way at a time, ascal INTER / DOWNSCALE / PALETTE off by qsf parameter override, the double unit's stopper as two one-hots, the interpolants' riders on a second tap | sm3-builds/close-today/batchB, BATCHB.md | building, proofs and fits at 135 and 100 running |
| Every area item looked at, with its state | sm3-builds/close-today/SAVINGS.md | the list to use instead of another review |
| Timing-risk area items (iuc, fsel, fzsel, the 1/w ring) | SAVINGS.md section 2 | each to be fitted on its own |
| Today's core at 135: failing families and zero-cycle fixes | sm3-builds/close-today/TIMING.md | the CPU 2.3-3.0 ns short, the Real3D 2.0-2.5 ns short after them |
| The 100 MHz baseline | sm3-builds/close-today/BASE100.md, tree100 | 100 MHz PLL ready; today's core alone did not place |
| Decisions held | SAVINGS.md section 3 | video_calc (a build-step stub, as Model 1 does), R207's DSP forms (good to about 105 MHz) |

Findings from the session, including the wrong ones, are in R216.

## Update (2026-11-27, evening): where everything is

`main` takes branch `dirn`: the branch-direction table (D-90, R209) on, `M3_DIRN=1024` in the qsf. One M10K, +91
ALM; -3.36% of Daytona 2's race frame and -3.21% of Sega Rally 2's start line on the replay bench, results unchanged.
Board test dirn140_s3 (RBF 37541dd3, dual, 140 MHz, hold +0.066 ns, setup -4.03 / -3.89 ns): Daytona 2 about the
same as all1 and its course-guide attract right; Sega Rally 2 no start-line slowdown, one or two in the race, mostly
through water; Scud Race the same; VF3 good. Calibration SDRAM1 6 1 35 20, SDRAM2 7 1 36 22 (SDRAM2's window 13
steps wider than on c5_s2's boot). Not a release (D-87).

The study now carries R201 (the CPU kit), R203 (the calibration margin) and R206 (one calibration engine), which went
into `main` with all1 and calib-shared without their entries, each with its board result.

| Work | Where | State |
|---|---|---|
| Everything above | `main` | board-tested |
| CPU rebuilt for 140 (D-89, R208 draft) | sm3-builds/cpu-rebuild (NOTES §6-12, proto/ipipe6-9) | integer pipeline with way prediction (route B: 91-92% of loads hit the MRU way) fits 153-160 MHz alone, hold positive; the in-chip probe of v9 running; then the I-cache front end |
| Real3D area, second pass (R207 draft) | sm3-builds/area-r3d2, patches/area-r3d2-R4-dba80c1.patch | -270 to -400 chip ALM, 0 frame cycles, 0 pixels wrong; DSP 87 -> 106 of 112 pushes 11-12 blocks to the far columns and makes them the Real3D's worst path; packing lone small multipliers two to a block proposed, not built |
| CPU / Real3D area, first passes (R204, R205 drafts) | sm3-builds/area-cpu, area-r3d | zc2 and A2 on hold |
| 8-stage single FPU (R202 draft) | sm3-builds/sfpu | bench-proven; +3.75% / +3.44% cycles, needs rebasing |
| TLB misses made cheaper (D-88) | not started | after the CPU rebuild's current steps |
| M3_R3EMPTY, M3_R3PF | in `main`, switched off | need area |

Branch `sys-timing` (R210): the system side's timing at 140 MHz, all cycle-exact behind m3_system parameters, with
377 register sites in the qsf. Both SDRAM capture clocks close on every fit (+0.26 to +0.56 ns; main -0.8 to -1.4),
hold positive at every corner on its three final fits, the clk_hps / clk_sys crossings registered. System-side setup
is not closed: it needs room from the CPU and Real3D work (R210's experiment fit). HDMI still fails on 6 of 10 fits.
Board: st11_s2 (f4052cd0) good in VF3, Scud Race, Sega Rally 2, Daytona 2.

Branch `lat` (R212): SDR2_CAPX 0, SDR_TRCD 2 (3 clocks at the pins), SDR_HITRD 1: -1.8% of Daytona 2's race frame
on the board-like bench. Board l2_s1 (09d8c477): Daytona 2 track 1 at 90-95% full speed, collisions without slowdown,
one corner left; VF3, Scud Race, Sega Rally 2 good; calibration 6 1 37 21 / 13 1 23 22.

Branch `cmb5` (R213): DSPC (PRECHARGE / ACTIVATE from dispatch, -0.57% / -0.25% on the board-like bench), HRL and
the row-register form for its timing, the buttons' clk_hps / clk_sys crossing (one clk_sys edge), the up/down gear
lever (profile flag bits 0 / 1; Le Mans 24's MRA already sets it). Board cmb5_s2 (17851f89) good in every game.
Open on main: capture 1's setup fails on some seeds since CAPX 0 (worst -1.28 ns; about -0.09 at the calibrated
phase): dl_data's select after the cap registers plus sites is next, the first SDRAM's band top the fallback (R213 §9,
sm3-builds/sys-timing NOTES M30). Capture 2's hold is thin (+0.04 ns at worst): its phase is for later.

Branch `cb1` (R207): the Real3D's proven small set (mip-level split, registered no-miss flag, VROM flag, fog
viewport DSP form, divider-lane register; reset MAX_FANOUT 24 and the scaler's DSP pins in the qsf). Board cb1_s2
(38df6240) good. R4's DSP forms stay out: their paths fail on silicon at 140 (R207 §9). The Real3D still fails by
2.3-4.5 ns, mostly routing; it needs room in the chip.

Branch `c5a` (R214): the first SDRAM's capture hop closed by moving dl_data's word select after the cap registers
(no cycle) and siting the cap registers 2-3 LABs out. Board c5a_s1 (ad478af5) good. Decisions D-92 (no Step split),
D-93 (sign-extending loads a cycle later in the rebuilt CPU), D-94 (download crossing held for room). Main fits by the
seed now (main 61d5786: one seed of five with hold positive): room in the chip is the limit for every block.

For later (R215): four small cycle-free, bit-identical Real3D geometry items, benched (VF3 400 / Daytona 2 676 frames
identical), about -60 to -110 ALM and -1 M10K in a fit: the VPU divider's two delay lines in one block, one int16
converter shared, the set-up port's y-sort as integer keys, and (needs a fit) the side-memory write data from the
result register. Patch sm3-builds/r3d-study/patches/r3d-study-V1-V4-446aa80.patch (md5 daaffaf4). To ride with the
next Real3D batch; not worth a fit alone. The Real3D is otherwise lean: the room for 140 MHz is the CPU rebuild's.

Open from the board: Scud Race's green polygons on the bridge after another Model 3 game (stale memory; R214).
Open from the board: Sega Rally 2's slowdowns going through water, Real3D or CPU, to be measured on replay frames
captured there.


## Update (2026-11-27): where everything is

`main` takes branch `all1` (one board test, all1_s2, RBF c26b7cad, dual, 140 MHz): the CPU kit (conversions on their
own port, the double unit's iterative front, the FP load word forwarded, fcmpu released early, bypassed doubles: about
-3.1% / -4.7% of the race / start-line frame on the replay bench), the SDRAM calibration with hostile traffic, four
sweeps and a 12-step early margin, and the contributor's changes behind switches (M3_DMADIR and M3_SND_WD13 on;
M3_R3EMPTY, M3_R3PF, M3_R3LATE off). Board: VF3 solid 60; Daytona 2's course-guide attract right and 70-80% of track 1
at 60; Sega Rally 2 no start-line slowdown, one slowdown about halfway; Scud Race mostly 60, the bridge start line 30.
Calibration on Auto: SDRAM1 +6 (width 36), SDRAM2 +12 (width 22). Setup -4.25 / -4.11 ns: not a release (D-87).

| Work | Where | State |
|---|---|---|
| Everything above | `main` | board-tested |
| Area pass: CPU / Real3D / system side (D-87) | sm3-builds/area-cpu, area-r3d, area-sys | in progress |
| 8-stage single FPU, no early forward (R202 draft) | sm3-builds/sfpu, patch against c5d4783 | bench-proven; +3.75% / +3.44% cycles, needs rebasing |
| M3_R3EMPTY, M3_R3PF | in `main`, switched off | need area |
| FP store slot (kit item 1e), load-use 3 | not built | |

Rule: board-proven work goes to `main` on its own branch with a `--no-ff` merge; anything waiting for the board sits on
a pushed branch off `main`; nothing that has passed stays only in sm3-builds.

## Update (2026-11-26): where everything is

`main` now carries the 140 MHz work that has run on my board: the system side with automatic SDRAM read calibration
(R198, D-83) and the Real3D rework (R197), merged from `work-140`. The tree builds at 140 MHz (PLL at 840 MHz). Its
RTL is the combo7 tree that ran VF3, Daytona 2 and Sega Rally 2 on Auto calibration (combo7b_s2; SDRAM1 +3 / 36,
SDRAM2 +2 / 35). Timing is not closed (about -4.3 ns, CPU first, then Real3D): no release until it is (D-81).

| Work | Where | State |
|---|---|---|
| 140 system side + calibration, Real3D rework | `main` | board-run at 140 |
| CPU conversion port + iterative double front + step-1 guard (df4, R200, D-86) | branch `cpu-kit` (on `main`) | bench-proven; board test at 130 pending (df4_s1) |
| CPU kit items 1b-1e | sm3-builds/kit (in progress) | |
| 140 single-precision FPU | sm3-builds/sfpu (in progress) | |
| The contributor's changes (D-84, D-85) | sm3-builds/picks (in progress) | |
| Findings only: 130 closure (R194), ISA census (R195), CPU at 140 (R196), fork review, independent review | study + sm3-builds/{tc130,isa,cpu140,fork-review,review140} | |

Rule from here: every agent's work is rebased onto `main` before it is tested on the board, and goes in on its own
branch with a `--no-ff` merge once the board passes it. Nothing lives only in sm3-builds once it has passed.

## Update (2026-11-25)

`main` takes branch `sr2-dec-readout`: the frame-time overlay (M3_FBUSY_BUILD only) shows the last value the CPU
wrote to DEC, row 6's third value, latched once a second (`cmdec_s1`, eeec1604; one flop in ppc_core, 33 in
m3_frame_busy). Release builds are unchanged.

Board (cmdec_s1, Sega Rally 2, a full lap): the game writes 0x00043711 every frame, the same as a clean boot on the
bench, so the board does not calibrate short (D-78 corrected). With the CPI items and PRX the start line holds
51-58 fps but for one second at 38; its long frames (up to 1.6 vblank outside the DMA calls) are unexplained, with no
Real3D drop or hold. The two race slowdowns (FPS 29-50) are the Real3D dropping 7-28 frames a second while every CPU
frame is under 0.9 vblank. Readings in `sm3-builds/c135/NOTES.md`.

Under way (D-80): closing the setup slack at 130 MHz in `sm3-builds/tc130/` (about -3.8 ns over some 15,500
endpoints), then 135 and 140 again. Model3.rbf on the board is cmdec_s1.

## Update (2026-11-20)

`main` takes branch `cpu-r3d-130` with a `--no-ff` merge: the RTL of `cxp130_s1` (ac2e1b55), board-tested.
- **R191:** r3d_mem's 8E copies by four-word group (v3) and polygon RAM writes gathered into DDR3 bursts; row 6 of the
  frame-time overlay now reads DD SS WWWW (frames dropped at a flip, swaps, longest swap wait) and the DMA total.
  v5 (posted store writes) stays out: with the bursts it still made five polygon-RAM-heavy frames slower (D-48).
- **R188 / R192:** the CPI items. **R193:** PRX (an RPX access pre-reads its set while its page is pending).
- Model3.qsf: UNFORCE_MERGE_PLL_OUTPUT_COUNTER on pll_0002, so the two SDRAM clocks stay separate counters.

Board (cxp130_s1, dual, 130 MHz, 3125 / 2885 ps, with M3_FBUSY_BUILD): VF3 full 60, no lockup; Scud Race good (its
usual short 30 at the start of track 1); Daytona 2's course-guide attract correct, and about 8-10% of track 1 now
holds 60. 41,128 ALM, setup -3.494 / -3.600, hold positive, HDMI -0.20. Model3.rbf on the board is cxp130_s1.

Findings (study D-76 to D-79, R191-R193):
- Daytona 2's race is the CPU's: real race frames (749 k instructions a loop) run 1.098-1.117 vblank on the bench,
  the board 1.01-1.10; the Real3D holds it only 0.005-0.013. Late loops are slow motion (4C76C counts overruns, no
  catch-up). Nothing affordable reaches -10%: dual dispatch could take at most 2.8-4.9% for 1,500+ ALM.
- Sega Rally 2's start line is not speed. The game measures vblank-to-flip once at boot (6AC20-6AD00) and uses it as
  the decrementer reload (4C21A8); a short value gives exactly the board's 2.00-vblank frames. A clean boot on the
  bench measures 0x43711 (right). Next: show the live mtdec value on the overlay (build `cmdec_s1` under way).
- 135 MHz is dropped (D-79): at 135 the first SDRAM reads only at 2778 ps, and there Daytona 2's course-guide attract
  goes wrong (c135p, c135z). Builds and notes in `sm3-builds/c135/`. The course guide is the check for wrong results
  at any new clock.
- No second geometry engine (D-77).

Still open: the board's short SR2 calibration, Daytona 2's last few percent, Real3D speed in SR2's heavy views, timing
slack at 130, the old single SDRAM module (D-73). No releases until the speed is right.

## Update (2026-11-19)

`main` takes branch `sr2-r3dmem` with a `--no-ff` merge: D-74's three changes and the frame-time measurement.
- **R189, r3d_mem:** a re-opened 8E group joins the open run, the age flush waits for a free clock (it also closes a
  word dropped from both copies), and the deferred copy pauses for waiting writes. +9 ALM.
- **b6 (R188, R179):** the reciprocal seed tables in M10K. About -100 ALM, +2 M10K (536 / 553).
- **R190, area:** the second SDRAM told it carries only work RAM, the edge walker and FP divider remainder at 54 bits,
  the DDR3 arbiter's one-hot select. -131 ALM by entity, no M10K.
- **m3_frame_busy** with Daytona 2's decrementer-paced frame and the DMA-wait split, and the qsf switch
  `M3_FBUSY_BUILD` (commented out) for a release build with overlay rows 6-7.

Board: `cd74_s1` (743bfb4c) is Model3.rbf: this tree with M3_FBUSY_BUILD, dual, 130 MHz, 3125 / 2885 ps. 41,076 ALM,
setup -3.828 / -3.803, hold positive, HDMI +0.09 / +0.17. VF3, Scud Race, Daytona 2 and Sega Rally 2 run with no
lockup. No release RBF of this tree is fitted yet (u_sdr2's refresh path moved 0.3-0.6 ns in R190's fit: two seeds).

Sega Rally 2 over a lap (`sm3-builds/d74/NOTES.md`): DMA wait 0.00-0.22 vblank (was 0.61-0.81), most of the lap
57-58 fps. Left: the start line (frames pinned at 2.00, the host held outside the DMA calls) and two stretches
(the game loop at 60, the Real3D dropping frames, FPS 19-43). Daytona 2 unchanged: CPU-bound at 1.01-1.10 vblank.

Next (D-75): a fair boost to the Real3D, for Daytona 2 as well as SR2. First split where SR2's and Daytona 2's heavy
frames go (geometry, rasteriser, texture path, held host access), then price the speed-ups. The CPI items (R188)
stay in `sm3-builds/cpuspeed/` until that split says how much of Daytona 2's frame is the CPU.

Before the 2026-11-19 power outage the session's scratch files went to `sm3-builds/session-save-2026-11-19/`; the
board script is now `sm3-builds/board-tools/b.sh`.

## Update (2026-11-17)

`main` is the `--no-ff` merge of `sdram-130` (ae56d77): 130 MHz on one or two SDRAM modules. `git revert -m 1` on the
merge undoes it. Nothing from the CPU speed pass is committed; it is all in `sm3-builds/cpuspeed/`.

**Model3.rbf on the board is `cfb3_s1`** (15fab5a4), a measurement build: dual, 130 MHz, 3125 / 2885 ps, without the
CPI items. Row 7 of the overlay times each frame against the vblank (one vblank = 227B units of 256 clocks) and
splits the longest into Real3D DMA wait and the rest; row 6 has the DMA wait's range and total. VF3's frame count is
wrong in it (stale 4.85 vblank); its pacing needs its own rule. `c130ddpa_s1` is the board-tested release build.

Board readings (readings by the second in `sm3-builds/cpuspeed/NOTES.md`):

| Game, scene | FPS | Frame (vblank) | DMA wait | Rest |
|---|---|---|---|---|
| Daytona 2, track 1 | 27-31 | 1.01-1.10, peaks 1.24-1.31 | 0.03-0.04 | 0.99-1.16 |
| Sega Rally 2, racing | 57-58 | 0.6-0.9 | 0.08-0.35 | 0.57-0.70 |
| Sega Rally 2, start line | 28-29 | 1.29-1.79 | 0.61-0.81 | 0.70-0.82 |
| Sega Rally 2, slowdowns | 28-29 | 1.1-1.41 | 0.60-0.73 | 0.63-0.67 |
| Sega Rally 2, single 2.0 frames | | 2.00-2.06 | 0.31-0.41 | 1.63-1.69 |

- **Daytona 2's race is CPU-bound, just over a vblank.** The loop is paced by the decrementer, not the vblank (R159,
  R160), and a frame runs from the decrementer event that starts the loop to the pacing call at 4C6FC. Holding 60
  through the lap needs about 10% off the CPU's frame, about 25% at the worst spots. "Rest" still includes cache
  misses, SDRAM waits and held Real3D accesses; splitting it is the next measurement.
- **Sega Rally 2 is not CPU-bound** (my 2026-11-16 note above was wrong for it). Its CPU work stays under 0.82 vblank;
  every slow frame is over because of waits in its Real3D DMA calls (6F468, 6F50C, polling C200000C bit 7), or, in
  the single 2.0 frames, a hold outside them (likely a Real3D store held by r3d_cmd's sw_wait or full write FIFO).
  Supermodel's DMA is instant, so this is our RTL. The bench investigation is in `sm3-builds/sr2dma/`.
- **CPI items 1-2 plus b6** (`csb_s1`, d05c0942, 41,097 ALM): test_cpu 2,075,079 cycles against 2,119,480; Daytona 2's
  attract loop 3.2-3.7% shorter (p50 0.850 to 0.820 vblank). On the board Daytona 2 still runs at 30, as the
  readings above predict. The R188 draft is in `sm3-builds/cpuspeed/R-entry.md`.
- The first measurement build counted no Daytona 2 race frames: it ended frames at the boot's vblank poll at 4C6CC,
  which the race never runs. Its bench check had covered boot frames only.
- The second SDRAM module gives Daytona 2 almost nothing (attract loop 0.868 vblank at single 120 scaled to 130,
  against 0.850-0.884 dual).

Still open: the old single module (D-73), a power-up read-phase sweep (no decision), the area pass, and the Daytona 2
frame split.

## Update (2026-11-16)

One squashed commit on branch `sdram-130` (ae56d77, merged into `main` with `--no-ff` on 2026-11-17) takes everything since 718e9e4 that the board build
has. That is `sm3-builds/ddio/ddio-718e9e4.patch` (md5 99698145…) at 130 MHz with 3125 / 2885 ps, plus the study's
D-59 to D-73 and R169 to R187 (there is no R181).

**130 MHz is back on the new SDRAM modules** (R187). The SDRAM clock pins come from DDIO cells, each clocked by its own PLL output. The SDRAM interfaces are
reported in every fit (`sdram_io.txt`). SU_PAIR and fix B are in.
- **Model3.rbf on the board: `c130ddpa_s1`** (2629cdbc), dual, 130 MHz, outclk_2 3125 / outclk_3 2885 ps. No lockup in
  VF3 (20 minutes of attract plus an in-game round), Scud Race or Daytona 2. Frame rate: Sega Rally 2 is mostly 30 in
  game and 60 in attract, Scud Race has small drops to 30, Daytona 2 is 60 in attract and mostly 30 on track 1. Those
  are CPU-bound; the next speed step is the CPU (the cpi3 items need about 110 ALM freed). Wrong for Sega Rally 2:
  see 2026-11-17.
- `c130ddpp_s1` (3365 / 3125) locked up in VF3. It is the same fit as (a), so the lockup was the SDRAM read timing,
  not a clk_sys path. `c125ddpp_s1` (3500 / 3250 at 125) passed. At 125, 4000 ps does not work on the dual board
  (D-72). The plain-DDIO builds put the second SDRAM about there and were not tried.
- `c130ddpb_s1` (280a590d, 3365 / 2885, only SDRAM2 moved) also runs VF3, so the 130 MHz failure was the second
  SDRAM's read. (a)'s 3125 ps stays the first SDRAM's default: its eye centre is nearer c125ddpp's. Model3.rbf on the
  board is (a) again.
- **Deferred (D-73): the old single module.** I am not stripping the MiSTer down to swap it back yet. The build
  for it is `c130sd_s1` (ade245af, single, 130, 3125 ps). If VF3 locks there, the power-up read-phase sweep is next.
- The plain-DDIO builds (`c125dd_s1`, `c130dd_s2`, `c125sd_s1`, `c125dd35_s1`) are reference only.
- Under way: the CPU speed pass in `sm3-builds/cpuspeed/`. It measures Daytona 2's race frames against the vblank, then
  cpi3's items with the fetch fix and a zero-cycle area pass to pay for them.

## Update (2026-11-14), not committed

Nothing new is committed or pushed since 718e9e4. The study's working tree carries D-59 to D-69. The R-entries
below were drafts in `sm3-builds/` then; they are in the study since 2026-11-16.

**The board** (MiSTer Pi R2, now 192.168.1.128):
- Two new 128 MB SDRAM modules are fitted. The second sits where the analog board was; the analog board is off.
- SW3 is ON and SW1 is OFF (SW1 had been routing HDMI audio to the user port).
- MemTest256, built from source in `sm3-builds/memtest256`, reads 256 MB = 128 + 128. Slot 1 passes at 153 MHz, slot 2 at 157 MHz.
- arcsnd is not in `user-startup.sh` and has to be started by hand after a boot.
- `Model3.rbf` is `d130_s2_3728ac8d`.

**130 MHz broke with the new modules, and the second SDRAM floating was the main cause** (`sm3-builds/cl3/NOTES.md`):
- so130 (CL2) froze when the 3D started. b10 at 120 MHz worked.
- CL3 (`cl3_130_s2`) changed nothing. That was a wrong turn: the SDRAM reads fine at CL2.
- `d130` (so130 built as a dual-SDRAM core with the module held deselected) runs Scud, Daytona 2, Bass Fishing,
  Spikeout, Lost World and Sega Rally 2 at 130. VF3 still freezes as its 3D starts; the cause is not found.
- c125 (125 MHz everywhere) works.
- A single build on a board that has the second SDRAM is therefore unsafe at 130 (D-67 amended).

**Decisions D-62 to D-69, in the study table:**
- D-62: sound into the FPGA if it fits, plus the audio-filter patch.
- D-63: built for the second SDRAM.
- D-64: a Step 1.x / 2.x split, Model3s1x and Model3s2x. It waits on the sound board.
- D-65: the wide micro-ROM for m3_s68k.
- D-66: the CPU's work RAM goes on the second SDRAM.
- D-67: single builds use arcsnd, dual builds the FPGA, one MRA per game. Amended.
- D-68: until the sound board fits, dual builds keep arcsnd and stay one core.
- D-69: the target is a single core and a dual core at CPU 125 / rest 130, from a second PLL, with the RPE bug fixed first.

**Drafts, all to revisit:**
- R174, `cpi3`: CPI items 2 and 4 are built. Daytona 2 is −3.1% busy; it does not fit.
  The VF3 2-word DMA difference is the game's own stfs/lfs round trip, not a core bug.
- R175, `tclose3`: timing round 2, b10. Mean TNS is −11%; b10 is on the board.
- R176, `snd`: FPGA sound priced; the opcode census; the filter patch is −470 ALM in its block.
- R177, `s68k`: m3_s68k at 1,153 ALM, lock-step with fx68k on all ten programs.
- R178, `snd2`: the FPGA sound board built and benched. It is about +5,750 ALM net and does not fit.
- R179, `area3`: b4 is about −790 ALM needed. It also found the RPE bug.
- R180, `split`: the Step 1.x / 2.x measurement, still running.
- R182, `csplit2`: the split on b10. `cs2f_120_s1_c62b7c40` is CPU 120 / rest 130, dual, with the filter patch. It is not yet on the board.

**Open:**
- The RPE bug (`test_cpu --mis` seed 9). The first fix job was stopped by a safety filter before it finished.
- VF3 at 130.
- The FPGA sound board's room, about 2,500-3,500 ALM short per Step core.
- The one-sample SCSP engine mismatch at extreme latency.

## Update (2026-11-12)

`main` is e8a06ac, pushed: a `--no-ff` merge of `spikeout` (87e7f16), on top of 18026dd (README and LICENSE).

**Done:**
- **Spikeout Final Edition** (study R170; notes and tools in `sm3-builds/spikeout/`). Its banked CROM is 112 MiB, so
  the set needs 135 MiB of the 128 MiB SDRAM: CROM3 (banks 12-13, 16 MiB) now lives in DDR3 at 0x3E000000, read by the
  new `m3_xcrom` on the loader's DDR3 port (D-42 amended). The 315-5881 key comes from configuration bytes 22-25
  (Daytona 2's 29250E16 when a set gives none); Spikeout's is 29236FC8. The compressed mode is still not needed (0
  compressed words in 8,000 frames). arcsnd needed no change. Board, 130 MHz build `so130_s2` (RBF 6bbed34b, hold
  positive at all corners): boots to the attract at 58 fps. `main` takes it at 120 MHz; no 120 MHz fit of it yet.
  - Open: a solid black floor-shaped quad under the fighter in the attract's tatami-room scene, probably the shadow
    drawn opaque; not yet compared with Supermodel on that scene. Play, controls and sound not yet reported.
  - `m3_xcrom`'s select path is -2.37 ns at 130 MHz (inside the CPU's slack); register it when closure reaches it.
  - Wrong turns: a split across the picture in the first photo was the capture card (60 fps), not the core; the
    `tb_m3_sec` bench took the Real3D DMA's CROM reads as security-board accesses (22,932 false differ), fixed.
- **Sega Rally 2's board test** at 130 MHz passed in full, and the arcsnd fork's `model3` branch is one squashed
  commit, 85ce77d, with `releases/arcsnd_20261112.zip` (binary 748320bb); tested on the board from the zip. The
  release's version stamp (007847a) names the pre-squash commit; the source is identical.
- **Clock-split test** (draft R169 in `sm3-builds/csplit/`, not in the study; RBFs `cs110_s2_14b58fc0`,
  `cs120_s2_55bbd389`): the CPU at 110 or 120 MHz with the rest at 130 did not give VF3's attract a full 60; the full
  130 build does. So the CPU's own speed matters, which led to D-59.
- **D-59 and D-60** are in the study's working tree, **not committed**: D-59, close timing at 130 or better the CPU's
  CPI, and the CPI is to be bettered regardless; D-60, start with CPI items 1 and 2, the area from the core's own
  modules at zero cycle cost (D-57 stands). They go in with R169 and R171.
- **CPI study** (draft R171, `sm3-builds/cpi/NOTES.md`): CPI 2.92 on Daytona 2's attract, 2.69 on VF3. 60 fps at 120
  MHz needs about 8% (race median) to 14% (race p90, city/replay shots) fewer CPU cycles; VF3 has a few percent margin.
  Ranked plan: store misses allocating without a fill (VF3 -5.3% est.), MMU replay without refetch (Daytona 2 -2.5%),
  dynamic branch direction (reopens D-30), one-cycle stfs/fcmpu. A second posted line write in the SDRAM port gained
  nothing and corrupted data (`tree_pw2`, not kept): the data wait is the port busy, not a shallow buffer.

**Running:** CPI items 1 and 2 (`sm3-builds/cpi2/`): build, benches, the area account, one 120 MHz fit, draft R172.

**Board** (192.168.1.105 on 2026-11-12; DHCP moved it): `Model3.rbf` is Spikeout's `so130_s2` (6bbed34b), which runs
every game at 130 MHz. The full 130 build adbc4c0e is at `/media/fat/model3_backup/` and
`_Arcade/cores/Model3.rbf.f130sr2`. arcsnd release 20261112 runs by hand.

**Still queued:** the black quad in Spikeout, timing closure, Daytona 2's race, the Bass Fishing hiss, the 93 ms
watchdog; Lost World's guns from a Sinden, a mouse and a stick (D-61); edge smoothing as a post-pass on the finished
picture (FXAA-like: 3-4 line buffers, about 4-5 M10K and a few hundred ALM; no room yet). Done since: the arcsnd PR is
open (ppriest/MiSTer_ArcadeSoundServer#2, one commit 6c551fd, with the interrupt move for the Sinden driver's USB load).

## Paused work and queue (2026-11-10, night)

Everything is paused; Sega Rally 2 is done (below). Each workstream's notes live in its `sm3-builds/` folder (git-ignored); the
study's R-entries carry the findings. To pick a stream up, read its folder's notes first.

**Done 2026-11-11: Sega Rally 2** (study R168; notes in `sm3-builds/srally2/`). It halted at boot (black screen) on
the PVR: it needs version 7, so Step 2.x now reads 0x00071202 and Step 1.x keeps 0x00060103 (D-41 amended). On the
board at 130 MHz (`sm3-builds/sr2_130p_s2_adbc4c0e.rbf`, hold positive at all corners) with arcsnd ad1a76a0: boots,
attract, race, music, controls and the FPS counter's 1 s default all fine. `main` (merge 4834f66 of `srally2`,
c684fb5) takes the change at **120 MHz**; the 130 MHz PLL/SYS_HZ hunks stay out (−3.7 ns setup, a test clock). No
120 MHz build with the PVR change has been fitted yet. The fork's `model3` has 479da3e (README: the DSP in the FPGA
and what a core needs) and 625699c (all 63 Games.xml sets claimed; DSB2's wait loops found by pattern, Sega Rally 2's
DSB2 time 1.40 s -> 0.33 s for a 121.7 s race, output unchanged).
- Wrong turns: my first board build (`sr2_130_s2`, 26e6cafb) lacked the PVR fix and gave the black screen; I first
  suspected the MRA and the banking, but the bench showed the LED-code halt at frame 75. The C1 53C810 probe and the
  93C46 DO difference (R168 §3, §3a) show nothing on the board.

**Paused, in order of priority:**
1. **Timing closure** (the top priority; ahead of speed and area). Census done: `sm3-builds/tclose/CENSUS.md` and
   `tclose/cen/`. 110 MHz at every corner looks reachable; 120 needs LAB headroom and the clock split. Two fix streams
   were started and stopped early:
   - non-CPU (`sm3-builds/tc2`): the sound DSP's ring addresses pipelined (free: about 35% spare clocks a sample),
     MAX_FANOUT on sys_top's `gp_outr[17..20]`/`rack` in the qsf (no sys/ edit), `tq_full` registered, the colour
     operand fed `texel ^ x` and the texel differences registered, the steering and FPS overlay outputs registered;
   - CPU C1/C4 (`sm3-builds/tc3`): `fpx_cond` and the other `ser_wait` sources from next values, the BAT/TLB enables a
     cycle ahead, the fetch-queue compares from the one-hot `o`; cycle-identical as R140.
   Next after those: CPU C2/C3/C5 (I-cache `rd_a`, `da_av`, D-cache tag compare), geometry G2/G3 (`rst_geo` fan-out,
   `xw_data` select), then the DSP anchors (f4b) for a few tenths.
2. **Clock-split test** (branch `clksplit`, created from 8ea120d, empty): the CPU on its own clock at 110 MHz, the rest
   at 120 and at 130 (D-52; CDC at the CPU's m_* port, snoop, ext_int, reset; outclk_3; set_clock_groups in our sdc).
   At 130 MHz everything runs faster together, so the board result (R167: Daytona 2's attract and VF3 at 60) cannot
   say whether the CPU or the Real3D/SDRAM made the difference. These builds would.
3. **Daytona 2's race** stays at 30 even at 130 MHz (attract is at 60). Map it like R160 (`sm3-builds/d2race`, just
   started): CPU, geometry and rasteriser per frame at 120 and 130, the game's pacing in a race, Supermodel's race
   frame rate. Then the same for a cloth-heavy VF3 fight, to see which block's speed gave VF3 its 60.
4. **CPU re-pipelining study** (desk only): a 603e pipeline laid out for about 150 MHz on its own, with forwarding and
   prediction redesigned so cycles stay as they are (D-57). Other cores close CPUs at 145-150 MHz, including Namco
   System 22/23 at 99.9% full; ours was built for cycle count first and retrofitted for timing.
5. **CPU memory:** reads going ahead of the CPU's posted writes (about −1.6% of Daytona 2's loop, bench first), and the
   second SDRAM as the CPU's own memory when the modules arrive (−4 to −6% est.; it costs area: a second controller).
6. **Sound:**
   - Bass Fishing hiss after a direct game change: arcsnd fix in `sm3-builds/sound/bass` (md5 40d24879, stray session
     removed, session number in the tag), not yet board-tested or committed; the likely root cause is the sound DSP's
     failing timing at 120, which item 1's DSP pipelining addresses. The bridge side (+12 ALM) needs a decision.
   - The bridge's 93 ms watchdog reboots the sound board if a live server stalls that long: raise to 1-2 s.
   - The arcsnd PR to ppriest: draft `sm3-builds/arcsnd_pr_draft.md`; the README additions are now committed on the fork
     (479da3e), and the PR should also say every set is claimed (625699c). Ben approves the PR text before it is opened.
7. **Area:** the device is full (4,191 / 4,191 LABs, about 620 ALM free). The only large item left is the CPU's MLAB
   files into M10K (about 380 ALM, 7 M10K), which needs a speed proof first.

## Update (2026-11-10)

`main` is ad35700, pushed: a `--no-ff` merge of `area`, which carries `timing-120` (`git revert -m 1 ad35700` undoes
the batch). The tree is board build `next2_s3`'s RTL (RBF 4c02ce46), on the board now: **120 MHz** (PLL and SYS_HZ),
41,286 ALM (98.5%), 4,191 / 4,191 LABs, 528 M10K, 90 DSP; setup −3.08 / −3.23 ns at slow 100 / −40 °C, hold positive
at every corner (least +0.016 ns), HDMI −0.31 ns. The study's R138-R166 and D-50 to D-58 carry the detail.

- **In since 2026-11-08:** timing rounds (R138-R140, R146-R148: geometry MAC stage); area passes (R151, R153, R155,
  R157, R163, R164: storage into M10K, the MPC106 file in M10K with a reset sweep, the interconnect, the FPU);
  `MISTER_DUAL_SDRAM` off while the analog board is fitted (R150); player controls with Template e901a9f and Model 2's
  steering options (R154, R166); Scud Race's HUD (the tile generator's bus timing, R152); the Real3D DMA bursts and
  the pair queue (R144, R149, R156, R165); sound (below); the FPS counter averaged over 5 s.
- **Sound (D-51, D-53, D-55; R142, R145, R159, R161):** the 68000, the SCSP slots and the Digital Sound Board run on
  the HPS in arcsnd (my fork alphanu1/MiSTer_ArcadeSoundServer, branch `model3`, 7ccac34; PR to ppriest not opened,
  draft in `sm3-builds/arcsnd_pr_draft.md`). The SCSP DSPs and the bridge are in the core (`rtl/sound`). Output +12 dB
  fixed, OSD Volume on top. On the board with arcsnd 35c3d966 (run by hand from `/media/fat/arcsnd_test/`): VF3 seven
  stages clean at 57-58 fps, Scud Race and Daytona 2 (DSB music) clean, Lost World's quiet stretches are its own attract
  (Supermodel agrees, R166 notes).
- **Decisions:** D-57 no area change may cost the CPU a cycle; D-58 no behaviour removed because the games in hand do
  not use it; D-54 no `sys/` edits, FPS counter kept, no per-Step cores.
- **Open:**
  - **Timing closure is the next priority** (ahead of speed and area): a census of `next/tree` at 110 and 120 MHz is
    running in `sm3-builds/tclose`. The sound DSP (about 340-450 failing endpoints) can take pipeline registers at no
    game cost; the rasteriser front's next family is `tq_full`.
  - A 130 MHz test build is fitting (`sm3-builds/f130`), to see what the CPU's speed does to Daytona 2's frame rate.
  - Bass Fishing hisses after a direct game change (not through the menu). A stray session of the old set is fixed in
    arcsnd (`sm3-builds/sound/bass`, md5 40d24879, not yet tested, not committed); the likely cause is the sound DSP's
    failing timing at 120 MHz.
  - The bridge's 93 ms watchdog reboots the sound board if a live server stalls that long: raise it to 1-2 s.
  - Scud Race's polygons broke under the first server's word writes; not reproduced on any bench (R162). The board test
    that would separate VROM damage at load from DDR3 starvation is in R162.
  - Daytona 2's 30 fps stretches are the CPU's loop just over a vblank (R160); the second SDRAM as the CPU's own memory
    is the strongest lever. The device is full: the CPU's MLAB files into M10K (about 380 ALM) are the only large area
    left, and need a speed proof.
  - Daytona 2's car shadow (R137) and Lost World's fog (R134) as before.

## Update (2026-11-08, later)

The study's R134-R137 and D-49 carry this. The tree is build `c7_s1`'s RTL (RBF be782d4a): 41,091 ALM (98%), 347
M10K, 88 DSP; setup −2.59 / −2.55 ns, HDMI met, hold least +0.084 ns.
Committed and pushed as 71e669c (2026-11-08). Timing closure is under way in `sm3-builds/tc` (CPU paths in
`tc/cpu`, everything else in `tc/r3d`; the census of all 3,267 failing endpoints in `tc/cen_100.txt`, `cen_n40.txt`).

- **Lost World's foliage (R134):** an L8 texel of 0xFF is transparent, as Supermodel. The green boxes are gone.
- **Texture decode follows Supermodel (D-49, R135):** formats 1-6 under contour, texture inversion, and the glass
  (texture-alpha kind) blended by the polygon's translucency. Daytona 2's windows are right on the board.
- **The polygon store (R136):** the old 1 MiB list regions dropped the newest records, which were the player's car
  in Daytona 2 and Scud Race. A pass's two lists now share an 8 MiB region, run lists 8,190 a bin above VROM, and an
  overflow counter on overlay row 2. About 3× the heaviest of 5,143 sampled attract frames; there is no hard bound.
- **Board (`c7_s1`):** Daytona 2 and Scud Race right; windows right.
- **Not taken:** `TAOP`, Supermodel's opaque pass for texture alpha (R137): closer pictures, but Scud Race's worst
  frame from 91% to 108%.
- **Open:**
  - Daytona 2's car shadow pokes out past the front-left fender; on the real cabinet it lies under the car.
    Supermodel is wrong too (R137). Being worked in `sm3-builds/shd`.
  - Lost World: leaves with too little fog in the T-rex scene (R134), board only.
  - Timing: setup −2.59 ns at 110 MHz. A release needs every corner closed.

## Update (2026-11-08)

The study's R128-R133 and D-48 carry this round. The tree is build `c3_s1`'s RTL (RBF 9919dc9a), apart from
comments renumbered to R121 / R124 / R133.

- **D-48:** no area change may cost a game any cycles, and none that could make one slower. Room for sound has to
  come from cycle-free changes.
- **What `c3_s1` adds to `vr3`:**
  - the rasteriser's overlapped front, the filter's duplicate arithmetic, one MPC106 register read and the dead SDRAM
    VROM reader removed (R131, with `PB` = 2 under D-48);
  - the CPU's TLB ways in M10K and the FP double crossing a page from a BAT block split, as 4.5.6.1.1 has it (R129);
  - Lost World: the serial status 0x00, the geometry hold fix and its MRA (R132);
  - Lost World's I-cache: the CPU board's DIP bank, per game, on the OSD's DIP Switches page (R133).
- **`c3_s1`'s fit:** 40,826 ALM (97%), 347 M10K, 87 DSP; setup −1.85 / −1.61 ns, HDMI −0.14 / −0.28 ns, hold least
  +0.059 ns.
- **Board (`c1_s1`, the same without R133; then `c3_s1`):**
  - VF3, Scud Race, Daytona 2: pictures clean, frame rates unchanged.
  - Bass Fishing: a solid 58.
  - Lost World: the intro draws its 3D and attract holds 58. SW1 On from the OSD takes the 3D away again, so the
    switch reaches the game.
- **Area left:** about 1,100 ALM free against 3,890-4,525 for sound and I/O. Cycle-free candidates not yet built:
  the two-pass sound-chip ALU (about −900), the system selectors (−200 to −400), the Step 1.x / 2.x RBF split (−724).
- **Not merged:** R130's geometry rank 1 (a standalone Fmax drop) and R129's iterative double front (under 0.1% of a
  vblank), both out under D-48. Their work is in `sm3-builds/ar_geo` and `ar_cpu`.
- **Open:**
  - Lost World: some foliage cards in attract show a green box where they should be cut out (one texture or
    polygon type; other foliage in the same frame is right). Being worked in `sm3-builds/lwtx`.
  - Bass Fishing's water shadows and underwater tint; Scud Race's luminous polygons; the lemans24 download and the
    missing parent sets.
- **Tests on the merged tree:** `lint_sys` the same nine warnings; `test_loader_sw` (new, 13 checks) PASS.

## Update (2026-11-07, later)

- **The page-crossing fix is merged (R124, D-39 amended).** The tree is `xp1_s2`'s RTL (RBF 8851ce80).
  - Scud Race no longer freezes.
  - Bass Fishing boots and runs its attract at 30-60 fps. Its open faults: the water shadows, and some underwater
    objects not tinted blue.
  - VF3 and Daytona 2 show no regression.
- **`du1` is merged (R126):** the data micro-TLB's LRU replacement, Daytona 2 work CPI −1.4%. The tree is `du1_s1`'s RTL
  (RBF 9385d044), and it works on the board.
- **Area (R125):** about 700 ALMs left to recover. Sound and I/O need an area pass first.
- **The VROM overlap is merged (R127).** The tree is `vr3_s1`'s RTL (RBF 0fa26a16) apart from comments renumbered
  R124 → R127. VROM sits in DDR3 in pair order (`VROM_LIN`), with up to four geometry requests in flight (`PIPE`).
  It also fixes Daytona 2's texture-port uploads, which read half their words from the wrong VROM block.
  - Scud Race's long view mostly holds 58, dipping to 30 for about a second.
  - Bass Fishing mostly holds 58.
  - VF3 shows no regression. Daytona 2's frame rate is unchanged (the rasteriser limits it), and no texture change
    is visible by eye.
  - `test_xmem` (12 runs) passes on the merged tree; `lint_sys` shows the same nine warnings as before.
- **Area:** the census (`sm3-builds/area127`, draft to become R128) is not merged. A deeper pass is next.
- **Still running:** Lost World (`sm3-builds/lw15`).

## Current state (2026-11-07)

The study's §15 R119–R123 and D-47 carry this round's findings. The tree is build `r7j1`'s RTL (RBF 6c89cad1),
byte for byte, apart from the `M3_RELEASE` line that `Model3.qsf` keeps commented out for test builds.

- **What `r7j1` is:**
  - `r7f1`'s CPU;
  - Step 1.5 for Scud Race (R119);
  - the fetch-side LR/CTR look-ahead and a 4-entry instruction micro-TLB (R121);
  - a 32 KB I-cache, `ISB` on in `Model3.sv` (D-47);
  - the scan-out buffer fix (R123).
- **`r7j1`'s fit:** 110 MHz, release, setup −2.72 / −2.77 ns, hold least +0.100 ns, 41,161 ALM, 336 M10K.
- **Board, `r7j1`:**
  - VF3's tearing is gone.
  - Scud Race and Daytona 2 run at their earlier frame rates.
  - Every game's 3D is one frame sooner than before (R123).
- **Board, `r7i1`:** Daytona 2 holds 58 through one attract scene and 29 elsewhere. VF3 is about as before.
- **Scud Race:** attract runs at 57-58 with slow long views. It freezes at Supermodel frame 10,730 on an alignment
  exception: a page-crossing misaligned `lwzx` at 0x2DF34, EA FF292FFE (R122). D-39 traps that case and the 603e
  evidently does not.
- **Sega Bass Fishing:** its crash at frame 797 matches the same page-crossing loads (R122). Not proven on the board.
- **Lost World (`lostwsga`):** bring-up in progress in `sm3-builds/lw15`.
- **Data side (R120):** FSH and SLD are not kept. There are no CPU-side data levers above 0.5%.

### Next

1. The page-crossing misaligned split in the CPU (`sm3-builds/xpage`, build `xp1`). Then the board on Scud Race
   past three minutes and on Bass Fishing, and an R-entry amending D-39.
2. Lost World's report and board test.
3. Speed: the Real3D's VROM requests overlapped in `m3_xmem`, or a VROM cache (R100, R119). That is where Scud
   Race's long views and Daytona 2's geometry wait.
4. Step 1.5 luminous polygons (R119).

## State on 2026-11-06, evening

The study's §15 R105–R118 and D-44 to D-46 carry every finding; this is the summary. The tree is build `r7f1`'s RTL
(RBF 5c456258): byte for byte, except the `M3_RELEASE` line `Model3.qsf` keeps commented out for test builds.

- **Board, `r7f1` (110 MHz, release, setup −2.11 ns, hold positive at every corner):** VF3 correct, with more
  moments at 58 fps mid-scene than any build before. Not yet seen on Daytona 2.
- **Board, `r7c2`:** the FPS counter reads Daytona 2 at a steady 28-29 (a frame every second vblank of 57.52 Hz)
  and VF3 mostly 29, with some scenes at 58. Daytona 2 "running really well".
- **Clock: 110 MHz (D-44).** It does not close: −1.8 to −2.1 ns at the slow corners, TNS −450 to −930 ns. Test builds
  run on the board; a release needs a whole-chip timing pass.
- **Area (release): 39,758 ALM (95%), 324 of 553 M10K.**
- **New in the tree since `r7b2`:**
  - R115: FP result bypass, FP load write-back, targeted micro-TLB emptying, no extra FP wait.
  - R117: integer load-use 2, from the predicted way's word in the D-cache's lookup cycle.
  - R118: FP early forward (dependent single op at 5 cycles, not 6) and relaxed WAW.
  - The FPS counter (`rtl/dbg/m3_fps.sv`, OSD "FPS counter", off by default).
  - On the system bench since R107's baseline, VF3's busy cycles a vblank are down about 12%. R117 + R118 alone:
    VF3 busy / work CPI −5.7% / −4.4%, Daytona 2 −2.2% / −1.7%.
- **Wrong turns:**
  - `r7c1`'s FBYP paths looked like the slack's cause; `r7c2` showed placement moves them, and `r7d1` (FBYP off) was
    slower on the board.
  - My first combined system bench crashed: a cleaned-away `ckpt/` folder, not the tools.
  - A menu command once queued behind a core load and would have quit VF3; checking `/tmp/CORENAME` first now.

### Next
- Fetch side (`sm3-builds/fe119`) and data side (`sm3-builds/st119`) speed work, both running. The data side
  first fixes `r7f1`'s new worst family (R117's early word into R118's early forward, −2.11 ns).
- Step 1.5 / Scud Race bring-up (D-46, `sm3-builds/s15`), running.
- Count Daytona 2's third 53C810 wait (2B64-2B7C) in R104's windows (R117).
- Review later: occasional horizontal tearing across VF3's stage and fighters on `r7f1` (some scenes only; may not
  be new). Suspects and next steps in the study under R118 ("Board, open").
- A whole-chip timing pass at 110 MHz for a release build.
- Deferred: the iterative double FMA (about 1,350–1,750 ALM); room for sound (about 4,500 ALM, D-45) and I/O.

## State on 2026-11-06 (r7b2)

The study's §15 R105–R115 and D-44 carry every finding; this is the summary. The tree is build `r7b2`'s RTL
(RBF 66e258c3), with the clock at 110 MHz in `rtl/pll/pll_0002.v` and `Model3.sv`. `r7b2` was a release fit: its
build script turns on the `M3_RELEASE` line that `Model3.qsf` keeps commented out for test builds.

- **Board, `r7b2` (110 MHz, release, setup −1.83 ns, hold positive at every corner):** VF3 runs at 60 fps in some
  scenes and 30 in others. It is the first build with any scene at 60, but VF3 is not at 60 throughout. Daytona 2
  runs at 30 fps or over the whole time. Judged by eye; no frame count.
- **Board, `r7a1` (R111):** Daytona 2 and VF3 both look right. The skid marks, shadows and smoke are correct (R106's
  texture-ring and three-bit alpha fixes).
- **Clock: 110 MHz (D-44, superseding D-43's 120).** R113 priced 120 MHz for the CPU at 3-4% more instructions a
  second at best, and possibly fewer, so the speed now has to come from cycles at 110.
- **Area (release): 38,870 ALM, 324 M10K.**
- **In the tree:**
  - R107's SDRAM options (BXOR, L16, LW1, PAIR, PW).
  - R108's CPU timing restructurings, cycle-identical.
  - R109's Real3D pipelining, pixel-identical.
  - R110's area changes.
  - R111's SDRAM-port line buffers in MLABs.
  - R112's six memory options (`BUS_FAST`, `BUS_R3P`, `SDR_FREQ`, `SDR_FWD`, `SDR_FDSP`, `SDR_PW_DLY` 8). On the
    bench they take busy cycles a frame down 6.3% on VF3 and 12.5% on Daytona 2.
  - R114's ordering fix: with R3P, every access to a target other than the SDRAM waits for the posted host-port
    writes, as on the MPC105 (manual 8.1.2.2). It costs 0.2% of VF3's busy CPI.
- **Wrong turns (recorded in the study):**
  - R3P as R112 built it let palette, PCI config, I/O, IRQ, 53C810 and tilegen accesses overtake up to 7 posted
    words. The bus bench's new order check reproduced it, and R114 fixed it.
  - `r7b1` was launched before that check and was stopped in the fitter.
- **Not merged: R115's four CPU cycle changes:**
  - What they are: the FP result bypass, FP load write-back, the targeted TLB flush and dropping the extra FP wait.
  - Gain: busy CPI −3.1% on VF3 and −1.9% on Daytona 2; work CPI −3.8% and −5.2%.
  - Cost: +366 ALM, no M10K, CPU spike within seed noise.
  - Location: they live in `sm3-builds/cpi112`, measured on the R107-era CPU tree.
- **Poll loops:** VF3 spends 17.1% of its busy cycles in a byte-poll loop at 61DC4–61DD0, outside R104's wait
  windows; Daytona 2 spends 7.6% at 52A0–52C4. With VF3's loop counted as waiting, a frame every vblank needs a
  9–18% cycle cut, not 25%.

### Next
- Make the system bench's checkpoints load into the R108+ CPU (PDW 75→76, new registers). Until then the system
  bench measures the R107-era CPU, not the one that is built.
- Merge R115's four changes, bench on the merged tree, then a 110 MHz test fit.
- Trace what the two poll loops wait for; if it is an interrupt or a DMA, add them to the bench's wait list.
- Load-use 3→2 through the D-cache answering a cycle earlier (R56 cost 6.9 MHz done in the core), and the earlier
  redirect.
- Deferred: the iterative double FMA (about 1,350–1,750 ALM); the five-seed SDRAM spike sweep; frame-busy counts
  nothing on Daytona 2.
- Room for sound (about 4,500 ALM) and I/O (about 1,000).
- Review later: occasional horizontal tearing across VF3's stage and fighters on `r7f1` (some scenes only; may not be new). Suspects and next steps in the study under R118 ("Board, open").
