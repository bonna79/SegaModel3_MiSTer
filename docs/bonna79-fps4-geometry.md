# bonna79 fps4: geometry (r3d_geo / r3d_vpu) cycle cuts

Branch on alphanu1 main 6ea02e3 (close120-k20a). Only the geometry changes are here: the clock lines, M3_RELEASE and
the other qsf settings are yours, unchanged. Four items, each behind its own macro (an r3d_geo parameter, default 0).
The four qsf lines are added commented out, next to M3_R3LATE / M3_R3EMPTY.

| item | macro | what it does |
|---|---|---|
| A | `M3_R3OVL` (ENG_OVL) | a kernel of another machine can start in the drain of the current kernel |
| C | `M3_R3FTT` (FT_TAIL) | facing-matrix copy (M_FT*) runs during MODEL's drain |
| D | `M3_R3MDL` (MDL_SHORT) | new microcode kernel MODELS (78 clocks for MODEL's 124) |
| E | `M3_R3CUT` (CULLT_SHORT) | new microcode kernel CULLTS (32 clocks for CULLT's 46) |

A and C are exact for every input. D and E are exact for finite inputs only: with an infinity or NaN in a matrix or
plane input the result differs (details below). gen_ucode.py on this tree rebuilds the ROM / pkg / header files.

## Board results (our MultiSystem 2, HDMI, single SDRAM)

Core: 6ea02e3 with our 135 MHz clock lines, M3_RELEASE, M3_R3LATE + M3_R3EMPTY and all four macros on; seed 4, setup
-3.22 / -3.20 ns (slow 100C / slow -40C), holds and HDMI positive. Our board build branch (with the 135 MHz lines):
claude/k20a-le-geo4.
- Sega Rally 2: the snow section with the spectators 56-58 fps (rq33 + LATE + EMPTY: 44; without LATE / EMPTY: 29-44).
- Daytona USA 2: clean laps, curves with cars included, 57-58 (rq33 + LATE + EMPTY: down to 44). The dips in collisions,
  grass and rear-wheel slides (29-44) are CPU-bound and unchanged.
FPS read from the on-screen counter (release build, no log).

## Bench re-check on 6ea02e3

The benches below were first run on rq33 (3b5c150) and run again on 6ea02e3 with the same results: all macros 0 gives
output byte-identical to the unmodified tree; all four on -9.29% snow / -8.86% race; A+C -4.35% / -5.76%; 8/8 frames
match the model on every triangle field in every run. System lint (Verilator, qsf macros + LATE / EMPTY + the four):
0 errors.

## Bench results (first run, on rq33; "base" is the unmodified tree)

Board configuration: SETUP_OUT=1, LOD_WORD=1, --setup sm --cull --rows sm --step 20 --lod --setup-out; with M3_R3EMPTY=1 and --empty unless marked "no EMPTY".

The frames are **synthetic**. No Supermodel dumps of Sega Rally 2 or Daytona 2 exist in the tree, so `sim/real3d/fps4/gen_scene.py` builds Step-2 node/list/model scenes in VROM:
- snow: about 330 spectators, banners, snow bits;
- race: cars, roads, trees.

There are 8 frames per set. Cycles are summed over the 8 frames. "vblank" means the frame's cycles divided by 135 MHz / 57.52 Hz (2.347 M).

| build | snow sum | Δ | race sum | Δ | snow mean / max (vblank) | model match |
|---|---|---|---|---|---|---|
| base (unmodified rq33 rtl+sim) | 22,214,078 | – | 10,841,700 | – | 1.183 / 1.259 | 8/8 + 8/8 |
| all new macros 0 | 22,214,078 | 0 | 10,841,700 | 0 | same | output files byte-identical to base |
| A | 21,469,399 | −3.35% | 10,281,718 | −5.17% | 1.143 / 1.216 | 8/8 + 8/8 |
| C | 21,990,288 | −1.01% | 10,774,216 | −0.62% | 1.171 / 1.246 | 8/8 + 8/8 |
| D | 21,455,691 | −3.41% | 10,607,150 | −2.16% | 1.143 / 1.216 | 8/8 + 8/8 |
| E | 21,858,738 | −1.60% | 10,735,378 | −0.98% | 1.164 / 1.239 | 8/8 + 8/8 |
| A+C+D+E | 20,150,659 | **−9.29%** | 9,881,509 | **−8.86%** | 1.073 / 1.142 | 8/8 + 8/8 |
| no EMPTY: base | 25,191,283 | – | 12,146,009 | – | 1.342 / 1.430 | 8/8 + 8/8 |
| no EMPTY: macros 0 | 25,191,283 | 0 | 12,146,009 | 0 | – | byte-identical to base |
| no EMPTY: A+C+D+E | 22,950,356 | −8.90% | 11,118,500 | −8.46% | 1.222 / 1.302 | 8/8 + 8/8 |

How to read the table:
- "8/8" means 8 frames out of 8 match the C model on every triangle field. The counts are 52,851 (snow) and 52,812 (race) set-up records with EMPTY, and 180,052 and 120,859 without EMPTY.
- All builds were made on the final tree.
- The base snow max of 1.26 vblank matches the board's report of about 1.25 vblank and 44 fps in the snow corners. The synthetic snow set therefore seems to be in the right range, but that is an estimate, not a measurement on the game's real frames.

**Timing/hostile profiles.** These are three of the Makefile's R3D_TPROFILES (seeds 1, 2, 6), both sets, with EMPTY:

| profile | macros 0 snow | macros 0 race | A+C+D+E snow | A+C+D+E race |
|---|---|---|---|---|
| h1 (seed 1) | 8/8 | 8/8 | 8/8, −0.26% | 8/8, −0.33% |
| h2 (seed 2) | 8/8 | 8/8 | 8/8, −0.17% | 8/8, −0.23% |
| h3 (seed 6) | 8/8 | 8/8 | 8/8, −7.32% | 8/8, −2.13% |

No assertion fired in any run. h1 and h2 are bound by memory latency, so the engine saves little there.

**r3d_rast replay.** The record stream the geometry emits (the input of the set-up output and of the rasteriser) matches the model's field by field in every run above. The rasteriser RTL and its inputs are unchanged, so replay is unchanged by construction. tb_r3d_geo's --empty pass also runs the model rasteriser on the dropped triangles: 0 pixels in every run.

**MODELS exactness** (tb_r3d_models: r3d_vpu with the set-up ROM, MODELS against MODEL on random structured stack/coordinate/projection matrices):
- 2^±60 exponents: 200,000 cases and 9.6 M words. 0 words differ when every result is finite. There are 18,990 cases with a non-finite result, also 0 different. A rerun on the final ROM gave 100,000 cases and 0 different.
- `--wide` (full exponent range): 100,000 cases, 0 different among finite results. In the 40,499 cases with an infinity or NaN, 94,883 words differ.

**System lint** (Verilator 5.020 lint of m3_system, qsf macros plus M3_R3LATE and M3_R3EMPTY):

| tree | messages | errors |
|---|---|---|
| clean rq33 | 777 | 0 |
| patched, new macros 0 | 785 | 0 |
| patched, all four on | 777 | 0 |

The 8 extra warnings with the macros off are all UNUSEDSIGNAL on the overlap/drain signals that are constant when off: lt_m, lt_p, lt_s, ov_tag, run_tag, vk_ovb, vk_run, tl_n. The normalised message list with all four macros on is identical to the clean tree's.

## Items

**A, OVL (drain overlap).** r3d_vpu:
- `OVL && start` restarts the sequencer while the previous kernel drains (u_e tail, at most 14 clocks to its end);
- a 5-bit count `oc` tracks the drained kernel's last write, giving `ovb` (busy);
- `ovok` is registered: in the tail, wcnt ≤ 14, no start this cycle.

r3d_geo:
- tags the running and overlapped kernel's owner;
- gives each machine its own busy signal (vb_m, vb_p, vb_s);
- a second grant block can grant another machine during an overlap-OK tail, only for "light" next kernels (lt_m, lt_p, lt_s are registered flags);
- the owner releases early in M_KW (CHE, MBD, CHD returns), P_PJ2 and K_RUN;
- the polygon/set-up write context (ew_*) is held while the drained kernel still writes.

Verilator asserts catch: a start outside the tail, a same-machine overlap, and a second pending drain.

Cost and timing:
- ALM ESTIMATE 40–70: tags, oc, the ew_* registers about 20 bits, the grant mux, the flags.
- Timing: every new term is registered. The grant next-state gets one more AND/OR level, from registered inputs only. The vpu start mux gets one more case. These are not on the CPU-side paths that fail.

**C, FTT (facing copy in MODEL's drain).** MODEL writes TR (the model matrix) for the last time at clock 62 of 124, and its drain reads nothing. With SM_CULL, main can therefore read TR through the ext port during the drain. The vpu gives the port priority over the drain (`drn_q` registered, `ra_k` select).
- ALM ESTIMATE 3–8.
- Timing: one registered select input added in front of the RF read address.

**D, MDL (MODELS, microcode).** MODEL's two products, the TR stack×coordinate product and the TR×projection product, without the structurally zero terms. Those zeros come from Supermodel's frustum projection, PR, and from the coordinate matrix.
- MODELS: 40 ops, 78 clocks (MODEL: 124).
- An explicit `x·1 + (+0)` op on lanes 0 and 1 keeps MODEL's +0 when an add flushes to a signed zero. The first 63-clock version without it failed 1 case in 200,000.
- It is exact for every finite input. With an infinity or NaN in a matrix, MODEL's 0×inf products give NaN where MODELS does not. **So it is not bit-identical for non-finite matrices.** I don't know whether games ever load such matrices. The model (and Supermodel) would then give NaN vertices, which the set-up already drops as "not finite".
- Placement: only the set-up output ROM, at 883. The first 883 words are unchanged, and the default ROM r3d_ucode.sv is byte-identical.
- ALM ESTIMATE 0–2 (one entry mux; 54 ROM words in the existing M10K, depth 1024).

**E, CUT (CULLTS, microcode, new in this phase).**
- M_VPK packs the plane terms so that PB is +0 in lanes 1 and 3, and PC is +0 in lanes 0 and 2.
- CULLT: `t = ((A u0) + B u1) + C u2`, a 3-deep chain, 46 clocks.
- CULLTS: `A u0` into CX, then B on lanes 0 and 2 and C on lanes 1 and 3, both from CX. That is 2 deep, 32 clocks.
- For finite u, t differs only in the sign of a zero. M_CU3's verdict `rlt` (`!b[31] && !nan && r < b`) is false for both +0 and −0, so the cull verdict is the same.
- CX is free there: it is CULLU's scratch, and is written before it is read in the clip kernel.
- Caveat: same as D, for non-finite u.
- ALM ESTIMATE 0–1. 6 ROM words at 937 in the set-up ROM.

## Where the cycles still go (MEASURED, R3D_PROF, snow)

| | engine idle | main in M_KW (waiting on its kernels) | main in M_OWN |
|---|---|---|---|
| base | 21% | about 60% | 12% |
| A+C+D | 20.9% | 59.4% | 10.1% |

The main machine's per-node chain is latency-bound: MM 64, CULLU 61, CULLT 46, MODEL 124, M_FT 21, TL3 126 clocks. With about 330 spectator nodes per snow frame, node work is what A, D and E cut.

Checked in docs/model3-step10-design-study.md and HANDOFF.md:
- R65: back-face tests in model space are inexact, so no backface before T&L.
- R185 rank 2 is the drain overlap, which is item A here (−4% estimated there; measured −3.4% and −5.2%).
- R185 rank 5 (a second issue context) is the only lever of the needed size, and is far over 150 ALM.

## Not built (ESTIMATES)

- Same-machine chained start 2 clocks before end: about 0.8%.
- Pipelined or faster M_FT: about 0.8%.
- TR write snoop into the facing unit: about 1.1%, 40–80 ALM.
- Translation-node MM cannot be shortened (row 3 is a real 4-deep chain).

## Bottom line

All four items together: −9.3% snow and −8.9% race. The worst synthetic snow frame goes from 1.26 to 1.14 vblank at 135 MHz.

That is still above one vblank on the synthetic set. (This was written before the board test; on the board, with LATE + EMPTY, the snow section now holds 56-58 fps, see above.) On its own the bench suggested this is **not** enough to hold 57/58 fps in the snow corners. ESTIMATE: it would move the 44 fps up a few fps (the frame-rate effect is not measured). Roughly another −12% would be needed, which means a second issue context or culling more spectator nodes earlier.

Total ALM ESTIMATE: about 45–80. Only A has real logic.


## Commands

The bench scripts are in sim/real3d/fps4 (they use `$G`, default ./fps4work, and `$VERILATOR`):

```
G=$PWD/fps4work; T=<this tree>
python3 sim/real3d/fps4/gen_scene.py $G/snow snow 8 1 ; python3 sim/real3d/fps4/gen_scene.py $G/race race 8 2
sim/real3d/fps4/build.sh $T $G/obj_base +define+M3_R3EMPTY=1
sim/real3d/fps4/build.sh $T $G/obj_all  +define+M3_R3EMPTY=1 +define+M3_R3OVL=1 +define+M3_R3FTT=1 +define+M3_R3MDL=1 +define+M3_R3CUT=1
sim/real3d/fps4/run.sh obj_base base --empty ; sim/real3d/fps4/run.sh obj_all all --empty
sim/real3d/fps4/sum.sh base base all        # summed cycles, delta, model match
verilator --cc --exe --build --top-module r3d_vpu -GSU_ROM=1 -GBC_M10K=1 -GSETUP_3R=1 -GFP_DSPAL=1 \
  r3d_ucode_pkg r3d_ram r3d_fp_mul r3d_fp_add r3d_recip r3d_ucode r3d_ucode_su r3d_vpu .sv + sim/real3d/tb_r3d_models.cpp
obj/Vr3d_vpu 200000 [--wide]                 # MODELS against MODEL
```

build.sh passes `-GSETUP_OUT=1 -GLOD_WORD=1 -DFACE_MON -DGEO_SETUP_OUT`; run.sh sets `R3D_RESEED=1 R3D_FRAME_LOG=1`.
rom.py prints each set-up kernel's entry, length and tail from r3d_ucode_su.sv and r3d_ucode_pkg.sv.
