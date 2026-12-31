#!/bin/bash
# build.sh TREE OBJDIR [extra verilator args...]  -- the board's r3d_geo (SETUP_OUT, LOD_WORD) in tb_r3d_geo
set -e
T=$1; O=$2; shift 2
VL=${VERILATOR:-verilator}   # Verilator 5.052 was used (5.020 also builds this bench)
R=$T/rtl/real3d
RTL="$R/r3d_ram.sv $R/r3d_fp_mul.sv $R/r3d_fp_add.sv $R/r3d_fp_div.sv $R/r3d_recip.sv $R/r3d_fsqrt.sv $R/r3d_setup_cr.sv $R/r3d_ucode_pkg.sv $R/r3d_ucode.sv $R/r3d_vpu.sv $R/r3d_walker.sv $R/r3d_mstream.sv $R/r3d_geo.sv $R/r3d_ucode_su.sv"
# r3d_face.sv is instantiated by r3d_geo (SM_CULL)
RTL="$RTL $R/r3d_face.sv"

mkdir -p $O
$VL --cc --exe --build -j 2 -O3 -Wno-fatal -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME -Wno-WIDTHTRUNC --top-module r3d_geo \
  -GSETUP_OUT=1 -GLOD_WORD=1 "$@" \
  -CFLAGS "-O2 -std=c++17 -ffp-contract=off -I$T/sim/real3d -DFACE_MON -DGEO_SETUP_OUT" -LDFLAGS "-lz" --Mdir $O \
  $RTL $T/sim/real3d/tb_r3d_geo.cpp $T/sim/real3d/r3d_geo.cpp $T/sim/real3d/r3d_rast.cpp $T/sim/real3d/r3d_rast_rtl.cpp > $O/build.log 2>&1
echo built $O
