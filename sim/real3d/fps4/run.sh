#!/bin/bash
# run.sh OBJ TAG [extra bench args]: both synthetic sets, board options, per-frame cycles
G=${G:-$(pwd)/fps4work}   # work dir: snow/ and race/ from gen_scene.py, the obj dirs, res/
O=$1; T=$2; shift 2
mkdir -p $G/res
for s in snow race; do
  R3D_RESEED=1 R3D_FRAME_LOG=1 $G/$O/Vr3d_geo --dumps $G/$s --vrom $G/$s/vrom.bin --setup sm --cull --rows sm --step 20 --lod --setup-out "$@" > $G/res/$T.$s.txt 2>&1
  echo "$T $s exit $?"
done
