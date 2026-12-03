#!/bin/sh
# GX: extra verilator options, e.g. GX=-GLRU8=1 (then run with LRU8=1 in the environment)
# tb_m3_cpu_uart.sh <rtl dir> <out dir>: build the format DC bench; run <out>/tb <seed> <game 0|1|2>
R=$(realpath $1); mkdir -p $2; O=$(realpath $2); B=$(realpath $(dirname $0))
verilator --cc --exe --build -O2 -Wno-fatal -Wno-WIDTH --Mdir $O --top-module m3_cpu_uart \
  -GREPORT_CYCLES=20000 -GDIVISOR=4 $GX $R/dbg/m3_cpu_uart.sv $R/dbg/m3_uart_tx.sv $B/tb_m3_cpu_uart.cpp -o tb >$O/build.log 2>&1 \
  || { tail -30 $O/build.log; exit 1; }
