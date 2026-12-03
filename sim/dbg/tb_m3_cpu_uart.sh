#!/bin/sh
# tb_m3_cpu_uart.sh <rtl dir> <out dir>
R=$1; O=$2; mkdir -p $O
verilator --cc --exe --build -O2 -Wno-fatal -Wno-WIDTH --Mdir $O --top-module m3_cpu_uart \
  -GREPORT_CYCLES=20000 -GDIVISOR=4 $R/dbg/m3_cpu_uart.sv $R/dbg/m3_uart_tx.sv $(dirname $0)/tb_m3_cpu_uart.cpp -o tb >$O/build.log 2>&1 || { tail -30 $O/build.log; exit 1; }
