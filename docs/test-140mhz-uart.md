# Branch test-sega-model3-140mhz

Author's main da09261, release build (M3_RELEASE), author's fitter settings, Quartus 17.0, single SDRAM,
plus a UART report every 100 ms (M3_MS2_BOOTDIAG, 115200 8N1): 14 lines `B0`..`BD`, format D3.
Decode a captured log with `python3 tools/ms2_140_decode.py --uart log.txt`.

What to look at when the game freezes:
- `insn/100ms` 0 and `last_pc` fixed: the CPU stopped (stuck on a bus access).
- `insn/100ms` high and `last_pc` in a small range: the CPU waits in a loop (give the PC: which wait).
- `ddr_out` (DDRAM read beats asked minus returned) stuck above 0 while nothing moves: a DDR3 read was lost.
- frames start/end 0 while the CPU runs: the Real3D stopped.

Checks done on the UART block: Verilator lint (no new warnings against da09261) and a bench
(scratch) that decodes the serial line and checks every word against a shadow model, including
asked-minus-returned beats equal to the memory model's outstanding beats; a planted fault fails it.
