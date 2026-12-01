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

## Fatal exception capture (BE, BF, B2)

Found on the MultiSystem 2 (log 2026-12-01 18:04): at the freeze the CPU is still running, but
inside Daytona 2's boot ROM fatal handler (FFF03340: saves r0-r31, FPRs and SPRs at RAM 0x780000,
then loops at FFF0360C-FFF03634 blinking the LED code = vector number). Every boot ROM vector
FFF00200..FFF01400 is `bl FFF03340`, so the game took an exception with MSR[IP]=1.
The UART now latches the first such entry after game code ran:

- BE = vector/0x100 (3 = DSI, 4 = ISI, 7 = program, 6 = alignment, 0x10-0x12 = TLB misses...)
  | DSISR bits 0-7 | SRR1 bits 0-15 (0 = nothing caught yet)
- BF = SRR0 (faulting instruction, or the next one for some vectors)
- B2 = DAR once the handler has read it (otherwise the loaded byte count)

`python3 tools/ms2_140_decode.py --uart log.txt` prints a "FATAL EXCEPTION" line at the end.
