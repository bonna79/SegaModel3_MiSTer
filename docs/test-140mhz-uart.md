# Branch test-sega-model3-140mhz

Author's main da09261, release build (M3_RELEASE), author's fitter settings, Quartus 17.0, single SDRAM,
plus a UART report every 100 ms (M3_MS2_BOOTDIAG, 115200 8N1): 16 lines `B0`..`BF`, format D3.
Area: no analog-gun / fishing input profiles (M3_NO_GUNFISH) and M3_INP_LEAN; each word is read live
just before it is sent (no snapshot registers). Daytona 2 / Scud Race inputs are unchanged.
Decode a captured log with `python3 tools/ms2_140_decode.py --uart log.txt`.

What to look at when the game freezes:
- `insn/100ms` 0 and `last_pc` fixed: the CPU stopped (stuck on a bus access).
- `insn/100ms` high and `last_pc` in a small range: the CPU waits in a loop (give the PC: which wait).
- `ddr_out` (DDRAM read beats asked minus returned) stuck above 0 while nothing moves: a DDR3 read was lost.
- frames start/end 0 while the CPU runs: the Real3D stopped.

Checks done on the UART block: Verilator lint (no new warnings against da09261) and a bench
(scratch) that decodes the serial line and checks every word against a shadow model (counters within
the report's window, asked-minus-returned beats equal to the memory model's outstanding beats at one
clock, the fatal capture ignoring the boot ROM's self-test entry, a second entry and a second mfdar);
planted faults (no in_game guard, no hold of the word while sent) fail it.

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

## Format D5 (current): D4 + Real3D DMA / interrupt state

What Daytona 2 does at the MS2 freezes (game code = CROM 0x600000 copied to RAM 0):
- 0x2B64: waits for the Real3D DMA's busy bit (C200000C bit 7) with a ~1 s timebase timeout; on timeout
  `trap` at 0x2B9C -> program exception -> boot ROM fatal handler (the 2026-12-01 morning freeze).
- 0x19BC (external interrupt, vector 0x500) calls 0x2BA4: the DMA interrupt (C200000C bit 0, acknowledged
  through C200000D, `trap` at 0x2D3C on timeout) sets the DMA-done flag 0x700100 that the main code polls at
  0x52A4. Evening freeze: 95% of samples in this handler (an interrupt that does not go away).

D5 adds B8 (interrupt state/enable and live DMA, host-port, DDRAM bits) and B9 (host-port words taken,
DDRAM write beats). Decoder: `python3 tools/ms2_140_decode_d5.py --uart log.txt`.
