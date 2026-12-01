# Branch test-sega-model3-140mhz

Author's main da09261, release build (M3_RELEASE), author's fitter settings, Quartus 17.0, single SDRAM,
plus a UART report every 100 ms (M3_MS2_BOOTDIAG, 115200 8N1): 8 lines `B0`..`B7`, format D4.
Read it over SSH: `ssh root@MISTER 'stty -F /dev/ttyS1 115200 raw -echo && cat /dev/ttyS1' | tee log.txt`.
Decode with `python3 tools/ms2_140_decode.py --uart log.txt`.

| Word | Content |
| --- | --- |
| B0 | 1400 + boot gates byte + loader byte |
| B1 | SDRAM capture calibration |
| B2 | bytes loaded; after a fatal exception, its DAR |
| B3 | last retired PC |
| B4 | instructions retired (cumulative) |
| B5 | frames ended (16-bit, wraps) and sample number |
| B6 | fatal exception: vector/0x100 (0 = none), DSISR bits 0-7, SRR1 bits 0-15 |
| B7 | fatal exception SRR0 (D4D4D4D4 = none yet) |

The block is rgm's 6-word logger (f2e78fc, which fits) plus the frame counter and the capture.
Format D3 (14 words with SDRAM/DDRAM counters) and the first capture version (16 words) did not fit
(4192-4212 LABs of 4191, seeds 1-4, with or without M3_INP_LEAN).

## Why the fatal exception capture

MultiSystem 2 log 2026-12-01 18:04: at the freeze the CPU is still running, but inside Daytona 2's
boot ROM fatal handler (FFF03340: saves r0-r31, FPRs and SPRs at RAM 0x780000, then loops at
FFF0360C-FFF03634 blinking the LED code = vector number). Every boot ROM vector FFF00200..FFF01400
is `bl FFF03340`, so the game took an exception with MSR[IP]=1. The core latches the first such entry
after game code ran (the boot ROM's own self-test exceptions come before any game code), and the
DSISR/DAR the handler reads with mfspr.

Vectors: 3 DSI, 4 ISI, 6 alignment, 7 program, 0x10-0x12 TLB misses. Same vector and SRR0 at every
freeze = a specific fault; different ones each time = CPU timing margin.
