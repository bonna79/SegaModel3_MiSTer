// SPDX-License-Identifier: GPL-3.0-or-later
//
// Sega Model 3 core for MiSTer FPGA
// Copyright (C) 2026 alphanu1
//
// This program is free software: you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation, either version 3 of the License, or (at your option)
// any later version. See LICENSE for the full text.
//
// ---------------------------------------------------------------------------
//
// PowerPC 603e core: integer pipeline, MMU and FPU. Design target: study D-15.
//
//   F   fetch: one request outstanding, two-entry queue
//   ID  decode, crack, register read addresses, load-use hazard
//   EX  ALU / branch / multiply-divide / address; all special registers are
//       computed here from forwarded values; the data request goes out
//   MEM special registers commit as the instruction leaves MEM
//   WB  a load's or store's answer; GPR and FPR writes as WB is left
//
// Forwarding goes into the operand registers as a uop enters EX: EX's own
// result for a producer one step ahead, else the MEM producer's result (not a
// load's: its data comes in WB), else the WB producer's (a load's data as it
// arrives), else the register file read in ID. EX starts from registers
// alone. A load's consumer enters EX three cycles after the load did: two
// bubbles when it is next in line, one when one instruction separates them.
//
// Branches are predicted at fetch (static, the 603e's rule) and resolved in EX,
// which redirects only on a mispredict. sc, rfi, mtmsr and illegal
// instructions redirect from EX and commit their special-register writes at
// MEM exit; a fired trap commits and redirects from WB. Every redirect is
// registered before it reaches fetch.
//
// Address translation (603e manual chapter 5) costs no cycle when the address
// hits a BAT or a micro-TLB of recent page translations: fetch translates its
// address as it goes out, EX translates the load or store address beside the
// adder. A page translation that misses the micro-TLB is made from the TLB
// from a registered address (fetch: two cycles; data: in MEM, two cycles,
// then the instruction is refetched). The page offset, EA[20-31], never passes
// through translation, so a cache indexed by it (4 KiB per way) can start its
// read from the untranslated bits and compare a physical tag that is already
// registered. See "MMU", "Instruction translation" and "data translation".
//
// Exceptions and interrupts are precise. Fetch faults, interrupts and sc /
// illegal are taken in EX; data translation faults and the refetch after an
// MMU write redirect from MEM. Asynchronous interrupts (external,
// decrementer) replace the first uop of an instruction in EX: the boundary is
// before that instruction.
//
// Floating point (ppc_fpu*.sv; see "Floating point" below): FPRs in MLAB read
// in ID, the multiply-add pipeline (with its fast single-precision port) and
// the divider issued from EX, the small
// unit's results and FP loads written in WB, a scoreboard of pending FPR
// writes, and the FPSCR updated in program order.
//
// Cache operations (603e 3.7): dcbt, dcbtst, dcbst, dcbf, dcbz and dcbi are
// data requests with d_op, translated as loads or stores (table 7-31); a
// touch that would fault is a no-op (3.7.2); dcbz to a W or I page takes the
// alignment exception (3.7.4); dcbi in user mode is a privileged program
// exception (3.7.1); icbi goes to the I-cache from MEM untranslated (3.7.8);
// sync waits in EX until nothing is outstanding and d_idle. HID0's cache
// bits are flip-flops here and go to the caches (rtl/cpu/ppc_cpu.sv).
//
// Misaligned accesses (603e 2.2.3, 4.5.6; see "memory access" below): an
// integer halfword or word that crosses a word boundary is split in EX into
// two word accesses, the first made while EX holds a cycle; one inside its
// word is a single access on its lanes. The alignment exception (0x600) is
// taken for lmw, stmw, lwarx, stwcx. and FP accesses not word-aligned, and for
// an FP double crossing a page with MSR[DR] = 1 and no DBAT hit (R129). An
// integer access crossing a page is split like any other (603e 4.5.3: "The
// 603e supports the crossing of page boundaries"); with MSR[DR] = 1 its second
// word is translated on its own page (study R124, xpage, amending D-39).
//
// Not yet here: privilege checks other than dcbi's (MSR[PR] selects keys and
// BAT valid bits), MSR[LE].
//
// Memory ports. Addresses are physical.
//   Fetch: a request is accepted on the edge where i_req is high; i_valid
//   comes one or more cycles later. One request outstanding.
//   Data, pipelined: d_req may be high in any cycle where d_rdy is high, and
//   the request is taken on that edge; with d_rdy low the core holds the
//   access in EX. d_rdy must come from a register on the memory side (it
//   feeds EX's hold). Every request is answered by one d_valid pulse, in
//   request order, at most one a cycle, no earlier than the cycle after the
//   request; a load's word is on d_rdata with it, a store's pulse only
//   acknowledges. The memory side must take every request made while d_rdy
//   is high, so with one a cycle it has the request of this cycle and up to
//   two older ones unanswered: those in MEM and WB. A uop waits in WB for its
//   answer (the whole pipeline behind it holds); one that arrives while the
//   uop is still in MEM is kept for it. d_req, d_we, d_addr, d_be and
//   d_wdata come from EX's translation and are late in the cycle (R32).
//   d_resv marks an lwarx's request (d_cond an stwcx.'s). res_kill: the
//   reservation has been lost to another master's write of its line (603e
//   2.3.6.1, through ppc_dcache's snoop); a stwcx. in EX then fails. Tie it
//   low without a snooping cache.

module ppc_core
  import ppc_pkg::*, ppc_fpu_pkg::*;
#(
  parameter logic [31:0] RESET_PC = 32'hFFF0_0100,
  parameter logic [31:0] PVR      = 32'h0006_0101,
  // PVR2: the PVR read while pvr_alt is high (the system's choice by step, D-41: Step 2.x 0x00071202)
  parameter logic [31:0] PVR2     = PVR,
  // the multiply-add unit's optional stage boundaries (ppc_fpu_fma.sv); all
  // in, L = 12, is what 120 MHz needs
  parameter bit P1A = 1'b1, P2 = 1'b1, P3 = 1'b1, P4A = 1'b1, P5A = 1'b1,
  parameter bit P5  = 1'b1, P6A = 1'b1, P6 = 1'b1, P7 = 1'b1,
  // D-30's fetch additions, each of which can be turned off: BTB = 1 the
  // branch target buffer looked up a request ahead (R61 design C, with the
  // I-cache's pre-read port), BTB_N entries
  parameter bit BTB = 1'b1,
  parameter int BTB_N = 64,
  // FETCH2 = 1: two-word fetch, the I-cache's fast path answering a
  // sequential request with the word and the next (ppc_icache FETCH2); off
  // by default (D-36: about 520 ALM cached for 1-3 frames lost in 56,700)
  parameter bit FETCH2 = 1'b0,
  // LA = 1: the 603e's CR look-ahead (603e 2.3.4.4): a conditional branch
  // whose CR bit and CTR no instruction in flight may change is resolved as
  // its word arrives; otherwise the static rule (the y bit) predicts it
  parameter bit LA = 1'b1,
  // SOFTLU = 1: the BTB also looks up a soft redirect's target (see bt_rd)
  parameter bit SOFTLU = 1'b1,
  // FBYP = 1: a multiply-add or divide result goes into EX's FP operands in the cycle it is written,
  // so its consumer enters EX a cycle before the write and issues in it (see "FP operand bypass")
  parameter bit FBYP = 1'b1,
  // FLW = 1: an FP load leaves WB as its word arrives and writes its FPR from a slot of its own in the
  // next free cycle of the write port (see "FP load write slot"); 0: WB holds it a cycle for that write
  parameter bit FLW = 1'b1,
  // UTS = 1: a TLB or segment register write empties only the micro-TLB entries it can change (see
  // "micro-TLB invalidation"); 0: every MMU write empties both micro-TLBs
  parameter bit UTS = 1'b1,
  // FHD = 1: a head straight from fetch waits on the FP scoreboard only when a field of its word names a
  // pending FPR (hd_fn); 0: it always waits a cycle if it names an FPR
  parameter bit FHD = 1'b1,
  // LU2 = 1: load-use 2 (the 603e's cache-hit load, table 6-6): a load's consumer leaves ID the cycle after the
  // load leaves EX, taking the word the D-cache's RAMs give in the lookup cycle (d_eword, the predicted way) as
  // its operand; EX waits for the answer and d_eok before it runs (see "load-use 2"). 0: it waits in ID for WB
  // RPE (study D-60, R172): a data micro-TLB miss's refetch is made as MEM starts the slow translation, not
  // after it: the refetch's fetch overlaps the TLB lookup. A fault found then redirects again, to its vector;
  // a dcbt / dcbtst (a fault there is a no-op) keeps the refetch after the lookup. 0: as before
  parameter bit RPE = 1'b1,
  // RPX (study D-60, R174): a plain load or store that misses the data micro-TLB is not refetched. Its request
  // goes out from EX with its page pending (d_xlp, ppc_dcache XLP); MEM translates it from the TLB as for any
  // replay, and gives the page and WIMG to the D-cache (d_xgo) as it fills the micro-TLB, or drops the request
  // (d_xcan) and takes the fault. The uop then completes as if it had hit. lwarx, stwcx., cache operations and
  // the words of a misaligned split keep the refetch. 0: every replay refetches (d_xlp, d_xgo, d_xcan stay 0)
  parameter bit RPX = 1'b1,
  // F1S (study R174, CPI item 4): stfs in one EX cycle. The conversion's first half (the class and the shift, ppc_fpu_ldst
  // PIPE) is registered from the store operand register's own input as that register loads, so the single word is
  // there in the operand's first EX cycle; the 603e's stfs is 2:1 pipelined (table 6-6). 0: two EX cycles
  parameter bit F1S = 1'b1,
  // F1C (study R174, CPI item 4): fcmpu / fcmpo in one EX cycle. The compare's CR field and FPSCR flags are taken from
  // the small unit's operand tests before its register (ppc_fpu_misc cr_c / flags_c) into MEM's fields as EX is left,
  // as an integer compare's are; the 603e's compare is 1-1-1 (table 6-5). 0: two EX cycles
  parameter bit F1C = 1'b1,
  parameter bit LU2 = 1'b1,
  // LU2's alignment: LU2_AL = 1 any load's bytes are put in place (a 4:1 per byte after the way's word);
  // 0 only a load whose bytes end the word (lwz, lhz at 2, lbz at 3) takes the early word, unshifted
  parameter bit LU2_AL = 1'b1,
  // LU2_FL = 1: the early word joins the operand registers' last LUT (beside EX's own late result);
  // 0: it joins the capture (x_pre), a LUT before
  parameter bit LU2_FL = 1'b1,
  // EWL = 1 (R140): the early word comes as all four ways' words (d_ew4) and the predicted way (d_epw), and
  // each way's word is aligned before the way is chosen, so the way (from the D-cache's state MLAB, the
  // later of the two) is one level from the operand registers' last LUT; 0: d_eword, the way's word
  parameter bit EWL = 1'b0,
  // SQ1 ... SQ5: the single unit's stage boundaries (ppc_fpu_sfma R1 ... R5); each one taken out takes a
  // cycle off the fast port's latency LS (6 with all five)
  parameter bit SQ1 = 1'b1, SQ2 = 1'b1, SQ3 = 1'b1, SQ4 = 1'b1, SQ5 = 1'b1,
  // FEF = 1 (with FBYP and SQ5): the single unit's early forward. A single op of the fast kind whose operand
  // is the result of a single-unit op (not frsqrte) issued with OE = UE = 0 issues LS - 1 cycles after it,
  // a cycle before the result is written, taking it from the single unit's R5 (see "FP operand bypass")
  parameter bit FEF = 1'b1,
  // FWW = 1: a uop whose frD has an FPU-port write outstanding (WAW) waits only until that write lands in its
  // first EX cycle or the next (it then leaves EX a cycle before the write, and that write does not clear frD's
  // pending bit: wsk_q); 0: until the write lands as it enters ID (see "Scoreboard")
  parameter bit FWW = 1'b1,
  // LRA = 1: the LR / CTR look-ahead (603e 6.3.1, 6.4.1.1: the BPU executes a bclr / bcctr as it is fetched,
  // with the LR or CTR from its rename register or the architected one). A bclr or bcctr the rule predicts taken
  // whose target fetch knows is a soft redirect to it, as a b is (see "LR / CTR look-ahead"); 0: it is predicted
  // not taken unless the BTB holds it
  parameter bit LRA = 1'b1,
  // IUN: the instruction micro-TLB's entries (2, 4 or 8), replaced in turn; the 603e's ITLB has 64 (5.4.3.1),
  // and a hit in either costs no cycle, so more entries change only the timing
  parameter int IUN = 2,
  // DUN: the data micro-TLB's entries (2, 4, 6 or 8); the 603e's DTLB has 64 (5.4.3.1) and a hit costs no
  // cycle, so this changes only the timing (a miss is a replay). DRP: its replacement, 0 in turn (a pointer),
  // 1 least recently used (an empty entry first); both are timing only
  parameter int DUN = 4,
  parameter bit DRP = 1'b1,
  // FAST = 0: no single unit (ppc_fpu_fast SF = 0); every multiply-add op goes to the double unit, frsqrte
  // still to its estimate pipe. Same results, single ops at the double unit's latency (study R129)
  parameter bit FAST = 1'b1,
  // IDP (uap): the predecode's table cells read i_dpd, i_data's register copy in ppc_icache (ppc_cpu sets 1);
  // 0 reads i_data (the core-only bench, m3_cputest)
  parameter bit IDP = 1'b0,
  // CVL (cpu140 kit 1a): frsp, fctiw and fctiwz on the FPU's conversion port (ppc_fpu_fast CV, ppc_fpu_cvt), CVL cycles
  // issue to result where the double unit takes FL; issued under rule 7 (fcbl_q, as the fast port's ffbl_q). frsp
  // stays on the double unit while FPSCR[UE] = 1, decided in ID (and while an FPSCR instruction is in EX, whose
  // write as it leaves would be after ID's look). 0: every conversion on the double unit, as before
  parameter int CVL = 4,
  // DIRN (study R208; D-30 as amended): a table of DIRN two-bit counters (a power of two; 0: none), indexed by the
  // branch's address, that says when a conditional bc goes against the static rule. An entry counts how often the
  // branch disagreed with the rule (0 ... 3, up on a disagreement, down on an agreement); fetch predicts against
  // the rule while it is 2 or 3. A table of zeros is the static rule. Timing only: EX resolves every branch as
  // before, and the look-ahead still overrides the prediction where it resolves the branch. One-word fetch only
  parameter int DIRN = 0,
  // DS (cpu140, dfront): the double unit's issue spacing (ppc_fpu_fast rule 8): a double-unit op in EX waits DS - 1
  // cycles behind another (fp_wait, dbk_q). 2: the unit's S4a / S4b share one adder pair; 3: its iterative front
  // (ppc_fpu_fma IT); 0: an op every cycle
  parameter int DS = 3,
  // FLF (kit 1b): an FP load's value forwarded to its consumers (see "FP load forward"). 1: from the load write
  // slot (fl_*) into ID's capture: a consumer leaves ID in the slot's first cycle (load-use 4 where it was 5) or
  // while the slot waits for the port. 2: also from WB's word as it arrives, for the FPU's own consumers: one
  // leaves ID while its load is in WB (load-use 3), EX waiting and reloading from the slot where the word was not
  // the load's. 0: a consumer reads the file the cycle after the slot's write
  parameter int FLF = 1,
  // FCR (kit 1c): fcmpu / fcmpo leave EX without waiting for the older FP results (fs_idle): their FPSCR bits
  // (FPCC, VXSNAN, VXVC) are merged in program order, with the last older result's flags in the cycle it lands
  // (cm_at; see "compare release"). A compare still waits while a divide is out or another compare's merge is
  // more than a cycle away. 0: it waits for fs_idle
  parameter bit FCR = 1'b1,
  // DBY (kit 1d): the double unit takes its operands through the bypass select (fa_x ... fc_x, as the fast port,
  // the divider and the small unit do), so a bypassed op routed to it issues in its first EX cycle; an early-
  // forwarded one waits one cycle (for fo_res), not two. 0: it reads the operand registers, which take fo_res in
  // a wait cycle (ex_fbd)
  parameter bit DBY = 1'b1
)(
  input  logic        clk,
  input  logic        rst,
  input  logic        pvr_alt,       // run time, steady while the CPU runs: mfpvr gives PVR2, not PVR

  output logic        i_req,
  output logic [31:0] i_addr,
  output logic [3:0]  i_wimg,       // the fetch's WIMG (real mode 0011, 603e 3.5)
  output logic        i_seq,        // i_addr is the previous request's + 4, same translation
  input  logic        i_valid,
  output logic        i_xm,         // (xmd2) the outstanding request went untranslated (f_xm)
  input  logic [31:0] i_data,
  input  logic [31:0] i_dpd,        // (uap) i_data's register copy (IDP = 1)
  input  logic [31:0] i_dpd2,       // (usp) its second copy (IDP = 1)
  // the BTB's side of the I-cache (ppc_icache "Pre-read port"): with an
  // answer, the way, whether it came from the arrays, and the physical page;
  // with B's request the pre-read of T, with T's request i_pre
  input  logic [1:0]  i_way,
  input  logic        i_arr,
  input  logic [19:0] i_pa,
  output logic        i_pv,
  output logic        i_pvk,        // (icv) i_pv but for i_req: b_ok (ptx: and but for pt_q, redir_q)
  output logic [12:2] i_pidx,       // (bit 12: the I-cache's ISB index bit, EA[19])
  output logic [1:0]  i_pway,
  output logic [19:0] i_ppa,
  output logic        i_pre,
  output logic        i_eix,        // EA[19] of the request (the I-cache's ISB index bit)
  // two-word fetch: the cache offers two words to a sequential request
  // (i_two), the core asks (i_w2), the second comes in i_data2
  input  logic        i_two,
  output logic        i_w2,
  input  logic [31:0] i_data2,

  output logic        d_req,
  output logic        d_we,
  output logic [31:0] d_addr,
  output logic [3:0]  d_be,
  output logic [31:0] d_wdata,
  output logic [3:0]  d_wimg,       // the access's WIMG
  output logic [2:0]  d_op,         // 0 load / store, else a cache operation (ppc_dcache)
  input  logic        d_rdy,        // the memory side takes a request this cycle (from a register)
  input  logic        d_idle,       // nothing buffered or in flight on the memory side (sync)
  input  logic        d_valid,
  input  logic [31:0] d_rdata,
  input  logic [31:0] d_eword,      // LU2: the predicted way's word in a load's lookup cycle (combinational)
  input  logic        d_eok,        // LU2: d_rdata is the d_eword of the cycle before (a register)
  input  logic [3:0][31:0] d_ew4,   // EWL: each way's word at the lookup (d_eword is d_ew4[d_epw])
  input  logic [1:0]  d_epw,        // EWL: the predicted way
  output logic        d_resv,       // with d_req: lwarx (the D-cache snoops its line, D-41)
  output logic        d_cond,       // with d_req: stwcx. (verification)
  output logic        d_xlp,        // RPX, with d_req: the page is pending (ppc_dcache XLP)
  output logic        d_xgo,        // RPX: the pending request's page and WIMG, from registers
  output logic        d_xcan,       // RPX: the pending request is dropped (its translation faulted)
  output logic [19:0] d_xpa,
  output logic [3:0]  d_xwimg,
  input  logic        res_kill,     // the reservation is lost to a snooped write (ppc_dcache)

  // HID0's cache bits (603e table 2-2); ICFI and DCFI are one-cycle pulses as
  // they are written (the bits read 0: they clear as the invalidation begins)
  output logic        hid_ice, hid_dce, hid_ilock, hid_dlock, hid_icfi, hid_dcfi, hid_noopti,
  output logic        icbi_req,     // icbi from MEM, held until icbi_ack
  output logic [6:0]  icbi_set,     // EA[20-26]
  input  logic        icbi_ack,

  input  logic        tb_tick,      // timebase / decrementer enable (bus clock / 4)
  input  logic        ext_int,      // external interrupt, level, active high (603e INT, 4.5.5)
  // cpu78 (the frame-busy build's overlay): dec_wr is high the clock after an mtdec, while dec_val (DEC itself)
  // holds the value written. Unconnected outside the frame-busy build, where synthesis removes the flop
  output logic        dec_wr,
  output logic [31:0] dec_val,

  // performance events, one bit each per cycle, for rtl/dbg/m3_cpu_mon.sv:
  //   0 instruction retired   1 uop retired     2 decode starved (fetch)
  //   3 load-use bubble       4 mul/div wait    5 data memory wait
  //   6 redirect (branch, exception)            7 fetch waiting on memory
  output logic [7:0]  ev,
  //   ev_mmu: 0 DTLB miss taken   1 ITLB miss taken   2 DSI or ISI taken
  //           3 external or decrementer interrupt taken
  //           4 data micro-TLB miss (a replay)   5 fetch translation slow cycle
  output logic [5:0]  ev_mmu,
  //   ev_btb: 0 a BTB prediction's target requested   1 its word failed the check
  //           2 a register target refetched from MEM   3 an entry written
  output logic [3:0]  ev_btb,
  //   ev_xrf: a split's second word replayed after its first was made, and the replay refetched (no fault):
  //           the first word's access is made again (the core bench drops the earlier one). Unconnected
  //           outside the core bench
  output logic        ev_xrf,

  // retire trace: one record per uop leaving WB, with the special registers it
  // committed. Unconnected in the core build, so it costs nothing there.
  output logic        rt_valid,
  output logic        rt_last,
  output logic [31:0] rt_pc,
  output logic [31:0] rt_insn,
  output logic        rt_gpr_we,
  output logic [4:0]  rt_gpr,
  output logic        rt_gpr_sh,    // the write went to TGPR0-3 (MSR[TGPR] = 1)
  output logic [1:0]  rt_irq,       // this record is an interrupt taken: 1 external, 2 decrementer
  output logic [31:0] rt_gpr_val,
  output logic [31:0] rt_cr,
  output logic [31:0] rt_xer,
  output logic [31:0] rt_lr,
  output logic [31:0] rt_ctr,
  output logic [31:0] rt_msr,
  output logic [31:0] rt_srr0,
  output logic [31:0] rt_srr1,
  // floating point: the FPSCR, FP-quiet (no FPR write or FPSCR update
  // outstanding) and the FPR write port, which writes on the coming edge
  output logic [31:0] rt_fpscr,
  output logic        rt_fpq,
  output logic        rt_fw_en,
  output logic [4:0]  rt_fw_idx,
  output logic [63:0] rt_fw_val,
  // cycles this record's uop was held in MEM (saturating): an interrupt, or a
  // DEC / timebase read, was decided in EX that many cycles more than two
  // before the record
  output logic [10:0] rt_dly
);
  // (R140) the restructurings' own checks; R140_NOCHK turns them off for the planted-fault runs
`ifdef R140_NOCHK
  localparam bit R1C = 1'b0;
`else
  localparam bit R1C = 1'b1;
`endif

  localparam logic [31:0] MSR_MASK   = 32'h0007_FF73;  // implemented MSR bits
  localparam logic [31:0] SRR1_KEEP  = 32'h0000_FF73;  // MSR bits saved in SRR1
  localparam logic [31:0] XER_MASK   = 32'hE000_007F;  // SO OV CA, byte count
  localparam int          MSR_IP     = 6;
  localparam int          MSR_ILE    = 16;
  localparam int          MSR_TGPR   = 17;
  localparam int          MSR_EE     = 15;
  localparam int          MSR_PR     = 14;
  localparam int          MSR_IR     = 5;
  localparam int          MSR_DR     = 4;
  localparam logic [31:0] MSR_XCLR   = 32'h0006_EF33;  // bits an exception clears (table 4-8); LE <- ILE

  // ===================================================================== state
  logic [31:0] cr_q, xer_q, lr_q, ctr_q;
  wire  [31:0] msr_q;                                  // (msq) fixed registers (below)
  logic        ctr1_q;                                 // ctr_q == 1
`ifdef VERILATOR
  logic [31:0] sh_cr, sh_xer, sh_lr, sh_ctr;            // (s1) today's commits, for the checks
  logic        sh_ctr1;
  logic [31:0] s1_mcrw, s1_mcrn, s1_mcr;
`endif
  logic        res_q;                                  // lwarx reservation
  logic [63:0] tb_q;
  logic [31:0] dec_q;

  // ============================================================== stage regs
  // EX
  logic        ex_valid;
  uop_t        ex_u;
  logic        ex_md_busy;                             // multiply/divide in flight
  // EX's FP controls, registered in ID (none for a fault marker)
  logic        ex_fma, ex_div, ex_misc, ex_fpw, ex_fcmp, ex_fsu, ex_fpser;
  logic        ex_fst, ex_fpun, ex_c2, ex_frc;
  logic        ex_fsw, ex_fsx, ex_f2c, ex_mw;          // waits: FPSCR settled, FPSCR op, second cycle, WB slot
  logic        ex_fsc;                                 // FCR: a compare (its own wait, crel)
  logic [2:0]  ex_fsfld;                               // the FPSCR op's field: crfS (mcrfs), else crfD
  logic [2:0]  ex_fsop;
  logic        fp_wait;                                // EX waits on the FPU (below)
  logic        m_fsok;                                 // MEM: the FP state it waited for is settled
  logic [31:0] fsv;                                    // FP store data
  logic [31:0] fpscr_q;

  // MEM
  typedef struct packed {
    logic        valid;
    logic [31:0] pc, insn;
    logic        last;
    logic        rd_we;
    logic [4:0]  rd;
    logic [31:0] result;
    logic        is_load, req;
    logic [1:0]  msize, boff;
    logic        msigned, brev;
    logic        cr_we, xer_we, lr_we, ctr_we, msr_we, spr_we, tb_we, dec_we;
    logic [31:0] cr, xer, lr, ctr, msr, sprv;
    logic        ctr1;                                 // ctr == 1, for bdnz / bdz in EX
    logic [5:0]  spr;
    logic        tbu;
    logic        exc;                                  // sc / program: SRR0, SRR1
    logic [31:0] srr0, srr1;
    logic        res_set, res_clr;
    logic        rc0;                                  // CR0 from the result, formed in MEM
    logic        mcrf0;                                // mcrf of CR0: its value is the committed CR0
    logic [31:0] crm;                                  // CR bits this uop writes (cr holds their values)
    logic        cmp_we;                               // cmp / cmpl: the field goes in at MEM
    logic [3:0]  cmpv;
    logic [2:0]  crf;
    logic        is_trap;                              // tw / twi: the compare runs in MEM
    logic [4:0]  to;
    logic [31:0] ta, tb;
    // MMU and interrupts
    logic        xc;                                   // exception in place of the uop, from EX's
                                                       // registered state (fetch fault, interrupt)
    logic [12:0] xvec;                                 // its vector offset
    logic        tmiss, imiss;                         // TLB miss (SRR1 takes CR0); ITLB (and its WAY)
    logic        dsi;                                  // DSISR and DAR written
    logic [2:0]  dsb;                                  // DSISR bits 4, 5, 6
    logic [23:0] vsid;                                 // DCMP's VSID on a DTLB miss
    logic [1:0]  irq;                                  // interrupt taken: {decrementer, external}
    logic        srw, tlbie, tlbl;                     // mtsr(in), tlbie, tlbld/tlbli
    logic [19:0] ya;                                   // y[31:12]: SR number, TLB set and EA[4-14]
    logic        hsrc;                                 // writes an input of HASH1/HASH2
    logic        resync;                               // an MMU write: refetch after it, from MEM
    logic        rp;                                   // a page access to translate in MEM (replay)
    logic        st;                                   // a store
    logic [4:0]  step;                                 // the uop's step in its instruction
    // floating point; frD is rd
    logic        fpw;                                  // writes an FPR in WB (load, small unit)
    logic        fsl;                                  // lfs: the word converted in WB
    logic        fhi;                                  // lfd's first word: held for the second
    logic        fscmp;                                // a compare: its FPSCR flags go in here
    fpu_flags_t  fflags;                               // ... registered from the small unit
    logic        fpser;                                // held until the FP state is settled:
                                                       // precise mode (MSR[FE0/FE1]) or CR1
    logic        fcr1;                                 // CR1 from the FPSCR once settled
    logic        fsx;                                  // an FPSCR instruction (it wrote leaving EX)
    logic        fany;                                 // changed FP state before WB (FPU issue, compare,
                                                       // FPSCR instruction): for the trace's rt_fpq
    logic        dz;                                   // dcbz: the alignment check is made in MEM (m_algc)
    logic        dbany, dbwi, duwi;                    // a DBAT hit; its W or I; the micro-TLB hit's W or I
    logic        fsm;                                  // a small-unit FP result for WB (fpw, not a load)
    logic        fld;                                  // an FP load (fpw and a load)
    logic        crlb;                                 // CR logic: the bit written
    logic [3:0]  crf4;                                 // a field write (mcrf, mcrxr, stwcx., FP): the field
    logic        mtca, mtcb;                           // mtcrf: the bits ID's uop reads (crbA / BI, crbB)
    logic        tch;                                  // dcbt / dcbtst: a translation fault is a no-op
    logic        icbi;                                 // icbi: its set goes to the I-cache from here
    logic [1:0]  hcfi;                                 // mtspr HID0: ICFI, DCFI as written
    logic        rtm;                                  // a bclr / bcctr the BTB predicted to the wrong
                                                       // target: MEM refetches from sprv (its target)
    // misaligned accesses: the first word of a split (no effect of its own; a
    // load's word is kept, mis_w0), a split load's second word (merged with
    // mis_w0), the alignment exception from EX (with lmw / stmw, DAR = EA + 4)
    logic        sp0, sp1, algn, algd4;
  } mem_t;
  mem_t m;
  // the page MEM translates a replay on (EA[0-19], from EX's ea_x): EA's, or for a split's second word once its
  // first has gone (m_x4) EA + 4's, a page crossing's second page (DMISS / DAR its first byte). Registers of their
  // own beside m, loaded as it is (mem_t's layout, and so the system bench's checkpoints, stay as they were)
  logic [19:0] m_xpg;
  logic        m_x4;
  // m.pc + 4 (the refetch after an MMU write), registered from EX's ex_u.pc + 4, the adder LR, SRR0 and the
  // redirect already share, so MEM's redirect has no adder of its own (area, R179)
  logic [31:0] m_pc4;
  (* preserve *) logic m_rpq;                          // = m.rp, for the queue's hold (below)
  (* dont_merge *) logic m_rpv;                        // (fos) = m_rpq, for m_vsid's select
  // RPX: MEM's replay made its request from EX with the page pending (with m.rp); its page or its drop has gone
  // to the D-cache (m_xs). Registers of their own beside m, as m_xpg
  logic        m_rpx, m_xs;
  wire         m_c1w = m.valid && m.fcr1 && !m_fsok;    // MEM holds an Rc = 1 arithmetic op: CR1 follows

  // WB
  logic        wb_valid, wb_last, wb_rd_we, wb_rd_sh;
  logic [1:0]  wb_irq;
  logic [4:0]  wb_evm;
  logic [4:0]  wb_rd;
  logic [31:0] wb_result, wb_pc, wb_insn;
  logic        wb_fpw, wb_fsl;                         // an FPR write in WB; lfs's conversion
  logic [4:0]  wb_frd;
  logic [63:0] wb_fdat_q;                              // the small unit's result
  logic        wb_fsv_q, ms_sv_q;                      // (svf) fpu_sgl_val of wb_fdat_q / ms_res_q, loaded with them
  // the data answer: WB waits for it (pipelined loads, see "Memory ports")
  logic        wb_iss, wb_got, wb_isld, wb_fhi, wb_c2; // a request made; answered; a load; lfd's high word; held last cycle
  logic        wb_sp0, wb_sp1;                         // a split's first word; a split load's second (its merge)
  logic        wb_fl;                                  // wb_fpw && wb_isld: an FP load
  logic        wb_live_q;                              // wb_isld && !wb_got, as its own register
  (* dont_merge *) logic wb_gtl;                       // (fos) = wb_got, for ldw's select
  logic [1:0]  wb_msize, wb_boff;
  logic        wb_msigned, wb_brev;
  logic [31:0] wb_dq;                                  // the answer's word, once it has come
  logic [31:0] fhi_q;                                  // lfd's high word, for its second uop
  logic        wb_blk;                                 // WB writers wait for the divider's hand-over (FDL < 4)
  logic [10:0] wb_dly, m_dly;
  logic        wb_hold, wb_adv;
  logic        m_iss, wb_mayh;                         // MEM made a request; WB may yet hold
  // (rh) RH120's hold registers (C, older stages a cycle late) rs / ry; the queue's copies apart (rsq / ryq), as
  // today's qh_* are
  logic        rs_q, ry_q;
  (* dont_merge *) logic rsq_q, ryq_q;
  logic [31:0] wb_val;                                 // the value WB writes and forwards

  // ====================================================================== MMU
  // 603e chapter 5. Real mode when MSR[IR] / MSR[DR] = 0 (5.2). Otherwise a BAT
  // hit (5.3) takes precedence over the page translation beside it (5.1.3);
  // the page path takes the segment register EA[0-3] selects (5.4) and the two
  // entries of the TLB set EA[15-19] selects, comparing V, the VSID and
  // EA[4-14] (5.4.3.1, figure 5-7). A miss takes one of the 603e's three TLB
  // miss exceptions for a software table search (5.5.2): there is no
  // hardware table walk. Protection: BAT PP alone (PEM 7.4.4); page PP under
  // the key Ks or Kp by MSR[PR] (PEM table 7-10); a store that hits an entry
  // with C = 0 takes the DTLB store miss (5.4.1.2, table 5-7). R is not kept:
  // every entry is referenced (5.4.1.1).
  //
  // Storage (study 8.4): each TLB way is its own MLAB array, so both ways read
  // in the same cycle; the segment registers are held twice, a copy for each
  // MMU, as the 603e shadows them for the IMMU (5.1.8); all are read
  // asynchronously. The BAT compare reads all four entries at once, so the
  // fields it needs are copied into flip-flops as a BAT is written; mfspr reads
  // the full registers from the SPR array. mfsr(in) has a third copy of the
  // segment registers. The replacement order per set is flip-flops.
  //
  // TLB entry: [62] V, [61:38] VSID, [37:27] EA[4-14], [26:7] RPN, [6] C,
  // [5:2] WIMG, [1:0] PP: the PTE's words with EA[10-14] added (5.4.3.1).
  // (R129) The TLB ways are M10K, read at a registered set: the instruction side's is f_rsp_pc's (as it loads),
  // the data side's MEM's page (as m_xpg loads, or kept). Each slow lookup reads them in the
  // cycle it uses them, as the MLABs were read; a TLB write on the edge into that cycle is not yet in what the
  // block gives, so that lookup waits a cycle (itw_q, dtw_q) and reads again.
  (* ramstyle = "M10K, no_rw_check" *) logic [62:0] dtlb0 [0:31];
  (* ramstyle = "M10K, no_rw_check" *) logic [62:0] dtlb1 [0:31];
  (* ramstyle = "M10K, no_rw_check" *) logic [62:0] itlb0 [0:31];
  (* ramstyle = "M10K, no_rw_check" *) logic [62:0] itlb1 [0:31];
  logic        itw_q, dtw_q;
  logic [62:0] it0_q, it1_q, dt0_q, dt1_q;            // the blocks' reads (old data on a write's edge, as M10K)
  // (area-cpu) The data and instruction sides' copies are M10K, read at a registered index as the TLB ways are:
  // isr_q at f_rsp_pc's segment (as it loads), dsr_q at MEM's page (as m_xpg loads or holds). An SR write (mtsr,
  // mtsrin) on the edge into a lookup is not yet in what the block gives: itw_q / dtw_q count it, and the lookup
  // waits a cycle and reads again, as for a TLB write. mfsr(in)'s copy stays in MLAB (read at op_y in EX).
  (* ramstyle = "M10K, no_rw_check" *) logic [31:0] dsr_mem [0:15];
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] fsr_mem [0:15];   // mfsr(in)'s copy
  (* ramstyle = "M10K, no_rw_check" *) logic [31:0] isr_mem [0:15];
  logic [31:0] isr_q, dsr_q;                           // the blocks' reads
  // per set: the way to replace next (SRR1[WAY]). (lru) Both sides' bits in one MLAB, 64 x 1 at {I, set}, in
  // place of 64 registers and their write decode and 32:1 selects: cleared by a 64-clock sweep after reset (the
  // registers were cleared by reset itself), which no instruction can see, since the I-cache holds every fetch for its
  // own 128-clock sweep. One read port: an ITLB miss in MEM reads its own bit (ilru at m.pc), every other cycle the
  // data side's (dlru at m_xpg, the slow lookup's page), both from registers. Checked every cycle under VERILATOR
  // against the registers it replaces.
  (* ramstyle = "MLAB, no_rw_check" *) logic lr_m [0:63];
  logic [5:0]  lr_cnt;
  logic        lr_sw;                                  // the sweep runs
  logic        lr_rd;                                  // the read: ilru[m.pc[16:12]] when m.imiss, else dlru[m_xpg[4:0]]
  // BAT copies, entry {D, n}: BEPI, BL, Vs, Vp from BATnU; BRPN, WIMG, PP from BATnL
  logic [7:0][14:0] bat_bepi, bat_brpn;
  logic [7:0][10:0] bat_bl;
  logic [7:0]       bat_vs, bat_vp;
  logic [7:0][3:0]  bat_wimg;
  logic [7:0][1:0]  bat_pp;
  // The 603e table-search registers, DSISR and DAR are flip-flops: an
  // exception writes two of them on one commit (4.5.3, table 4-17). Zero at
  // reset (table 4-9).
  logic [31:0] dsisr_q, dar_q, dmiss_q, dcmp_q, imiss_q, icmp_q;
  logic        last_i_q;                               // the most recent TLB miss was the ITLB's
  logic [24:0] sdr1_q;                                 // SDR1 HTABORG and HTABMASK, for HASH1/HASH2
  logic [26:0] rpa_q;                                  // RPA's RPN, C, WIMG, PP, for tlbld / tlbli

  // BAT hit (PEM 7.4.3): BEPI against EA[0-14] with the BL bits masked off
  function automatic logic bat_match(input logic [14:0] ea_hi, input logic [14:0] bepi,
                                     input logic [10:0] bl, input logic valid);
    bat_match = valid && (ea_hi[14:11] == bepi[14:11]) && (((ea_hi[10:0] ^ bepi[10:0]) & ~bl) == 11'd0);
  endfunction

  // ==================================================================== fetch
  // Four-entry queue, packed so it stays in flip-flops (Quartus made an indexed
  // array into a RAM block). A request is issued whenever four slots would hold
  // it without counting this cycle's pop, so decode and hazards are off the
  // request path (R23 timing).
  //
  // Branches are predicted here, as each word arrives: b is taken; bc is taken
  // when its condition is always true, otherwise backward-taken with the y bit
  // reversing it (the 603e's static rule); bclr and bcctr are predicted not
  // taken for now. A predicted-taken branch is a soft redirect: fetch moves to
  // its target and anything in flight is discarded, but the queue keeps the
  // branch and what came before it. The prediction travels with the word to EX,
  // which redirects only on a mispredict.
  //
  // Hard redirects (WB: a fired trap; EX: mispredict, sc, rfi, mtmsr, illegal)
  // also clear the queue and hold ID for a cycle. Every redirect is registered
  // (redir_q); the next request takes its address from redir_pc_q, and that
  // request was always going out the cycle after the decision, so the register
  // costs no fetch latency.
  //
  // BTB (BTB = 1; study D-30, R61 design C; ppc_btb.sv). An entry is keyed by
  // the word before a branch B (B - 4) and holds B's target T, with T's
  // physical page and I-cache way. It is read as B - 4's request goes out
  // (rd_pc is f_pc's next value), so a hit is known (bt_pv) by the time B's
  // request goes out: that request carries the cache's pre-read of T (i_pv),
  // and the next request is T itself (pt_q, i_pre), answered in one cycle when
  // the cache's tag for the stored way is the stored page. A taken branch then
  // costs nothing. Both B - 4 and B must go out as f_pc requests, so the first
  // two words after a redirect are never predicted.
  //   - Every prediction is checked as B's word arrives, and the outcome is
  //     registered: the word must be a branch the static rule predicts taken
  //     to T, or for an entry of a bclr / bcctr (reg), such a branch the y-bit
  //     rule predicts taken. Otherwise (a stale entry) the next cycle discards
  //     T's answer and fetch moves to what the word itself asks (bmis_q), and
  //     a stale entry is invalidated.
  //   - A bclr / bcctr's target is checked in EX against the register; a
  //     difference is registered (mx.rtm) and MEM refetches from the right
  //     target, as for a resync. One such prediction is in flight at a time
  //     (rp_v, rp_tgt), so the target needs no space in the queue.
  //   - Entries are written for the branches the 603e's rule predicts taken
  //     (PEM 4.2.4.2: b; bc by S and y; bclr and bcctr when BO says always or
  //     y = 1) as their target's first word arrives, from that answer's way,
  //     page and arrays bit (a single read stores RSV_TAG, which never hits).
  //     The y bit is honoured: a branch the rule predicts not taken is never
  //     written, so a hit never predicts against it.
  //   - The page in an entry is trusted by the cache, so every change to
  //     instruction translation (mtsr, mtsrin, tlbie, tlbli, a BAT write)
  //     empties the table; tlbld does not touch fetch.
  logic [31:0] f_pc;
  logic        f_out, f_discard;
  logic [2:0]  q_cnt;
  logic        q_nz, q_g1;                            // (qnz) q_cnt != 0, q_cnt >= 2 as registers (ppc_fetchq)

  logic        redirect;                               // hard, decided this cycle
  logic        redirect_c;                             // ... all but a mispredicted branch
  logic        br_go;                                  // a branch leaving EX
  wire  [31:0] redirect_pc;
  logic        redir_q, redir_hard_q;
  logic [31:0] redir_pc_q;
  // A redirect's address is chosen a cycle late from two registered candidates,
  // so a branch's taken bit lands in one flip-flop, not on 32 (R23 timing).
  logic [31:0] redir_a_q, redir_b_q, redir_s_q;     // hard taken / fall-through / soft
  logic [1:0]  redir_k_q;                            // which: 0 a, 1 b, 2 soft
  logic [31:0] redirect_pc_b;
  logic        redirect_sel;
  logic        id_take;                                // ID consumed the queue head

  // Instruction translation. Every fetch goes out when it would without
  // translation, so the decision to fetch waits on no compare. Its address is
  // translated beside it: real (MSR[IR] = 0), an IBAT that allows the fetch,
  // or the two-entry instruction micro-TLB of recent page translations. When
  // none of these serves it, the request goes to physical page 0 instead
  // (main RAM: harmless to read, and never a guarded or unmapped address),
  // marked f_xm, and its response is not used: fetch then spends two cycles
  // translating that address from the registered f_rsp_pc, the segment
  // register, both ITLB ways and protection (f_slow, the outcome registered),
  // then acting on it (f_slow2). An allowed translation fills the micro-TLB
  // and the address is fetched again; a refused one (ITLB miss, ISI)
  // completes as a fault response (f_fpend), which goes into
  // the queue as a marker in the word's place, so that it is ordered and
  // discarded exactly like a real response. Fetch then stops (f_stall) until a
  // hard redirect: the marker either reaches EX and takes its exception, or an
  // older instruction redirects first (4.1.2: fetch exceptions wait for the
  // stream to drain). The fault's details are held in ifl_*.
  //
  // f_ir / f_pr / f_tg are the MSR bits of the context being fetched: every
  // MSR change redirects, and the redirect loads them with the new value, so
  // the first fetch after an rfi, mtmsr or exception already uses its MSR (the
  // commit of msr_q comes a cycle later). The micro-TLB's entries carry the
  // MSR[PR] they were made under; every write to the MMU's state empties it.
  //
  // The IBATs are compared against each of the four addresses fetch may take
  // (f_pc and the three redirect candidates), all registers, and the result
  // chosen with the address, so the compare is not behind the address mux.
  logic        f_fpend, f_stall, f_slow, f_slow2, f_xm;
  logic        f_ir, f_pr, f_tg;                       // MSR[IR, PR, TGPR] as fetch must see them
  // the BTB's fetch state ("BTB" above; formed below)
  logic        bt_pv, bt_preg;                         // a prediction for the request after the next
  logic [31:2] bt_tgt;                                 // ... its target
  logic [23:0] bt_x;                                   // ... and {its key's size, slot, the target's page, way}
  logic        pt_q;                                   // B's request has gone: the next is bt_tgt
  logic        bq_out;                                 // the outstanding request is B's
  logic        bmis_q;                                 // B's word failed its check: discard, redirect
  logic [31:2] cr_tgt_q;                               // ... to what the word asks
  // (lap) with one-word fetch, cr_tgt_q is cr_tgt_l: fixed registers whose synchronous load is pw_pred (the
  // branch's target, pw_tgt, as asdata) and whose D is the rest (pw_kn ? pw_rt : f_rsp4), so pw_pred, the look-ahead's
  // late decision (the CR bit chosen by the word's BI), reaches the register without a LUT. cmb2_s3: i_data -> Mux29 x2
  // -> la1[0] -> pw_pred (38 loads) -> cr_tgt_q~20 -> cr_tgt_q, -0.685 ns. cr_tgt_f2: the expression as it was (FETCH2,
  // and the check).
  logic [31:2] cr_tgt_f2, cr_tgt_l;
  logic        rp_v;                                   // a bclr / bcctr predicted taken is in flight
  logic [31:2] rp_tgt;                                 // ... to this target
  wire  i_vld   = i_valid || f_fpend;
  wire  rsp     = f_out && i_vld;
  wire  rsp_ok  = rsp && !f_discard && !redir_q && !bmis_q;   // the response is the one wanted
  wire  rsp_xm  = rsp_ok && f_xm;                      // ... but it was not translated: translate it
  wire  rsp_use = rsp_ok && !f_xm;
  assign redir_pc_q = (redir_k_q == 2'd0) ? redir_a_q : (redir_k_q == 2'd1) ? redir_b_q : redir_s_q;
  wire  [31:0] fetch_pc = redir_q ? redir_pc_q : pt_q ? {bt_tgt, 2'b00} : f_pc;

  localparam int IUW = (IUN > 2) ? $clog2(IUN) : 2;   // (2 entries: bit 0 alone counts, as before)
  logic [IUN-1:0]        iu_v, iu_pr;
  logic [IUW-1:0]        iu_nx;
  wire  [$clog2(IUN)-1:0] iu_ix = iu_nx[$clog2(IUN)-1:0];   // the entry replaced next
  logic [IUN-1:0][19:0]  iu_pg, iu_pa;
  logic [IUN-1:0][3:0]   iu_wimg;
  logic [4:0][3:0]   fc_hit;                           // [candidate][IBAT]
  logic [4:0][IUN-1:0] fc_iu;                          // [candidate][micro-TLB entry]
  logic [4:0]        fc_ok;                            // candidate may go out at once
  logic [4:0][31:0]  fc_pc;
  always_comb begin
    fc_pc = {bt_tgt, 2'b00, redir_s_q, redir_b_q, redir_a_q, f_pc};
    for (int c = 0; c < 5; c++) begin
      fc_ok[c] = 1'b0;
      for (int k = 0; k < 4; k++) begin
        fc_hit[c][k] = bat_match(fc_pc[c][31:17], bat_bepi[k], bat_bl[k], f_pr ? bat_vp[k] : bat_vs[k]);
        // a BAT hit that allows the fetch: PP not 00, not guarded (table 5-3)
        fc_ok[c] = fc_ok[c] | (fc_hit[c][k] && bat_pp[k] != 2'd0 && !bat_wimg[k][0]);
      end
      for (int e = 0; e < IUN; e++) begin
        fc_iu[c][e] = iu_v[e] && iu_pr[e] == f_pr && iu_pg[e] == fc_pc[c][31:12];
        fc_ok[c]    = fc_ok[c] | fc_iu[c][e];
      end
    end
  end
  wire  [2:0]  f_sel  = !redir_q ? (pt_q ? 3'd4 : 3'd0) : (redir_k_q == 2'd0) ? 3'd1 : (redir_k_q == 2'd1) ? 3'd2 : 3'd3;
  wire  [3:0]  ib_hit = fc_hit[f_sel];
  // the micro-TLB's hit chosen too, not compared after the address mux (the
  // R63 full build's ROM address path ran through that compare)
  wire  [IUN-1:0] iu_hit = fc_iu[f_sel];
  // with more than two entries the micro-TLB's page and WIMG are formed for each of the five candidates
  // beside its compare, and the address's choice (f_sel, from registers) picks one last: through iu_hit,
  // the choice and an eight-way AND-OR were in front of the I-cache's pa (an IUN = 8 spike's worst I-cache path)
  logic [4:0][19:0] iu_pa_c;
  logic [4:0][3:0]  iu_wg_c;
  always_comb
    for (int c = 0; c < 5; c++) begin
      iu_pa_c[c] = 20'd0; iu_wg_c[c] = 4'd0;
      for (int e = 0; e < IUN; e++) begin
        iu_pa_c[c] = iu_pa_c[c] | ({20{fc_iu[c][e]}} & iu_pa[e]);
        iu_wg_c[c] = iu_wg_c[c] | ({4{fc_iu[c][e]}} & iu_wimg[e]);
      end
    end
  wire         f_fast = !f_ir || fc_ok[f_sel];
  logic [14:0] ib_pa;
  logic [19:0] iu_pahi;
  logic        ib_go;
  logic [3:0]  ib_wimg, iu_wimg_s;
  always_comb begin
    ib_pa = 15'd0; iu_pahi = 20'd0; ib_go = 1'b0; ib_wimg = 4'd0; iu_wimg_s = 4'd0;
    // only a BAT that allows the fetch gives an address (a double BAT hit is a
    // programming error, 5.3: the hits are ORed)
    for (int k = 0; k < 4; k++) begin
      ib_go = ib_go | (ib_hit[k] && bat_pp[k] != 2'd0 && !bat_wimg[k][0]);
      ib_pa = ib_pa | ({15{ib_hit[k] && bat_pp[k] != 2'd0 && !bat_wimg[k][0]}} &
                       (bat_brpn[k] | {4'd0, fetch_pc[27:17] & bat_bl[k]}));
      ib_wimg = ib_wimg | ({4{ib_hit[k]}} & bat_wimg[k] & 4'b1110);   // an IBAT has no G (3.5)
    end
    if (IUN > 2) begin                                  // (formed per candidate, chosen by f_sel last: below)
      iu_pahi = iu_pa_c[f_sel]; iu_wimg_s = iu_wg_c[f_sel];
    end else
      for (int e = 0; e < IUN; e++) begin
        iu_pahi   = iu_pahi   | ({20{iu_hit[e]}} & iu_pa[e]);
        iu_wimg_s = iu_wimg_s | ({4{iu_hit[e]}} & iu_wimg[e]);
      end
  end
  // the fetch's WIMG: real mode 0011 (3.5), an IBAT's, or the micro-TLB's
  // (an untranslated request's goes nowhere: its response is not used)
  assign i_wimg = !f_ir ? 4'b0011 : ib_go ? ib_wimg : iu_wimg_s;
  // with no translation for it, physical page 0
  wire  [19:0] i_pahi = !f_ir ? fetch_pc[31:12] : {ib_pa, fetch_pc[16:12] & {5{ib_go}}} | iu_pahi;

  // the slow cycles: f_rsp_pc's translation, from registers
  wire  [31:0] isr    = isr_q;
  wire  [62:0] it0    = it0_q;
  wire  [62:0] it1    = it1_q;
  logic [1:0]  sb_pp;
  logic        sb_g;
  logic [3:0]  sb_hit, sb_wimg;
  always_comb begin
    sb_pp = 2'd0; sb_g = 1'b0; sb_wimg = 4'd0;
    for (int k = 0; k < 4; k++) begin
      sb_hit[k] = bat_match(f_rsp_pc[31:17], bat_bepi[k], bat_bl[k], f_pr ? bat_vp[k] : bat_vs[k]);
      sb_pp = sb_pp | ({2{sb_hit[k]}} & bat_pp[k]);
      sb_wimg = sb_wimg | ({4{sb_hit[k]}} & bat_wimg[k] & 4'b1110);
      sb_g  = sb_g  | (sb_hit[k] && bat_wimg[k][0]);
    end
  end
  wire         sb_any = |sb_hit;
  wire         ih0    = it0[62] && it0[61:38] == isr[23:0] && it0[37:27] == f_rsp_pc[27:17];
  wire         ih1    = it1[62] && it1[61:38] == isr[23:0] && it1[37:27] == f_rsp_pc[27:17];
  wire  [62:0] ie     = ih0 ? it0 : it1;              // a double hit takes way 0
  wire         i_key  = f_pr ? isr[29] : isr[30];     // Kp : Ks
  wire         i_tn   = isr[31] || isr[28];           // direct-store (T) or no-execute (N) segment
  // ISI (table 5-3): SRR1[3] for T, N or guarded (BAT or PTE G); SRR1[4] for
  // no read access. T and N fault before the TLB is consulted (figure 5-6).
  wire         i_s3   = sb_any ? sb_g : (i_tn || ((ih0 || ih1) && ie[2]));
  wire         i_s4   = sb_any ? (sb_pp == 2'd0) : (!i_tn && (ih0 || ih1) && i_key && ie[1:0] == 2'd0);
  wire         i_miss = !sb_any && !i_tn && !(ih0 || ih1);
  logic        sf_q;                                   // the lookup refused the fetch
  logic [19:0] sf_pa;                                  // or its RPN
  logic [3:0]  sf_wimg;                                // and WIMG
  wire         s_flt  = f_slow2 && !redir_q && sf_q;
  wire         s_ok   = f_slow2 && !redir_q && !sf_q;
  logic        ifl_miss, ifl_key;                      // the held fetch fault: ITLB miss, else ISI
  logic [1:0]  ifl_s34;                                // ISI SRR1[3], SRR1[4]
  logic [23:0] ifl_vsid;                               // ICMP's VSID

  // prediction from the arriving word
  logic [31:0] f_rsp_pc;
  wire  [5:0]  pw_op   = i_data[31:26];
  wire  [4:0]  pw_bo   = i_data[25:21];
  wire  [31:0] pw_disp = (pw_op == 6'd18) ? {{6{i_data[25]}}, i_data[25:2], 2'b00}
                                          : {{16{i_data[15]}}, i_data[15:2], 2'b00};
  // (a fault marker's word is whatever is on the bus, and may predict a
  // branch: harmless, since fetch has stopped and the marker's exception in EX
  // overrides any redirect of its own)
  // Direction (D-30), the 603e's rule: a conditional branch is resolved from
  // the committed CR and CTR when no instruction in flight writes them (the
  // queue's entries, EX, MEM: 603e 2.3.4.4 "scans the execution pipelines
  // ... if no interlock is found, the branch can be resolved immediately");
  // otherwise the static rule predicts it (PEM 4.2.4.2: S and the y bit).
  // The scan is per register, not per CR bit (a writer of any field counts),
  // which only resolves fewer branches. A word behind another in a two-word
  // answer counts that word as in flight too.
  // (declared here, before the look-ahead's scan uses them: Quartus 17 wants
  // a struct declared before its fields are named)
  pd_t         pd_w, pd_w2, q_pd, q1_pd;
  logic [17:0] q_rf;                                   // the queue head's {rS, rA, rB, sh}, a copy for the GPR file
  logic [PDW-1:0] q2_pdv, q3_pdv;
  pd_t         q2_pd, q3_pd;
  assign q2_pd = pd_t'(q2_pdv);
  assign q3_pd = pd_t'(q3_pdv);
  wire         la_crb = (q_nz && (q_pd.w_cr  || q_pd.fwcr))  || (q_g1 && (q1_pd.w_cr || q1_pd.fwcr)) ||   // (qnz)
                        (q_cnt > 3'd2 && (q2_pd.w_cr || q2_pd.fwcr)) || (q_cnt > 3'd3 && (q3_pd.w_cr || q3_pd.fwcr)) ||
                        (ex_valid && ex_w_cr) || (m.valid && m.cr_we);
  wire         la_ctb = (q_nz && q_pd.w_ctr)  || (q_g1 && q1_pd.w_ctr) ||   // (qnz)
                        (q_cnt > 3'd2 && q2_pd.w_ctr) || (q_cnt > 3'd3 && q3_pd.w_ctr) ||
                        (ex_valid && ex_w_ctr) || (m.valid && m.ctr_we);
  // resolved (r) and its direction (d) for a word w with BO bo, BI bi: a bc,
  // bclr or bcctr that is not "branch always"
  function automatic logic [1:0] la_f(input logic [31:0] w, input logic crb, input logic ctb,
                                      input logic [31:0] cr, input logic c1);
    logic [4:0] bo;
    logic cond, r, d;
    bo   = w[25:21];
    cond = w[31:26] == 6'd16 || (w[31:26] == 6'd19 && (w[10:1] == 10'd16 || (w[10:1] == 10'd528 && bo[2])));
    r    = cond && !(bo[4] && bo[2]) && (bo[4] || !crb) && (bo[2] || !ctb);
    d    = (bo[2] || (!c1 ^ bo[1])) && (bo[4] || cr[5'd31 - w[20:16]] == bo[3]);
    la_f = {r, d};
  endfunction
  wire  [1:0]  la1_f = LA ? la_f(i_data, la_crb, la_ctb, cr_q, ctr1_q) : 2'b00;
  // (btk) d's two terms as the map makes them (la1[0]~0: the CTR test; la1[0]~1: the CR bit), kept, so that the
  // BTB's kill can take a copy of pw_pred of its own (pw_pk, a fixed cell of pw_pred's last LUT: la1[1], op 16, the two
  // terms, pw_spred). pw_pred drives 37 loads (lap's g_crt sloads among them); r7stk13_s6's worst: i_data -> Mux29 ->
  // la1[0]~1 -> pw_pred~0 -> bt_kill (2.00 ns) -> p_v, -1.139 ns; s2: ... -> bt_kill (1.71 ns) -> pt_q, -0.448
  (* keep = 1 *) wire la_da = pw_bo[2] || (!ctr1_q ^ pw_bo[1]);
  (* keep = 1 *) wire la_dc = pw_bo[4] || cr_q[5'd31 - i_data[20:16]] == pw_bo[3];
  wire  [1:0]  la1 = LA ? {la1_f[1], la_da && la_dc} : 2'b00;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && la1 != la1_f) $fatal(1, "btk: la1's terms");
`endif
  logic [1:0]  dt_fq;                                  // the direction table's entry for the word arriving (DIRN)
  wire         pw_dir   = (i_data[15] ^ pw_bo[0]) ^ (DIRN != 0 && dt_fq[1]);
  wire         pw_spred = (pw_op == 6'd18) ||
                          (pw_op == 6'd16 && ((pw_bo[4] && pw_bo[2]) || pw_dir));
  wire         pw_pred = la1[1] ? (pw_op == 6'd16 && la1[0]) : pw_spred;
  wire  [31:0] pw_tgt  = (i_data[1] ? 32'd0 : f_rsp_pc) + pw_disp;
  // a word the BTB already redirected for (bq_out) makes no soft redirect of
  // its own: its check is registered (bmis_q, below)
  wire         f_soft1 = rsp_use && (pw_pred || pw_lrs) && !bq_out;
  wire         f_lra   = rsp_use && pw_lrs && !bq_out;           // (pw_pred is 0 for a bclr / bcctr)
  wire         f_soft  = f_soft1 || f_soft2;
  // bclr, or bcctr (BO[2] = 1), and the y-bit rule's taken for it (PEM 4.2.4.2)
  wire         pw_reg  = pw_op == 6'd19 && (i_data[10:1] == 10'd16 || (i_data[10:1] == 10'd528 && pw_bo[2]));
  wire         pw_rstk = la1[1] ? la1[0] : (pw_bo[4] && pw_bo[2]) || pw_bo[0];
  // LR / CTR look-ahead (LRA). Fetch keeps what the LR will be once the words it has pushed into the queue
  // have executed: lw_k 0, none of them writes the LR (since the queue was last emptied by a hard redirect),
  // so the LR is lr_q once no older writer is in EX or MEM (it commits as MEM is left); 1, the youngest writer
  // pushed is a branch with LK = 1, so the LR is its address + 4 (lw_lr, the 603e's LR rename register for a
  // branch); 2, another writer (mtlr): not known until it executes (the 603e waits; this core predicts as
  // before). The CTR is known when no writer of it is in the queue, EX or MEM (la_ctb): ctr_q. A bclr / bcctr
  // first word that branches always (BO = 1z1zz) whose target is known, with no other register prediction in
  // flight (rp_v), is a soft redirect to that target (f_lra), checked in EX as a BTB register prediction is
  // (rp_tgt, rtm). With a BTB register prediction for it, the BTB's target must be that one (bq_ok1).
  logic [1:0]  lw_k;
  logic [31:2] lw_lr;
  wire         pw_bcr  = pw_op == 6'd19 && (i_data[10:1] == 10'd16 || i_data[10:1] == 10'd528);   // bclr / bcctr, any BO
  wire         pw_lk   = (pw_op == 6'd18 || pw_op == 6'd16 || pw_bcr) && i_data[0];               // a branch with LK = 1
  wire         lr_old  = (ex_valid && ex_w_lr) || (m.valid && m.lr_we);
  wire         pw_isl  = i_data[10:1] == 10'd16;
  // (with the BTB only: its rp_v / rp_tgt carry the prediction to EX's check; one-word fetch only)
  // (only a bclr / bcctr that branches always, BO = 1z1zz: its direction needs nothing from the look-ahead's CR
  // scan, so the decision is two LUTs from the word and registers; a conditional one is predicted as before)
  wire         lr_kn   = lw_k == 2'd1 || (lw_k == 2'd0 && !lr_old);
  wire         pw_kn   = LRA && BTB && !FETCH2 && pw_reg && pw_bo[4] && pw_bo[2] && (pw_isl ? lr_kn : !la_ctb);
  wire  [31:2] pw_rt   = pw_isl ? ((lw_k == 2'd1) ? lw_lr : lr_q[31:2]) : ctr_q[31:2];
  // (plk) kept: ab12's map folded pw_lrs into its 36 readers (rp_v 5 -> 41 loads)
  (* keep = 1 *) wire pw_lrs = pw_kn && !rp_v;                           // a soft redirect if the BTB has not redirected
  // the queue's predicted bit: the static rule's, or a register branch the BTB
  // redirected for, whose word passes its check
  wire         bt_slot = FETCH2 && bt_x[22];            // the branch is the second word of its request
  wire         w_prd   = pw_pred || (bq_out && !bt_slot && bt_preg && pw_reg && pw_rstk) || (pw_lrs && !bq_out);
  // two-word fetch: the second word's prediction, from i_data2 at f_rsp_pc + 4.
  // A first word predicted taken drops the second (it is not pushed).
  logic        f_w2_q;                                 // the outstanding request asked for two words
  wire  [31:2] f_rsp4  = f_rsp_pc[31:2] + 30'd1;
  genvar crb;
  // (pwc) the sloads from pw_pc, three copies of pw_pred's last cell (u_pwc0-2, below u_pwk), ten bits each
  wire [2:0] pw_pc;
  generate
  for (crb = 2; crb < 32; crb = crb + 1) begin : g_crt
    ppc_ffs u_crt (.clk (clk), .d (pw_kn ? pw_rt[crb] : f_rsp4[crb]), .asdata (pw_tgt[crb]), .sload (pw_pc[(crb - 2) / 10]), .ena (1'b1),   // (pwc)
                   .q (cr_tgt_l[crb]));
  end
  endgenerate
`ifdef VERILATOR
  logic lap_ck = 1'b0;
  always_ff @(posedge clk) lap_ck <= 1'b1;
  always_ff @(posedge clk) if (lap_ck && !FETCH2 && cr_tgt_l != cr_tgt_f2) $fatal(1, "lap: cr_tgt_l against the select");
  always_ff @(posedge clk) if (!rst && pw_lrs && pw_pred) $fatal(1, "lap: pw_lrs with pw_pred");
`endif
  wire  [31:2] f_rsp8  = f_rsp_pc[31:2] + 30'd2;
  wire  [5:0]  pw2_op  = i_data2[31:26];
  wire  [4:0]  pw2_bo  = i_data2[25:21];
  wire  [31:0] pw2_disp = (pw2_op == 6'd18) ? {{6{i_data2[25]}}, i_data2[25:2], 2'b00}
                                            : {{16{i_data2[15]}}, i_data2[15:2], 2'b00};
  // the first word as a writer, from its raw fields: a superset of the CR and
  // CTR writers, shallow (the predecode's own bits sat behind its tables and
  // led a cached full build, i_data through la2 into the queue's bit)
  function automatic logic [1:0] w_may(input logic [31:0] w);
    logic [5:0] op;
    logic [9:0] x;
    op = w[31:26]; x = w[10:1];
    w_may[1] = op == 6'd10 || op == 6'd11 || op == 6'd13 || op == 6'd19 || op == 6'd28 || op == 6'd29 ||
               op == 6'd59 || op == 6'd63 || ((op == 6'd20 || op == 6'd21 || op == 6'd23) && w[0]) ||
               (op == 6'd31 && (w[0] || x == 10'd0 || x == 10'd32 || x == 10'd144 || x == 10'd512));
    w_may[0] = ((op == 6'd16 || op == 6'd19) && !w[23]) || (op == 6'd31 && x == 10'd467);
  endfunction
  wire  [1:0]  w1_may = w_may(i_data);
  wire  [1:0]  la2 = (LA && FETCH2) ? la_f(i_data2, la_crb || w1_may[1], la_ctb || w1_may[0], cr_q, ctr1_q) : 2'b00;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && rsp_use && !f_fpend && (((pd_w.w_cr || pd_w.fwcr) && !w1_may[1]) || (pd_w.w_ctr && !w1_may[0])))
      $fatal(1, "w_may misses a CR or CTR writer: %08X", i_data);
`endif
  wire         pw2_spred = (pw2_op == 6'd18) ||
                           (pw2_op == 6'd16 && ((pw2_bo[4] && pw2_bo[2]) || (i_data2[15] ^ pw2_bo[0])));
  wire         pw2_pred = FETCH2 && (la2[1] ? (pw2_op == 6'd16 && la2[0]) : pw2_spred);
  wire  [31:0] pw2_tgt  = (i_data2[1] ? 32'd0 : {f_rsp4, 2'b00}) + pw2_disp;
  wire         pw2_reg  = pw2_op == 6'd19 && (i_data2[10:1] == 10'd16 || (i_data2[10:1] == 10'd528 && pw2_bo[2]));
  wire         pw2_rstk = la2[1] ? la2[0] : (pw2_bo[4] && pw2_bo[2]) || pw2_bo[0];
  wire         w2_in    = FETCH2 && f_w2_q;            // the answer has a second word
  wire         f_soft2  = rsp_use && w2_in && !pw_pred && pw2_pred && !bq_out;
  function automatic logic [63:0] pk_mask();               // i = {0, pw_spred, la_dc, la_da, op16, la1[1]}
    for (int n = 0; n < 64; n++) pk_mask[n] = n[0] ? (n[1] && n[2] && n[3]) : n[4];
  endfunction
  localparam logic [63:0] PK_M = pk_mask();
  wire         pw_pk;
  ppc_lut6 #(.M (PK_M)) u_pwk (.i ({1'b0, pw_spred, la_dc, la_da, pw_op == 6'd16, la1[1]}), .o (pw_pk));
  // (pwc) g_crt's three sload copies of pw_pred (u_pwk's cell): pw_pred~0's 30-load hop to them goes
  ppc_lut6 #(.M (PK_M)) u_pwc0 (.i ({1'b0, pw_spred, la_dc, la_da, pw_op == 6'd16, la1[1]}), .o (pw_pc[0]));   // (pwc)
  ppc_lut6 #(.M (PK_M)) u_pwc1 (.i ({1'b0, pw_spred, la_dc, la_da, pw_op == 6'd16, la1[1]}), .o (pw_pc[1]));   // (pwc)
  ppc_lut6 #(.M (PK_M)) u_pwc2 (.i ({1'b0, pw_spred, la_dc, la_da, pw_op == 6'd16, la1[1]}), .o (pw_pc[2]));   // (pwc)
  wire         f_softk = (rsp_use && (pw_pk || pw_lrs) && !bq_out) || (rsp_use && w2_in && !pw_pk && pw2_pred && !bq_out);
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && LA && (pw_pk != pw_pred || f_softk != f_soft)) $fatal(1, "btk: pw_pk");
  always_ff @(posedge clk) if (pw_pc != {3{pw_pred}}) $fatal(1, "pwc: pw_pc against pw_pred");   // (pwc) every cycle, in reset too
`endif
  wire         w2_prd   = pw2_pred || (bq_out && bt_slot && bt_preg && pw2_reg && pw2_rstk);

  // A fetch goes out (f_issue) as without translation, except while
  // translating and on the cycle its untranslated response comes back (the
  // address is fetched again after). A fault in the slow cycles stands for a
  // request (its response is the marker, next cycle). None goes out on a fault
  // response's cycle, so the held fault is never overwritten before its marker
  // is in the queue.
  // (an answer counts as two words if two were asked for, pushed or not)
  wire  [2:0] f_nin  = {1'b0, rsp_use && w2_in, rsp_use && !w2_in};
  wire  f_issue = !rst && !f_stall && !f_fpend && !f_slow && !f_slow2 && !rsp_xm && (!f_out || rsp) &&
                  (redir_hard_q || ({1'b0, q_cnt} + {1'b0, f_nin} < 4'd4));
  wire  f_room2 = {1'b0, q_cnt} + {1'b0, f_nin} < 4'd3;
  assign i_addr = {i_pahi, fetch_pc[11:0]};
  assign i_eix  = fetch_pc[12];
  assign i_req  = f_issue;
  assign i_xm   = f_xm;                                // (xmd2)
  // i_seq: the request follows the previous one at + 4, both translated at
  // once (a request that went untranslated, f_xm, is fetched again from a
  // redirect-like reload, s_ok, which is never sequential)
  // (the translation part is f_xm's: a request that went out translated
  // has f_xm = 0, so f_fast drives one register, not two)
  logic f_sq;
  assign i_seq  = !redir_q && !pt_q && f_sq && !f_xm;
  always_ff @(posedge clk)
    if (rst)                         f_sq <= 1'b0;
    else if (f_issue)                f_sq <= 1'b1;
    else if (redir_q || s_ok || s_flt) f_sq <= 1'b0;

  // micro-TLB invalidation (UTS). An entry for page p (EA[0-19]) holds what the TLB set p's EA[15-19]
  // and segment register EA[0-3] gave (5.4.3: the TLBs are indexed by EA[15-19]). tlbie invalidates both
  // ways of one set and tlbld / tlbli load one entry of one set, of one TLB (603e 5.4.3.2, 2.3.8,
  // 5.5.2.2.2); mtsr / mtsrin change one segment register. Only the entries of that set (tlbie, and the
  // load of this side's TLB) or of that segment are then emptied; the others still hold what the TLB and
  // the segment registers give, as the 603e's other TLB entries stay valid. A BAT write empties all.
  // (R140: from registers, m_dvok last)
  (* keep = 1 *) wire iu_clr_e = m_okm && (m_bat || (!UTS && (m.srw || m.tlbie || m.tlbl)));   // (duk)
  (* keep = 1 *) wire iu_sel_e = UTS && m_okm && (m.srw || m.tlbie || (m.tlbl && m.insn[6]));   // (duk)
  wire  iu_clr  = iu_clr_e && m_dvok;
  wire  iu_sel  = iu_sel_e && m_dvok;
  always_ff @(posedge clk) begin
    if (rst) begin
      f_fpend <= 1'b0;
      f_stall <= 1'b0;
      f_xm    <= 1'b0;
      f_slow  <= 1'b0;
      f_slow2 <= 1'b0;
      iu_v    <= '0;
      iu_nx   <= '0;
    end else begin
      f_fpend <= s_flt;
      if (f_issue)    f_xm <= !f_fast;
      else if (s_flt) f_xm <= 1'b0;                     // the marker's response is used
      // (an ITLB write on the edge into it: read again, unless a redirect drops the lookup, as f_slow2 does.
      // A tlbie's or tlbli's resync brings its ITLB write (itw_q) and its redirect (redir_q) in the same
      // cycle: reading again then kept the old fetch's lookup alive past the redirect, and its outcome, an
      // ITLB miss marker or a refetch, took the place of the instructions after the tlbie; R183)
      f_slow  <= rsp_xm || (f_slow && itw_q && !redir_q);
      f_slow2 <= f_slow && !itw_q && !redir_q;
      if (redir_hard_q)                  f_stall <= 1'b0;
      else if (rsp_use && f_fpend)       f_stall <= 1'b1;
      if (iu_clr) iu_v <= '0;
      else if (iu_sel) begin                            // (a fill in this cycle is dropped: it is refetched)
        for (int e = 0; e < IUN; e++)
          if (m.srw ? iu_pg[e][19:16] == m.ya[19:16] : iu_pg[e][4:0] == m.ya[4:0]) iu_v[e] <= 1'b0;
      end else if (s_ok) begin
        iu_v[iu_ix]    <= 1'b1;
        iu_pg[iu_ix]   <= f_rsp_pc[31:12];
        iu_pa[iu_ix]   <= sf_pa;
        iu_pr[iu_ix]   <= f_pr;
        iu_wimg[iu_ix] <= sf_wimg;
        iu_nx          <= (IUN > 2) ? IUW'(iu_nx + 1'b1) : IUW'({1'b0, !iu_nx[0]});
      end
    end
    if (f_slow) begin
      sf_q     <= i_s3 || i_s4 || i_miss;
      sf_pa    <= ie[26:7];
      sf_wimg  <= sb_any ? sb_wimg : ie[5:2];
      ifl_miss <= i_miss;
      ifl_s34  <= {i_s3, i_s4};
      ifl_vsid <= isr[23:0];
      ifl_key  <= i_key;
    end
  end
`ifdef VERILATOR
  // (R183) a slow translation never acts (s_ok, s_flt) for a fetch older than a redirect met while it ran
  logic fs_stale;
  always_ff @(posedge clk)
    if (rst || rsp_xm) fs_stale <= 1'b0;
    else if (redir_q && (f_slow || f_slow2)) fs_stale <= 1'b1;
  always_ff @(posedge clk)
    if (!rst && fs_stale && (s_ok || s_flt)) $fatal(1, "fetch's slow translation of %08X acts after a redirect", f_rsp_pc);
`endif

  always_ff @(posedge clk) begin
    if (rst) begin
      f_pc         <= RESET_PC;
      f_out        <= 1'b0;
      f_discard    <= 1'b0;
      redir_q      <= 1'b0;
      redir_hard_q <= 1'b0;
    end else begin
      // (a failed check made in the cycle of a hard redirect is dropped here,
      // a cycle on, so EX's late decision does not reach bmis_q)
      redir_q      <= rdf_x || f_soft || (bmis_q && !redir_hard_q);
      redir_hard_q <= rdf_x;
      // the candidates load every cycle; only the 2-bit choice waits on the
      // redirect decision (R23 timing). A failed BTB check's redirect is a
      // soft one, its address loaded from a register (cr_tgt_q).
      redir_a_q    <= redirect_pc;
      redir_b_q    <= redirect_pc_b;
      // (lap) with one-word fetch pw_pred is not a term: pw_lrs needs a bclr / bcctr (pw_kn: pw_reg, opcode 19)
      // and pw_pred a b / bc (16, 18), so !pw_pred && pw_lrs is pw_lrs, and the last choice is pw_tgt either way.
      // cmb2_s2: i_data -> Equal81 -> cond -> la1[1] -> pw_pred (38 loads) -> redir_s_q~0 -> redir_s_q~15 -> redir_s_q, -0.726
      redir_s_q    <= bmis_q ? {cr_tgt_q, 2'b00} : FETCH2 ? ((LRA && !pw_pred && pw_lrs) ? {pw_rt, 2'b00} : pw_pred ? pw_tgt : pw2_tgt) :
                                                  (LRA && pw_lrs) ? {pw_rt, 2'b00} : pw_tgt;
      redir_k_q    <= rdk_x;
      if (f_issue)      f_pc <= fetch_pc + (i_w2 ? 32'd8 : 32'd4);
      else if (redir_q) f_pc <= redir_pc_q;
      else if (s_ok)    f_pc <= f_rsp_pc;              // fetch it again, now translated
      if (redir_q) begin
        f_out     <= f_issue || (f_out && !i_vld);
        f_discard <= f_out && !i_vld;                // an older request still in flight
      end else begin
        if (rsp) begin
          f_out     <= 1'b0;
          f_discard <= 1'b0;
        end
        if (f_issue || s_flt) f_out <= 1'b1;
      end
    end
  end

  // the LR look-ahead's state, by the words pushed (LRA, above)
  always_ff @(posedge clk)
    if (rst || redir_hard_q) lw_k <= 2'd0;
    else if (rsp_use && !f_fpend) begin
      if (pw_lk) begin lw_k <= 2'd1; lw_lr <= f_rsp4; end
      else if (pd_w.w_lr) lw_k <= 2'd2;
    end
`ifdef R104_CHECK
  // every LR writer the predecode names is a branch with LK = 1 or not, and pw_lk names only LR writers
  always_ff @(posedge clk)
    if (!rst && LRA && rsp_use && !f_fpend && pw_lk && !pd_w.w_lr) $fatal(1, "LRA: a branch with LK = 1 the predecode does not mark as an LR writer");
`endif

  // Queue writes go to the slot after the live entries, counted before any pop.
  logic [31:0] q_hi, q_hp;
  logic        q_hd;
  always_ff @(posedge clk) if (f_issue) f_rsp_pc <= fetch_pc;
  // the outstanding request: two words; the one before it was two; it was
  // sequential (the BTB's key for a branch in it is the request before)
  logic        rq_pp_q, rq_sq_q;
  always_ff @(posedge clk) begin
    if (rst || s_flt) f_w2_q <= 1'b0;                   // (a fault marker is one word)
    else if (f_issue) f_w2_q <= i_w2;
    if (f_issue) begin
      rq_pp_q <= f_w2_q;
      rq_sq_q <= i_seq;
    end
  end
  wire  [31:2] f_rkey = f_rsp_pc[31:2] - (rq_pp_q ? 30'd2 : 30'd1);

  // ---------------------------------------------------------------- BTB
  // (see "BTB" above). b_go: B's request goes out now, with the pre-read;
  // t_go: T's. A register prediction waits while another is in flight.
  // With two-word fetch an entry also says which word of B's request is the
  // branch (bt_slot): the first, and that request asks for one word; the
  // second, and it must be a two-word request, or the prediction is dropped.
  logic        bt_kill;
  wire         bt_use = bt_pv && !(bt_preg && rp_v);
  // (never across a line, so never across a page: the second word is
  // translated with the first; the cache does not offer it there anyway)
  wire         w2_can = FETCH2 && i_two && i_seq && f_room2 && fetch_pc[4:2] != 3'd7;   // this request may ask for two
  // the entry also holds the size of its key request (one or two words): the
  // request after the key is then the one the entry was written for, so the
  // slot means the same word. f_w2_q is the key request's size while B's
  // request is still to go (no request goes out in between).
  wire         bt_xok = !FETCH2 || bt_x[23] == f_w2_q;
  wire         b_ok   = bt_use && bt_xok && !pt_q && !redir_q && (!bt_slot || w2_can);
  wire         b_go   = f_issue && b_ok;
  wire         t_go   = f_issue && pt_q && !redir_q;
  assign i_w2   = w2_can && !(b_ok && !bt_slot);
  assign i_pv   = b_go;
  // (ptx) i_pvk is b_ok but for i_req, pt_q and redir_q. The I-cache reads it only in ia_r's select under sq_a,
  // which needs i_seq, so !pt_q && !redir_q hold there and the index is the same every cycle (checked below). As b_ok
  // it put pt_q two LUTs ahead of ia_r (r19s4_s3: pt_q -> pre_take~0 (b_ok) -> comb~58 (b_ok && ia_pr) -> ia_r -> ia_g
  // -> ia_j -> rd_w2 -> the M10K address, 6 levels, -0.889 ns, 38 endpoints); pt_q now reaches ia_r through sq_a only.
  assign i_pvk  = bt_use && bt_xok && (!bt_slot || w2_can);
`ifdef VERILATOR
      always_ff @(posedge clk) if (!rst) begin
        if (i_seq && i_pvk != b_ok) $fatal(1, "r20 ptx: i_pvk against b_ok under i_seq");
        if (i_pv != (i_req && i_pvk && !pt_q && !redir_q)) $fatal(1, "r20 ptx: i_pv against i_req && i_pvk");
      end
`endif
  assign i_pidx = bt_tgt[12:2];
  assign i_pway = bt_x[1:0];
  assign i_ppa  = bt_x[21:2];
  assign i_pre  = pt_q && !redir_q;
  // any change of stream drops a prediction (and one whose slot cannot be met)
  // (a hard redirect kills from its registered copy, a cycle on: until then
  // b_go and t_go wait on redir_q, and EX's late decision stays off these)
  assign bt_kill = redir_hard_q || f_softk || bmis_q || s_ok || s_flt || rsp_xm || (bt_pv && bt_preg && rp_v) ||
                   (f_issue && bt_use && !pt_q && !redir_q && bt_slot && !w2_can) || (bt_pv && !pt_q && !bt_xok);
  // B's check, from its word: a branch the rule predicts taken to T (pw_tgt
  // is T's adder, the compare goes to one register), or for a register entry
  // a bclr / bcctr the y-bit rule predicts taken; in the second slot, with a
  // first word that predicts nothing
  // (pw_rt == bt_tgt as the three registers' compares, the word's LR / CTR select choosing last: the select from
  // i_data's XO compare ran in front of the 30-bit compare into bmis_q, the design's worst path at 120 MHz in
  // tz3_base_s3; tclose3)
  wire         bq_rteq  = pw_isl ? ((lw_k == 2'd1) ? (lw_lr == bt_tgt) : (lr_q[31:2] == bt_tgt)) : (ctr_q[31:2] == bt_tgt);
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && bq_rteq != (pw_rt == bt_tgt)) $fatal(1, "ppc_core: bq_rteq");
`endif
  wire         bq_ok1 = bt_preg ? (pw_reg && pw_rstk && (!pw_kn || bq_rteq)) : (pw_pred && pw_tgt[31:2] == bt_tgt);
  wire         bq_ok2 = w2_in && !pw_pred && (bt_preg ? (pw2_reg && pw2_rstk) : (pw2_pred && pw2_tgt[31:2] == bt_tgt));
  wire         bq_ok  = bt_slot ? bq_ok2 : bq_ok1;
  logic        bmr_q;                                  // the failed check was a register entry's
  logic        cr_lrk_q;                               // ... and the word's target is known (LRA): a register prediction to it
  logic        al_lr1;                                 // LRA: the soft redirect was a bclr / bcctr's (a register entry)
  logic        rp_lq;                                  // LRA: the register prediction in flight is the look-ahead's
  logic        cr_pred_q;                              // ... and a word predicts taken (to cr_tgt_q)
  logic        cr_slot_q, cr_sq_q, cr_pp_q;            // ... which word; its request was sequential; the key's size
  logic [31:2] cr_key_q;                               // ... the key of B's request (the one before it)
  // the BTB's writes: an allocation as a redirect target's first word
  // arrives; an invalidation for a stale entry. Keys are the request before
  // the branch's (the word before it with one word a request).
  logic        al_v, al_reg, al_slot, al_pp;
  logic        al_sq, al_s2q;                          // a soft redirect last cycle; for the second word
  logic        al_pp1, al_sv1;                         // ... and its key, registered every cycle
  logic [31:2] al_k1;
  logic [31:2] al_key;
  logic        rx_q, rt_q;                             // last cycle: EX redirected for a taken bclr / bcctr
                                                       // the rule predicts taken; MEM refetched (rtm)
  logic [31:2] rx_key_q;                               // the key of the last uop to leave EX
  logic        rx_slot_q, rx_kv_q, rx_pp_q;
  wire         bw_al  = rsp_use && al_v;
  wire         bw_inv = bmis_q && !cr_pred_q;
  wire  [31:2] bw_key = bw_inv ? cr_key_q : al_key;
  wire         bt_flush = m_okn && m_dvok && (m.srw || m.tlbie || (m.tlbl && m.insn[6]) || m_bat);   // (duk2)
  // the address the coming request is expected to carry, so its entry is out
  // when it goes: after a soft redirect, B's request or a failed check, their
  // target; else the next sequential one. A wrong guess only misses a lookup
  // (the BTB compares the request's address, CURPC). A hard redirect's
  // target is not known in time, so the request after one is not looked up.
  // A soft redirect's target (SOFTLU = 1) is presented on the static rule's
  // guess, not on the look-ahead's direction: with the look-ahead's CR select
  // in it, the arriving word into the table's address led the first cached
  // full build (-0.44 ns). A wrong guess only misses the lookup.
  wire         g_soft1 = rsp_use && pw_spred && !bq_out;
  wire         g_soft  = g_soft1 || (rsp_use && w2_in && !pw_spred && pw2_spred && !bq_out);
  wire  [31:2] bt_rd = (SOFTLU && g_soft) ? (g_soft1 ? pw_tgt[31:2] : pw2_tgt[31:2]) : bmis_q ? cr_tgt_q :
                       (b_go || (pt_q && !f_issue)) ? bt_tgt :
                       f_issue ? fetch_pc[31:2] + (i_w2 ? 30'd2 : 30'd1) : redir_q ? redir_pc_q[31:2] :
                       s_ok ? f_rsp_pc[31:2] : f_pc[31:2];
  assign ev_btb = {bw_al, rt_q && redir_hard_q, bmis_q, t_go};
  genvar bce;
  generate
    if (BTB) begin : g_btb
      assign cr_tgt_q = FETCH2 ? cr_tgt_f2 : cr_tgt_l;    // (lap)
      // the request's address against the lookup's (the BTB's CURPC compare), made for each of fetch's
      // five candidates and chosen by f_sel as the address is: redir_a_q through fetch_pc's mux and the
      // 30-bit compare into the prediction's enables was -0.57 ns at 100 MHz (study R104)
      logic [31:2] bt_rdq;
      always_ff @(posedge clk) bt_rdq <= bt_rd;
      // (kept: without it synthesis shared one compare behind the candidates' mux again)
      (* keep = 1 *) wire [4:0] bt_ceq;
      for (bce = 0; bce < 5; bce++) begin : g_bceq
        assign bt_ceq[bce] = fc_pc[bce][31:2] == bt_rdq;
      end
      // bt_ceq[f_sel] as the candidates' compares each gated by its select (f_sel's decode, from
      // registers) and ORed in pairs, so the BTB's capture takes them at its last LUT (c0_s3: redir_a_q -> Equal100 ->
      // bt_ceq -> Mux30 -> cap_h's three LUTs -> p_x, -1.187 ns at 100 MHz)
      (* keep = 1 *) wire bt_g01 = (f_sel == 3'd0 && bt_ceq[0]) || (f_sel == 3'd1 && bt_ceq[1]);
      (* keep = 1 *) wire bt_g23 = (f_sel == 3'd2 && bt_ceq[2]) || (f_sel == 3'd3 && bt_ceq[3]);
      (* keep = 1 *) wire bt_g4  = f_sel == 3'd4 && bt_ceq[4];
      wire bt_ceg = bt_g01 || bt_g23 || bt_g4;
`ifdef VERILATOR
      always_ff @(posedge clk) if (!rst && bt_ceg != bt_ceq[f_sel]) $fatal(1, "bt_ceq[f_sel] by its pairs");
`endif
      ppc_btb #(.N (BTB_N), .XW (24), .STYLE (0), .CURPC (1'b1), .CUREQ (1'b1), .TD (2)) u_btb (
        .clk (clk), .rst (rst),
        .rd_pc (bt_rd),
        .ctx ({f_ir, f_pr}),
        .cap (f_issue), .cur_pc (fetch_pc[31:2]), .cur_eq (bt_ceg),
        .p_v (bt_pv), .p_tgt (bt_tgt), .p_reg (bt_preg), .p_x (bt_x),
        .p_take (t_go), .kill (bt_kill),
        .w_en (bw_al || bw_inv), .w_v (bw_al), .w_pc (bw_key), .w_ctx ({f_ir, f_pr}), .w_reg (al_reg),
        .w_tgt (f_rsp_pc[31:2]), .w_x ({FETCH2 && al_pp, al_slot, i_arr ? i_pa : 20'hF00FF, i_way}),
        .flush (bt_flush), .busy ()
      );
      // (rpv) rp_v's EX clear from the hold's parts (a bclr / bcctr raises none of mis_hold, md_wait, qh_a),
      // and its next value one cell: ab2 s6's wb_sp1 -> m_vdw -> hx_b -> comb~97 -> ex_adv~0 -> rp_v~0 -> rp_v~2, -0.658 ns
      (* keep = 1 *) wire rpv_b = ex_valid && ex_u.op == OP_BRANCH && ex_pred && (ex_u.bkind == BR_BCLR || ex_u.bkind == BR_BCCTR);
      (* keep = 1 *) wire rpv_s = (t_go && bt_preg) || (LRA && f_lra) || (LRA && bmis_q && bmr_q && cr_lrk_q);
      wire rpv_c, rpv_n;
      // masks: u_rpc i = {1'b0, 1'b0, ser_wait_q, qh_b, qh_r, rpv_b}: rpv_b && none of the three; u_rpn i = {redir_hard_q,
      // rpv_s, bmis_q, bmr_q, rp_v, rpv_c}: redir_hard_q ? 0 : rpv_s ? 1 : (bmis_q && bmr_q) || rpv_c ? 0 : rp_v
      localparam logic [63:0] RPC_M = 64'h0002_0002_0002_0002, RPN_M = 64'h0000_0000_FFFF_0444;
      ppc_lut6 #(.M (RPC_M)) u_rpc (.i ({1'b0, 1'b0, ser_wait_q, qh_b, qh_r, rpv_b}), .o (rpv_c));
      ppc_lut6 #(.M (RPN_M)) u_rpn (.i ({redir_hard_q, rpv_s, bmis_q, bmr_q, rp_v, rpv_c}), .o (rpv_n));
`ifdef VERILATOR
      always_ff @(posedge clk) if (!rst) begin
        if (rpv_c != (ex_adv && ex_u.op == OP_BRANCH && ex_pred && (ex_u.bkind == BR_BCLR || ex_u.bkind == BR_BCCTR)))
          $fatal(1, "rpv: rp_v's EX clear by the hold's parts");
        if (rpv_n != (redir_hard_q ? 1'b0 : (t_go && bt_preg) ? 1'b1 : (LRA && f_lra) ? 1'b1 :
                      (LRA && bmis_q && bmr_q && cr_lrk_q) ? 1'b1 :
                      ((bmis_q && bmr_q) || (ex_adv && ex_u.op == OP_BRANCH && ex_pred &&
                                             (ex_u.bkind == BR_BCLR || ex_u.bkind == BR_BCCTR))) ? 1'b0 : rp_v))
          $fatal(1, "rpv: rp_v's next value");
      end
`endif
      always_ff @(posedge clk) begin
        if (rst || bt_kill) pt_q <= 1'b0;
        else if (b_go)      pt_q <= 1'b1;
        else if (t_go)      pt_q <= 1'b0;
        if (rst || bt_kill) bq_out <= 1'b0;
        else if (f_issue)   bq_out <= b_go;
        // (a hard redirect in the same cycle discards B's word: its
        // correction is dropped at redir_q, below)
        bmis_q    <= rsp_use && bq_out && !bq_ok && !rst;
        bmr_q     <= bt_preg;
        cr_pred_q <= pw_pred || (w2_in && pw2_pred) || pw_kn;
        cr_lrk_q  <= pw_kn;
        cr_slot_q <= !pw_pred;
        cr_tgt_f2 <= pw_pred ? pw_tgt[31:2] : pw_kn ? pw_rt : (w2_in && pw2_pred) ? pw2_tgt[31:2] : w2_in ? f_rsp8 : f_rsp4;
        cr_key_q  <= f_rkey;
        cr_sq_q   <= rq_sq_q;
        cr_pp_q   <= rq_pp_q;
        // the register prediction in flight: from T's request until the
        // branch leaves EX (its target is checked there), or its word fails
        // (rpv) the if-chain as one cell, u_rpn (above)
        if (rst) rp_v <= 1'b0;
        else     rp_v <= rpv_n;
        if (rst || redir_hard_q || t_go) rp_lq <= 1'b0;
        else if (LRA && (f_lra || (bmis_q && bmr_q && cr_lrk_q))) rp_lq <= 1'b1;
        if (t_go) rp_tgt <= bt_tgt;
        else if (LRA && f_lra) rp_tgt <= pw_rt;
        else if (LRA && bmis_q && bmr_q && cr_lrk_q) rp_tgt <= cr_tgt_q;
        // allocation. The key of the last uop to leave EX is kept until another
        // leaves (a MEM refetch, rt_q, uses it too: nothing younger leaves EX
        // past a uop MEM kills)
        rx_q    <= ex_adv && ex_u.op == OP_BRANCH && !ex_xcm && (ex_u.bkind == BR_BCLR || ex_u.bkind == BR_BCCTR) &&
                   ((ex_u.bo[4] && ex_u.bo[2]) || ex_u.bo[0]);
        if (ex_adv && !m_kp) begin
          rx_key_q  <= ex_u.pc[31:2] - {29'd0, ex_bk[2]} - (ex_bk[1] ? 30'd2 : 30'd1);
          rx_slot_q <= ex_bk[2];
          rx_kv_q   <= ex_bk[0];
          rx_pp_q   <= ex_bk[1];
        end
        rt_q    <= m_kill && m.rtm;
        al_sq   <= f_soft && !rst;
        al_lr1  <= LRA && f_lra;
        al_s2q  <= !f_soft1;
        al_k1   <= f_rkey;
        al_pp1  <= rq_pp_q;
        al_sv1  <= rq_sq_q;
        if (rst) al_v <= 1'b0;
        else if (redir_hard_q) begin
          al_v    <= ((redir_k_q == 2'd0 && rx_q) || (redir_k_q == 2'd1 && rt_q)) && rx_kv_q;
          al_key  <= rx_key_q;
          al_slot <= rx_slot_q;
          al_pp   <= rx_pp_q;
          al_reg  <= 1'b1;
        end else if (al_sq) begin                            // a soft redirect last cycle: its key
          al_v    <= al_sv1;                                 // was registered then (a request may
          al_key  <= al_k1;                                  // have gone out since)
          al_slot <= al_s2q;
          al_pp   <= al_pp1;
          al_reg  <= al_lr1;                                 // (LRA: a register entry for a bclr / bcctr)
        end else if (bmis_q) begin
          al_v    <= cr_pred_q && cr_sq_q;
          al_key  <= cr_key_q;
          al_slot <= cr_slot_q;
          al_pp   <= cr_pp_q;
          al_reg  <= LRA && cr_lrk_q;
        end else if (rsp_use) al_v <= 1'b0;
      end
`ifdef VERILATOR
      always_ff @(posedge clk)
        if ($test$plusargs("btbdbg") && (f_issue || rsp || bmis_q || redirect_f))
          $display("  f: iss %b pc %h w2 %b b_go %b t_go %b pt %b rq %b k %0d | rsp %b use %b w %h %h @%h two %b bq %b ok %b soft %b | bmis %b hard %b | bt %b %h reg %b sl %b rd %h",
                   f_issue, fetch_pc, i_w2, b_go, t_go, pt_q, redir_q, redir_k_q, rsp, rsp_use, i_data, i_data2, f_rsp_pc, w2_in, bq_out, bq_ok, f_soft,
                   bmis_q, redirect_f, bt_pv, {bt_tgt, 2'b0}, bt_preg, bt_slot, {bt_rd, 2'b0});
`endif
    end else begin : g_nobtb
      assign bt_pv = 1'b0; assign bt_preg = 1'b0; assign bt_tgt = '0; assign bt_x = '0;
      assign pt_q = 1'b0; assign bq_out = 1'b0; assign bmis_q = 1'b0; assign cr_tgt_q = '0;
      assign rp_v = 1'b0; assign rp_tgt = '0;
      assign cr_lrk_q = 1'b0; assign al_lr1 = 1'b0; assign rp_lq = 1'b0;
      assign bmr_q = 1'b0; assign cr_pred_q = 1'b0; assign cr_slot_q = 1'b0; assign cr_sq_q = 1'b0; assign cr_key_q = '0;
      assign cr_pp_q = 1'b0;
      assign al_v = 1'b0; assign al_reg = 1'b0; assign al_slot = 1'b0; assign al_key = '0; assign al_pp = 1'b0;
      assign al_sq = 1'b0; assign al_s2q = 1'b0; assign al_pp1 = 1'b0; assign al_sv1 = 1'b0; assign al_k1 = '0;
      assign rx_q = 1'b0; assign rt_q = 1'b0; assign rx_key_q = '0; assign rx_slot_q = 1'b0; assign rx_kv_q = 1'b0;
      assign rx_pp_q = 1'b0;
    end
  endgenerate

  // Predecode as the word arrives, so the queue's pop needs no decoder (R23
  // timing): which of rA, rB, rS the first uop reads, and how it cracks
  // (0 single uop, 1 update form, 2 lmw / stmw). A second decoder instance;
  // all but these few outputs are trimmed. Everything else ID hands to EX
  // that does not change between a cracked instruction's uops comes from here
  // too: the operand capture's selects, the immediate's form, the result
  // select and truth table, the special registers written, the CR writer's
  // kind, the SPR number's decode and the move-from source. Each was four or
  // five LUT levels of the decoder in front of an EX register (R23 timing).
  logic [31:0] q1_hi;                                  // queue entry 1: the head after a pop
  // the predecode (ppc_pdw.sv): the arriving word's fields for the queue
  ppc_pdw #(.F1S (F1S), .F1C (F1C)) u_pdw (.clk (clk), .rst (rst), .w (i_data), .wp (IDP ? i_dpd : i_data), .wp2 (IDP ? i_dpd2 : i_data), .tg (f_tg), .mark (f_fpend), .pd (pd_w));
  // the second word of a two-word answer (never a fault marker)
  generate
    if (FETCH2) begin : g_pdw2
      ppc_pdw #(.F1S (F1S), .F1C (F1C)) u_pdw2 (.clk (clk), .rst (rst), .w (i_data2), .wp (i_data2), .wp2 (i_data2), .tg (f_tg), .mark (1'b0), .pd (pd_w2));
    end else begin : g_nopdw2
      assign pd_w2 = '0;
    end
  endgenerate

  // the pop, one copy for each half of queue entries 0 and 1 (ppc_fetchq:
  // entries 2 and 3 do not move on a pop), from a copy of EX's hold of its
  // own (q_hold, below): ex_hold drives some 700 enables across the core, and
  // the queue's pop was behind that net
  logic q_hold;
  wire  q_take = id_valid && !q_hold && !load_use && !fp_haz && id_last;
  wire q_pop0;                                       // (lup) a cell, below
  wire q_pop1;
  wire q_pop2;
  wire q_pop3;
  // (g4b) four more copies: the queue's entries 0 and 1 in quarters, one copy each (g1_s2: ex_valid ->
  // load_use -> q_take -> q_pop1 -> h0's half (96 loads) 2.34 ns, -1.596 ns at 100 MHz)
  wire q_pop4;
  wire q_pop5;
  wire q_pop6;
  wire q_pop7;
  wire [7:0] q_pop = {q_pop7, q_pop6, q_pop5, q_pop4, q_pop3, q_pop2, q_pop1, q_pop0};
  wire [3:0] q_pen;                                  // (qen) entry 0's enables, cells below
  wire       q_o0;                                   // the queue's o[0] (empty)
  wire [3:0] q_pe1, q_ps1;                          // (q1e) entry 1's enables / selects, cells below
  wire       q_o1, q_o2;                            // the queue's o[1], o[2]
  // the key bits go with each word (pd_t's bslot, bpp, bsq)
  pd_t pd_w1, pd_w2f;
  always_comb begin
    pd_w1 = pd_w;   pd_w1.bslot  = 1'b0; pd_w1.bpp  = FETCH2 && rq_pp_q; pd_w1.bsq  = rq_sq_q; pd_w1.lar  = la1[1] && (pw_op == 6'd16 || !la1[0] || (bq_out && !bt_slot && bt_preg)); pd_w1.dv = dt_fq;
    pd_w2f = pd_w2; pd_w2f.bslot = 1'b1; pd_w2f.bpp = FETCH2 && rq_pp_q; pd_w2f.bsq = rq_sq_q; pd_w2f.lar = la2[1] && (pw2_op == 6'd16 || !la2[0] || (bq_out && bt_slot && bt_preg));
  end
  ppc_fetchq #(.PDW (PDW), .F2 (FETCH2), .NPOP (8), .PEN (1'b1), .P1E (1'b1)) u_q (
    .clk (clk), .clear (rst || redir_hard_q), .we (rsp_use && !redir_hard_q),
    .w_insn (i_data), .w_pc (f_rsp_pc), .w_pred (w_prd), .w_pd (pd_w1),
    .we2 (rsp_use && w2_in && !pw_pred && !redir_hard_q),
    .w2_insn (i_data2), .w2_pc ({f_rsp4, 2'b00}), .w2_pred (w2_prd), .w2_pd (pd_w2f),
    .pop (q_pop), .pen (q_pen), .o0 (q_o0), .pe1 (q_pe1), .ps1 (q_ps1), .o1 (q_o1), .o2 (q_o2), .count (q_cnt), .nz (q_nz), .g1 (q_g1),
    .r_insn (q_hi), .r_pc (q_hp), .r_pred (q_hd), .r_pd (q_pd),
    .r1_insn (q1_hi), .r1_pd (q1_pd), .r2_pd (q2_pdv), .r3_pd (q3_pdv), .r_rf (q_rf)
  );

  // ==================================================================== decode
  logic [4:0]  id_step;
  uop_t        id_u;
  wire         id_valid = q_nz && !redir_hard_q;     // (qnz) was q_cnt != 0
  wire         id_pred  = q_hd;
  logic        ex_pred;

  ppc_decode u_dec (
    .insn (q_hi),
    .pc   (q_hp),
    .step (id_step),
    .pr   (msr_q[MSR_PR]),                            // committed: every MSR write redirects
    .u    (id_u)
  );

  // load-use: a load in EX or MEM writes a register this uop reads (its data
  // reaches the forward only in WB). From the predecode and the raw fields,
  // not the decoder; every uop of a cracked instruction reads the registers
  // its first does, with rS counted for stmw (id_rs), so lmw and stmw run a
  // word a cycle. mfsr / mfsrin count as loads in EX only: their result is
  // formed as EX is left, and MEM forwards it.
  logic ex_ld, ex_md;                                  // EX is a load / multiply-divide (registered in ID)
  logic ex_msg;                                        // (mdu) EX's op is not mulhwu (registered in ID)
  logic ex_ls;                                         // EX is a load or store (waits for d_rdy)
  logic ex_isync;
  wire ex_is_load = ex_valid && ex_ld;
  wire m_ldw      = m.valid && m.is_load && m.rd_we;
  logic [4:0] id_rs;
  // mfspr HASH1/HASH2 is formed in ID from DMISS/IMISS, DCMP/ICMP and SDR1,
  // so it waits while a write to one of them is in EX or MEM (603e-specific
  // and rare: the TLB miss exceptions write them long before)
  logic ex_hsrc;
  wire hash_wait  = q_pd.hh && ((ex_valid && ex_hsrc) || (m.valid && m.hsrc));
  // WB's load forwards only in the cycle its answer arrives: with MEM empty,
  // WB's wait does not hold EX, so a consumer would otherwise enter EX with
  // the port's word before it is the load's
  wire wb_ldw     = wb_valid && wb_live_q && wb_rd_we && (!d_valid || wb_sp1);
  // (the register compares are made a cycle early: qe_*, below)
  logic [3:0] qe_e, qe_m, qe_w;
  wire  [3:0] qem_d, qfm_d, qfw_d;                    // (qem) the next values' cells (below qf_m's block)
  function automatic logic lu_q(input logic [3:0] qe, input logic ua, input logic ub, input logic us);
    lu_q = (ua && qe[0]) || (ub && qe[1]) || (us && qe[3]);
  endfunction
  logic id_s0, id_s1, id_lst_q;
  // An integer update load's step 1 (lbzu lhzu lhau lwzu and the x forms:
  // cracked, not an FP double, no FPR written) writes rA from step 0's EA,
  // EX's sum as step 0 leaves EX (x_ex, below), not from rA + d / rB read
  // again: rD may be rB (a valid form, PEM 8 lbzux: EA <- (rA) + (rB),
  // rD <- MEM(EA), rA <- EA), and step 0 has written rD by then (VF3's lbzux
  // r4,r6,r4 at 0x4D040). It reads no register, so it waits on no load, its
  // own step 0's above all. It never resumes from a replay (an add makes no
  // access), so EX always holds its step 0 as it leaves ID. From predecode
  // flops already in the queue: no register of its own.
  wire id_xuea    = id_s1 && q_pd.uea;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && id_valid && q_pd.uea != (q_pd.crack == 2'd1 && !q_pd.fdx && !q_pd.fpw && !q_pd.ifault))
      $fatal(1, "predecoded update-load kind against the queue head's fields");
`endif
  // formed for both values of d_valid and chosen by it last (timing, study R104: the D-cache's
  // d_valid through wb_ldw and the hazard terms into the queue's pop and its 60-bit head was the 100 MHz
  // system build's worst path, six LUTs; now d_valid is one LUT from load_use)
  // LU2 (load-use 2, below): the MEM load's wait is waived when its word can be taken early (lu2_m, from
  // registers) by every operand that waits on it, which is every one but an FP double's second word's
  // (id_xfea: EX's sum), and the answer this cycle, if any, is WB's (lu2_wbo), so the MEM load's own comes
  // next cycle at the earliest. lu2_m implies m_ldw.
  logic lu2_m, lu2_wbo;
  wire lu2_w0     = lu2_m && !(q_pd.fdx && id_s1);
  // (lq_e / lq_m / lq_w: lu_q of qe_* and the head's ua / ub / us, registered beside qe_* with the next head's
  // predecode (below), so the head's fields are not in front of the load-use terms: h0 -> lu_q -> lu_rest ->
  // load_use -> q_pop0 (fo 82) -> h0's enables was the worst CPU path at 120 MHz in tz3_base_s3; tclose3)
  wire  lq_e, lq_m, lq_w;                              // (lqc) registers below (ppc_ffs)
  wire lu_m       = m_ldw && lq_m;
  wire lu_e       = (ex_is_load && ex_u.rd_we && lq_e) || hash_wait;
  wire lu_rest    = lu_e || (lu_m && !lu2_w0);                 // d_valid = 0
  wire lu_rest1   = lu_e || (lu_m && !(lu2_w0 && lu2_wbo));    // d_valid = 1
  wire lu_wb      = wb_valid && wb_live_q && wb_rd_we && lq_w;
  (* keep = 1 *) wire load_use_d0 = !id_xuea && (lu_rest || lu_wb);
  // (R140) d1 with WB's request state last: lu_rest1's term behind lu2_wbo (wb_out) as its own part, so
  // wb_valid / wb_iss / wb_got are one LUT from load_use_d1 (ppc_cpu spike: wb_iss -> lu2_wbo -> lu_rest1 ->
  // load_use_d1 -> h_tk -> q_pop -> the queue's entry 1, -1.18 ns at 120 MHz)
  (* keep = 1 *) wire lu_d1e = !id_xuea && (lu_e || (lu_m && !lu2_w0) || (lu_wb && wb_sp1));
  (* keep = 1 *) wire lu_d1o = !id_xuea && lu_m && lu2_w0;            // waits unless WB's answer is out
  (* keep = 1 *) wire load_use_d1 = lu_d1e || (lu_d1o && !(wb_valid && wb_iss && !wb_got));
  // (lue) d1's second part on its own, so the pop's load-use cell (u_qtb) takes lu_d1e and lu_d1w in place of
  // load_use_d1, one LUT less from the load-use terms into the queue (cmb3_s1: m_lsp_q -> lu2_m~0 -> lu_rest~1 -> lu_d1e ->
  // load_use_d1 -> u_qtb -> u_qp5 -> the entry select -> e1, -0.691 ns; 40 failing entries on s1, the queue's entries the
  // largest destination group over cmb3's fits). load_use_d1 stays for its other readers.
  (* keep = 1 *) wire lu_d1w = lu_d1o && !(wb_valid && wb_iss && !wb_got);
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && load_use_d1 != (!id_xuea && (lu_rest1 || (lu_wb && wb_sp1)))) $fatal(1, "load_use_d1 by parts");
`endif
  wire load_use   = d_valid ? load_use_d1 : load_use_d0;
`ifdef R104_CHECK
  // (the equivalence checks of the R104 restructuring: off in the planted-fault runs, which would
  // otherwise be caught here rather than by the benches)
  always_ff @(posedge clk)
    if (!rst && load_use != (!id_xuea && (hash_wait || (lu_q(qe_e, q_pd.ua, q_pd.ub, q_pd.us) && ex_is_load && ex_u.rd_we) ||
                                          (lu_q(qe_m, q_pd.ua, q_pd.ub, q_pd.us) && m_ldw &&
                                           !(lu2_m && !(q_pd.fdx && id_s1) && (!d_valid || lu2_wbo))) ||
                                          (lu_q(qe_w, q_pd.ua, q_pd.ub, q_pd.us) && wb_ldw))))
      $fatal(1, "load_use by d_valid");
`endif

  // the uop that finishes the instruction: on a first uop from the predecode;
  // after it from a flag registered as the step advances (an update form's
  // second uop; lmw / stmw at rD + step = 31, from rS's counted index)
  wire  id_last = id_s0 ? q_pd.l0 : id_lst_q;

  logic ex_hold, mem_hold, mem_adv;
  wire [9:0] m_en;                                     // (s0) MEM's bank enable per group: u_men, = !rst && !mem_hold
  wire [4:0] x_en;                                     // (s0) EX's bank enable per group: u_xen, = !rst && !ex_hold
  logic fp_haz;                                        // FP scoreboard stall (below)
  // (ida) id_adv on im_adv's cell (u_iad): as its own expression the map rebuilt it beside the cell, a LUT
  // deeper from the load-use terms into id_rs_q / id_lst_q / ex_valid / ex_lsf (p24B_ida v3: m.is_load 6 -> 7)
  wire         ia_c, im_en, im_adv;
  wire  id_adv = im_adv && !redirect;
  // the pop does not wait on a redirect: a redirect clears the queue next cycle
  assign id_take = id_valid && !ex_hold && !load_use && !fp_haz && id_last;


  // result group and logical truth table from the result kind. One-hot select:
  //   0 sum  1 slw  2 srw  3 sraw  4 rotate  5 cntlzw  6 extsb/extsh
  //   7 multiply/divide  8 move-from
  // The logical group has no select bit: its truth table is zero otherwise.
  logic [8:0] id_rsel;
  logic [3:0] id_ltt;
  wire        id_ext_h = q_pd.rk == 5'd7;
  always_comb begin
    id_rsel = 9'd0;
    id_ltt  = 4'b0000;
    case (q_pd.rk)
      5'd16:   id_ltt = 4'b1000;                       // and
      5'd17:   id_ltt = 4'b1110;                       // or
      5'd18:   id_ltt = 4'b0110;                       // xor
      5'd19:   id_ltt = 4'b0111;                       // nand
      5'd20:   id_ltt = 4'b0001;                       // nor
      5'd21:   id_ltt = 4'b1001;                       // eqv
      5'd22:   id_ltt = 4'b0100;                       // andc
      5'd23:   id_ltt = 4'b1101;                       // orc
      5'd1:    id_rsel[1] = 1'b1;
      5'd2:    id_rsel[2] = 1'b1;
      5'd3:    id_rsel[3] = 1'b1;
      5'd4:    id_rsel[4] = 1'b1;
      5'd5:    id_rsel[5] = 1'b1;
      5'd6, 5'd7: id_rsel[6] = 1'b1;
      5'd8:    id_rsel[7] = 1'b1;
      5'd9:    id_rsel[8] = 1'b1;
      5'd10:   ;                                       // none
      default: id_rsel[0] = 1'b1;
    endcase
  end
  // EX's serializing and MSR-writer kinds from the raw word and the
  // predecode, not the decoder's op (whose priority mux was in front of
  // these registers: up to eight levels from the queue head). FP arithmetic's
  // legality and FPSCR waits are the decoder's fp_arith, shallow here.
  wire [5:0] h_op = q_hi[31:26];
  wire [9:0] h_x  = q_hi[10:1];
  function automatic logic fp_ok(input logic [31:0] w);
    logic dbl;
    dbl = w[28];                                       // opcode 63 (59: single)
    case (w[5:1])
      5'd18, 5'd20, 5'd21, 5'd25, 5'd28, 5'd29, 5'd30, 5'd31: fp_ok = 1'b1;
      5'd24:   fp_ok = !dbl;
      5'd23, 5'd26: fp_ok = dbl;
      default: fp_ok = dbl && (w[10:1] == 10'd12 || w[10:1] == 10'd14 || w[10:1] == 10'd15 || w[10:1] == 10'd0 ||
                               w[10:1] == 10'd32 || w[10:1] == 10'd40 || w[10:1] == 10'd72 || w[10:1] == 10'd136 ||
                               w[10:1] == 10'd264 || w[10:1] == 10'd583 || w[10:1] == 10'd711 || w[10:1] == 10'd134 ||
                               w[10:1] == 10'd70 || w[10:1] == 10'd38 || w[10:1] == 10'd64);
    endcase
  endfunction
  wire       h_fpa   = h_op == 6'd59 || h_op == 6'd63;
  wire       h_rfi   = h_op == 6'd19 && h_x == 10'd50;
  wire       h_isync = h_op == 6'd19 && h_x == 10'd150;
  wire       h_mtmsr = h_op == 6'd31 && h_x == 10'd146;
  wire       h_ill   = q_pd.ill || (h_op == 6'd31 && h_x == 10'd470 && msr_q[MSR_PR]) || (h_fpa && !fp_ok(q_hi));
  wire       h_kmsr2 = h_op == 6'd17 || h_op == 6'd3 || (h_op == 6'd31 && h_x == 10'd4) || h_ill;
  wire       h_fser  = h_op == 6'd63 && (h_x == 10'd0 || h_x == 10'd32 || h_x == 10'd583 || h_x == 10'd711 ||
                                         h_x == 10'd134 || h_x == 10'd70 || h_x == 10'd38 || h_x == 10'd64 ||
                                         (q_hi[0] && (h_x == 10'd40 || h_x == 10'd72 || h_x == 10'd136 ||
                                                      h_x == 10'd264 || q_hi[5:1] == 5'd23)));
  wire       h_fcm   = h_op == 6'd63 && (h_x == 10'd0 || h_x == 10'd32);   // fcmpu, fcmpo (FCR)
  wire       h_mmu   = h_op == 6'd31 && (h_x == 10'd210 || h_x == 10'd242 || h_x == 10'd306 || h_x == 10'd978 ||
                                         h_x == 10'd1010);
  wire       h_mfsr  = h_op == 6'd31 && (h_x == 10'd595 || h_x == 10'd659);
  // the uop's op without the decoder's priority mux: the predecoded first
  // uop's, FP arithmetic's and dcbi's privilege from the word here, and a
  // cracked instruction's later uops by kind (lmw / stmw and an FP double's
  // second word keep the first's op; an update's last uop is an add)
  alu_op_t   id_opf;
  always_comb
    if (h_fpa)                                                id_opf = fp_ok(q_hi) ? OP_FP : OP_ILLEGAL;
    else if (h_op == 6'd31 && h_x == 10'd470 && msr_q[MSR_PR]) id_opf = OP_ILLEGAL;
    else if (id_s0 || q_pd.crack == 2'd2 || (q_pd.fdx && id_s1)) id_opf = q_pd.pop;
    else                                                      id_opf = OP_ADD;
  // EX's redirect kind, one-hot, registered beside ex_u.op (R108): branch, sc, illegal, trap / mtmsr /
  // isync (pc + 4), rfi. The redirect's address and decision took ex_u.op through a 6-bit compare in
  // front of their selects (the 100 MHz build's ex_u.op -> redir_a_q, seven levels). Formed as id_opf
  // is, from the predecoded op through a LUT beside the overrides
  function automatic logic [4:0] rk_of(input alu_op_t op);
    rk_of = {op == OP_RFI, op == OP_TRAP || op == OP_MTMSR || op == OP_ISYNC, op == OP_ILLEGAL, op == OP_SC,
             op == OP_BRANCH};
  endfunction
  logic [4:0] id_rk, ex_rk;
  always_comb
    if (h_fpa)                                                id_rk = fp_ok(q_hi) ? 5'd0 : 5'b00100;
    else if (h_op == 6'd31 && h_x == 10'd470 && msr_q[MSR_PR]) id_rk = 5'b00100;
    else if (id_s0 || q_pd.crack == 2'd2 || (q_pd.fdx && id_s1)) id_rk = rk_of(q_pd.pop);
    else                                                      id_rk = 5'd0;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ex_rk != rk_of(ex_u.op)) $fatal(1, "EX's redirect kind %b against ex_u.op %0d", ex_rk, ex_u.op);
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && id_valid &&
        (({h_kmsr2, h_rfi, h_mtmsr, h_isync, h_mmu, h_fser, h_mfsr} !=
          {id_u.op == OP_SC || id_u.op == OP_ILLEGAL || id_u.op == OP_TRAP, id_u.op == OP_RFI, id_u.op == OP_MTMSR,
           id_u.op == OP_ISYNC, id_u.op == OP_MTSR || id_u.op == OP_TLBIE || id_u.op == OP_TLBL, id_u.fser,
           id_u.op == OP_MFSR}) || id_opf != id_u.op))
      $fatal(1, "raw decode of %08X (step %0d) differs from the decoder's", q_hi, id_step);
  always_ff @(posedge clk)
    if (!rst && id_valid && id_u.rd_we &&
        (id_u.op == OP_ILLEGAL || id_u.op == OP_SC || id_u.op == OP_RFI || id_u.op == OP_TRAP))
      $fatal(1, "%08X decodes with rd_we and no GPR result", q_hi);
  always_ff @(posedge clk)
    if (!rst && id_valid && id_u.fpw && id_u.rd != q_hi[25:21])
      $fatal(1, "%08X: an FPR write whose frD is not the word's [25:21]", q_hi);
`endif
  // an integer word / halfword load or store that may be split (EX's ex_msw
  // / ex_msh), from the raw word (through the decoder it led a round-6 full
  // build, h0 into ex_msw); checked against the decoder's fields in EX
  wire [9:0]  id_xo  = q_hi[10:1];
  wire        id_x31 = q_hi[31:26] == 6'd31;
  wire        id_mw  = q_hi[31:26] == 6'd32 || q_hi[31:26] == 6'd33 || q_hi[31:26] == 6'd36 || q_hi[31:26] == 6'd37 ||
                       (id_x31 && (id_xo == 10'd23 || id_xo == 10'd55 || id_xo == 10'd151 || id_xo == 10'd183 ||
                                   id_xo == 10'd534 || id_xo == 10'd662));
  wire        id_mh  = (q_hi[31:26] >= 6'd40 && q_hi[31:26] <= 6'd45) ||
                       (id_x31 && (id_xo == 10'd279 || id_xo == 10'd311 || id_xo == 10'd343 || id_xo == 10'd375 ||
                                   id_xo == 10'd407 || id_xo == 10'd439 || id_xo == 10'd790 || id_xo == 10'd918));
  logic [8:0] ex_rsel;
  logic [3:0] ex_ltt;
  logic       ex_ext_h;

  // ================================================================ registers
  logic [31:0] ld_val;                                 // WB's load data as it arrives, aligned
  logic [31:0] ld_val_m;                               // MEM's (an early answer), into wb_result

  logic [31:0] rf_ra, rf_rb, rf_rs;                   // read in ID

  // rS's index without the decoder's adder: the raw field on a first uop, and
  // for stmw's later uops rS + step, kept in a register that counts with the
  // step (the same value the decoder forms, id_u.rs)
  logic [4:0] id_rs_q;
  assign id_rs = id_s0 ? q_hi[25:21] : id_rs_q;
  wire rs_en;                                          // (rse) u_rse below: redirect || im_adv
  always_ff @(posedge clk)
    if (rs_en) begin
    if (redirect) begin                                // a replay resuming at its step
      id_rs_q  <= m.insn[25:21] + m.step;
      id_lst_q <= m.last;                              // the resumed uop is the one that replayed
    end else begin
      id_rs_q  <= id_rs + 5'd1;
      // the next uop is the last: an update form's or a double's second;
      // lfdu's third; lmw / stmw at r31
      id_lst_q <= q_pd.crack == 2'd1 || (q_pd.crack == 2'd3 && !id_s0) || (q_pd.crack == 2'd2 && id_rs == 5'd30);
    end
    end

  // The register compares of the forward selects and the load-use hazard,
  // made a cycle early (R40's queue-head path: the compares and the select
  // after them were in line from the queue register to the operand
  // registers). qe_e, qe_m, qe_w [f]: the rd of the uop in EX, MEM, WB equals
  // field f of the uop in ID, f = 0 rA, 1 rB, 2 rS as in the word, 3 rS as
  // counted (id_rs). Each is compared for every uop the stage may hold next
  // cycle (EX: ID's or its own; MEM: EX's or its own; WB: MEM's or its own)
  // against every head ID may hold (entry 0, entry 1 after a pop, the word
  // arriving from fetch into an empty queue), and the holds and the pop
  // choose as the last level. ID qualifies them with the stages' valid and
  // write bits, from registers. Where ID holds no uop next cycle (a redirect,
  // an empty queue) the bits are not used.
  logic [2:0][4:0] fq0, fq1, fin;                     // [rA, rB, rS] of each candidate head
  assign fq0 = {q_hi[25:21], q_hi[15:11], q_hi[20:16]};
  assign fq1 = {q1_hi[25:21], q1_hi[15:11], q1_hi[20:16]};
  assign fin = {i_data[25:21], i_data[15:11], i_data[20:16]};
  // ID takes the head (id_take) only where EX does not hold, so each compare
  // is chosen for both cases, the head ID would take with EX free (h_tk, the
  // take without the hold) and the head it keeps, and the holds pick last:
  // EX's hold is then not in front of the head's choice (R63: the queue head
  // and ex_valid into qe_e)
  wire        h_adv = id_valid && !load_use && !fp_haz;   // id_advr where EX is free
  wire        h_tk  = h_adv && id_last;                    // id_take where EX is free
  // id_s0, id_rs_q next cycle; a redirect is left out (ID then holds no uop)
  wire        hn_s0 = h_adv ? id_last : id_s0;             // (EX free; held: id_s0, id_rs_q)
  logic [3:0][4:0] qe_rd;                              // the producers: ID, EX, MEM, WB
  // ID's own rd without the decoder in front (the decoder's rd selection was
  // five LUT levels from the queue head in front of these compares: the D-36
  // full builds' h0 -> qe_e). The first uop's is rA or rD by the predecode
  // (pd.rda); a later uop's is rA (an update) or, for lmw, rD + step, which
  // is id_rs_q. Equal to id_u.rd wherever the uop writes a GPR, the only
  // case in which qe_e is used (ex_w, and the load-use hazard's rd_we)
  wire  [4:0] id_rdf = id_s0 ? (q_pd.rda ? q_hi[20:16] : q_hi[25:21])
                             : (q_pd.crack == 2'd2 ? id_rs_q : q_hi[20:16]);
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && id_valid && id_u.rd_we && id_rdf != id_u.rd)
      $fatal(1, "id_rdf %0d against the decoder's rd %0d (%08X, step %0d)", id_rdf, id_u.rd, q_hi, id_step);
`endif
  assign qe_rd = {wb_rd, m.rd, ex_u.rd, id_rdf};
  // [producer][field] for next cycle's head: qe_hk where EX holds (entry 0,
  // else the arriving word), qe_hf where it is free (entry 1 after a take)
  // (every candidate compared, then chosen: the take is not in front of a
  // compare)
  logic [3:0][3:0] qe_hk, qe_hf;
  wire  [4:0] id_rs1 = id_rs + 5'd1;
  // (ulq2) each producer's compares made once, as kept nets, and read by both these selects and lqc's cells:
  // with lqc's own copies of the same compares the map loaded id_rs_q and i_data twice (ulq's gate: id_rs_q[1] 8 -> 10,
  // i_data[6] 79 -> 86; fx6u s2's id_rs_q -> g_oxt row +1.302 -> +0.458)
  (* keep = 1 *) logic [3:0][2:0] cq_in, cq_f0, cq_f1;
  (* keep = 1 *) logic [3:0]      cq_rs, cq_r1;
  // (ulq3) the queue count's two tests once, as kept nets, for these selects, nh_k / nh_f and lqc: fx6u s5's
  // worst was u_q cnt[0] (8 -> 13 loads in ulq's map) -> g_btb bt_rdq, -0.512
  (* keep = 1 *) wire cq_z = !q_nz;                   // (qnz)
  (* keep = 1 *) wire cq_2 = q_g1;                    // (qnz)
  always_comb
    for (int r = 0; r < 4; r++) begin
      for (int f = 0; f < 3; f++) begin
        cq_in[r][f] = qe_rd[r] == fin[f];
        cq_f0[r][f] = qe_rd[r] == fq0[f];
        cq_f1[r][f] = qe_rd[r] == fq1[f];
      end
      cq_rs[r] = qe_rd[r] == id_rs_q;
      cq_r1[r] = qe_rd[r] == id_rs1;
    end
  always_comb
    for (int r = 0; r < 4; r++) begin
      for (int f = 0; f < 3; f++) begin
        qe_hk[r][f] = !cq_z ? cq_f0[r][f] : cq_in[r][f];
        qe_hf[r][f] = !h_tk ? qe_hk[r][f] : cq_2 ? cq_f1[r][f] : cq_in[r][f];
      end
      qe_hk[r][3] = id_s0 ? qe_hk[r][2] : cq_rs[r];
      qe_hf[r][3] = hn_s0 ? qe_hf[r][2] : h_adv ? cq_r1[r] : cq_rs[r];
    end
  // qf_m, qf_w: the same, with the producer's GPR write folded in (MEM:
  // rd_we and not a load; WB: rd_we), so that a forward select is one LUT of
  // the stage's valid bit and these (registered below, after EX). (A MEM
  // hold implies EX's; a WB hold does not, with MEM empty.)
  logic [3:0] qf_m, qf_w;
  // (qee) qe_e's next value with the load-use hold inside its own last cell (tools/qee24b.py): per field P / K
  // (EX holds or not, the take's and the kept head's compare) and one cell of {P, K, tq or tv, d_valid, load_use_d1,
  // load_use_d0}, so load_use_d1 is one LUT from qe_e (was h_tk -> qe_hk -> qe_hf -> qe_e; rq3n_s5 -0.647, a3_s6 -0.995)
  logic [3:0] qee_p, qee_k, qee_d;
  logic       qee_tv, qee_tq, qee_a2;
  ppc_lut6 #(.M (64'h4444444444444444)) u_qetv (.i ({4'd0, id_valid, fp_haz}), .o (qee_tv));
  ppc_lut6 #(.M (64'h8888888888888888)) u_qetq (.i ({4'd0, qee_tv, id_last}), .o (qee_tq));
  ppc_lut6 #(.M (64'hFF00CACAFF00CACA)) u_qep0 (.i ({1'b0, ex_hold, qe_hk[1][0], cq_2, cq_f1[0][0], cq_in[0][0]}), .o (qee_p[0]));
  ppc_lut6 #(.M (64'hFF00ACACFF00ACAC)) u_qek0 (.i ({1'b0, ex_hold, qe_hk[1][0], cq_z, cq_f0[0][0], cq_in[0][0]}), .o (qee_k[0]));
  ppc_lut6 #(.M (64'hFFFF3500CAFF0000)) u_qed0 (.i ({qee_p[0], qee_k[0], qee_tq, d_valid, load_use_d1, load_use_d0}), .o (qee_d[0]));
  ppc_lut6 #(.M (64'hFF00CACAFF00CACA)) u_qep1 (.i ({1'b0, ex_hold, qe_hk[1][1], cq_2, cq_f1[0][1], cq_in[0][1]}), .o (qee_p[1]));
  ppc_lut6 #(.M (64'hFF00ACACFF00ACAC)) u_qek1 (.i ({1'b0, ex_hold, qe_hk[1][1], cq_z, cq_f0[0][1], cq_in[0][1]}), .o (qee_k[1]));
  ppc_lut6 #(.M (64'hFFFF3500CAFF0000)) u_qed1 (.i ({qee_p[1], qee_k[1], qee_tq, d_valid, load_use_d1, load_use_d0}), .o (qee_d[1]));
  ppc_lut6 #(.M (64'hFF00CACAFF00CACA)) u_qep2 (.i ({1'b0, ex_hold, qe_hk[1][2], cq_2, cq_f1[0][2], cq_in[0][2]}), .o (qee_p[2]));
  ppc_lut6 #(.M (64'hFF00ACACFF00ACAC)) u_qek2 (.i ({1'b0, ex_hold, qe_hk[1][2], cq_z, cq_f0[0][2], cq_in[0][2]}), .o (qee_k[2]));
  ppc_lut6 #(.M (64'hFFFF3500CAFF0000)) u_qed2 (.i ({qee_p[2], qee_k[2], qee_tq, d_valid, load_use_d1, load_use_d0}), .o (qee_d[2]));
  ppc_lut6 #(.M (64'hCACACACACACACACA)) u_qea2 (.i ({3'b000, cq_2, cq_f1[0][2], cq_in[0][2]}), .o (qee_a2));
  ppc_lut6 #(.M (64'hFF00CACAFF00CACA)) u_qep3 (.i ({1'b0, ex_hold, qe_hk[1][3], id_last, qee_a2, cq_r1[0]}), .o (qee_p[3]));
  ppc_lut6 #(.M (64'hCACACACACACACACA)) u_qek3 (.i ({3'b000, ex_hold, qe_hk[1][3], qe_hk[0][3]}), .o (qee_k[3]));
  ppc_lut6 #(.M (64'hFFFF3500CAFF0000)) u_qed3 (.i ({qee_p[3], qee_k[3], qee_tv, d_valid, load_use_d1, load_use_d0}), .o (qee_d[3]));
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (qee_d != (ex_hold ? qe_hk[1] : qe_hf[0]) || qee_tq != (id_valid && !fp_haz && id_last)))
      $fatal(1, "qee: qe_e's cells against ex_hold ? qe_hk[1] : qe_hf[0]");
`endif
  always_ff @(posedge clk) begin
    qe_e <= qee_d;                                     // (qee) = ex_hold ? qe_hk[1] : qe_hf[0]
    qe_m <= qem_d;                                     // (qem) = mem_hold ? qe_hk[2] : ex_hold ? qe_hk[1] : qe_hf[1]
    qe_w <= ex_hold ? (wb_hold ? qe_hk[3] : qe_hk[2]) : (wb_hold ? qe_hf[3] : qe_hf[2]);
  end
  // the head ID holds next cycle: where EX holds, entry 0 (or the arriving word into an empty queue); where it
  // is free, entry 1 after a take; its ua / ub / us with each qe candidate, chosen by the same holds (a cracked
  // instruction's uops share their first's ua / ub / us, so a kept head keeps them)
  pd_t nh_k, nh_f;
  assign nh_k = !cq_z ? q_pd : pd_w1;                 // (ulq3: cq_z = q_cnt == 0, cq_2 = q_cnt >= 2)
  assign nh_f = !h_tk ? nh_k : cq_2 ? q1_pd : pd_w1;
  // (lqc) lq_e / lq_m / lq_w two LUTs after the arriving word's ua / ub / us, as fixed cells and registers:
  // through nh_k -> nh_f -> lu_q -> lq_*~0 it was four (fhx's map; with ubc's four-LUT ub the extended opcode's cone into
  // lq_* is 9 -> 6). The next head is the arriving word (pd_w1, fields fin) when the queue is empty and ID keeps its head
  // (wk), or where ID takes it with fewer than two entries (wf); else entry 0 or 1, all registers. Level 1: each producer's
  // arriving-word term, one cell of ua / ub / us and three compares (lc_bk / lc_bf); level 2: the holds' select among them
  // (lc_b*); the register takes it by its sload (asdata) where the arriving word is the head (lc_ws*), else the queue's
  // term on d (lc_a*, registers only). Round 17's lqx (the same structure left to synthesis) was a level deeper in its map.
  wire       lc_wk = cq_z;
  wire       lc_wf = h_tk ? !cq_2 : cq_z;
  pd_t       lc_hq;
  assign lc_hq = h_tk ? q1_pd : q_pd;
  logic [2:0][4:0] lc_fqh;
  assign lc_fqh = h_tk ? fq1 : fq0;
  logic [3:0] lc_c0, lc_c1, lc_c3k, lc_c3f, lc_c3a, lc_ak, lc_af;
  wire  [3:0] lc_bk, lc_bf, lc_ba;                     // (lqh) lc_ba: u_bf for h_adv = 1 (u_bfA)
  always_comb
    for (int r = 0; r < 4; r++) begin
      lc_c0[r]  = cq_in[r][0];                         // (ulq2: the shared compares)
      lc_c1[r]  = cq_in[r][1];
      lc_c3k[r] = id_s0 ? cq_in[r][2] : cq_rs[r];
      lc_c3f[r] = hn_s0 ? cq_in[r][2] : h_adv ? cq_r1[r] : cq_rs[r];   // (lqh: for the check only)
      lc_c3a[r] = id_last ? cq_in[r][2] : cq_r1[r];        // (lqh) lc_c3f where h_adv = 1 (lc_c3k where 0)
      lc_ak[r]  = (q_pd.ua && cq_f0[r][0]) || (q_pd.ub && cq_f0[r][1]) || (q_pd.us && (id_s0 ? cq_f0[r][2] : cq_rs[r]));
      lc_af[r]  = (lc_hq.ua && (h_tk ? cq_f1[r][0] : cq_f0[r][0])) || (lc_hq.ub && (h_tk ? cq_f1[r][1] : cq_f0[r][1])) ||
                  (lc_hq.us && (hn_s0 ? (h_tk ? cq_f1[r][2] : cq_f0[r][2]) : h_adv ? cq_r1[r] : cq_rs[r]));
    end
  function automatic logic [63:0] lqc_mask(input int k);
    for (int n = 0; n < 64; n++)
      case (k)
        0: lqc_mask[n] = (n[0] && n[3]) || (n[1] && n[4]) || (n[2] && n[5]);     // {c3, c1, c0, us, ub, ua}
        1: lqc_mask[n] = n[5] ? (n[4] ? n[3] : n[2]) : (n[4] ? n[1] : n[0]);       // {h1, h0, a, b, c, d}: h1 ? (h0 ? a : b) : (h0 ? c : d)
        2: lqc_mask[n] = n[5] ? n[2] : (n[4] ? n[1] : n[0]);                       // {mh, eh, eh, k2, k1, f1}: mh ? k2 : eh ? k1 : f1 (i[3] not read)
        default: lqc_mask[n] = n[5] ? n[3] : n[1];                                 // {eh, eh, k1, k1, f0, f0}: eh ? k1 : f0
      endcase
  endfunction
  localparam logic [63:0] LQC_B = lqc_mask(0), LQC_W = lqc_mask(1), LQC_M = lqc_mask(2), LQC_E = lqc_mask(3);
  genvar lqr;
  generate
    for (lqr = 0; lqr < 4; lqr = lqr + 1) begin : g_lqc
      // (lqp) u_bk / u_bfa as plain RTL, for the check (no synthesis reader: the selects read the compares, below)
      assign lc_bk[lqr] = (lc_c3k[lqr] && pd_w1.us) || (lc_c1[lqr] && pd_w1.ub) || (lc_c0[lqr] && pd_w1.ua);
      assign lc_ba[lqr] = (lc_c3a[lqr] && pd_w1.us) || (lc_c1[lqr] && pd_w1.ub) || (lc_c0[lqr] && pd_w1.ua);
    end
  endgenerate
  wire lc_bw, lc_bm, lc_be;
  // (lqh) h_adv in the selects' own cells, one LUT from the registers (was h_adv -> lc_c3f -> u_bf -> the select)
  // masks by pin (i[0] the last listed): e {0, bk1, eh, bk0, bfA0, h_adv} = eh ? bk1 : h_adv ? bfA0 : bk0; m {mh, eh, bk2, bk1,
  // bfA1, h_adv} = mh ? bk2 : eh ? bk1 : h_adv ? bfA1 : bk1; fa {0, wh, bfA3, bfA2, 0, 0} = wh ? bfA3 : bfA2; w {eh, wh, bk3,
  // bk2, fa, h_adv} = eh ? (wh ? bk3 : bk2) : h_adv ? fa : (wh ? bk3 : bk2)  (tools/lqh24b.py)
  localparam logic [63:0] LQH_E = 64'hFFD8_00D8_FFD8_00D8, LQH_M = 64'hFF00_FF00_F0F0_D8D8, LQH_F = 64'hFF00_F0F0_FF00_F0F0, LQH_W = 64'hFF00_F0F0_DD88_D8D8;
  wire lc_fa;
  // (lqp) the predecode last: lc_bX = (ua && S_a) || (ub && S_b) || (us && S_s), S the holds' select of the compares
  // (tools/lqp24b.py); was u_bk / u_bfa (ua / ub / us at level 4 of ppc_pdec) -> the select cells. rq11b s7 pdec -> lq_w -0.602
  assign lc_fa = 1'b0;                                 // (lqp) lqh's fa folded into S_w,s
  wire lqp_t, lqp_ea, lqp_eb, lqp_es, lqp_ma, lqp_mb, lqp_ms, lqp_wa, lqp_wb, lqp_ws;
`ifdef VERILATOR
  // (lql) today's cells, for the check only
  ppc_lut6 #(.M (64'hDDDDDDDDDDDDDDDD)) u_lqpt (.i ({4'd0, ex_hold, h_adv}), .o (lqp_t));
  ppc_lut6 #(.M (64'hCACACACACACACACA)) u_lqea (.i ({3'd0, ex_hold, lc_c0[1], lc_c0[0]}), .o (lqp_ea));
  ppc_lut6 #(.M (64'hCACACACACACACACA)) u_lqeb (.i ({3'd0, ex_hold, lc_c1[1], lc_c1[0]}), .o (lqp_eb));
  ppc_lut6 #(.M (64'hF0F0CCAAF0F0CCAA)) u_lqes (.i ({1'b0, ex_hold, h_adv, lc_c3k[1], lc_c3a[0], lc_c3k[0]}), .o (lqp_es));
  ppc_lut6 #(.M (64'hCACACACACACACACA)) u_lqma (.i ({3'd0, mem_hold, lc_c0[2], lc_c0[1]}), .o (lqp_ma));
  ppc_lut6 #(.M (64'hCACACACACACACACA)) u_lqmb (.i ({3'd0, mem_hold, lc_c1[2], lc_c1[1]}), .o (lqp_mb));
  ppc_lut6 #(.M (64'hF0F0F0F0CCCCAACC)) u_lqms (.i ({mem_hold, ex_hold, h_adv, lc_c3k[2], lc_c3k[1], lc_c3a[1]}), .o (lqp_ms));
  ppc_lut6 #(.M (64'hCACACACACACACACA)) u_lqwa (.i ({3'd0, wb_hold, lc_c0[3], lc_c0[2]}), .o (lqp_wa));
  ppc_lut6 #(.M (64'hCACACACACACACACA)) u_lqwb (.i ({3'd0, wb_hold, lc_c1[3], lc_c1[2]}), .o (lqp_wb));
  ppc_lut6 #(.M (64'hFF00F0F0CCCCAAAA)) u_lqws (.i ({wb_hold, lqp_t, lc_c3k[3], lc_c3a[3], lc_c3k[2], lc_c3a[2]}), .o (lqp_ws));
  ppc_lut6 #(.M (64'hFEFCFAF0EECCAA00)) u_lqbe (.i ({pd_w1.ua, pd_w1.ub, pd_w1.us, lqp_ea, lqp_eb, lqp_es}), .o (lc_be));
  ppc_lut6 #(.M (64'hFEFCFAF0EECCAA00)) u_lqbm (.i ({pd_w1.ua, pd_w1.ub, pd_w1.us, lqp_ma, lqp_mb, lqp_ms}), .o (lc_bm));
  ppc_lut6 #(.M (64'hFEFCFAF0EECCAA00)) u_lqbw (.i ({pd_w1.ua, pd_w1.ub, pd_w1.us, lqp_wa, lqp_wb, lqp_ws}), .o (lc_bw));
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ({lc_be, lc_bm, lc_bw} != {ex_hold ? lc_bk[1] : (h_adv ? lc_ba[0] : lc_bk[0]),
                                          mem_hold ? lc_bk[2] : ex_hold ? lc_bk[1] : (h_adv ? lc_ba[1] : lc_bk[1]),
                                          ex_hold ? (wb_hold ? lc_bk[3] : lc_bk[2]) : h_adv ? (wb_hold ? lc_ba[3] : lc_ba[2]) :
                                                                                     (wb_hold ? lc_bk[3] : lc_bk[2])}))
      $fatal(1, "lqp: the predecode-last selects against u_bk / u_bfa's");
`endif
`ifdef VERILATOR
  // today's form: u_bf on lc_c3f, then the selects (lqc_mask 1-3)
  wire [3:0] lc_bfo;
  for (genvar r = 0; r < 4; r++) begin : g_lqho
    assign lc_bfo[r] = (lc_c3f[r] && pd_w1.us) || (lc_c1[r] && pd_w1.ub) || (lc_c0[r] && pd_w1.ua);
  end
  always_ff @(posedge clk) if (!rst) begin
    if (lc_be != (ex_hold ? lc_bk[1] : lc_bfo[0]) || lc_bm != (mem_hold ? lc_bk[2] : ex_hold ? lc_bk[1] : lc_bfo[1]) ||
        lc_bw != (ex_hold ? (wb_hold ? lc_bk[3] : lc_bk[2]) : (wb_hold ? lc_bfo[3] : lc_bfo[2])))
      $fatal(1, "lqh: the selects against lc_c3f / u_bf's form");
    if (mem_hold && !ex_hold) $fatal(1, "lqh: a MEM hold without EX's");
  end
`endif
  // (lql) the registers' sload takes EX's hold; asdata the hold arm, d the flow arm, left to synthesis
  wire lz_he = lc_wk ? lc_bk[1] : lc_ak[1];
  wire lz_hm = lc_wk ? (mem_hold ? lc_bk[2] : lc_bk[1]) : (mem_hold ? lc_ak[2] : lc_ak[1]);
  wire lz_hw = lc_wk ? (wb_hold ? lc_bk[3] : lc_bk[2]) : (wb_hold ? lc_ak[3] : lc_ak[2]);
  wire lz_fe = lc_wf ? (h_adv ? lc_ba[0] : lc_bk[0]) : lc_af[0];
  wire lz_fm = lc_wf ? (h_adv ? lc_ba[1] : lc_bk[1]) : lc_af[1];
  wire lz_fw = lc_wf ? (h_adv ? (wb_hold ? lc_ba[3] : lc_ba[2]) : (wb_hold ? lc_bk[3] : lc_bk[2])) : (wb_hold ? lc_af[3] : lc_af[2]);
  wire lz_shm = ex_hold || mem_hold;
`ifdef VERILATOR
  wire lc_wse = ex_hold ? lc_wk : lc_wf;
  wire lc_wsm = (mem_hold || ex_hold) ? lc_wk : lc_wf;
  wire lc_wsw = ex_hold ? lc_wk : lc_wf;
  wire lc_ae  = ex_hold ? lc_ak[1] : lc_af[0];
  wire lc_am  = mem_hold ? lc_ak[2] : ex_hold ? lc_ak[1] : lc_af[1];
  wire lc_aw  = ex_hold ? (wb_hold ? lc_ak[3] : lc_ak[2]) : (wb_hold ? lc_af[3] : lc_af[2]);
  always @(negedge clk)
    if (!rst && {ex_hold ? lz_he : lz_fe, lz_shm ? lz_hm : lz_fm, ex_hold ? lz_hw : lz_fw} !=
                {lc_wse ? lc_be : lc_ae, lc_wsm ? lc_bm : lc_am, lc_wsw ? lc_bw : lc_aw})
      $fatal(1, "lql: the LQ registers' D against today's lc_ws ? lc_b : lc_a");
`endif
  ppc_ffs u_lqe (.clk (clk), .d (lz_fe), .asdata (lz_he), .sload (ex_hold), .ena (1'b1), .q (lq_e));
  ppc_ffs u_lqm (.clk (clk), .d (lz_fm), .asdata (lz_hm), .sload (lz_shm), .ena (1'b1), .q (lq_m));
  ppc_ffs u_lqw (.clk (clk), .d (lz_fw), .asdata (lz_hw), .sload (ex_hold), .ena (1'b1), .q (lq_w));
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ({lc_wse ? lc_be : lc_ae, lc_wsm ? lc_bm : lc_am, lc_wsw ? lc_bw : lc_aw} !=
                 {ex_hold  ? lu_q(qe_hk[1], nh_k.ua, nh_k.ub, nh_k.us) : lu_q(qe_hf[0], nh_f.ua, nh_f.ub, nh_f.us),
                  mem_hold ? lu_q(qe_hk[2], nh_k.ua, nh_k.ub, nh_k.us) :
                  ex_hold  ? lu_q(qe_hk[1], nh_k.ua, nh_k.ub, nh_k.us) : lu_q(qe_hf[1], nh_f.ua, nh_f.ub, nh_f.us),
                  ex_hold ? (wb_hold ? lu_q(qe_hk[3], nh_k.ua, nh_k.ub, nh_k.us) : lu_q(qe_hk[2], nh_k.ua, nh_k.ub, nh_k.us))
                          : (wb_hold ? lu_q(qe_hf[3], nh_f.ua, nh_f.ub, nh_f.us) : lu_q(qe_hf[2], nh_f.ua, nh_f.ub, nh_f.us))}))
      $fatal(1, "lqc: lq_e / lq_m / lq_w by the cells against nh_k / nh_f's");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && id_valid && (lq_e != lu_q(qe_e, q_pd.ua, q_pd.ub, q_pd.us) || lq_m != lu_q(qe_m, q_pd.ua, q_pd.ub, q_pd.us) ||
                             lq_w != lu_q(qe_w, q_pd.ua, q_pd.ub, q_pd.us)))
      $fatal(1, "ppc_core: lq_e / lq_m / lq_w against the head's fields");
`endif

  // the sixth address bit selects TGPR0-3: predecoded for the reads; for the
  // write, MSR[TGPR] as committed when the writer left MEM, which is the
  // writer's own (every change of TGPR redirects, so no uop of the other mode
  // is in flight)
  wire m_sh = msr_q[MSR_TGPR] && m.rd[4:2] == 3'd0;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && id_valid && ({q_rf[2], q_rf[12:8], q_rf[1], q_rf[7:3], q_rf[0], id_s0 ? q_rf[17:13] : id_rs_q} !=
                             {q_pd.sh[2], id_u.ra, q_pd.sh[1], id_u.rb, q_pd.sh[0], id_rs}))
      $fatal(1, "GPR read addresses from the queue's copy against the head's");
`endif
  ppc_regfile u_rf (
    .clk (clk),
    .ra  ({q_rf[2], q_rf[12:8]}), .rb ({q_rf[1], q_rf[7:3]}), .rs ({q_rf[0], id_s0 ? q_rf[17:13] : id_rs_q}),
    .qa  (rf_ra),   .qb (rf_rb),   .qs (rf_rs),
    .we  (wb_adv && wb_rd_we),                        // written as WB is left
    .wa  ({wb_rd_sh, wb_rd}),
    .wd  (wb_val)
  );

  // Forwarding into the operand registers. As a uop moves from ID to EX each
  // operand register captures its final value: the EX producer's result as it
  // leaves EX, the MEM producer's result (or its load data), the WB producer's
  // result, else the register file, which ID has already read; immediates, zero
  // and -1 are captured the same way, and the ALU's first operand (rA or rS) is
  // chosen here too. EX then starts from the registers with no mux in front of
  // its units: the producer one step ahead goes in through the last 2:1 mux at
  // the end of its own EX cycle, not through a mux at the start of the
  // consumer's (R23 timing: that mux and its fanout led every ALU path). While
  // EX is held the registers keep their values; every producer they needed had
  // already been captured.
  //
  // x: the ALU's first operand (rA, (rA|0) or rS); y: rB, the immediate, 0 or -1;
  // a: rA for rlwimi's insert; s: rS, the store and move-to source.
  logic [31:0] op_x, op_y, op_a, op_s;

  wire        ex_w   = ex_valid && ex_u.rd_we;
  wire        mem_w  = m.valid && m.rd_we && !m.is_load;   // a load's value is not here yet
  wire        wb_w   = wb_valid && wb_rd_we;
  // WB's value: a load's word as it arrives (wb_live), else the registered
  // result (a load answered earlier is in wb_result, aligned)
  // (wb_live_q: the forward selects' input straight from a register; wb_isld
  // also fans out to the FP write port)
  wire        wb_live = wb_live_q;
  assign      wb_val  = wb_live ? ld_val : wb_result;

  // The selects come from the predecode and the raw register fields, not the
  // decoder; the immediate (zero and -1 included, ppc_decode.sv) or the
  // register file is the base, MEM's or WB's producer is chosen with it in one
  // 4:1 (a 6-input LUT: two select bits formed from registers beside the
  // register file's read), and EX's producer is the last mux (R23 timing). The
  // register file is written as a uop leaves WB, where a load's data arrives;
  // nothing after MEM can cancel a uop (a fired trap writes no GPR and nothing
  // younger has issued). A producer that has left WB is in the file.
  wire        id_xs    = q_pd.xs;                      // first operand from rS
  wire [31:0] id_xrf   = id_xs ? rf_rs : rf_ra;
  wire        id_xzero = !id_xs && q_pd.az && q_pd.ra0;
  // An FP double's second word (step 1) is at step 0's EA + 4: x is EX's sum
  // as step 0 leaves EX, y the immediate 4 (ppc_decode.sv); after a replay
  // resumed at step 1, x is 0 and y the immediate fea4_q, step 0's EA + 4 kept
  // for it. Either way nothing is added in front of x's register read.
  // An integer update load's step 1 (rA = EA) takes x the same way, EX's sum
  // as step 0 leaves EX, with the immediate 0 (id_xuea, above).
  logic       ex_fd0;                                  // EX holds an FP double's step 0
  logic [31:0] fea_q, fea4_q;
  logic [31:0] fimm_q;                                 // step 1's immediate: 4, or after a replay fea4_q
  wire        id_xfea  = q_pd.fdx && id_s1;
  // (R140: one LUT of the head's predecode and id_s1, keep; through id_xfea it was two, in front of x's
  // forward select: ppc_cpu spike, h0 -> id_xfea -> id_xz -> x_k -> x_pre -> op_x, -1.36 ns at 120 MHz)
  // (ofy) a dont_touch cell: left to synthesis, its id_s1 term was a LUT shared with id_yreg (comb~220), a
  // level more (rak_s5: g_sl[0].e0[3] -> comb~220 -> id_xz (28 loads) -> lu2_ld[0]~3 -> x_pre~4 -> x_pre[14] -> op_x,
  // -0.909 ns at 100 MHz)
  // masks, inputs i[5:0]: XZ {uea, fdx, id_s1, ra0, az, xs}; YI {uea, fdx, id_s1, yreg, yreg, yreg}; for an operand's
  // selects (SE, SB, SF: no ID term) {w, m, l, e, e, e}; for y's (YB, YF) {w, m, l, e, y_id, y_id}
  // (oxd) op_xt's D cell: i = {x_pre, e_al, x_lec, r_late, x_se, x_se}: x_pre | (LU2_FL && x_lec && e_al) |
  // (x_se && r_late), x_se read at i[5] (i[4] the same net)
  function automatic logic [63:0] oxd_mask(input bit fl);
    for (int n = 0; n < 64; n++)
      oxd_mask[n] = n[0] || (fl && n[2] && n[1]) || (n[5] && n[3]);
  endfunction
  function automatic logic [63:0] of_mask(input int k);
    for (int n = 0; n < 64; n++)
      case (k)
        0: of_mask[n] = (!n[0] && n[1] && n[2]) || (n[3] && (n[4] || n[5]));
        1: of_mask[n] = n[0] && !(n[3] && (n[4] || n[5]));
        2: of_mask[n] = n[2];                                            // EX's early result (e)
        3: of_mask[n] = !n[2] && !n[3] && !n[4] && !n[5];                 // the base: none of e, l, m, w
        4: of_mask[n] = !n[2] && !n[3] && (n[4] || n[5]);                 // the forward: not e, not l, m or w
        5: of_mask[n] = !n[0] || (!n[2] && !n[3] && !n[4] && !n[5]);      // y's base: not a register, or as SB
        6: of_mask[n] = n[0] && !n[2] && !n[3] && (n[4] || n[5]);        // y's forward
        7: of_mask[n] = n[0] && n[2];                                    // y's early result: y_id && e
        default: of_mask[n] = n[0] && n[1];                              // (ofy3) an AND of two: i[0] && i[1]
      endcase
  endfunction
  localparam logic [63:0] OF_XZ = of_mask(0), OF_YI = of_mask(1), OF_SE = of_mask(2), OF_SB = of_mask(3), OF_SF = of_mask(4),
                          OF_YB = of_mask(5), OF_YF = of_mask(6), OF_YE = of_mask(7), OF_AND = of_mask(8);
  wire id_xz;
  ppc_lut6 #(.M (OF_XZ)) u_xz (.i ({q_pd.uea, q_pd.fdx, id_s1, q_pd.ra0, q_pd.az, q_pd.xs}), .o (id_xz));
`ifdef VERILATOR
  always_ff @(posedge clk) if (R1C && !rst && id_xz != (id_xzero || id_xfea || id_xuea)) $fatal(1, "id_xz flat");
`endif
  wire        id_yreg  = q_pd.yreg && !(id_s1 && (q_pd.fdx || q_pd.uea));   // !id_xfea && !id_xuea
  // y's immediate, by the predecoded form (the decoder's id_u.imm, built here
  // from the raw fields)
  logic [31:0] id_imm;
  // lmw / stmw: d + 4 x step without an adder in ID, counted as the step
  // advances like id_rs_q (the adder was in front of y's capture)
  logic [31:0] imm4_q;
  // (R140) imm4_q is read only in a later step (!id_s0). Every redirect but a replay's leaves id_s0 set, and the
  // next later step follows a step 0 leaving ID, which loads imm4_q from the word, so its value after any other
  // redirect is never read: it loads on the replay's redirect alone (im_rp, from registers and WB's hold; with
  // m_kp and WB held the only redirect is a fired trap's) and on ID's advance without the redirect. The
  // redirect (MEM's zero detect, the branch's mispredict) was three levels in front of its 32 enables (c7_s1:
  // m.result -> the zero detect -> br_mis -> redirect -> imm4_q, -1.38 ns at 110 MHz)
  wire         im_rp  = m_kp && m.rp && !sl_flt && (!wb_hold || wb_trap);
  // (ida) ID's advance without EX's hold (ia_c, u_qta below: the pop's load-use cell without id_last), then EX's
  // hold; imm4_q's enable is one cell of im_rp, ia_c and the pop's hold parts (im_en, u_ime below). Through im_adv (a map
  // LUT of d_valid, ex_hold, load_use_d1 and its own parts) the hold was three LUTs from the enable's 32 loads
  // (r21cstf_s3: m.is_load -> lu_rest -> lu_d1e -> load_use_d1 -> im_adv -> imm4_q[6]~1 -> imm4_q, -0.600 ns; seven of 19
  // fits fail into imm4_q, five through m_rph / hx_r / ex_hold -> im_adv): now qh_r / q_qx / mis_hold -> u_ime, and the
  // load-use terms -> u_qta -> u_ime.
  // im_adv itself one fixed cell (u_iad, below) of ex_hold, the load-use terms and ia_x = id_valid && !fp_haz: as a net
  // the map folded it into each reader (p24B_ida_v1: ex_hold 116 -> 120 loads), and as a cell of ia_c and ex_hold it put
  // the load-use terms a LUT deeper into id_rs_q / id_lst_q / ex_valid (p24B_ida_v2: m.is_load 6 -> 7)
  // (ia_c, im_en, im_adv are declared with id_adv, above)
`ifdef VERILATOR
  logic [31:0] imm4_c;                                 // the old form, for the check
  always_ff @(posedge clk)
    if (redirect)    imm4_c <= {{16{m.insn[15]}}, m.insn[15:0]} + {25'd0, m.step, 2'b00};
    else if (id_adv) imm4_c <= (id_s0 ? {{16{q_hi[15]}}, q_hi[15:0]} : imm4_c) + 32'd4;
  always_ff @(posedge clk) begin
    if (R1C && !rst && im_rp != (redirect && m_kp && m.rp && !sl_flt)) $fatal(1, "imm4_q: the replay's redirect");
    if (R1C && !rst && id_valid && !id_s0 && q_pd.immk == 3'd4 && imm4_q != imm4_c)
      $fatal(1, "imm4_q %08X read against the old form %08X", imm4_q, imm4_c);
  end
`endif
  always_ff @(posedge clk)
    if (im_en)       imm4_q <= im_rp ? {{16{m.insn[15]}}, m.insn[15:0]} + {25'd0, m.step, 2'b00}   // a replay resumes here
                                         : (id_s0 ? {{16{q_hi[15]}}, q_hi[15:0]} : imm4_q) + 32'd4;     // (ida: im_rp || im_adv)
  always_comb begin
    case (q_pd.immk)
      3'd1:    id_imm = {16'd0, q_hi[15:0]};
      3'd2:    id_imm = {q_hi[15:0], 16'd0};
      3'd3:    id_imm = {27'd0, q_hi[15:11]};
      3'd4:    id_imm = id_s0 ? {{16{q_hi[15]}}, q_hi[15:0]} : imm4_q;   // d + 4 x step
      3'd5:    id_imm = 32'd0;
      3'd6:    id_imm = 32'hFFFF_FFFF;
      3'd7:    id_imm = {q_hi[19:16], 28'd0};
      default: id_imm = {{16{q_hi[15]}}, q_hi[15:0]};
    endcase
    if (id_xfea) id_imm = fimm_q;
    if (id_xuea) id_imm = 32'd0;                      // an update load's rA = step 0's EA + 0
  end

  // (both fields compared, then chosen: the compare does not wait on the
  // field mux)
  wire        x_ex  = (!id_xz && ex_w && (id_xs ? qe_e[2] : qe_e[0])) ||
                      (id_xfea && ex_valid && ex_fd0) || (id_xuea && ex_valid);
  wire        y_ex  = id_yreg && ex_w && qe_e[1];
`ifdef VERILATOR
  // cpu140 (the xra triage): a step 1 that takes its x from EX's sum (an FP double's second word, id_xfea; an update
  // load's rA, id_xuea) must leave ID in the cycle its own step 0 is in EX, unless a replay resumed it at step 1
  // (x = 0, y = fea4_q): x_ex has no other source for it
  logic inv_rs1;
  always_ff @(posedge clk)
    if (rst) inv_rs1 <= 1'b0;
    else if (redirect) inv_rs1 <= m_kp && m.rp && !sl_flt && m.step == 5'd1;
    else if (id_adv) inv_rs1 <= 1'b0;
  always_ff @(posedge clk)
    if (!rst && id_adv && !inv_rs1 && ((id_xfea && !(ex_valid && ex_fd0)) || (id_xuea && !(ex_valid && ex_u.pc == id_u.pc))))
      $fatal(1, "cpu140 invariant: step 1 of %08X leaves ID without its step 0 in EX", id_u.pc);
`endif
  wire        a_ex  = ex_w && qe_e[0];
  wire        s_ex  = ex_w && qe_e[3];
  // (MEM is always empty when a resumed step 1 is in ID: no id_xfea here)
  wire        x_m   = !id_xzero && m.valid && (id_xs ? qf_m[2] : qf_m[0]);
  wire        y_m   = id_yreg && m.valid && qf_m[1];
  wire        a_m   = m.valid && qf_m[0];
  wire        s_m   = m.valid && qf_m[3];
  wire        x_wb  = !id_xz && wb_valid && (id_xs ? qf_w[2] : qf_w[0]);
  wire        y_wb  = id_yreg && wb_valid && qf_w[1];
  wire        a_wb  = wb_valid && qf_w[0];
  wire        s_wb  = wb_valid && qf_w[3];

  // ---------------------------------------------------------------- load-use 2 (LU2)
  // The 603e's cache-hit load is 2:1 (table 6-6): its consumer executes two cycles after the load does.
  // Here a load's word arrives in WB, so a consumer captured from WB enters EX three cycles after the
  // load. With LU2 the consumer leaves ID while the load is in MEM, the cycle of its D-cache lookup, and
  // takes the predicted way's word as the data RAMs give it (d_eword), aligned by the load's byte selects
  // (e_jq, e_dq: WB's la_ix and mg_isd, registered a stage early), through the capture's x_pre (EX's
  // forward and the last LUT are as before). Whether that word was the answer is known in the next
  // cycle, from registers: the load is then in WB, and its answer comes with d_eok (no fill word,
  // single read or store-buffer byte in it, ppc_dcache). EX then runs as if the consumer had been
  // captured from WB. Otherwise (a miss, a hit in the other way, a store's bytes in the word) EX holds
  // (lsh) until the answer, and the operands that took the early word are loaded with WB's word in the
  // cycle it arrives (rl_*, through the capture's WB input), as ID would have captured it; EX runs the
  // cycle after, as the consumer would have entered EX from ID. So a miss costs what it did, a hit a
  // cycle less. The load: an integer load whose request was made as it left EX, in one access, not
  // halfword-algebraic (the sign would be a level more), not answered yet (lu2_m). An operand takes it
  // where it uses the field (the predecode's ua, ub, us), the field is the load's rd and EX's uop does
  // not write that register (EX's forward is younger).
  logic [3:0][1:0] e_jq;                               // MEM's load: the byte of d_eword for result byte r
  logic [3:0]      e_dq;                               // ... and whether result byte r is data (else zero)
  logic            m_lsp_q;                            // MEM's uop is such a load (with m.valid)
  logic            ex_lsw, ex_lsf;                     // EX's uop took the early word: until confirmed or
                                                       // reloaded; its first cycle in EX
  logic [3:0]      ex_lso;                             // the operands that took it: x, y, a, s
  wire        x_ld  = lu2_m && !id_xz && (id_xs ? q_pd.us && qe_m[2] : q_pd.ua && qe_m[0]) && !x_ex;
  wire        y_ld  = lu2_m && id_yreg && q_pd.ub && qe_m[1] && !y_ex;
  wire        a_ld  = lu2_m && q_pd.xs && q_pd.ua && qe_m[0] && !a_ex;   // rlwimi's insert
  wire        s_ld  = lu2_m && q_pd.us && qe_m[3] && !s_ex;
  wire  [3:0] lu2_ld = {s_ld, a_ld, y_ld, x_ld};
  logic [31:0] e_al;                                   // d_eword aligned
  logic [3:0]  x_le, y_le, a_le, s_le;                 // [r]: result byte r takes e_al
  logic [3:0]  x_lz, y_lz, a_lz, s_lz;                 // ... takes zero
  // (EWL: each way's word aligned, keep, then the way)
  wire [3:0][31:0] e_alw;
  genvar ewg, ewr;
  generate if (EWL) begin : g_ewl
    for (ewg = 0; ewg < 4; ewg = ewg + 1) begin : g_ew
      for (ewr = 0; ewr < 4; ewr = ewr + 1) begin : g_r
        (* keep = 1 *) wire [7:0] a = LU2_AL ? d_ew4[ewg][31 - 8*e_jq[ewr] -: 8] : d_ew4[ewg][31 - 8*ewr -: 8];
        assign e_alw[ewg][31 - 8*ewr -: 8] = a;
      end
    end
  end else begin : g_newl
    assign e_alw = '0;
  end
  endgenerate
  always_comb
    for (int r = 0; r < 4; r++) begin
      e_al[31 - 8*r -: 8] = EWL ? e_alw[d_epw][31 - 8*r -: 8] :
                            LU2_AL ? d_eword[31 - 8*e_jq[r] -: 8] : d_eword[31 - 8*r -: 8];
      x_le[r] = x_ld && e_dq[r]; x_lz[r] = x_ld && !e_dq[r];
      y_le[r] = y_ld && e_dq[r]; y_lz[r] = y_ld && !e_dq[r];
      a_le[r] = a_ld && e_dq[r]; a_lz[r] = a_ld && !e_dq[r];
      s_le[r] = s_ld && e_dq[r]; s_lz[r] = s_ld && !e_dq[r];
    end
  // lu2_cf: confirmed (EX's first cycle, the load's answer in WB, and it is the early word); lsh: EX holds;
  // lu2_rl: the answer is here and is not the early word: reload (all three below, after ans_wb)
  logic       lu2_cf, lsh, lu2_rl;
  // (R140) each operand's reload is one LUT of the D-cache's d_valid and d_eok and registers (rl_e*), and it
  // chooses WB's word last, at the operand register's input: through ans_wb and lu2_rl it was two levels
  // in front of the forward select and the capture (ppc_cpu spike: d_valid_q -> ans_wb -> rl_x -> x_k ->
  // x_pre -> op_x, -2.02 ns at 120 MHz)
  (* keep = 1 *) wire rl_ex = LU2 && ex_lsw && wb_out && ex_lso[0];
  (* keep = 1 *) wire rl_ey = LU2 && ex_lsw && wb_out && ex_lso[1];
  (* keep = 1 *) wire rl_ea = LU2 && ex_lsw && wb_out && ex_lso[2];
  (* keep = 1 *) wire rl_es = LU2 && ex_lsw && wb_out && ex_lso[3];
  wire        rl_x = rl_ex && d_valid && !(ex_lsf && d_eok), rl_y = rl_ey && d_valid && !(ex_lsf && d_eok),
              rl_a = rl_ea && d_valid && !(ex_lsf && d_eok), rl_s = rl_es && d_valid && !(ex_lsf && d_eok);
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && {rl_s, rl_a, rl_y, rl_x} != ({4{lu2_rl}} & ex_lso)) $fatal(1, "LU2 reloads by operand against lu2_rl");
`endif
`ifdef VERILATOR
`ifndef LU2_NOCHK
  // (LU2_NOCHK: off in the planted-fault runs, which the benches' comparison must catch)
  // every operand that waits on the MEM load and leaves ID with the wait waived takes the early word
  // or EX's younger result; a confirmed early word is WB's word, as ID would have captured it
  always_ff @(posedge clk)
    if (!rst && LU2 && id_adv && lu_m && lu2_w0 && (!d_valid || lu2_wbo) &&
        ((q_pd.ua && qe_m[0] && !(q_pd.xs ? (a_ld || a_ex) : (x_ld || x_ex || id_xz))) ||
         (q_pd.ub && qe_m[1] && !(y_ld || y_ex)) || (q_pd.us && qe_m[3] && !(s_ld || s_ex))))
      $fatal(1, "LU2: %08X leaves ID on the early word with an operand not covered (x %b y %b a %b s %b)", q_hi, x_ld, y_ld, a_ld, s_ld);
  always_ff @(posedge clk)
    if (!rst && LU2 && lu2_cf && ((ex_lso[0] && op_x != ld_val) || (ex_lso[1] && op_y != ld_val) ||
                                  (ex_lso[2] && op_a != ld_val) || (ex_lso[3] && op_s != ld_val)))
      $fatal(1, "LU2: confirmed early word against WB's: x %08X y %08X a %08X s %08X, WB %08X (%b)", op_x, op_y, op_a, op_s, ld_val, ex_lso);
  always_ff @(posedge clk)
    if (!rst && LU2 && ex_lsw && ex_lsf && !(wb_valid && wb_isld && wb_out))
      $fatal(1, "LU2: an early word in EX with no load waiting in WB");
`endif
`endif
`ifdef VERILATOR
  // an integer update load's step 1 leaves ID only behind its own step 0 in EX
  always_ff @(posedge clk)
    if (!rst && id_adv && id_xuea && !(ex_valid && ex_first && !ex_ifault && ex_u.op == OP_LOAD && ex_u.insn == q_hi))
      $fatal(1, "update load %08X: step 1 leaves ID without its step 0 in EX", q_hi);
  // id_xuea from the predecode against the raw word, wherever ID holds a uop
  always_ff @(posedge clk)
    if (!rst && id_valid && !q_pd.ifault &&
        id_xuea != (id_s1 && (q_hi[31:26] == 6'd33 || q_hi[31:26] == 6'd35 || q_hi[31:26] == 6'd41 || q_hi[31:26] == 6'd43 ||
                              (q_hi[31:26] == 6'd31 && (q_hi[10:1] == 10'd55 || q_hi[10:1] == 10'd119 ||
                                                        q_hi[10:1] == 10'd311 || q_hi[10:1] == 10'd375)))))
      $fatal(1, "update load kind of %08X (step 1 %b) against the raw word", q_hi, id_s1);
  // the early compares against the live ones, wherever ID holds a uop
  always_ff @(posedge clk)
    if (!rst && id_valid)
      for (int p = 0; p < 3; p++) begin
        automatic logic [4:0] rd = p == 0 ? ex_u.rd : p == 1 ? m.rd : wb_rd;
        automatic logic [3:0] qe = p == 0 ? qe_e : p == 1 ? qe_m : qe_w;
        // (EX's from id_rdf: the decoder's rd where a valid EX uop writes a GPR)
        if ((p != 0 || (ex_valid && ex_u.rd_we)) && qe != {rd == id_rs, rd == q_hi[25:21], rd == q_hi[15:11], rd == q_hi[20:16]})
          $fatal(1, "early register compare, stage %0d: %b against %b", p, qe,
                 {rd == id_rs, rd == q_hi[25:21], rd == q_hi[15:11], rd == q_hi[20:16]});
      end
  always_ff @(posedge clk)
    if (!rst && id_valid && (qf_m != (qe_m & {4{m.rd_we && !m.is_load}}) || qf_w != (qe_w & {4{wb_rd_we}})))
      $fatal(1, "early forward selects: MEM %b / %b, WB %b / %b", qf_m, qe_m, qf_w, qe_w);
`endif
  // 0 base, 1 MEM, 2 WB's arriving load word, 3 WB's result; MEM is younger
  function automatic logic [1:0] fw_k(input logic in_m, input logic in_wb, input logic live);
    fw_k = in_m ? 2'd1 : !in_wb ? 2'd0 : live ? 2'd2 : 2'd3;
  endfunction
  function automatic logic [31:0] fw_mux(input logic [1:0] k, input logic [31:0] b, input logic [31:0] vm,
                                         input logic [31:0] vl, input logic [31:0] vw);
    fw_mux = (k == 2'd0) ? b : (k == 2'd1) ? vm : (k == 2'd2) ? vl : vw;
  endfunction
  (* keep = 1 *) wire [1:0] x_k = fw_k(x_m, x_wb, wb_live);   // (LU2's reload, WB's arriving word: at op_x, R140)
  // y's select (R108): ID's term (id_yreg) one LUT from the queue head (the update-load kind
  // predecoded, pd.uea), WB's terms from registers, and MEM's valid bit and select into y_k itself:
  // y_k is two LUTs from the head and one from m.valid (it was three from the head: h0 -> id_yreg ->
  // y_k -> op_y led the 100 MHz release build; with MEM's term formed beside WB's, m.valid was three)
  // (ofy) y_id a cell of the head's registers (it was comb~220 -> y_id, two: rak_s2 g_sl[0].e0[3] -> comb~220 ->
  // y_id -> y_k[0] -> y_pre~0 (33 loads) -> y_pre~18 (22) -> y_pre[17] -> op_c~17 -> op_c, 7 LUTs, -1.024 ns)
  wire       y_id;
  ppc_lut6 #(.M (OF_YI)) u_yid (.i ({q_pd.uea, q_pd.fdx, id_s1, q_pd.yreg, q_pd.yreg, q_pd.yreg}), .o (y_id));
  (* keep = 1 *) wire       y_wl = wb_valid && qf_w[1] && !wb_live;
  (* keep = 1 *) wire       y_w  = wb_valid && qf_w[1];
  (* keep = 1 *) wire [1:0] y_k = {y_id && !(m.valid && qf_m[1]) && y_w, y_id && ((m.valid && qf_m[1]) || y_wl)};
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && y_k != fw_k(y_m, y_wb, wb_live)) $fatal(1, "y_k by ID's term last against fw_k");
`endif
  (* keep = 1 *) wire [1:0] a_k = fw_k(a_m, a_wb, wb_live);
  (* keep = 1 *) wire [1:0] s_k = fw_k(s_m, s_wb, wb_live);
  // The capture as two LUTs side by side, the base (register file or
  // immediate) and the forward (MEM, WB's arriving word, WB), and the choice
  // between them in x_pre below: one LUT of five inputs, so a forward select
  // is three levels from MEM's valid bit, not five (R63 batch 6 full build:
  // m.valid into op_x through the 4:1 built three deep). Same values as
  // fw_mux.
  (* keep = 1 *) wire [31:0] x_b   = id_xz ? 32'd0 : id_xrf;
  (* keep = 1 *) wire [31:0] y_b   = id_yreg ? rf_rb : id_imm;
  wire [31:0] a_b   = rf_ra;
  wire [31:0] s_b   = rf_rs;
  function automatic logic [31:0] fw_fwd(input logic [1:0] k, input logic [31:0] vm, input logic [31:0] vl,
                                         input logic [31:0] vw);
    fw_fwd = !k[1] ? vm : !k[0] ? vl : vw;           // k = 1, 2, 3
  endfunction
  (* keep = 1 *) wire [31:0] x_fw = fw_fwd(x_k, m.result, ld_val, wb_result);
  // (ofy) y's forward select without ID's term: y_fw is read only where y_k != 0, which needs y_id, and there
  // y_k is y_kp; so y_fw is one LUT of registers' terms after MEM's and WB's (y_id no longer in front of it)
  // (ofy2) y_kp of m.valid and qf_m[1] themselves: with MEM's term a kept net of its own (y_mq), the map built
  // y_kp on it, a LUT more from m.valid than y_k had (cmb1_s6's worst: m.valid -> y_mq -> y_kp[0] -> y_fw -> y_pre ->
  // op_c, -0.759 ns); the select cells take a private copy (u_ymc)
  // (ofy4) y_kp's two bits as fixed cells of the registers (m.valid, qf_m[1], wb_valid, qf_w[1], wb_live_q): as
  // kept wires they were built on the kept y_w and y_wl (wb_valid -> y_w -> y_wl -> y_kp[0], three LUTs before y_fw's
  // 32-load select; r5lup2_s5's worst, -0.914; cmb1_s1's wb_valid -> y_w -> y_kp[1] -> y_fw -> y_pre -> op_c, -1.306).
  // a_k / s_k are one LUT of the same registers; now y_kp is too.
  function automatic logic [63:0] ykp_mask(input int k);   // {wb_live, wb_live, qf_w, wb_valid, qf_m, m.valid}
    for (int n = 0; n < 64; n++)
      ykp_mask[n] = (k == 0) ? ((n[0] && n[1]) || (n[2] && n[3] && !n[4])) : (!(n[0] && n[1]) && n[2] && n[3]);
  endfunction
  localparam logic [63:0] YKP_0 = ykp_mask(0), YKP_1 = ykp_mask(1);
  wire [1:0] y_kp;
  ppc_lut6 #(.M (YKP_0)) u_ykp0 (.i ({wb_live, wb_live, qf_w[1], wb_valid, qf_m[1], m.valid}), .o (y_kp[0]));
  ppc_lut6 #(.M (YKP_1)) u_ykp1 (.i ({wb_live, wb_live, qf_w[1], wb_valid, qf_m[1], m.valid}), .o (y_kp[1]));
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && y_kp != {!(m.valid && qf_m[1]) && y_w, (m.valid && qf_m[1]) || y_wl}) $fatal(1, "ofy4: y_kp");
`endif
  (* keep = 1 *) wire [31:0] y_fw = fw_fwd(y_kp, m.result, ld_val, wb_result);
  (* keep = 1 *) wire [31:0] a_fw = fw_fwd(a_k, m.result, ld_val, wb_result);
  (* keep = 1 *) wire [31:0] s_fw = fw_fwd(s_k, m.result, ld_val, wb_result);
  wire [31:0] x_cap = x_k == 2'd0 ? x_b : x_fw;
  wire [31:0] y_cap = y_k == 2'd0 ? y_b : y_fw;
  wire [31:0] a_cap = a_k == 2'd0 ? a_b : a_fw;
  wire [31:0] s_cap = s_k == 2'd0 ? s_b : s_fw;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (x_cap != fw_mux(x_k, x_b, m.result, ld_val, wb_result) || y_cap != fw_mux(y_k, y_b, m.result, ld_val, wb_result) ||
        a_cap != fw_mux(a_k, a_b, m.result, ld_val, wb_result) || s_cap != fw_mux(s_k, s_b, m.result, ld_val, wb_result))
      $fatal(1, "operand capture against fw_mux");
`endif

  wire [31:0] x_val = op_x;
  wire [31:0] y_val = op_y;
  wire [31:0] a_val = op_a;
  wire [31:0] s_val = op_s;

  // special registers as EX sees them: the MEM stage's pending write, else committed
  // CR0 from Rc is formed here, from MEM's registered result, not after EX's adder
  // CR0 from Rc and a compare's field are both put into CR here, in MEM, from
  // registered values, not after EX's adder and comparator (R23 timing)
  // A CR writer carries only the bits it writes (crm) and their values; they
  // are merged into the committed CR here, so no uop copies the whole
  // forwarded CR into MEM (R23 timing). m_cr is CR as it will be once this
  // uop commits: what EX's readers see while it is in MEM.
  //
  // CR0 from Rc (m_cr0) waits on the result's zero detect, the latest input of
  // all, so it is kept apart (m_crn is CR without it) and each reader in EX
  // takes it through a registered select of its own, as the last level before
  // its result (R23 timing).
  wire        m_z   = (m.result == 32'd0);
  wire [3:0]  m_cr0 = {m.result[31], !m.result[31] && !m_z, m_z, m.xer[31]};
  wire [3:0]  m_cr0z0 = {m.result[31], !m.result[31], 1'b0, m.xer[31]};   // m_cr0 for m_z = 0
  wire [3:0]  m_cr0z1 = {m.result[31], 1'b0, 1'b1, m.xer[31]};            // ... for m_z = 1
  logic [31:0] m_crn, m_cr;
  always_comb begin
    // a compare's field: crm already marks it, so its value goes in under
    // the same mask, with no decode of the field number here
    m_crn = (cr_q & ~m.crm) | ((m.cmp_we ? {8{m.cmpv}} : m.mcrf0 ? {8{cr_q[31:28]}} : m.cr) & m.crm);
    m_cr = m_crn;
    if (m.rc0)
      m_cr[31:28] = m_cr0;
  end
  // Special registers forward from MEM only (they commit as MEM is left). As
  // for the GPRs, ID decides from the producer's decoded write flags and hands
  // EX a registered select, so MEM's own flags are off EX's paths (R23 timing).
  // sc, illegal and fired traps are never forwarded: each redirects, so
  // nothing that could read SRR0/SRR1/MSR is in EX before they commit.
  logic fs_cr, fs_rc0, fs_xer, fs_lr, fs_ctr, fs_srr0, fs_srr1;
  logic ex_w_cr, ex_w_xer, ex_w_lr, ex_w_ctr, ex_w_spr;
  wire [31:0] cr_in_n = fs_cr  ? m_crn : cr_q;          // CR0 from Rc not included (fs_rc0)
  wire [31:0] xer_in = fs_xer ? m.xer : xer_q;
  wire [31:0] lr_in  = fs_lr  ? m.lr  : lr_q;
  wire [31:0] ctr_in = fs_ctr ? m.ctr : ctr_q;
  // the BTB's register-target check (mx.rtm): the compares made on both
  // sources of the forward, from registers, and chosen by it (the compare
  // behind the forward mux led the first BTB spike's paths)
  wire        rt_eq  = (ex_u.bkind == BR_BCLR) ? (fs_lr  ? m.lr[31:2]  == rp_tgt : lr_q[31:2]  == rp_tgt)
                                               : (fs_ctr ? m.ctr[31:2] == rp_tgt : ctr_q[31:2] == rp_tgt);
  wire        ctr1_in = fs_ctr ? m.ctr1 : ctr1_q;

  // The two CR bits a branch (BI) or a CR logic op (crbA, crbB) reads. In ID,
  // each captures its value once the uop in MEM has committed; a writer one
  // step ahead, in EX now, is given a registered select by the kind of its
  // write: CR0 from Rc, a compare's field, or bits it carries in m.cr. EX then
  // has one mux per bit, with the zero detect at its last input, where it had
  // the zero detect, a 32-bit merge and a 32:1 select in line (R23 timing).
  logic       ex_cra, ex_crb;                          // the bit, as of MEM's commit
  logic [4:0] ex_cra_s, ex_crb_s;                      // writer ahead: Rc, compare, bit, field, mtcrf
  logic       ex_cra_s1x;                             // (brc3) ex_cra_s[1] && !ex_cra_s[0], loaded and held with them
  wire  [4:0] id_cba = id_u.crba;                      // also BI
  wire  [4:0] id_cbb = id_u.crbb;
  // does the writer in EX put bit b into m.cr (CR logic, mcrf, mcrxr, mtcrf,
  // stwcx.), from its registered kind and raw fields
  logic [3:0] ex_ck;
  logic [2:0] ex_kmsr;                                 // MSR writer: sc/illegal/trap, rfi, mtmsr
  // rlw*'s mask, MB..ME, formed in ID from the raw fields and registered: in EX
  // its compare and shifts were in front of the rotators' last level (R23 timing)
  wire  [31:0] id_m_lo = 32'hFFFF_FFFF >> q_hi[10:6];          // bits mb..31
  wire  [31:0] id_m_hi = 32'hFFFF_FFFF << (5'd31 - q_hi[5:1]); // bits 0..me
  wire  [31:0] id_mask = (q_hi[10:6] <= q_hi[5:1]) ? (id_m_lo & id_m_hi) : (id_m_lo | id_m_hi);
  logic [31:0] ex_mask;
  function automatic logic ck_hit(input logic [3:0] ck, input logic [4:0] b, input logic [4:0] crbd,
                                  input logic [2:0] crf, input logic [7:0] crm);
    ck_hit = (ck[0] && crbd == b) || (ck[1] && crf == b[4:2]) ||
             (ck[2] && crm[3'd7 - b[4:2]]) || (ck[3] && b[4:2] == 3'd0);
  endfunction
  // (crx) m_crv one fixed cell a bit: (m_vcr && m.crm[b]) ? m_crw[b] : cr_q[b], m_vcr a copy of m.valid; m_crw a
  // kept net (m_crn's and these cells' input)
  // (dont_merge: p24B_idc_v4 merged plain copies back into m.cmp_we / m.mcrf0 / m.valid, 64 / 64 / 119 loads; m_crw left to
  // synthesis: kept, it put cr_q a LUT deeper into ex_mfv through m_crn)
  (* dont_merge *) logic m_cwe2, m_mcf2, m_vcr;       // copies of m.cmp_we, m.mcrf0, m.valid (MEM's block)
  wire [31:0] m_crw = m.cmp_we ? {8{m.cmpv}} : m.mcrf0 ? {8{cr_q[31:28]}} : m.cr;
  function automatic logic [63:0] mcv_mask();          // i = {2'b0, cr_q[b], m_crw[b], m.crm[b], m_vcr}
    for (int n = 0; n < 64; n++) mcv_mask[n] = (n[0] && n[1]) ? n[2] : n[3];
  endfunction
  localparam logic [63:0] MCV_M = mcv_mask();
  wire [31:0] m_crv;
  genvar mcb;
  generate
  for (mcb = 0; mcb < 32; mcb = mcb + 1) begin : g_mcv
    ppc_lut6 #(.M (MCV_M)) u_mcv (.i ({2'b00, cr_q[mcb], m_crw[mcb], m.crm[mcb], m_vcr}), .o (m_crv[mcb]));
  end
  endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (m_crv != (m.valid ? m_crn : cr_q) || m_cwe2 != m.cmp_we || m_mcf2 != m.mcrf0 || m_vcr != m.valid))
      $fatal(1, "crx: m_crv's cells, the MEM copies");
`endif
  wire        id_cra = (m.valid && m.rc0 && id_cba[4:2] == 3'd0) ? m_cr0[2'd3 - id_cba[1:0]] : m_crv[5'd31 - id_cba];
  wire        id_crb = (m.valid && m.rc0 && id_cbb[4:2] == 3'd0) ? m_cr0[2'd3 - id_cbb[1:0]] : m_crv[5'd31 - id_cbb];
  // (BI's value without the CR0-from-Rc case, for the branch's two decisions)
  wire        cr_an  = ex_cra_s[1] ? m.cmpv[2'd3 - ex_u.crba[1:0]] :
                       ex_cra_s[2] ? m.crlb : ex_cra_s[3] ? m.crf4[2'd3 - ex_u.crba[1:0]] :
                       ex_cra_s[4] ? m.mtca : ex_cra;
  wire        cr_a   = ex_cra_s[0] ? m_cr0[2'd3 - ex_u.crba[1:0]] : cr_an;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ex_valid && ((ex_cra_s[4:2] != 3'd0 && cr_a != m.cr[5'd31 - ex_u.crba]) ||
                             (ex_crb_s[4:2] != 3'd0 && cr_b != m.cr[5'd31 - ex_u.crbb])))
      $fatal(1, "CR bit from the writer ahead: %b%b against %b%b (kinds %b %b)", cr_a, cr_b,
             m.cr[5'd31 - ex_u.crba], m.cr[5'd31 - ex_u.crbb], ex_cra_s, ex_crb_s);
`endif
  wire        cr_bn  = ex_crb_s[1] ? m.cmpv[2'd3 - ex_u.crbb[1:0]] :
                       ex_crb_s[2] ? m.crlb : ex_crb_s[3] ? m.crf4[2'd3 - ex_u.crbb[1:0]] :
                       ex_crb_s[4] ? m.mtcb : ex_crb;
  wire        cr_b   = ex_crb_s[0] ? m_cr0[2'd3 - ex_u.crbb[1:0]] : cr_bn;
  wire        res_in = !res_kill && ((m.valid && m.res_set) ? 1'b1 : (m.valid && m.res_clr) ? 1'b0 : res_q);
  // EX is an mcrf of CR0 with CR0's Rc producer in MEM (its value taken in MEM)
  wire        ex_mcrf0 = ex_valid && ex_u.op == OP_CRLOG && ex_u.insn[10:1] == 10'd0 &&
                         fs_rc0 && ex_u.crf_src == 3'd0;
  wire        id_a0  = ex_mcrf0 && id_cba[4:2] == ex_u.crf;
  wire        id_b0  = ex_mcrf0 && id_cbb[4:2] == ex_u.crf;

  // Generic SPRs in MLAB (study 8.4): SPRGs, BATs, DSISR, DAR, SDR1, HID0, the
  // 603e TLB-miss registers. SRR0 and SRR1 are flip-flops: an exception writes
  // both on one commit, and a second array write port would cost a copy.
  wire  [31:0] srr0_q, srr1_q;                        // (srs) fixed registers (below)
  // (area-cpu) 32 deep, not 64: of the SPR indices (ppc_pdw) only 26 are read from the array (2-5 SPRG0-3, 8 SDR1,
  // 9-11 HID0 / HID1 / IABR, 12 EAR, 19 RPA, 20-35 the BATs); 0-1, 6-7 and 13-18 are flip-flops. spr_slot folds the
  // index into five bits, one LUT a bit, in the LUTs the read and write addresses already pass through (keep): 32 x 20
  // MLABs, two for the word, where 64 deep took the 64 x 10 form and four. The flip-flops' indices written to the
  // array (mtspr DSISR ...) land on slots 6, 7, 13-15, which no read takes
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] spr_mem [0:31];
  function automatic logic [4:0] spr_slot(input logic [5:0] i);
    if (i >= 6'd20)      spr_slot = i[4:0] - 5'd4;      // the BATs, 16-31
    else case (i)
      6'd16:   spr_slot = 5'd6;
      6'd17:   spr_slot = 5'd7;
      6'd18:   spr_slot = 5'd13;
      6'd19:   spr_slot = 5'd0;                         // RPA (index 0, SRR0, is never written to the array)
      default: spr_slot = {1'b0, i[3:0]};
    endcase
  endfunction

  // The SPR number is decoded in ID and registered into EX with the uop, so the
  // decode is off EX's result path (R23 timing). mf_sel picks mfspr's source:
  // 0 generic/SRR, 1 XER, 2 LR, 3 CTR, 4 DEC, 5 TBL, 6 TBU, 7 PVR.
  // The SPR number is decoded at fetch (predecode) and registered into EX with
  // the uop, so the decode is off EX's result path (R23 timing).
  wire        id_spr_hit = q_pd.spr_idx != 6'd63;
  wire [5:0]  id_spr_idx = q_pd.spr_idx;
  wire [2:0]  id_mf_sel  = q_pd.mf_sel;
  logic [5:0] ex_spr_idx;

  wire [31:0] srr0_in  = fs_srr0 ? m.sprv : srr0_q;
  wire [31:0] srr1_in  = fs_srr1 ? m.sprv : srr1_q;

  // Move-from (mfspr, mftb, mfcr, mfmsr). Its source is read in ID and the
  // value captured into EX as it will stand once the uop in MEM commits, with
  // MEM's write folded in, as for the GPRs: the SPR array, SRR0/SRR1, XER, LR,
  // CTR, CR, MSR and PVR. Only a writer one step ahead is taken from MEM in EX,
  // each kind through a registered one-hot select, so EX's move-from value is
  // one AND-OR level from registers (R23 timing: the MLAB read and then an 8:1
  // select by SPR were on EX's result path). DEC and the timebase count every
  // tick, so they are still read in EX, as before.
  wire        id_k_spr = q_pd.rk == 5'd9 && !q_pd.mfcr && !q_pd.mfmsr;   // mfspr, mftb
  // the flip-flop SPRs: DSISR, DAR, the 603e table-search registers, and
  // HASH1/HASH2, formed here (2.1.2.4): HTABORG[0-6], then HTABORG[7-15] OR
  // the hash's upper nine bits under HTABMASK, then its lower ten, then zeros;
  // the primary hash is VSID[5-23] XOR the page index, the secondary its
  // complement (PEM 7.6.1.1)
  wire [31:0] h_ea   = last_i_q ? imiss_q : dmiss_q;
  wire [31:0] h_cmp  = last_i_q ? icmp_q : dcmp_q;
  wire [18:0] h_pri  = h_cmp[25:7] ^ {3'd0, h_ea[27:12]};
  wire [18:0] h_sec  = ~h_pri;
  wire [31:0] hash1  = {sdr1_q[24:18], sdr1_q[17:9] | (h_pri[18:10] & sdr1_q[8:0]), h_pri[9:0], 6'd0};
  wire [31:0] hash2  = {sdr1_q[24:18], sdr1_q[17:9] | (h_sec[18:10] & sdr1_q[8:0]), h_sec[9:0], 6'd0};
  logic [31:0] id_fspr;
  logic        id_isf;
  always_comb begin
    id_isf = 1'b1;
    case (id_spr_idx)
      6'd6:    id_fspr = dsisr_q;
      6'd7:    id_fspr = dar_q;
      6'd13:   id_fspr = dmiss_q;
      6'd14:   id_fspr = dcmp_q;
      6'd15:   id_fspr = hash1;
      6'd16:   id_fspr = hash2;
      6'd17:   id_fspr = imiss_q;
      6'd18:   id_fspr = icmp_q;
      default: begin id_fspr = 32'd0; id_isf = 1'b0; end
    endcase
  end
  wire [31:0] id_spr_v = (m.valid && m.spr_we && m.spr == id_spr_idx) ? m.sprv :
                         (id_spr_idx == 6'd0) ? srr0_q : (id_spr_idx == 6'd1) ? srr1_q :
                         id_isf ? id_fspr : spr_mem[spr_ra];
  wire [31:0] xer_nx   = (m.valid && m.xer_we) ? m.xer : xer_q;
  wire [31:0] lr_nx    = (m.valid && m.lr_we)  ? m.lr  : lr_q;
  wire [31:0] ctr_nx   = (m.valid && m.ctr_we) ? m.ctr : ctr_q;
  // id_mfv as one AND-OR of every source under a select formed from the
  // queue head's predecode alone (two levels), MEM's SPR forward choosing
  // last: as the case, the SPR index's decode and the forward compare were
  // five levels of select in front of ex_mfv (a round-2 cached full build,
  // h0 into ex_mfv, -0.57 ns). id_mfv_c is the case form, kept for the check.
  wire        mk0   = !q_pd.mfcr && !q_pd.mfmsr;
  wire        ksp   = mk0 && id_mf_sel == 3'd0 && id_spr_hit;
  wire [5:0]  ix    = id_spr_idx;
  // the array's read address through a LUT of its own (as the register
  // files'): Quartus otherwise copies the queue head into the array's
  // address register, and the pop's next state then reaches it (a round-2
  // cached full build, wk_act into spr_mem's rdaddr_reg)
  wire [31:0] pvr_v = pvr_alt ? PVR2 : PVR;
  (* keep = 1 *) wire [4:0] spr_ra = spr_slot(id_spr_idx);
  wire        k_arr = ksp && !(ix == 6'd0 || ix == 6'd1 || ix == 6'd6 || ix == 6'd7 || (ix >= 6'd13 && ix <= 6'd18));
  wire [31:0] id_mfb = ({32{q_pd.mfcr && !q_pd.mfmsr}} & (m.valid ? m_cr : cr_q)) | ({32{q_pd.mfmsr}} & msr_q) |
                       ({32{mk0 && id_mf_sel == 3'd1}} & xer_nx) | ({32{mk0 && id_mf_sel == 3'd2}} & lr_nx) |
                       ({32{mk0 && id_mf_sel == 3'd3}} & ctr_nx) | ({32{mk0 && id_mf_sel == 3'd7}} & pvr_v) |
                       ({32{ksp && ix == 6'd0}} & srr0_q) | ({32{ksp && ix == 6'd1}} & srr1_q) |
                       ({32{ksp && ix == 6'd6}} & dsisr_q) | ({32{ksp && ix == 6'd7}} & dar_q) |
                       ({32{ksp && ix == 6'd13}} & dmiss_q) | ({32{ksp && ix == 6'd14}} & dcmp_q) |
                       ({32{ksp && ix == 6'd15}} & hash1) | ({32{ksp && ix == 6'd16}} & hash2) |
                       ({32{ksp && ix == 6'd17}} & imiss_q) | ({32{ksp && ix == 6'd18}} & icmp_q) |
                       ({32{k_arr}} & spr_mem[spr_ra]);
  wire        mfwd  = ksp && m.valid && m.spr_we && m.spr == ix;
  wire [31:0] id_mfv = mfwd ? m.sprv : id_mfb;
  logic [31:0] id_mfv_c;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && id_valid && id_mfv != id_mfv_c) $fatal(1, "flat move-from value %08X against %08X", id_mfv, id_mfv_c);
`endif
  always_comb begin
    case (id_mf_sel)
      3'd1:    id_mfv_c = xer_nx;
      3'd2:    id_mfv_c = lr_nx;
      3'd3:    id_mfv_c = ctr_nx;
      3'd7:    id_mfv_c = pvr_v;
      3'd0:    id_mfv_c = id_spr_hit ? id_spr_v : 32'd0;
      default: id_mfv_c = 32'd0;                         // DEC, TBL, TBU: read in EX
    endcase
    if (q_pd.mfcr)  id_mfv_c = m.valid ? m_cr : cr_q;
    if (q_pd.mfmsr) id_mfv_c = msr_q;
  end
  // EX's selects: mf_b the captured value; mf_f a writer one step ahead of
  // XER, LR, CTR, an SPR, CR; mf_c0 its CR0 from Rc; mf_t DEC, TBL, TBU
  wire  [31:0] ex_mfv;                                 // (hcp) fixed registers (below)
  logic        mf_b, mf_c0;
  logic [4:0]  mf_f;
  logic [2:0]  mf_t;
  (* dont_merge *) logic [2:0] mf_th;                  // (mft) mf_t's copy for mfg_d[31:16]
  wire  [4:0]  id_mf_f = {q_pd.mfcr && ex_valid && ex_w_cr,
                          id_k_spr && id_mf_sel == 3'd0 && ex_valid && ex_w_spr && ex_spr_idx == id_spr_idx,
                          id_k_spr && id_mf_sel == 3'd3 && ex_valid && ex_w_ctr,
                          id_k_spr && id_mf_sel == 3'd2 && ex_valid && ex_w_lr,
                          id_k_spr && id_mf_sel == 3'd1 && ex_valid && ex_w_xer};
  wire  [2:0]  id_mf_t = {id_k_spr && id_mf_sel == 3'd6, id_k_spr && id_mf_sel == 3'd5, id_k_spr && id_mf_sel == 3'd4};
  // (mf_c0's CR0 from Rc, behind MEM's zero detect, joins EX's result in its
  // late part, r_late, not here)
  wire  [31:0] mf_c0v  = {{4{mf_c0}} & m_cr0, 28'd0};
  // mfcr after a CR writer in MEM: mf_f[4] & m_crn with the select folded
  // into the mask a cycle early (mf4c = mf_f[4] & m.crm, mf4o = mf_f[4] &
  // ~m.crm, registered as EX is loaded), so the writer's bits are one LUT from
  // MEM's registers: through m_crn's merge and then the select, m.cmp_we
  // into EX's result led a round-1 uncached full build (into op_a)
  logic [31:0] mf4c, mf4o;
  wire mf_h;                                           // (mfh) the masks' copy of EX's hold, u_mfh below
  wire mf_h2;                                          // (mfh2) mf4o's copy of it, u_mfh2
  // (crx: m_crw is declared with m_crv, above)
  wire  [31:0] mf_nowe = ({32{mf_b}} & ex_mfv) | ({32{mf_f[0]}} & m.xer) | ({32{mf_f[1]}} & m.lr) |
                         ({32{mf_f[2]}} & m.ctr) | ({32{mf_f[3]}} & m.sprv) | (mf4o & cr_q) | (mf4c & m_crw);
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (mf4c != ({32{mf_f[4]}} & m.crm) || mf4o != ({32{mf_f[4]}} & ~m.crm)))
      $fatal(1, "mfcr's registered CR masks against mf_f[4] and m.crm");
`endif
  // (R140) the move-from value as four groups of at most six inputs (keep), each one LUT from registers, so
  // EX's early result is two levels from them: as mf_nowe, then mf_val, then r_early, MEM's LR into op_y was
  // five (ppc_cpu spike: mf_f -> mf_nowe -> r_early -> y_pre -> op_y, -1.53 ns at 120 MHz)
  (* keep = 1 *) wire [31:0] mfg_a = ({32{mf_b}} & ex_mfv) | ({32{mf_f[0]}} & m.xer) | ({32{mf_f[1]}} & m.lr);
  (* keep = 1 *) wire [31:0] mfg_b = ({32{mf_f[2]}} & m.ctr) | ({32{mf_f[3]}} & m.sprv) | (mf4o & cr_q);
  // (crx) mfg_c one fixed cell a bit of registers (tools/crx24b.py)
  function automatic logic [63:0] mfc_mask();          // i = {m.cr[b], crq0, cmpv, m_mcf2, m_cwe2, mf4c[b]}
    for (int n = 0; n < 64; n++) mfc_mask[n] = n[0] && (n[1] ? n[3] : n[2] ? n[4] : n[5]);
  endfunction
  localparam logic [63:0] MFC_M = mfc_mask();
  wire [31:0] mfg_c;
`ifdef VERILATOR
  logic [31:0] s1_mfgc;                                 // (s1) u_mfc from the shadow CR
  always_comb for (int b = 0; b < 32; b++) s1_mfgc[b] = MFC_M[{m.cr[b], sh_cr[28 + b % 4], m.cmpv[b % 4], m_mcf2, m_cwe2, mf4c[b]}];
`endif
  genvar mfb;
  generate
  for (mfb = 0; mfb < 32; mfb = mfb + 1) begin : g_mfc
    ppc_lut6 #(.M (MFC_M)) u_mfc (.i ({m.cr[mfb], cr_q[28 + mfb % 4], m.cmpv[mfb % 4], m_mcf2, m_cwe2, mf4c[mfb]}), .o (mfg_c[mfb]));
  end
  endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && mfg_c != (mf4c & m_crw)) $fatal(1, "crx: mfg_c's cells");
`endif
  (* keep = 1 *) wire [31:0] mfg_d = {({16{mf_th[0]}} & dec_q[31:16]) | ({16{mf_th[1]}} & tb_q[31:16]) | ({16{mf_th[2]}} & tb_q[63:48]),
                                      ({16{mf_t[0]}} & dec_q[15:0]) | ({16{mf_t[1]}} & tb_q[15:0]) | ({16{mf_t[2]}} & tb_q[47:32])};
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && mf_th != mf_t) $fatal(1, "mft: mf_t's copy");
`endif
  wire  [31:0] mf_now  = mfg_a | mfg_b | mfg_c | mf_c0v;
  wire  [31:0] mf_val  = mfg_a | mfg_b | mfg_c | mfg_d;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && (mf_now != (mf_nowe | mf_c0v) || mf_val != (mf_nowe | ({32{mf_t[0]}} & dec_q) | ({32{mf_t[1]}} & tb_q[31:0]) |
                                                              ({32{mf_t[2]}} & tb_q[63:32]))))
      $fatal(1, "the move-from value by groups");
`endif

  // ALU

  logic [31:0] alu_res, r_sum, r_rl, r_rr, r_clz, r_mid;
  logic        alu_ca, alu_ov;
  logic [3:0]  alu_cmp;

  ppc_alu u_alu (
    .op (ex_u.op), .x (x_val), .y (y_val), .a_ins (a_val),
    .cin (ex_u.cin), .ca_in (xer_in[29]), .so_in (xer_in[31]),
    .mask (ex_mask), .rlw_insert (ex_u.rlw_insert),
    .ltt (ex_ltt), .ext_h (ex_ext_h), .sel (ex_rsel[6:0]),
    .r_sum (r_sum), .r_rl (r_rl), .r_rr (r_rr), .r_clz (r_clz), .r_mid (r_mid),
    .ca_out (alu_ca), .ov_out (alu_ov), .cmp_out (alu_cmp)
  );

  // multiply / divide
  wire ex_is_md = ex_valid && ex_md;
  logic        md_done, md_ov;
  logic [31:0] md_res;
  logic        md_have;                                // result captured, waiting on MEM
  logic [31:0] md_res_q;
  logic        md_ov_q;

  ppc_muldiv u_md (
    .clk (clk), .rst (rst),        // a redirect never meets a divide in EX
    .start (md_start), .en (ex_md),
    .op (ex_u.op), .sg (ex_msg), .x (x_val), .y (y_val),
    .done (md_done), .result (md_res), .ov (md_ov)
  );

`ifdef VERILATOR
  // (mdu) the multiplier's sign extension from a register loaded with ex_u.op, not a compare of ex_u.op
  always_ff @(posedge clk) if (R1C && !rst && ex_md && ex_msg != (ex_u.op != OP_MULHU)) $fatal(1, "mdu: ex_msg");
`endif
  // A multiply/divide killed from MEM (m_kill) while it runs is let finish
  // and its result dropped (md_drop), so the kill needs nothing in EX's hold.
  logic       md_drop;
  wire        md_ready = (md_done && !md_drop) || md_have;
  wire        md_start = ex_is_md && !ex_md_busy && !md_have && !md_drop && !lsh;   // (LU2: not on an early word)
  wire [31:0] md_val   = md_res | ({32{md_have}} & md_res_q);   // md_res is zero unless done
  wire        md_ovv   = md_done ? md_ov  : md_ov_q;

  // branch
  wire        bo_noctr  = ex_u.bo[2];
  wire        bo_ctrz   = ex_u.bo[1];
  wire        bo_nocond = ex_u.bo[4];
  wire        bo_cond   = ex_u.bo[3];
  wire [31:0] ctr_dec   = ctr_in - 32'd1;
  wire        br_ctr_ok = bo_noctr || (!ctr1_in ^ bo_ctrz);         // CTR-1 != 0, from a flag
  // The decision for both values of MEM's zero detect (m_z, CR0[EQ] and
  // CR0[GT] of an Rc producer one step ahead), chosen by it last: the
  // detect was in front of BI's select, the decision and the redirect
  // (R63: MEM's result into redir_q and its fanout)
  function automatic logic br_tk(input logic cb, input br_kind_t k, input logic ctr_ok, input logic nocond,
                                 input logic cond);
    case (k)
      BR_B:              br_tk = 1'b1;
      BR_BC, BR_BCLR:    br_tk = ctr_ok && (nocond || cb == cond);
      default:           br_tk = nocond || cb == cond;
    endcase
  endfunction
  wire        cra_z0    = ex_cra_s[0] ? m_cr0z0[2'd3 - ex_u.crba[1:0]] : cr_an;
  wire        cra_z1    = ex_cra_s[0] ? m_cr0z1[2'd3 - ex_u.crba[1:0]] : cr_an;
  wire        brt_z0    = br_tk(cra_z0, ex_u.bkind, br_ctr_ok, bo_nocond, bo_cond);
  wire        brt_z1    = br_tk(cra_z1, ex_u.bkind, br_ctr_ok, bo_nocond, bo_cond);
  wire        br_taken  = m_z ? brt_z1 : brt_z0;
  // b's and bc's displacement, from the raw word as it enters EX (ex_bd):
  // the decoder's imm, used in EX for nothing else, was through its case
  // structure from the queue head into ex_u.imm (a D-36 cached full build)
  logic [31:0] ex_bd;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ex_valid && ex_u.op == OP_BRANCH && (ex_u.bkind == BR_B || ex_u.bkind == BR_BC) && ex_bd != ex_u.imm)
      $fatal(1, "branch displacement %08X against the decoder's %08X", ex_bd, ex_u.imm);
`endif
`ifdef VERILATOR
  // ex_fsfld from the raw word against the decoder's form, for FPSCR ops
  logic [2:0] ex_fsfld_d;
  always_ff @(posedge clk) begin
    if (!ex_hold) ex_fsfld_d <= id_u.fsop == 3'(FS_MCRFS) ? id_u.insn[20:18] : id_u.insn[25:23];
    if (!rst && ex_valid && ex_fsop != 3'd0 && ex_fsfld != ex_fsfld_d)
      $fatal(1, "FPSCR op field %0d against the decoder's %0d", ex_fsfld, ex_fsfld_d);
  end
`endif
  logic [31:0] br_target;
  always_comb begin
    case (ex_u.bkind)
      BR_B, BR_BC: br_target = (ex_u.aa ? 32'd0 : ex_u.pc) + ex_bd;
      BR_BCLR:     br_target = {lr_in[31:2], 2'b00};
      default:     br_target = {ctr_in[31:2], 2'b00};
    endcase
  end
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ex_valid && ex_u.op == OP_BRANCH) begin
      automatic logic cnd = bo_nocond || (cr_a == bo_cond);
      if (br_taken != (ex_u.bkind == BR_B ? 1'b1 : ex_u.bkind == BR_BC || ex_u.bkind == BR_BCLR ? br_ctr_ok && cnd : cnd))
        $fatal(1, "branch decision against BI");
    end
`endif

  // memory access
  assign alu_res = r_sum;
  wire [31:0] ea      = r_sum;
  // (isr) EX's load / store decode registered beside ex_u.op from id_opf (as ex_ls, ex_ld and ex_msg are), so
  // every use is a register, not a compare of ex_u.op: the core's D-cache request and the translation's tail read them
  // (d_xl, dq_ur / dq_un, dq_e, ls_mem; cmbH_s3: ex_u.op[5] -> Equal252 -> ... -> dq_e -> m_lsp_q -> d_valid_q, -1.405
  // ns at 100 MHz; p5_opt2's map: ex_u.op -> ls_mem~0 -> d_xlp~4 -> dq_ur -> dq_t, a LUT more than without opt).
  // They load whenever ex_u does (!ex_hold, outside reset), so they equal the compares from the first load on; before
  // it both registers and ex_u.op are at power-up 0, and OP_LOAD / OP_STORE are not 0. Checked every cycle.
  logic       ex_isl, ex_iss;
  wire        is_ld   = ex_isl;
  wire        is_st   = ex_iss;
  wire        st_ok   = !ex_u.cond || res_in;           // stwcx. stores only when reserved
`ifdef VERILATOR
  logic isr_seen;                                      // (isr) ex_u has loaded once since reset
  always_ff @(posedge clk) if (rst) isr_seen <= 1'b0; else if (!ex_hold) isr_seen <= 1'b1;
  always_ff @(posedge clk)
    if (R1C && !rst && isr_seen && {ex_isl, ex_iss} != {ex_u.op == OP_LOAD, ex_u.op == OP_STORE})
      $fatal(1, "isr: is_ld / is_st registers against ex_u.op");
`endif
  // the byte offset in the word, any size: from the operands' own two bits,
  // not the ALU's sum (its input logic for subtract was in front of the
  // split's hold and EX's redirect in a round-5 cached full build)
  wire [1:0]  boff    = op_x[1:0] + op_y[1:0];
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ex_valid && (is_ld || is_st) && boff != ea[1:0]) $fatal(1, "boff against the EA");
`endif
`ifdef R104_CHECK
  // (page crossings, R124) ea_x is the EA but in a split's second cycle once its first word has gone; that
  // second word, made, is in the first's page or the next; one whose first word replayed makes no request;
  // MEM's translation page is the EA's but for that second word
  always_ff @(posedge clk) begin
    if (!rst && ex_valid && (is_ld || is_st) && ea_x != ea + {29'd0, ex_s0ok, 2'b00}) $fatal(1, "ea_x against the EA");
    if (!rst && ex_s0ok && !ex_sp1) $fatal(1, "ex_s0ok outside a split's second cycle");
    if (!rst && ex_valid && ex_sp1 && !ex_s0ok && d_req) $fatal(1, "a split's second word requested without its first");
    if (!rst && m.valid && (m.is_load || m.req || m.rp) && !m_x4 && m_xpg != m.result[31:12])
      $fatal(1, "MEM's translation page is not the EA's");
    if (!rst && m.valid && m.rp && m_x4 && m_xpg != m.result[31:12] + 20'd1)
      $fatal(1, "a split's second word replayed in its first word's page (EA %08X)", m.result);
  end
`endif

  // Misaligned accesses (603e 2.2.3, 4.5.6). An integer halfword or word that
  // crosses a word boundary (mis_x) is split: in its first cycle in EX (mis_hold,
  // EX holding) the word at EA goes out on the lanes from EA on, as a uop of
  // its own into MEM with no effect but the access (m.sp0); in the next
  // (ex_sp1) the uop itself goes out at EA + 4 (ea_x's carry-in, once the
  // first word has gone: ex_s0ok) on the rest.
  // A load's first word is kept as it leaves WB (mis_w0) and merged with the
  // second, which WB takes a cycle for (wb_sp1). The alignment exception
  // instead (algn, taken from MEM as dcbz's, m_algc), before any access:
  // lmw / stmw (at step 0), lwarx, stwcx. and FP accesses not word-aligned;
  // with MSR[DR] = 1 an FP double crossing a page with no DBAT hit for its EA
  // (4.5.6.1.1: double-word operands "cause an alignment exception if the EA
  // ends in 0xFF9-FFF"). A halfword or word crossing a page is split as any
  // other, with DR = 1 too (4.5.3: "The 603e supports the crossing of page
  // boundaries"; study R124, xpage): its second word, at EA + 4, is translated
  // on its own page by the DBATs and the micro-TLB, and on a micro-TLB miss
  // replays from MEM with that page (m_xpg), taking its own DTLB miss or DSI
  // with DMISS / DAR its page's first byte ("a byte address in the first word
  // of the offending page", 4.5.3, table 4-11). The first word has then been
  // made: a store's bytes before the boundary are in memory (PEM 6.1.4), a
  // load writes nothing (the instruction is run again by the handler's rfi,
  // or the replay's refetch). String and LE accesses do not exist here.
  logic        ex_sp1, ex_s0ok, ex_lsm;                // the split's second cycle; its first word went; lmw / stmw
  // (ex_msw / ex_msh: an integer word / halfword access that may split,
  // registered from ID, so the split's hold is one LUT of registers and the
  // sum's low bits: from the op decode it led a round-4 full build, ex_u.op
  // through EX's hold into the fetch queue)
  logic        ex_msw, ex_msh;
  wire        ls_mem  = (is_ld || is_st) && ex_u.cop == 3'd0;
  wire        mis_x   = ex_msw ? boff != 2'd0 : ex_msh && boff == 2'd3;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ex_valid && !ex_ifault && {ex_msw, ex_msh} != ({2{ls_mem && !ex_u.fp && !ex_u.reserve && !ex_u.cond && !ex_lsm}} &
                                                 {ex_u.msize == 2'd2, ex_u.msize == 2'd1}))
      $fatal(1, "the split kind's registered bits: %b%b insn %08X op %0d cop %0d msize %0d step %0d first %b ifault %b", ex_msw, ex_msh, ex_u.insn, ex_u.op, ex_u.cop, ex_u.msize, ex_step, ex_first, ex_ifault);
`endif
  // (an exception in the uop's place, ex_xcm, is not held for; a replay or
  // the alignment exception, known late, holds the cycle and then leaves as
  // without a split, with no access: ex_s0ok says the first word went)
  // (R140: ex_xcm's terms in two parts, so ex_s0ok and the interrupt are one level from mis_hold, and
  // mis_hold one from each copy of EX's hold: ppc_cpu spike, ex_s0ok -> ex_xcm -> mis_hold -> fh_e ->
  // f_hold -> fa_q's enable, -1.63 ns at 120 MHz)
  (* keep = 1 *) wire xcm_ni = ex_ifault || xc_fpx || ex_fpun;     // ex_xcm without the interrupt
  (* keep = 1 *) wire xci0   = irq_req && ex_first;                // xc_irq but for ex_s0ok
  (* keep = 1 *) wire mis_hold = ex_valid && mis_x && !ex_sp1 && !xcm_ni && !(xci0 && !ex_s0ok);   // (fse, as qhh2: fhx's input)
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && mis_hold != (ex_valid && mis_x && !ex_sp1 && !ex_xcm)) $fatal(1, "mis_hold by parts");
`endif
  wire        algn    = ls_mem && (((ex_u.fp || ex_u.reserve || ex_u.cond || (ex_lsm && ex_first)) && boff != 2'd0) ||
                                   (msr_q[MSR_DR] && !db_any && ex_u.fp && ex_fd0 && ea_lo[11:0] == 12'hFFC));
  // a store's lanes and data: the value left-justified (vl), shifted to EA's
  // lane, or for a split's second word the rest from lane 0
  logic [31:0] st_data, sv, vl;
  logic [3:0]  st_be, smask;
  always_comb begin
    sv = ex_fst ? fsv : s_val;
    vl    = (ex_u.msize == 2'd2) ? (ex_u.brev ? {sv[7:0], sv[15:8], sv[23:16], sv[31:24]} : sv)
                                 : {ex_u.brev ? {sv[7:0], sv[15:8]} : sv[15:0], 16'd0};
    smask = (ex_u.msize == 2'd2) ? 4'b1111 : 4'b1100;
    // (one rotation serves both words of a split: each takes its own lanes)
    case (ex_u.msize)
      2'd2, 2'd1: begin
        st_data = (boff == 2'd0) ? vl : (boff == 2'd1) ? {vl[7:0], vl[31:8]} :
                  (boff == 2'd2) ? {vl[15:0], vl[31:16]} : {vl[23:0], vl[31:24]};
        st_be   = ex_sp1 ? 4'(8'(smask) << (3'd4 - {1'b0, boff})) : smask >> boff;
      end
      default: begin
        st_data = {4{sv[7:0]}};
        st_be   = 4'b1000 >> boff;
      end
    endcase
  end

  // ------------------------------------------------------- data translation
  // In EX, on an address adder of its own (x + y, no carry-in, no gating:
  // a load's or store's EA is the sum's value without the ALU's input logic),
  // two translations that need no array read: the four DBATs (5.3, PEM 7.4)
  // and a four-entry micro-TLB of recent page translations, each a page's
  // EA[0-19], its RPN and whether a store may use it (PP, key and C all
  // allowing it). Either gives the physical address in EX, so a hit costs no
  // cycle. Any other access (a page access the micro-TLB cannot serve, or a
  // BAT protection fault) goes to MEM without a request (m.rp), and MEM
  // translates it from the registered EA (BATs, segment register, both TLB
  // ways, protection, C): a fault takes its exception there; a translation
  // that is allowed fills the micro-TLB and the instruction is fetched again,
  // resuming at the uop that replayed (a replay, about eight cycles), to hit
  // it. A write to the MMU's state empties the entries it can change (UTS:
  // that TLB set's, or that segment's; a BAT write all of them), and the
  // entries carry the MSR[PR] they were made under, so it never holds what
  // the TLB, the segment registers or the key would no longer give.
  logic        ex_mfsr;                                // mfsr(in) in EX
  // (+ 4 for a split's second word once its first has gone, ex_s0ok: its word
  // index and its page, which the DBAT and micro-TLB compares below translate;
  // a second cycle whose first word replayed, ex_sp1 && !ex_s0ok, is EA's and
  // replays again, so MEM translates the first word's page)
  wire  [31:0] ea_x    = op_x + op_y + {29'd0, ex_s0ok, 2'b00};   // = ea for loads and stores
  // (R186, D-70) the DBAT and micro-TLB compares' y operand: op_y with a split's + 4 for its second word in it
  // (ex_s0ok), so the compares add two terms. With the + 4 as a third term of the low part, op_x[11:0] + op_y[11:0]
  // + 4 can carry 2 into bit 12 (both halves FFD or above), which the carry-free compares cannot take: the second
  // word was compared against the wrong page. Fix B: a register of its own, loaded as op_y is and given the + 4 on
  // the edge ex_s0ok is set, so op_c = op_y + 4 * ex_s0ok while EX holds a uop (checked below).
  wire  [31:0] op_c;                                   // (occ) fixed registers, below
  // (opt) the page bits of op_x and op_c again, in registers of their own loaded as op_x / op_c are, for the
  // translation's bit-test cells alone (the micro-TLB's u_mb, the DBATs' u_cf): op_x drove 35 loads (the ALU, the
  // multiplier, ea_x's adder and 16 + 8 bit-test cells), a 2.3-3.0 ns hop into u_mb on stk4n_s2 / s3 / s5 (op_x[28] ->
  // g_du[1].g_b[17].u_mb -> du_gp -> ... -> u_dc|r_wimg, -1.013 ns at 100 MHz). With NEVER ALLOW on the CPU the fitter
  // no longer duplicates registers, so the copy is made here. Checked equal to op_x / op_c every cycle.
  // (opt2) op_ct and its hold copy oh_t are gone: op_c's page bits had no other load, so op_ct was op_c's under
  // another name with an enable of its own (oh_t, built on q_hx: cmb1_s1 / s5's hold paths into op_ct). op_xt stays,
  // now loaded exactly as op_x is (its enable oh_x, the same next value), dont_merge instead of preserve: as a preserved
  // register with an enable of its own it took op_x's reload mux into one shared LUT (op_xt~5), and op_x lost its
  // sload / asdata reload, a LUT more from x_pre (cmb1_s3: id_s1 -> ... -> x_pre[18] -> op_xt~5 -> op_x, 5 -> 6).
  wire  [31:12] op_xt;                                 // (opt4) fixed registers, below
  // (opt5) op_ct back as opt had it (op_c's page bits in registers of their own, on a hold copy of their own,
  // oh_t): without it op_c's + 4 enable is one 32-load LUT again (r5stk_s3: ex_fbed -> ... -> op_c[10]~46 -> op_c, 26
  // of the 40 top rows); oh_t's trouble in cmb1 was lup's q_hx under it, which lup2 removes.
  wire  [31:12] op_ct;                                 // (opt7: fixed registers, below)
  wire  [31:0] fsr     = fsr_mem[op_y[31:28]];         // mfsr(in)'s copy of the segment registers
  logic [3:0]  db_hit, db_go;
  logic [14:0] db_pa;
  logic [3:0]  db_wimg;
  // The DBAT compare without most of the adder in front (R63: the address
  // add, this compare and the address mux led two full builds). EA[i] =
  // BEPI[i] for every unmasked bit i holds exactly when, in each run of
  // unmasked bits, the run's lowest bit matches as summed (ea_x) and every
  // bit above it in the run passes the carry-free test of sum_is (below),
  // which is exact once the bits below it in the run match. Bit 17 + j is
  // BEPI bit j (BL masks bits 17 to 27; 28 to 31 are always compared).
  function automatic logic dbat_hit(input logic [31:17] x, input logic [31:17] y, input logic [31:17] s,
                                    input logic [14:0] bepi, input logic [10:0] bl, input logic valid);
    logic [14:0] um, rs, ok;                          // unmasked; a run's lowest; the bit's test
    logic [14:0] gx;
    um = {4'b1111, ~bl};
    for (int j = 0; j < 15; j++) begin
      rs[j] = um[j] && (j == 0 || !um[(j + 14) % 15]);
      gx[j] = (x[17 + j] & y[17 + j]) | ((x[17 + j] ^ y[17 + j]) & ~bepi[j]);
    end
    for (int j = 0; j < 15; j++)
      if (!um[j])     ok[j] = 1'b1;
      else if (rs[j]) ok[j] = s[17 + j] == bepi[j];
      else            ok[j] = (x[17 + j] ^ y[17 + j] ^ bepi[j]) == gx[(j + 14) % 15];
    dbat_hit = valid && &ok;
  endfunction
  // dbat_hit was laid out by hand (keep), as the micro-TLB's compare below: each
  // bit's carry-free test as one LUT of x, y and BEPI at the bit and the one
  // below (db_cf), then the bit's outcome by its static kind (masked, a run's
  // lowest against the sum, else the test: db_ok), then the AND. Left to
  // Quartus it took five levels from op_y, and a round-3 cached full build
  // ran op_y through it and xl_rp into the data cache's posted answer (d_valid).
  // The compare split in two (R108), so the hit is one level shallower than with each bit's outcome
  // (db_ok) in front of the AND: a bit passes exactly when (cf | ML) & (!L | sum == BEPI), ML: the bit
  // is masked or a run's lowest, L: it is a run's lowest. A_k ANDs the first factor (the carry-free
  // tests, three bits a LUT, then the groups with the valid bit), B_k the second (two of the run's
  // lowest bits a LUT, from the sum). ML and L are LUTs of BL alone.
  // (A1) the carry-free bit test as one six-input mask, inputs {K_(i-1), K_i, c_(i-1), x_(i-1), c_i, x_i}:
  // (x_i ^ c_i ^ K_i) == ((x_(i-1) & c_(i-1)) | ((x_(i-1) ^ c_(i-1)) & ~K_(i-1))), du_mb's and db_cf's expression
  function automatic logic [63:0] bt6_mask();
    for (int n = 0; n < 64; n++)
      bt6_mask[n] = (n[0] ^ n[1] ^ n[4]) == ((n[2] & n[3]) | ((n[2] ^ n[3]) & ~n[5]));
  endfunction
  localparam logic [63:0] BT6 = bt6_mask();
  // (ra2) not kept: the cells are dont_touch already, and a kept wire on a cell's output is a buffer LUT of
  // its own (ra's fits: g_db[2].g_b[9].g_j.u_cf -> 1.35 ns -> db_cf[39] -> db_ag, the level A1 was to remove)
  wire [59:0] db_cf;                               // [15k + j]: DBAT k, BEPI bit j (EA bit 17 + j); j = 0 unused
  (* keep = 1 *) wire [59:0] db_ml;                // masked or a run's lowest
  (* keep = 1 *) wire [47:0] db_lo;                // [12k + j], j < 12: a run's lowest (none above bit 28)
  (* keep = 1 *) wire [19:0] db_ag;                // [5k + g]: A's group g, bits j = 3g + 1 .. 3g + 3
  (* keep = 1 *) wire [3:0]  db_vl;                // the valid bit under MSR[PR]
  (* keep = 1 *) wire [3:0]  db_a;
  (* keep = 1 *) wire [3:0]  db_ap;                // (A2) db_a again, for the page and WIMG select alone
  (* keep = 1 *) wire [23:0] db_bp;                // [6k + q]: B's pair q, bits j = 2q, 2q + 1
  (* keep = 1 *) wire [3:0]  db_b;
  genvar dbk, dbj, dbq;
  generate
  for (dbk = 0; dbk < 4; dbk = dbk + 1) begin : g_db
    wire [14:0] blx = {4'b0000, bat_bl[4 + dbk]};    // masked (BL bits 0-10 mask EA bits 17-27)
    for (dbj = 0; dbj < 15; dbj = dbj + 1) begin : g_b
      if (dbj == 0) begin : g_0
        assign db_cf[15*dbk + dbj] = 1'b0;
        assign db_ml[15*dbk + dbj] = 1'b1;             // (bit 17 is masked or a run's lowest)
        assign db_lo[12*dbk + dbj] = !blx[0];
      end else begin : g_j
        // (A1) the bit's test as a cell of its own (ppc_lut6, below): the full chip's map shared
        // op_x ^ op_c between the eight tests of a bit, a level and a hop more on every translation path
        ppc_lut6 #(.M (BT6)) u_cf (.i ({bat_bepi[4 + dbk][dbj-1], bat_bepi[4 + dbk][dbj], op_ct[16+dbj], op_xt[16+dbj],
                                        op_ct[17+dbj], op_xt[17+dbj]}), .o (db_cf[15*dbk + dbj]));
        assign db_ml[15*dbk + dbj] = blx[dbj] || blx[dbj-1];
        if (dbj < 12) begin : g_l
          assign db_lo[12*dbk + dbj] = !blx[dbj] && blx[dbj-1];
        end
      end
    end
    for (dbj = 0; dbj < 5; dbj = dbj + 1) begin : g_g
      localparam int J0 = 3 * dbj + 1;
      localparam int JN = (dbj == 4) ? 2 : 3;          // (bits 1-14)
      wire [2:0] t;
      for (dbq = 0; dbq < 3; dbq = dbq + 1) begin : g_t
        if (dbq < JN) begin : g_u
          assign t[dbq] = db_cf[15*dbk + J0 + dbq] || db_ml[15*dbk + J0 + dbq];
        end else begin : g_n
          assign t[dbq] = 1'b1;
        end
      end
      assign db_ag[5*dbk + dbj] = &t;
    end
    assign db_vl[dbk] = msr_q[MSR_PR] ? bat_vp[4 + dbk] : bat_vs[4 + dbk];
    assign db_a[dbk]  = db_vl[dbk] && &db_ag[5*dbk +: 5];
    assign db_ap[dbk] = db_vl[dbk] && &db_ag[5*dbk +: 5];
    for (dbj = 0; dbj < 6; dbj = dbj + 1) begin : g_p
      assign db_bp[6*dbk + dbj] =
        (!db_lo[12*dbk + 2*dbj]     || ea_x[17 + 2*dbj]     == bat_bepi[4 + dbk][2*dbj]) &&
        (!db_lo[12*dbk + 2*dbj + 1] || ea_x[17 + 2*dbj + 1] == bat_bepi[4 + dbk][2*dbj + 1]);
    end
    assign db_b[dbk] = &db_bp[6*dbk +: 6];
  end
  endgenerate
  logic [3:0] db_hp;                                   // (A2) db_hit for the page and WIMG
  always_comb begin
    db_pa = 15'd0; db_wimg = 4'd0;
    for (int k = 0; k < 4; k++) begin
      db_hit[k] = db_a[k] && db_b[k];
      db_hp[k]  = db_ap[k] && db_b[k];
      // BAT protection (PEM 7.4.4): PP = 00 none, 10 read/write, x1 read only
      db_go[k]  = db_hit[k] && (is_st ? bat_pp[4 + k] == 2'd2 : bat_pp[4 + k] != 2'd0);
      db_pa   = db_pa   | ({15{db_hp[k]}} & (bat_brpn[4 + k] | {4'd0, ea_x[27:17] & bat_bl[4 + k]}));
      db_wimg = db_wimg | ({4{db_hp[k]}} & bat_wimg[4 + k]);
    end
  end
  wire         db_any  = |db_hit;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (db_ap != db_a || du_hp != du_hit ||
                 (du_gp & ~{DUN{4'b1000}}) != (du_g & ~{DUN{4'b1000}})))   // (cyl: group 3 differs, the permission)
      $fatal(1, "restructure A2: the page select's copies");
`endif
  // D-39 as amended (R124, R129): an FP double crossing a page whose EA hits a DBAT is two word uops, each
  // translated on its own (ea_x), whether or not its second word leaves the block: 4.5.6.1.1's exception is
  // for a page-address translation access ("there is not a match in the BAT"), and "there is no special
  // handling for accesses that fall into BAT regions". With no BAT hit it takes the alignment exception
  // (algn). Integer crossings are split and translated word by word, so need neither. (Until R129 a double
  // leaving its block trapped, which took a block-end compare per DBAT: db_lt, db_lv, db_leave.)
`ifdef VERILATOR
  always_ff @(posedge clk)
    for (int k = 0; k < 4; k++)
      if (!rst && db_hit[k] != bat_match(ea_x[31:17], bat_bepi[4 + k], bat_bl[4 + k],
                                         msr_q[MSR_PR] ? bat_vp[4 + k] : bat_vs[4 + k]))
        $fatal(1, "DBAT %0d compare against bat_match", k);
`endif
  // micro-TLB: entries filled by MEM's page translation (below), each tagged
  // with the MSR[PR] it was made under (the key depends on it). The tag is
  // compared against x + y without waiting for the adder: x + y = K holds
  // exactly when every bit i has x ^ y ^ K = the carry into i that the sum K
  // would need, (x & y) | ((x ^ y) & ~K) of bit i-1, which needs only bits i
  // and i-1; the carry into bit 12 is the low part's own.
  localparam int DUW = $clog2(DUN);
  logic [DUN-1:0]        du_v, du_wr, du_pr;
  logic [DUN-1:0][19:0]  du_pg, du_pa;
  logic [DUN-1:0][3:0]   du_wimg;
  logic [DUW-1:0]        du_nx;                        // next entry to fill
  logic [DUN-1:0]        du_use;                       // hit, and this access may use it
  logic [19:0]       du_pahi;
  logic [3:0]        du_wimg_s;
  // (the split's + 4 as ea_x's: its carry into bit 12 is the second word's
  // page, which differs from the first's only for a word crossing the page)
  wire  [12:0]       ea_lo = {1'b0, op_x[11:0]} + {1'b0, op_c[11:0]};      // (the + 4 is in op_c: R186)
  function automatic logic sum_is(input logic [19:0] x, input logic [19:0] y, input logic [19:0] k,
                                  input logic cin);
    logic [19:0] c;
    c = {(x[18:0] & y[18:0]) | ((x[18:0] ^ y[18:0]) & ~k[18:0]), cin};
    sum_is = (x ^ y ^ k) == c;
  endfunction
  // The address and WIMG are taken from an entry's page match alone
  // (du_hit), without the load / store permission, which only decides
  // whether there is a request (du_use): the op decode was in front of the
  // address (R63 batch-8 full build, ex_u.op into the RAM's address). An
  // entry refused for a store is never beside another for the same page:
  // the refusal is a replay that faults (DSI, DTLB store miss), and the
  // handler's tlbld or tlbie empties the micro-TLB before a refill.
  // The compare is laid out by hand, each level a LUT (keep): a bit's test
  // (x ^ y ^ K against the carry the sum K needs, six inputs), five bits ANDed
  // (the entry's live bit, valid under this MSR[PR], in the first group), the four groups
  // ANDed into the hit. Left to synthesis the bit's test came out as two
  // levels and the hit as five, and the micro-TLB hit into the data cache's
  // address register led all three D-36 cached full builds (op_y -> r_a).
  logic [DUN-1:0]  du_hit;
  wire [20*DUN-1:0] du_mb;                           // [20k + i]: entry k, page bit i (ra2: not kept, as db_cf)
  (* keep = 1 *) wire [4*DUN-1:0]  du_g;             // [4k + j]: entry k, bits 5j .. 5j + 4
  (* keep = 1 *) wire [DUN-1:0]    du_lv;            // entry k is valid under this MSR[PR]
  (* keep = 1 *) wire [4*DUN-1:0]  du_gp;            // (restructure A2) du_g again, for the page and WIMG select alone
  logic [DUN-1:0]  du_hp;                              // (restructure A2) du_hit for the page and WIMG
  logic [DUN-1:0]  du_hp2;                             // (duh) u_dh2's copy, for the page selects only
  genvar duk, dui;
  // (cyl) page bit 0's carry at the hit's last cell. Bit 0's test is (x ^ c ^ K) == cy, cy = ea_lo[12] the low
  // part's carry: as a BT6 cell at the first level (u_mb with cy on its carry inputs) the 12-bit add sat in front of the
  // groups and the hit, three LUTs before dq_un (r19cmd_s5's worst: op_x[10] -> the add -> g_b[0].u_mb -> du_g[0] ->
  // du_use[0] -> dq_un -> post_c -> d_valid_q, -0.741 ns at 100 MHz). Now bit 0's x ^ c ^ K is a cell of registers (du_s),
  // the groups hold bits 1-19 (1-5 with the live bit, 6-10, 11-15, and 16-19 with the access's permission for du_g, alone
  // for du_gp), and du_use / du_hp are one fixed cell each of the four groups, du_s and cy: the carry is one LUT from
  // dq_un. The bit paths keep their depth (bit, group, use); the cell count is the same (du_s for g_b[0]'s cell).
  // MPC603e UM 5.4.3: the MMU's implementation is not specified; every hit equals the page compare (sum_is, ea_x checks).
  wire [DUN-1:0] du_s;                               // x ^ c ^ K at page bit 0
  wire [DUN-1:0] du_g3;                              // group 3 (bits 16-19) with the access's permission, a cell
  function automatic logic [63:0] dus_mask();        // i = {K, K, c, c, c, x}
    for (int n = 0; n < 64; n++) dus_mask[n] = n[0] ^ n[1] ^ n[5];
  endfunction
  function automatic logic [63:0] duu_mask();        // i = {cy, s, g3, g2, g1, g0}: all four groups and s == cy
    for (int n = 0; n < 64; n++) duu_mask[n] = n[0] && n[1] && n[2] && n[3] && (n[4] == n[5]);
  endfunction
  function automatic logic [63:0] dg3_mask();        // i = {du_wr, is_ld, b19, b18, b17, b16}
    for (int n = 0; n < 64; n++) dg3_mask[n] = n[0] && n[1] && n[2] && n[3] && (n[4] || n[5]);
  endfunction
  function automatic logic [63:0] dqr_mask();        // i = {use3, use2, use1, use0, ex_rpx, d_xl}
    for (int n = 0; n < 64; n++) dqr_mask[n] = n[2] || n[3] || n[4] || n[5] || !n[0] || n[1];
  endfunction
  function automatic logic [63:0] dqn_mask();        // i = {use3, use2, use1, use0, d_xl, d_xl}
    for (int n = 0; n < 64; n++) dqn_mask[n] = n[2] || n[3] || n[4] || n[5] || !n[0];
  endfunction
  localparam logic [63:0] DUS_M = dus_mask(), DUU_M = duu_mask(), DG3_M = dg3_mask(), DQR_M = dqr_mask(), DQN_M = dqn_mask();
  generate
  for (duk = 0; duk < DUN; duk = duk + 1) begin : g_du
    for (dui = 1; dui < 20; dui = dui + 1) begin : g_b
      ppc_lut6 #(.M (BT6)) u_mb (.i ({du_pg[duk][dui-1], du_pg[duk][dui], op_ct[11+dui], op_xt[11+dui],
                                      op_ct[12+dui], op_xt[12+dui]}), .o (du_mb[20*duk + dui]));
    end
    assign du_mb[20*duk] = 1'b0;                     // (cyl: bit 0 is du_s; unused)
    ppc_lut6 #(.M (DUS_M)) u_ds (.i ({du_pg[duk][0], du_pg[duk][0], op_ct[12], op_ct[12], op_ct[12], op_xt[12]}),
                                 .o (du_s[duk]));
    assign du_lv[duk]      = du_v[duk] && du_pr[duk] == msr_q[MSR_PR];   // registers only
    assign du_g[4*duk]     = &du_mb[20*duk + 1 +: 5] && du_lv[duk];
    assign du_g[4*duk + 1] = &du_mb[20*duk + 6 +: 5];
    assign du_g[4*duk + 2] = &du_mb[20*duk + 11 +: 5];
    // (cyl) group 3 with the permission as a cell of its own: as a kept AND the map built it as a LUT after du_gp's
    // group 3 (the shared &du_mb[16 +: 4]), a level deeper (p21_cyl: op_xt -> u_mb -> du_gp[11] -> du_g[11] -> u_du)
    ppc_lut6 #(.M (DG3_M)) u_g3 (.i ({du_wr[duk], is_ld, du_mb[20*duk + 19], du_mb[20*duk + 18], du_mb[20*duk + 17],
                                     du_mb[20*duk + 16]}), .o (du_g3[duk]));
    assign du_g[4*duk + 3] = 1'b0;                  // (cyl: group 3 with the permission is du_g3, not kept; unused)
    assign du_gp[4*duk]     = &du_mb[20*duk + 1 +: 5] && du_lv[duk];
    assign du_gp[4*duk + 1] = &du_mb[20*duk + 6 +: 5];
    assign du_gp[4*duk + 2] = &du_mb[20*duk + 11 +: 5];
    assign du_gp[4*duk + 3] = &du_mb[20*duk + 16 +: 4];
    ppc_lut6 #(.M (DUU_M)) u_du (.i ({ea_lo[12], du_s[duk], du_g3[duk], du_g[4*duk + 2], du_g[4*duk + 1], du_g[4*duk]}),
                                 .o (du_use[duk]));
    ppc_lut6 #(.M (DUU_M)) u_dh (.i ({ea_lo[12], du_s[duk], du_gp[4*duk + 3], du_gp[4*duk + 2], du_gp[4*duk + 1], du_gp[4*duk]}),
                                 .o (du_hp[duk]));
    // (duh) the page selects' own copy of the hit cell (u_dh had 24-25 loads)
    ppc_lut6 #(.M (DUU_M)) u_dh2 (.i ({ea_lo[12], du_s[duk], du_gp[4*duk + 3], du_gp[4*duk + 2], du_gp[4*duk + 1], du_gp[4*duk]}),
                                  .o (du_hp2[duk]));
  end
  endgenerate
  always_comb begin
    du_pahi = 20'd0; du_wimg_s = 4'd0;
    for (int k = 0; k < DUN; k++) begin
      du_hit[k] = du_hp[k];                          // (A2) du_hp is the hit
      du_pahi   = du_pahi | ({20{du_hp[k]}} & du_pa[k]);
      du_wimg_s = du_wimg_s | ({4{du_hp[k]}} & du_wimg[k]);
    end
  end
`ifdef VERILATOR
  // (cyl) bit 0 against its BT6 form, and the use against the hit and the permission, every cycle
  always_ff @(posedge clk)
    for (int k = 0; k < DUN; k++)
      if (!rst && ((du_s[k] == ea_lo[12]) != BT6[{du_pg[k][0], du_pg[k][0], ea_lo[12], ea_lo[12], op_ct[12], op_xt[12]}] ||
                   du_use[k] != (du_hit[k] && (is_ld || du_wr[k]))))
        $fatal(1, "cyl: micro-TLB %0d's bit 0 / use", k);
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    for (int k = 0; k < DUN; k++)
      if (!rst && du_hit[k] != (du_v[k] && du_pr[k] == msr_q[MSR_PR] &&
                                sum_is(op_x[31:12], op_c[31:12], du_pg[k], ea_lo[12])))
        $fatal(1, "micro-TLB %0d: the laid-out compare against sum_is", k);
  // (R186) and against the page of the access itself (ea_x, the full adder), every cycle: with the + 4 as a third
  // term this failed whenever the low part carried 2
  always_ff @(posedge clk)
    for (int k = 0; k < DUN; k++)
      if (!rst && du_hit[k] != (du_v[k] && du_pr[k] == msr_q[MSR_PR] && du_pg[k] == ea_x[31:12]))
        $fatal(1, "micro-TLB %0d: the compare against ea_x's page (%08X)", k, ea_x);
`endif
  // the page's AND-OR of entries 0-2 as one level, so the page and the real
  // mode select after it are a second (d_pahi below). (DUN = 2: entries 0-1 as
  // that level; DUN = 6 or 8: entries 3-5 and 6-7 as more groups beside it, and the
  // low five bits take EA[15-19] by the DBAT hit, db_any, which never comes with a
  // micro-TLB hit, in place of "no micro-TLB hit": where neither hits there is no
  // request, and the page is not used)
  localparam int DUA = (DUN < 3) ? DUN : 3;           // entries in the first group
  logic [19:0] du_p012_c;
  logic        du_h012_c;
  always_comb begin
    du_p012_c = 20'd0; du_h012_c = 1'b0;
    for (int k = 0; k < DUA; k++) begin
      du_p012_c = du_p012_c | ({20{du_hp2[k]}} & du_pa[k]);   // (duh)
      du_h012_c = du_h012_c || du_hp[k];
    end
  end
  (* keep = 1 *) wire [19:0] du_p012 = du_p012_c;
  (* keep = 1 *) wire        du_n012 = !du_h012_c;
  wire [19:0] du_p345, du_p67;
  generate if (DUN == 8) begin : g_du8
    (* keep = 1 *) wire [19:0] p345 = ({20{du_hp[3]}} & du_pa[3]) | ({20{du_hp[4]}} & du_pa[4]) |
                                      ({20{du_hp[5]}} & du_pa[5]);
    (* keep = 1 *) wire [19:0] p67  = ({20{du_hp[6]}} & du_pa[6]) | ({20{du_hp[7]}} & du_pa[7]);
    assign du_p345 = p345;
    assign du_p67  = p67;
  end else if (DUN == 6) begin : g_du6
    (* keep = 1 *) wire [19:0] p345 = ({20{du_hp[3]}} & du_pa[3]) | ({20{du_hp[4]}} & du_pa[4]) |
                                      ({20{du_hp[5]}} & du_pa[5]);
    assign du_p345 = p345;
    assign du_p67  = 20'd0;
  end else begin : g_du4
    assign du_p345 = 20'd0;
    assign du_p67  = 20'd0;
  end endgenerate
  wire         d_xl    = msr_q[MSR_DR] && (is_ld || is_st);
  // the access goes ahead from EX when a BAT allows it or the micro-TLB does;
  // anything else, a BAT protection fault included, is translated in MEM
  wire         xl_rp   = d_xl && !((|db_go) || (|du_use));
  // (rpd) m.rp's and m_rpq's next value (mx.rp = xl_rp && !ex_xcm && !algn) a fixed cell each: synthesis's one
  // LUT (mx.rp) was both registers' D, so the fitter packed neither and both took it through asdata (fcp_s6: op_x[4] -> ...
  // -> m_rpq / m.rp's asdata, -0.325 / -0.320; fcp_s12 op_y[9] -> m_rpq, -0.286). !xl_rp = dq_un || dq_g01 || dq_g23 (|db_go
  // is dq_g01 || dq_g23); rp_ok = !ex_xcm && !algn and xl_n = !xl_rp as kept nets (the map's req~0 and d_xlp~4 are the
  // same two terms). i = {rp_ok x5, xl_n}: rp_ok && !xl_n, the mask reading each net on one pin. m.rp takes its cell through
  // mx.rp (m <= mx: the struct's own enable); a separate m.rp assignment (the first build, probe/p16_rpd1) made the map put
  // a LUT of the enable in front of the cell (m.rp~0, 4 -> 5 levels), and the cells reading dq_un / dq_g01 / dq_g23
  // directly put 2 loads on dq_un, on TR's rows.
  function automatic logic [63:0] rpd_mask();
    for (int n = 0; n < 64; n++) rpd_mask[n] = n[5] && !n[0];
  endfunction
  localparam logic [63:0] RPD_M = rpd_mask();
  (* keep = 1 *) wire rp_ok, xl_n;
  wire [1:0] rp_c;
  // A DBAT hit and a micro-TLB hit never coincide: an entry is filled only by
  // a replay, which no allowing DBAT hit makes and a refusing one turns into
  // a DSI; a BAT write empties the micro-TLB, and its entries carry MSR[PR],
  // which picks the BATs' valid bits. So the two translations are ORed, with
  // no select by db_any (the select was a level of the R63 full builds' EX
  // address paths); where neither hits there is no request.
  wire         du_any  = |du_hit;
  wire  [19:0] du_p3   = (DUN == 4) ? {20{du_hp2[DUN-1]}} & du_pa[DUN-1] : 20'd0;   // (duh)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && du_hp2 != du_hp) $fatal(1, "duh: du_hp2 against du_hp");
`endif
  wire         du_n3   = (DUN == 4) ? !du_hp[DUN-1] : 1'b1;
  wire  [19:0] d_pahi_x = !msr_q[MSR_DR] ? ea_x[31:12] :
                         (DUN > 4) ? {db_pa | du_p012[19:5] | du_p345[19:5] | du_p67[19:5],
                                       du_p012[4:0] | du_p345[4:0] | du_p67[4:0] | ({5{db_any}} & ea_x[16:12])} :
                         {db_pa | du_p012[19:5] | du_p3[19:5],
                          du_p012[4:0] | du_p3[4:0] | ({5{du_n012 && du_n3}} & ea_x[16:12])};   // today's form (DUN != 4; the check)
  // (dpa) with DUN = 4 the page as one fixed cell a bit, the late micro-TLB terms entering only that cell
  wire  [19:0] d_pahi;
  (* keep = 1 *) wire [14:0] db_pak = db_pa;
  genvar dpb;
  generate if (DUN == 4) begin : g_dpa
    for (dpb = 0; dpb < 20; dpb = dpb + 1) begin : g_b
      if (dpb >= 5) begin : g_h
        ppc_lut6 #(.M (64'hEEEEEEE4EEE4EEE4)) u_pa (.i ({du_pa[3][dpb], du_hp2[3], du_p012[dpb], db_pak[dpb - 5], ea_x[12 + dpb],
                                           msr_q[MSR_DR]}), .o (d_pahi[dpb]));
      end else begin : g_l
        ppc_lut6 #(.M (64'hEEEEEEC4EE44EEC4)) u_pa (.i ({du_pa[3][dpb], du_hp2[3], du_p012[dpb], du_n012, ea_x[12 + dpb],
                                           msr_q[MSR_DR]}), .o (d_pahi[dpb]));
      end
    end
  end else begin : g_dpx
    assign d_pahi = d_pahi_x;
  end
  endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && d_pahi != d_pahi_x) $fatal(1, "dpa: d_pahi against today's expression");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && msr_q[MSR_DR] && (DUN <= 4 || db_any || du_any) &&
        d_pahi != {db_pa | du_pahi[19:5], du_any ? du_pahi[4:0] : ea_x[16:12]})
      $fatal(1, "d_pahi's laid-out form against the plain one");
`endif
  // the access's WIMG: real mode 0011 (603e 3.5), the DBAT's, the micro-TLB's
  wire  [3:0]  d_wimg_x = !msr_q[MSR_DR] ? 4'b0011 : db_wimg | du_wimg_s;
`ifdef VERILATOR
  // against the selected form from the permitted entries (du_use); not for a request made with its page pending
  // (RPX: d_xlp, whose page and WIMG are not used)
  always_ff @(posedge clk)
    if (!rst && d_req && !d_xlp && msr_q[MSR_DR]) begin
      automatic logic [19:0] up = 20'd0;
      automatic logic [3:0]  uw = 4'd0;
      for (int k = 0; k < DUN; k++) begin
        up = up | ({20{du_use[k]}} & du_pa[k]);
        uw = uw | ({4{du_use[k]}} & du_wimg[k]);
      end
      if (db_any && du_any || d_pahi != (db_any ? {db_pa, ea_x[16:12]} : up) ||
          d_wimg_x != (db_any ? db_wimg : uw))
        $fatal(1, "a DBAT and a micro-TLB hit together, or the ORed translation differs");
    end
`endif
  // dcbz to a W or I page takes the alignment exception from MEM (3.7.4,
  // table 3-8). The request goes out regardless (the data cache leaves a dcbz
  // to a W or I page alone, ppc_dcache.sv), so the translation's WIMG is not
  // in front of the request or MEM's fields: EX registers the W or I of the
  // DBAT and of the micro-TLB entry that hit, and MEM chooses (m_algc). A
  // replay finds the WIMG on its refetch.
  logic        db_wi, du_wi;
  always_comb begin
    db_wi = 1'b0; du_wi = 1'b0;
    for (int k = 0; k < 4; k++)                        // (the four DBATs)
      db_wi = db_wi | (db_hp[k] && (bat_wimg[4 + k][3] || bat_wimg[4 + k][2]));
    for (int k = 0; k < DUN; k++)
      du_wi = du_wi | (du_use[k] && (du_wimg[k][3] || du_wimg[k][2]));
  end

  // Asynchronous interrupts (4.5.5, 4.5.9), maskable by MSR[EE]; the external
  // interrupt has priority over the decrementer (table 4-3). Taken in place of
  // the first uop of an instruction as it leaves EX, so the boundary is before
  // that instruction. A kill from MEM (m_kill) is older and wins.
  logic        int_q;
  (* preserve *) logic dec_pend;                       // (dpc) preserved beside dec_pend2 (below)
  logic        dec_pend2;                              // (dpc) dec_pend's copy for irq_req (a fixed register)
  logic        ex_first, ex_ifault, ex_mmuw;
  logic [2:0]  ex_bk;                                  // the BTB key bits {bslot, bpp, bsq} (fetch)
  logic        ex_lar;                                 // resolved at fetch (LA): EX must agree
  logic [4:0]  ex_step;
  logic        m_fpxr;                                 // MEM's FP op takes its program exception
  logic        tnop;                                   // MEM's touch faulted: it completes as a no-op
  // (not while WB waits for an older answer: the kill and its commit go
  // together as MEM is left)
  // (a touch whose translation faults completes as a no-op: no kill, tnop)
  wire         m_algc   = (m.dz && !m.rp && msr_q[MSR_DR] && (m.dbany ? m.dbwi : m.duwi)) || m.algn;
  // (as two products: a replay's, then the rest)
  // RPE: the early refetch (m_kpe, once a replay: rpe_q) as MEM holds the replay for its lookup; after it only a
  // fault kills (its exception)
  logic        rpe_q;
  // (RPX: a replay whose request went out pending, m_rpx, is not refetched: only its fault kills)
  wire         m_kpe = RPE && m.valid && m.rp && !m_rpx && !m.tch && !sl_done && !rpe_q;
  (* keep = 1 *) wire m_kp1 = m.valid && m.rp && ((sl_done && !(m.tch && (sl_dsi_q || sl_tm_q)) &&
                                                   !((rpe_q || m_rpx) && !sl_dsi_q && !sl_tm_q)) || m_kpe);
  (* keep = 1 *) wire m_kp2 = m.valid && (m.resync || m.rtm || m_fpxr || m_algc);
  // (mkp) m_kp (16 loads: the D request's dq_e, the redirect PC, mv_a, ID's steps, ...) in two levels of fixed
  // cells from MEM's registers (below, after sl_done's declaration); m_kp1 / m_kp2 stay for their own loads (m_kill,
  // fs_p, rd_kn). The map built it as m_kp~0 = LUT(m_kp1, m_kp2), each of those two levels: three from the registers
  // (r5isr_s3: m.rtm -> comb~349 -> m_kp2 (1.94 ns) -> m_kp~0 -> comb~332 -> dq_e -> m_lsp_q~0 -> d_valid_q, -0.814 ns;
  // cmb1_s1: m.duwi -> m_algc~0 -> m_kp2 -> m_kp~0 -> comb~334 -> fw_ba -> fwq, -0.925).
  wire         m_kp;
  wire         m_kill   = m_kp && !wb_hold;
  wire         fk_a;                                   // (fkd) u_fka, below: fimm_q's replay term (RPX = 0)
  wire         m_kpb;                                  // (mkr) u_mkpb, below: m_kp's copy for the redirect
  // (where EX advances, MEM does too, so WB is not holding: there m_kill is
  // m_kp, which is formed from registers alone and not behind WB's wait)
  // MSR[EE] registered for the request (timing, study R104: msr_q through the request, EX's exception
  // and the redirect into fetch's registers was -1.11 ns at 100 MHz). Every MSR write redirects, so no
  // instruction reaches EX in the clock where the copy lags an EE change. The sources stay live: a first
  // version registered the whole request, and an interrupt line that dropped while EE was 1 was then
  // still seen for a clock, taken with int_q low, as a decrementer interrupt (0x900); Daytona 2 hung on
  // its warning screen with it (study R104).
  logic        ee_q;
  always_ff @(posedge clk) ee_q <= !rst && msr_q[MSR_EE];
  wire         irq_req  = ee_q && (int_q || dec_pend2);   // (dpc) dec_pend's copy
`ifdef R104_CHECK
  always_ff @(posedge clk) if (!rst && ex_valid && ee_q != msr_q[MSR_EE]) $fatal(1, "EE copy behind EX");
`endif

  // EX holds for multiply/divide, for a load or store the memory side cannot
  // take (d_rdy), and whenever MEM holds.
  //
  // A uop that redirects from EX and commits MSR, SRR0 or SRR1 as it leaves
  // MEM (sc, illegal, trap, rfi, mtmsr, isync, the exceptions taken in EX)
  // leaves EX only when nothing older can hold it in MEM: no request in MEM
  // and none WB may wait for. The instructions fetched after its redirect
  // read those registers committed (msr_q in ID and EX, SRR0/SRR1 in ID);
  // with a MEM held behind a load they could reach ID first.
  logic ser_wait;                                      // below, after fpx_cond
  wire md_wait = ex_is_md && !md_ready;
  // sync waits until every access before it is done (an answer is only an
  // acknowledge: a store may still be buffered on the memory side, d_idle)
  wire sync_wait = ex_valid && ex_u.sync && (ry_q || !d_idle);   // (rh) C
  // (ex_hold_o: every hold but a split's first cycle, mis_hold, which still
  // makes its request and sends its first word to MEM)
  // (R140) Each copy of EX's hold as three parts: one of every term formed inside the core (from registers,
  // two or three levels), then the D-cache's registers last: d_rdy and d_idle (h*_a), d_valid and d_eok (h*_b).
  // Left to synthesis, d_rdy and d_idle went in at the bottom of the OR tree, three or four levels before the
  // hold (ppc_cpu spike: d_idle -> sync_wait_q -> qh_x -> f_hold -> fa_q's enable; the full build's worst,
  // d_rdy's logic -> two LUTs -> qh_x -> f_hold -> fc_q, then into the single unit's operand select).
  (* keep = 1 *) wire ex_vls  = ex_valid && ex_ls;
  (* keep = 1 *) wire ex_vsy  = ex_valid && ex_u.sync;
  // (qvd) one LUT of the five registers, not a LUT after mh_dw's (kept for its other readers): cmb2_s6's worst
  // ran wb_iss -> mh_dw -> m_vdw -> qh_b -> u_qqr -> u_qp5 -> the queue entry's select, -0.766 ns (48 failing paths)
  (* keep = 1 *) wire m_vdw   = m.valid && wb_valid && wb_iss && !wb_got && !wb_sp1;   // MEM waits on WB's unanswered request
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && m_vdw != (m.valid && mh_dw)) $fatal(1, "qvd: m_vdw");
`endif
  (* keep = 1 *) wire lsf_wo  = ex_lsf && wb_out;                     // lu2_cf but for d_valid and d_eok
  // ex_hold's copy
  // RPX: MEM's replay has its page: a load or store in EX waits the cycle until MEM fills the micro-TLB, so it does
  // not miss it and translate the same page again (m_rph, from registers)
  // (rpq) from m_rpq, MEM's preserved copy of m.rp (= m.rp whenever m.valid, checked below): m.rp's 63
  // loads put m_rph 2.01 ns away on cstf_s6 (m.rp -> m_rph -> hx_p -> hx_r -> ex_hold -> im_adv -> id_pop -> hd_fz, -0.974)
  (* keep = 1 *) wire m_rph = RPX && m.valid && m_rpq && m_rpx && sl_done;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && m_rph != (RPX && m.valid && m.rp && m_rpx && sl_done)) $fatal(1, "rpq: m_rph");
`endif
  // (hxm) hx_r as one fixed cell of MEM's four hold products, hx_p and hx_s (all declared below with mh_*,
  // hx_m / hx_p): i = {hx_s, hx_p, mh_4, mh_3, mh_2, mh_1}, o = any of them; was mh_e -> hx_r, mh_e a level of its own
  wire hx_r;
  ppc_lut6 #(.M (64'hFFFF_FFFF_FFFF_FFFE)) u_hxr (.i ({hx_s, hx_p, mh_4, mh_3, mh_2, mh_1}), .o (hx_r));
  (* keep = 1 *) wire hx_a = (ex_vls && !d_rdy) || (ex_vsy && !d_idle);
  // (hxb) hx_b as two fixed cells, no longer kept, so the OR folds into each reader (ex_hold_o, d_req, ot_n,
  // m_lsp_q): m_vdw / lsf_wo -> hx_b -> reader was two LUTs (rq23 s3: wb_valid -> m_vdw -> hx_b -> ex_hold -> u_lqes, -0.583;
  // rows on 6 of 52 fits). u_hxb1 = m_vdw && !d_valid from its six registers; u_hxb2 = ex_lsw && !(ex_lsf && d_valid && d_eok): wb_out left out, as
  // ex_lsw && ex_lsf implies it: ex_lsf is set only as EX takes a uop with lu2_ld (lu2_m: MEM's load, requested, not a
  // replay, unanswered) and cleared in every held cycle; a take means MEM's load goes to WB (no MEM hold, no WB hold)
  // unanswered (an answer that cycle would be MEM's only with d_valid && !wb_out, where load_use keeps ID), and no kill
  // (m_kill / wb_trap redirect, so no id_adv). All four inputs are registers.
  wire hx_b1, hx_b2c;
  ppc_lut6 #(.M (64'h0000_0000_0000_0080)) u_hxb1 (.i ({d_valid, wb_sp1, wb_got, wb_iss, wb_valid, m.valid}), .o (hx_b1));
  ppc_lut6 #(.M (64'h2AAA_2AAA_2AAA_2AAA)) u_hxb2 (.i ({1'b0, 1'b0, d_eok, d_valid, ex_lsf, ex_lsw}), .o (hx_b2c));
  wire hx_b2 = LU2 && hx_b2c;
  wire hx_b = hx_b1 || hx_b2;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && hx_b1 != (m_vdw && !d_valid)) $fatal(1, "hxb: u_hxb1 against m_vdw && !d_valid");
  always_ff @(posedge clk) if (!rst && hx_b2 != (LU2 && ex_lsw && !(lsf_wo && d_valid && d_eok)))
    $fatal(1, "hxb: u_hxb2 against LU2 && ex_lsw && !(lsf_wo && d_valid && d_eok)");
`endif
  wire   ex_hold_o = hx_r || md_wait || ser_wait || hx_a || hx_b;
  assign ex_hold = ex_hold_o || mis_hold;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && ex_hold_o != (mem_hold || md_wait || fp_wait || ser_wait || sync_wait || (ex_valid && ex_ls && !d_rdy) || lsh ||
                                     (ex_valid && ex_ls && m_rph)))
      $fatal(1, "ex_hold_o by parts against its terms");
`endif
  // the queue's copy (q_take above): the same terms, kept apart
  (* keep = 1 *) wire qh_1 = m.valid && wb_valid && wb_iss && !wb_got && wb_sp1;
  (* keep = 1 *) wire qh_2 = m.valid && wb_valid && wb_fl && (FLW ? fl_v && (fr_at[0] || wb_blk) : !(wb_got && wb_c2 && !fr_at[0] && !wb_blk));
  (* keep = 1 *) wire qh_3 = m.valid && ((m_rpq && !sl_done) || (m.fsm && (fr_at[1] || wb_blk)));
  (* keep = 1 *) wire qh_4 = m.valid && ((m.fpser && !m_fsok) || (m.icbi && !m_ibdone && !icbi_ack));
  // (the queue's copies of ser_wait and sync_wait take MEM's request from
  // m_rpq, a copy of m.rp of their own: m.rp drives some 65 loads, and led
  // the queue pop's paths in the R63 batch-7 full builds)
  wire  m_issq      = m.req && (!m_rpq || (m_rpx && !(sl_done && sl_bad)));
  wire  ser_wait_q  = ex_valid && ex_serz && rsq_q;    // (rh) C
  wire  sync_wait_q = ex_valid && ex_u.sync && (ryq_q || !d_idle);   // (rh) C
  // (the terms from registers in one part, qh_r; the deeper ones, mis_hold, ser_wait_q and md_wait, beside
  // it in the last LUT)
  // (qxm) qh_r as one fixed cell of the four hold products, hx_p (declared below: u_hxp / today's OR) and the
  // sync term from registers: i = {qh_s, hx_p, qh_4, qh_3, qh_2, qh_1}, o = any of them; qh_2 / qh_3 / m_rph were a LUT deeper
  (* keep = 1 *) wire qh_s = ex_valid && ex_u.sync && ryq_q;   // (rh) C
  wire qh_r;
  ppc_lut6 #(.M (64'hFFFF_FFFF_FFFF_FFFE)) u_qhr (.i ({qh_s, hx_p, qh_4, qh_3, qh_2, qh_1}), .o (qh_r));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && qh_s != (ex_vsy && ryq_q)) $fatal(1, "qxm: qh_s against ex_vsy && (wb_mayh || (m.valid && m_issq))");
  always_ff @(posedge clk)
    if (!rst && qh_r != (qh_1 || qh_2 || qh_3 || qh_4 || fp_wait || (ex_vsy && ryq_q) || (ex_vls && m_rph)))
      $fatal(1, "qxm: qh_r against today's expression");
`endif
  (* keep = 1 *) wire qh_a = (ex_vls && !d_rdy) || (ex_vsy && !d_idle);
  (* keep = 1 *) wire qh_b = (m_vdw && !d_valid) || (LU2 && ex_lsw && !(lsf_wo && d_valid && d_eok));
  assign q_hold = qh_r || mis_hold || ser_wait_q || md_wait || qh_a || qh_b;
  // (lup) the pop's copies as cells: the load-use side (d_valid, load_use_d0 / _d1 and the head's own terms)
  // one cell (q_tb), then each copy one cell of it, the hold's parts and redir_hard_q. Left to synthesis the pop was
  // LUT(redir_hard_q, q_take~3, qh_r, qh_a, qh_b, q_take~4) with q_take~4 = LUT(d_valid, load_use_d1, q_take~1) and
  // q_take~1 = LUT(d_valid, redir_hard_q, load_use_d0, ...): load_use_d0 three LUTs from the pop (stk4n_s2: m_got ->
  // lu2_m~0 -> lu_rest~1 -> load_use_d0 -> q_take~1 -> q_take~4 -> q_pop1 -> the select -> e0, -0.387 ns at 100 MHz,
  // 64 endpoints; s5 58, -0.843). Now load_use_d0 -> q_tb -> q_pop. q_hx is EX's deep hold terms in one net, as
  // q_take~3 was.
  // (lup2) q_hx (mis_hold || ser_wait_q || md_wait as a kept net) is gone: the map built every other copy of
  // EX's hold on it (f_hold, f_hold_s, mh_v, oh_* = LUT(fh_r, fh_a, fh_b, q_hx)), a LUT more from mis_hold, ser_wait_q
  // and md_wait into all of them than cmb1 without lup has (LUT(mis_hold, md_wait, ser_wait_q, fh_r, fh_a, fh_b));
  // cmb1_s5's worst ran through it (op_y -> mis_x -> mis_hold -> q_hx -> f_hold_s -> ex_fbl_d, -1.278 ns). Each pop is
  // now a cell of the deep hold terms themselves (nets the copies use anyway), a cell of the load-use side with
  // redir_hard_q folded in (q_tr, so load_use_d0 stays two LUTs from the pop), and a cell of the register terms
  // qh_r / qh_a / qh_b (q_qr, as the map's own shared LUT of them was): mis_hold -> pop one LUT, load_use_d0 two,
  // qh_r two.
  // (lut) qt_id without redir_hard_q: id_valid (q_cnt != 0 && !redir_hard_q, 48 loads) and fp_haz (id_valid &&
  // ...) both carried it, and u_qtb takes redir_hard_q itself, so q_tr is unchanged (checked below). cmb2_s6: redir_hard_q
  // -> comb~331 (id_valid) -> qt_id -> u_qtb -> u_qp6 -> the entry select -> e1, -0.746 ns
  wire  fp_hzn;                                        // fp_haz without id_valid (assigned after hd_fn, below)
  (* keep = 1 *) wire qt_id = q_nz && !fp_hzn && id_last;   // (qnz)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && !redir_hard_q && qt_id != (id_valid && !fp_haz && id_last)) $fatal(1, "lut: qt_id");
`endif
  function automatic logic [63:0] lup_mask(input int k);
    for (int n = 0; n < 64; n++)
      case (k)
        0: lup_mask[n] = n[4] && !n[5] && !(n[0] ? (n[2] || n[3]) : n[1]);   // q_tr: qt_id && !redir_hard_q &&
                                                                             // !(d_valid ? lu_d1e || lu_d1w : lu_d0)
        1: lup_mask[n] = n[0] || n[1] || n[2] || n[3];                // (qpr) q_qx: qh_a || qh_b || md_wait || ser_wait_q
        3: lup_mask[n] = n[5] || (n[0] && !n[1] && !n[2] && !n[3]);   // (qen) a pop or o[0]: {o0, mis_hold x2, q_qx, qh_r, q_tr}
        5: lup_mask[n] = n[5] || (n[0] && !n[1] && !n[2] && !n[3] && !n[4]);   // (sxd) a pop or o: {o, ser_wait_q, mis_hold, qx_n, qh_r, q_tr}
        6: lup_mask[n] = !n[5] && n[0] && !n[1] && !n[2] && !n[3] && !n[4];    // (sxd) a pop, not o[2]: {o2, ser_wait_q, mis_hold, qx_n, qh_r, q_tr}
        7: lup_mask[n] = n[0] && !n[1] && !n[2] && !n[3] && !n[4] && !n[5];     // (sxd) the count's pop: {hx_p, ser_wait_q, mis_hold, qx_n, qr_n, q_tr}
        4: lup_mask[n] = !n[5] && n[0] && !n[1] && !n[2] && !n[3];    // (q1e) a pop, not o[2]: {o2, mis_hold x2, q_qx, qh_r, q_tr}
        default: lup_mask[n] = n[0] && !n[1] && !n[2] && !n[3];       // (qpr) a pop: q_tr, none of qh_r, q_qx, mis_hold
      endcase
  endfunction
  localparam logic [63:0] LUP_T = lup_mask(0), LUP_Q = lup_mask(1), LUP_P = lup_mask(2), LUP_E = lup_mask(3), LUP_S = lup_mask(4), LUP_E2 = lup_mask(5), LUP_S2 = lup_mask(6), LUP_P2 = lup_mask(7);
  wire q_tr, q_qr;
  ppc_lut6 #(.M (LUP_T)) u_qtb (.i ({redir_hard_q, qt_id, lu_d1e, lu_d1w, load_use_d0, d_valid}), .o (q_tr));   // (lue)
  // (qts) q_tr from a copy per slice: u_qtb drove 14 cells over the four slices, 1.86 ns median into the entry cells
  // (h01, four fits: q_tr into the entry cells 401 rows, -230 ns, worst -1.671). u_qtb keeps u_qp0 / u_hdp
  wire [3:0] q_trs;
  ppc_lut6 #(.M (LUP_T)) u_qtb0 (.i ({redir_hard_q, qt_id, lu_d1e, lu_d1w, load_use_d0, d_valid}), .o (q_trs[0]));   // (qts)
  ppc_lut6 #(.M (LUP_T)) u_qtb1 (.i ({redir_hard_q, qt_id, lu_d1e, lu_d1w, load_use_d0, d_valid}), .o (q_trs[1]));   // (qts)
  ppc_lut6 #(.M (LUP_T)) u_qtb2 (.i ({redir_hard_q, qt_id, lu_d1e, lu_d1w, load_use_d0, d_valid}), .o (q_trs[2]));   // (qts)
  ppc_lut6 #(.M (LUP_T)) u_qtb3 (.i ({redir_hard_q, qt_id, lu_d1e, lu_d1w, load_use_d0, d_valid}), .o (q_trs[3]));   // (qts)
`ifdef VERILATOR
  always_ff @(posedge clk) if (q_trs != {4{q_tr}}) $fatal(1, "qts: a slice copy against q_tr");
`endif
  // (ida) u_qta: u_qtb's cell on qt_ia (qt_id without id_last), so ia_c = id_valid && !load_use && !fp_haz (id_valid
  // carries !redir_hard_q, fp_haz = id_valid && fp_hzn); u_qtb's inputs in another order so the two are not one cell
  (* keep = 1 *) wire qt_ia = q_nz && !fp_hzn;            // (qnz)
  function automatic logic [63:0] qta_mask();          // i = {d_valid, load_use_d0, lu_d1w, lu_d1e, qt_ia, redir_hard_q}
    for (int n = 0; n < 64; n++) qta_mask[n] = n[1] && !n[0] && !(n[5] ? (n[2] || n[3]) : n[4]);
  endfunction
  localparam logic [63:0] QTA_M = qta_mask();
  ppc_lut6 #(.M (QTA_M)) u_qta (.i ({d_valid, load_use_d0, lu_d1w, lu_d1e, qt_ia, redir_hard_q}), .o (ia_c));
  // im_adv: one cell, as the map's own im_adv LUT was (d_valid, ex_hold, load_use_d1 and a LUT of the rest)
  (* keep = 1 *) wire ia_x = q_nz && !redir_hard_q && !fp_hzn;  // (qnz)   // id_valid && !fp_haz
  function automatic logic [63:0] iad_mask();          // i = {1'b0, ia_x, load_use_d0, load_use_d1, d_valid, ex_hold}
    for (int n = 0; n < 64; n++) iad_mask[n] = !n[0] && n[4] && !(n[1] ? n[2] : n[3]);
  endfunction
  localparam logic [63:0] IAD_M = iad_mask();
  ppc_lut6 #(.M (IAD_M)) u_iad (.i ({1'b0, ia_x, load_use_d0, load_use_d1, d_valid, ex_hold}), .o (im_adv));
  // (qpr) each pop a cell of q_tr, qh_r, mis_hold and q_qx (qh_a || qh_b || md_wait || ser_wait_q, one cell): qh_r one
  // LUT from the pop (was two, through u_qqr's OR with qh_a / qh_b); md_wait and ser_wait_q two (were one: no failing path
  // on cmb3's five seeds through them, 122 on s6 through u_qqr: ex_valid -> ex_vls -> comb~343 -> qh_r -> u_qqr -> u_qp1
  // (2.57 ns) -> the select -> e0, -1.014; m.valid -> qh_1 -> qh_r -> u_qqr -> u_qp1, -0.967). q_qr is kept for the check.
  wire q_qx;
  ppc_lut6 #(.M (LUP_Q)) u_qqx (.i ({ser_wait_q, ser_wait_q, ser_wait_q, md_wait, qh_b, qh_a}), .o (q_qx));
  // (sxd) the hold terms straight into the copy cells that have free pins: ser_wait_q (two LUTs from its registers, ten
  // inputs) and hx_p (u_fw0 -> u_hxp) went through u_qqx / u_qhr first, a LUT and a hop more into every copy (rq33_120, four
  // fits: ser_wait_q -> u_qqx -> the pop / pen cells 435 rows, -250 ns; hx_p -> u_qhr -> u_mfh 82, -62; ser_wait_q -> u_mfh2
  // s5 -2.082). The rest of each OR in a cell of its own: qx_n || ser_wait_q = q_qx, qr_n || hx_p = qh_r, qam || qh_b = qh_a ||
  // qh_b || md_wait. u_qqx / u_qhr stay for the readers with no free pin (u_en*, u_pgc, u_rpc) and the entries' qh_r
  wire qx_n, qam, qr_n;
  ppc_lut6 #(.M (64'hFFFF_FFFF_FFFF_FFFE)) u_qxn (.i ({3'b000, md_wait, qh_b, qh_a}), .o (qx_n));
  ppc_lut6 #(.M (64'hFFFF_FFFF_FFFF_FFFE)) u_qam (.i ({4'b0000, md_wait, qh_a}), .o (qam));
  ppc_lut6 #(.M (64'hFFFF_FFFF_FFFF_FFFE)) u_qrn (.i ({1'b0, qh_s, qh_4, qh_3, qh_2, qh_1}), .o (qr_n));
`ifdef VERILATOR
  always_ff @(posedge clk) if ((qx_n || ser_wait_q) != q_qx || (qr_n || hx_p) != qh_r || (qam || qh_b) != (qh_a || qh_b || md_wait))
    $fatal(1, "sxd: qx_n / qr_n / qam against q_qx / qh_r");
`endif
  // (hxe) hx_p straight into the entries' cells: after sxd they read qh_r, so hx_p (u_fw0 -> u_hxp) went through u_qhr
  // first, a LUT and a hop more (rq33_120, four fits: u_qhr -> the pop cells 184 rows, -151 ns, worst -1.682; -> the pen cells
  // 63, -39). The cells had no free pin: mis_hold joins qx_n's terms in u_qxm (mis_hold L2, so u_qxm is L3 as qx_n; no failing
  // row ran mis_hold into a pop / pen cell on those fits) and qh_r's other half is qr_n. hx_e is u_hxp's function from a cell
  // of its own (u_hxe, below u_hxp), so u_hxp keeps its 7 loads
  wire hx_e, qxm;
  wire [3:0] hx_es;                                    // (hxc) hx_e per slice
  ppc_lut6 #(.M (64'hFFFF_FFFF_FFFF_FFFE)) u_qxm (.i ({2'b00, mis_hold, md_wait, qh_b, qh_a}), .o (qxm));
`ifdef VERILATOR
  always_ff @(posedge clk) if (qxm != (qx_n || mis_hold) || hx_e != hx_p) $fatal(1, "hxe: qxm / hx_e against qx_n || mis_hold / hx_p");
  always_ff @(posedge clk) if (hx_es != {4{hx_p}} || fhz_bq != fhz_b) $fatal(1, "hxc: hx_es / fhz_bq against hx_p / fhz_b");   // (hxc) every cycle, in reset too
`endif
  assign q_qr = qh_r || qh_a || qh_b;
  ppc_lut6 #(.M (LUP_P2)) u_qp0 (.i ({hx_p, ser_wait_q, mis_hold, qx_n, qr_n, q_tr}), .o (q_pop0));   // (sxd)
  // (qen) queue entry 0's four slices (and h0r) load on a cell of the pop's terms and o[0] each, straight on
  // their enables (ppc_fetchq PEN): u_qp1 .. u_qp3, which drove only those slices, are these cells now (the third
  // mis_hold input is o[0]); u_qp0 keeps the count, u_qp4 .. u_qp7 entry 1. pop[1 .. 3] are not read with PEN.
  ppc_lut6 #(.M (LUP_E2)) u_qe0 (.i ({q_o0, ser_wait_q, hx_es[0], qxm, qr_n, q_trs[0]}), .o (q_pen[0]));   // (hxe)
  ppc_lut6 #(.M (LUP_E2)) u_qe1 (.i ({q_o0, ser_wait_q, hx_es[1], qxm, qr_n, q_trs[1]}), .o (q_pen[1]));   // (hxe)
  ppc_lut6 #(.M (LUP_E2)) u_qe2 (.i ({q_o0, ser_wait_q, hx_es[2], qxm, qr_n, q_trs[2]}), .o (q_pen[2]));   // (hxe)
  ppc_lut6 #(.M (LUP_E2)) u_qe3 (.i ({q_o0, ser_wait_q, hx_es[3], qxm, qr_n, q_trs[3]}), .o (q_pen[3]));   // (hxe)
  assign q_pop1 = q_pop0, q_pop2 = q_pop0, q_pop3 = q_pop0;
  // (q1e) entry 1's four slices: an enable cell (pop || o[1], LUP_E on o[1]) and a select cell (pop && !o[2]) each,
  // straight on the registers (ppc_fetchq P1E), in u_qp4 .. u_qp7's place; pop[4 .. 7] are not read with P1E
  ppc_lut6 #(.M (LUP_E2)) u_q1e0 (.i ({q_o1, ser_wait_q, hx_es[0], qxm, qr_n, q_trs[0]}), .o (q_pe1[0]));   // (hxe)
  ppc_lut6 #(.M (LUP_E2)) u_q1e1 (.i ({q_o1, ser_wait_q, hx_es[1], qxm, qr_n, q_trs[1]}), .o (q_pe1[1]));   // (hxe)
  ppc_lut6 #(.M (LUP_E2)) u_q1e2 (.i ({q_o1, ser_wait_q, hx_es[2], qxm, qr_n, q_trs[2]}), .o (q_pe1[2]));   // (hxe)
  ppc_lut6 #(.M (LUP_E2)) u_q1e3 (.i ({q_o1, ser_wait_q, hx_es[3], qxm, qr_n, q_trs[3]}), .o (q_pe1[3]));   // (hxe)
  ppc_lut6 #(.M (LUP_S2)) u_q1s0 (.i ({q_o2, ser_wait_q, hx_es[0], qxm, qr_n, q_trs[0]}), .o (q_ps1[0]));   // (hxe)
  ppc_lut6 #(.M (LUP_S2)) u_q1s1 (.i ({q_o2, ser_wait_q, hx_es[1], qxm, qr_n, q_trs[1]}), .o (q_ps1[1]));   // (hxe)
  ppc_lut6 #(.M (LUP_S2)) u_q1s2 (.i ({q_o2, ser_wait_q, hx_es[2], qxm, qr_n, q_trs[2]}), .o (q_ps1[2]));   // (hxe)
  ppc_lut6 #(.M (LUP_S2)) u_q1s3 (.i ({q_o2, ser_wait_q, hx_es[3], qxm, qr_n, q_trs[3]}), .o (q_ps1[3]));   // (hxe)
  assign q_pop4 = q_pop0, q_pop5 = q_pop0, q_pop6 = q_pop0, q_pop7 = q_pop0;
`ifdef VERILATOR
  // (sxd) the copies against today's pop and hold: pop = q_tr && none of qh_r, q_qx, mis_hold
  wire sxd_pop = q_tr && !qh_r && !q_qx && !mis_hold;
  // (hxe) the entries' cells against today's pop, apart from sxd's line
  always_ff @(posedge clk) if (q_pen != {4{sxd_pop || q_o0}} || q_pe1 != {4{sxd_pop || q_o1}} || q_ps1 != {4{sxd_pop && !q_o2}})
    $fatal(1, "hxe: an entry cell against today's pop");
  always_ff @(posedge clk)
    if (q_pop0 != sxd_pop || q_pen != {4{sxd_pop || q_o0}} || q_pe1 != {4{sxd_pop || q_o1}} || q_ps1 != {4{sxd_pop && !q_o2}} ||
        mf_h != (qh_r || q_qx || mis_hold) || mf_h2 != (qh_r || q_qx || mis_hold))
      $fatal(1, "sxd: a copy cell against today's pop / hold");
`endif
  // (ida) imm4_q's enable (im_rp || (ia_c && !ex_hold)) and ID's pop into the FP head (id_pop = q_take &&
  // !redir_hard_q: the pop's own function, q_hold == ex_hold) each one fixed cell of the pop's hold parts: EX's hold one LUT
  // from them, not ex_hold -> im_adv -> (id_pop ->) the register (r21cstf_s6's worst: m.rp -> m_rph -> hx_p -> hx_r ->
  // ex_hold -> im_adv -> id_pop -> hd_fz~20 -> hd_fz, -0.974 ns)
  function automatic logic [63:0] ime_mask();          // i = {1'b0, mis_hold, q_qx, qh_r, ia_c, im_rp}
    for (int n = 0; n < 64; n++) ime_mask[n] = n[0] || (n[1] && !n[2] && !n[3] && !n[4] && !n[5]);   // (sxd) n[5] ser_wait_q
  endfunction
  function automatic logic [63:0] hdp_mask();          // i = {1'b0, 1'b0, q_tr, mis_hold, qh_r, q_qx}
    for (int n = 0; n < 64; n++) hdp_mask[n] = n[3] && !n[2] && !n[1] && !n[0] && !n[4] && !n[5];   // (sxd) {hx_p, ser_wait_q, q_tr, mis_hold, qr_n, qx_n}
  endfunction
  // (mfh) the CR move-from masks mf4c / mf4o (64 registers) take EX's hold from a cell of the pop's parts
  // (mf_h = qh_r || q_qx || mis_hold = q_hold, == ex_hold, checked): at cstf's map ex_hold drove 116 loads, 64 of them
  // these masks' enables and values, and every hold-tree row crossed that net (r21cstf_s6: ex_hold -> im_adv 0.94 ns,
  // ex_hold -> u_lqbm, ex_hold -> fs_ctr~0 -> fs_srr0 -0.465; pwqm_s7 ex_hold -> fwq 2.10 ns)
  function automatic logic [63:0] mfh_mask();          // i = {3'b0, mis_hold, q_qx, qh_r}
    for (int n = 0; n < 64; n++) mfh_mask[n] = n[0] || n[1] || n[2] || n[3] || n[4] || n[5];   // (sxd) {qh_b, hx_p, ser_wait_q, mis_hold, qam, qr_n}
  endfunction
  localparam logic [63:0] MFH_M = mfh_mask();
  ppc_lut6 #(.M (MFH_M)) u_mfh (.i ({qh_b, hx_p, ser_wait_q, mis_hold, qam, qr_n}), .o (mf_h));   // (sxd)
  // (mfh2) a second cell for mf4o: u_mfh drove all 64 masks (65 loads; r24Aab2_s5 mis_hold -> u_mfh 3.23 ns ->
  // mf4c / mf4o, -0.465 ns)
  ppc_lut6 #(.M (MFH_M)) u_mfh2 (.i ({qh_b, hx_p, ser_wait_q, mis_hold, qam, qr_n}), .o (mf_h2));   // (sxd)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && mf_h2 != ex_hold) $fatal(1, "mfh2: mf4o's hold copy");
`endif
  localparam logic [63:0] IME_M = ime_mask(), HDP_M = hdp_mask();
  wire id_pop;
  ppc_lut6 #(.M (IME_M)) u_ime (.i ({ser_wait_q, mis_hold, qx_n, qh_r, ia_c, im_rp}), .o (im_en));   // (sxd)
  // (rse) id_rs_q / id_lst_q's enable: redirect || (ia_c && !(qh_r || q_qx || mis_hold))
  function automatic logic [63:0] rse_mask();          // i = {1'b0, mis_hold, q_qx, qh_r, ia_c, redirect}
    for (int n = 0; n < 64; n++) rse_mask[n] = n[0] || (n[1] && !n[2] && !n[3] && !n[4] && !n[5]);   // (sxd) n[5] ser_wait_q
  endfunction
  localparam logic [63:0] RSE_M = rse_mask();
  ppc_lut6 #(.M (RSE_M)) u_rse (.i ({ser_wait_q, mis_hold, qx_n, qh_r, ia_c, redirect}), .o (rs_en));   // (sxd)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && rs_en != (redirect || im_adv)) $fatal(1, "rse: id_rs_q's enable cell");
`endif
  ppc_lut6 #(.M (HDP_M)) u_hdp (.i ({hx_p, ser_wait_q, q_tr, mis_hold, qr_n, qx_n}), .o (id_pop));   // (sxd)
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (ia_c != (id_valid && !load_use && !fp_haz) || im_adv != (id_valid && !ex_hold && !load_use && !fp_haz) ||
                 im_en != (im_rp || im_adv) || id_pop != (id_take && !redir_hard_q) || mf_h != ex_hold ||
                 id_adv != (id_valid && !ex_hold && !load_use && !fp_haz && !redirect)))
      $fatal(1, "ida: ID's advance cells against their terms");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && (q_pop != {8{q_take && !redir_hard_q}} || q_tr != (id_valid && !load_use && !fp_haz && id_last && !redir_hard_q) ||
                        q_qr != (qh_r || qh_a || qh_b)))
      $fatal(1, "lup2: the pop's cells");
`endif
  // a third copy for the FP operand registers' 194 enables (R63 batch 3:
  // EX's hold into fa_q / fb_q / fc_q)
  // (fhr) fh_r's sync term from ex_valid and ex_u.sync themselves, a kept LUT of its own (fhr_s), not through
  // ex_vsy (a kept LUT of the two, 50 loads): ex_valid was three LUTs from fh_r (s1w_s7 at 100 MHz: ex_valid -> ex_vsy ->
  // comb~442 -> fh_r -> u_fhy -> g_fhe[2].u_eh -> ex_fbh_d[2][0], -0.638 ns; 21 FH endpoints on s7, all through it)
  // (fhr2) a fixed cell: as a kept net the map rebuilt it on ex_vsy (p18_fhr: fhr_s <- ex_vsy, wb_mayh~0, m_issq~0)
  function automatic logic [63:0] fhr_mask();              // i = {m_issq, m_issq, m.valid, wb_mayh, ex_u.sync, ex_valid}
    for (int n = 0; n < 64; n++) fhr_mask[n] = n[0] && n[1] && (n[2] || (n[3] && n[4]));
  endfunction
  localparam logic [63:0] FHR_M = fhr_mask();
  wire fhr_s;
  ppc_lut6 #(.M (FHR_M)) u_fhr (.i ({3'b000, ryq_q, ex_u.sync, ex_valid}), .o (fhr_s));   // (rh) C
  wire fh_r = qh_1 || qh_2 || qh_3 || qh_4 || fp_wait || fhr_s || (ex_vls && m_rph);   // (fhz: the checks' only)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && fhr_s != (ex_vsy && ryq_q)) $fatal(1, "fhr: fh_r's sync term");
`endif
  (* keep = 1 *) wire fh_a = (ex_vls && !d_rdy) || (ex_vsy && !d_idle);
  (* keep = 1 *) wire fh_b = (m_vdw && !d_valid) || (LU2 && ex_lsw && !(lsf_wo && d_valid && d_eok));
  // (fhz) the hold readers as one fixed cell each, fhr_s at the last level (tools/fhz24b.py): pre-cells E, E0, Bm, X
  wire fhz_e, fhz_e0, fhz_b, fhz_x;
  ppc_lut6 #(.M (64'hFFFFFFFFFFFFFFFE)) u_fze  (.i ({qh_1, qh_2, qh_3, qh_4, fp_wait, ser_wait_q}), .o (fhz_e));
  // (fwp) u_fze0 is below fp_wait (its guard reads FDL)
  // (fzb) fhz_b from its six registers under RPX (m_rph = m.valid && m_rpq && m_rpx && sl_done, ex_vls = ex_valid &&
  // ex_ls): level 1, was 2 (rq10 s7: m.valid -> m_rph -> u_fzb -> u_fzm -> mfv sload, -0.813); otherwise today's cell
  generate if (RPX) begin : g_fzb
    ppc_lut6 #(.M (64'h8000000000000000)) u_fzb (.i ({ex_valid, ex_ls, m.valid, m_rpq, m_rpx, sl_done}), .o (fhz_b));
  end else begin : g_fzb0
    ppc_lut6 #(.M (64'h8888888888888888)) u_fzb  (.i ({4'd0, ex_vls, m_rph}), .o (fhz_b));
  end endgenerate
  // (hxc) the fetch queue's private copy of fhz_b (u_fzb's cell), for u_hxe0-3 only
  wire fhz_bq;
  generate if (RPX) begin : g_fzbq
    ppc_lut6 #(.M (64'h8000000000000000)) u_fzbq (.i ({ex_valid, ex_ls, m.valid, m_rpq, m_rpx, sl_done}), .o (fhz_bq));
  end else begin : g_fzbq0
    ppc_lut6 #(.M (64'h8888888888888888)) u_fzbq (.i ({4'd0, ex_vls, m_rph}), .o (fhz_bq));
  end endgenerate
  // (xsp) mis_hold and fh_a on the readers' own pins; md_wait || fh_b one cell ahead (u_fzy), fhz_x for the check
  wire fhz_y;
  // (fby) fh_b's halves on their own pins: u_hxb1 / u_hxb2 (level 1, hxb's checks) for fh_b's two LUTs
  localparam logic [63:0] FBY_Z = LU2 ? 64'hFEFE_FEFE_FEFE_FEFE : 64'hEEEE_EEEE_EEEE_EEEE;
  ppc_lut6 #(.M (FBY_Z)) u_fzy  (.i ({3'd0, hx_b2c, hx_b1, md_wait}), .o (fhz_y));
  assign fhz_x = fh_a || mis_hold;                     // (xsp) the check's
  wire f_hold, oh_c, oh_t, mh_v;
  ppc_lut6 #(.M (64'hFFFFFFFFFFFFFFFE)) u_fzh  (.i ({fhz_e, fhr_s, fhz_b, fhz_y, fh_a, mis_hold}), .o (f_hold));
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ({fhz_e, fhz_e0, fhz_b, fhz_x} != {qh_1 || qh_2 || qh_3 || qh_4 || fp_wait || ser_wait_q,
                                                   qh_1 || qh_2 || qh_3 || qh_4 || fp_wait, ex_vls && m_rph, fh_a || mis_hold} ||
                 {f_hold, oh_c, oh_t, mh_v} != {4{fh_r || mis_hold || ser_wait_q || md_wait || fh_a || fh_b}}))
      $fatal(1, "fhz: the hold readers' cells against fh_r's OR");
`endif
  // (g4) the integer operand registers' enables on copies of their own: op_x, op_y, op_c, op_a, op_s each take
  // EX's hold from its own LUT of f_hold's parts (ex_hold and f_hold kept for their other loads), so the hold's last hop
  // drives 32 enables, not 160 (f12_s2: ex_valid -> ex_vls -> hx_a -> ex_hold -> op_x's enable, 171 loads, 2.68 ns,
  // -0.850 ns at 100 MHz)
`ifdef VERILATOR
  wire oh_x = fh_r || mis_hold || ser_wait_q || md_wait || fh_a || fh_b;   // (ope: the check's)
`endif
`ifdef VERILATOR
  wire oh_y = fh_r || mis_hold || ser_wait_q || md_wait || fh_a || fh_b;   // (ope: the check's)
`endif
  ppc_lut6 #(.M (64'hFFFFFFFFFFFFFFFE)) u_fzc  (.i ({fhz_e, fhr_s, fhz_b, fhz_y, fh_a, mis_hold}), .o (oh_c));   // (fhz)
  ppc_lut6 #(.M (64'hFFFFFFFFFFFFFFFE)) u_fzt  (.i ({fhz_e, fhr_s, fhz_b, fhz_y, fh_a, mis_hold}), .o (oh_t));   // (fhz) op_ct
`ifdef VERILATOR
  wire oh_a = fh_r || mis_hold || ser_wait_q || md_wait || fh_a || fh_b;   // (ope: the check's)
`endif
`ifdef VERILATOR
  wire oh_s = fh_r || mis_hold || ser_wait_q || md_wait || fh_a || fh_b;   // (ope: the check's)
`endif
  // (mfv) ex_mfv's select and ID's pop into the FP head (id_pop: hd_fz, hd_sel, hd_val) on copies of EX's
  // hold of their own, each one LUT of f_hold's parts (ex_hold kept for its other loads), so the hold's last hop drives
  // 32 and 3 loads, not 166 (g3_s3 at 100 MHz: ex_valid -> md_wait -> ex_hold -> ex_mfv's select, 166 loads, 4.24 ns,
  // -1.519 ns; ex_hold -> id_pop -> hd_fz, 2.92 ns, -1.234 ns)
  ppc_lut6 #(.M (64'hFFFFFFFFFFFFFFFE)) u_fzm  (.i ({fhz_e, fhr_s, fhz_b, fhz_y, fh_a, mis_hold}), .o (mh_v));   // (fhz)
  // (mfs) a second copy for g_mfv[16..31]'s sload (u_fzm keeps [0..15]): rq10 s7 u_fzm -> mfv sload 3.03 ns, -0.813
  wire mh_v2;
  ppc_lut6 #(.M (64'hFFFFFFFFFFFFFFFE)) u_fzm2 (.i ({fhz_e, fhr_s, fhz_b, fhz_y, fh_a, mis_hold}), .o (mh_v2));
  // (k1e) mfv's second copy (mh_p, for ID's pop into the FP head) is taken out, as in k2: synthesis built the
  // queue's pop (q_take~0) on a part of id_poph, one LUT more on the pop's path (k1_s2 / s4 at 100 MHz, -0.778 ns,
  // 19 endpoints). hd_fz, hd_sel and hd_val read id_pop as before.
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && mh_v2 != mh_v) $fatal(1, "mfs: mh_v's two cells");
  always_ff @(posedge clk) if (R1C && !rst && f_hold != ex_hold) $fatal(1, "f_hold");
  always @(negedge clk) if (!rst && fhz_y != (md_wait || fh_b)) $fatal(1, "fby: u_fzy against md_wait || fh_b");
  always_ff @(posedge clk) if (R1C && !rst && (mh_v != ex_hold)) $fatal(1, "ex_mfv's hold copy");
  always_ff @(posedge clk)
    if (R1C && !rst && ({oh_x, oh_y, oh_c, oh_a, oh_s} != {5{ex_hold}})) $fatal(1, "the operand registers' hold copies");
  always_ff @(posedge clk)
    if (R1C && !rst && q_hold != (qh_1 || qh_2 || qh_3 || qh_4 || md_wait || fp_wait || ser_wait_q || sync_wait_q ||
                           (ex_valid && ex_ls && !d_rdy) || mis_hold || lsh || (m.valid && mh_dw && !d_valid) ||
                           (ex_valid && ex_ls && m_rph)))
      $fatal(1, "q_hold by parts against its terms");
`endif
`ifdef VERILATOR
  // (R186) op_c is op_y with the split's + 4 whenever EX holds a uop (a uop killed in EX may leave it stale; the next
  // one reloads it)
  always_ff @(posedge clk)
    if (!rst && ex_valid && op_c != op_y + {29'd0, ex_s0ok, 2'b00}) $fatal(1, "op_c against op_y + 4 * ex_s0ok");
  always_ff @(posedge clk) if (!rst && q_hold != ex_hold) $fatal(1, "q_hold");
  always_ff @(posedge clk) if (!rst && m.valid && m_rpq != m.rp) $fatal(1, "m_rpq");
`endif
  wire  ex_adv  = ex_valid && !ex_hold;
  // A program exception for an enabled FP exception left pending by an MSR
  // write: FPSCR[FEX] = 1 when MSR[FE0/FE1] become nonzero (mtmsr, rfi, both
  // waiting for the FP state to settle) is taken before the next instruction,
  // with SRR0 that instruction (PEM table 6-16); an FP instruction in precise
  // mode takes its own from MEM (below), so FEX is never set here otherwise.
  (* dont_merge *) logic fex_h;                       // (fxh) fpscr_q[30]'s copy for the hold readers
  wire  fpx_cond = (msr_q[11] || msr_q[8]) && fex_h;   // (fxh) was fpscr_q[30]
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && fex_h != fpscr_q[30]) $fatal(1, "fxh: FEX's copy");
`endif
  logic ex_serc;                                       // ex_kmsr != 0, isync, a fault marker, FP unavailable
  wire  ex_serz  = ex_serc || irq_req || fpx_cond;
  assign ser_wait = ex_valid && ex_serz && rs_q;        // (rh) C
  // EX's uop becomes an exception: a fetch fault marker, FP unavailable, or
  // an interrupt or a pending FP program exception before the first uop of
  // an instruction. Only where the uop leaves EX (ex_adv) and MEM does not
  // kill it does this act, so it is formed from registers alone and EX's hold
  // and MEM's kill are not in front of MEM's fields
  // (not in a split's second cycle once its first word has gone, ex_s0ok:
  // the instruction completes, and the interrupt is taken before the next)
  wire  xc_irq   = irq_req && ex_first && !ex_s0ok;
  wire  xc_fpx   = fpx_cond && ex_first;
  wire  ex_xcm   = ex_ifault || xc_irq || xc_fpx || ex_fpun;
  // (xcs) MEM's SRR0 select on a kept LUT of its own: sc's pc + 4 unless the uop takes an exception, from
  // ex_rk[1] (= ex_u.op == OP_SC, registered) and ex_xcm's parts. Before, ex_xcm (53 loads) chose each of m.srr0's 32 bits
  // (s5w_s3 at 100 MHz: fpscr_q -> xcm_ni -> ex_xcm (53 loads, 2.90 ns over 17 LABs) -> mx.srr0~0 -> m.srr0, -0.683 ns,
  // the seed's worst); now ex_xcm keeps its other 21.
  (* keep = 1 *) wire srr_s = ex_rk[1] && !xcm_ni && !(xci0 && !ex_s0ok);
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && srr_s != ((ex_u.op == OP_SC) && !ex_xcm)) $fatal(1, "xcs: srr_s");
`endif

  // the early forward selects' write bits (qe_hk / qe_hf, qf_m, qf_w above)
  wire        qf_mx = ex_u.rd_we && !ex_xcm && !is_ld && !mis_hold && !algn;   // mx.rd_we && !mx.is_load
  wire        qf_wm = m.rd_we && !m_rpe;                 // wb_rd_we as WB takes MEM's uop

  // (R140) as three parts and the D-cache's own registers' hold terms (hx_a, hx_b) at the last LUT: EX's own
  // state (dq_e), the translation (dq_t, late from EX's sum) and the core's holds (dq_h)
  (* keep = 1 *) wire dq_e = ex_valid && (is_ld || (is_st && st_ok)) && !ex_xcm && !m_kp;
  // (rsk) dq_e for a load (m_lsp_q, whose term has mx.is_load = is_ld): no st_ok, so no res_kill
  (* keep = 1 *) wire dq_el = ex_valid && !ex_xcm && !m_kp;
  // RPX: a plain load or store, not lwarx / stwcx., not a misaligned split's word (from registers and the sum's
  // low bits), goes out with its page pending where the micro-TLB misses (d_xlp = xl_rp)
  wire ex_rpx = RPX && ex_u.cop == 3'd0 && !ex_u.reserve && !ex_u.cond && !mis_x && !ex_sp1 && !ex_s0ok;
  // (f1) dq_t one level after the translation's hits: !(xl_rp && !ex_rpx) && !algn laid out as
  // !algn_s && (!algn_t || db_any) && (go || !d_xl || ex_rpx), with the DBAT terms in pairs (each DBAT's hit and its
  // permission, the permission from registers) and the micro-TLB's uses ORed with the static part. Before, xl_rp's
  // OR, xl_rp and dq_t were three levels after db_a / du_use, and db_any -> algn two (c0_s3: op_c -> the DBAT compare
  // -> d_xlp~6 -> d_xlp -> dq_t -> d_idle_q, -1.346 ns at 100 MHz; s2_s1: op_c -> du_g -> du_use -> xl_rp's OR ->
  // xl_rp -> dq_t -> d_idle_q, -1.627). algn and xl_rp are kept as they were for their other loads.
  logic [3:0] dq_pk;                                   // DBAT k allows this access (registers only)
  always_comb
    for (int k = 0; k < 4; k++) dq_pk[k] = is_st ? bat_pp[4 + k] == 2'd2 : bat_pp[4 + k] != 2'd0;
  wire        dq_as = ls_mem && (ex_u.fp || ex_u.reserve || ex_u.cond || (ex_lsm && ex_first)) && boff != 2'd0;
  wire        dq_at = ls_mem && msr_q[MSR_DR] && ex_u.fp && ex_fd0 && ea_lo[11:0] == 12'hFFC;
  (* keep = 1 *) wire dq_g01 = (db_a[0] && db_b[0] && dq_pk[0]) || (db_a[1] && db_b[1] && dq_pk[1]);
  (* keep = 1 *) wire dq_g23 = (db_a[2] && db_b[2] && dq_pk[2]) || (db_a[3] && db_b[3] && dq_pk[3]);
  (* keep = 1 *) wire dq_h01 = !dq_at || (db_a[0] && db_b[0]) || (db_a[1] && db_b[1]);
  (* keep = 1 *) wire dq_h23 = (db_a[2] && db_b[2]) || (db_a[3] && db_b[3]);
  // (cyl) dq_ur / dq_un as fixed cells of the four uses (DUN = 4): with du_use a cell, the kept ORs took a
  // shared OR of the uses (d_xlp~0, which xl_rp / d_xlp also read) a LUT in front (p21_cyl2: u_g3 -> u_du -> d_xlp~0 ->
  // dq_un -> u_ocen, op_xt -> op_c 5 -> 6)
  wire dq_ur, dq_un;
  generate if (DUN == 4) begin : g_dq4
    ppc_lut6 #(.M (DQR_M)) u_dqr (.i ({du_use[3], du_use[2], du_use[1], du_use[0], ex_rpx, d_xl}), .o (dq_ur));
    ppc_lut6 #(.M (DQN_M)) u_dqn (.i ({du_use[3], du_use[2], du_use[1], du_use[0], d_xl, d_xl}), .o (dq_un));
  end else begin : g_dqn
    assign dq_ur = (|du_use) || !d_xl || ex_rpx;
    assign dq_un = (|du_use) || !d_xl;
  end endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && (dq_ur != ((|du_use) || !d_xl || ex_rpx) || dq_un != ((|du_use) || !d_xl)))
    $fatal(1, "cyl: dq_ur / dq_un's cells");
`endif
  (* keep = 1 *) wire dq_t = !dq_as && (dq_h01 || dq_h23) && (dq_g01 || dq_g23 || dq_ur);
  // d_req && !xl_rp, for m_lsp_q, the same way (!xl_rp takes the place of the replay's term)
  (* keep = 1 *) wire dq_n = !dq_as && (dq_h01 || dq_h23) && (dq_g01 || dq_g23 || dq_un);
  // (rpd) the replay flag's cells (declared at xl_rp)
  assign rp_ok = !ex_xcm && !algn;
  assign xl_n = dq_un || dq_g01 || dq_g23;            // = !xl_rp
  ppc_lut6 #(.M (RPD_M)) u_rp0 (.i ({rp_ok, rp_ok, rp_ok, rp_ok, rp_ok, xl_n}), .o (rp_c[0]));   // m.rp's D (through mx.rp)
  ppc_lut6 #(.M (RPD_M)) u_rp1 (.i ({rp_ok, rp_ok, rp_ok, rp_ok, rp_ok, xl_n}), .o (rp_c[1]));   // m_rpq's D
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && rp_c != {2{xl_rp && !ex_xcm && !algn}}) $fatal(1, "rpd: the replay flag's cells");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && (dq_t != (!(xl_rp && !ex_rpx) && !algn) || dq_n != (!xl_rp && !algn)))
      $fatal(1, "dq_t / dq_n after the translation's hits");
`endif
  // (A4) qf_mx as qf_mb && (dq_h01 || dq_h23): !algn = !dq_as && (!dq_at || db_any), and dq_h01 || dq_h23
  // = !dq_at || db_any, so the DBAT hit enters qf_m's own LUT one level after db_a (k1e_s1: op_x -> the DBAT compare
  // -> db_any -> qf_m~6 -> qf_m~7, -1.640 ns at 100 MHz, the seed's worst)
  wire        qf_mb = ex_u.rd_we && !ex_xcm && !is_ld && !mis_hold && !dq_as;
  (* keep = 1 *) wire [3:0] qf_me = (ex_hold ? qe_hk[1] : qe_hf[1]) & {4{qf_mb}};
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && qf_mx != (qf_mb && (dq_h01 || dq_h23))) $fatal(1, "A4: qf_mx by parts");
`endif
  always_ff @(posedge clk) begin
    qf_m <= qfm_d;                                     // (qem) today's form in the check below
    qf_w <= qfw_d;
  end
  // (qem) qe_m / qf_m / qf_w with EX's hold at the last cell, from a private copy of it (u_fzq: f_hold's cell, the
  // OR of the hold's parts): rq9 s6 ex_fbed -> ... -> ex_hold -> qe_m~0 -> qe_m~2 -> qf_me -> qf_m, 8 levels, -0.704 (24 fits)
  wire qem_x;
  ppc_lut6 #(.M (64'hFFFFFFFFFFFFFFFE)) u_fzq (.i ({fhz_e, fhr_s, fhz_b, fhz_y, fh_a, mis_hold}), .o (qem_x));   // (qem on xsp's pins)
  genvar qmf;
  generate for (qmf = 0; qmf < 4; qmf = qmf + 1) begin : g_qem
    wire ma, kb, pb, k3, p3, k2, p2;
    ppc_lut6 #(.M (64'hFF00FF00F0F0CCCC)) u_em (.i ({mem_hold, qem_x, qe_hk[2][qmf], qe_hk[1][qmf], qe_hf[1][qmf], 1'b0}), .o (qem_d[qmf]));
    ppc_lut6 #(.M (64'h00FF000000000000)) u_ma (.i ({qe_hk[2][qmf], m.rd_we, m.is_load, 3'b000}), .o (ma));
    ppc_lut6 #(.M (64'hFFF0000000000000)) u_kb (.i ({qe_hk[1][qmf], qf_mb, dq_h01, dq_h23, 2'b00}), .o (kb));
    ppc_lut6 #(.M (64'hFFF0000000000000)) u_pb (.i ({qe_hf[1][qmf], qf_mb, dq_h01, dq_h23, 2'b00}), .o (pb));
    ppc_lut6 #(.M (64'hFF00FF00F0F0CCCC)) u_fm (.i ({mem_hold, qem_x, ma, kb, pb, 1'b0}), .o (qfm_d[qmf]));
    ppc_lut6 #(.M (64'hFFFF000000000000)) u_k3 (.i ({qe_hk[3][qmf], wb_rd_we, 4'd0}), .o (k3));
    ppc_lut6 #(.M (64'hFFFF000000000000)) u_p3 (.i ({qe_hf[3][qmf], wb_rd_we, 4'd0}), .o (p3));
    ppc_lut6 #(.M (64'hFFFF000000000000)) u_k2 (.i ({qe_hk[2][qmf], qf_wm, 4'd0}), .o (k2));
    ppc_lut6 #(.M (64'hFFFF000000000000)) u_p2 (.i ({qe_hf[2][qmf], qf_wm, 4'd0}), .o (p2));
    ppc_lut6 #(.M (64'hFF00F0F0CCCCAAAA)) u_fw (.i ({wb_hold, qem_x, k3, p3, k2, p2}), .o (qfw_d[qmf]));
  end endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (qem_x != ex_hold ||
                 qem_d != (mem_hold ? qe_hk[2] : ex_hold ? qe_hk[1] : qe_hf[1]) ||
                 qfm_d != (mem_hold ? qe_hk[2] & {4{m.rd_we && !m.is_load}} : qf_me & {4{dq_h01 || dq_h23}}) ||
                 qfw_d != (wb_hold ? (ex_hold ? qe_hk[3] : qe_hf[3]) & {4{wb_rd_we}} : (ex_hold ? qe_hk[2] : qe_hf[2]) & {4{qf_wm}})))
      $fatal(1, "qem: u_fzq or qe_m / qf_m / qf_w's cells against today's");
`endif
  (* keep = 1 *) wire dq_h = !(hx_r || md_wait || ser_wait);
  assign d_req   = dq_e && dq_t && dq_h && !hx_a && !hx_b;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && d_req != (ex_valid && !ex_hold_o && (is_ld || (is_st && st_ok)) && !(xl_rp && !ex_rpx) && !ex_xcm && !m_kp && !algn))
      $fatal(1, "d_req by parts");
`endif
  // a split's first word goes into MEM as a uop of its own (m.sp0) when it
  // makes its request; otherwise (a replay, an exception) MEM takes nothing
  // this cycle, and the uop goes next cycle as without a split
  // (A3) without !algn: whenever mis_hold is 1, algn is 0 (mis_hold needs ex_msw or ex_msh, registered
  // for an integer access that is not lwarx / stwcx. / lmw / stmw, asserted above; algn needs FP, a reservation or
  // lmw / stmw). As a term here it put the DBAT compare's OR (db_any -> algn) in front of op_c's enable and m.valid
  // (k1e_s3: op_x -> the DBAT compare -> db_any -> algn -> op_c's enable, -1.204 ns at 100 MHz). Checked below.
  wire   mis_go = mis_hold && !ex_hold_o && !xl_rp && !ex_xcm;
  // (opt7) op_ct's enable as one fixed cell with EX's register hold (hx_r) and the translation's hits as its own
  // inputs: ot_ld || (ot_m && !hx_r && !xl_rp), !xl_rp = dq_un || dq_g01 || dq_g23 (|db_go is dq_g01 || dq_g23); ot_m the
  // rest of mis_go && !m_kp (mis_hold, ex_xcm, m_kp and ot_n, the other hold terms, kept). Through dq_h and mv_b hx_r was
  // three LUTs from op_ct (r7stk11_s1's worst: icbi_ack -> mh_4 -> mh_e -> hx_r -> dq_h -> mv_b -> op_ct[17]~38 (2.11 ns)
  // -> op_ct, -1.011; cmb2_s5's: sl_done -> m_rph -> hx_r -> dq_h -> mv_b -> op_ct~38, -0.795); now one. op_ct fails on all
  // five cmb2 seeds (20 / 18 / 7 / 16 / 12 endpoints).
  wire ot_ld = !oh_t || rl_y;                       // (fhz: the check's only)
  (* keep = 1 *) wire ot_n  = !md_wait && !ser_wait && !hx_a && !hx_b;
  (* keep = 1 *) wire ot_m  = mis_hold && !ex_xcm && !m_kp && ot_n;
  function automatic logic [63:0] ot_mask();               // i = {dq_g23, dq_g01, dq_un, hx_r, ot_m, ot_ld}
    for (int n = 0; n < 64; n++) ot_mask[n] = n[0] || (n[1] && !n[2] && (n[3] || n[4] || n[5]));
  endfunction
  localparam logic [63:0] OT_M = ot_mask();
  // (opt8) the enable reads a copy of hx_r of its own (a fixed cell of hx_r's last LUT, the inputs the map gives
  // hx_r: mh_e, ex_vsy, wb_mayh, m.valid && m_iss, fp_wait || (ex_vls && m_rph)), so hx_r keeps the loads it had without
  // opt7: on stk14_s2's worst hx_r had 8 (m.valid -> mh_2 -> mh_e -> hx_r -> ex_hold -> comb~481 -> qf_me -> qf_m, -0.826)
  function automatic logic [63:0] hxc_mask();              // i = {0, hx_p, hx_m, wb_mayh, ex_vsy, mh_e}
    for (int n = 0; n < 64; n++) hxc_mask[n] = n[0] || n[4] || (n[1] && (n[2] || n[3]));
  endfunction
  localparam logic [63:0] HXC_M = hxc_mask();
  wire hx_m = m.valid && m_iss;
  wire hx_p;                                           // (hxp) driven below fp_wait: u_hxp, or today's OR
  // (hxm) the sync term from registers, not through ex_vsy: ex_vsy && (wb_mayh || hx_m)
  (* keep = 1 *) wire hx_s = ex_valid && ex_u.sync && ry_q;   // (rh) C
  wire hx_rc;
  // (hxm2) opt8's copy with u_hxr's inputs and mask (was {0, hx_p, hx_m, wb_mayh, ex_vsy, mh_e}, HXC_M)
  ppc_lut6 #(.M (64'hFFFF_FFFF_FFFF_FFFE)) u_hxc (.i ({hx_s, hx_p, mh_4, mh_3, mh_2, mh_1}), .o (hx_rc));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && hx_s != (ex_vsy && ry_q)) $fatal(1, "hxm: hx_s against ex_vsy && (wb_mayh || hx_m)");
  always_ff @(posedge clk) if (!rst && hx_r != (mh_e || hx_p || (ex_vsy && ry_q))) $fatal(1, "hxm: hx_r against mh_e || hx_p || the sync term");
`endif
  wire ot_en;
  // (fhz) ot_en = !oh_t || F1, F1 the same mask with ot_ld = rl_y (with !oh_t ot_ld is 1 and so is ot_en): oh_t is
  // one cell from op_ct's enable (was oh_t -> ot_ld -> u_oten)
  wire fhz_f1;
  // (otc) op_ct's enable as op_c's (occ2 / occ3): u_fzf1 is u_ocy's copy (ot_y = ot_m && !hx_rc from ot_m's own
  // terms), u_oten u_ocen's function over {dq_g23, dq_g01, dq_un, ot_y, rl_y, oh_t}: the translation's hits and rl_y one
  // cell from the enable (were two), ot_n two (three), hx_rc two, oh_t one
  ppc_lut6 #(.M (64'h0004_0000_0004_0000)) u_fzf1 (.i ({mis_hold, mis_hold, ex_xcm, m_kp, ot_n, hx_rc}), .o (fhz_f1));
  ppc_lut6 #(.M (64'hFDFD_FDFD_FDFD_FDDD)) u_oten (.i ({dq_g23, dq_g01, dq_un, fhz_f1, rl_y, oh_t}), .o (ot_en));
`ifdef VERILATOR
  always @(negedge clk) if (!rst && fhz_f1 != (ot_m && !hx_rc)) $fatal(1, "otc: ot_y against ot_m && !hx_rc");
  always @(negedge clk) if (!rst && ot_en != (!oh_t || rl_y || (ot_m && !hx_rc && (dq_un || dq_g01 || dq_g23))))
    $fatal(1, "otc: ot_en against !oh_t || rl_y || (ot_m && !hx_rc && the hits)");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (ot_en != (ot_ld || (mis_go && !m_kp)) || hx_rc != hx_r)) $fatal(1, "opt7 / opt8: op_ct's enable");
`endif
  // (R140) MEM's valid bit with the translation's replay (xl_rp, late from EX's sum) at the last LUT: through
  // mis_go and d_req's shared logic it was two levels in front of m.valid (ppc_cpu spike: op_y -> the
  // micro-TLB compare -> du_use -> xl_rp -> d_req -> m.valid, -1.88 ns at 120 MHz)
  (* keep = 1 *) wire mv_a = ex_adv && !m_kp;
  (* keep = 1 *) wire mv_b = mis_hold && !ex_hold_o && !ex_xcm && !m_kp;   // (A3: !algn redundant)
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && (mv_a || (mv_b && !xl_rp)) != ((ex_adv || mis_go) && !m_kp)) $fatal(1, "m.valid's next value by parts");
  always_ff @(posedge clk)
    if (!rst && mis_hold && algn) $fatal(1, "A3: algn with mis_hold");
`endif
  assign d_we    = is_st && ex_u.cop == 3'd0;
  assign d_addr  = {d_pahi, ea_x[11:2], 2'b00};
  assign d_be    = st_be;                              // a load's lanes too (an inhibited load is made with them)
  assign d_wdata = st_data;
  // (wmg) the WIMG as cells one LUT after the hits (DUN = 4; else today's): A / B the micro-TLB's entry pairs,
  // DA / DB the DBATs' (their hit folded in), then one cell with real mode; r_wimg's D is this cell (ppc_dcache wmg)
  function automatic logic [63:0] wpr_mask();           // i = {h1, h1, w1, h0, w0, w0}: (h0 && w0) || (h1 && w1)
    for (int n = 0; n < 64; n++) wpr_mask[n] = (n[2] && n[0]) || (n[4] && n[3]);
  endfunction
  function automatic logic [63:0] wbp_mask();           // i = {w1, b1, a1, w0, b0, a0}: (a0 && b0 && w0) || (a1 && b1 && w1)
    for (int n = 0; n < 64; n++) wbp_mask[n] = (n[0] && n[1] && n[2]) || (n[3] && n[4] && n[5]);
  endfunction
  function automatic logic [63:0] wfn_mask(input logic c);   // i = {DR, DR, DB, DA, B, A}: DR ? A | B | DA | DB : c
    for (int n = 0; n < 64; n++) wfn_mask[n] = n[5] ? (n[0] || n[1] || n[2] || n[3]) : c;
  endfunction
  localparam logic [63:0] WPR_M = wpr_mask(), WBP_M = wbp_mask(), WF0_M = wfn_mask(1'b0), WF1_M = wfn_mask(1'b1);
  genvar wb;
  generate if (DUN == 4) begin : g_wmg
    for (wb = 0; wb < 4; wb = wb + 1) begin : g_b
      wire a, bb, da, db;
      ppc_lut6 #(.M (WPR_M)) u_wa (.i ({du_hp[1], du_hp[1], du_wimg[1][wb], du_hp[0], du_wimg[0][wb], du_wimg[0][wb]}), .o (a));
      ppc_lut6 #(.M (WPR_M)) u_wb (.i ({du_hp[3], du_hp[3], du_wimg[3][wb], du_hp[2], du_wimg[2][wb], du_wimg[2][wb]}), .o (bb));
      ppc_lut6 #(.M (WBP_M)) u_wda (.i ({bat_wimg[5][wb], db_b[1], db_ap[1], bat_wimg[4][wb], db_b[0], db_ap[0]}), .o (da));
      ppc_lut6 #(.M (WBP_M)) u_wdb (.i ({bat_wimg[7][wb], db_b[3], db_ap[3], bat_wimg[6][wb], db_b[2], db_ap[2]}), .o (db));
      ppc_lut6 #(.M ((wb < 2) ? WF1_M : WF0_M)) u_wf (.i ({msr_q[MSR_DR], msr_q[MSR_DR], db, da, bb, a}), .o (d_wimg[wb]));
    end
  end else begin : g_nwmg
    assign d_wimg = d_wimg_x;
  end endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && d_wimg != d_wimg_x) $fatal(1, "wmg: d_wimg %b against d_wimg_x %b", d_wimg, d_wimg_x);
`endif
  assign d_op    = ex_u.cop;
  assign d_resv  = ex_u.reserve;
  assign d_cond  = ex_u.cond;
  assign d_xlp   = RPX && xl_rp;

  // ============================================================ floating point
  // 603e chapter 2.3.4.2 and 6.4.3; the units are ppc_fpu*.sv.
  //
  // FPRs (ppc_fpregfile, MLAB) are read in ID as the GPRs are and registered
  // into EX, with the write port forwarded. The multiply-add pipeline and the
  // divider are issued from EX as the uop leaves it (so an older instruction
  // that faults in MEM kills it first: once issued nothing older can fault);
  // their results come back on one port, FL cycles later for the multiply-add
  // unit, the divider's after its hand-over. The small unit (fmr, fneg, fabs,
  // fnabs, fsel, mffs; two cycles) and FP loads write their FPR in WB.
  //
  // Fast port (ppc_fpu_fast, study D-21, D-22): a single op whose operands
  // are all single values (fpu_fast_route, registered with the operands as
  // ex_ffast) and frsqrte write LS cycles after issue instead of FL. A fast
  // op issues only when no result is due LS or more cycles ahead (ffbl_q), so
  // results still come in issue order.
  //
  // FPR writes. One write port: an FPU result and a WB write never land in one
  // cycle, because fr_at says which cycles the FPU port will write and a WB
  // writer is held instead (a small-unit op in EX, an FP load in MEM). The
  // multiply-add unit's results come exactly FL (fast: LS) cycles after
  // issue; the divider's FDL cycles after it hands its result over, the last
  // cycle of d_inj_req (WB writers wait while it asks, and the cycle after).
  //
  // Scoreboard. pend[r]: a write of FPR r is outstanding, set as its producer
  // leaves EX, cleared as it is written (or as an FP load is replayed in MEM).
  // A first uop waits in ID while an FPR it reads is pending (RAW), or one it
  // writes is (WAW), unless that write lands this cycle; the producer in EX is
  // compared directly. With FWW a WAW wait on an FPU-port write ends when that
  // write lands in the uop's first EX cycle or the next, and a port write older
  // than a uop that has left EX for the same FPR does not clear its bit (wsk_q). A read whose write lands this cycle takes the write
  // port's data, except lfs's, which is converted in WB and read a cycle later.
  //
  // FPSCR in program order. Multiply-add results come in issue order; a
  // divide could finish after younger ones, so no multiply-add op issues while
  // a divide is between its start and its hand-over (the 603e blocks its FPU
  // for fdiv, fdivs and fres, 603e 6.4.3), and a divide starts only once the
  // multiply-add ops ahead of it are past the point where its result joins
  // them. Compares, mffs, mcrfs, the
  // mtfs* instructions and Rc = 1 moves wait
  // in EX until nothing older can change the FPSCR (fs_idle): "every FPSCR
  // instruction appears to synchronize the effects of all floating-point
  // instructions" (PEM 4.2.2.5, 603e 2.3.4.2.5), and R30's census reads FPRF
  // through mcrfs straight after an op. A compare's flags enter the FPSCR in
  // MEM; the mtfs* instructions and mcrfs write it as they leave EX.
  //
  // CR1 (Rc = 1) is FPSCR[0-3] after the instruction (PEM table 2-2): known in
  // EX for the moves and FPSCR instructions; an arithmetic op with Rc = 1 is
  // held in MEM until its result is in and takes it then.
  //
  // Exceptions. MSR[FP] = 0: FP unavailable (0x800) in place of the first uop
  // in EX (603e 4.5.8). MSR[FE0/FE1] = 00: enabled exceptions are ignored, as
  // in all three games (R30); an enabled invalid or zero divide still writes
  // no frD (the units' flags.wr). Any other FE setting is precise mode on the
  // 603e (603e 4.1, 4.5.7.1: the imprecise modes are implemented as precise):
  // every op that can change the FPSCR is then held in MEM until it has, and
  // if FEX is set the program exception (0x700, SRR1[11]) is taken with SRR0
  // the instruction, which has executed (PEM 3.3.6, table 6-16).
  localparam int FL  = 3 + int'(P1A) + int'(P2) + int'(P3) + int'(P4A) + int'(P5A) + int'(P5) + int'(P6A) + int'(P6) + int'(P7);
  localparam int FDL = 2 + int'(P5A) + int'(P5) + int'(P6A) + int'(P6) + int'(P7);   // hand-over to result
  // cycles from issue to S4b, where the divider's result joins: a divide
  // starts only once every multiply-add op ahead of it is past S4b, or a
  // short one (special operands) could hand over in front of an older op
  localparam int FDP = 1 + int'(P1A) + int'(P2) + int'(P3) + int'(P4A);
  localparam logic [FL-1:0] FPRE = ~({FL{1'b1}} >> (FDP - 1));    // fr_at[FL-1 : FL-FDP+1]
  // the fast port's latency: ppc_fpu_sfma's stage boundaries (SQ1 ... SQ5; all five, LS = 6: R53, 6
  // closes, 5 does not)
  localparam int LS  = sfma_latency(SQ1, SQ2, SQ3, SQ4, SQ5);

  // -------------------------------------------------- FPR file, operands
  logic [63:0] rf_fa, rf_fb, rf_fc;
  logic        fo_valid;
  logic [4:0]  fo_tag;
  logic [63:0] fo_res;
  logic [63:0] fo_rsx;                                 // fo_res's copy (ppc_fpu_fma out_rsx), for the classes
  logic [2:0]  fo_ncl;                                 // (fcl) {e1, nan, snan} of fo_res, a register of the unit's
  fpu_flags_t  fo_flags;
  logic [63:0] lfs_dbl;
  logic        lfs_z;                                  // (fcr2) u_lfs: the word is +-0
  wire  [4:0]  id_fa = q_hi[20:16], id_fb = q_hi[15:11], id_fc = q_pd.fci;
  wire         fw_fpu = fo_valid && fo_flags.wr;
  // a WB writer writes as it leaves: the small unit's at once (MEM let it go
  // only into a free port cycle), an FP load once its word has been here a
  // cycle (lfs's conversion) and the FPU port is free; from registers
  wire         wb_fpok = wb_got && wb_c2 && !fr_at[0] && !wb_blk;
  // FP load write slot (FLW). The 603e's FP load is 2:1 like its integer load (603e table 6-6); here the
  // word arrives in WB, and lfs's conversion takes that cycle and the next (u_lfs). With FLW the load
  // leaves WB as its word arrives (as an integer load does) into fl_*, which writes the FPR in the next
  // cycle the port is free: after the FPU port's result (fr_at[0]) and a small-unit result leaving WB
  // (fw_wbs), which come first. In its first cycle the slot's lfs value is u_lfs's output, from the word
  // registered as the load left WB; if the port is busy it is kept (fl_dat, fl_p2). A second FP load
  // waits in WB while the slot is full. The scoreboard keeps frD pending until the slot writes it.
  logic        fl_v, fl_p2, fl_sl;
  logic [4:0]  fl_frd;
  logic [31:0] fl_hi, fl_lo;
  logic [63:0] fl_dat;
  wire         fw_wbs = wb_valid && wb_fpw && !wb_isld;          // a small-unit result, written as WB is left
  wire  [31:0] ldw    = wb_gtl ? wb_dq : d_rdata;                // WB's word as it is or as it arrives
  wire         fl_go  = FLW && fl_v && !fr_at[0] && !fw_wbs && !wb_blk;
  wire  [63:0] fl_val = fl_sl ? (fl_p2 ? fl_dat : lfs_dbl) : {fl_hi, fl_lo};
  // WB lets an FP load go: with FLW once the slot is free or frees now, else once written (wb_fpok)
  wire         wb_flok = FLW ? (!fl_v || fl_go) : wb_fpok;
  wire         fw_wbp = FLW ? fw_wbs : wb_valid && wb_fpw && (!wb_isld || wb_fpok);
  // the WB-side write this cycle (at most one: the slot waits for a small-unit result), for the scoreboard
  wire         fw_wv  = fw_wbp || fl_go;
  // (R140, FLW) the WB side's index and data chosen by fw_wbs (one LUT of WB's registers) where they were
  // chosen by fl_go: wherever there is a WB-side write it is fw_wbs's (a small-unit result) or the slot's
  // (fl_go, never with fw_wbs), so the two agree wherever the port writes. Through fl_go (81 loads), WB's
  // wb_fpw reached the FP register file's write data four levels deep (c7_s1: wb_fpw -> fl_go -> fw_dat ->
  // the MLAB, -1.46 ns at 110 MHz)
  wire  [4:0]  fw_wr  = FLW ? (fw_wbs ? wb_frd : fl_frd) : (fl_go ? fl_frd : wb_frd);
  wire         fw_we  = fw_fpu || fw_wv;
  // (s0) the three FPR copies' write enable as three fixed cells of fw_fpu || fw_wbp || fl_go (= fw_we), one
  // per MLAB copy (65 loads each, where fw_we drove all 195)
  wire  [2:0]  fw_wes;
  ppc_lut6 #(.M (64'hFEFE_FEFE_FEFE_FEFE)) u_fwe0 (.i ({3'd0, fl_go, fw_wbp, fw_fpu}), .o (fw_wes[0]));   // (s0)
  ppc_lut6 #(.M (64'hFEFE_FEFE_FEFE_FEFE)) u_fwe1 (.i ({3'd0, fl_go, fw_wbp, fw_fpu}), .o (fw_wes[1]));   // (s0)
  ppc_lut6 #(.M (64'hFEFE_FEFE_FEFE_FEFE)) u_fwe2 (.i ({3'd0, fl_go, fw_wbp, fw_fpu}), .o (fw_wes[2]));   // (s0)
`ifdef VERILATOR
  always_ff @(posedge clk) if (fw_wes != {3{fw_we}}) $fatal(1, "s0: fw_wes against fw_we");   // (s0) every cycle, in reset too
`endif
  wire  [4:0]  fw_idx = fo_valid ? fo_tag : fw_wr;
  wire  [63:0] fw_dat = fo_valid ? fo_res : FLW ? (fw_wbs ? wb_fdat_q : fl_val) :
                       fl_go ? fl_val : !wb_isld ? wb_fdat_q : wb_fsl ? lfs_dbl : {fhi_q, wb_dq};
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && fw_we && !fo_valid &&
        ({fw_wr, fw_dat} != {fl_go ? fl_frd : wb_frd, fl_go ? fl_val : !wb_isld ? wb_fdat_q : wb_fsl ? lfs_dbl : {fhi_q, wb_dq}}))
      $fatal(1, "FPR write port: the WB side by fw_wbs against fl_go");
`endif
  // the forward into ID's capture: an FPU result or a small-unit result (both
  // from registers); not a load's word (lfs is converted in WB, lfd's second
  // word arrives in MEM), which is read from the file a cycle later
  wire  [63:0] fw_fdt = fo_valid ? fo_res : wb_fdat_q;

  // the written value's !fpu_sgl_val, per source (fw_dat's select after)
  logic        rf_na, rf_nb, rf_nc;
  // (lfs's word converted is always a single value: 1, checked at every read
  // below; its conversion is in front of the write, R63 batch 4)
  wire         fw_nsv = !(fo_valid ? sv_fo : FLW ? (fw_wbs ? sv_wbf : (fl_sl || fpu_sgl_val({fl_hi, fl_lo}))) :
                          fl_go ? (fl_sl || fpu_sgl_val({fl_hi, fl_lo})) : !wb_isld ? sv_wbf :
                          wb_fsl ? 1'b1 : fpu_sgl_val({fhi_q, wb_dq}));
  ppc_fpregfile u_frf (
    .clk (clk), .ra (id_fa), .rb (id_fb), .rc (id_fc),
    .qa (rf_fa), .qb (rf_fb), .qc (rf_fc), .na (rf_na), .nb (rf_nb), .nc (rf_nc),
    .we (fw_wes[0]), .we_b (fw_wes[1]), .we_c (fw_wes[2]), .wa (fw_idx), .wd (fw_dat), .wn (fw_nsv)   // (s0)
  );

  // ------------------------------------------------------------ scoreboard
  // Everything ID needs is formed a cycle ahead, for both uops that can be the
  // queue head next cycle (entry 0 if ID does not take it, entry 1 if it
  // does), and registered: the hazard and the forward selects then come from
  // registers (the forward select drives 64 bits of each operand copy). A
  // head that arrives straight from fetch has none and waits a cycle. The
  // early forms are conservative where the exact one depends on this cycle's
  // late signals: a producer in EX counts as issuing, a load's write in WB
  // never forwards. An FPU result forwards only while FPSCR[VE] = FPSCR[ZE]
  // = 0, when its write enable is always 1 (ppc_fpu_fma: flags.wr is 0 only
  // for an enabled invalid or zero divide); those bits change only from an
  // FPSCR instruction, which waits for the FPU to empty.
  logic [31:0] pend;
  logic        ex_frw;                                 // = ex_fpw (the scoreboard's copy)
  logic [31:0] ex_froh;                                // ex_frw, as a one-hot of frD (pend's set is then
                                                       // one LUT after the late fp_go)
  wire  [4:0]  ex_frd = ex_u.rd;
  wire         fp_go  = ex_adv && !m_kp && !ex_xcm;    // an FP uop leaves EX for good
  logic [FL-1:0]      fr_at;                           // [k]: the FPU port writes k cycles from now
  logic [FL-1:0][4:0] fr_ix;                           // ... that write's FPR
  wire         fok    = !fpscr_q[7] && !fpscr_q[4];    // VE, ZE: an FPU result forwards
  // FWW: wsk_q, the port's write this cycle is older than a uop writing the same FPR that left EX last cycle
  // (with the write then a cycle ahead), so it does not clear the FPR's pending bit (fo_clr)
  logic        wsk_q;
  logic [4:0]  wsk_r;
  wire         fo_clr = fo_valid && !(FWW && wsk_q && wsk_r == fo_tag);
  // a small-unit result in WB next cycle: only where MEM surely advances (no
  // FPR port wait, no answer WB could still wait for)
  assign       wb_mayh = wb_valid && ((wb_iss && !wb_got) || wb_fl);
  wire         m_mwb  = m.valid && m.fpw && !m.is_load && !fr_at[1] && !wb_blk && !wb_mayh &&
                        !(m.fpser && !m_fsok);
  // FPR r pending next cycle, conservatively: pend[r] looked up first, and
  // this cycle's clears and EX's producer applied by comparing r, so the
  // lookup and the compares run side by side
  function automatic logic f_pn(input logic [31:0] pd, input logic [4:0] r, input logic fv, input logic [4:0] ft,
                                input logic wv, input logic [4:0] wr, input logic xv, input logic [4:0] xr);
    f_pn = (pd[r] && !(fv && ft == r) && !(wv && wr == r)) || (xv && xr == r);
  endfunction
  wire         ex_fh  = ex_valid && ex_frw;
  function automatic logic f_hit(input logic [4:0] r, input logic fa, input logic [4:0] fi, input logic mw, input logic [4:0] mr);
    f_hit = (fa && fi == r) || (mw && mr == r);
  endfunction
  // per candidate head h (0: entry 0, 1: entry 1): {A, B, C} forward hit and
  // ready, frD free, and the whole hazard. Entry 1 is the head only after a
  // pop, when today's head has gone to EX: its frD counts as pending too.
  logic [1:0][2:0] nx_hit, nx_rdy, hd_hit;
  // FP operand bypass (FBYP): an operand whose FPU-port write lands the cycle after next (fr_at[2]) is ready
  // for a head that would enter EX next cycle and takes the result in its first EX cycle from fo_res
  // (ex_fbl). Only for the FPU's own consumers (multiply-add port, divider, small unit): a store's data
  // (fsv, d_wdata) and mtfsf's frB stay on the operand registers. Forwarded only while VE = ZE = 0 (fok).
  logic [1:0][2:0] nx_byp, hd_byp;
  wire  [1:0]      nx_bok = {2{FBYP && fok}} & {q1_pd.ffma || q1_pd.fdiv || q1_pd.fmsc, q_pd.ffma || q_pd.fdiv || q_pd.fmsc};
  // FP early forward (FEF): an operand whose write lands three cycles ahead (fr_at[3]) from a single-unit op
  // issued with OE = UE = 0 (fr_sf) is ready for a head of the fast kind (fadds ... fnmsubs) that would enter EX
  // next cycle; it issues in its first EX cycle and the single unit takes the operand from its R5 (ex_fbe)
  logic [FL-1:0]   fr_sf;                              // [k]: the port's write k cycles from now is the single unit's
  logic [1:0][2:0] nx_bye, hd_bye;
  wire  [1:0]      nx_boe = {2{FEF && FBYP && SQ5 && FAST && fok}} & {q1_pd.frs, q_pd.frs};
  logic [1:0]      nx_wfr, nx_haz;
  // FP load forward (FLF). An operand whose FPR the load write slot will hold next cycle is ready for a head that
  // would leave ID then: the slot keeps it (fl_v, not written this cycle) or WB's FP load enters it as WB is left
  // (nx_lsw, the part from registers; WB's answer, dvk, comes last). The capture then takes fl_val (registered:
  // lfs_dbl, fl_dat or the two words). The slot's FPR is its producer's: an FP load leaves ID only once an older
  // write of its frD has landed (WAW), so nothing older in the slot writes that FPR, and nothing younger than
  // the slot's load can be past ID while the head is behind it, but EX's uop (checked) and, for entry 1, today's
  // head (checked)
  logic [1:0][2:0] nx_lsk, nx_lsw, hd_lsl;
  logic [1:0]      nx_hzx, nx_hzy;                     // the hazard with WB's slot entry taken / not taken
  wire             wb_flv = FLF && wb_valid && wb_fl && !(wb_iss && !wb_got && wb_sp1) && (!fl_v || fl_go);
  (* keep = 1 *) wire dvk = !(wb_valid && wb_iss && !wb_got) || d_valid;   // WB's answer is here (late)
  logic            fl_svq;                             // the slot's two words are a single value (registered)
  wire             sv_fl  = fl_sl || fl_svq;            // the slot's value is single
  // FLF = 2: nx_lwb, MEM's FP load (its writing uop) writes the operand's FPR, for a head of the FPU's own kind
  // (the multiply-add port, the divider, the small unit; not a store's data, not mtfsf's frB) that would leave
  // ID next cycle: the head captures WB's word then (wbw: lfs's by bit replication, PEM D.6; lfd's two words).
  // Checked as it is captured (vok): WB holds that load, its word is here, and it is not an lfs denormal (a
  // shift, u_lfs's). Otherwise EX waits (ex_flr, a register) and the operand register is reloaded from the slot
  // in a cycle the slot holds that FPR (fl_rl), as ID would have captured it; EX runs the cycle after. The
  // head's single-value bit is MEM's load's kind (hd_lws: lfs single, lfd taken as not, ex_fbu)
  logic [1:0][2:0] nx_lwb, hd_lwq;
  logic            hd_lws;
  wire  [1:0]      nx_lok = {2{FLF >= 2 && m.valid && m.fld && !m.fhi}} &
                            {q1_pd.ffma || q1_pd.fdiv || q1_pd.fmsc, q_pd.ffma || q_pd.fdiv || q_pd.fmsc};
  logic            hd_fz;
  logic            hd_sel, hd_val;
  wire             id_fpw = id_valid && q_pd.fpw;
  wire  [1:0]      nx_fua = {q1_pd.fua, q_pd.fua}, nx_fub = {q1_pd.fub, q_pd.fub};
  wire  [1:0]      nx_fuc = {q1_pd.fuc, q_pd.fuc}, nx_fpw = {q1_pd.fpw, q_pd.fpw};
  logic [1:0][2:0][4:0] nx_ix;                         // [h][A, B, C]
  logic [1:0][4:0]      nx_d;
  assign nx_ix = {{q1_pd.fci, q1_hi[15:11], q1_hi[20:16]}, {q_pd.fci, q_hi[15:11], q_hi[20:16]}};
  assign nx_d  = {q1_hi[25:21], q_hi[25:21]};
  always_comb
    for (int h = 0; h < 2; h++) begin
      for (int p = 0; p < 3; p++) begin
        nx_hit[h][p] = f_hit(nx_ix[h][p], fr_at[1] && fok, fr_ix[1], m_mwb, m.rd);
        nx_byp[h][p] = nx_bok[h] && fr_at[2] && fr_ix[2] == nx_ix[h][p];
        nx_bye[h][p] = nx_boe[h] && fr_at[3] && fr_sf[3] && fr_ix[3] == nx_ix[h][p];
        // (FWW: with a writer of the FPR in EX, any port write to it in the schedule is older)
        nx_rdy[h][p] = (((nx_hit[h][p] || nx_byp[h][p] || nx_bye[h][p]) && !(FWW && ex_fh && ex_frd == nx_ix[h][p])) ||
                        !f_pn(pend, nx_ix[h][p], fo_clr, fo_tag, fw_wv, fw_wr, ex_fh, ex_frd)) &&
                       !(h == 1 && id_fpw && q_hi[25:21] == nx_ix[h][p]);
        nx_lsk[h][p] = FLF && fl_v && !fl_go && fl_frd == nx_ix[h][p] && !(ex_fh && ex_frd == nx_ix[h][p]) &&
                       !(h == 1 && id_fpw && q_hi[25:21] == nx_ix[h][p]);
        nx_lsw[h][p] = wb_flv && wb_frd == nx_ix[h][p] && !(ex_fh && ex_frd == nx_ix[h][p]) &&
                       !(h == 1 && id_fpw && q_hi[25:21] == nx_ix[h][p]);
        nx_lwb[h][p] = nx_lok[h] && m.rd == nx_ix[h][p] && !(ex_fh && ex_frd == nx_ix[h][p]) &&
                       !(h == 1 && id_fpw && q_hi[25:21] == nx_ix[h][p]);
      end
      nx_wfr[h] = (!f_pn(pend, nx_d[h], fo_clr, fo_tag, fw_wv, fw_wr, ex_fh, ex_frd) ||
                   (((fr_at[1] && fr_ix[1] == nx_d[h]) || (FWW && fr_at[2] && fr_ix[2] == nx_d[h]) ||
                     (FWW && fr_at[3] && fr_ix[3] == nx_d[h])) && !(FWW && ex_fh && ex_frd == nx_d[h])) ||
                   (m_mwb && m.rd == nx_d[h])) &&
                  !(h == 1 && id_fpw && q_hi[25:21] == nx_d[h]);
      nx_hzx[h] = (nx_fua[h] && !(nx_rdy[h][0] || nx_lsk[h][0] || nx_lsw[h][0] || nx_lwb[h][0])) ||
                  (nx_fub[h] && !(nx_rdy[h][1] || nx_lsk[h][1] || nx_lsw[h][1] || nx_lwb[h][1])) ||
                  (nx_fuc[h] && !(nx_rdy[h][2] || nx_lsk[h][2] || nx_lsw[h][2] || nx_lwb[h][2])) || (nx_fpw[h] && !nx_wfr[h]);
      nx_hzy[h] = (nx_fua[h] && !(nx_rdy[h][0] || nx_lsk[h][0] || nx_lwb[h][0])) ||
                  (nx_fub[h] && !(nx_rdy[h][1] || nx_lsk[h][1] || nx_lwb[h][1])) ||
                  (nx_fuc[h] && !(nx_rdy[h][2] || nx_lsk[h][2] || nx_lwb[h][2])) || (nx_fpw[h] && !nx_wfr[h]);
      // (nx_hzx = nx_hzy without FLF; WB's answer last)
      nx_haz[h] = nx_hzx[h] || (nx_hzy[h] && !dvk);
      for (int p = 0; p < 3; p++) hd_lsl[h][p] = nx_lsk[h][p] || nx_lsw[h][p];
    end
  logic [1:0][2:0] hd_lsq;                             // hd_lsl, registered as hd_hit is
  // (ida) id_pop: u_hdp, above
  always_ff @(posedge clk) begin
    hd_hit <= nx_hit;
    hd_lsq <= hd_lsl;
    hd_lwq <= nx_lwb;
    hd_lws <= m.fsl;
    hd_byp <= nx_byp;
    hd_bye <= nx_bye;
    hd_fz  <= id_pop ? nx_haz[1] : nx_haz[0];         // hd_haz chosen by hd_sel, as registered
    hd_sel <= id_pop;
    hd_val <= !rst && !redir_hard_q && (id_pop ? q_g1 : q_nz);   // (qnz)
  end
  wire  [2:0]  f_hit_id = {3{hd_val}} & (hd_sel ? hd_hit[1] : hd_hit[0]);
  // (fhk2) kept alone: the maps folded f_lsl_id[2] into its readers (hd_val 19 -> 104); keeping f_lwb_id too
  // made synthesis build wbw as 64 cells (wb_fsl 1 -> 65 loads)
  (* keep = 1 *) wire [2:0] f_lsl_id = {3{hd_val}} & (hd_sel ? hd_lsq[1] : hd_lsq[0]);   // FLF: taken from the slot (fl_val)
  wire  [2:0]  f_lwb_id = {3{hd_val}} & (hd_sel ? hd_lwq[1] : hd_lwq[0]);   // FLF = 2: taken from WB's word
  wire  [2:0]  f_byp_id = {3{hd_val}} & (hd_sel ? hd_byp[1] : hd_byp[0]);   // taken from fo_res in EX (ex_fbl)
  wire  [2:0]  f_bye_id = {3{hd_val}} & (hd_sel ? hd_bye[1] : hd_bye[0]);   // taken from the single unit's R5 (ex_fbe)
  // A head with nothing formed for it (straight from fetch) waits a cycle if it names an FPR, unless
  // (FHD) the word, as it arrived, was an FP instruction none of whose four register fields (rD/rS, rA,
  // rB, rC: a superset of the FPRs it reads or writes) names an FPR pending next cycle, counting the
  // head that leaves ID with it (hd_fn = 0). Such a head reads every operand from the file: nothing it
  // names is written in its ID cycle or later, so no forward is needed. From the raw fields, not the
  // predecode (the word is late, R40).
  function automatic logic hd_pn(input logic [4:0] r, input logic [31:0] pd, input logic fv, input logic [4:0] ft,
                                 input logic wv, input logic [4:0] wr, input logic xv, input logic [4:0] xr,
                                 input logic iv, input logic [4:0] ir);
    hd_pn = f_pn(pd, r, fv, ft, wv, wr, xv, xr) || (iv && ir == r);
  endfunction
  wire  [5:0]  hf_op  = i_data[31:26];
  wire         hf_fp  = hf_op == 6'd59 || hf_op == 6'd63 || hf_op[5:3] == 3'b110;     // arithmetic, or 48-55
  wire         hf_pn  = hd_pn(i_data[25:21], pend, fo_clr, fo_tag, fw_wv, fw_wr, ex_fh, ex_frd, id_fpw, q_hi[25:21]) ||
                        hd_pn(i_data[20:16], pend, fo_clr, fo_tag, fw_wv, fw_wr, ex_fh, ex_frd, id_fpw, q_hi[25:21]) ||
                        hd_pn(i_data[15:11], pend, fo_clr, fo_tag, fw_wv, fw_wr, ex_fh, ex_frd, id_fpw, q_hi[25:21]) ||
                        hd_pn(i_data[10:6],  pend, fo_clr, fo_tag, fw_wv, fw_wr, ex_fh, ex_frd, id_fpw, q_hi[25:21]);
  logic        hd_fn;
  always_ff @(posedge clk) hd_fn <= !FHD || !rsp_use || !hf_fp || hf_pn;
  always_comb
    fp_haz = id_valid && id_s0 && (hd_val ? hd_fz : hd_fn && (q_pd.fua || q_pd.fub || q_pd.fuc || q_pd.fpw));
  assign fp_hzn = id_s0 && (hd_val ? hd_fz : hd_fn && (q_pd.fua || q_pd.fub || q_pd.fuc || q_pd.fpw));   // (lut)
`ifdef R104_CHECK
  // (FHD) a fresh head let through: every FPR it reads or writes is free, the file's read is its value
  always_ff @(posedge clk)
    if (!rst && id_valid && id_s0 && !hd_val && !hd_fn && (q_pd.fua || q_pd.fub || q_pd.fuc || q_pd.fpw) &&
        ((q_pd.fua && (pend[id_fa] || (ex_fh && ex_frd == id_fa))) || (q_pd.fub && (pend[id_fb] || (ex_fh && ex_frd == id_fb))) ||
         (q_pd.fuc && (pend[id_fc] || (ex_fh && ex_frd == id_fc))) || (q_pd.fpw && (pend[q_hi[25:21]] || (ex_fh && ex_frd == q_hi[25:21])))))
      $fatal(1, "fresh FP head %08X let through with an FPR pending", q_hi);
`endif
  // the set's gate as one LUT of the MEM kill's two products (keep), and
  // each bit's held part apart (keep), so the kill is two LUTs from pend:
  // through m_kp, fp_go and a shared AND it was four (a round-2 cached full
  // build, m.duwi into pend)
  // (R140: EX's hold last, from its FP copy f_hold, = ex_hold; through ex_adv, MEM's m.rp reached pend five
  // levels deep in a ppc_cpu spike, -1.52 ns at 120 MHz)
  (* keep = 1 *) wire        pg_e   = ex_valid && !m_kp1 && !m_kp2 && !ex_xcm && ex_frw;
  // (hcp) pend_g one fixed cell of {pg_e, fh_r, mis_hold, q_qx}: pg_e && !(fh_r || mis_hold || q_qx) = pg_e &&
  // !f_hold (q_qx's terms are f_hold's others), so f_hold's 71-load net leaves pend's path
  function automatic logic [63:0] pgc_mask(input logic noqx);  // i = {pg_e, pg_e, q_qx, mis_hold, fh_r, fh_r}
    for (int n = 0; n < 64; n++) pgc_mask[n] = n[4] && !(n[0] || n[2] || (n[3] && !noqx));
  endfunction
  localparam logic [63:0] PGC_M = pgc_mask(1'b0);
  wire        pend_g;
  ppc_lut6 #(.M (64'h0000000100000000)) u_pgc (.i ({pg_e, q_qx, mis_hold, fhz_e0, fhr_s, fhz_b}), .o (pend_g));   // (fhz)
  // (pgs) pend_g from a copy per eight of pend's bits: u_pgc drove pend's 32 D LUTs and wsk_q, 2.12 ns into them (h01,
  // four fits: u_pgc -> pend 75 rows, -80.5 ns, worst -1.784). u_pgc keeps wsk_q
  wire [3:0] pend_gs;
  ppc_lut6 #(.M (64'h0000000100000000)) u_pgc0 (.i ({pg_e, q_qx, mis_hold, fhz_e0, fhr_s, fhz_b}), .o (pend_gs[0]));   // (pgs)
  ppc_lut6 #(.M (64'h0000000100000000)) u_pgc1 (.i ({pg_e, q_qx, mis_hold, fhz_e0, fhr_s, fhz_b}), .o (pend_gs[1]));   // (pgs)
  ppc_lut6 #(.M (64'h0000000100000000)) u_pgc2 (.i ({pg_e, q_qx, mis_hold, fhz_e0, fhr_s, fhz_b}), .o (pend_gs[2]));   // (pgs)
  ppc_lut6 #(.M (64'h0000000100000000)) u_pgc3 (.i ({pg_e, q_qx, mis_hold, fhz_e0, fhr_s, fhz_b}), .o (pend_gs[3]));   // (pgs)
`ifdef VERILATOR
  always_ff @(posedge clk) if (pend_gs != {4{pend_g}}) $fatal(1, "pgs: a copy against pend_g");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && pend_g != (pg_e && !f_hold)) $fatal(1, "hcp: pend_g's cell");
`endif
  (* keep = 1 *) logic [31:0] pend_h;
  always_comb
    for (int i = 0; i < 32; i++)
      pend_h[i] = pend[i] && !(fo_clr && fo_tag == 5'(i)) && !(fw_wv && fw_wr == 5'(i)) &&
                  !(mem_adv && m.fpw && (m_rpe || m.algn) && m.rd == 5'(i));
  always_ff @(posedge clk)
    for (int i = 0; i < 32; i++)
      if (rst) pend[i] <= 1'b0;
      else     pend[i] <= pend_h[i] || (pend_gs[i / 8] && ex_froh[i]);   // (pgs)
  always_ff @(posedge clk) begin
    if (rst) wsk_q <= 1'b0;
    else     wsk_q <= FWW && pend_g && fr_at[1] && fr_ix[1] == ex_frd;
    wsk_r <= ex_frd;
  end

`ifdef FLF_PLANT
  wire  [63:0] fl_fwd = fl_val ^ {63'd0, fl_frd == 5'd7};   // planted fault: the slot's forward of f7 wrong in bit 0
`else
  wire  [63:0] fl_fwd = fl_val;
`endif
  // FLF = 2: WB's word as the double it loads (u_lfs's form for every lfs word but a denormal), and the check
  wire  [63:0] wbw    = wb_fsl ? {ldw[31], ldw[30], {3{(ldw[30:23] == 8'd0 || ldw[30:23] == 8'hFF) ? ldw[30] : ~ldw[30]}},
                                  ldw[29:0], 29'd0} : {fhi_q, ldw};
  wire         wbw_ok = wb_valid && wb_fl && (wb_got || d_valid) && !(wb_fsl && ldw[30:23] == 8'd0 && ldw[22:0] != 23'd0);
  wire  [2:0]  vok    = {3{wbw_ok}} & {wb_frd == id_fc, wb_frd == id_fb, wb_frd == id_fa};
  wire  [63:0] fa_cap = f_lwb_id[0] ? wbw : f_lsl_id[0] ? fl_fwd : f_hit_id[0] ? fw_fdt : rf_fa;
  wire  [63:0] fb_cap = f_lwb_id[1] ? wbw : f_lsl_id[1] ? fl_fwd : f_hit_id[1] ? fw_fdt : rf_fb;
  wire  [63:0] fc_cps = f_lsl_id[2] ? fl_fwd : f_hit_id[2] ? fw_fdt : rf_fc;   // (a store's: no WB word, stfs below)
  wire  [63:0] fc_cap = f_lwb_id[2] ? wbw : fc_cps;
  // EX's reload (FLF = 2): ex_flr[p], operand p's WB word was not its load's; ex_ftg[p] its FPR; fl_rl[p] the slot
  // holds it now (EX waits while any ex_flr is set, so fl_rl comes only with EX held)
  logic [2:0]      ex_flr;
  logic [2:0][4:0] ex_ftg;
  wire  [2:0]      fl_rl;
  assign fl_rl[0] = ex_flr[0] && ex_valid && fl_v && fl_frd == ex_ftg[0];
  assign fl_rl[1] = ex_flr[1] && ex_valid && fl_v && fl_frd == ex_ftg[1];
  assign fl_rl[2] = ex_flr[2] && ex_valid && fl_v && fl_frd == ex_ftg[2];
  wire  [2:0]      id_fu3 = {q_pd.fuc, q_pd.fub, q_pd.fua};
  always_ff @(posedge clk) begin
    if (rst)          ex_flr <= 3'b000;
    else if (!f_hold) ex_flr <= {3{FLF >= 2 && id_s0}} & f_lwb_id & id_fu3 & ~vok;   // (a bubble's: never read)
    else              ex_flr <= ex_flr & ~fl_rl;
    if (!f_hold) ex_ftg <= {id_fc, id_fb, id_fa};
  end
`ifdef VERILATOR
  // FLF: an operand taken from the slot is the slot's FPR, and the slot is still there; WB's entry was taken
  always_ff @(posedge clk)
    if (!rst && id_adv && id_s0) begin
      for (int p = 0; p < 3; p++)
        if (f_lsl_id[p] && (p == 0 ? q_pd.fua : p == 1 ? q_pd.fub : q_pd.fuc) &&
            !(fl_v && fl_frd == (p == 0 ? id_fa : p == 1 ? id_fb : id_fc)))
          $fatal(1, "FP load forward %0d of %08X without the slot (fl_v %0d fl_frd %0d)", p, q_hi, fl_v, fl_frd);
      if (fl_v && sv_fl != (fl_sl || fpu_sgl_val({fl_hi, fl_lo}))) $fatal(1, "FP load slot: fl_svq");
    end
  always_ff @(posedge clk)
    if (!rst && wb_flv && dvk && !(wb_adv && wb_fl)) $fatal(1, "FP load forward: WB's load predicted to leave");
`endif
  // The fast route (fpu_fast_route) for these operands, without testing 64
  // bits after the file's read: each FPR carries !fpu_sgl_val of its value
  // (ppc_fpregfile, written below), the forward's values are tested from
  // their registers, and the op's kind is predecoded (frsqrte; a single op
  // reading A with B, C or both, q_pd.fub / fuc)
  // the route the checks expect: fpu_fast_route, or with FAST = 0 frsqrte's alone
  function automatic logic rt_ref(input fma_op_t op, input logic sg, input logic [63:0] a, b, c);
    return FAST ? fpu_fast_route(op, sg, a, b, c) : (op == FMA_RSQRTE);
  endfunction
  wire         sv_fo  = fpu_sgl_val(fo_res);
  // (svf) WB's single-value bit loaded with wb_fdat_q (wb_fsv_q, below): fpu_sgl_val's three levels after
  // wb_fdat_q were in front of sv_fw, sv_a / sv_b and id_frt's two (r5stk4_s5's worst: wb_fdat_q -> sv_wbf~12 ->
  // sv_wbf~14 -> sv_fw~1 -> sv_fw~2 -> id_frt~0 -> id_frt~1 -> ex_ffw, -0.780 ns). The test moves to the small unit's
  // side of the register (ms_res, three LUTs from its operand registers at map, wb_fdat_q's asdata).
  // (svf2) from the small unit's own bit (u_fmisc sv: its operands' bits registered with its other tests, then the
  // op's case), not fpu_sgl_val of ms_res: svf's map had wb_fsv_q eight LUTs from the unit's registers.
  wire         sv_wbf = wb_fsv_q;
  wire         sv_fw  = fo_valid ? sv_fo : sv_wbf;
`ifdef VERILATOR
  logic svf_ld;                                        // wb_fdat_q loaded once since reset
  always_ff @(posedge clk) if (rst) svf_ld <= 1'b0; else if (!wb_hold) svf_ld <= 1'b1;
  always_ff @(posedge clk)
    if (!rst && ((svf_ld && wb_fsv_q != fpu_sgl_val(wb_fdat_q)) || ms_sv_q != fpu_sgl_val(ms_res_q)))
      $fatal(1, "svf: the single-value bits against wb_fdat_q / ms_res_q");
`endif
  // a bypassed operand's value is not here yet: its single-value bit is the one predicted for the result
  // landing next cycle (fr_sv[1]; 1 only where the result is surely a single value, checked below)
  logic [FL-1:0] fr_sv;
  wire         sv_by  = fr_sv[1];
  wire         sv_be  = fr_sv[2];                      // ... and an early-forwarded one's, landing the cycle after
  wire         sv_a   = f_hit_id[0] ? sv_fw : f_byp_id[0] ? sv_by : f_bye_id[0] ? sv_be : f_lwb_id[0] ? hd_lws : f_lsl_id[0] ? sv_fl : !rf_na;
  wire         sv_b   = f_hit_id[1] ? sv_fw : f_byp_id[1] ? sv_by : f_bye_id[1] ? sv_be : f_lwb_id[1] ? hd_lws : f_lsl_id[1] ? sv_fl : !rf_nb;
  wire         sv_c   = f_hit_id[2] ? sv_fw : f_byp_id[2] ? sv_by : f_bye_id[2] ? sv_be : f_lwb_id[2] ? hd_lws : f_lsl_id[2] ? sv_fl : !rf_nc;
  wire         id_frt = q_pd.frq || (FAST && q_pd.frs && sv_a && (!q_pd.fub || sv_b) && (!q_pd.fuc || sv_c));
  // CVL: the conversion port's route (frsp is q_hi[2] = 0: xo 12; fctiw 14, fctiwz 15)
  wire         id_cvr = (CVL != 0) && q_pd.frc && !(!q_hi[2] && (fpscr_q[5] || (ex_valid && ex_fsx)));
  // One register per operand for every FP unit and the store data. Separate
  // copies per unit (the FPU's standalone fits pointed at the operand
  // fanout) measured worse in the core on all three seeds and cost 357
  // registers (fit batches b5 and b7)
  // ex_ffast: the fast port's route for these operand values (D-21)
  // (ex_ffast is 0 for an op that is not the multiply-add port's, which
  // fpu_fast_route need not be: it is used only with ex_fma)
  logic [63:0] fa_q, fb_q, fc_q;
  (* preserve *) logic ex_ffast;
  (* preserve *) logic ex_ffw;                         // = ex_ffast, for fp_wait alone (fanout)
  logic        ex_fcvt;                                // CVL: EX's op goes to the conversion port
  (* preserve *) logic ex_fcw;                         // = ex_fcvt, for fp_wait alone
  // FP operand bypass: ex_fbl[p] in a consumer's first EX cycle, when operand p is the FPU result written
  // in this cycle (fo_res). The fast port, the divider's copy and the small unit read fa_x / fb_x / fc_x:
  // fo_res in that cycle, and, while the uop is then held in EX, a copy taken in it (fx_*, ex_fbh). The
  // operand registers keep EX's hold on their enables alone (a hold-chosen data input was an earlier
  // form's ppc_cpu spike worst path, the D-cache's dq_v into fa_q, -1.95 ns); they take fo_res only for
  // the double unit (ex_fbd), whose wait cycle is a sure hold
  logic [2:0]  ex_fbl, ex_fbh;
  // (fcap, FPU121.md part A) the operand registers load every cycle from ID's capture, so EX's hold leaves
  // their enables (k04b's 8 fits: 1,188 rows / -519 ns into fa / fb / fc_q's enables). The held operand is last cycle's
  // fa_x / fb_x / fc_x: dq_a / dq_b (the divider's free-running copies, which already were) and fy_c. ex_fbh (and its
  // copies ex_fbh_d / ex_fbh_c) now means "EX holds the uop it held last cycle", for every operand; fx_a / fx_b are
  // gone. Exact for FLF = 1 and DBY = 1, where no operand register is reloaded while EX holds (fd_l = fl_rl = 0).
  logic [63:0] dq_a, dq_b, fy_c;
  logic        ex_svb;                                 // frB's single-value bit (frsqrte's result prediction)
  logic        ex_fbu;                                 // EX's uop took a bypassed operand (the route checks)
  // ex_fbd: EX's first cycle holds a bypassed multiply-add op routed to the double unit, which reads the
  // operand registers: it waits that cycle (fp_wait), as they take fo_res (a register of its own, so the
  // wait is not formed from ex_fbl and the route in front of EX's hold)
  logic        ex_fbd;
  // FEF: ex_fbe[p] in a consumer's first EX cycle, operand p from the single unit's R5 (its result is written
  // next cycle). Held there, it becomes ex_fbl[p] in the next cycle (the result is in fo_res then). ex_fs[p]: the
  // single unit's select for operand p, as a register of its own (0 fa_q, 1 fx_a, 2 fo_res, 3 R5), so its
  // operand is one 4:1 select. ex_fbed: an early-forwarded op routed to the double unit waits, as ex_fbd
  // does, for its operand registers to take fo_res (two cycles)
  logic [2:0]       ex_fbe;
  logic [2:0][1:0]  ex_fs;
  logic             ex_fbed;
  // the selects again as registers of their own, loaded as ex_fbl / ex_fbh are (dont_merge): ex_fbl_d /
  // ex_fbh_d a 16-bit quarter of an operand each, ex_fbl_c / ex_fbh_c for the operands' classes below. ex_fbl drove
  // 142-162 loads (the 64-bit select and fx_*'s enables) and ex_fbh 31-70, a 1.6-2.3 ns hop in front of every unit
  // (bB100_s2: ex_fbh -> fb_x[61] -> the NaN test -> the double unit's q1.b, -1.57 ns)
  (* dont_merge *) logic [2:0][3:0] ex_fbl_d, ex_fbh_d;
  (* dont_merge *) logic [2:0]      ex_fbl_c, ex_fbh_c;
  logic [63:0] fa_x, fb_x, fc_x;
  always_comb
    for (int q = 0; q < 4; q++) begin
      fa_x[16*q +: 16] = ex_fbl_d[0][q] ? fo_res[16*q +: 16] : ex_fbh_d[0][q] ? dq_a[16*q +: 16] : fa_q[16*q +: 16];
      fb_x[16*q +: 16] = ex_fbl_d[1][q] ? fo_res[16*q +: 16] : ex_fbh_d[1][q] ? dq_b[16*q +: 16] : fb_q[16*q +: 16];
      fc_x[16*q +: 16] = ex_fbl_d[2][q] ? fo_res[16*q +: 16] : ex_fbh_d[2][q] ? fy_c[16*q +: 16] : fc_q[16*q +: 16];
    end
  wire  [2:0]  fd_l = {3{ex_fbd}} & ex_fbl;            // operand registers that take fo_res (double unit)
  always_ff @(posedge clk) begin
    if (rst) begin
      ex_fbl  <= 3'b000;
      ex_fbd  <= 1'b0;
      ex_fbe  <= 3'b000;
      ex_fbed <= 1'b0;
    end else if (f_hold) begin
      ex_fbl  <= ex_fbe;                               // (0 without FEF)
      ex_fbd  <= !DBY && ex_fbed;
      ex_fbe  <= 3'b000;
      ex_fbed <= 1'b0;
    end else begin
      ex_fbl  <= f_byp_id;
      ex_fbd  <= !DBY && f_byp_id != 3'b000 && q_pd.ffma && !id_frt && !id_cvr;   // (the conversion port reads fb_x)
      ex_fbe  <= f_bye_id;
      ex_fbed <= f_bye_id != 3'b000 && !id_frt;
    end
    for (int k = 0; k < 3; k++)
      if (rst)         ex_fs[k] <= 2'd0;
      else if (f_hold) ex_fs[k] <= (ex_fs[k] == 2'd3) ? 2'd2 : 2'd1;   // (fcap) held: R5 -> fo_res, else the held copy
      else             ex_fs[k] <= f_bye_id[k] ? 2'd3 : f_byp_id[k] ? 2'd2 : 2'd0;
    if (rst || !f_hold) ex_fbh <= 3'b000;
    else                ex_fbh <= 3'b111;    // (fcap) EX held last cycle
    fy_c <= fc_x;                                    // (fcap) frC's held copy (frA / frB: dq_a / dq_b)
  end
  // the copies: the same next values as ex_fbl's and ex_fbh's, on a kept copy of f_hold of their own (f_hold kept
  // too; s2_s1: fpscr_q -> xcm_ni -> mis_hold -> f_hold (84 loads) 1.73 -> ex_fbl_d, -1.506 ns at 100 MHz)
  // (fhd4) the copies' next values as fixed cells with fh_b's own copy (fh_bc, a fixed cell of fh_b's last LUT:
  // d_valid, m_vdw, ex_lsw, lsf_wo, d_eok) entering the last LUT, and the rest of the hold in one fixed cell (fh_y: fh_r,
  // mis_hold, ser_wait_q, md_wait, fh_a, which f_hold_s took before): fh_b was two LUTs from the copies (r7stk13_s1's
  // worst: wb_valid -> m_vdw -> fh_b -> f_hold_s (2.55 ns) -> ex_fbl_d~0 -> ex_fbl_d, -0.538; s3: wb_valid -> lsf_wo ->
  // fh_b -> f_hold_s -> ex_fbh_c~0, -0.204), now one. fh_r, mis_hold and fh_a keep their loads (f_hold_s's one goes to
  // fh_y) and fh_b loses one: fhd2 / fhd3 put the cells on fh_r's own net (11 -> 16 loads, stk14_s6's worst).
  function automatic logic [63:0] fhb_mask();              // i = {0, d_eok, lsf_wo, ex_lsw, m_vdw, d_valid}
    for (int n = 0; n < 64; n++) fhb_mask[n] = (n[1] && !n[0]) || (LU2 && n[2] && !(n[3] && n[0] && n[4]));
  endfunction
  function automatic logic [63:0] fhy_mask();              // i = {0, fh_a, md_wait, ser_wait_q, mis_hold, fh_r}
    for (int n = 0; n < 64; n++) fhy_mask[n] = n[0] || n[1] || n[2] || n[3] || n[4];
  endfunction
  function automatic logic [63:0] fhe_mask(input bit h);   // i = {0, rst, b, a, fh_y, fh_bc}
    for (int n = 0; n < 64; n++)
      fhe_mask[n] = !n[4] && (h ? ((n[0] || n[1]) && (n[2] || n[3]))              // a = ex_fbh, b = ex_fbl
                                : ((n[0] || n[1]) ? n[2] : n[3]));               // a = ex_fbe, b = f_byp_id
  endfunction
  localparam logic [63:0] FHB_M = fhb_mask(), FHY_M = fhy_mask(), FHE_L = fhe_mask(1'b0), FHE_H = fhe_mask(1'b1);
  function automatic logic [63:0] fhg_mask();              // (fcap) i = {0, rst, 0, 0, fh_y, fh_bc}: !rst && the hold
    for (int n = 0; n < 64; n++) fhg_mask[n] = !n[4] && (n[0] || n[1]);
  endfunction
  localparam logic [63:0] FHE_G = fhg_mask();
  wire fh_bc, fh_y;
  ppc_lut6 #(.M (FHB_M)) u_fhb (.i ({1'b0, d_eok, lsf_wo, ex_lsw, m_vdw, d_valid}), .o (fh_bc));
  ppc_lut6 #(.M (64'hFFFFFFFFFFFFFFFE)) u_fhy (.i ({fhz_e, fhr_s, fhz_b, md_wait, fh_a, mis_hold}), .o (fh_y));   // (fhz, xsp)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && fhz_y != (md_wait || fh_b)) $fatal(1, "xsp: u_fzy");
`endif
  logic [2:0] fhe_l, fhe_h;
  genvar fhk;
  generate
  for (fhk = 0; fhk < 3; fhk = fhk + 1) begin : g_fhe
    ppc_lut6 #(.M (FHE_L)) u_el (.i ({1'b0, rst, f_byp_id[fhk], ex_fbe[fhk], fh_y, fh_bc}), .o (fhe_l[fhk]));
    ppc_lut6 #(.M (FHE_G)) u_eh (.i ({1'b0, rst, 2'b00, fh_y, fh_bc}), .o (fhe_h[fhk]));   // (fcap)
  end
  endgenerate
`ifdef VERILATOR
  wire f_hold_s = fh_r || mis_hold || ser_wait_q || md_wait || fh_a || fh_b;
  always_ff @(posedge clk)
    if (fh_bc != fh_b || fh_y != (fh_r || mis_hold || ser_wait_q || md_wait || fh_a)) $fatal(1, "fhd4: fh_bc / fh_y");
  always_ff @(posedge clk)
    for (int k = 0; k < 3; k++)
      if (fhe_l[k] != (!rst && (f_hold_s ? ex_fbe[k] : f_byp_id[k])) || fhe_h[k] != (!rst && f_hold_s))
        $fatal(1, "fhd4: the copies' cells");
`endif
  always_ff @(posedge clk)
    for (int k = 0; k < 3; k++) begin
      ex_fbl_c[k] <= fhe_l[k];
      ex_fbl_d[k] <= {4{fhe_l[k]}};
      ex_fbh_c[k] <= fhe_h[k];
      ex_fbh_d[k] <= {4{fhe_h[k]}};
    end
  // (CLI) the operands' classes (fcls_of) and frB's exponent ranges (fxr_of) for the units, made on each
  // source and chosen as the operand is: fo_res's once for all three operands, the bypass copies' registered with
  // them, the operand registers' from the registers. The units read these in place of testing fa_x ... fc_x
  // (synthesis had merged those tests across the units: one 53-load NaN test of fb_x after its select, in front of
  // the double unit's b0_sc / b0_n0, the compare's cr_c and the estimate pipe's ra_q)
  fcls_t       cl_fo, cx_a, cx_b, cx_c, cl_a, cl_b, cl_c;
  // (cn2) frA's and frC's coarse counts for the double unit, for the bypass copy and the register only (the
  // unit makes the result's own and chooses by ex_fbl)
  logic [1:0]  cnx_a, cnx_c;
  logic [1:0]  fo_cnr;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && fo_cnr != fcn_of(fo_rsx)) $fatal(1, "cn4: the unit's count of its result");
`endif
  // (nnd3) frA's register count as fixed cells (the unit's cn3 cells on fa_q): with nnd's NaN tests out of
  // synthesis's share, the map rebuilt fa_q's zero tests for the count one level deeper (p8c_nnd: fa_q -> Equal474 x4 ->
  // na -> q1_ahi / q1_alo 6 -> 7, 53 endpoints; r8nnd_s1: 44 failing at -0.545)
  wire  [1:0]  cn_fa;
  // (fcr) frA's and frC's coarse counts registered with the operand registers: each is loaded on the
  // operand's own enable with the count of the word fa_q / fc_q take (fo_cnr for the unit's result, else the count of the
  // load slot's word or of the capture), so the counts the double unit reads start at registers. Before, the unit's frC
  // count was fcn_of(fc_q) after the register, then the core's select, then fsc's selects (c2_s7 at 100 MHz: fc_q ->
  // Equal459 x2 -> cn_c -> g_sl[2] -> the bit cell -> q1_chi, -1.310 ns, the seed's worst), and frA's the g_cfa cells.
  // Power-up 3, fcn_of(0), as the registers' own power-up value 0 gives; checked every cycle against fcn_of(f*_q).
  localparam bit FCQ = 1'b1;                    // (fcr; FCR is kit 1c's parameter)
  logic [1:0]  cn_faq = 2'b11, cn_fcq = 2'b11;
  generate if (!FCQ) begin : g_cfa
    localparam logic [63:0] C_OR = 64'hFFFF_FFFF_FFFF_FFFE, C_H1 = 64'h1111_1111_1111_1111, C_H0 = 64'h4545_4545_4545_4545;
    wire [62:0] xq = fa_q[62:0];
    wire [4:0] ga; wire [2:0] gb, gc; wire za, zb, zc;
    ppc_lut6 #(.M (C_OR)) u_a0 (.i (xq[62:57]), .o (ga[0]));
    ppc_lut6 #(.M (C_OR)) u_a1 (.i (xq[56:51]), .o (ga[1]));
    ppc_lut6 #(.M (C_OR)) u_a2 (.i (xq[50:45]), .o (ga[2]));
    ppc_lut6 #(.M (C_OR)) u_a3 (.i (xq[44:39]), .o (ga[3]));
    ppc_lut6 #(.M (C_OR)) u_a4 (.i ({xq[38], xq[38], xq[38], xq[37], xq[37], xq[37]}), .o (ga[4]));
    ppc_lut6 #(.M (C_OR)) u_za (.i ({ga[4], ga}), .o (za));
    ppc_lut6 #(.M (C_OR)) u_b0 (.i (xq[36:31]), .o (gb[0]));
    ppc_lut6 #(.M (C_OR)) u_b1 (.i (xq[30:25]), .o (gb[1]));
    ppc_lut6 #(.M (C_OR)) u_b2 (.i ({xq[24], xq[24], xq[24:21]}), .o (gb[2]));
    ppc_lut6 #(.M (C_OR)) u_zb (.i ({gb, gb}), .o (zb));
    ppc_lut6 #(.M (C_OR)) u_c0 (.i (xq[20:15]), .o (gc[0]));
    ppc_lut6 #(.M (C_OR)) u_c1 (.i (xq[14:9]), .o (gc[1]));
    ppc_lut6 #(.M (C_OR)) u_c2 (.i ({xq[8], xq[8], xq[8:5]}), .o (gc[2]));
    ppc_lut6 #(.M (C_OR)) u_zc (.i ({gc, gc}), .o (zc));
    ppc_lut6 #(.M (C_H1)) u_n1 (.i ({zb, za, zb, za, zb, za}), .o (cn_fa[1]));
    ppc_lut6 #(.M (C_H0)) u_n0 (.i ({zc, zb, za, zc, zb, za}), .o (cn_fa[0]));
  end else begin : g_cfr
    assign cn_fa = cn_faq;
  end endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && cn_fa != fcn_of(fa_q)) $fatal(1, "nnd3: frA's count cells");
`endif
  wire  [1:0]  cn_a = ex_fbh_c[0] ? cnx_a : cn_fa;
  wire  [1:0]  cn_c = ex_fbh_c[2] ? cnx_c : (FCQ ? cn_fcq : fcn_of(fc_q));

  fxr_t        xr_fo, xx_b, xr_b;
  // (clp4) the NaN, SNaN and zero tests of the result and of the three operand registers as fixed cells (ppc_cls4:
  // the fraction's nine zero groups, the exponent's zero / all-ones halves, then two levels), and the operand selects of
  // those three bits as fixed cells too (ppc_lut6 of ex_fbl_c, ex_fbh_c, the result's, the bypass copy's, the
  // register's); e0, e1 and f0 stay as synthesis builds them, for the double unit's own uses. The zero is a test of
  // its own (fcls_t.z, from the exponent's zero halves and the fraction's high groups (zh) and its low groups (zl)): clp3
  // made f0 a fixed cell and the small unit's zero (e0 && f0) a LUT after it (stk7_s3's worst, -1.174 ns). Targets on
  // cmb2: rsx_q -> Equal482 x3 -> cl_a.f0 -> t0.a_zero -> l -> cr_c -> m.cmpv / cm_fl.fprf (s1, -0.705: 8 LUTs, here 6)
  // and fb_q -> LessThan21 -> cl_b.e1 x2 -> cl_b.nan x2 -> cr_c -> m.cmpv (s2, -0.800: 7, here 6).
  fcls_t       cl_fs;                                  // synthesis's tests of fo_rsx (e0, e1, f0)
  logic        nan_fo, snan_fo, zh_fo, zl_fo, z_fo;
  logic [2:0]  nan_q, snan_q, z_q;                    // the operand registers' (z_q[2] unused)
  logic [2:0]  nan_s, snan_s, z_s;                    // the selects' cells
  ppc_cls4 u_clo (.x (fo_rsx), .nan (nan_fo), .snan (snan_fo), .zh (zh_fo), .zl (zl_fo), .z (z_fo));
  ppc_cls4 u_cla (.x (fa_q), .nan (nan_q[0]), .snan (snan_q[0]), .zh (), .zl (), .z (z_q[0]));
  ppc_cls4 u_clb (.x (fb_q), .nan (nan_q[1]), .snan (snan_q[1]), .zh (), .zl (), .z (z_q[1]));
  // (nnd) frC's NaN test as fixed cells too (its snan / z stay synthesis's, unread here)
  fcls_t cl_cqx;
  assign cl_cqx = fcls_of(fc_q);
  ppc_cls4 u_clc (.x (fc_q), .nan (nan_q[2]), .snan (), .zh (), .zl (), .z ());
  assign {snan_q[2], z_q[2]} = {cl_cqx.snan, cl_cqx.z};
  // the select f ? r : h ? c : q, i = {q, q, c, r, h, f}; the zero's f ? (zh && zl) : h ? c : q, i = {q, c, zl, zh, h, f}
  function automatic logic [63:0] cls_sm(input bit zz);
    for (int n = 0; n < 64; n++)
      cls_sm[n] = zz ? (n[0] ? (n[2] && n[3]) : n[1] ? n[4] : n[5]) : (n[0] ? n[2] : n[1] ? n[3] : n[4]);
  endfunction
  localparam logic [63:0] CLS_S = cls_sm(1'b0), CLS_Z = cls_sm(1'b1);
  assign cl_fs = fcls_of(fo_rsx);
  // (clp5) cl_fo, cl_a ... cl_c as before, all of fcls_of to synthesis (clp4 took nan / snan out of synthesis's
  // tests for every reader, and the map rebuilt what it had left of them as chains: fb_q -> cl_b.f0 x6 -> the double
  // unit's b_zero, 6 -> 7; fa_q -> Equal474 x4 -> its count na -> q1_ahi, 5 -> 7); the fixed tests feed the small unit
  // alone (cl_am / cl_bm), which is where the targets end
  // (fcl) the result's e1, nan and snan from the unit's register beside it (fo_ncl). The small unit's results
  // (fmr, fneg, fabs, fnabs pass an SNaN through unquieted) and FP loads are written in WB, never on this port (fw_dat /
  // fw_fdt above), so they reach an operand through the capture and the operand registers' tests, not here. A port
  // result is an SNaN's encoding only where the double unit's OE / UE scaling of a single wraps its exponent to 7FF.
  // The selects below take nan_r / snan_r in place of u_clo's nan / snan; e0, f0 and the zero stay the tests of fo_rsx.
  // cl_fo is read only where ex_fbl_c selects it (checked below)
  wire         nan_r = fo_ncl[1], snan_r = fo_ncl[0];
  always_comb begin
    cl_fo      = cl_fs;                                // (fo_rsx = fo_res: its copy, which the single unit shares)
    cl_fo.z    = z_fo;                                 // (the bypass copies' zero from the fixed test: only u_cza / u_czb read it)
    cl_fo.e1   = fo_ncl[2];
    cl_fo.nan  = nan_r;
    cl_fo.snan = snan_r;
  end
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ex_fbl_c != 3'b000 && (!fo_valid || {cl_fo.e1, cl_fo.nan, cl_fo.snan} != {cl_fs.e1, cl_fs.nan, cl_fs.snan}))
      $fatal(1, "fcl: the forwarded result's {e1, nan, snan} %b against fo_rsx %016X's (valid %0d, selects %b)",
             {cl_fo.e1, cl_fo.nan, cl_fo.snan}, fo_rsx, fo_valid, ex_fbl_c);
`endif
  assign xr_fo = fxr_of(fo_rsx);
  // (fcap) cx_a / cx_b / cx_c, xx_b and cnx_a / cnx_c load every cycle from the selected value (below, after xr_b).
  // (cn4) the result's count from the unit's cells (fo_cnr = fcn_of(fo_rsx)): made here, the map merged it
  // with the class tests of the same register (cl_fo), one level more on cl_fo's paths (stC's map: cl_fo.nan 4 -> 5;
  // stC_s2: rsx_q -> Equal484 x4 -> cl_fo.nan -> cl_c.nan -> b0_sc -> b0_n0, 30 endpoints)
  fcls_t cl_as, cl_bs, cl_cs;                         // (clp4) as before, for e0, e1, f0 (and cl_c's z, unread)
  assign cl_as = ex_fbl_c[0] ? cl_fo : ex_fbh_c[0] ? cx_a : fcls_of(fa_q);
  assign cl_bs = ex_fbl_c[1] ? cl_fo : ex_fbh_c[1] ? cx_b : fcls_of(fb_q);
  assign cl_cs = ex_fbl_c[2] ? cl_fo : ex_fbh_c[2] ? cx_c : fcls_of(fc_q);
  ppc_lut6 #(.M (CLS_S)) u_csa (.i ({nan_q[0],  nan_q[0],  cx_a.nan,  nan_r,   ex_fbh_c[0], ex_fbl_c[0]}), .o (nan_s[0]));
  ppc_lut6 #(.M (CLS_S)) u_csb (.i ({nan_q[1],  nan_q[1],  cx_b.nan,  nan_r,   ex_fbh_c[1], ex_fbl_c[1]}), .o (nan_s[1]));
  // (nnd) frC's NaN select as a fixed cell (clp5 made none)
  ppc_lut6 #(.M (CLS_S)) u_csc (.i ({nan_q[2],  nan_q[2],  cx_c.nan,  nan_r,   ex_fbh_c[2], ex_fbl_c[2]}), .o (nan_s[2]));
  // (nnd2) the units' frA / frB NaN selects as cells of their own beside the small unit's (u_csa / u_csb, clp5's):
  // nnd put the double unit, the estimate pipe and the conversion port on u_csb (1 -> 10 loads), which is on the small
  // unit's compare (r8nnd_s1: rsx_q -> u_clo -> u_csb -> cr_c -> m.cmpv, -0.742 ns, FR's risen head)
  logic [1:0] nan_d;
  ppc_lut6 #(.M (CLS_S)) u_cda (.i ({nan_q[0],  nan_q[0],  cx_a.nan,  nan_r,   ex_fbh_c[0], ex_fbl_c[0]}), .o (nan_d[0]));
  ppc_lut6 #(.M (CLS_S)) u_cdb (.i ({nan_q[1],  nan_q[1],  cx_b.nan,  nan_r,   ex_fbh_c[1], ex_fbl_c[1]}), .o (nan_d[1]));
  ppc_lut6 #(.M (CLS_S)) u_cna (.i ({snan_q[0], snan_q[0], cx_a.snan, snan_r,  ex_fbh_c[0], ex_fbl_c[0]}), .o (snan_s[0]));
  ppc_lut6 #(.M (CLS_S)) u_cnb (.i ({snan_q[1], snan_q[1], cx_b.snan, snan_r,  ex_fbh_c[1], ex_fbl_c[1]}), .o (snan_s[1]));
  assign snan_s[2] = 1'b0;
  ppc_lut6 #(.M (CLS_Z)) u_cza (.i ({z_q[0], cx_a.z, zl_fo, zh_fo, ex_fbh_c[0], ex_fbl_c[0]}), .o (z_s[0]));
  ppc_lut6 #(.M (CLS_Z)) u_czb (.i ({z_q[1], cx_b.z, zl_fo, zh_fo, ex_fbh_c[1], ex_fbl_c[1]}), .o (z_s[1]));
  assign z_s[2] = cl_cs.z;
  // (pnx) the double unit's NaN terms for its special-fraction cells (ppc_fpu_fma PNX): each one cell of the
  // op's operand bit, the operand's bypass selects and its three NaN sources, in place of the select cell (u_cda /
  // u_cdb / u_csc's sources) and then the unit's LUT of has_* (decoded there from ex_u.fop). The op's bits are
  // registers loaded exactly as ex_u is (!rst && !ex_hold, from id_u.fop) with the unit's decode (NCV = CVL != 0):
  // pnx_q = {has_c, !has_b, !has_a}, all 0 for fop = 0 = FMA_ADD (has_a = has_b = 1, has_c = 0),
  // so the all-zero power-up is fop 0's value (checked every cycle from cycle 0, reset or not).
  localparam bit PNX = DBY;                            // (needs the unit's CLI, which is DBY)
  function automatic logic [2:0] pnx_op(input logic [3:0] op);
    logic ha, hb, hc;
    ha = 1'b1; hb = 1'b1; hc = 1'b1;
    case (fma_op_t'(op))
      FMA_ADD, FMA_SUB:    hc = 1'b0;
      FMA_MUL:             hb = 1'b0;
      FMA_RSP:             begin ha = 1'b0; hc = 1'b0; end
      FMA_CTIW, FMA_CTIWZ: if (CVL == 0) begin ha = 1'b0; hc = 1'b0; end
      default:             ;
    endcase
    pnx_op = {hc, ~hb, ~ha};
  endfunction
  logic [2:0] pnx_q = 3'b000;                          // {has_c, !has_b, !has_a} of ex_u.fop
  always_ff @(posedge clk) if (x_en[0]) pnx_q <= pnx_op(id_u.fop);   // (s0) on the FP group's cell (= !rst && !ex_hold)
  // the select f ? r : h ? c : q gated by the op's bit, i = {g, q, c, r, h, f}: g = has (MX 1) or !has (MX 0)
  function automatic logic [63:0] pnx_sm(input bit pos);
    for (int n = 0; n < 64; n++)
      pnx_sm[n] = (n[5] == pos) && (n[0] ? n[2] : n[1] ? n[3] : n[4]);
  endfunction
  wire [2:0] pnx_t;
  ppc_lut6 #(.M (pnx_sm(1'b0))) u_pna (.i ({pnx_q[0], nan_q[0], cx_a.nan, nan_r, ex_fbh_c[0], ex_fbl_c[0]}), .o (pnx_t[0]));
  ppc_lut6 #(.M (pnx_sm(1'b0))) u_pnb (.i ({pnx_q[1], nan_q[1], cx_b.nan, nan_r, ex_fbh_c[1], ex_fbl_c[1]}), .o (pnx_t[1]));
  ppc_lut6 #(.M (pnx_sm(1'b1))) u_pnc (.i ({pnx_q[2], nan_q[2], cx_c.nan, nan_r, ex_fbh_c[2], ex_fbl_c[2]}), .o (pnx_t[2]));
`ifdef VERILATOR
  always_ff @(posedge clk) begin
    if (pnx_q != pnx_op(ex_u.fop))
      $fatal(1, "pnx: pnx_q %b against ex_u.fop %0d's %b", pnx_q, ex_u.fop, pnx_op(ex_u.fop));
    if (!rst && pnx_t != {pnx_q[2] & nan_s[2], ~pnx_q[1] & nan_d[1], ~pnx_q[0] & nan_d[0]})
      $fatal(1, "pnx: the cells %b against the selects", pnx_t);
  end
`endif
  // the bypass registers cx_a / cx_b keep cl_fo's (synthesis's) bits; the fixed selects read them as before
  fcls_t cl_am, cl_bm;                                 // (clp5) the small unit's classes
  always_comb begin
    // (nnd) the units' NaN bits from the fixed tests and selects (clp5's for frA / frB, the small unit's too), the
    // rest of each class synthesis's as before: through synthesis's tests the double unit's NaN priority was eight LUTs
    // from the operand register (cmb3_s1's worst: fa_q -> Equal473 x3 -> Equal485 -> cl_a.nan x2 -> pa_n0 -> g_bnc (51
    // loads) -> q1.b, -1.032 ns; r7stk13_s3: fc_q -> Equal493 x3 -> cl_c.nan x2 -> g_bnc -> q1.b, -0.722). The snan, zero,
    // e0 / e1 / f0 tests stay synthesis's (clp4 took nan, snan and z from every reader and the map re-cut the rest).
    cl_a = cl_as; cl_a.nan = nan_d[0];
    cl_b = cl_bs; cl_b.nan = nan_d[1];
    cl_c = cl_cs; cl_c.nan = nan_s[2];
    cl_am = cl_as; cl_am.nan = nan_s[0]; cl_am.snan = snan_s[0]; cl_am.z = z_s[0];
    cl_bm = cl_bs; cl_bm.nan = nan_s[1]; cl_bm.snan = snan_s[1]; cl_bm.z = z_s[1];
  end
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ({nan_fo, snan_fo, z_fo, zh_fo && zl_fo} != {cl_fs.nan, cl_fs.snan, cl_fs.z, cl_fs.z} ||
                 {nan_q, snan_q, z_q} != {fcls_of(fc_q).nan, fcls_of(fb_q).nan, fcls_of(fa_q).nan,
                                          fcls_of(fc_q).snan, fcls_of(fb_q).snan, fcls_of(fa_q).snan,
                                          fcls_of(fc_q).z, fcls_of(fb_q).z, fcls_of(fa_q).z}))
      $fatal(1, "clp4: the fixed class tests against fcls_of");
  always_ff @(posedge clk)
    if (!rst && {cl_am, cl_bm} != {cl_a, cl_b}) $fatal(1, "clp5: the small unit's classes against the operands'");
`endif
  assign xr_b = ex_fbl_c[1] ? xr_fo : ex_fbh_c[1] ? xx_b : fxr_of(fb_q);
  // (fcap) the copies of the selected operand's class (cl_am / cl_bm: the small unit's, every field from the fixed tests
  // and selects where it has them; cl_c), frB's ranges and the counts the double unit uses (its own count of fo_res where
  // ex_fbl_c, cn_a / cn_c otherwise), every cycle: in a held cycle they are the held operand's, as dq_a / dq_b / fy_c are
  always_ff @(posedge clk) begin
    cx_a  <= cl_am;
    cx_b  <= cl_bm;
    cx_c  <= cl_c;
    xx_b  <= xr_b;
    cnx_a <= ex_fbl_c[0] ? fo_cnr : cn_a;
    cnx_c <= ex_fbl_c[2] ? fo_cnr : cn_c;
  end
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst) begin
      for (int k = 0; k < 3; k++)
        if ({ex_fbl_c[k], ex_fbh_c[k], ex_fbl_d[k], ex_fbh_d[k]} != {ex_fbl[k], ex_fbh[k], {4{ex_fbl[k]}}, {4{ex_fbh[k]}}})
          $fatal(1, "operand %0d's select copies", k);
      if (fa_x != (ex_fbl[0] ? fo_res : ex_fbh[0] ? dq_a : fa_q) || fb_x != (ex_fbl[1] ? fo_res : ex_fbh[1] ? dq_b : fb_q) ||
          fc_x != (ex_fbl[2] ? fo_res : ex_fbh[2] ? fy_c : fc_q))
        $fatal(1, "fa_x ... fc_x by quarters");
      if ({cl_a, cl_b, cl_c, xr_b} != {fcls_of(fa_x), fcls_of(fb_x), fcls_of(fc_x), fxr_of(fb_x)})
        $fatal(1, "an operand's class against its tests (%02X %02X %02X %X)", cl_a, cl_b, cl_c, xr_b);
    end
`endif
  // (R140) each operand register's enable as two copies, one a half (keep): one enable LUT drove 64 to 75
  // enables with a 2.7 ns route (ppc_cpu spike: op_y -> mis_hold -> f_hold -> fa_q's enable)
  // (fen) each enable one cell of f_hold's own terms, not a LUT after u_fzh: u_fzp = fhz_e | fhr_s (both level 1)
  // takes the place of two of u_fzh's six pins, and the operand's reload / bypass term frl = fd_l | fl_rl the freed one,
  // so f_en = !(fzp | fhz_b | fhz_y | fh_a | mis_hold) | frl = !f_hold | fd_l | fl_rl, one level less on every hold path
  // (rq33_120 s5: ex_md -> md_wait -> u_fzy -> u_fzh -> f_en[4] -> fc_q's enable, -1.18 ns at 120 MHz; fa / fb / fc_q's
  // enables 585 rows, -350 ns on 4 fits). u_fzh keeps its other loads.
  // (fzx) u_fzp (fhz_e | fhr_s) was a cell between u_fze and u_fen, so ser_wait_q and fp_wait were three cells from
  // the enables, a level more than in every other hold copy (k01_s7: dec_pend -> irq_req -> ser_wait_q -> u_fze -> u_fzp ->
  // u_fen -> fa / fb / fc_q's enables, L5, 172 rows under -1.0 ns). Now fzx = OR(qh_1..4, fp_wait, fhz_b) and fzy2 =
  // ser_wait_q | fhr_s take u_fen's two pins fhz_b and fhz_p: the same OR of f_hold's terms, regrouped.
  // One copy of each per operand (fa / fb / fc: u_fen 2k and 2k + 1), so the hop from the core's hold terms to the FP
  // operand registers is taken once per operand group, next to its two u_fen (the k01 desk: f_en's 192
  // enables -423 ns on h01 / k01). Distinct fixed cells (identical cells stay apart, as u_qe0-3).
  // (fcap) the enables are gone but fb_q's low word's: fa_q, fb_q[63:32], fc_q and cn_faq / cn_fcq load every
  // cycle (u_fen x 5, u_fzx x 2, u_fzy2 x 2 removed). fb_q[31:0] keeps today's enable (u_fen 2 with its u_fzx / u_fzy2
  // copy): mtfsf's frB word (u_fpscr_x's frb_lo) reads it in held cycles, and a held-copy select in front of it was one
  // level more into fs_cr1_q (k04b map L5 -> L6, a family already at -1.9 ns from ex_u.bo). The units read fb_q[31:0]
  // only in EX's first cycle, as the rest. Exact only where no operand register is reloaded while EX holds: FLF = 1
  // and DBY = 1.
`ifdef VERILATOR
  initial if (FLF >= 2 || !DBY) $fatal(1, "fcap: needs FLF = 1 and DBY = 1");
`endif
  function automatic logic [63:0] fen_m();            // i = {frl, mis_hold, fh_a, fhz_y, fzx, fzy2}: frl, or none of the five
    for (int n = 0; n < 64; n++) fen_m[n] = n[5] || (n[4:0] == 5'd0);
  endfunction
  localparam logic [63:0] FEN_M = fen_m();
  wire fzx_b, fzy2_b, fen_bl;
  ppc_lut6 #(.M (64'hFFFFFFFFFFFFFFFE)) u_fzx  (.i ({qh_1, qh_2, qh_3, qh_4, fp_wait, fhz_b}), .o (fzx_b));
  ppc_lut6 #(.M (64'hEEEE_EEEE_EEEE_EEEE)) u_fzy2 (.i ({4'd0, ser_wait_q, fhr_s}), .o (fzy2_b));
  ppc_lut6 #(.M (FEN_M)) u_fen (.i ({fd_l[1] || fl_rl[1], mis_hold, fh_a, fhz_y, fzx_b, fzy2_b}), .o (fen_bl));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && fen_bl != (!f_hold || fd_l[1] || fl_rl[1])) $fatal(1, "fcap: fb_q[31:0]'s enable");
`endif
  // (FLF = 2: fl_rl and fd_l never together: a reloading uop's operand is not a bypass of the same operand)
  wire  [63:0] fa_in = fd_l[0] ? fo_res : fl_rl[0] ? fl_val : fa_cap;
  wire  [63:0] fb_in = fd_l[1] ? fo_res : fl_rl[1] ? fl_val : fb_cap;
  wire  [63:0] fc_in = fd_l[2] ? fo_res : fl_rl[2] ? fl_val : fc_cap;
  always_ff @(posedge clk) begin
    fa_q <= fa_in;                                   // (fcap) every cycle
    if (fen_bl) fb_q[31:0] <= fb_in[31:0];           // (fcap) today's enable (mtfsf's frB word)
    fb_q[63:32] <= fb_in[63:32];
    fc_q <= fc_in;
  end
  // (fcr) the counts with their registers (declared at cn_faq)
  // (fcr2) each source's count formed beside it and chosen by the operand's own selects last, as fa_in /
  // fc_in choose the words: counting after the capture mux put the selects (from ID's decode) three LUTs ahead of the
  // register (fcr, c3_s3 at 100 MHz: queue entry 0 -> ... -> the capture select -> fcn_of -> cn_fcq, 8 levels, -0.371 ns),
  // and the lfs word's conversion in front of its count (c3_s8: u_lfs lw -> lfs_dbl -> fl_val -> cn_faq, -0.564 at slow
  // -40). An lfs value's count is 3 for +-0 and 0 otherwise (its exponent is never 0: a single denormal is a normal
  // double), so it is u_lfs's lfs_z twice.
  // (fdz) the kept lfs value's count from a bit registered with it (fl_dz: lfs_z as fl_dat takes lfs_dbl, so
  // fcn_of(fl_dat) = {2{fl_dz}}), as stfs's case of it is (fl_dcs): fl_p2 then chooses last, not ahead of fcn_of's tests
  // of a merged word (cmb3_s8 at 100 MHz: fl_p2 -> cs_fl[1] x4 -> comb~974 -> cn_fcq[1], -0.378 ns at slow 100, -0.405 at
  // slow -40, the CPU's worst there). Power-up 1, fcn_of(0) = 3, as fl_dat's power-up 0 gives.
  logic      fl_dz = 1'b1;
  always_ff @(posedge clk)
    if (!(wb_adv && wb_fl) && fl_v && !fl_go && !fl_p2) fl_dz <= lfs_z;    // as fl_dat
  wire [1:0] cs_fl = fl_sl ? (fl_p2 ? {2{fl_dz}} : {2{lfs_z}}) : fcn_of({fl_hi, fl_lo});
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && fl_v && fl_sl && fl_p2 && fcn_of(fl_dat) != {2{fl_dz}}) $fatal(1, "fdz: fl_dz");
`endif
  // (fws) the forward's count per source, fo_valid last: the unit's own count of its result (fo_cnr, from its
  // cells on out_rsx = out_res) or the small unit's result's, in place of fcn_of(fw_fdt) after fw_fdt's select (cmb3_s6
  // at 100 MHz: out_valid (100 loads) -> fw_fdt[38] -> Equal485 x2 -> comb x2 -> cn_fcq[1], -0.489 ns)
  wire [1:0] cs_wb = fcn_of(wbw), cs_fw = fo_valid ? fo_cnr : fcn_of(wb_fdat_q), cs_ra = fcn_of(rf_fa), cs_rc = fcn_of(rf_fc);
  wire [1:0] cn_fan = fd_l[0] ? fo_cnr : fl_rl[0] ? cs_fl : f_lwb_id[0] ? cs_wb : f_lsl_id[0] ? cs_fl : f_hit_id[0] ? cs_fw : cs_ra;
  wire [1:0] cn_fcn = fd_l[2] ? fo_cnr : fl_rl[2] ? cs_fl : f_lwb_id[2] ? cs_wb : f_lsl_id[2] ? cs_fl : f_hit_id[2] ? cs_fw : cs_rc;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (cs_fl != fcn_of(fl_val) || {2{lfs_z}} != fcn_of(lfs_dbl) ||
                 cn_fan != (fd_l[0] ? fo_cnr : fcn_of(fl_rl[0] ? fl_val : fa_cap)) ||
                 cn_fcn != (fd_l[2] ? fo_cnr : fcn_of(fl_rl[2] ? fl_val : fc_cap))))
      $fatal(1, "fcr2: the counts by source");
`endif
  always_ff @(posedge clk) begin
    cn_faq <= cn_fan;                                // (fcap) every cycle, with fa_q / fc_q
    cn_fcq <= cn_fcn;
  end
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (FCQ && !rst && (cn_faq != fcn_of(fa_q) || cn_fcq != fcn_of(fc_q)))
      $fatal(1, "fcr: the registered counts against fcn_of(fa_q / fc_q)");
`endif
`ifdef VERILATOR
  // (fcap) today's operand registers, bypass copies, counts and select beside the new ones, for the checks only
  logic [63:0] t_faq, t_fbq, t_fcq, t_fxa, t_fxb, t_fxc;
  logic [2:0]  t_fbh = 3'b000;
  logic [1:0]  t_cnfaq = 2'b11, t_cnfcq = 2'b11, t_cnxa, t_cnxc;
  logic [2:0][1:0] t_fs = '0;
  always_ff @(posedge clk) begin
    if (!f_hold || fd_l[0] || fl_rl[0]) begin t_faq <= fa_in; t_cnfaq <= cn_fan; end
    if (!f_hold || fd_l[1] || fl_rl[1]) t_fbq <= fb_in;
    if (!f_hold || fd_l[2] || fl_rl[2]) begin t_fcq <= fc_in; t_cnfcq <= cn_fcn; end
    if (rst || !f_hold) t_fbh <= 3'b000;
    else                t_fbh <= t_fbh | ex_fbl;
    if (ex_fbl[0]) t_fxa <= fo_res;
    if (ex_fbl[1]) t_fxb <= fo_res;
    if (ex_fbl[2]) t_fxc <= fo_res;
    if (ex_fbl_c[0]) t_cnxa <= fo_cnr;
    if (ex_fbl_c[2]) t_cnxc <= fo_cnr;
    for (int k = 0; k < 3; k++)
      if (rst)         t_fs[k] <= 2'd0;
      else if (f_hold) t_fs[k] <= (t_fs[k] == 2'd3) ? 2'd2 : (t_fs[k] == 2'd2) ? 2'd1 : t_fs[k];
      else             t_fs[k] <= f_bye_id[k] ? 2'd3 : f_byp_id[k] ? 2'd2 : 2'd0;
  end
  wire [63:0] t_fax = ex_fbl[0] ? fo_res : t_fbh[0] ? t_fxa : t_faq;
  wire [63:0] t_fbx = ex_fbl[1] ? fo_res : t_fbh[1] ? t_fxb : t_fbq;
  wire [63:0] t_fcx = ex_fbl[2] ? fo_res : t_fbh[2] ? t_fxc : t_fcq;
  wire [1:0]  t_na  = ex_fbl[0] ? fo_cnr : t_fbh[0] ? t_cnxa : t_cnfaq;   // the double unit's frA count (in_afl ? its own : in_acn)
  wire [1:0]  t_nc  = ex_fbl[2] ? fo_cnr : t_fbh[2] ? t_cnxc : t_cnfcq;
  function automatic logic [63:0] r29_src(input logic [1:0] sel, input logic [63:0] q, x, f);
    return (sel == 2'd0) ? q : (sel == 2'd1) ? x : f;
  endfunction
  always_ff @(posedge clk)
    if (!rst) begin
      if ({fa_x, fb_x, fc_x} != {t_fax, t_fbx, t_fcx})
        $fatal(1, "fcap: operand words against today's: a %016X / %016X b %016X / %016X c %016X / %016X", fa_x, t_fax, fb_x, t_fbx, fc_x, t_fcx);
      if ({cl_a, cl_b, cl_c, cl_am, cl_bm, xr_b} != {fcls_of(t_fax), fcls_of(t_fbx), fcls_of(t_fcx), fcls_of(t_fax), fcls_of(t_fbx), fxr_of(t_fbx)})
        $fatal(1, "fcap: classes / ranges against today's operand words");
      if ({ex_fbl_c[0] ? fo_cnr : cn_a, ex_fbl_c[2] ? fo_cnr : cn_c} != {t_na, t_nc})
        $fatal(1, "fcap: the double unit's counts %0d %0d against today's %0d %0d", ex_fbl_c[0] ? fo_cnr : cn_a, ex_fbl_c[2] ? fo_cnr : cn_c, t_na, t_nc);
      for (int p = 0; p < 3; p++)
        if ((ex_fs[p] == 2'd3) != (t_fs[p] == 2'd3) ||
            (t_fs[p] != 2'd3 && r29_src(ex_fs[p], p == 0 ? fa_q : p == 1 ? fb_q : fc_q, p == 0 ? dq_a : p == 1 ? dq_b : fy_c, fo_res) !=
                                r29_src(t_fs[p], p == 0 ? t_faq : p == 1 ? t_fbq : t_fcq, p == 0 ? t_fxa : p == 1 ? t_fxb : t_fxc, fo_res)))
          $fatal(1, "fcap: the single unit's source for operand %0d: %0d against today's %0d", p, ex_fs[p], t_fs[p]);
    end
`endif
`ifdef VERILATOR
  // FLF = 2: a reload only while EX is held; a checked WB word is u_lfs's value of it (lfs_dbl, the cycle after:
  // u_lfs registers WB's word every cycle) or lfd's two words
  logic [2:0]  ck_wbw;
  logic        ck_sl;
  logic [63:0] ck_dw;
  always_ff @(posedge clk) begin
    if (!rst && fl_rl != 3'b000 && !f_hold) $fatal(1, "FP load reload without EX's hold");
    if (!rst && (fl_rl & fd_l) != 3'b000) $fatal(1, "FP load reload and a bypass on one operand");
    ck_wbw <= f_hold ? 3'b000 : {3{id_adv && id_s0}} & f_lwb_id & id_fu3 & vok;   // (EX's first cycle only)
    ck_sl  <= wb_fsl;
    ck_dw  <= {fhi_q, ldw};
    if (!rst && ex_valid && ck_wbw != 3'b000)
      for (int p = 0; p < 3; p++)
        if (ck_wbw[p] && (p == 0 ? fa_q : p == 1 ? fb_q : fc_q) != (ck_sl ? lfs_dbl : ck_dw))
          $fatal(1, "FP load forward from WB: operand %0d %016X against %016X", p,
                 (p == 0 ? fa_q : p == 1 ? fb_q : fc_q), ck_sl ? lfs_dbl : ck_dw);
  end
`endif
  always_ff @(posedge clk)
    if (!f_hold) begin
      ex_svb <= sv_b;
      ex_fbu <= f_byp_id != 3'b000 || f_bye_id != 3'b000 || f_lwb_id != 3'b000;
      ex_ffast <= id_frt;
      ex_ffw   <= id_frt;
      ex_fcvt  <= id_cvr;
      ex_fcw   <= id_cvr;
    end

  // ------------------------------------------------------------- the units
  // The divider starts the cycle after its uop leaves EX, from plain copies
  // of the operands and fields (no enable): its start then comes from a
  // register, not from EX's late leaving decision, which drove the
  // divider's operand-register enables (one cycle a divide)
  logic        d_busy, d_inj_req;
  logic        d_go;                                   // start the divider this cycle
  logic [1:0]  dq_op;
  logic        dq_sgl;
  logic [4:0]  dq_frd;
  always_ff @(posedge clk) begin
    if (rst) d_go <= 1'b0;
    else     d_go <= ex_div && fp_go;
    dq_a   <= fa_x;
    dq_b   <= fb_x;
    dq_op  <= ex_u.fop[1:0];
    dq_sgl <= ex_u.fsgl;
    dq_frd <= ex_frd;
  end
  logic f_fast_ok;                                     // the unit's own issue check (simulation only)
  logic f_cvt_ok;                                      // ... and the conversion port's (CVL)
  // (fis) an op leaves for the double unit (f_iss && !ex_ffast && !ex_fcvt) as one fixed cell of the nets the map
  // builds it from (EX's advance, m_kp, ex_xcm and EX's registers): the map made it LUT(mv_a, ex_fma, ex_xcm, ex_fcvt,
  // ex_ffast) behind mv_a (ex_adv && !m_kp, 35 loads: the BTB key's 31 enables), and the unit's own copy of it
  // (g_it.v1) one more (cmb1_s2: m.rp -> m_iss~0 -> ex_adv -> mv_a -> fr_at_n[11] (1.91 ns) -> dbk1_q~0 -> g_it.v1,
  // -0.944 ns at 100 MHz; s3 -1.148). Now ex_adv -> the cell -> fr_at / dbk1_q / dbk_q and the unit's issue.
  function automatic logic [63:0] fis_mask();
    for (int n = 0; n < 64; n++) fis_mask[n] = n[0] && !n[1] && n[2] && !n[3] && !n[4] && !n[5];
  endfunction
  localparam logic [63:0] FIS_M = fis_mask();          // {ex_ffast, ex_fcvt, m_kp, ex_adv, ex_xcm, ex_fma}
  wire           f_isd;
  ppc_lut6 #(.M (FIS_M)) u_fis (.i ({ex_ffast, ex_fcvt, m_kp, ex_adv, ex_xcm, ex_fma}), .o (f_isd));
  // (fsf) the fast-port and conversion-port issue (f_iss && ex_ffast, f_iss && ex_fcvt) as cells of u_fis's
  // nets, for the core's schedule and the unit's valids (VFX): off mv_a's 35 loads (tools/fsf24b.py)
  function automatic logic [63:0] fsf_mask(input bit cv);   // {ex_ffast, ex_fcvt, m_kp, ex_adv, ex_xcm, ex_fma}
    for (int n = 0; n < 64; n++) fsf_mask[n] = n[0] && !n[1] && n[2] && !n[3] && (cv ? n[4] : n[5]);
  endfunction
  localparam logic [63:0] FSF_M = fsf_mask(1'b0), FCV_M = fsf_mask(1'b1);
  wire           fsf_c, fcv_c;
  ppc_lut6 #(.M (FSF_M)) u_fsf (.i ({ex_ffast, ex_fcvt, m_kp, ex_adv, ex_xcm, ex_fma}), .o (fsf_c));
  ppc_lut6 #(.M (FCV_M)) u_fcv (.i ({ex_ffast, ex_fcvt, m_kp, ex_adv, ex_xcm, ex_fma}), .o (fcv_c));
  // (fkl, FPU120.md F4) the schedule's issue without MEM's kill: u_fisn / u_fsfn / u_fcvn are u_fis / u_fsf /
  // u_fcv with m_kp's pin tied low, for fr_at, fr_ix / fr_sv / fr_sf, dbk and the fcbl / ffbl / fpre next values; the units
  // keep the cells with m_kp. An issue needs ex_adv, and where EX advances MEM does and WB is not holding, so there m_kill
  // is m_kp: an op issued while m_kp is killed, MEM redirects, and EX and MEM are empty the next cycle. u_fkd / u_fkf / u_fkc
  // register that case per kind, and the next cycle clears the one bit it set (cmask: FL-1, LS-1 or CVQ-1, a position only a
  // new issue writes: ffbl / fcbl keep a fast / conversion issue clear of older bits there). Before, m_kp (sl_dsi_q, sl_tm_q,
  // m.algn, sl_done) reached every schedule register through the issue cells (g00: 51 rows on four fits, -44 ns, worst
  // -2.03 into fr_ix / fr_sf / fr_sv / fr_at / dbk).
  wire f_isdn, fsf_n, fcv_n, fkd_d, fkf_d, fkc_d;
  ppc_lut6 #(.M (FIS_M)) u_fisn (.i ({ex_ffast, ex_fcvt, 1'b0, ex_adv, ex_xcm, ex_fma}), .o (f_isdn));
  ppc_lut6 #(.M (FSF_M)) u_fsfn (.i ({ex_ffast, ex_fcvt, 1'b0, ex_adv, ex_xcm, ex_fma}), .o (fsf_n));
  ppc_lut6 #(.M (FCV_M)) u_fcvn (.i ({ex_ffast, ex_fcvt, 1'b0, ex_adv, ex_xcm, ex_fma}), .o (fcv_n));
  ppc_lut6 #(.M (FIS_M << 8)) u_fkd (.i ({ex_ffast, ex_fcvt, m_kp, ex_adv, ex_xcm, ex_fma}), .o (fkd_d));
  ppc_lut6 #(.M (FSF_M << 8)) u_fkf (.i ({ex_ffast, ex_fcvt, m_kp, ex_adv, ex_xcm, ex_fma}), .o (fkf_d));
  ppc_lut6 #(.M (FCV_M << 8)) u_fkc (.i ({ex_ffast, ex_fcvt, m_kp, ex_adv, ex_xcm, ex_fma}), .o (fkc_d));
  logic fkd_q, fkf_q, fkc_q;
  always_ff @(posedge clk) begin
    fkd_q <= !rst && fkd_d;
    fkf_q <= !rst && fkf_d;
    fkc_q <= !rst && fkc_d;
  end
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ({f_isdn, fsf_n, fcv_n} != {f_isd || fkd_d, fsf_c || fkf_d, fcv_c || fkc_d} || ({fkd_d, fkf_d, fkc_d} & {3{!m_kp}}) != 3'b000))
      $fatal(1, "fkl: the issue cells without m_kp against u_fis / u_fsf / u_fcv");
`endif
  localparam int CVQ = (CVL != 0) ? CVL : LS;          // (a legal shift where CVL = 0)
  ppc_fpu_fast #(.TAGW (5), .P1A (P1A), .P2 (P2), .P3 (P3), .P4A (P4A), .P5A (P5A), .P5 (P5), .P6A (P6A), .P6 (P6), .P7 (P7),
                 .SQ1 (SQ1), .SQ2 (SQ2), .SQ3 (SQ3), .SQ4 (SQ4), .SQ5 (SQ5), .EF (FEF && FBYP && SQ5 && FAST), .SF (FAST), .CV (CVL), .DS (DS),
                 .CLI (DBY), .VDX (1'b1), .VFX (1'b1), .PNX (PNX)) u_fpu (
    .clk (clk), .rst (rst),
    .f_valid (ex_fma && fp_go), .f_vd (f_isd), .f_vf (fsf_c), .f_vc (fcv_c), .f_op (fma_op_t'(ex_u.fop)), .f_single (ex_u.fsgl), .f_fast (ex_ffast),
    .f_ctl (fpscr_q[7:0]), .f_a (fa_x), .f_b (fb_x), .f_c (fc_x), .f_ad (DBY ? fa_x : fa_q), .f_bd (DBY ? fb_x : fb_q), .f_cd (DBY ? fc_x : fc_q), .f_tag (ex_frd),
    .f_sel (ex_fs), .f_aq (fa_q), .f_bq (fb_q), .f_cq (fc_q), .f_ax (dq_a), .f_bx (dq_b), .f_cx (fy_c), .f_fast_ok (f_fast_ok),
    .f_acl (cl_a), .f_bcl (cl_b), .f_ccl (cl_c), .f_pnx (pnx_t), .f_bxr (xr_b), .f_acn (cn_a), .f_ccn (cn_c), .f_afl (ex_fbl_c[0]), .f_cfl (ex_fbl_c[2]), .f_acx (cnx_a), .f_acf (cn_fa), .f_ahc (ex_fbh_c[0]),
    .f_cvt (ex_fcvt), .f_cvt_ok (f_cvt_ok), .f_dbl_ok (),
    .d_start (d_go), .d_op (div_op_t'(dq_op)), .d_single (dq_sgl), .d_ctl (fpscr_q[7:0]),
    .d_a (dq_a), .d_b (dq_b), .d_tag (dq_frd), .d_busy (d_busy), .d_inj_req (d_inj_req),
    .out_valid (fo_valid), .out_tag (fo_tag), .out_div (), .out_res (fo_res), .out_rsx (fo_rsx), .out_cnr (fo_cnr), .out_ncl (fo_ncl), .out_flags (fo_flags)
  );

  // the small unit, two cycles: its operands registered at the end of EX
  // (the unit's own register), its result in MEM for WB; a compare's result
  // is taken in a second EX cycle instead, so its CR field and flags go to MEM
  // registered
  logic [63:0] ms_res;
  logic        ms_sv;                                  // (svf2) fpu_sgl_val(ms_res), the unit's own
  logic [3:0]  ms_cr, ms_cr_c;
  fpu_flags_t  ms_flags, ms_flags_c;
  ppc_fpu_misc #(.PIPE (1'b1), .CLI (1'b1)) u_fmisc (
    .clk (clk), .op (misc_op_t'(ex_u.fop[2:0])), .ctl (fpscr_q[7:0]), .a (fa_x), .b (fb_x), .c (fc_x), .acl (cl_am), .bcl (cl_bm),
    .fpscr (fpscr_q), .res (ms_res), .sv (ms_sv), .cr (ms_cr), .flags (ms_flags), .cr_c (ms_cr_c), .flags_c (ms_flags_c)
  );

  // lfs: WB's word as it arrives (or as held), converted over that cycle and
  // the next; the load leaves WB in the next at the earliest (wb_fpok)
  logic        m_got;                                  // MEM's answer arrived in an earlier cycle
  logic [31:0] m_dq;
  stc_t        lfs_cs;                                 // stc_of(lfs_dbl), from u_lfs's registers
  ppc_fpu_ldst #(.PIPE (1'b1)) u_lfs (.clk (clk), .lfs_word (ldw), .lfs_dbl (lfs_dbl), .lfs_z (lfs_z), .stfs_dbl (64'd0), .stfs_en (1'b1), .stfs_q (),
                                      .stfs_cs ('0), .lfs_cs (lfs_cs), .stfs_word ());
  // stfs: from the store operand, a second EX cycle; F1S: its registers load as fc_q does, from fc_q's input
  // (f_en[4], the same enable and select), so stfs_w is fc_q's word in every EX cycle, the first included
  logic [31:0] stfs_w;
  // (kit: WB's word (FLF = 2) and the reload are never a store's operand, so the stfs registers take fc_cps, the
  // capture without them, and load on fc_q's enable without the reload: the slot's fl_v was the worst path into them)
  wire  [63:0] stfs_in = F1S ? (fd_l[2] ? fo_res : fc_cps) : fc_q;
  // (SCX) stfs's case (stc_of) chosen with stfs_in, each source's made apart: the slot's lfs value's from
  // u_lfs's registers (lfs_cs) and, while the slot keeps it, registered beside fl_dat; the slot's two words', the
  // forward's and the file's tested as before (bB100_s1: u_lfs lden -> lfs_dbl (56 loads) -> fl_fwd -> fc_cps ->
  // the 63-bit zero test -> scase / sn873, -0.65 ns)
  stc_t        fl_dcs, sc_fl, sc_in;
  always_ff @(posedge clk)
    if (!(wb_adv && wb_fl) && fl_v && !fl_go && !fl_p2) fl_dcs <= lfs_cs;    // as fl_dat
  assign sc_fl = fl_sl ? (fl_p2 ? fl_dcs : lfs_cs) : stc_of({fl_hi, fl_lo});
  // (fpl) the file's word's case made apart and chosen last: the operand's other sources' case (fo_res,
  // the slot, the forward, all from registers) beside it, and the file's tests in three kept LUT levels from the
  // FPR MLAB's read: the fraction's zero test in nine six-bit groups and two ANDs, the exponent's tests (below 874,
  // 874 ... 896, 0, 873) and the shift (897 - e on five bits, 1 - e[4:0]), then sc_in's bits each one LUT of those
  // and the other sources' bit. Before: the MLAB's read -> the forward's select (comb~302) -> stc_of's 63-bit zero
  // test (five LUTs) -> sc_in -> u_stfs scase (f23_s3 at 100 MHz, h0 -> rc_k -> the MLAB -> ... -> scase[1], 9
  // levels, -0.971 / -0.999 ns at slow 100 / slow -40).
  // stc_of's case as tests: e > 896 is 0; 874 ... 896 is 1 (never zero there); below 874 it is 2 unless the
  // whole word is zero (e = 0, fraction 0)
  (* keep = 1 *) wire        scr_sel = !fd_l[2] && !f_lsl_id[2] && !f_hit_id[2];   // the file's word is the operand
  stc_t        sc_ot;
  // (fws) the forward's case per source, fo_valid last (stc_of(fo_res) is the one fd_l[2] reads): before, the
  // forward's case was tested after fw_fdt's select (cmb3_s6 at 100 MHz: out_valid (100 loads) -> fw_fdt[26] -> Equal486
  // x2 -> Equal502 -> sc_in.scase[0] x3 -> u_stfs scase[0], -0.628 ns, 7 levels; cmb2_s3: out_res[21] -> fw_fdt[21] ->
  // ... -> scase[0], -0.540; cmb2_s5: out_res[14] -> ... -> sn873, -0.491)
  wire         sc_fr = fd_l[2] || (!f_lsl_id[2] && fo_valid);
  assign sc_ot = sc_fr ? stc_of(fo_res) : f_lsl_id[2] ? sc_fl : stc_of(wb_fdat_q);
  (* keep = 1 *) logic [8:0] scr_fz;                                         // rf_fc[51:0]'s six-bit groups zero
  always_comb
    for (int k = 0; k < 9; k++) scr_fz[k] = (k < 8) ? (rf_fc[6 * k +: 6] == 6'd0) : (rf_fc[51:48] == 4'd0);
  (* keep = 1 *) wire        scr_fza = &scr_fz[5:0];
  (* keep = 1 *) wire        scr_fzb = &scr_fz[8:6];
  (* keep = 1 *) wire        scr_lt  = rf_fc[62:52] < 11'd874;
  (* keep = 1 *) wire        scr_in  = (rf_fc[62:52] >= 11'd874) && (rf_fc[62:52] <= 11'd896);
  (* keep = 1 *) wire        scr_e0  = rf_fc[62:52] == 11'd0;
  (* keep = 1 *) wire        scr_e73 = rf_fc[62:52] == 11'd873;
  assign sc_in.scase[1] = scr_sel ? (scr_lt && !(scr_e0 && scr_fza && scr_fzb)) : sc_ot.scase[1];
  assign sc_in.scase[0] = scr_sel ? scr_in : sc_ot.scase[0];
  assign sc_in.s873     = scr_sel ? (scr_e73 && !(scr_fza && scr_fzb)) : sc_ot.s873;
  assign sc_in.dsh      = scr_sel ? 5'(5'd1 - rf_fc[56:52]) : sc_ot.dsh;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && sc_in != (fd_l[2] ? stc_of(fo_res) : f_lsl_id[2] ? sc_fl : stc_of(f_hit_id[2] ? fw_fdt : rf_fc)))
      $fatal(1, "fpl: stfs's case %02X against %02X", sc_in,
             fd_l[2] ? stc_of(fo_res) : f_lsl_id[2] ? sc_fl : stc_of(f_hit_id[2] ? fw_fdt : rf_fc));
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && fl_v && fl_sl && fl_p2 && fl_dcs != stc_of(fl_dat)) $fatal(1, "fl_dcs");
`ifndef FLF_PLANT
  always_ff @(posedge clk)
    if (!rst && F1S && (!f_hold || fd_l[2]) && sc_in != stc_of(stfs_in))
      $fatal(1, "stfs's case %02X against %02X (%016X)", sc_in, stc_of(stfs_in), stfs_in);
`endif
`endif
  logic [63:0] stfs_sd;                                // (fcap) u_stfs's copy of the store operand
  ppc_fpu_ldst #(.PIPE (1'b1), .SCX (F1S)) u_stfs (.clk (clk), .lfs_word (32'd0), .lfs_dbl (), .lfs_z (), .stfs_dbl (stfs_in),
                                       .stfs_en (F1S ? (!f_hold || fd_l[2]) : 1'b1), .stfs_cs (sc_in), .lfs_cs (),
                                       .stfs_word (stfs_w), .stfs_q (stfs_sd));
`ifdef VERILATOR
  // F1S: the stfs registers hold fc_q's conversion
  always_ff @(posedge clk)
    if (!rst && F1S && ex_valid && ex_fst && !ex_u.fiw && !ex_u.fdbl && u_stfs.sd != t_fcq)   // (fcap: today's fc_q)
      $fatal(1, "F1S: the stfs registers against the store operand");
`endif
  // (fcap) fc_q no longer holds, so the store words come from the stfs registers' copy of the operand (stfs_sd,
  // u_stfs's sd): it loads fc_q's capture on !f_hold as today's fc_q did (FLF = 1: no WB word), so it is today's fc_q.
  // fsv keeps today's form, one LUT of fiw / fdbl / ex_first, two words and stfs_w (the store data into the D-cache, r_wd,
  // fails at 120 from these). sd[28:0] (unread before, removed by the map) come back: +29 registers on sd's enable.
  always_comb
    fsv = ex_u.fiw ? stfs_sd[31:0] : ex_u.fdbl ? (ex_first ? stfs_sd[63:32] : stfs_sd[31:0]) : stfs_w;
`ifdef VERILATOR
  wire [31:0] t_fsv = ex_u.fiw ? t_fcq[31:0] : ex_u.fdbl ? (ex_first ? t_fcq[63:32] : t_fcq[31:0]) : stfs_w;   // today's
  always_ff @(posedge clk) if (!rst && ex_valid && ex_fst && fsv != t_fsv) $fatal(1, "fcap: store data %08X against today's %08X", fsv, t_fsv);
  always_ff @(posedge clk) if (!rst && stfs_sd != t_fcq) $fatal(1, "fcap: the stfs registers' word %016X against today's fc_q %016X", stfs_sd, t_fcq);
`endif

  // ------------------------------------------- FPU port schedule, FPSCR order
  logic          div_out, inj_q;                       // a divide between its start and its hand-over
  logic [FL-1:0] fr_at_n;                              // fr_at next cycle
  logic [4:0]    div_frd;
  logic          div_sgl;                              // the divide in flight is single (fr_sv)
  wire           sv_ok    = !fpscr_q[6] && !fpscr_q[5];  // OE = UE = 0: a single result is a single value
  wire           inj_fall = inj_q && !d_inj_req;       // the hand-over was last cycle
  // The divider's write is in fr_at from the cycle after its hand-over, FDL-2
  // cycles ahead: soon enough for a WB writer's check when FDL >= 4 (L = 12:
  // FDL = 7); with fewer stages WB writers also wait while it hands over
  assign         wb_blk   = (FDL < 4) && (d_inj_req || inj_q);
  wire           f_iss    = ex_fma && fp_go;             // an op leaves for the multiply-add port
`ifdef VERILATOR
  always_ff @(posedge clk) if (R1C && !rst && f_isd != (f_iss && !ex_ffast && !ex_fcvt)) $fatal(1, "fis: f_isd");
  always_ff @(posedge clk) if (!rst && (fsf_c != (f_iss && ex_ffast) || fcv_c != (f_iss && ex_fcvt))) $fatal(1, "fsf: the issue cells");
`endif
  // ffbl_q: an FPU result is due LS or more cycles ahead, so a fast op waits
  logic fblk_q, fpre_q, ffbl_q;
  logic fcbl_q;                                        // CVL: a result is due CVL or more cycles ahead (rule 7)
  // (fsx, FPU121.md part B) the tags at LS - 1 and CVQ - 1 written on EX-local readiness: fsf_r = ex_fma && ex_ffast
  // && !ffbl_q, fcv_r = ex_fma && ex_fcvt && !fcbl_q, one cell of registers each, in place of u_fsfn / u_fcvn (EX's advance
  // was the tags' select, L6: k04b's 8 fits, fr_ix / fr_sf / fr_sv 107 rows / -103 ns, the FPU's worst row on s10, -2.705).
  // An issue implies the write (it needs no fp_wait, which holds a fast op on ffbl_q and a conversion op on fcbl_q). A write
  // without an issue is dead: ffbl_q = 0 says fr_at holds nothing at LS or above, so position LS - 1 is empty next cycle
  // unless the divider hands over there, and that write stays last. fr_at, the units' valids and dbk keep the issue cells.
  function automatic logic [63:0] fsr_mask();             // i = {0, 0, 0, blk, kind, ex_fma}: ex_fma && kind && !blk
    for (int n = 0; n < 64; n++) fsr_mask[n] = n[0] && n[1] && !n[2];
  endfunction
  localparam logic [63:0] FSR_M = fsr_mask();
  wire fsf_r, fcv_r;
  ppc_lut6 #(.M (FSR_M)) u_fsxr (.i ({3'b000, ffbl_q, ex_ffast, ex_fma}), .o (fsf_r));
  ppc_lut6 #(.M (FSR_M)) u_fsxc (.i ({3'b000, fcbl_q, ex_fcvt, ex_fma}), .o (fcv_r));
  wire [FL-1:0] fk_cm = (({FL{fkd_q}} & (FL'(1) << (FL - 1))) | ({FL{fkf_q}} & (FL'(1) << (LS - 1))) | ({FL{fkc_q}} & (FL'(1) << (CVQ - 1))));   // (fkl) the bit a killed issue set
  wire [FL-1:0] fr_am = fr_at & ~fk_cm;
  wire fr_sv_n1 = sv_ok && (ex_u.fsgl || ex_u.fop == 4'(FMA_RSP) || (ex_u.fop == 4'(FMA_RSQRTE) && ex_svb));   // (fkl) shadow's
  wire fr_sv_nf = sv_ok && (ex_u.fsgl || (ex_u.fop == 4'(FMA_RSQRTE) && ex_svb));
  wire fr_sv_nc = sv_ok && ex_u.fop == 4'(FMA_RSP);
  wire fr_sf_nf = sv_ok && ex_u.fop != 4'(FMA_RSQRTE);
  assign fr_at_n = (fr_am >> 1) | ({FL{f_isdn}} & (FL'(1) << (FL - 1))) |   // (fkl)
                   ({FL{fsf_n}} & (FL'(1) << (LS - 1))) |              // (fsf)
                   ({FL{fcv_n}} & (FL'(1) << (CVQ - 1))) |
                   ({FL{inj_fall}} & (FL'(1) << (FDL - 2)));
  always_ff @(posedge clk) begin
    if (rst) begin
      fr_at   <= '0;
      div_out <= 1'b0;
      inj_q   <= 1'b0;
    end else begin
      fr_at   <= fr_at_n;
      if (d_go)          div_out <= 1'b1;
      else if (inj_fall) div_out <= 1'b0;
      inj_q   <= d_inj_req;
    end
    for (int k = 0; k < FL - 1; k++) fr_ix[k] <= fr_ix[k + 1];
    fr_ix[FL - 1] <= ex_frd;
    if (fsf_r) fr_ix[LS - 1] <= ex_frd;                 // (fsx: on EX-local readiness)
    if (fcv_r) fr_ix[CVQ - 1] <= ex_frd;
    if (inj_fall) fr_ix[FDL - 2] <= div_frd;
    if (d_go) div_frd <= dq_frd;
    // the result surely a single value (FP operand bypass, sv_by): a single-precision op's, frsp's, and
    // frsqrte's of a single value; a divide's when single (fdivs, fres)
    for (int k = 0; k < FL - 1; k++) fr_sv[k] <= fr_sv[k + 1];   // (fkl: the values as fr_sv_n1 / _nf / _nc / fr_sf_nf below for the shadow)
    // (with OE = UE = 0: an enabled overflow or underflow delivers the exponent adjusted by 192,
    // PEM 3.3.6.2; the FPSCR changes only with the FPU empty)
    fr_sv[FL - 1] <= sv_ok && (ex_u.fsgl || ex_u.fop == 4'(FMA_RSP) || (ex_u.fop == 4'(FMA_RSQRTE) && ex_svb));
    if (fsf_r)             fr_sv[LS - 1] <= sv_ok && (ex_u.fsgl || (ex_u.fop == 4'(FMA_RSQRTE) && ex_svb));
    if (fcv_r)             fr_sv[CVQ - 1] <= sv_ok && ex_u.fop == 4'(FMA_RSP);
    if (inj_fall) fr_sv[FDL - 2] <= sv_ok && div_sgl;
    // FEF: the write is a single-unit op's (not frsqrte's) issued with OE = UE = 0
    for (int k = 0; k < FL - 1; k++) fr_sf[k] <= fr_sf[k + 1];
    fr_sf[FL - 1] <= 1'b0;
    if (fsf_r)             fr_sf[LS - 1] <= sv_ok && ex_u.fop != 4'(FMA_RSQRTE);
    if (fcv_r)             fr_sf[CVQ - 1] <= 1'b0;           // (no early forward from the conversion port)
    if (inj_fall) fr_sf[FDL - 2] <= 1'b0;
    if (d_go) div_sgl <= dq_sgl;
  end
`ifdef VERILATOR
  // (fsx) the tags written today's way (u_fsfn / u_fcvn), for the checks only
  logic [FL-1:0][4:0] x_ix; logic [FL-1:0] x_sv, x_sf;
  always_ff @(posedge clk) begin
    for (int k = 0; k < FL - 1; k++) begin x_ix[k] <= x_ix[k + 1]; x_sv[k] <= x_sv[k + 1]; x_sf[k] <= x_sf[k + 1]; end
    x_ix[FL - 1] <= ex_frd; x_sv[FL - 1] <= fr_sv_n1; x_sf[FL - 1] <= 1'b0;
    if (fsf_n) begin x_ix[LS - 1] <= ex_frd; x_sv[LS - 1] <= fr_sv_nf; x_sf[LS - 1] <= fr_sf_nf; end
    if (fcv_n) begin x_ix[CVQ - 1] <= ex_frd; x_sv[CVQ - 1] <= fr_sv_nc; x_sf[CVQ - 1] <= 1'b0; end
    if (inj_fall) begin x_ix[FDL - 2] <= div_frd; x_sv[FDL - 2] <= sv_ok && div_sgl; x_sf[FDL - 2] <= 1'b0; end
  end
  int r29_dl = 0, r29_dc = 0;                          // dead writes seen (fast, conversion)
  always_ff @(posedge clk)
    if (!rst) begin
      if ((fsf_n && !fsf_r) || (fcv_n && !fcv_r)) $fatal(1, "fsx: an issue without its tag write (fsf_n %0d fsf_r %0d fcv_n %0d fcv_r %0d)", fsf_n, fsf_r, fcv_n, fcv_r);
      if ((fsf_r && !fsf_n && fr_at_n[LS - 1] && !(inj_fall && FDL - 2 == LS - 1)) ||
          (fcv_r && !fcv_n && fr_at_n[CVQ - 1] && !(inj_fall && FDL - 2 == CVQ - 1)))
        $fatal(1, "fsx: a write without an issue lands in a live slot (fsf_r %0d fcv_r %0d fr_at_n %b inj_fall %0d)", fsf_r && !fsf_n, fcv_r && !fcv_n, fr_at_n, inj_fall);
      for (int k = 0; k < FL; k++)
        if (fr_at[k] && (fr_ix[k] != x_ix[k] || fr_sv[k] != x_sv[k] || fr_sf[k] != x_sf[k])) $fatal(1, "fsx: live slot %0d against today's: ix %0d / %0d sv %0d / %0d sf %0d / %0d", k, fr_ix[k], x_ix[k], fr_sv[k], x_sv[k], fr_sf[k], x_sf[k]);
      if ((f_byp_id != 3'b000 && fr_sv[1] != x_sv[1]) || (f_bye_id != 3'b000 && fr_sv[2] != x_sv[2])) $fatal(1, "fsx: a bypass's single-value bit against today's (byp %b sv1 %0d / %0d, bye %b sv2 %0d / %0d)", f_byp_id, fr_sv[1], x_sv[1], f_bye_id, fr_sv[2], x_sv[2]);
      if (fsf_r && !fsf_n) r29_dl <= r29_dl + 1;
      if (fcv_r && !fcv_n) r29_dc <= r29_dc + 1;
    end
  final $display("fsx: %0d dead fast-position writes, %0d dead conversion-position writes", r29_dl, r29_dc);
`endif
  // FPSCR settled: no FPU result or compare flags still to come. Registered,
  // and conservative by a cycle when an FPU op in EX, or a compare in EX that
  // could leave (it waits for this itself), does not leave; but not while MEM
  // holds an op waiting for this (then nothing in EX can leave, and it would
  // wait for ever).
  logic m_c2;                                          // MEM holds the same uop as last cycle
  logic fs_idle;
  wire  mfp_hold = m.valid && m.fpser && !m_fsok;
  // Compare release (FCR). A compare's FPSCR bits are applied cm_at's cycles on from the cycle it leaves EX: in
  // the cycle the last older FPU result lands (merged with that result's flags: the exception bits ORed, so FX
  // is set as in program order, and FPCC the compare's, applied after the result's FPRF), or the next cycle if
  // none is outstanding (as a compare in MEM did). Results land in issue order and nothing younger lands before
  // the last older one, so this is program order. Older results are in fr_at: a compare is released only with
  // no divide out (div_out, d_go), whose write is in fr_at once it has handed over. crel: from registers
  logic [FL-1:0] cm_at;                                // [k]: the compare's bits go in k cycles from now
  fpu_flags_t    cm_fl;                                // ... its flags (FPCC in fprf[3:0], VXSNAN, VXVC)
  wire           cm_go = cm_at[0];
  wire           crel  = FCR && !div_out && !d_go && (cm_at >> 1) == '0;
  function automatic logic [FL-1:0] f_hib(input logic [FL-1:0] x);   // the highest set bit, one-hot (1 if none)
    f_hib = FL'(1);
    for (int k = 0; k < FL; k++) if (x[k]) f_hib = FL'(1) << k;
  endfunction
  always_ff @(posedge clk) begin
    if (rst)                   cm_at <= '0;
`ifdef FCR_PLANT
    else if (ex_fcmp && fp_go) cm_at <= f_hib(fr_at >> 2);   // planted fault: a cycle before the last older result
`else
    else if (ex_fcmp && fp_go) cm_at <= f_hib(fr_at >> 1);
`endif
    else                       cm_at <= cm_at >> 1;
    if (ex_fcmp && fp_go) cm_fl <= F1C ? ms_flags_c : ms_flags;
  end
  always_ff @(posedge clk)
    if (rst) fs_idle <= 1'b1;
    else     fs_idle <= (fr_am >> 1) == '0 && !div_out && !d_go && (cm_at >> 1) == '0 &&
                        !(ex_valid && (ex_fma || ex_div || (ex_fcmp && (fs_idle || crel))) && !mfp_hold);

  // (d_busy is not needed: the divider is busy only inside div_out)
  // EX's FP wait, from few registered inputs (it goes through ex_hold to
  // the fetch queue's pop): the divider's block (div_out || d_go) and "an
  // older multiply-add op is still before S4b" as next-state registers, the
  // rarer instructions' waits as capture bits (ex_fsw, ex_fsx, ex_f2c).
  // (fsx) fblk_q, fpre_q, ffbl_q and fcbl_q are declared ahead of the schedule
  logic dbk_q;                                         // DS: a double-unit op may not leave EX this cycle (rule 8)
  // (fbl) fcbl_q's next value, (fr_at_n >> CVQ) != 0, as one fixed cell: an OR of u_fis's f_isd (bit FL-1),
  // the fast issue term (f_iss && ex_ffast, bit LS-1) and fcb_r, the register terms (fr_at >> 1's bits from CVQ on, and the
  // divider's hand-over at FDL-2); the conversion term (bit CVQ-1) is below CVQ. The map built it u_fis -> Equal516 ->
  // Equal517 -> fcbl_q, three LUTs after ex_adv (r21pwqm_s6's worst: msr_q -> fpx_cond -> ex_adv -> u_fis -> Equal516 ->
  // Equal517 -> fcbl_q, -0.568 ns); now two. Its inputs are nets the map already has (f_isd, fr_at_n~0), so EX's
  // advance, ex_xcm, mv_a and m_kp gain no load. Exact for this build's FL / LS / CVQ / FDL (the guard); checked every cycle.
  wire fcb_fsi = fsf_n;                               // (fsf; fkl)
  wire fcb_r   = ((fr_am >> (CVQ + 1)) != '0) || ((FDL - 2 >= CVQ) && inj_fall);   // (fkl) fr_am
  wire fcb_d;
  function automatic logic [63:0] fcb_mask();
    for (int n = 0; n < 64; n++) fcb_mask[n] = n[0] || n[1] || n[2];
  endfunction
  localparam logic [63:0] FCB_M = fcb_mask();          // {3'b0, fcb_r, fcb_fsi, f_isd}
  generate
  if (FL - 1 >= CVQ && LS - 1 >= CVQ && CVQ >= 1) begin : g_fcb
    ppc_lut6 #(.M (FCB_M)) u_fcb (.i ({3'b000, fcb_r, fcb_fsi, f_isdn}), .o (fcb_d));
  end else begin : g_fcb0
    assign fcb_d = (fr_at_n >> CVQ) != '0;
  end
  endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && fcb_d != ((fr_at_n >> CVQ) != '0)) $fatal(1, "fbl: fcbl_q's next value against (fr_at_n >> CVQ) != 0");
`endif
  // (fkl) ffbl_q's next value, (fr_at_n >> LS) != 0, as one fixed cell of f_isdn (bit FL-1) and the register terms
  // (fr_am's bits from LS + 1 on, the divider's hand-over at FDL-2): the fast and conversion terms are below LS
  wire ffb_r = ((fr_am >> (LS + 1)) != '0) || ((FDL - 2 >= LS) && inj_fall);
  wire ffb_d;
  generate
  if (FL - 1 >= LS && LS - 1 < LS && CVQ - 1 < LS) begin : g_ffb
    ppc_lut6 #(.M (64'hFFFF_FFFF_FFFF_FFFE)) u_ffb (.i ({4'b0000, ffb_r, f_isdn}), .o (ffb_d));
  end else begin : g_ffb0
    assign ffb_d = (fr_at_n >> LS) != '0;
  end
  endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && ffb_d != ((fr_at_n >> LS) != '0)) $fatal(1, "fkl: ffbl_q's next value against (fr_at_n >> LS) != 0");
`endif
  logic dbk1_q;                                        // DS: one left EX last cycle
`ifdef VERILATOR
  // (fkl) today's schedule beside it, from u_fis / u_fsf / u_fcv (with m_kp): equal every cycle with the killed
  // issue's bit masked, and outright from the second cycle after it. In the cycle after a killed issue (fk), EX and MEM
  // are empty and the redirect is on (nothing issues or reads the schedule for a uop); the cycle after, EX, MEM and ID's
  // look-ahead (hd_val) are still empty. Every check fatal in every bench.
  logic [FL-1:0] t_at; logic [FL-1:0][4:0] t_ix; logic [FL-1:0] t_sv, t_sf; logic t_dbk1, t_dbk, t_ffbl, t_fcbl, t_fpre, t_idle;
  wire  [FL-1:0] t_atn = (t_at >> 1) | ({FL{f_isd}} & (FL'(1) << (FL - 1))) | ({FL{fsf_c}} & (FL'(1) << (LS - 1))) |
                        ({FL{fcv_c}} & (FL'(1) << (CVQ - 1))) | ({FL{inj_fall}} & (FL'(1) << (FDL - 2)));
  logic fk1 = 1'b0, fk2 = 1'b0, fk_go = 1'b0; int fk_n = 0, fk_lo = 0;
  always_ff @(posedge clk) begin
    fk_go <= 1'b1;
    fk1 <= !rst && (fkd_d || fkf_d || fkc_d); fk2 <= fk1;
    t_at <= rst ? '0 : t_atn;
    for (int k = 0; k < FL - 1; k++) begin t_ix[k] <= t_ix[k + 1]; t_sv[k] <= t_sv[k + 1]; t_sf[k] <= t_sf[k + 1]; end
    t_ix[FL - 1] <= ex_frd; t_sv[FL - 1] <= fr_sv_n1; t_sf[FL - 1] <= 1'b0;
    if (fsf_c) begin t_ix[LS - 1] <= ex_frd; t_sv[LS - 1] <= fr_sv_nf; t_sf[LS - 1] <= fr_sf_nf; end
    if (fcv_c) begin t_ix[CVQ - 1] <= ex_frd; t_sv[CVQ - 1] <= fr_sv_nc; t_sf[CVQ - 1] <= 1'b0; end
    if (inj_fall) begin t_ix[FDL - 2] <= div_frd; t_sv[FDL - 2] <= sv_ok && div_sgl; t_sf[FDL - 2] <= 1'b0; end
    t_dbk1 <= !rst && DS >= 2 && f_isd; t_dbk <= !rst && ((DS >= 2 && f_isd) || (DS >= 3 && t_dbk1));
    t_ffbl <= !rst && (t_atn >> LS) != '0; t_fcbl <= !rst && (t_atn >> CVQ) != '0; t_fpre <= !rst && (t_atn & FPRE) != '0;
    t_idle <= rst || ((t_at >> 1) == '0 && !div_out && !d_go && (cm_at >> 1) == '0 &&
                      !(ex_valid && (ex_fma || ex_div || (ex_fcmp && (fs_idle || crel))) && !mfp_hold));
    if (fk_go && !rst) begin
      // the premise: a killed issue has m_kp, so MEM is valid, and with MEM valid WB's hold is MEM's (mh_1 / mh_2 / m_dvok),
      // so EX does not advance: an issue never meets m_kp with WB holding, and there m_kill is m_kp (MEM empty, EX may
      // advance under WB's hold; m_kp is 0 then)
      if (ex_adv && m.valid && wb_hold) $fatal(1, "fkl: EX advances with MEM valid while WB holds");
      if (fkd_d || fkf_d || fkc_d) if (!m_kill) $fatal(1, "fkl: a killed issue without m_kill");
      if (fk1) begin fk_n <= fk_n + 1; if (fk_cm[1:0] != 2'b00) fk_lo <= fk_lo + 1; end
      if (fr_am != t_at || fr_at[1:0] != t_at[1:0] || fs_idle != t_idle) $fatal(1, "fkl: the schedule against today's (masked)");
      for (int k = 0; k < FL; k++) if (t_at[k] && (fr_ix[k] != t_ix[k] || fr_sv[k] != t_sv[k] || fr_sf[k] != t_sf[k])) $fatal(1, "fkl: a live slot against today's");
      if (!fk1 && (fr_at != t_at || dbk1_q != t_dbk1 || dbk_q != t_dbk || ffbl_q != t_ffbl || fcbl_q != t_fcbl || fpre_q != t_fpre))
        $fatal(1, "fkl: the schedule against today's outside the cancel's cycle");
      if (fk1 && (ex_valid || m.valid || !redir_hard_q)) $fatal(1, "fkl: a killed issue's next cycle with EX / MEM busy or no redirect");
      if (fk2 && (ex_valid || m.valid || hd_val)) $fatal(1, "fkl: the cycle after with EX / MEM / the look-ahead busy");
    end
  end
  final $display("fkl: %0d killed issues cancelled a cycle later, %0d with the bit in fr_at[1:0]", fk_n, fk_lo);
`endif
  always_ff @(posedge clk) begin
    if (rst) begin
      fblk_q <= 1'b0;
      fpre_q <= 1'b0;
      ffbl_q <= 1'b0;
      fcbl_q <= 1'b0;
      dbk_q  <= 1'b0;
      dbk1_q <= 1'b0;
    end else begin
      dbk1_q <= DS >= 2 && f_isdn;                  // (fis; fkl)
      dbk_q  <= (DS >= 2 && f_isdn) || (DS >= 3 && dbk1_q && !fkd_q);
      fblk_q <= (ex_div && fp_go) || d_go || (div_out && !inj_fall);
      fpre_q <= (fr_at_n & FPRE) != '0;
      ffbl_q <= ffb_d;                              // (fkl) u_ffb below
      fcbl_q <= fcb_d;                              // (fbl) below
    end
  end
  // All of it but the fast op's term is registered as fwq, formed for both
  // cases of this cycle's EX hold: EX keeps its uop (no FP op leaves, ex_c2
  // and ex_fs2 are set) or takes ID's (EX's FP op leaves if it is not killed;
  // ID's controls are predecoded). The hold picks as the last level, so EX's
  // wait is one LUT after registers (it led the queue pop's paths, R63).
  // ex_valid is left out of fwq (EX's controls load with any uop) and ANDed
  // here. With FDL < 4 the WB slot's divider term stays out (wb_blk).
  logic fwq;
  wire  fw_go  = ex_valid && !m_kp && !ex_xcm;         // fp_go where EX advances
  wire  fw_bk  = d_go || (div_out && !inj_fall);       // fblk_q next cycle, no divide leaving EX
  wire  fw_ba  = (ex_div && fw_go) || fw_bk;           // ... a divide in EX leaving
  wire  [FL-1:0] fw_rk = (fr_at >> 1) | ({FL{inj_fall}} & (FL'(1) << (FDL - 2)));   // fr_at next, EX held
  wire  [FL-1:0] fw_ra = fw_rk | ({FL{ex_fma && fw_go && !ex_ffast && !ex_fcvt}} & (FL'(1) << (FL - 1))) |
                                 ({FL{ex_fma && fw_go &&  ex_ffast}} & (FL'(1) << (LS - 1))) |
                                 ({FL{ex_fma && fw_go &&  ex_fcvt}} & (FL'(1) << (CVQ - 1)));
  wire  fw_idl = (fr_at >> 1) == '0 && !div_out && !d_go && (cm_at >> 1) == '0 &&
                 !(ex_valid && (ex_fma || ex_div || (ex_fcmp && (fs_idle || crel))) && !mfp_hold);   // fs_idle next
  // crel next: EX held (no divide or compare leaves) / EX takes ID's uop (EX's divide or compare may leave)
  wire  crel_h = FCR && !fw_bk && (cm_at >> 2) == '0;
  wire  crel_t = FCR && !fw_ba && ((ex_fcmp && fw_go) ? (fr_at >> 2) == '0 : (cm_at >> 2) == '0);
  wire  fwk_h   = (ex_fma && fw_bk) || (ex_div && (fw_bk || (fw_rk & FPRE) != '0)) || (ex_fsw && !fw_idl) ||
                 (ex_fsc && !(fw_idl || crel_h)) ||
                 (ex_fsx && !(ex_valid && ex_fsop != 3'd0 && fs_idle)) || (ex_f2c && !ex_valid) ||
                 (ex_mw && fw_rk[2]);
  wire  fw_n   = (q_pd.ffma && fw_ba) || (q_pd.fdiv && (fw_ba || (fw_ra & FPRE) != '0)) ||
                 (((h_fser && !(FCR && h_fcm) && !q_pd.ifault) || h_rfi || h_mtmsr) && !fw_idl) ||
                 (FCR && h_fcm && !q_pd.ifault && !(fw_idl || crel_t)) || q_pd.ffsx || q_pd.ff2c ||
                 (q_pd.fmw && fw_ra[2]);
  always_ff @(posedge clk) fwq <= ex_hold ? fwk_h : fw_n;
  always_comb
    fp_wait = ex_valid && (fwq || (ex_ffw && ffbl_q) || (ex_fcw && fcbl_q) || (ex_mw && wb_blk) || ex_fbd || ex_fbed || ex_flr != 3'b000 ||
                           (ex_fma && !ex_ffw && !ex_fcw && dbk_q));
  // (fwp / hxp) fp_wait's halves as level-1 cells with ex_valid, where its other terms are constant 0 (FWP): u_fze0
  // reads them (level 2, was 3 through fp_wait~2) and hx_p is one cell of them and fhz_b; otherwise today's RTL
  localparam bit FWP = (FLF < 2) && DBY && (FDL >= 4);
  wire fw_0, fw_1;
  generate if (FWP) begin : g_fwp
    ppc_lut6 #(.M (64'hFFFFFCCC00000000)) u_fw0 (.i ({ex_valid, fwq, ex_ffw, ffbl_q, ex_fbed, 1'b0}), .o (fw_0));
    ppc_lut6 #(.M (64'hFF00202000000000)) u_fw1 (.i ({ex_valid, ex_fcw, fcbl_q, ex_fma, ex_ffw, dbk_q}), .o (fw_1));
    ppc_lut6 #(.M (64'hFFFFFFFFFFFFFFFE)) u_fze0 (.i ({qh_1, qh_2, qh_3, qh_4, fw_0, fw_1}), .o (fhz_e0));
    ppc_lut6 #(.M (64'hFEFEFEFEFEFEFEFE)) u_hxp (.i ({3'd0, fw_0, fw_1, fhz_b}), .o (hx_p));
    // (hxc) u_hxe per slice, from the queue's own fhz_b copy
    ppc_lut6 #(.M (64'hFFFFFFFFFFFFFF00)) u_hxe0 (.i ({fhz_bq, fw_1, fw_0, 3'd0}), .o (hx_es[0]));   // (hxc)
    ppc_lut6 #(.M (64'hFFFFFFFFFFFFFF00)) u_hxe1 (.i ({fhz_bq, fw_1, fw_0, 3'd0}), .o (hx_es[1]));   // (hxc)
    ppc_lut6 #(.M (64'hFFFFFFFFFFFFFF00)) u_hxe2 (.i ({fhz_bq, fw_1, fw_0, 3'd0}), .o (hx_es[2]));   // (hxc)
    ppc_lut6 #(.M (64'hFFFFFFFFFFFFFF00)) u_hxe3 (.i ({fhz_bq, fw_1, fw_0, 3'd0}), .o (hx_es[3]));   // (hxc)
    assign hx_e = hx_es[0];
  end else begin : g_fwp0
    assign fw_0 = fp_wait;
    assign fw_1 = 1'b0;
    ppc_lut6 #(.M (64'hFFFFFFFEFFFFFFFE)) u_fze0 (.i ({1'b0, qh_1, qh_2, qh_3, qh_4, fp_wait}), .o (fhz_e0));
    assign hx_p = fp_wait || (ex_vls && m_rph);
    assign hx_e = hx_p;                                // (hxe)
    assign hx_es = {4{hx_p}};                          // (hxc)
  end endgenerate
`ifdef VERILATOR
  initial if (!FWP || !RPX) $fatal(1, "hxp: the bench builds today's RTL, not fzb / fwp / hxp's cells");
  always_ff @(posedge clk)
    if (!rst && ((fw_0 || fw_1) != fp_wait || hx_p != (fp_wait || (ex_vls && m_rph)) || ex_flr != 3'b000 || ex_fbd || wb_blk))
      $fatal(1, "fwp / hxp: fp_wait's halves, hx_p or the guard's constants");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ex_valid && fwq != ((ex_fma && fblk_q) || (ex_div && (fblk_q || fpre_q)) || (ex_fsw && !fs_idle) ||
                                    (ex_fsc && !(fs_idle || crel)) ||
                                    (ex_fsx && !ex_fs2) || (ex_f2c && !ex_c2) || (ex_mw && fr_at[2])))
      $fatal(1, "fwq against EX's FP wait");
`endif

  // FPSCR: one update a cycle, from the FPU port, a compare in MEM or an FPSCR
  // instruction leaving EX; the waits above keep them apart
  // (FCR: a compare's bits go in by cm_at, alone or merged with a result's)
  wire        fs_ex  = ex_valid && ex_fsop != 3'd0;
  // Two instances of the FPSCR logic: one applies a result's or a compare's
  // flags to fpscr_q, the other forms an FPSCR instruction's result for
  // fs_new_q (below), so EX's instruction fields are not in front of fpscr_q
  fpu_flags_t fs_flags;
  logic [31:0] fs_flg, fs_new;
  logic [3:0]  fs_cr1, fs_crf;
  always_comb begin
    fs_flags = fo_valid ? fo_flags : cm_fl;
    if (fo_valid && cm_go) fs_flags.exc = fo_flags.exc | cm_fl.exc;
  end
  ppc_fpu_fpscr u_fpscr (
    .op (FS_FLAGS), .fpscr_in (fpscr_q), .flags (fs_flags), .fm (8'd0), .frb_lo (32'd0),
    .fld (3'd0), .imm (4'd0), .bitn (5'd0), .fpscr_out (fs_flg), .cr1 (), .crf ()
  );
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && fb_q[31:0] != t_fbq[31:0]) $fatal(1, "fcap: mtfsf's frB word %08X against today's %08X", fb_q[31:0], t_fbq[31:0]);   // (fcap: frb_lo is today's)
`endif
  ppc_fpu_fpscr u_fpscr_x (
    .op (fs_op_t'(ex_fsop)), .fpscr_in (fpscr_q), .flags ('0), .fm (ex_u.insn[24:17]), .frb_lo (fb_q[31:0]),
    .fld (ex_fsfld), .imm (ex_u.insn[15:12]),
    .bitn (ex_u.insn[25:21]), .fpscr_out (fs_new), .cr1 (fs_cr1), .crf (fs_crf)
  );
  // An FPSCR instruction's result is registered in a cycle where the FPSCR
  // is settled (fs_idle: nothing else updates it then) and written from the
  // register as the instruction leaves EX, so the FPSCR logic is not in front
  // of fpscr_q behind EX's late leaving decision; it costs these rare
  // instructions a cycle (ex_fs2)
  logic [31:0] fs_new_q;
  logic [3:0]  fs_cr1_q, fs_crf_q;
  logic        ex_fs2;
  // (fpl) fpscr_q's load with EX's hold last: its enable is a LUT of a result's or a compare's flags
  // (fs_e), an FPSCR instruction in EX that MEM does not kill and that takes no exception (fs_p, from registers
  // and MEM's kill terms, as pg_e is) and the FP copy of EX's hold (f_hold, = ex_hold; as pend_g takes it), in two
  // copies, one for each half of the register. Before, the enable was fp_go's: EX's hold -> ex_adv -> mv_a (36
  // loads, kept) -> fpscr_q~1 -> fpscr_q[7]~2 -> the enables (11-13 loads each, 2.1-2.3 ns); f2_s4 at 100 MHz
  // ex_fma -> fp_wait -> hx_r -> ex_adv -> mv_a -> fpscr_q~1 -> fpscr_q[7]~2 -> fpscr_q[10] ena, 7 levels,
  // -1.051 ns; f2_s3 at 95 MHz m.fld -> ... -> ex_adv -> mv_a -> ... -> fpscr_q[6], -0.563 ns. The value is as
  // it was (a result's or a compare's flags first, else the FPSCR instruction's).
  (* keep = 1 *) wire       fs_e  = fo_valid || cm_go;
  (* keep = 1 *) wire       fs_p  = fs_ex && !m_kp1 && !m_kp2 && !ex_xcm;
  // (fse) fs_en with the hold's register part (fh_r) in the enable's own LUT: a dont_touch cell of fs_e, fs_p,
  // fh_r and fhx, f_hold's other parts (fh_a || fh_b || mis_hold || ser_wait_q || md_wait, a cell of its own). Before,
  // fh_r -> f_hold -> fs_en -> fpscr_q (stk4n_s1: ex_ffw -> fp_wait~1 -> comb~312 -> fh_r -> f_hold (1.92 ns) -> fs_en
  // (70 loads) -> fpscr_q~1 -> fpscr_q, -0.79 ns at 100 MHz, 30 endpoints); now fh_r -> the cell -> fpscr_q~1.
  // f_hold itself stays for its other loads (f_en, pend_g).
  function automatic logic [63:0] fse_mask(input int k);
    for (int n = 0; n < 64; n++)
      fse_mask[n] = (k == 0) ? (n[0] || n[1] || n[2] || n[3] || n[4])          // fhx: the OR of its five inputs
                             : (n[2] || (n[3] && !(n[0] || n[1])));            // fs_en: fs_e || (fs_p && !(fh_r || fhx))
  endfunction
  localparam logic [63:0] FSE_X = fse_mask(0), FSE_E = fse_mask(1);
  wire fhx;
  // (fby) fh_b's halves on their own pins (pin 5 was md_wait's duplicate)
  localparam logic [63:0] FBY_X = LU2 ? 64'hFFFF_FFFF_FFFF_FFFE : 64'hFFFF_FFFE_FFFF_FFFE;
  // (fsw) fhz_b on ser_wait_q's old pin; ser_wait_q goes to the enable cells' fhz_b pin (below), so it is one
  // cell from fpscr_q's enables, not two (k02b: g_msq / sl_tm_q / m.valid / m_rpx -> ser_wait_q -> u_fhx -> u_fse* ->
  // fpscr_q, L4-5, about 60 of fpscr_q's 118 rows). fhz_b is one cell from registers, so it lands at fh_a's level.
  ppc_lut6 #(.M (FBY_X)) u_fhx (.i ({hx_b2c, md_wait, fhz_b, mis_hold, hx_b1, fh_a}), .o (fhx));   // (fsw)
  // (fsc) fpscr_q's enables are the cells themselves. dffeas' ena gates its sclr, so the map put ena = fs_en || rst
  // one LUT after u_fse1 (fpscr_q[30]~0, bits 30-19 and fex_h) and rst || (u_fse0 && !fs_e) after u_fse0 (fpscr_q[2]~1, bits
  // 7-0 and 11-10, which never change under fs_e: FS_FLAGS and the compare keep fs_flg[11:10] / [7:0] = fpscr_q's). Now rst is
  // on the cells' pins: fs_er = fo_valid || cm_go || rst takes fs_e's pin of u_fse0 / u_fse1, and bits 7-0 / 11-10 have their
  // own cell u_fsl = rst || (fs_pq && no hold) with fs_pq = fs_p && !fs_e (fs_exq: fs_ex without fs_e, as fs_ex level 1).
  // Every load is written if (enable) q <= rst ? 0 : d, so ena is the cell and sclr is rst. Out of reset the enables are
  // today's (the low bits' D under fs_e was their own value); in reset each enable is 1 and the bits load 0, as today
  // (rq33_120: fpscr_q's enable rows 121 / -104.9 ns on 4 fits, u_fse -> fpscr_q~ -> ena).
  wire fs_er, fs_exq, fs_enl;
  ppc_lut6 #(.M (64'hFEFE_FEFE_FEFE_FEFE)) u_fsr (.i ({3'd0, rst, cm_go, fo_valid}), .o (fs_er));
  // i = {cm_go, fo_valid, ex_fsop, ex_valid}: ex_valid && ex_fsop != 0 && !fo_valid && !cm_go
  function automatic logic [63:0] fsx_m();
    for (int n = 0; n < 64; n++) fsx_m[n] = n[0] && (n[3:1] != 3'd0) && !n[4] && !n[5];
  endfunction
  ppc_lut6 #(.M (fsx_m())) u_fsx (.i ({cm_go, fo_valid, ex_fsop, ex_valid}), .o (fs_exq));
  (* keep = 1 *) wire fs_pq = fs_exq && !m_kp1 && !m_kp2 && !ex_xcm;
  wire [1:0] fs_en;
  ppc_lut6 #(.M (64'hFFFF0001FFFF0000)) u_fse0 (.i ({fs_p, fs_er, fhx, fhz_e0, fhr_s, ser_wait_q}), .o (fs_en[0]));   // (fsw)
  ppc_lut6 #(.M (64'hFFFF0001FFFF0000)) u_fse1 (.i ({fs_p, fs_er, fhx, fhz_e0, fhr_s, ser_wait_q}), .o (fs_en[1]));   // (fsw)
  // i = {rst, fs_pq, fhx, fhz_e0, fhr_s, fhz_b}: rst, or fs_pq with none of the four hold terms
  ppc_lut6 #(.M (64'hFFFF_FFFF_0001_0000)) u_fsl (.i ({rst, fs_pq, fhx, fhz_e0, fhr_s, ser_wait_q}), .o (fs_enl));   // (fsw)
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && (fs_en != ({2{fs_e}} | {2{fs_p && !f_hold}}) || fhx != (fh_a || fh_b || mis_hold || fhz_b || md_wait)))
      $fatal(1, "fse: fs_en's cells");
  // (fsw) today's four cells from their own pins, and the enables against them every cycle, in reset too
  wire fhx0, fs_enl0; wire [1:0] fs_en0;
  ppc_lut6 #(.M (FBY_X)) u_fhx_t (.i ({hx_b2c, md_wait, ser_wait_q, mis_hold, hx_b1, fh_a}), .o (fhx0));
  ppc_lut6 #(.M (64'hFFFF0001FFFF0000)) u_fse0_t (.i ({fs_p, fs_er, fhx0, fhz_e0, fhr_s, fhz_b}), .o (fs_en0[0]));
  ppc_lut6 #(.M (64'hFFFF0001FFFF0000)) u_fse1_t (.i ({fs_p, fs_er, fhx0, fhz_e0, fhr_s, fhz_b}), .o (fs_en0[1]));
  ppc_lut6 #(.M (64'hFFFF_FFFF_0001_0000)) u_fsl_t (.i ({rst, fs_pq, fhx0, fhz_e0, fhr_s, fhz_b}), .o (fs_enl0));
  int fsw_cv = 0;                                      // cover: an enable cycle decided by ser_wait_q alone
  always_ff @(posedge clk) begin
    if (fs_en != fs_en0 || fs_enl != fs_enl0) $fatal(1, "fsw: fpscr_q enables against today's cells");
    if (!rst && (fs_p || fs_pq) && ser_wait_q && !(fh_a || fh_b || mis_hold || md_wait || fhz_e0 || fhr_s || fhz_b)) fsw_cv <= fsw_cv + 1;
  end
  final $display("fsw cover: FPSCR enable cycles held by ser_wait_q alone %0d", fsw_cv);
`endif
  wire        [31:0] fs_d  = fs_e ? (cm_go ? {fs_flg[31:16], cm_fl.fprf[3:0], fs_flg[11:0]} : fs_flg) : fs_new_q;
  always_ff @(posedge clk) begin
    fs_new_q <= fs_new;
    fs_cr1_q <= fs_cr1;
    fs_crf_q <= fs_crf;
    if (rst) ex_fs2 <= 1'b0;
    else     ex_fs2 <= fs_ex && fs_idle && ex_hold;
    // (fsc) rst on the enables' pins: 0 in reset (603e table 4-9), as before
    if (fs_enl)    fpscr_q[7:0]   <= rst ? 8'd0 : fs_new_q[7:0];
    if (fs_en[0])  fpscr_q[9:8]   <= rst ? 2'd0 : fs_d[9:8];
    if (fs_enl)    fpscr_q[11:10] <= rst ? 2'd0 : fs_new_q[11:10];
    if (fs_en[0])  fpscr_q[15:12] <= rst ? 4'd0 : fs_d[15:12];
    if (fs_en[1])  fpscr_q[31:16] <= rst ? 16'd0 : fs_d[31:16];
    if (fs_en[1])  fex_h          <= rst ? 1'b0 : fs_d[30];     // (fxh) as fpscr_q[30]
  end
`ifdef VERILATOR
  // (fsc) today's register beside the new one, from the same all-zero power-up, every cycle in reset or not; the
  // enables against rst || today's (fs_e || (fs_p && !f_hold)); the low bits' against rst || (fs_p && !fs_e && !f_hold)
  logic [31:0] fsc_r = 32'd0;
  logic        fsc_xh = 1'b0;
  wire  [1:0]  fsc_en = {2{fs_e}} | {2{fs_p && !f_hold}};
  always_ff @(posedge clk) begin
    if (rst)             fsc_r[15:0]  <= 16'd0;
    else if (fsc_en[0])  fsc_r[15:0]  <= fs_d[15:0];
    if (rst)             fsc_r[31:16] <= 16'd0;
    else if (fsc_en[1])  fsc_r[31:16] <= fs_d[31:16];
    if (rst)             fsc_xh <= 1'b0;
    else if (fsc_en[1])  fsc_xh <= fs_d[30];
    if (fpscr_q != fsc_r || fex_h != fsc_xh)
      $fatal(1, "fsc: fpscr_q %h fex_h %b against today's %h %b", fpscr_q, fex_h, fsc_r, fsc_xh);
    if (fs_en != ({2{rst}} | fsc_en) || fs_enl != (rst || (fs_p && !fs_e && !f_hold)) || fs_er != (fs_e || rst) ||
        fs_pq != (fs_p && !fs_e))
      $fatal(1, "fsc: the enables %b %b (rst %b, today's %b)", fs_en, fs_enl, rst, fsc_en);
  end
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (fs_en != {2{(fo_valid || cm_go) || (fs_ex && fp_go)}}))
      $fatal(1, "fpl: fpscr_q's enable %b against %b (fo_valid %b cm_go %b fs_ex %b fp_go %b)", fs_en,
             (fo_valid || cm_go) || (fs_ex && fp_go), fo_valid, cm_go, fs_ex, fp_go);
`endif

  // FP double: step 0's EA, for step 1 after a replay. Not from a step 0 that
  // MEM kills as it leaves EX: when MEM's own step 1 replays, that is the next
  // instruction's, and step 1 resumes from this register
  // (fimm) With RPX an FP double's step 1 never resumes from a replay, so fimm_q is 4 at every read and fea_q,
  // fea4_q and fimm_q go. The case, from the RTL: MEM's step 1 of an FP double with m.rp has m_rpx = 1 (m.rp's D is
  // rp_ok && xl_rp; ex_rpx = cop 0 && !reserve && !cond && !mis_x && !ex_sp1 && !ex_s0ok, all true for an FP double;
  // mx.req = 1 for lfd / stfd with !ex_xcm && !algn; m and m_rpx load on the same !mem_hold). Then kg_b = 0 (it needs
  // !m_rpx), kg_a = sl_done && (sl_dsi_q || sl_tm_q) = sl_flt (m.tch = 0), kg_r = 0 (m.rp means !m.algn; resync is an
  // MMU write, rtm a branch, m_fpxr an fpser op), kg_d = 0 (dcbz only): no kill without a fault, so the replay term
  // below never loads fimm_q for the step 1 that reads it. Any other step 1 it loads for is killed with everything
  // younger, and the FP double behind it comes back from step 0, which loads 4. RPX = 0 keeps today's registers.
  // Checked every cycle under VERILATOR: today's fimm_q (fimm_t) against 4 at every read, and the case's own term.
  logic [31:0] fimm_t;                                 // VERILATOR: today's fimm_q, as a shadow
  generate if (RPX) begin : g_fim4
    always_comb fimm_q = 32'd4;
`ifdef VERILATOR
    always_ff @(posedge clk) begin
      if (ex_adv && ex_fd0 && !m_kp) fea_q <= r_sum;
      fea4_q <= fea_q + 32'd4;
    end
`endif
  end else begin : g_fimr
    always_ff @(posedge clk) begin
      if (ex_adv && ex_fd0 && !m_kp) fea_q <= r_sum;
      fea4_q <= fea_q + 32'd4;
      // step 0's EA + 4 from a replay that resumes at step 1 until the next
      // FP double's step 0 enters EX, then 4 again (step 1 behind it takes EX's
      // sum); nothing here waits on EX's late hold beyond its own enable
      if (fk_a)                                                               fimm_q <= fea4_q;   // (fkd) m_kill && m.rp && !sl_flt && step 1
      else if (!ex_hold && q_pd.fdx && id_s0)                                   fimm_q <= 32'd4;   // (fdq) the entry's fdx
    end
  end endgenerate
`ifdef VERILATOR
  logic m_fdv;                                         // MEM's uop is an FP double's load or store
  always_ff @(posedge clk) begin
    if (rst) m_fdv <= 1'b0;
    else if (!mem_hold) m_fdv <= ex_valid && ex_u.fdbl && (ex_u.fld || ex_u.fst);
    if (m_kp && !wb_hold && m.rp && !sl_flt && m.step == 5'd1) fimm_t <= fea4_q;
    else if (!ex_hold && q_pd.fdx && id_s0)                    fimm_t <= 32'd4;
    if (!rst && id_valid && id_xfea && fimm_q != fimm_t) $fatal(1, "fimm: fimm_q read while today's differs");
    if (RPX && !rst && m.valid && m_fdv && m.rp && m_kp && !sl_flt && m.step == 5'd1)
      $fatal(1, "fimm: an FP double's step 1 killed in MEM without a fault under RPX");
    if (RPX && !rst && ex_valid && ex_u.fdbl && (ex_u.fld || ex_u.fst) && (ex_u.cop != 3'd0 || ex_u.reserve || ex_u.cond || ex_msw || ex_msh || ex_sp1 || ex_fpser))
      $fatal(1, "fimm: an FP double's load or store outside the case");
  end
`endif
`ifdef VERILATOR
  // (fdq) the premise on a valid head, and the old forms as shadows for the empty-queue cycles
  logic [31:0] fimm_old;
  logic        ex_fd0_old;
  longint      fdq_nf = 0, fdq_ne = 0, fdq_cyc = 0;
  always_ff @(posedge clk) begin
    if (!rst && id_valid && id_s0 && q_pd.fdx != (id_u.fdbl && (id_u.fld || id_u.fst))) $fatal(1, "fdq: q_pd.fdx against the decoder");
    if (m_kp && !wb_hold && m.rp && !sl_flt && m.step == 5'd1)           fimm_old <= fea4_q;
    else if (!ex_hold && id_u.fdbl && id_s0 && (id_u.fld || id_u.fst))     fimm_old <= 32'd4;
    if (!rst && !ex_hold) ex_fd0_old <= id_u.fdbl && id_s0 && (id_u.fld || id_u.fst) && !q_pd.ifault;
    fdq_cyc <= fdq_cyc + 1;
    if (fimm_q != fimm_old) fdq_nf <= fdq_nf + 1;
    if (ex_fd0 != ex_fd0_old) fdq_ne <= fdq_ne + 1;
    if (!rst && id_valid && id_xfea && fimm_q != fimm_old) $fatal(1, "fdq: fimm_q read while it differs from today's");
    if (!rst && ex_valid && ex_fd0 != ex_fd0_old) $fatal(1, "fdq: ex_fd0 read while it differs from today's");
  end
  final $display("fdq: %0d cycles; fimm_q differed from today's on %0d, ex_fd0 on %0d (never read: the reads are fatal)",
                 fdq_cyc, fdq_nf, fdq_ne);
`endif
  always_ff @(posedge clk) begin
    if (rst) ex_c2 <= 1'b0;
    else     ex_c2 <= ex_valid && ex_hold;
  end

`ifdef VERILATOR
  // the schedule's invariants, checked in simulation
  always_ff @(posedge clk)
    if (!rst) begin
      if (fo_valid != fr_at[0])          $fatal(1, "FPU result %0d against the schedule %0d", fo_valid, fr_at[0]);
      if (fo_valid && fo_tag != fr_ix[0]) $fatal(1, "FPU result's FPR %0d against the schedule's %0d", fo_tag, fr_ix[0]);
`ifdef R104_CHECK
      // FP operand bypass: a result predicted a single value is one, and a live bypass is the result
      // written now to the operand's FPR (off in the planted-fault runs, as R104's checks)
      if (fo_valid && fr_sv[0] && !fpu_sgl_val(fo_res)) $fatal(1, "FPU result %016X predicted a single value", fo_res);
      for (int p = 0; p < 3; p++)
        if (ex_valid && ex_fbl[p] && !(fo_valid && fo_tag == (p == 0 ? ex_u.insn[20:16] : p == 1 ? ex_u.insn[15:11] : ex_u.insn[10:6])))
          $fatal(1, "FP operand bypass %0d without its result (tag %0d)", p, fo_tag);
      // (kit: the conversion port reads fb_x, so a bypassed conversion has no ex_fbd: k1a's route, this check left behind)
      if (ex_valid && ex_fbd != (!DBY && ex_fma && !ex_ffast && !ex_fcvt && ex_fbl != 3'b000)) $fatal(1, "ex_fbd");
      if (ex_valid && ex_fbd && !f_hold) $fatal(1, "ex_fbd without EX's hold");
      // FEF: an early-forwarded operand is the single unit's R5 now (its write next cycle, a single-unit op's
      // with OE = UE = 0), the uop is a single op of the fast kind, and the selects agree with the bypass's
      for (int p = 0; p < 3; p++) begin
        if (ex_valid && ex_fbe[p] && !(fr_at[1] && fr_sf[1] && fr_ix[1] == (p == 0 ? ex_u.insn[20:16] : p == 1 ? ex_u.insn[15:11] : ex_u.insn[10:6])))
          $fatal(1, "FP early forward %0d without its producer in R5 (fr_at %b fr_sf %b)", p, fr_at, fr_sf);
        if (ex_valid && ex_fbe[p] && !(ex_fma && ex_u.fsgl && ex_u.fop != 4'(FMA_RSQRTE) && ex_u.fop <= 4'(FMA_NMSUB)))
          $fatal(1, "FP early forward into a uop not of the fast kind");
        if (ex_fs[p] != (ex_fbe[p] ? 2'd3 : ex_fbl[p] ? 2'd2 : ex_fbh[p] ? 2'd1 : 2'd0))
          $fatal(1, "ex_fs[%0d] %0d against ex_fbe %b ex_fbl %b ex_fbh %b", p, ex_fs[p], ex_fbe, ex_fbl, ex_fbh);
      end
      if (ex_valid && ex_fbed != (ex_fma && !ex_ffast && ex_fbe != 3'b000)) $fatal(1, "ex_fbed");
      // (FWW) an FPR with a port write still to come is pending
      for (int k = 1; k < FL; k++)
        if (fr_am[k] && !pend[fr_ix[k]]) $fatal(1, "FPR %0d not pending with its port write %0d cycles ahead", fr_ix[k], k);
`endif
      if (fs_idle && !((fr_am == '0) && !div_out && !d_go && cm_at == '0)) $fatal(1, "fs_idle with FP updates outstanding");
      // FCR: a compare leaves with no other compare's bits more than a cycle away, and no divide out; its flags
      // set FPCC (and nothing but FPCC and the compare's exception bits)
      if (ex_fcmp && fp_go && ((cm_at >> 1) != '0 || div_out || d_go)) $fatal(1, "compare released with a compare or divide pending");
      if (ex_fcmp && fp_go && !(F1C ? ms_flags_c.fpcc_we : ms_flags.fpcc_we)) $fatal(1, "compare without FPCC");
      if (fo_valid && fw_wbp)            $fatal(1, "FPR write port: FPU and WB in one cycle");
`ifdef R104_CHECK
      // (FP load write slot; off in the planted-fault runs)
      if (int'(fo_valid) + int'(fw_wbp) + int'(fl_go) > 1) $fatal(1, "FPR write port: the slot and another writer in one cycle");
      if (fl_go && fl_sl && !fpu_sgl_val(fl_val)) $fatal(1, "FP load slot: lfs value %016X not a single value", fl_val);
`endif
      if (int'(fo_valid || cm_go) + int'(fs_ex && fp_go) > 1) $fatal(1, "two FPSCR updates in one cycle: fpu %0d cmp %0d ex %0d (op %0d, m.fpser %0d m_c2 %0d)", fo_valid, cm_go, fs_ex && fp_go, ex_fsop, m.fpser, m_c2);
      if (ex_fma && fp_go && d_inj_req && !inj_q) $fatal(1, "multiply-add issued as the divider asks to hand over");
      if (d_go && d_busy)                $fatal(1, "divider started while busy");
      if (fblk_q != (div_out || d_go))   $fatal(1, "fblk_q");
      if (fpre_q != ((fr_at & FPRE) != '0)) $fatal(1, "fpre_q");
      if (ffbl_q != ((fr_at >> LS) != '0)) $fatal(1, "ffbl_q");
      if (fcbl_q != ((fr_at >> CVQ) != '0)) $fatal(1, "fcbl_q");
      if (ex_fcw != ex_fcvt || (ex_fcvt && (!ex_fma || ex_ffast))) $fatal(1, "ex_fcw / ex_fcvt");
      if (ex_ffw != ex_ffast || (ex_ffast && !ex_fma)) $fatal(1, "ex_ffw");
      // (with a bypassed operand the route is from its predicted single-value bit: fast only where
      // the values allow it, and not always where they do)
      if (ex_valid && ex_fma && !ex_ifault && ex_fbe == 3'b000 && ex_flr == 3'b000 && (ex_fbu ? (ex_ffast && !rt_ref(fma_op_t'(ex_u.fop), ex_u.fsgl, fa_x, fb_x, fc_x))
                                                                : ex_ffast != rt_ref(fma_op_t'(ex_u.fop), ex_u.fsgl, fa_x, fb_x, fc_x)))
        $fatal(1, "fast route %0d for EX's operands", ex_ffast);
      if (rf_na != !fpu_sgl_val(rf_fa) || rf_nb != !fpu_sgl_val(rf_fb) || rf_nc != !fpu_sgl_val(rf_fc))
        $fatal(1, "FPR single-value bit against the value read");
      if (id_valid && {q_pd.ffma, q_pd.fdiv, q_pd.fmsc, q_pd.fmw, q_pd.ffsx, q_pd.ff2c} !=
          ({6{!q_pd.ifault}} & {id_u.funit == 2'd1, id_u.funit == 2'd2, id_u.funit == 2'd3,
                                id_u.funit == 2'd3 && id_u.fpw, id_u.fsop != 3'd0, (!F1C && id_u.fcmp) || (!F1S && id_u.fst && id_u.fsl)}))
        $fatal(1, "FP predecode of %08X against the decoder", q_hi);
      if (id_valid && !q_pd.ifault && id_u.funit == 2'd1 &&
          (q_pd.frq || q_pd.frs) != (id_u.fop == 4'(FMA_RSQRTE) ||
                                     (id_u.fsgl && (id_u.fop == 4'(FMA_ADD) || id_u.fop == 4'(FMA_SUB) ||
                                                    id_u.fop == 4'(FMA_MUL) || id_u.fop == 4'(FMA_MADD) ||
                                                    id_u.fop == 4'(FMA_MSUB) || id_u.fop == 4'(FMA_NMADD) ||
                                                    id_u.fop == 4'(FMA_NMSUB)))))
        $fatal(1, "fast route kind of %08X against the decoder", q_hi);
      if (id_valid && (q_pd.frq || q_pd.frs) && (q_pd.ifault || id_u.funit != 2'd1))
        $fatal(1, "fast route kind of %08X off the multiply-add port", q_hi);
      if (wb_live_q != (wb_isld && !wb_got)) $fatal(1, "wb_live_q");
      if (f_iss && ex_ffast && !f_fast_ok) $fatal(1, "fast op issued against the unit's own check");
      if (f_iss && ex_fcvt && !f_cvt_ok) $fatal(1, "conversion issued against the unit's own check");
      if (id_valid && !q_pd.ifault && q_pd.frc != (id_u.funit == 2'd1 && (id_u.fop == 4'(FMA_RSP) || id_u.fop == 4'(FMA_CTIW) ||
                                                                       id_u.fop == 4'(FMA_CTIWZ))))
        $fatal(1, "conversion kind of %08X against the decoder", q_hi);
      if (f_iss && ex_fbe == 3'b000 && (ex_fbu ? (ex_ffast && !rt_ref(fma_op_t'(ex_u.fop), ex_u.fsgl, fa_x, fb_x, fc_x))
                                     : ex_ffast != rt_ref(fma_op_t'(ex_u.fop), ex_u.fsgl, fa_x, fb_x, fc_x)))
        $fatal(1, "fast route %0d is not for EX's operands", ex_ffast);
    end
`endif

  // results and special-register updates
  //
  // FP integration point: FP loads and stores take the data path below as the
  // integer ones do (translation included; a 64-bit lfd/stfd is two word
  // accesses or a wider port); FP arithmetic joins as another multi-cycle
  // unit beside u_md, its FPR writes on a port of its own; MSR[FP] = 0 gives
  // the FP unavailable exception (0x800, 603e 4.5.8) in EX, where the fetch
  // fault markers and interrupts are taken (ex_xcm).
  // The result in two parts: the ALU's late groups, and everything early (the
  // ALU's early groups, multiply/divide, move-from), from registers through
  // two or three levels. For each operand register, the early part and the
  // capture from ID are muxed first, and the late part joins as the last LUT:
  // op = (ex & late) | (ex ? early : cap), one LUT of six inputs after the
  // rotators' last level and the adder (R23 timing). keep holds Quartus to
  // that split; left to itself it merged the result into a tree three levels
  // deep after the rotators and only then muxed the capture in.
  wire [31:0]                r_late  = r_sum | r_rl | r_rr | r_clz | mf_c0v;
  (* keep = 1 *) wire [31:0] r_mdv   = {32{ex_rsel[7]}} & md_val;
  // (rea) r_early as one fixed cell a bit over its six terms, each its own net (r_mid kept here; r_mdv and mfg_a ..
  // mfg_d are kept above). Left to synthesis the OR was re-cut with its neighbours: on cmb5 (the multiplier's sum moved
  // in front of prod, so r_mdv two levels from its registers instead of behind the sum's carry chain) mfg_a, mfg_b and
  // mfg_c were merged into one LUT in front of r_early, a level deeper for mfg_c (m.mcrf0 -> m_crw -> mfg_c -> comb~609
  // -> r_early -> ... -> g_oxt[20], cmb5_s2's CPU worst, -0.579 ns). Now each term is one LUT from r_early. The same
  // value every cycle; checked under VERILATOR against the OR.
  (* keep = 1 *) wire [31:0] r_midk = r_mid;
  wire [31:0] r_early;
  genvar reb;
  generate
  for (reb = 0; reb < 32; reb = reb + 1) begin : g_rea
    ppc_lut6 #(.M (64'hFFFF_FFFF_FFFF_FFFE)) u_rea (.i ({mfg_d[reb], mfg_c[reb], mfg_b[reb], mfg_a[reb], r_mdv[reb], r_midk[reb]}), .o (r_early[reb]));
  end
  endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && r_early != (r_mid | r_mdv | mfg_a | mfg_b | mfg_c | mfg_d)) $fatal(1, "cmb5 rea: r_early's cells against the OR");
`endif
  // (LU2: the early word, aligned, or zero for a byte it does not give, beside the capture, and EX's own
  // forward off while an operand is reloaded; x_se ... from registers and the queue head, ahead of the data)
  // (ofy) y's, a's and s's capture with three selects, each one dont_touch cell of the operand's terms from
  // registers: EX's early result (e), the early load word's (l: lu2_m and the field's predecode and MEM's write bit),
  // MEM's and WB's forward (m, w), and for y ID's term (y_id); then each bit is one LUT, se ? r_early : base &
  // SB | forward & SF (LU2_FL = 1: a byte the early word gives is 0 here, x_fl in op's last LUT). Before, synthesis
  // chained the select through y_k -> y_pre~0 (33 loads) -> y_pre~18 (22) -> the bit, three levels after y_id (rak_s2
  // -1.024, s6 m_got -> lu2_m -> lu2_ld[3]~1 -> s_pre~1 (34) -> s_pre~2 -> s_pre[10] -> op_s -0.744). x's (id_xz,
  // id_xfea / id_xuea, x_m on id_xzero) stays as it was.
  (* keep = 1 *) wire of_ye = ex_w && qe_e[1];
  (* keep = 1 *) wire of_yl = lu2_m && q_pd.ub && qe_m[1];
  (* keep = 1 *) wire of_ae = ex_w && qe_e[0];
  (* keep = 1 *) wire of_al = lu2_m && q_pd.xs && q_pd.ua && qe_m[0];
  (* keep = 1 *) wire of_se = ex_w && qe_e[3];
  (* keep = 1 *) wire of_sl = lu2_m && q_pd.us && qe_m[3];
  wire y_se_c, y_sb, y_sf, a_se_c, a_sb, a_sf, s_se_c, s_sb, s_sf;
  // (ofy3) MEM's and WB's terms for the select cells as private cells (u_?mc, u_?wc): as kept nets (of_am /
  // of_aw / of_sm / of_sw, y_mq: ofy) the map took them into a_k, s_k and y_kp, a LUT more from m.valid and wb_valid
  // into every forward select than they had before ofy (cmb1_s6: m.valid -> y_mq -> y_kp -> y_fw -> y_pre -> op_c);
  // a cell's output is not adopted. a_k, s_k and y_kp are of the registers again; the select cells keep ofy's depth
  // (two LUTs from m.valid / wb_valid) and m.valid / wb_valid take three loads more each (ofy2 took them directly:
  // seven more each, wb_valid 28 -> 35 in the map, the source of cmb1_s1's worst).
  wire y_mc, y_wc, a_mc, a_wc, s_mc, s_wc;
  ppc_lut6 #(.M (OF_AND)) u_ymc (.i ({qf_m[1], qf_m[1], qf_m[1], qf_m[1], qf_m[1], m.valid}), .o (y_mc));
  ppc_lut6 #(.M (OF_AND)) u_ywc (.i ({qf_w[1], qf_w[1], qf_w[1], qf_w[1], qf_w[1], wb_valid}), .o (y_wc));
  ppc_lut6 #(.M (OF_AND)) u_amc (.i ({qf_m[0], qf_m[0], qf_m[0], qf_m[0], qf_m[0], m.valid}), .o (a_mc));
  ppc_lut6 #(.M (OF_AND)) u_awc (.i ({qf_w[0], qf_w[0], qf_w[0], qf_w[0], qf_w[0], wb_valid}), .o (a_wc));
  ppc_lut6 #(.M (OF_AND)) u_smc (.i ({qf_m[3], qf_m[3], qf_m[3], qf_m[3], qf_m[3], m.valid}), .o (s_mc));
  ppc_lut6 #(.M (OF_AND)) u_swc (.i ({qf_w[3], qf_w[3], qf_w[3], qf_w[3], qf_w[3], wb_valid}), .o (s_wc));
  ppc_lut6 #(.M (OF_YE)) u_yse (.i ({y_wc, y_mc, of_yl, of_ye, y_id, y_id}), .o (y_se_c));
  ppc_lut6 #(.M (OF_YB)) u_ysb (.i ({y_wc, y_mc, of_yl, of_ye, y_id, y_id}), .o (y_sb));
  ppc_lut6 #(.M (OF_YF)) u_ysf (.i ({y_wc, y_mc, of_yl, of_ye, y_id, y_id}), .o (y_sf));
  ppc_lut6 #(.M (OF_SE)) u_ase (.i ({a_wc, a_mc, of_al, of_ae, of_ae, of_ae}), .o (a_se_c));
  ppc_lut6 #(.M (OF_SB)) u_asb (.i ({a_wc, a_mc, of_al, of_ae, of_ae, of_ae}), .o (a_sb));
  ppc_lut6 #(.M (OF_SF)) u_asf (.i ({a_wc, a_mc, of_al, of_ae, of_ae, of_ae}), .o (a_sf));
  ppc_lut6 #(.M (OF_SE)) u_sse (.i ({s_wc, s_mc, of_sl, of_se, of_se, of_se}), .o (s_se_c));
  ppc_lut6 #(.M (OF_SB)) u_ssb (.i ({s_wc, s_mc, of_sl, of_se, of_se, of_se}), .o (s_sb));
  ppc_lut6 #(.M (OF_SF)) u_ssf (.i ({s_wc, s_mc, of_sl, of_se, of_se, of_se}), .o (s_sf));
  wire        x_se = x_ex, y_se = y_se_c, a_se = a_se_c, s_se = s_se_c;   // (R140: a reload chooses at op_*)
  (* keep = 1 *) logic [31:0] x_pre, y_pre, a_pre, s_pre;
  logic [31:0] x_fl, y_fl, a_fl, s_fl;
  always_comb
    for (int b = 0; b < 32; b++) begin
      x_pre[b] = x_se ? r_early[b] : x_le[b/8 ^ 3] ? (LU2_FL ? 1'b0 : e_al[b]) : x_lz[b/8 ^ 3] ? 1'b0 : x_cap[b];
      if (LU2_FL) begin
        y_pre[b] = y_se ? r_early[b] : (y_sb && y_b[b]) || (y_sf && y_fw[b]);
        a_pre[b] = a_se ? r_early[b] : (a_sb && a_b[b]) || (a_sf && a_fw[b]);
        s_pre[b] = s_se ? r_early[b] : (s_sb && s_b[b]) || (s_sf && s_fw[b]);
      end else begin
        y_pre[b] = y_ex ? r_early[b] : y_le[b/8 ^ 3] ? e_al[b] : y_lz[b/8 ^ 3] ? 1'b0 : y_cap[b];
        a_pre[b] = a_ex ? r_early[b] : a_le[b/8 ^ 3] ? e_al[b] : a_lz[b/8 ^ 3] ? 1'b0 : a_cap[b];
        s_pre[b] = s_ex ? r_early[b] : s_le[b/8 ^ 3] ? e_al[b] : s_lz[b/8 ^ 3] ? 1'b0 : s_cap[b];
      end
      // (LU2_FL: the early word's bits, gated, for the last LUT)
      x_fl[b] = LU2_FL && x_le[b/8 ^ 3] && e_al[b];
      y_fl[b] = LU2_FL && y_le[b/8 ^ 3] && e_al[b];
      a_fl[b] = LU2_FL && a_le[b/8 ^ 3] && e_al[b];
      s_fl[b] = LU2_FL && s_le[b/8 ^ 3] && e_al[b];
    end
`ifdef VERILATOR
  // (ofy) the selects and the captures against today's
  logic [31:0] yo_pre, ao_pre, so_pre;
  always_comb
    for (int b = 0; b < 32; b++) begin
      yo_pre[b] = y_ex ? r_early[b] : y_le[b/8 ^ 3] ? (LU2_FL ? 1'b0 : e_al[b]) : y_lz[b/8 ^ 3] ? 1'b0 : y_cap[b];
      ao_pre[b] = a_ex ? r_early[b] : a_le[b/8 ^ 3] ? (LU2_FL ? 1'b0 : e_al[b]) : a_lz[b/8 ^ 3] ? 1'b0 : a_cap[b];
      so_pre[b] = s_ex ? r_early[b] : s_le[b/8 ^ 3] ? (LU2_FL ? 1'b0 : e_al[b]) : s_lz[b/8 ^ 3] ? 1'b0 : s_cap[b];
    end
  always_ff @(posedge clk)
    if (!rst && (y_pre != yo_pre || a_pre != ao_pre || s_pre != so_pre || y_id != id_yreg ||
                 {y_se_c, a_se_c, s_se_c} != {y_ex, a_ex, s_ex}))
      $fatal(1, "ofy: the operand captures' selects against today's");
`endif

  mem_t mx;
  // (ctk3) MEM's CTR and LR writes and the SPR value (mx.ctr_we / ctr / ctr1, mx.lr_we / lr, mx.sprv, mx.hcfi)
  // from op kinds registered with ex_u in ID, taken from the queue head's predecoded fields (registers: q_pd.w_ctr,
  // w_lr, w_spr, spr_idx, mf_sel, pop) and the raw word's opcode bit 2 (q_hi[28]: 1 for opcode 31, mtspr; 0 for 16, 18
  // and 19, the branches), not from ex_u.op's compares. cmb2_s1's worst: ex_u.op -> Equal538 x2 -> mx.ctr_we -> mx.ctr
  // (35 loads, a 5.0 ns hop) -> m.ctr, -1.007 ns; its m.sprv rows the same compare, -0.354 (25 endpoints). ctk / ctk2
  // (round 6) took the kinds from id_opf, the decoder's op behind its overrides (h_fpa's fp_ok, dcbi's privilege), and
  // put id_opf's bits 6 -> 19 loads and the kinds' D a LUT deeper (stk8_s5's worst at slow -40): these read none of it.
  // id_s0 in each kind keeps it equal to the op's case every cycle (id_opf is OP_ADD off step 0).
  logic ex_kbc, ex_kmc, ex_klb, ex_klm, ex_ksb, ex_kss, ex_kh0;
  logic [32:0] ctk_case;
  logic [32:0] ctk_lr_case;
  logic [33:0] ctk_sp_case;
`ifdef VERILATOR
  logic ctk_ck;                                        // EX has loaded a uop since reset
  always_ff @(posedge clk) if (rst) ctk_ck <= 1'b0; else if (!ex_hold) ctk_ck <= 1'b1;
  logic ctk_we_case;
  always_ff @(posedge clk)
    if (!rst && ctk_ck && {ctk_we_case, ctk_case} != {mx.ctr_we, mx.ctr1, mx.ctr})
      $fatal(1, "ctk3: MEM's CTR write by kinds against the op's case");
  always_ff @(posedge clk)
    if (!rst && ctk_ck && ctk_lr_case != {mx.lr_we, mx.lr})
      $fatal(1, "ctk3: MEM's LR write by kinds against the op's case");
  always_ff @(posedge clk)
    if (!rst && ctk_ck && ctk_sp_case != {mx.hcfi, mx.sprv})
      $fatal(1, "ctk3: MEM's SPR value by kinds against the op's case");
  always_ff @(posedge clk)
    if (!rst && ctk_ck && {ex_kbc, ex_kmc, ex_klb, ex_klm, ex_ksb, ex_kss, ex_kh0} !=
        {ex_u.op == OP_BRANCH && ex_u.bkind != BR_B && ex_u.bkind != BR_BCCTR && !ex_u.bo[2],
         ex_u.op == OP_MTSPR && ex_u.spr == 10'd9, ex_u.op == OP_BRANCH && ex_u.lk, ex_u.op == OP_MTSPR && ex_u.spr == 10'd8,
         ex_u.op == OP_BRANCH,
         (ex_u.op == OP_MTSPR && ex_u.spr != 10'd1 && ex_u.spr != 10'd8 && ex_u.spr != 10'd9) || ex_u.op == OP_MTSR,
         ex_u.op == OP_MTSPR && ex_u.spr != 10'd1 && ex_u.spr != 10'd8 && ex_u.spr != 10'd9 && ex_u.spr != 10'd22 &&
         ex_u.spr != 10'd284 && ex_u.spr != 10'd285 && ex_spr_idx == 6'd9})
      $fatal(1, "ctk3: the kinds against ex_u");
`endif
  // (mcr) the integer CR mask (the case on ex_u.op below) from op kinds registered with ex_u in ID (ex_k*: ex_u
  // loads only there), so it is two LUTs from registers: on ex_u.op it was the op decode (Equal523 -> Equal256 ->
  // WideNor4, 22 loads, a 3.14 ns hop) and then the mask's bits (rak_s5: ex_u.op[3] -> Equal523~0 -> Equal256~0 ->
  // WideNor4 -> mx.crm[19]~0 -> mx.crm[27]~34 -> mx.crm[25]~37 -> mf4o, 7 LUTs, -0.637 ns; 46 endpoints on s5)
  logic ex_kf, ex_kb, ex_kt, ex_k0;                    // a whole field (crf): cmp, cmpl, mcrf, mcrxr; a bit (crbd):
                                                       // crand ...; mtcrf (crm); CR0 by stwcx. or Rc
  logic [31:0] crm_k, crm_case;
`ifdef VERILATOR
  logic mcr_ck;                                        // EX has loaded a uop since reset
  always_ff @(posedge clk) if (rst) mcr_ck <= 1'b0; else if (!ex_hold) mcr_ck <= 1'b1;
  always_ff @(posedge clk) if (!rst && mcr_ck && crm_k != crm_case) $fatal(1, "mcr: crm_k %08X against the case's %08X", crm_k, crm_case);
  always_ff @(posedge clk)
    if (!rst && mcr_ck && {ex_kf, ex_kb, ex_kt} != {ex_u.op == OP_CMP || ex_u.op == OP_CMPL || (ex_u.op == OP_CRLOG && ex_u.insn[10:1] == 10'd0) ||
                                                     ex_u.op == OP_MCRXR, ex_u.op == OP_CRLOG && ex_u.insn[10:1] != 10'd0, ex_u.op == OP_MTCRF})
      $fatal(1, "mcr2: the kinds against ex_u");
`endif
  always_comb begin
    crm_k = 32'd0;
    if (ex_k0) crm_k[31:28] = 4'hF;
    if (ex_kf) crm_k[5'd31 - {ex_u.crf, 2'b00} -: 4] = 4'hF;
    if (ex_kb) crm_k[5'd31 - ex_u.crbd] = 1'b1;
    if (ex_kt) for (int f = 0; f < 8; f++) crm_k[31 - 4*f -: 4] = {4{ex_u.crm[7 - f]}};
  end
  // FP CR writes: a compare's field (as cmp's), mcrfs's field, CR1 for Rc = 1
  // (an arithmetic op's CR1 MEM fills in, m.fcr1)
  logic [31:0] fp_crv, fp_crm;
  always_comb begin
    fp_crv = 32'd0;
    fp_crm = 32'd0;
    if (ex_fcmp || ex_fsop == 3'(FS_MCRFS)) fp_crm[5'd31 - {ex_u.crf, 2'b00} -: 4] = 4'hF;
    if (ex_fsop == 3'(FS_MCRFS))            fp_crv[5'd31 - {ex_u.crf, 2'b00} -: 4] = fs_crf_q;
    if (ex_frc) begin
      fp_crm[27:24] = 4'hF;
      fp_crv[27:24] = fs_ex ? fs_cr1_q : fpscr_q[31:28];
    end
  end
  // CR values written, without the CR logic op's bit (cr_f), and that bit
  // (cr_lb): for mx.cra / mx.crb
  // Formed for both values of MEM's zero detect, as the branch's decision
  // (cra_z0 / cra_z1 above), m_z choosing last: a CR logic op reading CR0
  // from an Rc producer in MEM had the zero detect in front of its crop
  // lookup (a round-2 uncached full build, m.result into m.cr)
  wire         cna_z0 = ex_cra_s[0] ? m_cr0z0[2'd3 - ex_u.crba[1:0]] : cr_an;
  wire         cna_z1 = ex_cra_s[0] ? m_cr0z1[2'd3 - ex_u.crba[1:0]] : cr_an;
  wire         cnb_z0 = ex_crb_s[0] ? m_cr0z0[2'd3 - ex_u.crbb[1:0]] : cr_bn;
  wire         cnb_z1 = ex_crb_s[0] ? m_cr0z1[2'd3 - ex_u.crbb[1:0]] : cr_bn;
  wire         clb_z0 = ex_u.crop[{cna_z0, cnb_z0}];
  wire         clb_z1 = ex_u.crop[{cna_z1, cnb_z1}];
  // (crl, L1-L4) the operands' selects and the crop lookups as fixed cells, today's priority exactly (tools/crl24b.py):
  // L1 g = cmpv[3 - crb], f = crf4[3 - crb], t = s4 ? mtc : ex_cr; L2 v = s2 ? crlb : s3 ? f : t, w0 / w1 = s0 ? m_cr0z0 / z1[3 - crb]
  // : g; L3 X_z0 / X_z1 = (s0 || s1) ? w0 / w1 : v (= cna / cnb); L4 lb0 / lb1 = crop[{a_z, b_z}] (= clb_z0 / clb_z1). Today
  // the select ran Mux76 -> cna_z0 -> cna_z1 -> Mux99 -> mx.crlb~0 (rqo3_s7 -0.801 into m.cr)
  logic cla_g, cla_f, cla_t, cla_v, cla_w0, cla_w1, cla_z0, cla_z1;
  logic clb_g, clb_f, clb_t, clb_v, clb_w0, clb_w1, clb_z0c, clb_z1c;
  logic crl_lb0, crl_lb1;
  ppc_lut6 #(.M (64'hAAAACCCCF0F0FF00)) u_clag  (.i ({ex_u.crba[1:0], m.cmpv[3], m.cmpv[2], m.cmpv[1], m.cmpv[0]}), .o (cla_g));
  ppc_lut6 #(.M (64'hAAAACCCCF0F0FF00)) u_claf  (.i ({ex_u.crba[1:0], m.crf4[3], m.crf4[2], m.crf4[1], m.crf4[0]}), .o (cla_f));
  ppc_lut6 #(.M (64'hCACACACACACACACA)) u_clat  (.i ({3'b000, ex_cra_s[4], m.mtca, ex_cra}), .o (cla_t));
  ppc_lut6 #(.M (64'hFFFF0000F0AAF0AA)) u_clav  (.i ({ex_cra_s[2], m.crlb, ex_cra_s[3], cla_f, cla_t, cla_t}), .o (cla_v));
  ppc_lut6 #(.M (64'hCC000FF0AAAAAAAA)) u_claw0 (.i ({ex_cra_s[0], ex_u.crba[1:0], m.result[31], m.xer[31], cla_g}), .o (cla_w0));
  ppc_lut6 #(.M (64'hCCFF00F0AAAAAAAA)) u_claw1 (.i ({ex_cra_s[0], ex_u.crba[1:0], m.result[31], m.xer[31], cla_g}), .o (cla_w1));
  ppc_lut6 #(.M (64'hFF00FF00FF00AAAA)) u_claz0 (.i ({ex_cra_s[0], ex_cra_s[1], cla_w0, cla_v, cla_v, cla_v}), .o (cla_z0));
  ppc_lut6 #(.M (64'hFF00FF00FF00AAAA)) u_claz1 (.i ({ex_cra_s[0], ex_cra_s[1], cla_w1, cla_v, cla_v, cla_v}), .o (cla_z1));
  ppc_lut6 #(.M (64'hAAAACCCCF0F0FF00)) u_clbg  (.i ({ex_u.crbb[1:0], m.cmpv[3], m.cmpv[2], m.cmpv[1], m.cmpv[0]}), .o (clb_g));
  ppc_lut6 #(.M (64'hAAAACCCCF0F0FF00)) u_clbf  (.i ({ex_u.crbb[1:0], m.crf4[3], m.crf4[2], m.crf4[1], m.crf4[0]}), .o (clb_f));
  ppc_lut6 #(.M (64'hCACACACACACACACA)) u_clbt  (.i ({3'b000, ex_crb_s[4], m.mtcb, ex_crb}), .o (clb_t));
  ppc_lut6 #(.M (64'hFFFF0000F0AAF0AA)) u_clbv  (.i ({ex_crb_s[2], m.crlb, ex_crb_s[3], clb_f, clb_t, clb_t}), .o (clb_v));
  ppc_lut6 #(.M (64'hCC000FF0AAAAAAAA)) u_clbw0 (.i ({ex_crb_s[0], ex_u.crbb[1:0], m.result[31], m.xer[31], clb_g}), .o (clb_w0));
  ppc_lut6 #(.M (64'hCCFF00F0AAAAAAAA)) u_clbw1 (.i ({ex_crb_s[0], ex_u.crbb[1:0], m.result[31], m.xer[31], clb_g}), .o (clb_w1));
  ppc_lut6 #(.M (64'hFF00FF00FF00AAAA)) u_clbz0 (.i ({ex_crb_s[0], ex_crb_s[1], clb_w0, clb_v, clb_v, clb_v}), .o (clb_z0c));
  ppc_lut6 #(.M (64'hFF00FF00FF00AAAA)) u_clbz1 (.i ({ex_crb_s[0], ex_crb_s[1], clb_w1, clb_v, clb_v, clb_v}), .o (clb_z1c));
  ppc_lut6 #(.M (64'hFEDCBA9876543210)) u_crl0 (.i ({ex_u.crop[3], ex_u.crop[2], ex_u.crop[1], ex_u.crop[0], cla_z0, clb_z0c}), .o (crl_lb0));
  ppc_lut6 #(.M (64'hFEDCBA9876543210)) u_crl1 (.i ({ex_u.crop[3], ex_u.crop[2], ex_u.crop[1], ex_u.crop[0], cla_z1, clb_z1c}), .o (crl_lb1));
  wire         cr_lb = m_z ? crl_lb1 : crl_lb0;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && cr_lb != ex_u.crop[{cr_a, cr_b}]) $fatal(1, "cr_lb by m_z against crop");
  always_ff @(posedge clk)
    if (!rst && ({cla_z0, cla_z1, clb_z0c, clb_z1c, crl_lb0, crl_lb1} != {cna_z0, cna_z1, cnb_z0, cnb_z1, clb_z0, clb_z1} ||
                 {cla_g, clb_g, cla_f, clb_f} != {m.cmpv[2'd3 - ex_u.crba[1:0]], m.cmpv[2'd3 - ex_u.crbb[1:0]],
                                                  m.crf4[2'd3 - ex_u.crba[1:0]], m.crf4[2'd3 - ex_u.crbb[1:0]]}))
      $fatal(1, "crl: the operand and crop cells against today's selects");
`endif
  // (mcf) mcrf's field into m.cr as fixed cells: cin = cr_in_n a bit (L2, m_crw L1), lo / hi = the 4:1 by
  // crf_src[1:0] of field bit i of sources 0-3 / 4-7 (L3), m.cr[b]'s D = (mf_f && (src[2] ? hi : lo)) || mx.cr[b] (L4; mx.cr
  // without mcrf's arm). Was 8 levels (rq10 s3: m.cmpv -> m_crn -> Mux97 -> mx.cr -> m.cr, -0.635)
  wire [31:0] mcf_cin, mcf_cr;
`ifdef VERILATOR
  wire [31:0] s1_mcin = ({32{fs_cr}} & m.crm & s1_mcrw) | (~({32{fs_cr}} & m.crm) & sh_cr);   // (s1) u_c from the shadow
`endif
  wire [3:0]  mcf_lo, mcf_hi;
  wire [7:0]  mcf_f;
  wire        mcf_op = ex_u.op == OP_CRLOG && ex_u.insn[10:1] == 10'd0;   // mcrf (the case arm's condition)
  genvar mfb_, mfi_, mfg_;
  generate
    for (mfb_ = 0; mfb_ < 32; mfb_ = mfb_ + 1) begin : g_mcin
      ppc_lut6 #(.M (64'hFF00F0F0F0F0F0F0)) u_c (.i ({fs_cr, m.crm[mfb_], m_crw[mfb_], cr_q[mfb_], 2'b00}), .o (mcf_cin[mfb_]));
    end
    for (mfi_ = 0; mfi_ < 4; mfi_ = mfi_ + 1) begin : g_mcs
      ppc_lut6 #(.M (64'hFF00F0F0CCCCAAAA)) u_lo (.i ({ex_u.crf_src[1], ex_u.crf_src[0], mcf_cin[19 - mfi_], mcf_cin[23 - mfi_],
                                        mcf_cin[27 - mfi_], mcf_cin[31 - mfi_]}), .o (mcf_lo[mfi_]));
      ppc_lut6 #(.M (64'hFF00F0F0CCCCAAAA)) u_hi (.i ({ex_u.crf_src[1], ex_u.crf_src[0], mcf_cin[3 - mfi_], mcf_cin[7 - mfi_],
                                        mcf_cin[11 - mfi_], mcf_cin[15 - mfi_]}), .o (mcf_hi[mfi_]));
    end
    for (mfg_ = 0; mfg_ < 8; mfg_ = mfg_ + 1) begin : g_mcf
      assign mcf_f[mfg_] = mcf_op && {29'd0, ex_u.crf} == mfg_;
    end
    for (mfb_ = 0; mfb_ < 32; mfb_ = mfb_ + 1) begin : g_mcr
      ppc_lut6 #(.M (64'hFFCCFCFCCCCCCCCC)) u_r (.i ({mcf_f[(31 - mfb_) / 4], ex_u.crf_src[2], mcf_hi[(31 - mfb_) % 4], mcf_lo[(31 - mfb_) % 4],
                                      mx.cr[mfb_], 1'b0}), .o (mcf_cr[mfb_]));
    end
  endgenerate
`ifdef VERILATOR
  logic [31:0] mcf_today;
  always_comb begin
    mcf_today = mx.cr;
    if (mcf_op) mcf_today[5'd31 - {ex_u.crf, 2'b00} -: 4] = mx.cr[5'd31 - {ex_u.crf, 2'b00} -: 4] |
                                                          cr_in_n[5'd31 - {ex_u.crf_src, 2'b00} -: 4];   // today: cr_n | fp_crv
  end
  always_ff @(posedge clk) if (!rst && (mcf_cr != mcf_today || mcf_cin != cr_in_n)) $fatal(1, "mcf: m.cr's cells against today's mx.cr");
`endif
  // (unc: placed after mx's declaration; Quartus 17 rejects mx.cmpv before it: elab rq16 Error 10733)
  // (unc) m.cmpv[0] (UN) as one cell of the integer compare's bit, ex_fcmp and the operands' NaN selects (u_fmisc
  // CLI = 1: ms_cr_c[0] = cl_am.nan | cl_bm.nan = nan_s[0] | nan_s[1]); was u_csb -> cr_c[0] -> mx.cmpv[0] (rq11b s5 -0.664)
  wire unc_d;
  wire unc_ic = (ex_u.op == OP_CMP || ex_u.op == OP_CMPL) && alu_cmp[0];
  generate if (F1C) begin : g_unc
    ppc_lut6 #(.M (64'hFFE0FFE0FFE0FFE0)) u_unc (.i ({2'b00, unc_ic, ex_fcmp, nan_s[0], nan_s[1]}), .o (unc_d));
  end else begin : g_unc0
    assign unc_d = mx.cmpv[0];
  end endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && unc_d != mx.cmpv[0]) $fatal(1, "unc: m.cmpv[0]'s cell against mx.cmpv[0]");
`endif
  logic [3:0]  cr_f4;
  always_comb begin
    cr_f4 = 4'd0;
    case (ex_u.op)
      OP_CRLOG: cr_f4 = cr_in_n[5'd31 - {ex_u.crf_src, 2'b00} -: 4];    // mcrf (a bit op takes cr_lb)
      OP_MCRXR: cr_f4 = xer_in[31:28];
      OP_STORE: cr_f4 = {2'b00, res_in, xer_in[31]};                   // stwcx.: CR0
      default: ;
    endcase
    if (ex_fsop == 3'(FS_MCRFS)) cr_f4 = fs_crf_q;
    else if (ex_frc)             cr_f4 = fs_ex ? fs_cr1_q : fpscr_q[31:28];
  end
  logic [3:0]  c0;
  logic [31:0] res, xer_n, cr_n, msk;
  logic        so_n;
  always_comb begin
    msk        = 32'd0;
    mx         = '0;
    mx.valid   = ex_valid;
    mx.pc      = ex_u.pc;
    mx.insn    = ex_u.insn;
    mx.last    = ex_u.last;
    mx.rd      = ex_u.rd;
    mx.rd_we   = ex_u.rd_we;
    mx.is_load = is_ld;
    mx.req     = is_ld || (is_st && st_ok);
    mx.msize   = ex_u.msize;
    mx.boff    = boff;
    mx.sp0     = mis_hold;
    mx.sp1     = ex_sp1 && is_ld;
    mx.algd4   = ex_lsm;
    if (mis_hold) begin
      mx.rd_we = 1'b0;                                   // (an update store writes rA from the second)
      mx.last  = 1'b0;
    end
    mx.msigned = ex_u.msigned;
    mx.brev    = ex_u.brev;
    mx.spr     = ex_spr_idx;

    xer_n = xer_in;
    cr_n  = 32'd0;                                       // values of the bits written (mx.crm)
    mx.crm = 32'd0;

    // one-hot result select, registered in decode (R23 timing); the update
    // form of a store writes its EA (the sum) to rA. The ALU's groups and the
    // move-from value come gated; only multiply/divide is gated here.
    res = r_late | r_early;

    // XER: carry, overflow, summary overflow
    if (ex_u.set_ca) xer_n[29] = alu_ca;
    if (ex_u.oe) begin
      xer_n[30] = (ex_u.op == OP_MUL || ex_u.op == OP_DIV || ex_u.op == OP_DIVU) ? md_ovv : alu_ov;
      if (xer_n[30]) xer_n[31] = 1'b1;
    end
    so_n = xer_n[31];
    mx.xer_we = ex_u.set_ca || ex_u.oe;

    // CR
    c0 = 4'd0;
    if (ex_u.rc) begin
      mx.rc0   = 1'b1;                                   // CR0 formed in MEM (m_cr)
      mx.crm[31:28] = 4'hF;
      mx.cr_we = 1'b1;
    end
    case (ex_u.op)
      OP_CMP, OP_CMPL: begin
        mx.cmp_we = 1'b1;                                // field inserted in MEM (m_cr)
        mx.crm[5'd31 - {ex_u.crf, 2'b00} -: 4] = 4'hF;
        mx.cmpv   = alu_cmp;
        mx.crf    = ex_u.crf;
        mx.cr_we  = 1'b1;
      end
      OP_CRLOG: begin
        if (ex_u.insn[10:1] == 10'd0)                        // mcrf
          begin
            // CR0 from an Rc producer one step ahead is taken in MEM, from the
            // committed CR, where that producer is by then: its zero detect
            // stays off EX's path
            // (mcf) the moved field enters m.cr in its own cells (mcf_cr, below), not through cr_n
            mx.mcrf0 = ex_mcrf0;
            mx.crm[5'd31 - {ex_u.crf, 2'b00} -: 4] = 4'hF;
          end
        else
          begin
            cr_n[5'd31 - ex_u.crbd]   = cr_lb;
            mx.crm[5'd31 - ex_u.crbd] = 1'b1;
          end
        mx.cr_we = 1'b1;
      end
      OP_MTCRF: begin
        for (int f = 0; f < 8; f++) msk[31 - 4*f -: 4] = {4{ex_u.crm[7 - f]}};
        cr_n   = s_val;
        mx.crm = msk;
        mx.cr_we = 1'b1;
      end
      OP_MCRXR: begin
        cr_n[5'd31 - {ex_u.crf, 2'b00} -: 4]   = xer_in[31:28];
        mx.crm[5'd31 - {ex_u.crf, 2'b00} -: 4] = 4'hF;
        xer_n[31:28] = 4'd0;
        mx.cr_we = 1'b1;
        mx.xer_we = 1'b1;
      end
      OP_STORE: if (ex_u.cond) begin                       // stwcx.
        cr_n[31:28]   = {2'b00, res_in, xer_in[31]};
        mx.crm[31:28] = 4'hF;
        mx.cr_we = 1'b1;
      end
      default: ;
    endcase

    // floating point: a compare's field like cmp's (its value from the small
    // unit, in EX's second cycle); mcrfs's field; CR1 for Rc = 1, known here
    // except for an arithmetic op, whose CR1 MEM fills in (m.fcr1)
    mx.fpw    = ex_fpw && (ex_misc || is_ld);              // the WB writers: small unit, FP loads
    mx.fsl    = ex_u.fsl;
    mx.fhi    = ex_u.fhi && ex_fd0;
    mx.fscmp  = ex_fcmp;
    // (F1C: a compare's flags from the early form; the other small-unit ops set only wr, so their flags are that bit,
    // and the unit's registered compare outcome has no reader left)
    mx.fflags = (F1C && ex_fcmp) ? ms_flags_c : ms_flags;
    if (F1C && !ex_fcmp) begin
      mx.fflags    = '0;
      mx.fflags.wr = ms_flags.wr;
    end
    mx.fpser  = ex_fpser;
    mx.fcr1   = ex_frc && (ex_fma || ex_div);
    mx.fsx    = fs_ex;
    mx.fany   = ex_fma || ex_div || ex_fcmp || fs_ex;
    // The FP CR values come from registers and are ORed in, not muxed after
    // the integer ones: cr_n's CR-logic bit and cmp's field are behind EX's
    // zero detect and compare (R27)
    mx.cmp_we = mx.cmp_we || ex_fcmp;
    mx.cmpv   = mx.cmpv | ({4{ex_fcmp}} & (F1C ? ms_cr_c : ms_cr));
    mx.crf    = ex_u.crf;
    crm_case  = mx.crm;                                  // (for the check)
    mx.crm    = crm_k | fp_crm;                         // (mcr: crm_k = the case's mx.crm, checked below)
    mx.cr_we  = mx.cr_we || fp_crm != 32'd0;
    cr_n      = cr_n | fp_crv;

    mx.result = res | ({32{ex_mfsr}} & fsr);             // mfsr(in): the sum is zero
    mx.cr     = cr_n;
    mx.xer    = xer_n & XER_MASK;
    mx.lr     = lr_in;
    mx.ctr    = ctr_in;
    mx.ctr1   = ctr1_in;
    mx.msr    = msr_q;

    // branch side effects. A bclr / bcctr the BTB predicted (ex_pred: the
    // static rule never predicts them) that is taken to another target than
    // the prediction's refetches from MEM (mx.rtm), from its target in sprv
    if (ex_u.op == OP_BRANCH) begin
      mx.sprv = br_target;
      mx.rtm  = BTB && ex_pred && (ex_u.bkind == BR_BCLR || ex_u.bkind == BR_BCCTR) && br_taken && !rt_eq;
      if (ex_u.lk) begin mx.lr = ex_u.pc + 32'd4; mx.lr_we = 1'b1; end
      if (ex_u.bkind != BR_B && ex_u.bkind != BR_BCCTR && !bo_noctr) begin
        mx.ctr = ctr_dec; mx.ctr1 = (ctr_in == 32'd2); mx.ctr_we = 1'b1;
      end
    end

    // mtspr
    if (ex_u.op == OP_MTSPR) begin
      case (ex_u.spr)
        10'd1:   begin mx.xer = s_val & XER_MASK; mx.xer_we = 1'b1; end
        10'd8:   begin mx.lr  = s_val;           mx.lr_we  = 1'b1; end
        10'd9:   begin mx.ctr = s_val;           mx.ctr1 = (s_val == 32'd1); mx.ctr_we = 1'b1; end
        10'd22:  begin mx.dec_we = 1'b1;         mx.sprv = s_val; end
        10'd284: begin mx.tb_we  = 1'b1;         mx.sprv = s_val; mx.tbu = 1'b0; end
        10'd285: begin mx.tb_we  = 1'b1;         mx.sprv = s_val; mx.tbu = 1'b1; end
        // HID0: ICFI and DCFI read 0 (table 2-2); as written they go in hcfi
        default: begin mx.spr_we = ex_w_spr;     mx.sprv = (ex_spr_idx == 6'd9) ? (s_val & ~32'h0000_0C00) : s_val;
                       mx.hcfi = {2{ex_spr_idx == 6'd9}} & s_val[11:10]; end
      endcase
    end
    // The new MSR's value follows from the opcode alone; only its write enable
    // waits on a trap's compare (R23 timing).
    // (by kinds registered in ID, not the opcode compare: R23 timing)
    if (ex_kmsr[0])      mx.msr = s_val & MSR_MASK;                                   // mtmsr
    else if (ex_kmsr[1]) mx.msr = (srr1_in & SRR1_KEEP) | (msr_q & 32'h0001_0000);    // rfi
    else if (ex_kmsr[2]) mx.msr = (msr_q & ~32'h0006_EF33) | {31'd0, msr_q[MSR_ILE]}; // sc, program
    if (ex_u.op == OP_MTMSR) mx.msr_we = 1'b1;

    // reservation
    mx.res_set = ex_u.reserve;
    mx.res_clr = ex_u.cond;

    // exceptions: sc and program (illegal, trap); rfi restores MSR
    // SRR0/SRR1 values do not depend on whether the trap fires; only `exc` does,
    // so they are not held behind the trap compare (R23 timing)
    mx.srr0 = srr_s ? ex_u.pc + 32'd4 : ex_u.pc;          // (xcs)
    mx.srr1 = (msr_q & SRR1_KEEP) |
              ((ex_u.op == OP_ILLEGAL) ? (ex_u.priv ? 32'h0004_0000 : 32'h0008_0000) :
               (ex_u.op == OP_TRAP) ? 32'h0002_0000 : 32'd0);
    // tw / twi: the operands go to MEM, which compares them (R23 timing)
    mx.is_trap = (ex_u.op == OP_TRAP);
    mx.to      = ex_u.bo;
    mx.ta      = x_val;
    mx.tb      = y_val;
    if (ex_u.op == OP_SC || ex_u.op == OP_ILLEGAL) begin
      mx.exc    = 1'b1;
      mx.msr_we = 1'b1;
      mx.res_clr = 1'b0;
    end
    if (ex_u.op == OP_RFI) mx.msr_we = 1'b1;

    // segment and TLB instructions commit as MEM is left
    mx.srw   = ex_u.op == OP_MTSR;
    mx.tlbie = ex_u.op == OP_TLBIE;
    mx.tlbl  = ex_u.op == OP_TLBL;
    mx.ya    = op_y[31:12];
    if (ex_u.op == OP_MTSR) mx.sprv = s_val;
    // (ctk3) by the kinds (the case's values kept for the checks)
    ctk_case    = {mx.ctr1, mx.ctr};
`ifdef VERILATOR
    ctk_we_case = mx.ctr_we;
`endif
    ctk_lr_case = {mx.lr_we, mx.lr};
    ctk_sp_case = {mx.hcfi, mx.sprv};
    mx.ctr_we = ex_kbc || ex_kmc;
    mx.ctr    = ex_kbc ? ctr_dec : ex_kmc ? s_val : ctr_in;
    mx.ctr1   = ex_kbc ? (ctr_in == 32'd2) : ex_kmc ? (s_val == 32'd1) : ctr1_in;
    mx.lr_we  = ex_klb || ex_klm;
    mx.lr     = ex_klb ? ex_u.pc + 32'd4 : ex_klm ? s_val : lr_in;
    mx.hcfi   = {2{ex_kh0}} & s_val[11:10];
    mx.sprv   = ex_ksb ? br_target : !ex_kss ? 32'd0 : ex_kh0 ? (s_val & ~32'h0000_0C00) : s_val;
    mx.hsrc  = ex_hsrc;
    mx.st    = is_st;
    mx.step  = ex_step;
    // A write to the MMU's state (mtsr(in), tlbie, tlbld, tlbli, a BAT) with
    // translation on refetches what follows, from MEM, so every later access,
    // fetch included, translates with it. The architecture asks software for a
    // context-synchronizing instruction (PEM table 2-23); here it is implied,
    // and its cost is paid only with translation on.
    mx.resync = ex_mmuw && (msr_q[MSR_IR] || msr_q[MSR_DR]);

    // Exceptions in place of the uop, from EX's registered state: a fetch
    // fault marker (ITLB miss 0x1000, ISI 0x400) or an interrupt (external
    // 0x500, decrementer 0x900); or a BAT protection fault (DSI 0x300, from
    // the BAT compare). SRR0 is this instruction (4.5.3-4.5.14); SRR1[16-31]
    // the MSR; SRR1[0-15] per table 4-17 for a TLB miss (CR0 and the WAY are
    // added at commit, from the committed CR and replacement order), table 5-3
    // for ISI, else zero. The MSR per table 4-8, with TGPR set for the three
    // TLB misses. A page access the micro-TLB cannot serve becomes a replay
    // (mx.rp): MEM translates it, and either takes its exception or refetches.
    // A replay leaves EX as one flag (m.rp) beside the request it did not
    // make; everything else it needs is formed in MEM from registers, so the
    // compares here feed one flip-flop and the request.
    // an op that may set FPSCR[FEX]: its program exception, should precise
    // mode take one in MEM (SRR1[11], PEM table 6-16)
    if (ex_fsu) begin
      mx.srr1 = (msr_q & SRR1_KEEP) | 32'h0010_0000;
      mx.msr  = (msr_q & ~MSR_XCLR) | {31'd0, msr_q[MSR_ILE]};
      mx.xvec = 13'h0700;
    end
    mx.req  = mx.req && !ex_xcm && !algn;
    mx.rp   = rp_c[0];                                  // (rpd: = xl_rp && !ex_xcm && !algn, m.rp's own D cell)
    // the alignment exception in place of the uop (its FPR write is dropped
    // in WB, and its scoreboard bit cleared, as a replay's)
    mx.algn = algn && !ex_xcm;
    if (algn && !ex_xcm) begin
      mx.last    = 1'b1;
      mx.rd_we   = 1'b0;
      mx.is_load = 1'b0;
      mx.sp0     = 1'b0;
      mx.sp1     = 1'b0;
    end
    mx.dz   = is_st && ex_u.cop == 3'd2 && !ex_xcm;
    mx.dbany = db_any;
    mx.dbwi = db_wi;
    mx.duwi = du_wi;
    mx.tch  = ex_u.cop == 3'd1;
    mx.icbi = ex_u.icbi && !ex_xcm;
    if (ex_xcm) begin
      mx.xc      = 1'b1;
      mx.last    = 1'b1;
      mx.rd_we   = 1'b0;
      mx.req     = 1'b0;
      mx.is_trap = 1'b0;
      mx.exc     = 1'b0;
      mx.srw     = 1'b0;
      mx.resync  = 1'b0;
      mx.rtm     = 1'b0;
      mx.tlbie   = 1'b0;
      mx.tlbl    = 1'b0;
      mx.fpw     = 1'b0;
      mx.fscmp   = 1'b0;
      mx.fpser   = 1'b0;
      mx.fcr1    = 1'b0;
      mx.fsx     = 1'b0;
      mx.fany    = 1'b0;
      mx.dz      = 1'b0;
      mx.icbi    = 1'b0;
      mx.msr     = (msr_q & ~MSR_XCLR) | {31'd0, msr_q[MSR_ILE]};
      mx.msr_we  = 1'b1;
      if (xc_fpx) begin                                // SRR0 is a later instruction: SRR1[15]
        mx.xvec = 13'h0700;
        mx.srr1 = (msr_q & SRR1_KEEP) | 32'h0011_0000;
      end else if (xc_irq) begin
        mx.irq  = {!int_q, int_q};
        mx.xvec = int_q ? 13'h0500 : 13'h0900;
        mx.srr1 = msr_q & SRR1_KEEP;
      end else if (ex_ifault && ifl_miss) begin
        mx.tmiss = 1'b1;
        mx.imiss = 1'b1;
        mx.xvec  = 13'h1000;
        mx.vsid  = ifl_vsid;
        mx.srr1  = (msr_q & SRR1_KEEP) | {12'd0, ifl_key, 1'b1, 18'd0};
        mx.msr[MSR_TGPR] = 1'b1;
      end else if (ex_ifault) begin
        mx.xvec = 13'h0400;
        mx.srr1 = (msr_q & SRR1_KEEP) | {3'd0, ifl_s34, 27'd0};
      end else begin                                   // FP unavailable
        mx.xvec = 13'h0800;
        mx.srr1 = msr_q & SRR1_KEEP;
      end
    end
    mx.fsm = mx.fpw && !mx.is_load;
    mx.fld = mx.fpw && mx.is_load;
    // what a reader one step behind takes from this uop's CR write, by kind
    // (registered selects, ex_cra_s[4:2], choose in its EX): a CR logic op's
    // bit, a field's four bits (the reader picks one: a 4:1), or for mtcrf
    // the reader's own bit, picked here from rS by ID's fields. R23's
    // m.cr[31 - crbA], a 32:1 select in the reader's EX, was in front of its
    // branch decision.
    mx.crlb = cr_lb;
    mx.crf4 = cr_f4;
    mx.mtca = s_val[5'd31 - id_cba];
    mx.mtcb = s_val[5'd31 - id_cbb];
  end

  // redirect from EX (younger instructions in ID and fetch are discarded)
  logic [31:0] exc_vec;
  always_comb begin
    exc_vec = msr_q[MSR_IP] ? 32'hFFF0_0000 : 32'd0;
    redirect_c    = 1'b0;
    br_go         = 1'b0;
    // b: a branch that falls through, or a redirect from MEM or WB. Which
    // one is chosen by registers: MEM can kill (m_kp) only where EX cannot
    // redirect (if MEM does not advance, EX holds), and a fired trap reaches
    // WB with EX empty (it waits in EX for MEM and WB to drain), so the late
    // kill decides only the 2-bit choice, not 32 address bits
    redirect_pc_b = wb_trap ? exc_vec | 32'h0700 :
                    m_kpb   ? (m.resync ? m_pc4 : m.rtm ? m.sprv : (m.rp && !sl_flt) ? m.pc : exc_vec | {19'd0, m_xvec}) :   // (mkr)
                              ex_u.pc + 32'd4;
    redirect_sel  = 1'b1;
    if (ex_adv) begin
      if (ex_rk[0]) begin                              // a branch
        redirect_sel = br_taken;
        br_go        = 1'b1;                           // redirects on a mispredict (below)
      end
      // sc, illegal, trap, rfi, mtmsr, isync. A trap redirects to the next instruction from EX,
      // decided by the opcode alone; if it fired, MEM redirects again to the vector one cycle later
      // (below). The operand compare is then off the fetch path entirely (R23 timing). Nothing
      // younger can be in EX or ID by then: the first redirect flushed them. Traps do not appear in
      // VF3's census (R12).
      if (|ex_rk[4:1]) redirect_c = 1'b1;
      if (ex_xcm) begin                                // (a kill from MEM overrides it below)
        redirect_c = 1'b1; redirect_sel = 1'b1;
      end
    end
    // from MEM: a data translation fault, one cycle on, or the refetch after
    // an MMU write (its commit is this cycle, so the refetch, next cycle,
    // translates with it)
    if (m_kill || wb_trap) begin
      redirect_c   = 1'b1;
      redirect_sel = 1'b0;                             // redirect_pc_b
    end
  end

  // EX's redirect address, without ex_adv: redir_a_q (its only reader) is chosen only when EX
  // advanced (redir_k_q = 0 needs a redirect with redirect_sel set, which only an advancing EX makes),
  // so its value in any other cycle is never used. ex_valid -> ex_adv -> the 32-bit mux into
  // redir_a_q was a 110 MHz system build's worst core path (timing, study R104)
  // The exception's vector is formed here for both values of ex_s0ok (it decides only the
  // interrupt, xc_irq) and chosen by it last, so the register is one LUT from the 32-bit mux
  // (the 100 MHz build's ex_s0ok -> redir_a_q, -0.62 ns). The vectors are mx.xvec's (checked below).
  // (by ex_rk, one-hot: an AND-OR of the five sources, 0 for any other op)
  wire  [31:0] rp_case = ({32{ex_rk[0]}} & br_target) | ({32{ex_rk[1]}} & (exc_vec | 32'h0C00)) |
                         ({32{ex_rk[2]}} & (exc_vec | 32'h0700)) | ({32{ex_rk[3]}} & (ex_u.pc + 32'd4)) |
                         ({32{ex_rk[4]}} & {srr0_in[31:2], 2'b00});
  wire        xc_noirq = ex_ifault || xc_fpx || ex_fpun;           // ex_xcm without the interrupt
  wire        xc_irq0  = irq_req && ex_first;                      // xc_irq where ex_s0ok = 0
  wire [12:0] xv_noirq = xc_fpx ? 13'h0700 : (ex_ifault && ifl_miss) ? 13'h1000 : ex_ifault ? 13'h0400 : 13'h0800;
  wire [12:0] xv_s0    = xc_fpx ? 13'h0700 : xc_irq0 ? (int_q ? 13'h0500 : 13'h0900) : xv_noirq;
  (* keep = 1 *) wire [31:0] rp_s1 = xc_noirq ? (exc_vec | {19'd0, xv_noirq}) : rp_case;
  (* keep = 1 *) wire [31:0] rp_s0 = (xc_noirq || xc_irq0) ? (exc_vec | {19'd0, xv_s0}) : rp_case;
  assign redirect_pc = ex_s0ok ? rp_s1 : rp_s0;
`ifdef R104_CHECK
  always_ff @(posedge clk)
    if (!rst && redirect_pc != (ex_xcm ? (exc_vec | {19'd0, mx.xvec}) : rp_case)) $fatal(1, "redirect_pc by ex_s0ok");
  always_ff @(posedge clk)
    if (!rst && redir_q && redir_k_q == 2'd0 && !ra_adv_q) $fatal(1, "redir_a_q chosen without EX advancing");
  logic ra_adv_q;
  always_ff @(posedge clk) ra_adv_q <= ex_adv;
`endif

  // A mispredict from both values of MEM's zero detect, chosen by it last
  // (br_tk above); the redirect for fetch's registers is a copy of its own
  // (the redirect drives some 50 loads, 1.1 ns of the R63 batch-4 spike's
  // MEM result into redir_q path)
  wire br_mis = m_z ? (brt_z1 != ex_pred) : (brt_z0 != ex_pred);
  wire redirect_o = redirect_c || (br_go && br_mis);   // (rdi) the old form; redirect is u_rdi's below
`ifdef VERILATOR
  // a branch resolved at fetch (LA) was resolved on the CR and CTR it meets
  // here: nothing that could change them was in flight
  always_ff @(posedge clk)
    if (!rst && ex_valid && ex_adv && ex_u.op == OP_BRANCH && ex_lar && br_mis && !ex_xcm)
      $fatal(1, "branch at %08X resolved at fetch, mispredicted in EX", ex_u.pc);
`ifdef R104_CHECK
  // a register target fetch knew (LRA) is the register EX reads
  always_ff @(posedge clk)
    if (!rst && LRA && ex_valid && ex_adv && ex_u.op == OP_BRANCH && ex_pred && rp_lq && !ex_xcm &&
        (ex_u.bkind == BR_BCLR || ex_u.bkind == BR_BCCTR) && br_taken && !rt_eq)
      $fatal(1, "LRA: branch at %08X: the look-ahead's target %08X is not the register's", ex_u.pc, {rp_tgt, 2'b00});
`endif
`endif
  (* keep = 1 *) wire redirect_f = redirect_c || (br_go && br_mis);
  // fetch's own three registers (redir_q, redir_hard_q, redir_k_q) take the
  // redirect for both values of m_z and choose by it last: through
  // redirect_f's 58 loads, m.result's zero detect into redir_k_q led a
  // round-2 uncached full build
  (* keep = 1 *) wire rdf_z0 = redirect_c || (br_go && (brt_z0 != ex_pred));
  (* keep = 1 *) wire rdf_z1 = redirect_c || (br_go && (brt_z1 != ex_pred));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && (m_z ? rdf_z1 : rdf_z0) != redirect) $fatal(1, "redirect by m_z");
`endif
  // fetch's three registers again, now formed for both values of EX's advance as well and chosen by
  // it (ex_valid && !ex_hold) and m_z last: WB's wb_got through ex_hold, the redirect and the choice
  // into redir_k_q was a 100 MHz system build's worst path, -1.11 ns (study R104). Where EX does not
  // advance only MEM's kill or a fired trap redirects (to redirect_pc_b).
  // (R108: the op's kind from ex_rk, registered, not a compare of ex_u.op; MEM's kill and a fired trap
  // (rd_kn, from WB's hold) chosen last: with either, the choice is b and there is a redirect, for
  // both values of EX's advance. WB's hold through m_kill into rc_a / sl_a and the choice was a
  // two-level detour into redir_k_q)
  wire              bg_a    = ex_rk[0];
  // (brc4) rc_a as one fixed cell of EX's kind bits and the two exception terms (|ex_rk[4:1] || xcm_ni || xc_irq
  // = |ex_rk[4:1] || ex_xcm): r6stk6_s2's worst ran ex_rk -> WideOr80 (|ex_rk[4:1], shared with brc3's u_rw cells, 3 -> 5
  // loads) -> rc_a~0 -> u_rfa1 -> rdf_x -> redir_q, -0.714 ns; now ex_rk -> u_rca -> u_rfa -> rdf_x, and the u_rw cells
  // take a private OR of ex_rk (u_rkx)
  wire              rc_a;
  ppc_lut6 #(.M (64'hFFFF_FFFF_FFFF_FFFE)) u_rca (.i ({xc_irq, xcm_ni, ex_rk[4:1]}), .o (rc_a));   // any input set
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && rc_a != ((|ex_rk[4:1]) || ex_xcm)) $fatal(1, "brc4: rc_a's cell");
`endif
  wire              rd_kn   = m_kill || wb_trap;
  // (rdl) ID's step registers (id_step, id_s0, id_s1) with the redirect last: their next value for a redirect
  // (rr_*) and for an advance (ra_*), both from registers, chosen in a fixed cell a bit by the redirect's two parts, MEM /
  // WB's kill (rd_c: a cell of a private copy of wb_hold, m_kp and wb_trap) and EX's (rd_o); the enable stays rst ||
  // redirect || im_adv. Through rd_kn -> redirect (16 loads) -> id_step[4]~0 -> id_step~N the kill was three LUTs from
  // them (r7stk13_s5's worst: wb_fpw -> always53~0 -> wb_hold~0 -> rd_kn -> ev[6]~1 -> id_step[4]~0 -> id_step~1 ->
  // id_step, -0.816 / -0.754 ns), now one after rd_c.
  wire rdl_r = m_kpb && m.rp && !sl_flt;               // (m_kp: m_kill here; r24 mkr: its copy)
  wire [6:0] rr_n = rst ? 7'b01_00000 : {rdl_r && m.step == 5'd1, !rdl_r || m.step == 5'd0, rdl_r ? m.step : 5'd0};
  wire [6:0] ra_n = rst ? 7'b01_00000 : {id_s0 && !id_last, id_last, id_last ? 5'd0 : id_step + 5'd1};
  function automatic logic [63:0] rdl_mask(input int k);
    for (int n = 0; n < 64; n++)
      rdl_mask[n] = (k == 1) ? ((n[1] && !n[0]) || n[2])                                // rd_c: {0, 0, 0, wb_trap, m_kp, wbh}
                             : ((n[0] || n[1]) ? n[2] : n[3]);                          // a bit: {0, 0, ra, rr, rd_o, rd_c}
  endfunction
  localparam logic [63:0] RDL_K = rdl_mask(1), RDL_B = rdl_mask(2);
  wire wbh_c, rd_c;
  // the private copy of wb_hold (wb_valid && ((wb_out && (!d_valid || wb_sp1)) || (wb_fl && !wb_flok))), wb_hold~0's
  // inputs in the map (its fl part, always53~0, as wbh_b)
  function automatic logic [63:0] wbh_mask();                // i = {0, wbh_b, wb_sp1, d_valid, wb_out, wb_valid}
    for (int n = 0; n < 64; n++) wbh_mask[n] = (n[0] && n[1] && (!n[2] || n[3])) || n[4];
  endfunction
  localparam logic [63:0] WBH_M = wbh_mask();
  wire wbh_b = wb_valid && wb_fl && !wb_flok;
  ppc_lut6 #(.M (WBH_M)) u_wbh (.i ({1'b0, wbh_b, wb_sp1, d_valid, wb_out, wb_valid}), .o (wbh_c));
  // (mkc) rd_c from a private copy of m_kp (u_mkpr: u_mkp's cell with its inputs rotated one place and the
  // mask to match, so it is not merged with u_mkp): m_kp drives 26 loads across the core, and its hop into u_rdk was the
  // long one (cmb3_s3 at 100 MHz: m.dbwi -> u_kgd -> u_mkp -> (3.92 ns, 26 loads, 14 LABs) u_rdk -> g_rdl[2].u_rb ->
  // id_step[2], -0.617 ns, the seed's worst)
  wire m_kpr;
  ppc_lut6 #(.M (RDL_K)) u_rdk (.i ({1'b0, 1'b0, 1'b0, wb_trap, m_kpr, wbh_c}), .o (rd_c));
  wire rd_o = ex_adv && ((ex_rk[0] && br_mis) || (|ex_rk[4:1]) || ex_xcm);   // (rdi: for the check only)
  wire [6:0] rdl_q;
  genvar rdb;
  generate
  for (rdb = 0; rdb < 7; rdb = rdb + 1) begin : g_rdl
    ppc_lut6 #(.M (RDL_B), .DUP (18'o543200)) u_rb (.i ({1'b0, 1'b0, ra_n[rdb], rr_n[rdb], redirect, redirect}), .o (rdl_q[rdb]));   // (rdi)
  end
  endgenerate
  // (ida) the step registers' enable, rst || redirect || im_adv = rst || rd_c || (!ex_hold && rly) with
  // rly = (ex_valid && (m_z ? rdfa_z1 : rdfa_z0)) || ia_c, two cells: EX's hold one LUT from the enable, as the map's own
  // always74~0 had it (p24B_ida v4: im_adv's cell between, m.rp 5 -> 6; v5: u_rdi's ex_adv between, 6)
  wire rdl_en, rly;
  wire rdfa_z0, rdfa_z1;                               // (declared here for u_rly; assigned by brc's u_rfa0 / u_rfa1 below)
  function automatic logic [63:0] rly_mask();          // i = {1'b0, ia_c, rdfa_z0, rdfa_z1, m_z, ex_valid}
    for (int n = 0; n < 64; n++) rly_mask[n] = (n[0] && (n[1] ? n[2] : n[3])) || n[4];
  endfunction
  function automatic logic [63:0] rle_mask();          // i = {2'b00, rst, rd_c, ex_hold, rly}
    for (int n = 0; n < 64; n++) rle_mask[n] = n[3] || n[2] || (n[0] && !n[1]);
  endfunction
  localparam logic [63:0] RLY_M = rly_mask(), RLE_M = rle_mask();
  ppc_lut6 #(.M (RLY_M)) u_rly (.i ({1'b0, ia_c, rdfa_z0, rdfa_z1, m_z, ex_valid}), .o (rly));
  ppc_lut6 #(.M (RLE_M)) u_rle (.i ({2'b00, rst, rd_c, ex_hold, rly}), .o (rdl_en));
  always_ff @(posedge clk)
    if (rdl_en) {id_s1, id_s0, id_step} <= rdl_q;
`ifdef VERILATOR
  always_ff @(posedge clk) if (rdl_en != (rst || redirect || im_adv)) $fatal(1, "ida: rdl's enable cell");
`endif
`ifdef VERILATOR
  logic [4:0] id_step_r; logic id_s0_r, id_s1_r;
  always_ff @(posedge clk) begin
    if (rst)               id_step_r <= 5'd0;
    else if (redirect)     id_step_r <= m_kp && m.rp && !sl_flt ? m.step : 5'd0;
    else if (id_adv)       id_step_r <= id_last ? 5'd0 : id_step + 5'd1;
    if (rst)               id_s0_r   <= 1'b1;
    else if (redirect)     id_s0_r   <= !(m_kp && m.rp && !sl_flt) || m.step == 5'd0;
    else if (id_adv)       id_s0_r   <= id_last;
    if (rst)               id_s1_r   <= 1'b0;
    else if (redirect)     id_s1_r   <= m_kp && m.rp && !sl_flt && m.step == 5'd1;
    else if (id_adv)       id_s1_r   <= id_s0 && !id_last;
  end
  logic rdl_ck;
  always_ff @(posedge clk) rdl_ck <= !rst;
  always_ff @(posedge clk)
    if (rdl_ck && ({id_s1, id_s0, id_step} != {id_s1_r, id_s0_r, id_step_r} || wbh_c != wb_hold ||
                   (rd_c || rd_o) != redirect || rd_c != rd_kn || im_adv != (id_valid && !ex_hold && !load_use && !fp_haz)))
      $fatal(1, "rdl: ID's step registers");
`endif
  // (brc) the branch's CR bit last. rdfa / rdka were the CR bit's select (cna: Mux98 of m.cmpv by crba, then the
  // writer-kind select), then br_tk's compare with BO, the kind's case with the CTR test and the compare with the
  // prediction: m.cmpv -> Mux98 -> cna_z0 -> br_tk -> Selector6 -> rdfa_z1 -> rdf_x -> redir_hard_q, six LUTs (r5stk4_s3's
  // worst, -0.922 ns). Each is now formed for both values of the bit from EX's registers (rfa_c0 / rfa_c1, rkw_c0 /
  // rkw_c1), and the bit chooses in one fixed cell with its own last select: cb = (!s0 && s1) ? g1 : cb_r, g1 the
  // compare's bit (u_cbg, a private copy of Mux98) and cb_r every other source (s0's CR0 for this m_z first, as cra_z
  // has it). m.cmpv -> u_cbg -> the cell -> rdf_x: three LUTs.
  // (brc3) rc_a back at the last cell, as stk4 had it (brc2's u_rfc folded rc_a into each value, a LUT more from xcm_ni
  // into the redirect registers: r6brc2_s3's QH head msr_q -> xcm_ni -> rc_a -> u_rfc1 -> u_rn0 -> rdk_x -> redir_k_q, -0.356).
  // The writer select's priority as a register (ex_cra_s1x = compare and not Rc) frees the cell's input for it:
  // rdfa = rc_a || ((s1x ? g1 : cb_r) ? q1 : q0), q_c = bg_a && (bt_c != pred); rdka[1] = !rdfa; rdka[0] = !ex_xcm &&
  // (cb ? w1 : w0), w_c = bg_a && !bt_c && (|ex_rk[4:1] || q_c) (rdfa && bg_a && !ex_xcm && !brt with ex_xcm taken out).
  function automatic logic [63:0] brp_mask(input int k);
    for (int n = 0; n < 64; n++)
      case (k)
        // i: {bo_ctrz, bo_noctr, ctr1_q, m.ctr1, fs_ctr, 0}: ctr_ok = noctr || (!ctr1_in ^ ctrz)
        0: brp_mask[n] = n[4] || (!(n[1] ? n[2] : n[3]) ^ n[5]);
        // i: {cond, nocond, bkind[1], bkind[0], ctr_ok, cb}: br_tk
        1: brp_mask[n] = ({n[3], n[2]} == 2'd0) ? 1'b1 : ({n[3], n[2]} == 2'd3) ? (n[4] || n[0] == n[5])
                                                  : (n[1] && (n[4] || n[0] == n[5]));
        // i: {0, 0, 0, bt, ex_pred, bg_a}: q = bg_a && (bt != pred)
        2: brp_mask[n] = n[0] && (n[2] != n[1]);
        // i: {0, 0, rkx, bt, ex_pred, bg_a}: w = bg_a && !bt && (rkx || (bt != pred))
        3: brp_mask[n] = n[0] && !n[2] && (n[3] || (n[2] != n[1]));
        // i: {rc_a, s1x, g1, cb_r, q1, q0}: rdfa = rc_a || ((s1x ? g1 : cb_r) ? q1 : q0)
        4: brp_mask[n] = n[5] || ((n[4] ? n[3] : n[2]) ? n[1] : n[0]);
        // the same inverted (rdka[1] = !rdfa)
        5: brp_mask[n] = !(n[5] || ((n[4] ? n[3] : n[2]) ? n[1] : n[0]));
        // i: {ex_xcm, s1x, g1, cb_r, w1, w0}: rdka[0] = !ex_xcm && ((s1x ? g1 : cb_r) ? w1 : w0)
        default: brp_mask[n] = !n[5] && ((n[4] ? n[3] : n[2]) ? n[1] : n[0]);
      endcase
  endfunction
  localparam logic [63:0] BRP_K = brp_mask(0), BRP_T = brp_mask(1), BRP_Q = brp_mask(2), BRP_W = brp_mask(3),
                          BRP_F = brp_mask(4), BRP_N = brp_mask(5), BRP_R = brp_mask(6);
  wire       rkx;
  ppc_lut6 #(.M (64'hFFFE_FFFE_FFFE_FFFE)) u_rkx (.i ({ex_rk[1], ex_rk[1], ex_rk[4:1]}), .o (rkx));   // |ex_rk[4:1]
  wire       br_cok, bt_c0, bt_c1, q_c0, q_c1, rkw_c0, rkw_c1;
  ppc_lut6 #(.M (BRP_K)) u_cok  (.i ({bo_ctrz, bo_noctr, ctr1_q, m.ctr1, fs_ctr, 1'b0}), .o (br_cok));
  ppc_lut6 #(.M (BRP_T), .DUP (18'o543216)) u_bt0  (.i ({bo_cond, bo_nocond, ex_u.bkind[1], ex_u.bkind[0], br_cok, 1'b0}), .o (bt_c0));
  ppc_lut6 #(.M (BRP_T), .DUP (18'o543217)) u_bt1  (.i ({bo_cond, bo_nocond, ex_u.bkind[1], ex_u.bkind[0], br_cok, 1'b1}), .o (bt_c1));
  ppc_lut6 #(.M (BRP_Q)) u_q0   (.i ({3'b000, bt_c0, ex_pred, bg_a}), .o (q_c0));
  ppc_lut6 #(.M (BRP_Q)) u_q1   (.i ({3'b000, bt_c1, ex_pred, bg_a}), .o (q_c1));
  ppc_lut6 #(.M (BRP_W)) u_rw0  (.i ({2'b00, rkx, bt_c0, ex_pred, bg_a}), .o (rkw_c0));
  ppc_lut6 #(.M (BRP_W)) u_rw1  (.i ({2'b00, rkx, bt_c1, ex_pred, bg_a}), .o (rkw_c1));
  (* keep = 1 *) wire       cb_r0  = ex_cra_s[0] ? m_cr0z0[2'd3 - ex_u.crba[1:0]] : ex_cra_s[2] ? m.crlb :
                                     ex_cra_s[3] ? m.crf4[2'd3 - ex_u.crba[1:0]] : ex_cra_s[4] ? m.mtca : ex_cra;
  (* keep = 1 *) wire       cb_r1  = ex_cra_s[0] ? m_cr0z1[2'd3 - ex_u.crba[1:0]] : ex_cra_s[2] ? m.crlb :
                                     ex_cra_s[3] ? m.crf4[2'd3 - ex_u.crba[1:0]] : ex_cra_s[4] ? m.mtca : ex_cra;
  function automatic logic [63:0] brc_mask();
    for (int n = 0; n < 64; n++)
      brc_mask[n] = (n[5:4] == 2'd0) ? n[3] : (n[5:4] == 2'd1) ? n[2] : (n[5:4] == 2'd2) ? n[1] : n[0];   // g1: cmpv[3 - crba]
  endfunction
  localparam logic [63:0] BRC_G = brc_mask();
  wire       cb_g1;
  // (ida: rdfa_z0 / rdfa_z1 are declared with u_rly, above)
  wire [1:0] rdka_z0, rdka_z1;
  ppc_lut6 #(.M (BRC_G)) u_cbg  (.i ({ex_u.crba[1:0], m.cmpv[3], m.cmpv[2], m.cmpv[1], m.cmpv[0]}), .o (cb_g1));
  ppc_lut6 #(.M (BRP_F)) u_rfa0 (.i ({rc_a, ex_cra_s1x, cb_g1, cb_r0, q_c1, q_c0}), .o (rdfa_z0));
  ppc_lut6 #(.M (BRP_F)) u_rfa1 (.i ({rc_a, ex_cra_s1x, cb_g1, cb_r1, q_c1, q_c0}), .o (rdfa_z1));
  ppc_lut6 #(.M (BRP_R)) u_rk0  (.i ({ex_xcm, ex_cra_s1x, cb_g1, cb_r0, rkw_c1, rkw_c0}), .o (rdka_z0[0]));
  ppc_lut6 #(.M (BRP_R)) u_rk1  (.i ({ex_xcm, ex_cra_s1x, cb_g1, cb_r1, rkw_c1, rkw_c0}), .o (rdka_z1[0]));
  ppc_lut6 #(.M (BRP_N)) u_rn0  (.i ({rc_a, ex_cra_s1x, cb_g1, cb_r0, q_c1, q_c0}), .o (rdka_z0[1]));
  ppc_lut6 #(.M (BRP_N)) u_rn1  (.i ({rc_a, ex_cra_s1x, cb_g1, cb_r1, q_c1, q_c0}), .o (rdka_z1[1]));
`ifdef VERILATOR
  wire       rdfa_r0 = rc_a || (bg_a && (brt_z0 != ex_pred));
  wire       rdfa_r1 = rc_a || (bg_a && (brt_z1 != ex_pred));
  always_ff @(posedge clk)
    if (!rst && (rdfa_z0 != rdfa_r0 || rdfa_z1 != rdfa_r1 ||
                 rdka_z0 != (!rdfa_r0 ? 2'd2 : (!bg_a || ex_xcm || brt_z0) ? 2'd0 : 2'd1) ||
                 rdka_z1 != (!rdfa_r1 ? 2'd2 : (!bg_a || ex_xcm || brt_z1) ? 2'd0 : 2'd1) ||
                 cb_g1 != m.cmpv[2'd3 - ex_u.crba[1:0]] || br_cok != br_ctr_ok ||
                 bt_c0 != br_tk(1'b0, ex_u.bkind, br_ctr_ok, bo_nocond, bo_cond) ||
                 bt_c1 != br_tk(1'b1, ex_u.bkind, br_ctr_ok, bo_nocond, bo_cond) ||
                 ex_cra_s1x != (ex_cra_s[1] && !ex_cra_s[0])))
      $fatal(1, "brc3: the CR bit's cells");
`endif
  wire              ex_advx = ex_valid && !ex_hold;
  // (rdi) the redirect as one fixed cell of the brc cells, as rdf_x is for fetch's registers: rd_c (MEM / WB's
  // kill, u_rdk's private copy of m_kp) || (ex_adv && (m_z ? rdfa_z1 : rdfa_z0)). Its readers are ID's: id_rs_q / id_lst_q
  // (value and enable), the step cells g_rdl, id_adv, EX's ex_valid / ex_lsf. The old net was cna -> br_tk -> br_mis ->
  // ev[6]~0 (r21cstf_s7's worst: m.crf4 -> Mux77 -> cna_z0 -> br_tk -> br_mis -> ev[6]~0 -> id_rs_q[4]~0 -> id_lst_q's
  // enable, -0.854 ns); now the CR bit -> cb_r -> u_rfa -> u_rdi. Exact: rdfa_z = rc_a || (bg_a && (brt_z != ex_pred)) and
  // rc_a = |ex_rk[4:1] || ex_xcm (brc3's checks), rd_c == rd_kn (rdl's), so the cell is rd_c || rd_o == redirect_o; checked
  // every cycle. Inputs rotated against rdf_x's map LUT (it is a plain net there, not merged with a fixed cell anyway).
  function automatic logic [63:0] rdi_mask();          // i = {1'b0, rdfa_z0, rdfa_z1, m_z, rd_c, ex_adv}
    for (int n = 0; n < 64; n++) rdi_mask[n] = n[1] || (n[0] && (n[2] ? n[3] : n[4]));
  endfunction
  localparam logic [63:0] RDI_M = rdi_mask();
  ppc_lut6 #(.M (RDI_M)) u_rdi (.i ({1'b0, rdfa_z0, rdfa_z1, m_z, rd_c, ex_adv}), .o (redirect));
  // fetch's copy (rdf_x) the same cell on rd_kn: left as a net, the map built it on fs_cr~0 in place of ex_adv once EX's
  // hold had fewer loads (p24B_ida v6: m.rp 6 -> 7 into redir_q)
  wire rdf_xc;
  ppc_lut6 #(.M (RDI_M)) u_rdx (.i ({1'b0, rdfa_z0, rdfa_z1, m_z, rd_kn, ex_adv}), .o (rdf_xc));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && redirect != redirect_o) $fatal(1, "rdi: the redirect's cell against its terms");
  always_ff @(posedge clk) if (!rst && rdf_xc != (rd_kn || (ex_advx && (m_z ? rdfa_z1 : rdfa_z0)))) $fatal(1, "rdi: rdf_x's cell");
`endif
  wire              rdf_x   = rdf_xc;                // (rdi) u_rdx, above
  wire [1:0]        rdk_x   = rd_kn ? 2'd1 : ex_advx ? (m_z ? rdka_z1 : rdka_z0) : 2'd2;
`ifdef R104_CHECK
  always_ff @(posedge clk)
    if (!rst && (rdf_x != (m_z ? rdf_z1 : rdf_z0) ||
                 rdk_x != (m_z ? (!rdf_z1 ? 2'd2 : redirect_sel ? 2'd0 : 2'd1) : (!rdf_z0 ? 2'd2 : redirect_sel ? 2'd0 : 2'd1))))
      $fatal(1, "fetch's redirect registers by ex_adv");
`endif

  // the MSR that fetch continues under, loaded with every redirect (a trap's
  // first redirect, to the next instruction, keeps the MSR; a fired trap's
  // second brings its own)
  wire [31:0] redirect_msr = wb_trap ? wb_tmsr : m_kill ? m_msrx :
                             (ex_u.op == OP_TRAP && !ex_xcm) ? msr_q : mx.msr;
  // (R108) fetch's three MSR bits by the same choice as fetch's redirect registers (rdf_x): MEM's kill or
  // a fired trap (rd_kn) last, then EX's advance and m_z, each case's value formed beside them; EX's
  // exception (ex_xcm, from the FPSCR and the interrupt) is one level from them. Through redirect and
  // redirect_msr, fpscr_q and m.result reached f_ir / f_pr / f_tg four levels deep (a CPU subsystem
  // spike's fpscr_q -> f_pr). The values: MEM's or WB's MSR (fm_p); EX's exception's, which clears
  // IR, PR and TGPR and sets TGPR for an ITLB miss (fm_mx); else EX's new MSR, or a trap's msr_q (fm_n).
  wire [31:0] fm_xc  = (msr_q & ~MSR_XCLR) | {31'd0, msr_q[MSR_ILE]};
  wire [31:0] fm_mn  = ex_fsu ? fm_xc : ex_kmsr[0] ? s_val & MSR_MASK :
                       ex_kmsr[1] ? (srr1_in & SRR1_KEEP) | (msr_q & 32'h0001_0000) : ex_kmsr[2] ? fm_xc : msr_q;
  wire [31:0] fm_r   = (ex_u.op == OP_TRAP) ? msr_q : fm_mn;
  wire [2:0]  fm_q   = {f_tg, f_pr, f_ir};
  wire [2:0]  fm_p   = wb_trap ? {wb_tmsr[MSR_TGPR], wb_tmsr[MSR_PR], wb_tmsr[MSR_IR]}
                               : {m_msrx[MSR_TGPR], m_msrx[MSR_PR], m_msrx[MSR_IR]};
  wire [2:0]  fm_mx  = {fm_xc[MSR_TGPR] || (!xc_fpx && !xc_irq && ex_ifault && ifl_miss), fm_xc[MSR_PR], fm_xc[MSR_IR]};
  wire [2:0]  fm_n   = {fm_r[MSR_TGPR], fm_r[MSR_PR], fm_r[MSR_IR]};
  wire        rdfn_z0 = (|ex_rk[4:1]) || (bg_a && (brt_z0 != ex_pred));   // rdfa without ex_xcm
  wire        rdfn_z1 = (|ex_rk[4:1]) || (bg_a && (brt_z1 != ex_pred));
  (* keep = 1 *) wire [2:0] fm_u0 = ex_xcm ? fm_mx : rdfn_z0 ? fm_n : fm_q;
  (* keep = 1 *) wire [2:0] fm_u1 = ex_xcm ? fm_mx : rdfn_z1 ? fm_n : fm_q;
  always_ff @(posedge clk) begin
    if (rst) begin
      f_ir <= 1'b0;
      f_pr <= 1'b0;
      f_tg <= 1'b0;
    end else if (rd_kn || ex_advx) begin
      {f_tg, f_pr, f_ir} <= rd_kn ? fm_p : m_z ? fm_u1 : fm_u0;
    end
  end
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && ((rd_kn || ex_advx) ? (rd_kn ? fm_p : m_z ? fm_u1 : fm_u0) : fm_q) !=
                (redirect ? {redirect_msr[MSR_TGPR], redirect_msr[MSR_PR], redirect_msr[MSR_IR]} : fm_q))
      $fatal(1, "fetch's MSR bits by case against redirect_msr");
`endif


  // the operand registers: loaded as a uop enters EX, or (LU2) an operand's reload while EX holds
  wire [31:0] x_nx = ({32{x_se}} & r_late) | x_fl | x_pre;   // (opt2) op_x's next value
  wire [31:0] y_nx = ({32{y_se}} & r_late) | y_fl | y_pre;   // (opt5) op_c's
  // (opt4) op_xt as fixed registers (dffeas, dont_touch) with op_x's own D net (x_nx), its reload by the
  // register's sload / asdata as op_x has it: opt3's cell (rl_x ? ld_val : x_nx) put a LUT between op_x's D net and
  // op_xt (r5stk_s5's worst: u_q e0 -> u_xz -> x_wb -> x_k -> x_fw -> x_pre -> op_x~12 -> g_oxn[26] -> op_xt, -0.862 ns);
  // as plain registers with the same next value (opt2) the map shared one D LUT with the reload in it for both.
  wire [31:12] op_xtq;
  // (ope) the operand registers' enables, one fixed cell each: !(fh_r || mis_hold || q_qx) || rl_*
  function automatic logic [63:0] ope_mask(input logic noqx);    // i = {rl, rl, q_qx, mis_hold, fh_r, fh_r}
    for (int n = 0; n < 64; n++) ope_mask[n] = !(n[0] || n[2] || (n[3] && !noqx)) || n[4];
  endfunction
  localparam logic [63:0] OPE_M = ope_mask(1'b0), OPE_P = ope_mask(1'b1);
  wire en_x, en_y, en_a, en_s;
  ppc_lut6 #(.M (64'hFFFFFFFF00000001)) u_enx (.i ({rl_x, q_qx, mis_hold, fhz_e0, fhr_s, fhz_b}), .o (en_x));   // (fhz)
  ppc_lut6 #(.M (64'hFFFFFFFF00000001)) u_eny (.i ({rl_y, q_qx, mis_hold, fhz_e0, fhr_s, fhz_b}), .o (en_y));   // (fhz)
  ppc_lut6 #(.M (64'hFFFFFFFF00000001)) u_ena (.i ({rl_a, q_qx, mis_hold, fhz_e0, fhr_s, fhz_b}), .o (en_a));   // (fhz)
  ppc_lut6 #(.M (64'hFFFFFFFF00000001)) u_ens (.i ({rl_s, q_qx, mis_hold, fhz_e0, fhr_s, fhz_b}), .o (en_s));   // (fhz)
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && {en_x, en_y, en_a, en_s} != {!oh_x || rl_x, !oh_y || rl_y, !oh_a || rl_a, !oh_s || rl_s})
      $fatal(1, "ope: the operand enables' cells");
`endif
  wire         oxt_en = en_x;
  // (oxd) each copy's D its own fixed cell (x_nxt, the same function as x_nx) and the early word's byte
  // selects for the copies their own cells (x_lec = x_ld && e_dq, as x_le): with x_nx's one LUT for both registers the
  // fitter packed one of them with it and fed the other through a feeder LUT in the same LAB, 0.30-0.85 ns, on 33
  // failing endpoints of cmb8's six fits (cmb8_s3's worst: x_le -> op_x~20 -> op_x[24]~feeder -> op_x[24], -1.209 ns;
  // cmb8_s6's: ... -> op_x~24 -> g_oxt[28]~feeder -> op_xt, -1.054). x_le keeps its loads.
  localparam logic [63:0] OXD_M = oxd_mask(LU2_FL), OXL_M = of_mask(8);
  wire [31:12] x_nxt;
  wire [2:0]   x_lec;
  genvar oxb;
  generate
  for (oxb = 0; oxb < 3; oxb = oxb + 1) begin : g_oxl
    ppc_lut6 #(.M (OXL_M)) u_oxl (.i ({e_dq[oxb], e_dq[oxb], e_dq[oxb], e_dq[oxb], e_dq[oxb], x_ld}), .o (x_lec[oxb]));
  end
  for (oxb = 12; oxb < 32; oxb = oxb + 1) begin : g_oxt
    ppc_lut6 #(.M (OXD_M)) u_oxd (.i ({x_se, x_se, r_late[oxb], x_lec[oxb/8 ^ 3], e_al[oxb], x_pre[oxb]}), .o (x_nxt[oxb]));
    ppc_ffs u_oxt (.clk (clk), .d (x_nxt[oxb]), .asdata (ld_val[oxb]), .sload (rl_x), .ena (oxt_en), .q (op_xtq[oxb]));
  end
  endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (x_nxt != x_nx[31:12] || x_lec != x_le[2:0])) $fatal(1, "oxd: the copies' D cells against x_nx");
`endif
  assign op_xt = op_xtq;
`ifdef VERILATOR
  always_ff @(posedge clk) if (R1C && !rst && {op_xt, op_ct} != {op_x[31:12], op_c[31:12]}) $fatal(1, "opt5: op_xt / op_ct");
`endif
  always_ff @(posedge clk) begin
    if (en_x) op_x <= rl_x ? ld_val : (({32{x_se}} & r_late) | x_fl | x_pre);
    if (en_y) op_y <= rl_y ? ld_val : (({32{y_se}} & r_late) | y_fl | y_pre);
    // (R186) op_c: op_y's value, then op_y + 4 on the edge that sets ex_s0ok (mis_go && !m_kp, which only an EX
    // that holds makes); reloaded with op_y as the next uop enters
    if (en_a) op_a <= rl_a ? ld_val : (({32{a_se}} & r_late) | a_fl | a_pre);
    if (en_s) op_s <= rl_s ? ld_val : (({32{s_se}} & r_late) | s_fl | s_pre);
  end
  // (occ) op_c as op_ct (opt7): fixed registers, sload oc_ld (the uop's entry or the reload: !oh_c || rl_y),
  // D op_y + 4 (mis_go && !m_kp), enable a fixed cell of the translation's hits, hx_rc, ot_m and oc_ld (u_ocen, op_ct's
  // u_oten with oc_ld in ot_ld's place). Before, EX's register hold reached op_c's enable through dq_h and mv_b, and the
  // enable was a synthesised LUT after them (s4w_s8 at 100 MHz: fwq -> fp_wait -> hx_p -> hx_r -> dq_h -> mv_b ->
  // op_c[0]~10 -> op_c's enable, -0.764 ns; s4w_s6 / s1w_s6: g_oxt -> the micro-TLB -> dq_un -> op_c~10 -> the enable,
  // -0.962 / -0.871, each seed's worst). R186: op_c is op_y's value, then op_y + 4 on the edge that sets ex_s0ok.
  (* keep = 1 *) wire oc_ld = !oh_c || rl_y;
  // (occ2) the enable cell takes oh_c and rl_y themselves, not oc_ld: through oc_ld (a kept LUT for the sload)
  // the hold reached the enable a LUT later than before occ (s6w_s8 at 100 MHz: ex_fbed -> fp_wait -> hx_p -> fh_r ->
  // oh_c -> oc_ld (2.18 ns) -> u_ocen -> op_c's enable, -0.428 ns, the seed's CPU worst). The register hold's part,
  // ot_m && !hx_rc, is a cell of its own (oc_y), so the enable is one cell of {dq_g23, dq_g01, dq_un, oc_y, rl_y, oh_c}:
  // oh_c one LUT from the enable as in s2w, hx_rc two (three before occ, through dq_h and mv_b), dq_un one.
  // (occ3) oc_y takes ot_m's own terms, not ot_m: through ot_m the register hold's side was three cells from
  // the enable (s10x_s6 at 100 MHz: ex_ls -> ex_vls -> hx_a -> ot_n -> ot_m -> u_ocy (3.67 ns) -> u_ocen -> op_c's enable,
  // -4.260 ns, the seed's worst; s8x_s8 -0.555 and s9x_s3 -0.342 the same way); now ot_n and mis_hold are two.
  // oc_y = mis_hold && !ex_xcm && !m_kp && ot_n && !hx_rc (ot_m kept for op_ct's u_oten).
  function automatic logic [63:0] ocy_mask();              // i = {mis_hold, mis_hold, ex_xcm, m_kp, ot_n, hx_rc}
    for (int n = 0; n < 64; n++) ocy_mask[n] = !n[0] && n[1] && !n[2] && !n[3] && n[4];
  endfunction
  function automatic logic [63:0] oce_mask();              // i = {dq_g23, dq_g01, dq_un, oc_y, rl_y, oh_c}
    for (int n = 0; n < 64; n++) oce_mask[n] = !n[0] || n[1] || (n[2] && (n[3] || n[4] || n[5]));
  endfunction
  localparam logic [63:0] OCY_M = ocy_mask(), OCE_M = oce_mask();
  wire oc_en, oc_y;
  ppc_lut6 #(.M (OCY_M)) u_ocy (.i ({mis_hold, mis_hold, ex_xcm, m_kp, ot_n, hx_rc}), .o (oc_y));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && oc_y != (ot_m && !hx_rc)) $fatal(1, "occ3: oc_y");
`endif
  ppc_lut6 #(.M (OCE_M)) u_ocen (.i ({dq_g23, dq_g01, dq_un, oc_y, rl_y, oh_c}), .o (oc_en));
  wire [31:0] oc_inc = {op_y[31:2] + 30'd1, op_y[1:0]};
  wire [31:0] oc_lv  = rl_y ? ld_val : y_nx;
  genvar ocb;
  generate
  for (ocb = 0; ocb < 32; ocb = ocb + 1) begin : g_occ
    ppc_ffs u_occ (.clk (clk), .d (oc_inc[ocb]), .asdata (oc_lv[ocb]), .sload (oc_ld), .ena (oc_en), .q (op_c[ocb]));
  end
  endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && oc_en != (oc_ld || (mis_go && !m_kp))) $fatal(1, "occ: op_c's enable");
`endif
  // (opt7) op_ct: fixed registers, sload ot_ld (the uop's entry or the reload), D the + 4 page, enable ot_en
  wire [31:12] ot_inc = op_y[31:12] + {19'd0, &op_y[11:2]};
  wire [31:12] ot_lv  = rl_y ? ld_val[31:12] : y_nx[31:12];
  genvar otb;
  generate
  for (otb = 12; otb < 32; otb = otb + 1) begin : g_oct
    ppc_ffs u_oct (.clk (clk), .d (ot_inc[otb]), .asdata (ot_lv[otb]), .sload (ot_ld), .ena (ot_en), .q (op_ct[otb]));
  end
  endgenerate
  // LU2: EX's uop that took the early word, until it is confirmed (lu2_cf), reloaded (lu2_rl) or killed
  always_ff @(posedge clk)
    if (rst || !LU2) begin
      ex_lsw <= 1'b0; ex_lsf <= 1'b0; ex_lso <= 4'd0;
    end else if (!ex_hold) begin
      ex_lsw <= id_adv && (|lu2_ld);
      ex_lsf <= id_adv && (|lu2_ld);
      ex_lso <= lu2_ld;
    end else begin
      ex_lsf <= 1'b0;
      if (m_kill || lu2_cf || lu2_rl) ex_lsw <= 1'b0;
    end

  // (mfh) mf4c / mf4o: loaded as EX takes a uop, cleared as MEM commits under a hold, as in EX's block below,
  // on mf_h (== ex_hold)
  always_ff @(posedge clk)
    if (!rst) begin
      if (!mf_h) begin
        mf4c <= {32{id_mf_f[4]}} & mx.crm;             // (m.crm next cycle: EX moves on)
      end else if (mem_adv) begin
        mf4c <= 32'd0;
      end
    end
  always_ff @(posedge clk)                               // (mfh2) mf4o on its own copy, mf_h2
    if (!rst) begin
      if (!mf_h2) begin
        mf4o <= {32{id_mf_f[4]}} & ~mx.crm;
      end else if (mem_adv) begin
        mf4o <= 32'd0;
      end
    end
  always_ff @(posedge clk) begin
    if (rst) begin
      ex_valid   <= 1'b0;
      ex_sp1     <= 1'b0;
      ex_s0ok    <= 1'b0;
      ex_md_busy <= 1'b0;
      md_have    <= 1'b0;
      md_drop    <= 1'b0;
    end else begin
      if (md_start) ex_md_busy <= 1'b1;
      if (md_done) begin
        ex_md_busy <= 1'b0;
        md_have    <= !md_drop;
        md_drop    <= 1'b0;
        md_res_q   <= md_res;
        md_ov_q    <= md_ov;
      end
      if (m_kill && ex_is_md) begin                    // killed: drop what it computes
        md_have <= 1'b0;
        if ((ex_md_busy || md_start) && !md_done) md_drop <= 1'b1;
      end
      if (ex_hold && m_kill) ex_valid <= 1'b0;         // a held uop killed from MEM leaves
      // the split's second word: from the cycle after its first (made, or
      // given up for a replay or exception) until the uop leaves EX
      if (!ex_hold || m_kill)                  ex_sp1 <= 1'b0;
      else if (mis_hold && !ex_hold_o && !m_kp) ex_sp1 <= 1'b1;
      if (!ex_hold || m_kill)                  ex_s0ok <= 1'b0;
      else if (mis_go && !m_kp)                ex_s0ok <= 1'b1;
      if (!ex_hold) begin
        md_have  <= 1'b0;
        ex_valid <= id_adv;
        mf_f       <= id_mf_f;
        // (mfh: mf4c / mf4o below, on mf_h)
        mf_c0      <= q_pd.mfcr && ex_valid && ex_u.rc;
        mf_b       <= id_rsel[8] && id_mf_t == 3'd0 && id_mf_f == 5'd0;
        fs_cr      <= ex_valid && ex_w_cr;
        fs_rc0     <= ex_valid && ex_u.rc;
        // a bit of the field an mcrf of CR0 writes (its value taken in MEM,
        // mx.mcrf0) is that CR0's bit, known here: the Rc producer is in MEM
        ex_cra     <= id_a0 ? m_cr0[2'd3 - id_cba[1:0]] : id_cra;
        ex_crb     <= id_b0 ? m_cr0[2'd3 - id_cbb[1:0]] : id_crb;
        ex_cra_s   <= {ex_valid && ex_ck[2] && ex_u.crm[3'd7 - id_cba[4:2]] && !id_a0,
                       ex_valid && ((ex_ck[1] && ex_u.crf == id_cba[4:2]) || (ex_ck[3] && id_cba[4:2] == 3'd0)) && !id_a0,
                       ex_valid && ex_ck[0] && ex_u.crbd == id_cba && !id_a0,
                       ex_valid && mx.cmp_we && ex_u.crf == id_cba[4:2],
                       ex_valid && ex_u.rc && id_cba[4:2] == 3'd0};
        ex_cra_s1x <= ex_valid && mx.cmp_we && ex_u.crf == id_cba[4:2] && !(ex_valid && ex_u.rc && id_cba[4:2] == 3'd0);
        ex_crb_s   <= {ex_valid && ex_ck[2] && ex_u.crm[3'd7 - id_cbb[4:2]] && !id_b0,
                       ex_valid && ((ex_ck[1] && ex_u.crf == id_cbb[4:2]) || (ex_ck[3] && id_cbb[4:2] == 3'd0)) && !id_b0,
                       ex_valid && ex_ck[0] && ex_u.crbd == id_cbb && !id_b0,
                       ex_valid && mx.cmp_we && ex_u.crf == id_cbb[4:2],
                       ex_valid && ex_u.rc && id_cbb[4:2] == 3'd0};
        fs_xer     <= ex_valid && ex_w_xer;
        fs_lr      <= ex_valid && ex_w_lr;
        fs_ctr     <= ex_valid && ex_w_ctr;
        fs_srr0    <= ex_valid && ex_w_spr && ex_spr_idx == 6'd0;
        fs_srr1    <= ex_valid && ex_w_spr && ex_spr_idx == 6'd1;
      end else begin
        // Held: the operands are final and stay. The special registers'
        // selects drop once their producer in MEM commits.
        if (mem_adv) begin
          mf_b  <= mf_b || mf_f != 5'd0 || mf_c0;
          mf_f  <= 5'd0;
          mf_c0 <= 1'b0;
        end
        // the producer in MEM commits when MEM advances; then read the register
        fs_cr   <= fs_cr   && !mem_adv;
        fs_rc0  <= fs_rc0  && !mem_adv;
        ex_cra  <= cr_a;
        ex_crb  <= cr_b;
        ex_cra_s <= ex_cra_s & {5{!mem_adv}};
        ex_cra_s1x <= ex_cra_s1x && !mem_adv;
        ex_crb_s <= ex_crb_s & {5{!mem_adv}};
        fs_xer  <= fs_xer  && !mem_adv;
        fs_lr   <= fs_lr   && !mem_adv;
        fs_ctr  <= fs_ctr  && !mem_adv;
        fs_srr0 <= fs_srr0 && !mem_adv;
        fs_srr1 <= fs_srr1 && !mem_adv;
      end
    end
    // (s0) the registers loaded only as EX takes a uop (today `if (!ex_hold)` inside rst's else: ena = !rst &&
    // !ex_hold), by group, each on its own enable cell x_en[k]: (0) FP, (1) ex_bd and the instruction-word fields k06's map
    // merges into it (insn, bo, crba / crbb / crbd, crf_src, crm, crop, spr), (2) the ALU's fields, (3) pc, decode and the
    // access, (4) the special registers' and CR kinds and the rest. ex_u's split is checked against a shadow below
    if (x_en[0]) begin
      ex_u.fp <= id_u.fp;
      ex_u.funit <= id_u.funit;
      ex_u.fop <= id_u.fop;
      ex_u.fsgl <= id_u.fsgl;
      ex_u.fsop <= id_u.fsop;
      ex_u.fpw <= id_u.fpw;
      ex_u.fua <= id_u.fua;
      ex_u.fub <= id_u.fub;
      ex_u.fuc <= id_u.fuc;
      ex_u.fld <= id_u.fld;
      ex_u.fst <= id_u.fst;
      ex_u.fdbl <= id_u.fdbl;
      ex_u.fhi <= id_u.fhi;
      ex_u.fsl <= id_u.fsl;
      ex_u.fiw <= id_u.fiw;
      ex_u.fcmp <= id_u.fcmp;
      ex_u.frc <= id_u.frc;
      ex_u.fsu <= id_u.fsu;
      ex_u.fser <= id_u.fser;
      // FP: none of it for a fault marker
      ex_fma     <= q_pd.ffma;                       // (predecoded, a marker's cleared)
      ex_div     <= q_pd.fdiv;
      ex_misc    <= q_pd.fmsc;
      ex_fpw     <= id_u.fpw && !q_pd.ifault;
      ex_frw     <= id_u.fpw && !q_pd.ifault;
      ex_froh    <= 32'd1 << q_hi[25:21];             // frD (pend's set is gated by ex_frw)
      ex_fcmp    <= id_u.fcmp && !q_pd.ifault;
      ex_fsu     <= id_u.fsu && !q_pd.ifault;
      ex_frc     <= id_u.frc && !q_pd.ifault;
      // held in MEM until settled: anything that may change the FPSCR in
      // precise mode, and an arithmetic op with Rc = 1
      ex_fpser   <= !q_pd.ifault && ((id_u.fsu && (msr_q[11] || msr_q[8])) ||
                                     (id_u.frc && (id_u.funit == 2'd1 || id_u.funit == 2'd2)));
      ex_fsop    <= q_pd.ifault ? 3'd0 : id_u.fsop;
      ex_fst     <= id_u.fst && !q_pd.ifault;
      ex_fd0     <= q_pd.fdx && id_s0 && !q_pd.ifault;   // (fdq) the entry's fdx, not the decoder
      // MSR[FP] as committed: every MSR write redirects (603e 4.5.8)
      ex_fpun    <= id_u.fp && id_s0 && !msr_q[13] && !q_pd.ifault;
      ex_fsw     <= (h_fser && !(FCR && h_fcm) && !q_pd.ifault) || h_rfi || h_mtmsr;
      ex_fsc     <= FCR && h_fcm && !q_pd.ifault;
      ex_fsx     <= q_pd.ffsx;
      ex_f2c     <= q_pd.ff2c;
      ex_mw      <= q_pd.fmw;
      // (mcrfs from the raw word, not the decoder's fsop: the field is used
      // only by an FPSCR op, and of those only mcrfs has opcode 63, xo 64)
      ex_fsfld   <= (q_hi[31:26] == 6'd63 && q_hi[10:1] == 10'd64) ? q_hi[20:18] : q_hi[25:23];
    end
    if (x_en[1]) begin
      // the uop's data loads whenever EX is free; only ex_valid waits on the
      // redirect decision (R23 timing)
      ex_u.insn <= id_u.insn;
      ex_u.crf_src <= id_u.crf_src;
      ex_u.bkind <= id_u.bkind;
      ex_u.bo <= id_u.bo;
      ex_u.bi <= id_u.bi;
      ex_u.lk <= id_u.lk;
      ex_u.aa <= id_u.aa;
      ex_u.crop <= id_u.crop;
      ex_u.crbd <= id_u.crbd;
      ex_u.crba <= id_u.crba;
      ex_u.crbb <= id_u.crbb;
      ex_u.crm <= id_u.crm;
      ex_u.spr <= id_u.spr;
      ex_bd      <= q_hi[27] ? {{6{q_hi[25]}}, q_hi[25:2], 2'b00}            // b (18), else bc (16)
                             : {{16{q_hi[15]}}, q_hi[15:2], 2'b00};
      ex_pred    <= id_pred;
      ex_isync   <= h_isync;
      ex_bk      <= {q_pd.bslot, q_pd.bpp, q_pd.bsq};
    end
    if (x_en[2]) begin
      ex_u.valid <= id_u.valid;
      ex_u.ra <= id_u.ra;
      ex_u.rb <= id_u.rb;
      ex_u.rs <= id_u.rs;
      ex_u.a_zero <= id_u.a_zero;
      ex_u.x_from_s <= id_u.x_from_s;
      ex_u.a_used <= id_u.a_used;
      ex_u.b_used <= id_u.b_used;
      ex_u.s_used <= id_u.s_used;
      ex_u.bsel <= id_u.bsel;
      ex_u.imm <= id_u.imm;
      ex_u.cin <= id_u.cin;
      ex_u.set_ca <= id_u.set_ca;
      ex_u.oe <= id_u.oe;
      ex_u.rc <= id_u.rc;
      ex_u.mb <= id_u.mb;
      ex_u.me <= id_u.me;
      ex_u.rlw_insert <= id_u.rlw_insert;
      ex_u.op    <= id_opf;                          // (= id_u.op)
      ex_rk      <= id_rk;
      ex_rsel    <= id_rsel;
      ex_msg     <= id_opf != OP_MULHU;
      ex_mask    <= id_mask;
    end
    if (x_en[3]) begin
      ex_u.pc <= id_u.pc;
      ex_u.rd_we <= id_u.rd_we;
      ex_u.rd <= id_u.rd;
      ex_u.crf <= id_u.crf;
      ex_u.msize <= id_u.msize;
      ex_u.msigned <= id_u.msigned;
      ex_u.brev <= id_u.brev;
      ex_u.reserve <= id_u.reserve;
      ex_u.cond <= id_u.cond;
      ex_u.st_update <= id_u.st_update;
      ex_u.cop <= id_u.cop;
      ex_u.icbi <= id_u.icbi;
      ex_u.sync <= id_u.sync;
      ex_u.priv <= id_u.priv;
      ex_u.last <= id_u.last;
      ex_ld      <= id_opf == OP_LOAD || h_mfsr;
      ex_ls      <= id_opf == OP_LOAD || id_opf == OP_STORE;
      ex_isl     <= id_opf == OP_LOAD;                 // (isr)
      ex_iss     <= id_opf == OP_STORE;
      ex_md      <= id_rsel[7] && !q_pd.ifault;       // a marker's word is not run
      ex_first   <= id_s0;
      ex_lsm     <= q_pd.crack == 2'd2;                 // lmw / stmw
      ex_msw     <= id_mw && id_s0 && !q_pd.ifault;   // (an update load's second uop is its add)
      ex_msh     <= id_mh && id_s0 && !q_pd.ifault;
      ex_step    <= id_step;
      ex_ifault  <= q_pd.ifault;
      ex_lar     <= q_pd.lar && !q_pd.ifault;
      ex_spr_idx <= id_spr_idx;
    end
    if (x_en[4]) begin
      // (mcr) mx.crm's op kinds, as the case below reads ex_u
      // (mcr2) mcr's kinds from the queue head's predecoded CR-writer kind (q_pd.ck: [2] mtcrf, [1] a field --
      // mcrf or mcrxr --, [0] a CR logic bit) and its op (cmp / cmpl), with id_s0 as ctk4's: as compares of id_opf they
      // were behind the decoder's overrides (r7stk13_s3's worst: a queue entry -> u_dec|Equal38 -> Selector0 x4 ->
      // id_opf[1] -> ex_kf, -0.851 / -0.928)
      ex_kf      <= id_s0 && (q_pd.ck[1] || q_pd.pop == OP_CMP || q_pd.pop == OP_CMPL);
      ex_kb      <= id_s0 && q_pd.ck[0];
      ex_kt      <= id_s0 && q_pd.ck[2];
      ex_k0      <= id_u.rc || (id_opf == OP_STORE && id_u.cond);
      // (ctk3) from the queue head's registers, not id_opf
      ex_kbc     <= id_s0 && q_pd.w_ctr && !q_hi[28];                 // bc / bclr decrementing CTR
      ex_kmc     <= id_s0 && q_pd.w_ctr && q_hi[28];                  // mtspr CTR
      ex_klb     <= id_s0 && q_pd.w_lr && !q_hi[28];                  // a branch with LK
      ex_klm     <= id_s0 && q_pd.w_lr && q_hi[28];                   // mtspr LR
      ex_ksb     <= id_s0 && q_pd.pop == OP_BRANCH;
      // (ctk4) an mtspr of SPR 1, 8 or 9 is exactly one with w_xer, w_lr or w_ctr (mtspr's own table entry sets no
      // XER flag), so ex_kss reads those, not mf_sel: ctk3's mf_sel compare put two loads on a queue bit of the
      // move-from's forward (r7ctk3_s1: u_q|g_sl[1].e0[22] 8 -> 10 loads -> ksp -> mfwd -> ex_mfv, -0.832)
      ex_kss     <= id_s0 && ((q_pd.pop == OP_MTSPR && !q_pd.w_xer && !q_pd.w_lr && !q_pd.w_ctr) || q_pd.pop == OP_MTSR);
      ex_kh0     <= id_s0 && q_pd.w_spr && q_pd.spr_idx == 6'd9;      // mtspr HID0
      ex_mfsr    <= h_mfsr;
      ex_mmuw    <= h_mmu || (q_pd.w_spr && id_spr_idx >= 6'd20 && id_spr_idx <= 6'd35);   // (w_spr: an mtspr)
      // writes an input of HASH1/HASH2: SDR1, DMISS, DCMP, IMISS, ICMP
      ex_hsrc    <= q_pd.w_spr && (id_spr_idx == 6'd8 || id_spr_idx == 6'd13 || id_spr_idx == 6'd14 ||
                                   id_spr_idx == 6'd17 || id_spr_idx == 6'd18);
      mf_t       <= id_mf_t;
      mf_th      <= id_mf_t;                         // (mft)
      ex_ltt     <= id_ltt;
      ex_ext_h   <= id_ext_h;
      ex_w_cr    <= q_pd.w_cr || q_pd.fwcr;
      ex_w_xer   <= q_pd.w_xer;
      ex_w_lr    <= q_pd.w_lr;
      ex_w_ctr   <= q_pd.w_ctr;
      ex_w_spr   <= q_pd.w_spr;
      ex_ck      <= q_pd.ck | {2'b00, q_pd.fck1, 1'b0};
      ex_kmsr    <= {h_kmsr2, h_rfi, h_mtmsr};
      ex_serc    <= h_kmsr2 || h_rfi || h_mtmsr || h_isync || q_pd.ifault ||
                    (id_u.fp && id_s0 && !msr_q[13] && !q_pd.ifault);   // as ex_kmsr, ex_isync, ex_ifault, ex_fpun
    end
  end

`ifdef VERILATOR
  // (s0) today's load of ex_u as a shadow: every field equal once both have loaded
  uop_t ex_s0sh;
  logic ex_s0o = 1'b0;
  always_ff @(posedge clk) if (!rst && !ex_hold) begin
    ex_s0sh <= id_u;
    ex_s0sh.op <= id_opf;
    ex_s0o <= 1'b1;
  end
  always_ff @(posedge clk) if (ex_s0o && ex_u != ex_s0sh) $fatal(1, "s0: ex_u against today's whole-struct load");
`endif

  // (mfv) the move-from value, loaded as EX is (id_mfv) or held with its selects (mf_now), chosen by its own
  // copy of EX's hold (mh_v); not loaded in reset, as before
  // (hcp) as 32 fixed registers: ena !rst, sload mh_v, asdata mf_now, d id_mfv (the same update), so mh_v
  // is the registers' sload with no LUT between
  wire        mfv_en = !rst;
  genvar mvb;
  generate for (mvb = 0; mvb < 32; mvb = mvb + 1) begin : g_mfv
    ppc_ffs u_mfv (.clk (clk), .d (id_mfv[mvb]), .asdata (mf_now[mvb]), .sload (mvb < 16 ? mh_v : mh_v2), .ena (mfv_en),
                   .q (ex_mfv[mvb]));   // (mfs) the upper half on u_fzm2
  end endgenerate
`ifdef VERILATOR
  logic [31:0] ex_mfv_sh;                              // today's update, for the check
  logic        mfv_ok = 1'b0;
  always_ff @(posedge clk) if (!rst) begin
    ex_mfv_sh <= mh_v ? mf_now : id_mfv; mfv_ok <= 1'b1;
  end
  always_ff @(posedge clk) if (!rst && mfv_ok && ex_mfv != ex_mfv_sh) $fatal(1, "hcp: ex_mfv against today's update");
`endif

  // ====================================================================== MEM
  // A load or store does not wait here for its answer: WB does. MEM holds
  // while WB does; for a replay's translation; for a small-unit result that
  // would reach WB in a cycle the FPU port writes (it writes in WB, which
  // never holds it); and for an op held until the FP state is settled
  // (m.fpser), which leaves the cycle after fs_idle was seen.
  //
  // Answers, in request order: d_valid is WB's while WB waits for one, else
  // MEM's (an answer a cycle after the request, or behind a WB that held).
  // MEM's uop made a request (RPX: a replay's request made pending counts until its translation faults)
  assign m_iss = m.req && (!m.rp || (m_rpx && !(sl_done && sl_bad)));
  wire wb_out = wb_valid && wb_iss && !wb_got;
  wire m_out  = m.valid && m_iss && !m_got;
  wire ans_wb = d_valid && wb_out;
  // LU2 (see "load-use 2"): from registers
  assign lu2_wbo = wb_out;
  assign lu2_m   = LU2 && m.valid && m_lsp_q && !m_got;
`ifdef VERILATOR
  always_ff @(posedge clk)   // (rsk)
    if (!rst && ((mx.is_load && !is_ld) || ((dq_el && mx.is_load) != (dq_e && mx.is_load))))
      $fatal(1, "rsk: mx.is_load without is_ld, or dq_el against dq_e for a load");
`endif
  assign lu2_cf  = ex_lsf && ans_wb && d_eok;
  assign lsh     = LU2 && ex_lsw && !lu2_cf;
  assign lu2_rl  = LU2 && ex_lsw && ans_wb && !lu2_cf;
  wire ans_m  = d_valid && !wb_out && m_out;
  // an FP load leaves once its word has been here a cycle (lfs's conversion
  // is registered: wb_c2) and the FPU port is free (wb_fpok)
  // (a split load's second word holds WB the cycle it arrives, its merge
  // registered: wb_sp1)
  assign wb_hold  = wb_valid && ((wb_out && (!d_valid || wb_sp1)) || (wb_fl && !wb_flok));
  assign wb_adv   = wb_valid && !wb_hold;
  // icbi: its set to the I-cache, MEM held until it is taken
  logic m_ibdone;
  assign icbi_req = m.valid && m.icbi && !m_ibdone;
  assign icbi_set = m.result[11:5];
  // as four products of at most six inputs, then their OR (it feeds EX's
  // hold and the fetch queue's pop): a small-unit result (m.fsm) is never a
  // replay, so !m.rp is not needed with it
  // (R140) d_valid is MEM's hold's only late input, so it comes in last: mh_dw (WB's request waits for
  // its answer, from registers) and m_dvok (d_valid's whole part, one LUT from the D-cache's register); the
  // rest is mh_e, from registers. Every commit enable as MEM is left is then its own decode and m_okb from
  // registers, and m_dvok at the last level (the spike's d_valid_q -> mh_1 -> mem_hold -> iu_clr -> the
  // BAT decode -> bat_*'s enables, -1.67 ns at 120 MHz, was four levels after the register)
  (* keep = 1 *) wire mh_1 = m.valid && wb_valid && wb_iss && !wb_got && wb_sp1;
  (* keep = 1 *) wire mh_2 = m.valid && wb_valid && wb_fl && (FLW ? fl_v && (fr_at[0] || wb_blk) : !(wb_got && wb_c2 && !fr_at[0] && !wb_blk));
  (* keep = 1 *) wire mh_3 = m.valid && ((m.rp && !sl_done) || (m.fsm && (fr_at[1] || wb_blk)));
  (* keep = 1 *) wire mh_4 = m.valid && ((m.fpser && !m_fsok) || (m.icbi && !m_ibdone && !icbi_ack));
  (* keep = 1 *) wire mh_e = mh_1 || mh_2 || mh_3 || mh_4;
  // (dvl) mh_dw a fixed cell of its four registers (u_bwe reads it next to d_valid); as a kept
  // wire the map built it on wb_out, a level deeper (probe/r28B_dvl v2)
  wire mh_dw;
  ppc_lut6 #(.M (64'h1000_1000_1000_1000)) u_mhd (.i ({1'b0, 1'b0, wb_valid, wb_iss, wb_got, wb_sp1}), .o (mh_dw));   // (dvl)
  (* keep = 1 *) wire m_dvok = !(wb_valid && wb_iss && !wb_got && !wb_sp1) || d_valid;   // (!mh_dw || d_valid, one LUT)
  assign mem_hold = mh_e || (m.valid && !m_dvok);
  // (s0) MEM's bank enable as ten fixed cells, one per group of m.* registers (the groups at MEM's block): each
  // = !rst && !mem_hold, since mem_hold = mh_e || (m.valid && !m_dvok) and m.valid && !m_dvok = m_vdw && !d_valid = hx_b1
  // (u_hxb1's check). i = {rst, hx_b1, mh_4, mh_3, mh_2, mh_1}, o = none of them: L2 from registers, about 58 loads each,
  // where one LUT after mem_hold drove all 575 at L4 (k13 s8: wb_valid -> mh_2 -> mh_e -> mem_hold -> it -> m.pc, a 2.73 ns hop)
  genvar mgk;
  generate for (mgk = 0; mgk < 10; mgk = mgk + 1) begin : g_men
    if (mgk == 3) begin : p
      ppc_lut6 #(.M (64'h0000_0000_0000_0001)) u_men (.i ({rst, hx_b1, mh_4, mh_3, mh_2, mh_1}), .o (m_en[mgk]));
    end else begin : n
      ppc_lut6 #(.M (64'h0000_0000_0000_0001)) u_men (.i ({rst, hx_b1, mh_4, mh_3, mh_2, mh_1}), .o (m_en[mgk]));
    end
  end endgenerate
  // (s0) EX's bank enable as five fixed cells at L3 (today one LUT of 283 loads at L4, after u_hxr's L3): ex_hold =
  // hx_s | hx_p | mh_1..4 | md_wait | ser_wait | hx_a | hx_b1 | LU2 & hx_b2c | mis_hold (u_hxr, hx_b, ex_hold_o). Shared:
  // mh_1b = mh_1 | hx_b1 from their six registers (L1), xh_a = rst | mh_1b | mh_2 | mh_3 | mh_4 | md_wait (L2), xh_b = hx_a |
  // LU2 & hx_b2c from hx_a's own inputs (L2); then u_xen[k] = !(xh_a | hx_s | hx_p | ser_wait | xh_b | mis_hold), all six L2
  function automatic logic [63:0] mh1b_mask();             // i = {d_valid, wb_sp1, wb_got, wb_iss, wb_valid, m.valid}
    for (int n = 0; n < 64; n++) mh1b_mask[n] = n[0] && n[1] && n[2] && !n[3] && (n[4] || !n[5]);
  endfunction
  function automatic logic [63:0] xha_mask();              // i = {md_wait, mh_4, mh_3, mh_2, mh_1b, rst}
    for (int n = 0; n < 64; n++) xha_mask[n] = n != 0;
  endfunction
  function automatic logic [63:0] xhb_mask();              // i = {0, hx_b2c, d_idle, d_rdy, ex_vsy, ex_vls}
    for (int n = 0; n < 64; n++) xhb_mask[n] = (n[0] && !n[2]) || (n[1] && !n[3]) || (LU2 && n[4]);
  endfunction
  function automatic logic [63:0] xen_mask();              // i = {mis_hold, xh_b, ser_wait, hx_p, hx_s, xh_a}
    for (int n = 0; n < 64; n++) xen_mask[n] = n == 0;
  endfunction
  localparam logic [63:0] MH1B_M = mh1b_mask(), XHA_M = xha_mask(), XHB_M = xhb_mask(), XEN_M = xen_mask();
  wire mh_1b, xh_a, xh_b;
  ppc_lut6 #(.M (MH1B_M)) u_mh1b (.i ({d_valid, wb_sp1, wb_got, wb_iss, wb_valid, m.valid}), .o (mh_1b));   // (s0)
  ppc_lut6 #(.M (XHA_M)) u_xha (.i ({md_wait, mh_4, mh_3, mh_2, mh_1b, rst}), .o (xh_a));                  // (s0)
  ppc_lut6 #(.M (XHB_M)) u_xhb (.i ({1'b0, hx_b2c, d_idle, d_rdy, ex_vsy, ex_vls}), .o (xh_b));            // (s0)
  genvar xgk;
  generate for (xgk = 0; xgk < 5; xgk = xgk + 1) begin : g_xen
    if (xgk == 2) begin : p
      ppc_lut6 #(.M (XEN_M)) u_xen (.i ({mis_hold, xh_b, ser_wait, hx_p, hx_s, xh_a}), .o (x_en[xgk]));
    end else begin : n
      ppc_lut6 #(.M (XEN_M)) u_xen (.i ({mis_hold, xh_b, ser_wait, hx_p, hx_s, xh_a}), .o (x_en[xgk]));
    end
  end endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (m_en != {10{!rst && !mem_hold}}) $fatal(1, "s0: m_en against !rst && !mem_hold");   // (s0) every cycle, in reset too
  always_ff @(posedge clk) if (x_en != {5{!rst && !ex_hold}}) $fatal(1, "s0: x_en against !rst && !ex_hold");   // (s0) every cycle, in reset too
  always_ff @(posedge clk) if (mh_1b != (mh_1 || hx_b1) || xh_a != (rst || mh_1 || hx_b1 || mh_2 || mh_3 || mh_4 || md_wait) ||
                             xh_b != (hx_a || (LU2 && hx_b2c)) || hx_r != (hx_s || hx_p || mh_1 || mh_2 || mh_3 || mh_4))
    $fatal(1, "s0: mh_1b / xh_a / xh_b / hx_r against their terms");   // (s0)
`endif
  // (R140) mh_2 / qh_2 with FLW: an FP load in WB (wb_fl) is never a small-unit result leaving WB (fw_wbs needs
  // !wb_isld), so fl_v && !fl_go is fl_v && (fr_at[0] || wb_blk), one LUT; through fl_go, WB's wb_fpw reached
  // MEM's commits six levels deep (c7_s1: wb_fpw -> du_pg, bat_brpn, fimm_q; -1.0 to -1.15 ns at 110 MHz)
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && FLW && wb_valid && wb_fl && (fl_v && !fl_go) != (fl_v && (fr_at[0] || wb_blk)))
      $fatal(1, "mh_2 without fl_go");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && mem_hold != (m.valid && (wb_hold || (m.rp && !sl_done) || (m.icbi && !m_ibdone && !icbi_ack) ||
                                         (m.fpw && !m.is_load && !m.rp && (fr_at[1] || wb_blk)) || (m.fpser && !m_fsok))))
      $fatal(1, "mem_hold products");
`endif
  // the small unit's result is valid in MEM's first cycle only (its operand
  // register takes EX's next uop), so it is kept for a MEM that holds
  logic [63:0] ms_res_q;
  wire  [63:0] ms_res_m = m_c2 ? ms_res_q : ms_res;
  always_ff @(posedge clk) begin
    if (rst || mem_adv) m_ibdone <= 1'b0;
    else if (icbi_ack)  m_ibdone <= 1'b1;
    if (rst || mem_adv) begin
      m_got  <= 1'b0;
      m_fsok <= 1'b0;
      m_fpxr <= 1'b0;
    end else begin
      if (ans_m) m_got <= 1'b1;
      if (m.valid && m.fpser && fs_idle) begin
        m_fsok <= 1'b1;
        m_fpxr <= fpx_cond;
      end
    end
    if (rst) m_c2 <= 1'b0;
    else     m_c2 <= m.valid && mem_hold;
    if (ans_m) m_dq <= d_rdata;
    if (!m_c2) ms_res_q <= ms_res;
    if (!m_c2) ms_sv_q  <= ms_sv;
    if (rst || mem_adv) m_dly <= 11'd0;
    else if (m.valid && m_dly != 11'h7FF) m_dly <= m_dly + 11'd1;
  end

  // tw / twi decided here, on registered operands; a fired trap redirects to
  // 0x700 from MEM and commits like any other exception
  wire m_trap = m.is_trap && (
                  (m.to[4] && $signed(m.ta) <  $signed(m.tb)) || (m.to[3] && $signed(m.ta) > $signed(m.tb)) ||
                  (m.to[2] && m.ta == m.tb) || (m.to[1] && m.ta < m.tb) || (m.to[0] && m.ta > m.tb));
  wire m_exc  = m.exc;                                  // sc / illegal commit at MEM exit

  // A fired trap commits and redirects from WB, one cycle on, from registered
  // state (R23 timing): nothing younger can have issued, since EX already
  // redirected the trap to its next instruction.
  logic        wb_trap;
  logic [31:0] wb_tsrr0, wb_tsrr1, wb_tmsr;
  always_ff @(posedge clk) begin
    if (rst) wb_trap <= 1'b0;
    else     wb_trap <= mem_adv && m_trap;
    wb_tsrr0 <= m.srr0;
    wb_tsrr1 <= m.srr1;
    wb_tmsr  <= m.msr;
  end
  // (mvb) m_advb as one fixed cell of m.valid and MEM's four hold products (hxm's shape, as u_hxr):
  // i = {0, m.valid, mh_4, mh_3, mh_2, mh_1}, o = m.valid && none of them = today's m.valid && !mh_e; mh_e -> m_advb was
  // a level of its own (rq22b s3 / s6, rq19 s7, rq14 s8: m.valid -> mh_2 -> mh_e -> m_advb -> the SPR / SRR enables).
  // u_mvs: the same cell, a private copy for srs_e0 / srs_e1 and the dsisr .. icmp block only (mem_advs).
  wire m_advb, m_advs;
  ppc_lut6 #(.M (64'h0001_0000_0001_0000)) u_mvb (.i ({1'b0, m.valid, mh_4, mh_3, mh_2, mh_1}), .o (m_advb));
  // (dvl) u_mvs without mh_1 (mvk), and mem_advs one cell u_mva of mvk and WB's registers with d_valid on its own
  // pin: mh_1 || (m.valid && mh_dw && !d_valid) = m.valid && wb_valid && wb_iss && !wb_got && (wb_sp1 || !d_valid), so
  // u_mva = mvk && !(wb_valid && wb_iss && !wb_got && (wb_sp1 || !d_valid)) is today's m_advs && m_dvok; wb_got and d_valid
  // one cell from mem_advs (k02b: wb_got -> mh_1 -> u_mvs -> mem_advs -> icmp / dcmp / dar / imiss .., L4, 328 rows, -184 ns)
  wire mvk;
  ppc_lut6 #(.M (64'h0100_0100_0100_0100)) u_mvs (.i ({1'b0, 1'b0, m.valid, mh_4, mh_3, mh_2}), .o (mvk));   // (dvl)
  assign m_advs = m.valid && !mh_e;                    // (today's u_mvs, for the checks only)
  wire mem_advs;
  ppc_lut6 #(.M (64'hF2FF_FFFF_0000_0000)) u_mva (.i ({mvk, wb_valid, wb_iss, wb_got, wb_sp1, d_valid}), .o (mem_advs));   // (dvl)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && m_advb != (m.valid && !mh_e)) $fatal(1, "mvb: u_mvb against m.valid && !mh_e");
  // (dvl) every cycle, in reset too: mvk, mem_advs and the BAT / micro-TLB enables against today's forms
  int dvl_cb = 0, dvl_cm = 0;                          // cover: a BAT write / mem_advs where d_valid decides (mh_dw)
  always_ff @(posedge clk) begin
      if (mh_dw != (wb_valid && wb_iss && !wb_got && !wb_sp1)) $fatal(1, "dvl: u_mhd against wb_valid && wb_iss && !wb_got && !wb_sp1");
      if (mvk != (m.valid && !(mh_2 || mh_3 || mh_4))) $fatal(1, "dvl: mvk against m.valid && !(mh_2 || mh_3 || mh_4)");
      if (mem_advs != (m_advb && m_dvok)) $fatal(1, "dvl: mem_advs against m_advb && m_dvok");
      if (bwe != ({16{m_okn && m_dvok}} & bwe_d)) $fatal(1, "dvl: u_bwe against m_okn && m_dvok && bwe_d");
      if (m_okb2 != (m.valid && !m.xc && !mh_2 && !m_fsmh) || m_wqb != (wb_valid && wb_iss && !wb_got) ||
          (m_okn && m_dvok) != (m_okb2 && !(m_wqb && (wb_sp1 || !d_valid)))) $fatal(1, "dvl2: u_bwe / okn' / wq against today's");   // (dvl2)
      if (!rst && m_okn && |bwe_d && mh_dw) dvl_cb <= dvl_cb + 1;
      if (!rst && m.valid && wb_valid && wb_iss && !wb_got && (wb_sp1 || mh_dw) && mvk) dvl_cm <= dvl_cm + 1;
    end
  final $display("dvl cover: BAT writes with mh_dw %0d, mem_advs cycles with WB waiting %0d", dvl_cb, dvl_cm);
`endif
  assign mem_adv  = m_advb && m_dvok;

  // a load's word to its value: lane, byte reversal, extension
  // (bo: the byte offset; a halfword at 1 is bytes 1-2, inside its word)
  function automatic logic [31:0] ld_align(input logic [31:0] w, input logic [1:0] sz, input logic [1:0] bo,
                                           input logic sx, input logic rv);
    logic [15:0] h;
    logic [7:0]  b;
    h = (bo == 2'd0) ? w[31:16] : (bo == 2'd1) ? w[23:8] : w[15:0];
    if (rv) h = {h[7:0], h[15:8]};
    b = w[5'd31 - {bo, 3'b000} -: 8];
    case (sz)
      2'd2:    ld_align = rv ? {w[7:0], w[15:8], w[23:16], w[31:24]} : w;
      2'd1:    ld_align = sx ? {{16{h[15]}}, h} : {16'd0, h};
      default: ld_align = {24'd0, b};
    endcase
  endfunction
  // a split load's value from its two words: bytes bo .. bo + size - 1 of
  // {w0, w1}, then byte reversal and extension
  function automatic logic [31:0] ld_mrg(input logic [31:0] w0, input logic [31:0] w1, input logic [1:0] sz,
                                         input logic [1:0] bo, input logic sx, input logic rv);
    logic [63:0] d;
    logic [31:0] v;
    logic [15:0] h;
    d = {w0, w1} << {bo, 3'b000};
    v = d[63:32];
    h = rv ? {v[23:16], v[31:24]} : v[31:16];
    ld_mrg = (sz == 2'd2) ? (rv ? {v[7:0], v[15:8], v[23:16], v[31:24]} : v) :
             (sz == 2'd1) ? (sx ? {{16{h[15]}}, h} : {16'd0, h}) : {24'd0, v[31:24]};
  endfunction
  logic [31:0] mis_w0;                                 // a split load's first word
  // WB's, on the forward path: the word straight from the port
  // (as an aligner, R108: each result byte one byte of the port's word by a select of WB's registers,
  // then zero or the sign, so the port's word is one LUT from a data bit of ld_val)
  function automatic logic [1:0] la_ix(input logic [1:0] r, input logic [1:0] sz, input logic [1:0] bo,
                                       input logic rv);
    logic [1:0] hb;                                    // the halfword's first byte: bo 0, 1, else 2
    hb = bo[1] ? 2'd2 : bo;
    case (sz)
      2'd2:    la_ix = rv ? 2'd3 - r : r;
      2'd1:    la_ix = hb + ((r[0] ^ rv) ? 2'd1 : 2'd0);
      default: la_ix = bo;
    endcase
  endfunction
  // (the byte selects, data and sign bits registered beside WB's fields, so wb_msize is not in front
  // of the port's word: la_jq, la_dq, la_sq, loaded as wb_msize is)
  logic [3:0][1:0] la_jq;
  logic [3:0]      la_dq;
  logic            la_sq;
  logic [3:0][7:0] la_dat;
  genvar lar;
  generate
  for (lar = 0; lar < 4; lar = lar + 1) begin : g_la
    wire [1:0] j = la_jq[lar];
    assign la_dat[lar] = d_rdata[31 - 8*j -: 8];
  end
  endgenerate
  wire         la_sgn = la_sq && la_dat[2][7];
  assign ld_val = {la_dq[0] ? la_dat[0] : {8{la_sgn}}, la_dq[1] ? la_dat[1] : {8{la_sgn}},
                   la_dq[2] ? la_dat[2] : 8'd0,        la_dq[3] ? la_dat[3] : 8'd0};
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && wb_valid && ld_val != ld_align(d_rdata, wb_msize, wb_boff, wb_msigned, wb_brev))   // (fields loaded)
      $fatal(1, "WB's aligner against ld_align: %08X %08X", ld_val, ld_align(d_rdata, wb_msize, wb_boff, wb_msigned, wb_brev));
`endif
  // MEM's, for an answer that came while the uop was in MEM: into wb_result
  // (the first word as it leaves WB, in the cycle it does: the second's answer
  // may come in that cycle, while it is in MEM)
  wire  [31:0] mis_w0_m = (wb_adv && wb_sp0) ? ldw : mis_w0;
  // One merge serves MEM's early answer (a split's second word, or any load:
  // its word twice) and WB's split second word arriving there (mg_wb): WB
  // then holds, so MEM's uop is not taking its value in that cycle.
  wire         mg_wb = wb_valid && wb_sp1 && !wb_got;
  wire  [31:0] mg_w1 = mg_wb ? d_rdata : (m_got ? m_dq : d_rdata);
  wire  [31:0] mg_w0 = mg_wb ? mis_w0 : m.sp1 ? mis_w0_m : mg_w1;
  wire  [1:0]  mg_sz = mg_wb ? wb_msize : m.msize;
  wire  [1:0]  mg_bo = mg_wb ? wb_boff : m.boff;
  wire         mg_sx = mg_wb ? wb_msigned : m.msigned;
  wire         mg_rv = mg_wb ? wb_brev : m.brev;
  // The merge as a load aligner (R108): each result byte is one byte of one of four words (the port's
  // d_rdata, m_dq, wb_dq, mis_w0), chosen by selects formed from registers, d_valid only choosing
  // between the port and mis_w0 for a split's first word still in WB; then zero or the sign. ld_mrg
  // on mg_w0 / mg_w1 put the word muxes, the 64-bit shift and the extension in line, seven levels
  // from the port into wb_result (the 100 MHz release build's d_rdata and d_valid -> wb_result).
  // (wb_adv && wb_sp0 is wb_valid && wb_sp0 && (wb_got || d_valid): a split's first word is an
  // integer access that made its request, asserted below)
  wire         mg_sp = !mg_wb && m.sp1;                // w0 is a split's first word
  wire         mg_hd = wb_valid && wb_sp0;             // ... and it is in WB
  wire         mg_1q = !mg_wb && m_got;                // w1 is m_dq, else the port's word
  // a result byte's source byte in {w0, w1} (0-7) for data, else zero or the sign (byte 2's top bit)
  function automatic logic [2:0] mg_ix(input logic [1:0] r, input logic [1:0] sz, input logic [1:0] bo,
                                       input logic rv);
    case (sz)
      2'd2:    mg_ix = {1'b0, rv ? 2'd3 - r : r} + {1'b0, bo};
      2'd1:    mg_ix = {1'b0, (r[0] ^ rv) ? 2'd1 : 2'd0} + {1'b0, bo};
      default: mg_ix = {1'b0, bo};
    endcase
  endfunction
  function automatic logic mg_isd(input logic [1:0] r, input logic [1:0] sz);
    mg_isd = sz == 2'd2 || (sz == 2'd1 && r[1]) || r == 2'd3;
  endfunction
  logic [3:0][7:0] mg_dat;                             // [r]: result byte r (0: bits 31:24), as data
  logic [3:0][1:0] mg_ws;                              // its word: 0 d_rdata, 1 m_dq, 2 wb_dq, 3 mis_w0
  logic [3:0][2:0] mg_bx;
  logic [3:0][2:0] mbx_q, wbx_q;                       // mg_ix of MEM's fields, of WB's
  (* keep = 1 *) wire [31:0] mg_dp;                    // the port's byte for each result byte
  genvar mgr;
  generate
  for (mgr = 0; mgr < 4; mgr = mgr + 1) begin : g_mg
    assign mg_bx[mgr] = mg_wb ? wbx_q[mgr] : mbx_q[mgr];   // (registered beside m and WB's fields)
    wire [1:0] j = mg_bx[mgr][1:0];
    wire [1:0] ws1 = mg_1q ? 2'd1 : 2'd0;              // w1's word
    // (a byte of w0 when the index is below 4)
    (* keep = 1 *) wire [1:0] ws = mg_bx[mgr][2] ? ws1 :
                                    mg_wb ? 2'd3 : !mg_sp ? ws1 : !mg_hd ? 2'd3 : wb_got ? 2'd2 :
                                    d_valid ? 2'd0 : 2'd3;
    assign mg_ws[mgr] = ws;
    assign mg_dp[31 - 8*mgr -: 8] = d_rdata[31 - 8*j -: 8];
    wire [7:0] bq = m_dq[31 - 8*j -: 8], bw = wb_dq[31 - 8*j -: 8], b0 = mis_w0[31 - 8*j -: 8];
    assign mg_dat[mgr] = ws == 2'd0 ? mg_dp[31 - 8*mgr -: 8] : ws == 2'd1 ? bq : ws == 2'd2 ? bw : b0;
  end
  endgenerate
  wire         mg_sgn = mg_sz == 2'd1 && mg_sx && mg_dat[2][7];
  wire  [31:0] ld_mg = {mg_isd(2'd0, mg_sz) ? mg_dat[0] : {8{mg_sgn}}, mg_isd(2'd1, mg_sz) ? mg_dat[1] : {8{mg_sgn}},
                        mg_isd(2'd2, mg_sz) ? mg_dat[2] : 8'd0,        mg_isd(2'd3, mg_sz) ? mg_dat[3] : 8'd0};
  assign ld_val_m = ld_mg;
`ifdef VERILATOR
  always_ff @(posedge clk) begin
    for (int r = 0; r < 4; r++)
      if (!rst && mg_bx[r] != mg_ix(r[1:0], mg_sz, mg_bo, mg_rv)) $fatal(1, "the merge's registered byte index");
    if (!rst && ld_mg != ld_mrg(mg_w0, mg_w1, mg_sz, mg_bo, mg_sx, mg_rv))
      $fatal(1, "the merge as an aligner against ld_mrg: %08X %08X", ld_mg, ld_mrg(mg_w0, mg_w1, mg_sz, mg_bo, mg_sx, mg_rv));
    if (!rst && wb_valid && wb_sp0 && (!wb_iss || wb_fl || wb_sp1))
      $fatal(1, "a split's first word in WB without its request, or an FP load");
  end
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && m.valid && m_pc4 != m.pc + 32'd4) $fatal(1, "m_pc4 against m.pc + 4");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && !mg_wb && m.valid && m.is_load && m.req && !m.rp && !m.xc && !m.sp1 && !m.sp0 &&
        ld_mg != ld_align(m_got ? m_dq : d_rdata, m.msize, m.boff, m.msigned, m.brev))
      $fatal(1, "the shared merge against ld_align for an unsplit load: %08X %08X sz %0d bo %0d rv %b w0 %08X w1 %08X", ld_mg, ld_align(m_got ? m_dq : d_rdata, m.msize, m.boff, m.msigned, m.brev), m.msize, m.boff, m.brev, mg_w0, mg_w1);
`endif

  always_ff @(posedge clk) begin                     // (crx) the copies, loaded with m
    if (rst) m_vcr <= 1'b0;
    else if (!mem_hold) m_vcr <= mv_a || (mv_b && !xl_rp);
    if (m_en[8]) begin                               // (s0) with m.cmp_we / m.mcrf0's group
      m_cwe2 <= mx.cmp_we;
      m_mcf2 <= mx.mcrf0;
    end
  end
  always_ff @(posedge clk) begin
    if (rst) begin
      m.valid <= 1'b0;
    end else if (!mem_hold) begin
      m.valid <= mv_a || (mv_b && !xl_rp);              // ((ex_adv || mis_go) && !m_kp, R140)
    end
    // (s0) the rest of the bank (today `m <= mx` and its companions under !rst && !mem_hold) by group, each
    // group on its own enable cell m_en[k]: (0) pc, (1) SRR0 / SRR1 and the exception's fields, (2) sprv / crm, (3) LR /
    // CTR, (4) result and the access, (5) the trap's operands and ya, (6) insn / VSID / to, (7) the D side and the page,
    // (8) CR / XER, (9) the rest; registers k06's map merges (m.pc / m_pc4 / m.srr0[1:0], m.insn / m.to, m.tb / m.ya)
    // share a group. Checked against a shadow of today's load below
    if (m_en[0]) begin
      m.pc <= mx.pc;
      m.srr0[1:0] <= mx.srr0[1:0];
      m_pc4 <= ex_u.pc + 32'd4;                         // mx.pc + 4
    end
    if (m_en[1]) begin
      m.exc <= mx.exc;
      m.srr0[31:2] <= mx.srr0[31:2];
      m.srr1 <= mx.srr1;
      m.xc <= mx.xc;
      m.xvec <= mx.xvec;
      m.tmiss <= mx.tmiss;
      m.imiss <= mx.imiss;
      m.dsi <= mx.dsi;
      m.dsb <= mx.dsb;
      m.irq <= mx.irq;
    end
    if (m_en[2]) begin
      m.sprv <= mx.sprv;
      m.crm <= mx.crm;
    end
    if (m_en[3]) begin
      m.lr <= mx.lr;
      m.ctr <= mx.ctr;
      m.ctr1 <= mx.ctr1;
    end
    if (m_en[4]) begin
      m.last <= mx.last;
      m.rd_we <= mx.rd_we;
      m.rd <= mx.rd;
      m.result <= mx.result;
      m.is_load <= mx.is_load;
      m.req <= mx.req;
      m.msize <= mx.msize;
      m.boff <= mx.boff;
      m.msigned <= mx.msigned;
      m.brev <= mx.brev;
      m.st <= mx.st;
      m.step <= mx.step;
      m.fpw <= mx.fpw;
      m.fsl <= mx.fsl;
      m.fhi <= mx.fhi;
      m.dz <= mx.dz;
      m.fsm <= mx.fsm;
      m.fld <= mx.fld;
    end
    if (m_en[5]) begin
      m.is_trap <= mx.is_trap;
      m.ta <= mx.ta;
      m.tb <= mx.tb;
      m.ya <= mx.ya;
    end
    if (m_en[6]) begin
      m.insn <= mx.insn;
      m.spr <= mx.spr;
      m.to <= mx.to;
      m.vsid <= mx.vsid;
    end
    if (m_en[7]) begin
      m.rp <= mx.rp;
      m.dbany <= mx.dbany;
      m.dbwi <= mx.dbwi;
      m.duwi <= mx.duwi;
      m.tch <= mx.tch;
      m.sp0 <= mx.sp0;
      m.sp1 <= mx.sp1;
      m.algn <= mx.algn;
      m.algd4 <= mx.algd4;
      m_xpg <= ea_x[31:12];
      m_x4  <= ex_s0ok;
      for (int r = 0; r < 4; r++) mbx_q[r] <= mg_ix(r[1:0], mx.msize, mx.boff, mx.brev);
      for (int r = 0; r < 4; r++) e_jq[r] <= la_ix(r[1:0], mx.msize, mx.boff, mx.brev);
      for (int r = 0; r < 4; r++) e_dq[r] <= mg_isd(r[1:0], mx.msize);
      m_lsp_q <= LU2 && dq_el && dq_n && dq_h && !hx_a && !hx_b && !d_we && d_op == 3'd0 && mx.is_load && mx.rd_we && !mx.fpw && !mx.sp0 && !mx.sp1 &&
                 !(mx.msize == 2'd1 && mx.msigned) &&
                 (LU2_AL || (!mx.brev && (mx.msize == 2'd2 || (mx.msize == 2'd1 && mx.boff == 2'd2) || (mx.msize == 2'd0 && mx.boff == 2'd3))));
    end
    if (m_en[8]) begin
      m.cr <= mcf_cr;                                  // (mcf) mx.cr with mcrf's field, as fixed cells
      m.xer <= mx.xer;
      m.rc0 <= mx.rc0;
      m.mcrf0 <= mx.mcrf0;
      m.cmp_we <= mx.cmp_we;
      m.cmpv <= mx.cmpv;
      m.cmpv[0] <= unc_d;                              // (unc) UN as one fixed cell (= mx.cmpv[0])
      m.crf <= mx.crf;
      m.crlb <= mx.crlb;
      m.crf4 <= mx.crf4;
      m.mtca <= mx.mtca;
      m.mtcb <= mx.mtcb;
    end
    if (m_en[9]) begin
      m.cr_we <= mx.cr_we;
      m.xer_we <= mx.xer_we;
      m.lr_we <= mx.lr_we;
      m.ctr_we <= mx.ctr_we;
      m.msr_we <= mx.msr_we;
      m.spr_we <= mx.spr_we;
      m.tb_we <= mx.tb_we;
      m.dec_we <= mx.dec_we;
      m.msr <= mx.msr;
      m.tbu <= mx.tbu;
      m.res_set <= mx.res_set;
      m.res_clr <= mx.res_clr;
      m.srw <= mx.srw;
      m.tlbie <= mx.tlbie;
      m.tlbl <= mx.tlbl;
      m.hsrc <= mx.hsrc;
      m.resync <= mx.resync;
      m.fscmp <= mx.fscmp;
      m.fflags <= mx.fflags;
      m.fpser <= mx.fpser;
      m.fcr1 <= mx.fcr1;
      m.fsx <= mx.fsx;
      m.fany <= mx.fany;
      m.icbi <= mx.icbi;
      m.hcfi <= mx.hcfi;
      m.rtm <= mx.rtm;
    end
    if (!mem_hold) m_rpq <= rp_c[1];                   // (rpd) its own D cell
    if (!mem_hold) m_rpv <= rp_c[1];                   // (fos) m_rpq's copy
    if (rst) m_rpx <= 1'b0;
    else if (!mem_hold) m_rpx <= ex_rpx && xl_rp && rp_ok && mx.req;   // (= d_xlp with the request, where m.valid is loaded; rpd: mx.rp's expression, not its cell)
    // CR1 as the FPSCR settles, for an arithmetic op with Rc = 1 held in MEM:
    // chosen by registers (the op is held until m_fsok), not by mem_hold
    if (m_c1w) begin
      m.cr[27:24] <= fpscr_q[31:28];
      m.crf4      <= fpscr_q[31:28];
    end
  end

`ifdef VERILATOR
  // (s0) today's load of m as a shadow: every field equal once both have loaded (m_s0o)
  mem_t m_s0sh;
  logic m_s0o = 1'b0;
  always_ff @(posedge clk) begin
    if (rst) m_s0sh.valid <= 1'b0;
    else if (!mem_hold) begin
      m_s0sh <= mx;
      m_s0sh.cmpv[0] <= unc_d;
      m_s0sh.cr <= mcf_cr;
      m_s0sh.valid <= mv_a || (mv_b && !xl_rp);
      m_s0o <= 1'b1;
    end
    if (m_c1w) begin
      m_s0sh.cr[27:24] <= fpscr_q[31:28];
      m_s0sh.crf4      <= fpscr_q[31:28];
    end
  end
  always_ff @(posedge clk) if (m_s0o && m != m_s0sh) $fatal(1, "s0: m against today's whole-struct load");
`endif

  // ------------------------------------------- MEM: page translation (replay)
  // The 603e's page translation for an access the micro-TLB could not serve
  // (5.4.3, figures 5-6, 5-7), from the registered EA: the segment register
  // EA[0-3] selects, then V, the VSID and EA[4-14] against both entries of the
  // set EA[15-19] selects. Direct-store segment: DSI, DSISR[5]; protection
  // (PEM table 7-10: key 0 reads all and writes all but PP = 11, key 1 reads
  // all but PP = 00 and writes only PP = 10): DSI, DSISR[4]; no entry: DTLB
  // miss on load or store; a store to an entry with C = 0: DTLB miss on store
  // (table 5-7), behind protection (table 4-3, priorities 10 and 11). Else the
  // translation fills the micro-TLB and the instruction is refetched.
  //
  // Two cycles: MEM holds the replay one cycle while the lookup's outcome is
  // registered (sl_*_q), then acts on it, so the arrays and compares feed
  // flip-flops only.
  // (a load's or store's EA, or for a split's second word that page's first byte; the page from EX's ea_x,
  // m_xpg, and DMISS / DAR from m_xea)
  wire [31:0] sl_ea   = {m_xpg, m.result[11:0]};
  wire [31:0] m_xea   = {m_xpg, m.result[11:0] & {12{!m_x4}}};
  wire [31:0] sl_sr   = dsr_q;
  wire [62:0] sl_t0   = dt0_q;
  wire [62:0] sl_t1   = dt1_q;
  wire        sl_h0   = sl_t0[62] && sl_t0[61:38] == sl_sr[23:0] && sl_t0[37:27] == sl_ea[27:17];
  wire        sl_h1   = sl_t1[62] && sl_t1[61:38] == sl_sr[23:0] && sl_t1[37:27] == sl_ea[27:17];
  wire        sl_hit  = sl_h0 || sl_h1;
  wire [62:0] sl_e    = sl_h0 ? sl_t0 : sl_t1;         // a double hit takes way 0
  wire        sl_key  = msr_q[MSR_PR] ? sl_sr[29] : sl_sr[30];
  wire        sl_t    = sl_sr[31];
  wire        sl_rok  = !sl_key || sl_e[1:0] != 2'd0;
  wire        sl_wpp  = sl_key ? sl_e[1:0] == 2'd2 : sl_e[1:0] != 2'd3;
  // a DBAT hit here is a BAT protection fault: one that allowed the access
  // would have served it in EX (DSI, DSISR[4]; the BAT outranks the page path).
  // The hit is EX's (m.dbany, area R179): db_hit there is the same match, under the same MSR[PR], on the
  // page m_xpg registers from the same ea_x, and nothing it depends on moves between: a BAT is written from
  // MEM (bat_we_e), so never while a younger access holds MEM, and with translation on the write resyncs
  // (m.resync), so the access behind it in EX is refetched; MSR[PR] changes only with a redirect. MEM's own
  // re-match (four BAT compares on sl_ea) is kept under VERILATOR and checked.
  wire        sl_bat  = m.dbany;
`ifdef VERILATOR
  logic [3:0] sl_bh;
  always_comb
    for (int k = 0; k < 4; k++)
      sl_bh[k] = bat_match(sl_ea[31:17], bat_bepi[4 + k], bat_bl[4 + k], msr_q[MSR_PR] ? bat_vp[4 + k] : bat_vs[4 + k]);
  always_ff @(posedge clk)
    if (!rst && m.valid && m.rp && (|sl_bh) != m.dbany) $fatal(1, "MEM's DBAT hit from EX against the re-match");
`endif
  wire        sl_prot = sl_bat || (!sl_t && sl_hit && (m.st ? !sl_wpp : !sl_rok));
  // The registered outcomes below from each way's own fields, the hit
  // choosing last: through sl_e (the hit's mux of the entry) the protection
  // and C terms sat behind the tag compare, and the DTLB read address into
  // sl_tm_q / sl_dsi_q led a D-36 cached full build. pd_w: the access is
  // refused by way w's PP under the key; ok_w: a store may use way w (PP,
  // key, C), as sl_w_q.
  function automatic logic sl_pf(input logic [1:0] pp, input logic key, input logic st);
    sl_pf = st ? !(key ? pp == 2'd2 : pp != 2'd3) : !(!key || pp != 2'd0);
  endfunction
  wire        sl_pd0  = sl_pf(sl_t0[1:0], sl_key, m.st);
  wire        sl_pd1  = sl_pf(sl_t1[1:0], sl_key, m.st);
  wire        sl_cs0  = m.st && !sl_pd0 && !sl_t0[6];    // a store to an allowed entry with C = 0
  wire        sl_cs1  = m.st && !sl_pd1 && !sl_t1[6];
  wire        sl_prw  = sl_h0 ? sl_pd0 : sl_h1 && sl_pd1;   // the hit's PP refuses it
  wire        sl_csw  = sl_h0 ? sl_cs0 : sl_h1 ? sl_cs1 : 1'b1;   // a miss, or C = 0 on a store
  wire        sl_dsi_n = sl_bat || (!sl_t ? sl_prw : 1'b1);
  wire        sl_tm_n  = !sl_bat && !sl_t && sl_csw;
  wire        sl_prot_n = sl_bat || (!sl_t && sl_prw);
  function automatic logic sl_wf(input logic [1:0] pp, input logic key, input logic c);
    sl_wf = (key ? pp == 2'd2 : pp != 2'd3) && c;
  endfunction
  wire        sl_w_n   = sl_h0 ? sl_wf(sl_t0[1:0], sl_key, sl_t0[6]) : sl_wf(sl_t1[1:0], sl_key, sl_t1[6]);
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst &&
        (sl_dsi_n != ((!sl_bat && sl_t) || sl_prot) ||
         sl_tm_n != (!sl_bat && !sl_t && (!sl_hit || (m.st && !sl_prot && !sl_e[6]))) ||
         sl_prot_n != sl_prot || sl_w_n != (sl_wpp && sl_e[6])))
      $fatal(1, "slow translation's per-way outcome against the hit's entry");
`endif
  logic       sl_done, sl_dsi_q, sl_tm_q, sl_prot_q, sl_t_q, sl_key_q, sl_way_q, sl_w_q;
  (* dont_merge *) logic sl_dne;                     // (fos) = sl_done, for the capture's enables
  // (mkp) m_kp = m.valid && ((m.rp && (kg_a || kg_b)) || kg_r || kg_d), each term one cell of registers:
  // kg_a = the replay's fault part (sl_done ...), kg_b = m_kpe without m.valid / m.rp, kg_r = resync / rtm / m_fpxr /
  // algn, kg_d = dcbz's alignment (m_algc's other part)
  function automatic logic [63:0] mkp_mask(input int k);
    for (int n = 0; n < 64; n++)
      case (k)
        // {sl_done, m.tch, sl_dsi_q, sl_tm_q, rpe_q, m_rpx}: i5 sl_done ... i0 m_rpx
        0: mkp_mask[n] = n[5] && !(n[4] && (n[3] || n[2])) && !((n[1] || n[0]) && !n[3] && !n[2]);
        // {sl_done x3, m.tch, rpe_q, m_rpx}: RPE && !m_rpx && !m.tch && !sl_done && !rpe_q
        1: mkp_mask[n] = RPE && !n[0] && !n[2] && !n[5] && !n[1];
        // {m.algn, m.algn, m.resync, m.rtm, m_fpxr, m.algn}
        2: mkp_mask[n] = n[0] || n[1] || n[2] || n[3];
        // {m.dz, m.rp, msr_q[DR], m.dbany, m.dbwi, m.duwi}: dz && !rp && DR && (dbany ? dbwi : duwi)
        3: mkp_mask[n] = n[5] && !n[4] && n[3] && (n[2] ? n[1] : n[0]);
        // {m.valid, m.rp, kg_a, kg_b, kg_r, kg_d}
        default: mkp_mask[n] = n[5] && ((n[4] && (n[3] || n[2])) || n[1] || n[0]);
      endcase
  endfunction
  localparam logic [63:0] MKP_A = mkp_mask(0), MKP_B = mkp_mask(1), MKP_R = mkp_mask(2), MKP_D = mkp_mask(3),
                          MKP_K = mkp_mask(4);
  wire kg_a, kg_b, kg_r, kg_d;
  ppc_lut6 #(.M (MKP_A)) u_kga (.i ({sl_done, m.tch, sl_dsi_q, sl_tm_q, rpe_q, m_rpx}), .o (kg_a));
  ppc_lut6 #(.M (MKP_B)) u_kgb (.i ({sl_done, sl_done, sl_done, m.tch, rpe_q, m_rpx}), .o (kg_b));
  ppc_lut6 #(.M (MKP_R)) u_kgr (.i ({m.algn, m.algn, m.resync, m.rtm, m_fpxr, m.algn}), .o (kg_r));
  ppc_lut6 #(.M (MKP_D)) u_kgd (.i ({m.dz, m.rp, msr_q[MSR_DR], m.dbany, m.dbwi, m.duwi}), .o (kg_d));
  ppc_lut6 #(.M (MKP_K)) u_mkp (.i ({m.valid, m.rp, kg_a, kg_b, kg_r, kg_d}), .o (m_kp));
  // (mkc) the copy for rd_c: input j is u_mkp's input (j + 1) % 6
  function automatic logic [63:0] rot_mask(input logic [63:0] m, input int k);
    logic [5:0] v;
    for (int n = 0; n < 64; n++) begin
      for (int t = 0; t < 6; t++) v[t] = n[(t - k + 6) % 6];
      rot_mask[n] = m[v];
    end
  endfunction
  localparam logic [63:0] MKP_KR = rot_mask(MKP_K, 1);
  ppc_lut6 #(.M (MKP_KR)) u_mkpr (.i ({kg_d, m.valid, m.rp, kg_a, kg_b, kg_r}), .o (m_kpr));
  // (fkd) fimm_q's replay term, m_kill && m.rp && !sl_flt && m.step == 1, without u_mkpf (mkf, the
  // copy of m_kp): under m.rp kg_d is 0 (dcbz's alignment kill needs !m.rp), so the term is m.valid && m.rp && step 1 &&
  // !wb_hold && ((kg_a || kg_b) && !sl_flt || kg_r && !sl_flt), formed as four cells: u_fke {m.valid, m.rp, step[4:1]},
  // u_fku (kg_a || kg_b) && !sl_flt on their six registers, u_fkf sl_flt without m.rp, and u_fka of those, kg_r,
  // step[0] and wb_hold. Before: m.duwi -> u_kgd -> u_mkpf -> always66 -> fimm_q's enable, L4 for a dead input
  // (rq33_120, 4 fits at 120 MHz: 32 rows, -31.5 ns; m.algn -> u_kgr -> u_mkpf, sl_dsi_q -> comb -> im_rp, 51 rows more)
  // (k01) With fimm (fimm, above) RPX makes fimm_q a constant, so the term has no load there: its cells are
  // built for synthesis only at RPX = 0, where they replace u_mkpf as fkd did, and under VERILATOR at either RPX, so that
  // fkd's own check below runs in every bench
  function automatic logic [63:0] fkd_mask(input int k);
    logic [5:0] v;
    logic       ka, kb, flt;
    for (int n = 0; n < 64; n++) begin
      v = n[5:0];
      case (k)
        // u_fku {sl_done, m.tch, sl_dsi_q, sl_tm_q, rpe_q, m_rpx}: (kg_a || kg_b) && !sl_flt, m.rp set
        0: begin
             ka = MKP_A[v];
             kb = MKP_B[{v[5], v[5], v[5], v[4], v[1], v[0]}];
             flt = v[5] && (v[3] || v[2]) && !v[4];
             fkd_mask[n] = (ka || kb) && !flt;
           end
        // u_fkf {sl_done, m.tch, sl_dsi_q, sl_tm_q, -, -}: sl_flt, m.rp set
        1: fkd_mask[n] = v[5] && (v[3] || v[2]) && !v[4];
        // u_fke {m.valid, m.rp, m.step[4:1]}
        2: fkd_mask[n] = v[5] && v[4] && v[3:0] == 4'd0;
        // u_fka {fk_e, m.step[0], wb_hold, fk_u, kg_r, fk_f}
        default: fkd_mask[n] = v[5] && v[4] && !v[3] && (v[2] || (v[1] && !v[0]));
      endcase
    end
  endfunction
  localparam logic [63:0] FKD_U = fkd_mask(0), FKD_F = fkd_mask(1), FKD_E = fkd_mask(2), FKD_A = fkd_mask(3);
  wire fk_u, fk_f, fk_e;
`ifdef VERILATOR
  localparam bit FKD_ON = 1'b1;
`else
  localparam bit FKD_ON = !RPX;
`endif
  generate if (FKD_ON) begin : g_fkd
    ppc_lut6 #(.M (FKD_U)) u_fku (.i ({sl_done, m.tch, sl_dsi_q, sl_tm_q, rpe_q, m_rpx}), .o (fk_u));
    ppc_lut6 #(.M (FKD_F)) u_fkf (.i ({sl_done, m.tch, sl_dsi_q, sl_tm_q, 1'b0, 1'b0}), .o (fk_f));
    ppc_lut6 #(.M (FKD_E)) u_fke (.i ({m.valid, m.rp, m.step[4:1]}), .o (fk_e));
    ppc_lut6 #(.M (FKD_A)) u_fka (.i ({fk_e, m.step[0], wb_hold, fk_u, kg_r, fk_f}), .o (fk_a));
  end else begin : g_fkd0
    assign {fk_u, fk_f, fk_e, fk_a} = 4'd0;
  end endgenerate
  // (mkr) the copy for the redirect (redirect_pc_b's select, rdl_r): input j is u_mkp's input (j + 3) % 6
  localparam logic [63:0] MKP_KB = rot_mask(MKP_K, 3);
  ppc_lut6 #(.M (MKP_KB)) u_mkpb (.i ({kg_b, kg_r, kg_d, m.valid, m.rp, kg_a}), .o (m_kpb));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && m_kpb != m_kp) $fatal(1, "mkr: m_kp's copy for the redirect");
`endif
`ifdef VERILATOR
  // (fkd) every cycle, reset or not
  always_ff @(posedge clk) if (fk_a != (m_kp && !wb_hold && m.rp && !sl_flt && m.step == 5'd1)) $fatal(1, "fkd: fimm_q's replay term");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && m_kpr != m_kp) $fatal(1, "mkc: m_kp's copy");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (R1C && !rst && m_kp != (m_kp1 || m_kp2)) $fatal(1, "mkp: m_kp by cells");
`endif
  logic [19:0] sl_pa0_q, sl_pa1_q;                      // both ways' RPN, chosen at the fill
  logic [3:0]  sl_wimg0_q, sl_wimg1_q;                  // and WIMG
  logic        sl_h0_q;
  logic [23:0] sl_vsid_q;
  always_ff @(posedge clk) begin
    if (rst || mem_adv) sl_done <= 1'b0;
    else if (m.valid && m.rp && !dtw_q) sl_done <= 1'b1;   // (a DTLB write on the edge into it: read again)
    if (rst || mem_adv) sl_dne <= 1'b0;                 // (fos) sl_done's copy
    else if (m.valid && m.rp && !dtw_q) sl_dne <= 1'b1;
    // RPE: the replay in MEM has had its early refetch (the kill went out; WB's hold can delay it a cycle, and then
    // the refetch comes after the lookup as before)
    if (rst || mem_adv || !RPE) rpe_q <= 1'b0;
    else if (m_kpe && !wb_hold) rpe_q <= 1'b1;
    if (!sl_dne) begin                                // (fos: sl_done's copy)
      sl_t_q    <= !sl_bat && sl_t;
      sl_prot_q <= sl_prot_n;
      sl_dsi_q  <= sl_dsi_n;
      sl_tm_q   <= sl_tm_n;
      sl_key_q  <= sl_key;
      // SRR1[WAY]: replacement order, or for a store that hit an entry with
      // C = 0 the way that hit, so the handler's tlbld replaces it
      sl_way_q  <= (sl_hit && m.st) ? !sl_h0 : lr_rd;   // (lru) dlru[sl_ea[16:12]] but under an ITLB miss
      sl_w_q    <= sl_w_n;                  // a store may use it: PP, key, C
      sl_pa0_q  <= sl_t0[26:7];
      sl_pa1_q  <= sl_t1[26:7];
      sl_wimg0_q <= sl_t0[5:2];
      sl_wimg1_q <= sl_t1[5:2];
      sl_h0_q   <= sl_h0;
      sl_vsid_q <= sl_sr[23:0];
    end
  end
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (sl_dne != sl_done || wb_gtl != wb_got || m_rpv != m_rpq || (m.valid && m_rpv != m.rp)))
      $fatal(1, "fos: a copy against its original (sl_dne %b / %b, wb_gtl %b / %b, m_rpv %b / %b)",
             sl_dne, sl_done, wb_gtl, wb_got, m_rpv, m_rpq);
`endif
  wire        sl_bad  = sl_dsi_q || sl_tm_q;           // (registers; with sl_done, the lookup's outcome)
  wire        sl_flt  = m.rp && sl_done && (sl_dsi_q || sl_tm_q) && !m.tch;
  // RPX: a replay whose pending request is let go (its page given, sl_done) has no replay's effects: it is the
  // uop it was, completing (m_rpe: a replay until then); the page goes to the D-cache once
  // the lookup is done, or the request is dropped with the fault (once, m_xs)
  wire        m_rpe   = m.rp && !(m_rpx && sl_done && !sl_bad);
  assign      d_xgo   = RPX && m.valid && m.rp && m_rpx && sl_done && !sl_bad && !m_xs;
  assign      d_xcan  = RPX && m.valid && m.rp && m_rpx && sl_done && sl_bad && !m_xs;
  assign      d_xpa   = sl_h0_q ? sl_pa0_q : sl_pa1_q;
  assign      d_xwimg = sl_h0_q ? sl_wimg0_q : sl_wimg1_q;
  always_ff @(posedge clk)
    if (rst || mem_adv) m_xs <= 1'b0;
    else if (d_xgo || d_xcan) m_xs <= 1'b1;
`ifdef VERILATOR
  // RPX: a pending replay in MEM made its request with d_xlp as it left EX, and leaves MEM only once its page
  // or its drop has gone
  logic rpx_rq;
  always_ff @(posedge clk) begin
    if (!mem_hold) rpx_rq <= d_req && d_xlp;
    if (!rst && m.valid && (m.rp && m_rpx) != rpx_rq) $fatal(1, "RPX: MEM's pending replay against the request made");
    if (!rst && mem_adv && m.rp && m_rpx && !m_xs && !d_xgo && !d_xcan) $fatal(1, "RPX: a pending replay leaves MEM unresolved");
    if (!rst && d_req && d_xlp && !(ex_adv && mx.rp && mx.req && ex_rpx && !m_kp)) $fatal(1, "RPX: d_xlp without the replay going to MEM");
  end
`endif
  // dcbt / dcbtst whose translation faults: a no-op (603e 3.7.2)
  assign      tnop    = m.rp && sl_done && (sl_dsi_q || sl_tm_q) && m.tch;

  // what commits for an exception, from EX or from MEM's translation
  wire        m_noef  = m.xc || m_rpe || m_algc;       // in place of the uop: none of its own effects
  wire        m_fpxk  = m.valid && m_fpxr;
  wire        m_alg   = m.valid && m_algc;             // alignment (dcbz), 4.5.6
  wire        m_xcp   = m_exc || m.xc || sl_flt || m_fpxk || m_alg;
  wire        m_tmiss = m.rp ? sl_flt && sl_tm_q : m.xc && m.tmiss;
  wire        m_dsi   = m.rp ? sl_flt && sl_dsi_q : m.xc && m.dsi;
  wire [2:0]  m_dsb   = m.rp ? {sl_prot_q, sl_t_q, m.st} : m.dsb;
  wire [23:0] m_vsid  = m_rpv ? sl_vsid_q : m.vsid;   // (fos: m.rp's copy)
  wire [12:0] m_xvec  = m_algc ? 13'h0600 : !m.rp ? m.xvec : sl_dsi_q ? 13'h0300 : m.st ? 13'h1200 : 13'h1100;
  wire [31:0] m_exmsr = (msr_q & ~MSR_XCLR) | {14'd0, sl_flt && sl_tm_q, 16'd0, msr_q[MSR_ILE]};
  wire [31:0] m_msrx  = (sl_flt || m_algc) ? m_exmsr : m.rp ? msr_q : m.msr;
  wire        m_s1tm  = m.rp && sl_tm_q;                // SRR1 per table 4-17
  wire [31:0] m_srr1x = m.rp ? (msr_q & SRR1_KEEP) |
                                         {12'd0, m_s1tm && sl_key_q, 1'b0, m_s1tm && sl_way_q, m_s1tm && m.st, 16'd0}
                               : m.srr1;
  // a TLB miss's SRR1 gets CR0 (table 4-17) from the committed CR, and an
  // ITLB miss its WAY from the committed replacement order, so both include
  // everything older
  wire [31:0] m_srr1c = m_srr1x | {m_tmiss ? cr_q[31:28] : 4'd0, 10'd0, m.imiss && lr_rd, 17'd0};   // (lru) ilru[m.pc[16:12]]

  // commit of special registers as the instruction leaves MEM; an exception or
  // a replay in a uop's place (m.xc, m.rp) commits only the exception's
  // (R140: m_dvok last; and from MEM's terms directly, not through mh_e and m_advb: with m.rp clear,
  // mh_3 is the small unit's term alone. m.rp -> mh_3 -> mh_e -> m_advb -> m_okb was four levels in front of
  // the BAT and micro-TLB enables, -1.78 ns in a ppc_cpu spike)
  (* keep = 1 *) wire m_ok1 = m.valid && !m_rpe && !m.xc && !m_algc;
  (* keep = 1 *) wire m_ok2 = !mh_1 && !mh_2 && !mh_4 && !(m.fsm && (fr_at[1] || wb_blk));
  (* keep = 1 *) wire m_fsmh = m.fsm && (fr_at[1] || wb_blk);   // (okw) m_ok2's small-unit term, for u_okn
  (* keep = 1 *) wire m_okb = m_ok1 && m_ok2;
  // (duk) the MMU enables' m_okb without the replay and alignment terms: those enables also need mtspr, mtsr,
  // tlbie or tlbld, which are never replay, dcbz or alignment-marked (checked below), so m_rpe = m_algc = 0 there
  // (duk2) a second copy for the other MMU / SPR enables, a fixed cell: i = {0, 0, 0, m_ok2, m.xc, m.valid}
  wire m_okn;
  // (okw) without mh_4: every reader is an MMU / SPR write, never icbi or FP-serializing
  ppc_lut6 #(.M (64'h0000_0002_0000_0002)) u_okn (.i ({1'b0, m_fsmh, mh_2, mh_1, m.xc, m.valid}), .o (m_okn));
  // (dvl2) u_okn without mh_1, and WB's request-waiting product, for the BAT enables only (u_bwe)
  wire m_okb2, m_wqb;
  ppc_lut6 #(.M (64'h0000_0022_0000_0022)) u_okb (.i ({1'b0, m_fsmh, mh_2, 1'b0, m.xc, m.valid}), .o (m_okb2));   // (dvl2)
  ppc_lut6 #(.M (64'h4040_4040_4040_4040)) u_wqb (.i ({3'd0, wb_valid, wb_iss, wb_got}), .o (m_wqb));   // (dvl2)
  // (okm) m_okm without mh_4, its own fixed cell: every reader is an MMU / SPR write, never icbi or FP-serializing
  wire m_okm;
  ppc_lut6 #(.M (64'h0000_0002_0000_0002)) u_okm (.i ({1'b0, m_fsmh, mh_2, mh_1, m.xc, m.valid}), .o (m_okm));
`ifdef VERILATOR
  always_ff @(posedge clk) if (R1C && !rst && m_okb != (m_advb && !m_noef)) $fatal(1, "m_okb by parts");
`endif
  wire        m_ok   = m_okb && m_dvok;
  // (dcp2) the decrementer's write enable as a kept net: without it (dcp's first build, p18_s8w) the map gave
  // each of dec_q's 32 bits m_okb itself (38 -> 71 loads on dec_pend's own row)
  (* keep = 1 *) wire dec_w = m_okn && m_dvok && m.dec_we;   // (duk2)
  wire [31:0] dec_nx = dec_w ? m.sprv : tb_tick ? dec_q - 32'd1 : dec_q;
  // (tbw) the time base's two write enables as the decrementer's (R140): from m_okb and MEM's own bits, m_dvok
  // joined last, where they were mem_adv && !m_noef && m.tb_we: mem_adv (m_advb, mh_e, mh_3 behind) was four LUTs
  // in front of tb_q's 64 enables (r5stk_s6's worst: sl_done -> mh_3 (91 loads) -> mh_e -> m_advb -> mem_adv ->
  // tb_q~0 -> tb_q~2 -> tb_q, -1.077 ns; r5stk4_s5 12 endpoints). m_ok = mem_adv && !m_noef (m_okb's check above).
  (* keep = 1 *) wire tb_wl_e = m_okn && m.tb_we && !m.tbu;   // (duk2)
  (* keep = 1 *) wire tb_wh_e = m_okn && m.tb_we && m.tbu;   // (duk2)
  wire        tb_wl  = tb_wl_e && m_dvok;
  wire        tb_wh  = tb_wh_e && m_dvok;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (tb_wl != (mem_adv && !m_noef && m.tb_we && !m.tbu) || tb_wh != (mem_adv && !m_noef && m.tb_we && m.tbu)))
      $fatal(1, "tbw: the time base's write enables");
`endif
  always_ff @(posedge clk) dec_wr <= !rst && m_okn && m_dvok && m.dec_we;   // (duk2)
  assign dec_val = dec_q;
  // (msq) msr_q as fixed registers: d = m_msrx, asdata = wb_tmsr (bit 6 with rst: the reset value 0x40, IP),
  // sclr = rst on the other bits, sload = rst || (wb_trap && !(MEM's write)), ena = rst || wb_trap || MEM's write; MEM's
  // write = m_advb && m_dvok && msq_wr (= mem_adv && (m.msr_we || sl_flt || m_fpxk || m_alg)). Today's update exactly.
  (* keep = 1 *) wire msq_wr = m.msr_we || sl_flt || m_fpxk || m_alg;
  // the two cells' masks as literals, i = {wr, m_dvok, m_advb, wb_trap, rst, rst}, mw = wr && m_dvok && m_advb: ena (MQE)
  // = n[0] || n[2] || mw, sload (MQL) = n[0] || (n[2] && !mw). (A mask function with a declaration in its loop was not
  // constant-evaluated by Quartus 17: Error 10192 at the first map; the literals equal it, checked in Verilator.)
  localparam logic [63:0] MQE_M = 64'hFFFA_FAFA_FAFA_FAFA, MQL_M = 64'hAAFA_FAFA_FAFA_FAFA;
  wire msq_e, msq_l;
  ppc_lut6 #(.M (MQE_M)) u_mqe (.i ({msq_wr, m_dvok, m_advb, wb_trap, rst, rst}), .o (msq_e));
  ppc_lut6 #(.M (MQL_M)) u_mql (.i ({msq_wr, m_dvok, m_advb, wb_trap, rst, rst}), .o (msq_l));
  // (msq2) the bits rsc's map keeps (0, 1, 4-6, 8-19) as fixed registers; bit 6 is one of them
  localparam logic [31:0] MSQ_K = 32'h000F_FF73;
  genvar mqb;
  generate for (mqb = 0; mqb < 32; mqb = mqb + 1) begin : g_msq
    if (mqb == 6) begin : g_ip
      ppc_ffr u_m (.clk (clk), .d (m_msrx[mqb]), .asdata (wb_tmsr[mqb] || rst), .sclr (1'b0), .sload (msq_l), .ena (msq_e),
                   .q (msr_q[mqb]));
    end else if (MSQ_K[mqb]) begin : g_z
      ppc_ffr u_m (.clk (clk), .d (m_msrx[mqb]), .asdata (wb_tmsr[mqb]), .sclr (rst), .sload (msq_l), .ena (msq_e),
                   .q (msr_q[mqb]));
    end else begin : g_p                               // (msq2) a bit the map removes: today's register
      logic r;
      always_ff @(posedge clk)
        if (rst) r <= 1'b0;
        else if (mem_adv && msq_wr) r <= m_msrx[mqb];    // MEM's write wins, as today
        else if (wb_trap) r <= wb_tmsr[mqb];
      assign msr_q[mqb] = r;
    end
  end endgenerate
`ifdef VERILATOR
  logic [31:0] msr_sh;                                 // today's update, for the check
  always_ff @(posedge clk) begin
    if (rst) msr_sh <= 32'h0000_0040;
    else begin
      if (wb_trap) msr_sh <= wb_tmsr;
      if (mem_adv && (m.msr_we || sl_flt || m_fpxk || m_alg)) msr_sh <= m_msrx;
    end
  end
  logic msq_ok = 1'b0;
  always_ff @(posedge clk) begin
    if (rst) msq_ok <= 1'b1;
    if (msq_ok && msr_q != msr_sh) $fatal(1, "msq: msr_q %08X against today's update %08X", msr_q, msr_sh);
    if (!rst && wb_trap && mem_adv && (m.msr_we || sl_flt || m_fpxk || m_alg))
      $display("MSQ_BOTH msq: wb_trap with MEM's MSR write in one cycle");
  end
`endif
  // (s1) CR / XER / LR / CTR committed without WB's wait: each group's enable one fixed cell of rst || (e1 && we),
  // e1 = m.valid && !m.xc && !mh_3 && !mh_4 (CR's cells: !(m.xc || m_mem) as one input, u_s1nr / u_s1nh), i = {rst, nx, we,
  // mh_4, mh_3, m.valid}, L2 from registers, and the register's ena with rst as its sclr (today mem_adv && !m_noef && we:
  // wb_valid -> mh_1 / mh_2 / m_dvok -> u_mvb / mem_adv -> the enable, L5). While MEM waits on WB its uop is frozen and
  // never killed, so the same value is written each cycle and the last write is the leave's. m_mem (a memory uop: its m_noef
  // may still change in MEM) keeps today's enable for CR 31:28 (stwcx.); no memory uop writes LR, CTR, XER or CR 27:0.
  function automatic logic [63:0] s1e_mask();             // i = {rst, nx, we, mh_4, mh_3, m.valid}
    for (int n = 0; n < 64; n++) s1e_mask[n] = n[5] || (n[0] && !n[1] && !n[2] && n[3] && !n[4]);
  endfunction
  localparam logic [63:0] S1E_M = s1e_mask();
  wire m_mem, s1_nr, s1_nh, s1_lr, s1_ctr, s1_xer, s1_crl, s1_crh;
  ppc_lut6 #(.M (64'hFFFE_FFFE_FFFE_FFFE)) u_s1m (.i ({2'b00, m.req, m.rp, m.dz, m.algn}), .o (m_mem));   // (s1)
  ppc_lut6 #(.M (64'hFFFF_FFFE_FFFF_FFFE)) u_s1nr (.i ({1'b0, m.xc, m.req, m.rp, m.dz, m.algn}), .o (s1_nr));   // (s1) m.xc || m_mem, for CR 27:0
  ppc_lut6 #(.M (64'hFFFF_FFFE_FFFF_FFFE)) u_s1nh (.i ({1'b0, m.xc, m.req, m.rp, m.dz, m.algn}), .o (s1_nh));   // (s1) m.xc || m_mem, for CR 31:28
  ppc_lut6 #(.M (S1E_M)) u_s1l (.i ({rst, m.xc, m.lr_we,  mh_4, mh_3, m.valid}), .o (s1_lr));    // (s1)
  ppc_lut6 #(.M (S1E_M)) u_s1c (.i ({rst, m.xc, m.ctr_we, mh_4, mh_3, m.valid}), .o (s1_ctr));   // (s1)
  ppc_lut6 #(.M (S1E_M)) u_s1x (.i ({rst, m.xc, m.xer_we, mh_4, mh_3, m.valid}), .o (s1_xer));   // (s1)
  ppc_lut6 #(.M (S1E_M)) u_s1r (.i ({rst, s1_nr, m.cr_we,  mh_4, mh_3, m.valid}), .o (s1_crl));   // (s1) CR 27:0, not memory (stwcx.'s crm[27:0] is 0: checked)
  ppc_lut6 #(.M (S1E_M)) u_s1h (.i ({rst, s1_nh, m.cr_we,  mh_4, mh_3, m.valid}), .o (s1_crh));   // (s1) CR 31:28, not memory
  wire s1_crhm = mem_adv && !m_noef && m.cr_we && m_mem;   // (s1) CR 31:28 of a memory uop (stwcx.): today's
  always_ff @(posedge clk) begin
    if (rst) begin
      res_q <= 1'b0;                                   // (s1) CR / XER / LR / CTR reset below, on their cells
      tb_q  <= 64'd0;
      dec_q <= 32'hFFFF_FFFF;
    end else begin
      // (tbw) the increment, then the writes (as before: a write in the cycle of a tick wins)
      if (tb_tick) tb_q <= tb_q + 64'd1;
      if (tb_wh) tb_q[63:32] <= m.sprv;
      if (tb_wl) tb_q[31:0]  <= m.sprv;
      dec_q <= dec_nx;
      if (mem_adv) begin
        if (!m_noef) begin                             // an exception in its place has no other effect
          if (m.res_set) res_q <= 1'b1;
          if (m.res_clr) res_q <= 1'b0;
        end
      end
    end
    // (s1) CR / XER / LR / CTR on their own cells (rst || e1 && we), from the first cycle MEM's uop is free of its
    // own holds; reset as before (the cell is 1 in reset, so rst is the sclr behind the cell's enable)
    if (s1_crl)                   cr_q[27:0]  <= rst ? 28'd0 : m_cr[27:0];
    if (s1_crh || (!rst && s1_crhm)) cr_q[31:28] <= rst ? 4'd0 : m_cr[31:28];
    if (s1_xer) xer_q <= rst ? 32'd0 : m.xer;
    if (s1_lr)  lr_q  <= rst ? 32'd0 : m.lr;
    if (s1_ctr) begin ctr_q <= rst ? 32'd0 : m.ctr; ctr1_q <= rst ? 1'b0 : m.ctr1; end
  end

`ifdef VERILATOR
  // (s1) today's commits of CR / XER / LR / CTR as shadows (sh_*), m_cr from the shadow (s1_mcr), the window
  // flag (an early write made, its uop not yet left), and every direct reader of the four registers against the shadows
  logic        s1_ewp;
  always_comb begin
    s1_mcrw = m.cmp_we ? {8{m.cmpv}} : m.mcrf0 ? {8{sh_cr[31:28]}} : m.cr;
    s1_mcrn = (sh_cr & ~m.crm) | (s1_mcrw & m.crm);
    s1_mcr  = s1_mcrn;
    if (m.rc0) s1_mcr[31:28] = m_cr0;
  end
  wire s1_any = s1_lr || s1_ctr || s1_xer || s1_crl || s1_crh;
  always_ff @(posedge clk) begin
    if (rst) begin
      sh_cr <= 32'd0; sh_xer <= 32'd0; sh_lr <= 32'd0; sh_ctr <= 32'd0; sh_ctr1 <= 1'b0;
    end else if (mem_adv && !m_noef) begin
      if (m.cr_we)  sh_cr  <= s1_mcr;
      if (m.xer_we) sh_xer <= m.xer;
      if (m.lr_we)  sh_lr  <= m.lr;
      if (m.ctr_we) begin sh_ctr <= m.ctr; sh_ctr1 <= m.ctr1; end
    end
    s1_ewp <= !rst && (s1_ewp || (s1_any && !mem_adv)) && !mem_adv;
  end
  wire [31:0] s1_xcr  = !s1_ewp || !m.cr_we ? sh_cr : m_mem ? {sh_cr[31:28], s1_mcr[27:0]} : s1_mcr;
  wire [31:0] s1_xxer = (s1_ewp && m.xer_we) ? m.xer : sh_xer;
  wire [31:0] s1_xlr  = (s1_ewp && m.lr_we)  ? m.lr  : sh_lr;
  wire [31:0] s1_xctr = (s1_ewp && m.ctr_we) ? m.ctr : sh_ctr;
  wire        s1_xc1  = (s1_ewp && m.ctr_we) ? m.ctr1 : sh_ctr1;
  wire        s1_dash = pw_bo[2] || (!sh_ctr1 ^ pw_bo[1]);
  wire        s1_dcsh = pw_bo[4] || sh_cr[5'd31 - i_data[20:16]] == pw_bo[3];
  wire [1:0]  s1_la1  = la_f(i_data, la_crb, la_ctb, sh_cr, sh_ctr1);
  wire [31:2] s1_pwrt = pw_isl ? ((lw_k == 2'd1) ? lw_lr : sh_lr[31:2]) : sh_ctr[31:2];
  int s1_cv_e = 0, s1_cv_1 = 0, s1_cv_2 = 0, s1_cv_d = 0, s1_cv_l = 0, s1_cv_c = 0, s1_cv_x = 0, s1_cv_r = 0;
  always_ff @(posedge clk) begin
    if (!rst) begin
      if (wb_trap && m.valid) $fatal(1, "s1: wb_trap with MEM valid");
      if (m.valid && (m.lr_we || m.ctr_we || m.xer_we) && m_mem) $fatal(1, "s1: a memory uop writes LR / CTR / XER");
      if (m.valid && m.cr_we && m_mem && m.crm[27:0] != 28'd0) $fatal(1, "s1: a memory uop writes CR 27:0");
      if (m.valid && m.fcr1 && !m.fpser) $fatal(1, "s1: fcr1 without fpser");
      if (m.valid && !m_mem && m_noef != m.xc) $fatal(1, "s1: m_noef of a non-memory uop is not m.xc");
      if (s1_any && !mem_adv && !(m.valid && mem_hold && !m_c1w && m_en == 10'd0)) $fatal(1, "s1: an early write with MEM not frozen");
      if (s1_ewp && !(m.valid && !m_c1w)) $fatal(1, "s1: MEM's uop changed inside an early-write window");
      if (s1_ewp && mem_adv && m_noef) $fatal(1, "s1: an early-written uop left with m_noef");
      if ({cr_q, xer_q, lr_q, ctr_q, ctr1_q} != {s1_xcr, s1_xxer, s1_xlr, s1_xctr, s1_xc1}) $fatal(1, "s1: CR / XER / LR / CTR against today's commits");
      if (m_crw != s1_mcrw || m_crv != (m.valid ? s1_mcrn : sh_cr) || (m.valid ? m_cr : cr_q) != (m.valid ? s1_mcr : sh_cr)) $fatal(1, "s1: m_crw / m_crv / m_cr (ID's mfcr) against the shadow");
      if ((mf4o & cr_q) != (mf4o & sh_cr)) $fatal(1, "s1: mf4o's CR bits against the shadow");
      if (mfg_c != s1_mfgc) $fatal(1, "s1: u_mfc against the shadow");
      if (ex_valid && (cr_in_n != (fs_cr ? s1_mcrn : sh_cr) || mcf_cin != s1_mcin)) $fatal(1, "s1: EX's CR capture / mcf_cin against the shadow");
      if (ex_valid && (xer_in != (fs_xer ? m.xer : sh_xer) || lr_in != (fs_lr ? m.lr : sh_lr) || ctr_in != (fs_ctr ? m.ctr : sh_ctr) || ctr1_in != (fs_ctr ? m.ctr1 : sh_ctr1))) $fatal(1, "s1: EX's XER / LR / CTR capture against the shadow");
      if (ex_valid && br_cok != BRP_K[{bo_ctrz, bo_noctr, sh_ctr1, m.ctr1, fs_ctr, 1'b0}]) $fatal(1, "s1: u_cok against the shadow");
      if (xer_nx != ((m.valid && m.xer_we) ? m.xer : sh_xer) || lr_nx != ((m.valid && m.lr_we) ? m.lr : sh_lr) || ctr_nx != ((m.valid && m.ctr_we) ? m.ctr : sh_ctr)) $fatal(1, "s1: xer_nx / lr_nx / ctr_nx against the shadow");
      if (LA && (la1_f[1] != s1_la1[1] || (la1_f[1] && la1_f[0] != s1_la1[0]) || (la1[1] && la1[0] != (s1_dash && s1_dcsh)))) $fatal(1, "s1: fetch's look-ahead against the shadow");
      if (LA && pw_pk != PK_M[{1'b0, pw_spred, s1_dcsh, s1_dash, pw_op == 6'd16, la1[1]}]) $fatal(1, "s1: u_pwk against the shadow");
      if (pw_kn && (pw_rt != s1_pwrt || bq_rteq != (s1_pwrt == bt_tgt))) $fatal(1, "s1: the LR / CTR target against the shadow");
      if (m_tmiss && cr_q[31:28] != sh_cr[31:28]) $fatal(1, "s1: m_srr1c's CR0 against the shadow");
      if (mem_adv && ({(m.cr_we && !m_noef) ? m_cr : cr_q, (m.xer_we && !m_noef) ? m.xer : xer_q, (m.lr_we && !m_noef) ? m.lr : lr_q, (m.ctr_we && !m_noef) ? m.ctr : ctr_q} != {(m.cr_we && !m_noef) ? s1_mcr : sh_cr, (m.xer_we && !m_noef) ? m.xer : sh_xer, (m.lr_we && !m_noef) ? m.lr : sh_lr, (m.ctr_we && !m_noef) ? m.ctr : sh_ctr})) $fatal(1, "s1: the trace's loads against the shadow");
      if (s1_any && !mem_adv) begin
        s1_cv_e <= s1_cv_e + 1;
        if (mh_1) s1_cv_1 <= s1_cv_1 + 1;
        if (mh_2) s1_cv_2 <= s1_cv_2 + 1;
        if (!m_dvok) s1_cv_d <= s1_cv_d + 1;
        if (s1_lr) s1_cv_l <= s1_cv_l + 1;
        if (s1_ctr) s1_cv_c <= s1_cv_c + 1;
        if (s1_xer) s1_cv_x <= s1_cv_x + 1;
        if (s1_crl) s1_cv_r <= s1_cv_r + 1;
      end
    end
  end
  final $display("s1 cover: early-write cycles %0d (behind mh_1 %0d, mh_2 %0d, !m_dvok %0d; LR %0d CTR %0d XER %0d CR %0d)",
                 s1_cv_e, s1_cv_1, s1_cv_2, s1_cv_d, s1_cv_l, s1_cv_c, s1_cv_x, s1_cv_r);
`endif

  // Decrementer (PEM 2.3.13.1): a request whenever DEC[0] goes from 0 to 1,
  // counting through zero or by mtdec; one request however many arrive, and
  // taking the exception cancels it (603e 4.5.9). The external interrupt is a
  // level, sampled once.
  always_ff @(posedge clk) begin
    if (rst) begin
      int_q    <= 1'b0;
      dec_pend <= 1'b0;
    end else begin
      int_q <= ext_int;
      dec_pend <= dp_n;                                // (dcp)
    end
  end
  // (dcp) dec_pend's next value with MEM's write enable last. The set term is !dec_q[31] && dec_nx[31]; with
  // DEC[0] clear, dec_nx[31] is the written word's bit 0 under mtdec, else 1 only when a tick takes DEC from 0. Both
  // outcomes come from registers (dp_sw, dp_sc), and m_okb, the write's own bit with m_dvok (dp_dw) and the clear choose
  // in one fixed cell. Before, m_okb went through the decrementer's write enable (38 loads) and dec_nx[31] (s7w_s5 at 100
  // MHz: m.valid -> mh_4 -> m_ok2 -> m_okb -> comb~242 (2.07 ns, 38 loads) -> dec_nx[31]~0 -> dec_pend~0 -> dec_pend,
  // -1.057 ns, the seed's worst).
  wire dp_sw = !dec_q[31] && m.sprv[31];
  wire dp_sc = tb_tick && (dec_q == 32'd0);
  (* keep = 1 *) wire dp_dw = m.dec_we && m_dvok;
  (* keep = 1 *) wire dp_cl = mem_adv && m.irq[1];
  function automatic logic [63:0] dcp_mask();              // i = {dp_sc, dp_sw, dp_dw, m_okb, dp_cl, dec_pend}
    for (int n = 0; n < 64; n++) dcp_mask[n] = !n[1] && (n[0] || ((n[2] && n[3]) ? n[4] : n[5]));
  endfunction
  localparam logic [63:0] DCP_M = dcp_mask();
  wire dp_n;
  ppc_lut6 #(.M (DCP_M)) u_dcp (.i ({dp_sc, dp_sw, dp_dw, m_okb, dp_cl, dec_pend}), .o (dp_n));
  // (dpc) dec_pend's copy, the same D net and reset (dp_n, sclr = rst), for irq_req alone: dec_pend's D is u_dcp's
  // MEM terms and it fails as an endpoint itself (k01_s7 -0.549, s6 -0.671), so it sits by MEM (s6 X78) while irq_req ->
  // ser_wait_q -> the hold copies read it (k01 s6 / s7: 91 / 466 rows from dec_pend, worst -1.84). The copy can sit by
  // irq_req. A fixed register, so its reset is the sclr pin and its D is u_dcp's output, as dec_pend's (k01: L5).
  ppc_ffr u_dp2 (.clk (clk), .d (dp_n), .asdata (1'b0), .sclr (rst), .sload (1'b0), .ena (1'b1), .q (dec_pend2));
`ifdef VERILATOR
  logic dpc_e = 1'b0;                                  // (a simulation flag: from the second edge on, in reset too)
  always @(posedge clk) begin
    dpc_e <= 1'b1;
    if (dpc_e && dec_pend2 != dec_pend) $fatal(1, "dpc: dec_pend2 %0d against dec_pend %0d", dec_pend2, dec_pend);
  end
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && dp_n != ((mem_adv && m.irq[1]) ? 1'b0 : (!dec_q[31] && dec_nx[31]) ? 1'b1 : dec_pend))
      $fatal(1, "dcp: dec_pend's next value");
`endif

  // ------------------------------------------------- MMU and exception commit
  // SRR1 as an exception commits: a TLB miss adds CR0 (table 4-17) from the
  // committed CR, and an ITLB miss its WAY from the committed LRU, so both
  // include everything older
  wire        m_bat   = m.spr_we && m.spr >= 6'd20 && m.spr <= 6'd35;
  wire [3:0]  m_batn  = m.spr[3:0] - 4'd4;              // SPR index 20-35: {D, n, L}
  // (R140) each BAT register's write from registers (m_okb, MEM's SPR index), m_dvok joined at the enable
  logic [15:0] bat_we_e;                               // (bwe: the check's only reader now)
  // (bwe) each BAT register's write enable one fixed cell after m_okb: the SPR index decode with spr_we
  // (bwe_d, MEM's registers only, kept) and m_dvok enter the same cell. Before, m_okb went through bat_we_e (38 loads)
  // and a LUT with m_dvok in front of the enables (s4w_s7 at 100 MHz: wb_valid -> mh_2 -> m_ok2 -> m_okb -> bat_we_e[8]
  // (2.51 ns, 25 LABs) -> always96~15 (24 LABs) -> bat_bepi's enable, -1.182 ns, the seed's worst; BAT 35 rows there).
  (* keep = 1 *) logic [15:0] bwe_d;
  wire  [15:0] bwe;
  always_comb for (int k = 0; k < 16; k++) bwe_d[k] = m.spr_we && m.spr == 6'(20 + k);
  genvar bwk;
  generate for (bwk = 0; bwk < 16; bwk = bwk + 1) begin : g_bwe
    // (dvl) d_valid on the cell's own pin with mh_dw (kept, from registers) in place of m_dvok: d_valid_q -> u_bwe
    // -> the BAT enables, L1 (k02b: d_valid_q -> m_dvok (39 loads, mid-core) -> u_bwe (east edge, by the BATs) -> enable,
    // 218 rows on 3 fits, -140 ns, worst -2.09, a 3.3-4.3 ns hop). o = bwe_d && m_okn && (!mh_dw || d_valid), i[3:0] read.
    // (dvl2) WB's registers one cell from u_bwe too: okn' (u_okb, u_okn without mh_1) and wq (u_wqb) in place of
    // m_okn and mh_dw; o = bwe_d && okn' && !(wq && (wb_sp1 || !d_valid)) (k03: wb_got -> mh_1 -> u_okn -> u_bwe, L3)
    ppc_lut6 #(.M (64'h2F00_0000_2F00_0000)) u_bwe (.i ({bwe_d[bwk], bwe_d[bwk], m_okb2, m_wqb, wb_sp1, d_valid}), .o (bwe[bwk]));   // (dvl2)
  end endgenerate
  always_comb
    for (int k = 0; k < 16; k++) bat_we_e[k] = m_okn && m.spr_we && m.spr == 6'(20 + k);   // (duk2)
`ifdef VERILATOR
  always_ff @(posedge clk)
    for (int k = 0; k < 16; k++)
      if (R1C && !rst && ((bat_we_e[k] && m_dvok) != (m_ok && m_bat && m_batn == 4'(k)) || bwe[k] != (bat_we_e[k] && m_dvok)))
        $fatal(1, "BAT write %0d by index", k);
`endif
  wire [62:0] m_tlbe  = {m.tlbl && (m.insn[6] ? icmp_q[31] : dcmp_q[31]),
                         m.insn[6] ? icmp_q[30:7] : dcmp_q[30:7], m.ya[15:5], rpa_q};
  wire        m_tway  = srr1_q[17];                     // SRR1[WAY]
  always_ff @(posedge clk) begin
    if (m_okn && m_dvok && m.srw) begin   // (duk2)
      dsr_mem[m.ya[19:16]] <= m.sprv;
      fsr_mem[m.ya[19:16]] <= m.sprv;
      isr_mem[m.ya[19:16]] <= m.sprv;
    end
    // tlbie: both ways of the set in both TLBs (5.4.3.2); tlbld / tlbli: the
    // set's way SRR1[WAY] (2.3.8)
    if (m_okn && m_dvok && (m.tlbie || (m.tlbl && !m.insn[6] && !m_tway))) dtlb0[m.ya[4:0]] <= m_tlbe;   // (duk2)
    if (m_okn && m_dvok && (m.tlbie || (m.tlbl && !m.insn[6] &&  m_tway))) dtlb1[m.ya[4:0]] <= m_tlbe;   // (duk2)
    if (m_okn && m_dvok && (m.tlbie || (m.tlbl &&  m.insn[6] && !m_tway))) itlb0[m.ya[4:0]] <= m_tlbe;   // (duk2)
    if (m_okn && m_dvok && (m.tlbie || (m.tlbl &&  m.insn[6] &&  m_tway))) itlb1[m.ya[4:0]] <= m_tlbe;   // (duk2)
  end
  // the TLB blocks' reads, every cycle at the set the next cycle's lookup uses (f_rsp_pc's, as it loads; MEM's
  // page, as m_xpg loads or holds), and the write flags for the lookup cycle
  wire [4:0] itr_n = f_issue ? fetch_pc[16:12] : f_rsp_pc[16:12];
  wire [4:0] dtr_n = mem_hold ? m_xpg[4:0] : ea_x[16:12];
  wire [3:0] isr_n = f_issue ? fetch_pc[31:28] : f_rsp_pc[31:28];
  wire [3:0] dsr_n = mem_hold ? m_xpg[19:16] : ea_x[31:28];
  always_ff @(posedge clk) begin
    it0_q <= itlb0[itr_n];
    it1_q <= itlb1[itr_n];
    dt0_q <= dtlb0[dtr_n];
    dt1_q <= dtlb1[dtr_n];
    isr_q <= isr_mem[isr_n];
    dsr_q <= dsr_mem[dsr_n];
    itw_q <= m_okn && m_dvok && (m.tlbie || (m.tlbl && m.insn[6]) || m.srw);   // (duk2)
    dtw_q <= m_okn && m_dvok && (m.tlbie || (m.tlbl && !m.insn[6]) || m.srw);   // (duk2)
  end
`ifdef VERILATOR
  logic tq_v;                                          // (a cycle after reset or a checkpoint's restore)
  always_ff @(posedge clk) tq_v <= !rst;
  always_ff @(posedge clk)
    if (!rst && tq_v && ((!itw_q && (it0_q != itlb0[f_rsp_pc[16:12]] || it1_q != itlb1[f_rsp_pc[16:12]] ||
                                     isr_q != isr_mem[f_rsp_pc[31:28]])) ||
                 (m.valid && (!dtw_q && (dt0_q != dtlb0[m_xpg[4:0]] || dt1_q != dtlb1[m_xpg[4:0]] ||
                                         dsr_q != dsr_mem[m_xpg[19:16]])))))
      $fatal(1, "TLB block reads against the arrays at f_rsp_pc's set and MEM's page");
`endif
  // replacement order: the way not loaded most recently. (lru) The MLAB, its sweep and its one read.
  always_ff @(posedge clk) begin
    if (rst) begin
      lr_sw  <= 1'b1;
      lr_cnt <= 6'd0;
    end else if (lr_sw) begin
      lr_cnt <= lr_cnt + 6'd1;
      if (lr_cnt == 6'd63) lr_sw <= 1'b0;
    end
  end
  wire        lr_we = lr_sw || (!rst && m_okn && m_dvok && m.tlbl);   // (duk2)
  wire [5:0]  lr_wa = lr_sw ? lr_cnt : {m.insn[6], m.ya[4:0]};
  wire        lr_wd = !lr_sw && !m_tway;
  always_ff @(posedge clk) if (lr_we) lr_m[lr_wa] <= lr_wd;
  wire [5:0]  lr_ra = m.imiss ? {1'b1, m.pc[16:12]} : {1'b0, m_xpg[4:0]};
  assign lr_rd = lr_m[lr_ra];
`ifdef VERILATOR
  // the registers it replaces, and the check: the read equals them whenever it is used, and the sweep is over before
  // anything writes or reads the order
  logic [31:0] dlru, ilru;
  always_ff @(posedge clk) begin
    if (rst) begin
      dlru <= 32'd0;
      ilru <= 32'd0;
    end else begin
      if (m_okn && m_dvok && m.tlbl) begin   // (duk2)
        if (m.insn[6]) ilru[m.ya[4:0]] <= !m_tway;
        else           dlru[m.ya[4:0]] <= !m_tway;
      end
    end
  end
  always_ff @(posedge clk) if (!rst) begin
    if (lr_sw && ((m_ok && m.tlbl) || (m.valid && (m.imiss || m.rp))))
      $fatal(1, "lru: the replacement order used during its sweep");
    if (!lr_sw && (m.imiss ? lr_rd != ilru[m.pc[16:12]] : lr_rd != dlru[sl_ea[16:12]]))
      $fatal(1, "lru: the MLAB's read %b against the registers'", lr_rd);
    if (m.valid && m.rp && m.imiss)
      $fatal(1, "lru: a replay with an ITLB miss");
  end
`endif
  // (spr) the MMU SPRs' write without the replay's terms: with m.spr_we a uop is never a replay, dcbz or
  // alignment-marked, so !m_noef && m.spr_we is !m.xc && m.spr_we (checked below wherever MEM holds a uop)
  wire        m_sprw  = !m.xc && m.spr_we;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && m.valid && ((m.spr_we && (m.rp || m.dz || m.algn)) || m_sprw != (!m_noef && m.spr_we)))
      $fatal(1, "spr: an mtspr in MEM with a replay, dcbz or alignment mark, or the write enable");
`endif
  always_ff @(posedge clk) begin
    if (rst) begin
      dsisr_q  <= 32'd0;
      dar_q    <= 32'd0;
      dmiss_q  <= 32'd0;
      dcmp_q   <= 32'd0;
      imiss_q  <= 32'd0;
      icmp_q   <= 32'd0;
      last_i_q <= 1'b0;
    end else if (mem_advs) begin                        // (mvb) u_mvs's copy
      if (m_dsi) begin                                  // table 4-12
        dsisr_q <= {4'd0, m_dsb, 25'd0};
        dar_q   <= m_xea;                                 // a crossing's second page: its first byte (4.5.3)
      end
      if (m_alg) begin                                  // table 4-14, X form; [22-26] from the field
        dsisr_q <= (m.insn[31:26] == 6'd31)
                   ? {15'd0, m.insn[2:1], m.insn[6], m.insn[10:7], m.insn[25:21], m.insn[20:16]}
                   : {17'd0, m.insn[26], m.insn[30:27], m.insn[25:21], m.insn[20:16]};   // D form
        dar_q   <= m.result + {29'd0, m.algn && m.algd4, 2'b00};   // lmw / stmw: EA + 4 (4.5.6.2)
      end
      if (m_tmiss) begin                                // tables 5-9, 5-11
        if (m.imiss) begin
          imiss_q <= m.pc;
          icmp_q  <= {1'b1, m_vsid, 1'b0, m.pc[27:22]};
        end else begin
          dmiss_q <= m_xea;
          dcmp_q  <= {1'b1, m_vsid, 1'b0, m_xea[27:22]};
        end
        last_i_q <= m.imiss;
      end
      if (m_sprw) begin                                 // (spr) = !m_noef && m.spr_we
        case (m.spr)
          6'd6:  dsisr_q <= m.sprv;
          6'd7:  dar_q   <= m.sprv;
          6'd13: dmiss_q <= m.sprv;
          6'd14: dcmp_q  <= m.sprv;
          6'd17: imiss_q <= m.sprv;
          6'd18: icmp_q  <= m.sprv;
          default: ;
        endcase
      end
    end
  end
`ifdef R104_CHECK
  // (micro-TLB invalidation) every valid entry of either micro-TLB is a translation the TLB and the segment
  // registers give now: its set's way that hits for the page (way 0 first, as a lookup) has its RPN
  always_ff @(posedge clk)
    if (!rst) begin
      for (int k = 0; k < DUN; k++)
        if (du_v[k]) begin
          automatic logic [31:0] sr = dsr_mem[du_pg[k][19:16]];
          automatic logic [62:0] t0 = dtlb0[du_pg[k][4:0]], t1 = dtlb1[du_pg[k][4:0]];
          automatic logic h0 = t0[62] && t0[61:38] == sr[23:0] && t0[37:27] == du_pg[k][15:5];
          automatic logic h1 = t1[62] && t1[61:38] == sr[23:0] && t1[37:27] == du_pg[k][15:5];
          if (!(h0 ? t0[26:7] == du_pa[k] : h1 && t1[26:7] == du_pa[k]))
            $fatal(1, "data micro-TLB %0d (page %05X) is not the TLB's translation", k, du_pg[k]);
        end
      for (int e = 0; e < IUN; e++)
        if (iu_v[e]) begin
          automatic logic [31:0] sr = isr_mem[iu_pg[e][19:16]];
          automatic logic [62:0] t0 = itlb0[iu_pg[e][4:0]], t1 = itlb1[iu_pg[e][4:0]];
          automatic logic h0 = t0[62] && t0[61:38] == sr[23:0] && t0[37:27] == iu_pg[e][15:5];
          automatic logic h1 = t1[62] && t1[61:38] == sr[23:0] && t1[37:27] == iu_pg[e][15:5];
          if (!(h0 ? t0[26:7] == iu_pa[e] : h1 && t1[26:7] == iu_pa[e]))
            $fatal(1, "instruction micro-TLB %0d (page %05X) is not the TLB's translation", e, iu_pg[e]);
        end
    end
`endif
  // the data micro-TLB: filled by a replay's translation, emptied by a write to the MMU's state (with UTS
  // only the entries it can change; its entries carry the MSR[PR] they were made under)
  //
  // Replacement (DRP). 0: in turn, du_nx. 1: least recently used, an empty entry first (the lowest). The
  // use order is a matrix of DUN x DUN bits, du_ord[i][j] = entry i was used after entry j (i != j): a use
  // of entry i sets its row and clears its column, and the oldest entry is the one whose row is all zero.
  // An entry is used by a page-translated access that leaves EX with its page matched (du_hit, registered as
  // MEM takes the uop, du_hq, and applied while MEM holds it, so nothing of it is in front of EX's request)
  // and by its fill.
  // Only the choice of entry changes; what an entry holds, and when it is emptied, is as with DRP = 0
  logic [DUN-1:0]          du_hq;                      // the entries the uop in MEM matched in EX
  logic [DUN-1:0][DUN-1:0] du_ord;
  logic [DUW-1:0]          du_fx;                      // the entry the next fill takes
  always_comb begin
    du_fx = du_nx;
    if (DRP) begin
      for (int k = DUN - 1; k >= 0; k--)
        if (!(|(du_ord[k] & ~(DUN'(1) << k)))) du_fx = DUW'(k);   // the oldest
      for (int k = DUN - 1; k >= 0; k--)
        if (!du_v[k]) begin du_fx = DUW'(k); end                 // an empty one before it
    end
  end
  always_ff @(posedge clk) if (!mem_hold) du_hq <= du_hit;
  // (mhc2) the fill as one fixed cell, one LUT after mh_e: today mh_e -> m_advb -> du_fill~1 -> du_wr[k]~ ->
  // the data registers' enable, 3 LUTs (st1's mhc read mh_1 / mh_2 / mh_4 / m_dvok in four cells of its own, 2 -> 6 loads
  // on each hold term, and st1j's MEM-hold family got worse). Exact while this design holds: with m.valid && m.rp, !mh_e
  // means sl_done (mh_3's m.rp && !sl_done term; an invariant of MEM's hold, checked every cycle below, and any change to
  // mh_3 must keep it), so !sl_flt && !tnop is !sl_dsi_q && !sl_tm_q. New loads: mh_e +1; m_dvok none (the cell replaces
  // du_fill~1's read). Checked every cycle against the old expression.
  function automatic logic [63:0] dfl_mask();          // i = {sl_tm_q, sl_dsi_q, m.rp, m.valid, m_dvok, mh_e}
    for (int n = 0; n < 64; n++) dfl_mask[n] = n[1] && !n[0] && n[2] && n[3] && !n[4] && !n[5];
  endfunction
  localparam logic [63:0] DFL_M = dfl_mask();
  wire              du_fill;
  ppc_lut6 #(.M (DFL_M)) u_dfl (.i ({sl_tm_q, sl_dsi_q, m.rp, m.valid, m_dvok, mh_e}), .o (du_fill));
`ifdef VERILATOR
  always_ff @(posedge clk) begin
    if (!rst && m.valid && m.rp && !mh_e && !sl_done)
      $fatal(1, "mhc2: a replay leaves MEM's hold before its slow lookup is done (du_fill's invariant)");
    if (du_fill != (mem_adv && m.rp && !sl_flt && !tnop))
      $fatal(1, "mhc2: du_fill against mem_adv && m.rp && !sl_flt && !tnop");
  end
`endif
  generate if (DRP) begin : g_drp
    always_ff @(posedge clk) begin
      if (rst) du_ord <= '0;
      else begin
        automatic logic [DUN-1:0] u = du_fill ? (DUN'(1) << du_fx) :
                                      (m.valid && (m.req || m.rp) && msr_q[MSR_DR]) ? du_hq : '0;
        for (int i = 0; i < DUN; i++)
          if (u[i])
            for (int j = 0; j < DUN; j++) begin
              du_ord[i][j] <= (i != j);
              du_ord[j][i] <= 1'b0;
            end
      end
    end
  end else begin : g_drn
    always_ff @(posedge clk) du_ord <= '0;
  end endgenerate
`ifdef VERILATOR
  // (DRP) the use order is an order: no two entries each used after the other, and some entry is the oldest
  always_ff @(posedge clk)
    if (!rst && DRP) begin
      automatic int n = 0;
      for (int k = 0; k < DUN; k++) if (!(|(du_ord[k] & ~(DUN'(1) << k)))) n++;
      for (int i = 0; i < DUN; i++) for (int j = 0; j < DUN; j++)
        if (i != j && du_ord[i][j] && du_ord[j][i]) $fatal(1, "data micro-TLB use order %0d %0d", i, j);
      if (n == 0) $fatal(1, "data micro-TLB use order: no oldest entry");
    end
`endif
  always_ff @(posedge clk) begin
    if (rst || (m_okm && m_dvok && (m_bat || (!UTS && (m.srw || m.tlbie || m.tlbl))))) begin   // (duk)
      du_v  <= '0;
      du_nx <= '0;
    end else if (UTS && m_okm && m_dvok && (m.srw || m.tlbie || (m.tlbl && !m.insn[6]))) begin   // (duk)
      // (micro-TLB invalidation, above "fetch": that segment's entries, or that TLB set's)
      for (int k = 0; k < DUN; k++)
        if (m.srw ? du_pg[k][19:16] == m.ya[19:16] : du_pg[k][4:0] == m.ya[4:0]) du_v[k] <= 1'b0;
    end else if (du_fill) begin
      du_v[du_fx]  <= 1'b1;
      du_nx        <= ((DUN & (DUN - 1)) != 0 && du_nx == DUW'(DUN - 1)) ? '0 : DUW'(du_nx + 1'b1);   // (6: wraps at 6)
    end
  end
  // (mhc2) the fill's data registers (du_pg, du_pa, du_wimg, du_wr, du_pr) on du_fill && du_fx == k && !rst,
  // without the emptying terms (m_ok's): a replay is a load or store, never a BAT, segment or TLB write, so the emptying
  // branches above never take a cycle du_fill holds, but at reset. Checked every cycle (mhc's checks).
  wire [DUN-1:0] du_fe;
  genvar dfk;
  generate
  for (dfk = 0; dfk < DUN; dfk = dfk + 1) begin : g_dfe
    assign du_fe[dfk] = du_fill && !rst && du_fx == DUW'(dfk);
  end
  endgenerate
  always_ff @(posedge clk)
    for (int k = 0; k < DUN; k++)
      if (du_fe[k]) begin
        du_wimg[k] <= sl_h0_q ? sl_wimg0_q : sl_wimg1_q;
        du_pg[k]   <= sl_ea[31:12];
        du_pa[k]   <= sl_h0_q ? sl_pa0_q : sl_pa1_q;
        du_wr[k]   <= sl_w_q;
        du_pr[k]   <= msr_q[MSR_PR];
      end
`ifdef VERILATOR
  always_ff @(posedge clk) begin
    for (int k = 0; k < DUN; k++)
      if (du_fe[k] != (!(rst || (m_ok && (m_bat || (!UTS && (m.srw || m.tlbie || m.tlbl))))) &&
                       !(UTS && m_ok && (m.srw || m.tlbie || (m.tlbl && !m.insn[6]))) && du_fill && du_fx == DUW'(k)))
        $fatal(1, "mhc2: micro-TLB %0d's fill enable", k);
    if (!rst && m.valid && m.rp && (m.fsm || m.spr_we || m.srw || m.tlbie || m.tlbl))
      $fatal(1, "mhc2: a replay with a small-unit result or an SPR / segment / TLB write");
  end
`endif

  // HID0's cache bits as flip-flops (zero at reset, table 2-2), and the
  // flash-invalidate pulses as HID0 is written with ICFI or DCFI set
  logic [31:0] hid0_q;
  // HID0[DCE] for the data cache, a copy of its own loaded as hid0_q[14] is (preserve): the bit reaches
  // the snoop's decision and the tag write's select there (R108: hid0_q[14] -> tw_d_q, a 1.8 ns route)
  (* preserve *) logic hid_dce_q;
  logic        icfi_q, dcfi_q;
  wire         m_hid0 = m_okm && m_dvok && m.spr_we && m.spr == 6'd9;   // (duk)
`ifdef VERILATOR
  // (duk) the fact, and every enable against today's m_ok / m_okb form
  always_ff @(posedge clk) if (!rst) begin
    if (m.valid && (m.spr_we || m.srw || m.tlbie || m.tlbl || m.tb_we || m.dec_we) && (m.rp || m.dz || m.algn))   // (duk2: tb_we / dec_we)
      $fatal(1, "duk2: an mtspr (TB / DEC) / mtsr / tlbie / tlbld in MEM with a replay, dcbz or alignment mark");
    if (m.valid && (m.spr_we || m.srw || m.tlbie || m.tlbl || m.tb_we || m.dec_we) && (m.icbi || m.fpser))   // (okw)
      $fatal(1, "okw: an MMU / SPR write in MEM marked icbi or FP-serializing");
    if ((m_bat || m.srw || m.tlbie || m.tlbl || (m.spr_we && m.spr == 6'd9)) && m_okm != (m.valid && !m.xc && m_ok2))   // (okm)
      $fatal(1, "okm: m_okm against today's form where a reader's term is set");
    if (((m.spr_we || m.srw || m.tlbie || m.tlbl || m.tb_we || m.dec_we) && m_okn != (m.valid && !m.xc && m_ok2)) ||   // (okw; okm: today's m_okm form)
        ((m_okn && m_dvok) && (m.spr_we || m.srw || m.tlbie || m.tlbl || m.tb_we || m.dec_we)) !=
                            (m_ok && (m.spr_we || m.srw || m.tlbie || m.tlbl || m.tb_we || m.dec_we)) ||
        (m_okn && (m.spr_we || m.tb_we)) != (m_okb && (m.spr_we || m.tb_we)))
      $fatal(1, "duk2: m_okn's enables against today's m_ok / m_okb");
    if (m.valid && (m.spr_we || m.srw || m.tlbie || m.tlbl) && (m.rp || m.dz || m.algn))
      $fatal(1, "duk: an mtspr / mtsr / tlbie / tlbld in MEM with a replay, dcbz or alignment mark");
    if (iu_clr_e != (m_okb && (m_bat || (!UTS && (m.srw || m.tlbie || m.tlbl)))) ||
        iu_sel_e != (UTS && m_okb && (m.srw || m.tlbie || (m.tlbl && m.insn[6]))) ||
        (m_okm && m_dvok && (m_bat || (!UTS && (m.srw || m.tlbie || m.tlbl)))) != (m_ok && (m_bat || (!UTS && (m.srw || m.tlbie || m.tlbl)))) ||
        (UTS && m_okm && m_dvok && (m.srw || m.tlbie || (m.tlbl && !m.insn[6]))) != (UTS && m_ok && (m.srw || m.tlbie || (m.tlbl && !m.insn[6]))) ||
        m_hid0 != (m_ok && m.spr_we && m.spr == 6'd9))
      $fatal(1, "duk: an MMU / HID0 enable against today's");
  end
`endif
  always_ff @(posedge clk) begin
    if (rst) begin
      hid0_q <= 32'd0;
      hid_dce_q <= 1'b0;
      icfi_q <= 1'b0;
      dcfi_q <= 1'b0;
    end else begin
      if (m_hid0) hid0_q <= m.sprv;
      if (m_hid0) hid_dce_q <= m.sprv[14];
      icfi_q <= m_hid0 && m.hcfi[1];
      dcfi_q <= m_hid0 && m.hcfi[0];
    end
  end
  assign hid_ice    = hid0_q[15];
  assign hid_dce    = hid_dce_q;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && hid_dce_q != hid0_q[14]) $fatal(1, "HID0[DCE] copy");
`endif
  assign hid_ilock  = hid0_q[13];
  assign hid_dlock  = hid0_q[12];
  assign hid_icfi   = icfi_q;
  assign hid_dcfi   = dcfi_q;
  assign hid_noopti = hid0_q[0];

  // copies of SDR1, RPA and the BAT fields the translation reads
  always_ff @(posedge clk) begin
    if (m_okn && m_dvok && m.spr_we && m.spr == 6'd8)  sdr1_q <= {m.sprv[31:16], m.sprv[8:0]};
    if (m_okn && m_dvok && m.spr_we && m.spr == 6'd19) rpa_q  <= {m.sprv[31:12], m.sprv[7:3], m.sprv[1:0]};
    for (int k = 0; k < 8; k++) begin
      if (bwe[2*k]) begin                               // BATnU: BEPI, BL, Vs, Vp (bwe)
        bat_bepi[k] <= m.sprv[31:17];
        bat_bl[k]   <= m.sprv[12:2];
        bat_vs[k]   <= m.sprv[1];
        bat_vp[k]   <= m.sprv[0];
      end
      if (bwe[2*k + 1]) begin                           // BATnL: BRPN, WIMG, PP (bwe)
        bat_brpn[k] <= m.sprv[31:17];
        bat_wimg[k] <= m.sprv[6:3];
        bat_pp[k]   <= m.sprv[1:0];
      end
    end
  end

  // the array's write address through a LUT of its own (keep): fed straight
  // from a duplicate of m.spr placed beside it, the MLAB's write address
  // register missed hold by 0.085 ns (a round-2 cached full build); the
  // setup side of that path has some 8 ns to spare
  (* keep = 1 *) wire [4:0] spr_wa = spr_slot(m.spr);
  always_ff @(posedge clk) begin
    if (m_okn && m_dvok && m.spr_we && m.spr >= 6'd2) spr_mem[spr_wa] <= m.sprv;   // (duk2)
  end
  // (srs) SRR0 / SRR1 as fixed registers: sload = rst || wb_trap (asdata wb_tsrr*, 0 in reset), d = MEM's
  // value (m_xcp ? the exception's : the mtspr's), ena = rst || wb_trap || (mem_adv && (m_xcp || the mtspr)): today's update
  wire        srs_ld = rst || wb_trap;
  wire        srs_e0 = rst || wb_trap || (mem_advs && (m_xcp || (m.spr_we && m.spr == 6'd0)));   // (mvb)
  wire        srs_e1 = rst || wb_trap || (mem_advs && (m_xcp || (m.spr_we && m.spr == 6'd1)));   // (mvb)
  wire [31:0] srs_d0 = m_xcp ? m.srr0 : m.sprv, srs_d1 = m_xcp ? m_srr1c : m.sprv;
  wire [31:0] srs_a0 = wb_tsrr0 & {32{!rst}}, srs_a1 = wb_tsrr1 & {32{!rst}};
  genvar srb;
  generate for (srb = 0; srb < 32; srb = srb + 1) begin : g_srs
    ppc_ffs u_s0 (.clk (clk), .d (srs_d0[srb]), .asdata (srs_a0[srb]), .sload (srs_ld), .ena (srs_e0), .q (srr0_q[srb]));
    ppc_ffs u_s1 (.clk (clk), .d (srs_d1[srb]), .asdata (srs_a1[srb]), .sload (srs_ld), .ena (srs_e1), .q (srr1_q[srb]));
  end endgenerate
`ifdef VERILATOR
  logic [31:0] srr0_sh, srr1_sh;                       // today's update, for the check
  always_ff @(posedge clk) begin
    if (rst) begin
      srr0_sh <= 32'd0;
      srr1_sh <= 32'd0;
    end else if (wb_trap) begin
      srr0_sh <= wb_tsrr0;
      srr1_sh <= wb_tsrr1;
    end else if (mem_adv) begin
      if (m_xcp) begin
        srr0_sh <= m.srr0;
        srr1_sh <= m_srr1c;
      end else if (m.spr_we && m.spr == 6'd0) srr0_sh <= m.sprv;
      else if (m.spr_we && m.spr == 6'd1)     srr1_sh <= m.sprv;
    end
    if (!rst && {srr0_q, srr1_q} != {srr0_sh, srr1_sh}) $fatal(1, "srs: SRR0 / SRR1 against today's update");
  end
`endif

  wire wbr_ld = !rst && ((!wb_hold && m.is_load) || (wb_hold && ans_wb && wb_sp1));
  wire wbr_rs = !rst && !wb_hold && !m.is_load;

  // ======================================================================= WB
  // A load or store waits here for its answer, and the GPR or FPR write is
  // made as WB is left. A load's word that arrives here is aligned on the
  // forward path (ld_val); one that came in MEM is in wb_result already.
  always_ff @(posedge clk) begin
    if (rst) begin
      wb_valid <= 1'b0;
      wb_c2    <= 1'b0;
    end else begin
      wb_c2 <= wb_hold;
      if (!wb_hold) begin
        wb_valid  <= mem_adv;
        wb_last   <= m_rpe ? sl_flt || tnop : m.last;   // a replay is not the instruction's end
        wb_rd_we  <= m.rd_we && !m_rpe;
        wb_rd     <= m.rd;
        wb_rd_sh  <= m_sh;
        wb_irq    <= mem_adv ? m.irq : 2'd0;
        wb_evm    <= !mem_adv ? 5'd0 : {m.rp, m.irq != 2'd0, m_dsi || (m.xc && m.xvec == 13'h0400),
                                        m.xc && m.imiss, m_tmiss && !m.imiss};
        wb_iss    <= m_iss;
        wb_got    <= m_got || ans_m;
        wb_gtl    <= m_got || ans_m;
        wb_live_q <= m.is_load && !(m_got || ans_m);
        wb_dq     <= m_got ? m_dq : d_rdata;
        wb_isld   <= m.is_load;
        wb_fhi    <= m.fhi && !m_rpe && !m.algn;
        wb_sp0    <= m.sp0 && !m_rpe;
        wb_sp1    <= m.sp1 && !m_rpe;
        wb_msize  <= m.msize;
        wb_boff   <= m.boff;
        wb_msigned <= m.msigned;
        wb_brev   <= m.brev;
        for (int r = 0; r < 4; r++) begin
          la_jq[r] <= la_ix(r[1:0], m.msize, m.boff, m.brev);
          la_dq[r] <= mg_isd(r[1:0], m.msize);
          wbx_q[r] <= mg_ix(r[1:0], m.msize, m.boff, m.brev);
        end
        la_sq     <= m.msize == 2'd1 && m.msigned;
        wb_fpw    <= mem_adv && m.fpw && !m_rpe && !m.algn;
        wb_fl     <= mem_adv && m.fld && !m_rpe && !m.algn;
        wb_fsl    <= m.is_load && m.fsl;
        wb_frd    <= m.rd;
        wb_fdat_q <= ms_res_m;
        wb_fsv_q  <= m_c2 ? ms_sv_q : ms_sv;
        wb_pc     <= m.pc;
        wb_insn   <= m.insn;
        wb_dly    <= m_dly;
      end else begin
        wb_evm <= 5'd0;                                // (an event once: RPX's replay is a request that may wait here)
        if (ans_wb) begin
          wb_got    <= 1'b1;
          wb_gtl    <= 1'b1;
          wb_live_q <= 1'b0;
          wb_dq     <= d_rdata;
          // a split load's second word, merged a cycle (WB holds for it): wb_result, below
        end
      end
    end
    if (wb_adv && wb_fhi) fhi_q <= ldw;
    // FP load write slot (FLW): taken as the load leaves WB, its word as it is (lfs converts it in u_lfs
    // over this cycle and the next); kept converted (fl_dat) while the port is busy
    if (rst || !FLW)          fl_v <= 1'b0;
    else if (wb_adv && wb_fl) fl_v <= 1'b1;
    else if (fl_go)           fl_v <= 1'b0;
    if (wb_adv && wb_fl) begin
      fl_frd <= wb_frd;
      fl_sl  <= wb_fsl;
      fl_hi  <= fhi_q;
      fl_lo  <= ldw;
      fl_svq <= fpu_sgl_val({fhi_q, ldw});
      fl_p2  <= 1'b0;
    end else if (fl_v && !fl_go) begin
      fl_p2  <= 1'b1;
      if (!fl_p2) fl_dat <= lfs_dbl;
    end
    // wb_result: MEM's result or load value as WB takes MEM's uop, or a split load's second word
    // merged while WB holds; its two loads formed from d_valid beside the merge (R108)
    if (wbr_ld)      wb_result <= ld_mg;
    else if (wbr_rs) wb_result <= m.result;
    if (wb_adv && wb_sp0) mis_w0 <= ldw;                 // a split's first word, kept for its second
  end

  // =================================================================== events
  assign ev[0] = wb_adv && wb_last;
  assign ev[1] = wb_adv;
  assign ev[2] = !id_valid && !ex_hold && !redirect;
  assign ev[3] = id_valid && load_use && !ex_hold;
  assign ev[4] = md_wait && !mem_hold;
  assign ev[5] = mem_hold || (!m.valid && wb_hold);   // MEM or WB waits (an answer, mostly)
  assign ev[6] = redirect;
  assign ev[7] = f_out && !i_valid;
  assign ev_mmu = {f_slow, wb_evm};
  always_ff @(posedge clk) ev_xrf <= !rst && mem_adv && m.rp && m_x4 && !sl_flt && !tnop;

  // ==================================================================== trace
  logic [31:0] tr_cr, tr_xer, tr_lr, tr_ctr, tr_msr, tr_srr0, tr_srr1;
  always_ff @(posedge clk) begin
    if (mem_adv) begin
      tr_cr   <= (m.cr_we  && !m_noef) ? m_cr  : cr_q;
      tr_xer  <= (m.xer_we && !m_noef) ? m.xer : xer_q;
      tr_lr   <= (m.lr_we  && !m_noef) ? m.lr  : lr_q;
      tr_ctr  <= (m.ctr_we && !m_noef) ? m.ctr : ctr_q;
      tr_msr  <= m_trap ? m.msr : (m.msr_we || sl_flt || m_fpxk || m_alg) ? m_msrx : msr_q;
      tr_srr0 <= (m_xcp || m_trap) ? m.srr0 : (m.spr_we && m.spr == 6'd0) ? m.sprv : srr0_q;
      tr_srr1 <= m_xcp ? m_srr1c : m_trap ? m.srr1 : (m.spr_we && m.spr == 6'd1) ? m.sprv : srr1_q;
    end
  end

  assign rt_valid   = wb_adv;
  assign rt_last    = wb_last;
  assign rt_pc      = wb_pc;
  assign rt_insn    = wb_insn;
  assign rt_gpr_we  = wb_rd_we;
  assign rt_gpr     = wb_rd;
  assign rt_gpr_sh  = wb_rd_sh;
  assign rt_irq     = wb_irq;
  assign rt_gpr_val = wb_val;
  assign rt_cr      = tr_cr;
  assign rt_xer     = tr_xer;
  assign rt_lr      = tr_lr;
  assign rt_ctr     = tr_ctr;
  assign rt_msr     = tr_msr;
  assign rt_srr0    = tr_srr0;
  assign rt_srr1    = tr_srr1;
  assign rt_fpscr   = fpscr_q;
  // (with WB waiting for an answer, a younger FP op in MEM may already have
  // changed FP state: not settled for this record then)
  assign rt_fpq     = (pend & ~({32{fl_go}} & (32'd1 << fl_frd))) == 32'd0 && fs_idle && !(m.valid && (m.fsx || m.fany));
  assign rt_fw_en   = fw_we;
  assign rt_fw_idx  = fw_idx;
  assign rt_fw_val  = fw_dat;
  assign rt_dly     = wb_dly;

  // ------------------------------------------------------------ direction table (DIRN)
  // One M10K, read as a request goes out (its entry is there with the word). The entry travels with the word
  // through the queue (pd_t's dv) to EX, where a resolved bc updates it. The update is registered: the outcome
  // into one flip-flop, the write a cycle later.
  generate
    if (DIRN != 0) begin : g_dir
      localparam int DB = $clog2(DIRN);
      (* ramstyle = "M10K, no_rw_check" *) logic [1:0] dt_f [0:DIRN-1];
      logic [1:0]    dt_uq, dd_old, dd_new;
      logic          dd_v, dd_dis;
      logic [DB-1:0] dd_a;
      wire           ex_cbc = ex_u.op == OP_BRANCH && ex_u.bkind == BR_BC && !(ex_u.bo[4] && ex_u.bo[2]);
      always_comb
        if (dd_dis) dd_new = dd_old == 2'd3 ? 2'd3 : dd_old + 2'd1;
        else        dd_new = dd_old == 2'd0 ? 2'd0 : dd_old - 2'd1;
      always_ff @(posedge clk) begin
        if (f_issue)  dt_fq <= dt_f[fetch_pc[2 +: DB]];
        if (!ex_hold) dt_uq <= q_pd.dv;
        dd_v   <= !rst && ex_adv && ex_cbc && !ex_xcm;
        dd_a   <= ex_u.pc[2 +: DB];
        dd_old <= dt_uq;
        dd_dis <= br_taken != (ex_bd[31] ^ ex_u.bo[0]);
        if (dd_v) dt_f[dd_a] <= dd_new;
      end
    end else begin : g_nodir
      assign dt_fq = 2'd0;
    end
  endgenerate


  // ======================================================================= (rh) RH120's hold registers
  // C: the older stages' part of EX's serialise / sync waits from this cycle's registers: WB may hold, MEM's uop issued or
  // an FP load, or EX's load / store unless it is held by its own serialise wait this cycle (then it does not move into MEM;
  // counted, it would hold itself for ever). Registers only. At least today's term (checked), one cycle more after each episode
  wire mv_mem  = ex_valid && (ex_isl || ex_iss) && !(ex_serz && rs_q);
  wire mv_memq = ex_valid && (ex_isl || ex_iss) && !(ex_serz && rsq_q);
  always_ff @(posedge clk) begin
    rs_q  <= !rst && (wb_mayh || (m.valid && (m_iss || m.fld)) || mv_mem);
    rsq_q <= !rst && (wb_mayh || (m.valid && (m_issq || m.fld)) || mv_memq);
    ry_q  <= !rst && (wb_mayh || (m.valid && m_iss) || mv_mem);
    ryq_q <= !rst && (wb_mayh || (m.valid && m_issq) || mv_memq);
  end
`ifdef VERILATOR
  wire rt_ser = ex_valid && ex_serz && (wb_mayh || (m.valid && (m_iss || m.fld)));
  wire rt_seq = ex_valid && ex_serz && (wb_mayh || (m.valid && (m_issq || m.fld)));
  wire rt_syn = ex_valid && ex_u.sync && (wb_mayh || (m.valid && m_iss));
  wire rt_syq = ex_valid && ex_u.sync && (wb_mayh || (m.valid && m_issq));
  always_ff @(posedge clk) if (!rst) begin
    if ((rt_ser && !ser_wait) || (rt_seq && !ser_wait_q) || (rt_syn && !hx_s) || (rt_syq && !qh_s) || (rt_syn && !fhr_s))
      $fatal(1, "rh: C ser / sync narrower than today's term");
    if (ser_wait != ser_wait_q || hx_s != qh_s) $fatal(1, "rh: EX and queue copies differ");
  end
  longint rh_cyc, rh_x, rh_eps, rh_epy; logic rh_sq, rh_yq;
  always_ff @(posedge clk) begin
    if (rst) begin rh_cyc <= 0; rh_x <= 0; rh_eps <= 0; rh_epy <= 0; rh_sq <= 0; rh_yq <= 0; end
    else begin
      rh_cyc <= rh_cyc + 1; rh_sq <= rt_ser; rh_yq <= rt_syn;
      if ((ser_wait && !rt_ser) || (hx_s && !rt_syn)) rh_x <= rh_x + 1;
      if (rt_ser && !rh_sq) rh_eps <= rh_eps + 1;
      if (rt_syn && !rh_yq) rh_epy <= rh_epy + 1;
      if (rh_cyc[20:0] == 21'h1FFFFF) $display("R32C R33H cyc %0d extra %0d ser episodes %0d sync episodes %0d", rh_cyc, rh_x, rh_eps, rh_epy);
    end
  end
`endif

endmodule

// (A1) one six-input LUT as a cell of its own: under Quartus a Cyclone V lcell_comb with the mask and
// dont_touch, so synthesis and physical synthesis neither share its inputs' terms with other logic nor split it;
// in simulation the mask read at the inputs. Every input must be a signal (a constant input does not place).
module ppc_lut6 #(parameter logic [63:0] M = 64'd0, parameter logic [17:0] DUP = 18'o543210) (input logic [5:0] i, output logic o);
  // (dup) DUP: field k (DUP[3k +: 3]) names the pin i[k] equals at the call site (k itself by default), 6 / 7 a
  // constant 0 / 1. M is folded onto the representative pins (MF), so the mask reads one pin of a repeated net and no
  // constant pin; lpk below then leaves the others open. Exact where the call site's relation holds (tools/dup24b.py).
  function automatic logic [63:0] dup_fold();
    logic [63:0] f;
    logic [31:0] dw;
    int x, r;
    f = 64'd0;
    dw = {14'd0, DUP};
    for (int n = 0; n < 64; n++) begin
      x = 0;
      for (int k = 0; k < 6; k++) begin
        r = (dw >> (3 * k)) & 7;
        if (r == 7) x = x | (1 << k);
        else if (r < 6) x = x | (((n >> r) & 1) << k);
      end
      f[n] = M[x];
    end
    return f;
  endfunction
  localparam logic [63:0] MF = dup_fold();
`ifdef ALTERA_RESERVED_QIS
  // (lpk) only the pins M depends on are driven, compacted onto dataa..; the others are left undriven, so the
  // fitter sees a smaller atom that can share its ALM (a constant-tied pin kept every small fixed cell a 6-input LUT)
  function automatic logic [5:0] lpk_dep();
    logic [5:0] d;
    d = 6'd0;
    for (int k = 0; k < 6; k++)
      for (int n = 0; n < 64; n++)
        if ((((n >> k) & 1) == 0) && (MF[n] != MF[n | (1 << k)])) d[k] = 1'b1;
    return d;
  endfunction
  localparam logic [5:0] LD = lpk_dep();
  localparam int LN = LD[0] + LD[1] + LD[2] + LD[3] + LD[4] + LD[5];
  function automatic int lpk_pos(input int j);   // the j-th input M depends on
    int c, r;
    c = 0; r = 0;
    for (int k = 0; k < 6; k++)
      if (LD[k]) begin
        if (c == j) r = k;
        c = c + 1;
      end
    return r;
  endfunction
  function automatic logic [63:0] lpk_mask();      // M re-indexed onto the compacted pins (replicated over the open ones)
    logic [63:0] cm;
    int x;
    cm = 64'd0;
    for (int n = 0; n < 64; n++) begin
      x = 0;
      for (int j = 0; j < 6; j++)
        if (j < LN) x = x + (((n >> j) & 1) << lpk_pos(j));
      cm[n] = MF[x];
    end
    return cm;
  endfunction
  localparam logic [63:0] CM = lpk_mask();
  // the pins: P0.. the inputs M depends on; the rest unconnected (an undriven wire was treated as tied: unit test 178 ALMs)
  localparam int P0 = lpk_pos(0), P1 = lpk_pos(1), P2 = lpk_pos(2), P3 = lpk_pos(3), P4 = lpk_pos(4), P5 = lpk_pos(5);
  generate
  if (LN == 0) begin : lk
    cyclonev_lcell_comb #(.lut_mask (CM), .shared_arith ("off"), .extended_lut ("off"), .dont_touch ("on")) u_l (
      .combout (o), .sumout (), .cout (), .shareout ());
  end
  else if (LN == 1) begin : lk
    cyclonev_lcell_comb #(.lut_mask (CM), .shared_arith ("off"), .extended_lut ("off"), .dont_touch ("on")) u_l (
      .dataa (i[P0]), .combout (o), .sumout (), .cout (), .shareout ());
  end
  else if (LN == 2) begin : lk
    cyclonev_lcell_comb #(.lut_mask (CM), .shared_arith ("off"), .extended_lut ("off"), .dont_touch ("on")) u_l (
      .dataa (i[P0]), .datab (i[P1]), .combout (o), .sumout (), .cout (), .shareout ());
  end
  else if (LN == 3) begin : lk
    cyclonev_lcell_comb #(.lut_mask (CM), .shared_arith ("off"), .extended_lut ("off"), .dont_touch ("on")) u_l (
      .dataa (i[P0]), .datab (i[P1]), .datac (i[P2]), .combout (o), .sumout (), .cout (), .shareout ());
  end
  else if (LN == 4) begin : lk
    cyclonev_lcell_comb #(.lut_mask (CM), .shared_arith ("off"), .extended_lut ("off"), .dont_touch ("on")) u_l (
      .dataa (i[P0]), .datab (i[P1]), .datac (i[P2]), .datad (i[P3]), .combout (o), .sumout (), .cout (), .shareout ());
  end
  else if (LN == 5) begin : lk
    cyclonev_lcell_comb #(.lut_mask (CM), .shared_arith ("off"), .extended_lut ("off"), .dont_touch ("on")) u_l (
      .dataa (i[P0]), .datab (i[P1]), .datac (i[P2]), .datad (i[P3]), .datae (i[P4]), .combout (o), .sumout (), .cout (), .shareout ());
  end
  else if (LN == 6) begin : lk
    cyclonev_lcell_comb #(.lut_mask (CM), .shared_arith ("off"), .extended_lut ("off"), .dont_touch ("on")) u_l (
      .dataa (i[P0]), .datab (i[P1]), .datac (i[P2]), .datad (i[P3]), .datae (i[P4]), .dataf (i[P5]), .combout (o), .sumout (), .cout (), .shareout ());
  end
  endgenerate
`else
  assign o = MF[i];
`endif
endmodule

// (opt4) a fixed register with a synchronous load (dffeas, dont_touch): q <= ena ? (sload ? asdata : d) : q
// (msq) a fixed register with a synchronous clear and load (dffeas: ena gates all; sclr over sload over d)
module ppc_ffr (input logic clk, input logic d, input logic asdata, input logic sclr, input logic sload, input logic ena,
                output logic q);
`ifdef ALTERA_RESERVED_QIS
  dffeas #(.power_up ("low"), .is_wysiwyg ("true"), .dont_touch ("true")) u_f (
    .d (d), .clk (clk), .ena (ena), .clrn (1'b1), .prn (1'b1), .aload (1'b0), .asdata (asdata), .sclr (sclr),
    .sload (sload), .q (q));
`else
  always_ff @(posedge clk) if (ena) q <= sclr ? 1'b0 : sload ? asdata : d;
`endif
endmodule

module ppc_ffs (input logic clk, input logic d, input logic asdata, input logic sload, input logic ena, output logic q);
`ifdef ALTERA_RESERVED_QIS
  dffeas #(.power_up ("low"), .is_wysiwyg ("true"), .dont_touch ("true")) u_f (
    .d (d), .clk (clk), .ena (ena), .clrn (1'b1), .prn (1'b1), .aload (1'b0), .asdata (asdata), .sclr (1'b0),
    .sload (sload), .q (q));
`else
  always_ff @(posedge clk) if (ena) q <= sload ? asdata : d;
`endif
endmodule

// (clp4) fcls_of's NaN, SNaN and zero in fixed cells, nothing else (e0, e1 and f0 are left to synthesis for their
// other readers; clp3 pinned them all and put the double unit's e0 reads, u_cla's e0 cells -> q1.esum, a level deeper):
// level 1 the fraction's nine zero groups and the exponent's zero / all-ones halves, level 2 the fraction's two zero
// halves (fz_l: groups 0-4, fz_h: groups 5-8) and zh (the exponent zero with groups 5-8), level 3 nan, snan, z; zh and
// zl (= fz_l) out for a select that takes the zero's last AND (ppc_core's u_cza / u_czb). No constant cell inputs.
module ppc_cls4 (input logic [63:0] x, output logic nan, snan, zh, zl, z);
  function automatic logic [63:0] cm(input int t);
    for (int n = 0; n < 64; n++)
      case (t)
        0: cm[n] = n == 0;                                         // all zero
        1: cm[n] = n == 63;                                        // all ones
        2: cm[n] = n[0] && n[1] && !(n[2] && n[3]);                // nan: {-, -, fz_l, fz_h, eo_l, eo_h}
        default: cm[n] = n[0] && n[1] && !(n[2] && n[3]) && !n[4]; // snan: {-, x51, fz_l, fz_h, eo_l, eo_h}
      endcase
  endfunction
  localparam logic [63:0] CZ = cm(0), CO = cm(1), CN = cm(2), CS = cm(3);
  wire ez_h, ez_l, eo_h, eo_l, fz_h, fz_l;
  wire [8:0] g;
  ppc_lut6 #(.M (CZ)) u_ezh (.i (x[62:57]), .o (ez_h));
  ppc_lut6 #(.M (CZ), .DUP (18'o043210)) u_ezl (.i ({x[52], x[56:52]}), .o (ez_l));
  ppc_lut6 #(.M (CO)) u_eoh (.i (x[62:57]), .o (eo_h));
  ppc_lut6 #(.M (CO), .DUP (18'o043210)) u_eol (.i ({x[52], x[56:52]}), .o (eo_l));
  genvar k;
  generate
  for (k = 0; k < 8; k = k + 1) begin : g_fz
    ppc_lut6 #(.M (CZ)) u_fz (.i (x[6*k +: 6]), .o (g[k]));
  end
  endgenerate
  ppc_lut6 #(.M (CZ), .DUP (18'o003210)) u_fz8 (.i ({x[48], x[48], x[51:48]}), .o (g[8]));
  ppc_lut6 #(.M (CO), .DUP (18'o043210)) u_fzl (.i ({g[0], g[4:0]}), .o (fz_l));
  ppc_lut6 #(.M (CO), .DUP (18'o003210)) u_fzh (.i ({g[5], g[5], g[8:5]}), .o (fz_h));
  ppc_lut6 #(.M (CO)) u_zh  (.i ({ez_h, ez_l, g[8:5]}), .o (zh));
  ppc_lut6 #(.M (CN)) u_nan (.i ({eo_h, eo_h, fz_l, fz_h, eo_l, eo_h}), .o (nan));
  ppc_lut6 #(.M (CS)) u_snn (.i ({eo_h, x[51], fz_l, fz_h, eo_l, eo_h}), .o (snan));
  ppc_lut6 #(.M (CO), .DUP (18'o000010)) u_z   (.i ({zh, zh, zh, zh, fz_l, zh}), .o (z));
  assign zl = fz_l;
endmodule
