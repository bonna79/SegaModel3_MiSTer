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
// The rebuilt CPU's FP issue (cpu-func), beside the integer pipeline (ipipe), on today's core's method (b1; NOTES 21).
// An FP instruction is a uop of the integer pipeline (uop_t's fp, fk, fsg, fdw, p4): it is issued, faults, is flushed
// and retires there, in order. What lives here: the FPR file, the FPSCR, the operands, the units (cf_fpu_units; the
// small unit ppc_fpu_misc; ppc_fpu_fpscr; ppc_fpu_ldst).
//
// Writes, as today's core has them: a result is written to the FPR file when it comes, with a busy bit an FPR.
//  - A unit's result is written from the units' output register (o_res) in the cycle it comes out, with its flags
//    into the FPSCR. The units give results in issue order.
//  - The WB side (the small unit, the FPSCR instructions, the compares, the loads) writes from one register, W, the
//    cycle after its uop retires. The small unit's value waits from EX to WB in an MLAB (qm_c, by a number taken at
//    issue).
//  - pend[r]: a write of FPR r is outstanding, set at issue, cleared by the write. A reader waits (RAW) and a writer
//    waits (WAW) unless the write lands this cycle; the reader then takes o_res or W (both registers).
// What the rebuilt pipeline needs beyond today's, because a uop here is issued before the uops in front of it are
// known not to fault, and a stall in front can keep it from retiring until after its result is out:
//  - the unit ops in flight are numbered in issue order (QN of them; u_v taken, u_c retired, u_k flushed). A flushed
//    op's result is dropped as it comes out;
//  - a result that comes out before its op has retired, or in W's write cycle, or behind one that waits, goes into E
//    (an MLAB, by the op's number) and is written from there once its op has retired and the port is free. Nothing is
//    forwarded from E's read: a reader takes such a result from o_res in the cycle it comes out, or from the file after
//    E's write;
//  - pend_c: pend for the writers that have retired. A flush loads pend from it.
// So nothing a flush drops is ever written, to an FPR or to the FPSCR.
//
// The FPSCR in program order: unit results apply their flags as they are written, in issue order. The FPSCR's readers
// and writers (mffs, mtfsf, mtfsfi, mtfsb0, mtfsb1, mcrfs, the moves and fsel with Rc = 1) wait until nothing FP is
// outstanding, and no FP uop issues while an FPSCR writer is in flight. A compare's flags are applied from W as it
// retires; a unit result older than it that is written later leaves FPCC alone (sup_on: the results up to sup_p are
// older than the last compare applied). An arithmetic op with Rc = 1 serializes (nothing at all issues while it is in
// flight): it waits in WB for its result, which then stands at E's head (fpw_rdy), and its CR1 is the FPSCR with that
// result's flags.
//
// The units: the single unit, the estimate pipe and the double unit are sent from RR in the issue cycle with RR's
// operand choice (the file, o_res, W), so their first registers load where EX's operand registers do: the double
// unit's result comes 12 cycles after the op's EX cycle, today's timing. An op waits in RR until its unit can take
// it. The conversion port and the divider are sent from EX's operand registers as the uop leaves EX; they issue only
// when their unit will take them then. There is no hold register and no second sender.
//
// (c1, section 23: the issue side from registers) The FPR file is read a cycle ahead, at the numbers of the uop that
// becomes the head if the head changes (n_f*: the pipeline's registers through one LUT), into the head's operand
// registers (oa, ob, oc with their single bits); while the head stays they take the write port's value when it writes
// their FPR. The forward selects, the pending tests and the WAW cover are registers made the cycle before for the next
// head. RR's choice is then one LUT from registers; the units take their op, tag and single bit from the head, the issue
// only on their valid bits. The small unit, the FPSCR instructions, the compare's CR field and the store word are made in
// RR from that choice into registers.
//
// (c2) The FP store slot: a store whose frS is pending issues when frS's result comes out of the units within the next
// three cycles (the units' schedule and each op's FPR number say so a cycle ahead), FPSCR[VE] = FPSCR[ZE] = 0 (so it is
// written), and no other slotted store is in EX, M1 or M2. The slot takes the word from o_res as it comes; the store
// carries frc = 1 (unused by stores) and takes the slot's word as it moves from M2 into WB, which is at least three
// cycles after it issued, so the word is in by then (or on o_res in that very cycle). An stfd's second step goes on the
// same slot.
//
// (c5) Timing forms, zero cycles: the forward's value select carries the next result's write enable (fwo_*, from the
// units' f_wr1); the slot's frS compare made for both candidates; the pending selects read the bit and the port's clear
// side by side; fsel's choice and stfs's shift moved to EX (from mv_q / fb_q and ppc_fpu_ldst's own registers).
//
// Not built: FE0 / FE1 other than 00 (today's core makes them precise; all three games run with 00: R30); the FP store
// slot (a store takes its data from the FPR file or a forward as it issues).

module cf_fpx
  import ipk::*, ppc_fpu_pkg::*;
#(
  parameter int QN = 8      // unit ops in flight (a power of two)
) (
  input  logic        clk, rst,
  // RR: the queue head and its issue (into EX at this edge, not taken back)
  input  uop_t        h,
  output logic        fz,             // the head may not issue for an FP reason
  input  logic        iss,
  // (c1) the next head: h_ld, the head loads another uop at this edge (EX's on an undo, the next step, entry or push);
  // n_f*, that uop's FP numbers (frA or frS, frB, frC, frD), as long as the head changes
  input  logic        h_ld,
  input  logic        h_v,            // (simulation checks only)
  input  logic [4:0]  n_fa, n_fb, n_fc, n_rd,
  // (c1) the stages' uops, for the flush's pending bits
  input  uop_t        m1, m2,
  input  logic        m1_v, m2_v, wb_v,
  // (c2) the store slot: the store issuing now goes with its word to come (EX's uop takes it as frc); M2's slotted
  // store's word as it moves into WB; m2_go, M2's uop moves into WB at this edge (simulation checks only)
  output logic        fps_slot,
  output logic [31:0] fps_wd,
  input  logic        m2_go,
  // EX: its uop; it leaves EX at this edge
  input  uop_t        ex,
  input  logic        ex_v, ex_go,
  output logic [31:0] ex_sd,          // an FP store's word
  output logic [3:0]  ex_crv,         // a compare's, mcrfs's, or an Rc = 1 move's / FPSCR instruction's CR field
  // flushes: EX's uop dropped (a redirect); every uop not yet retired dropped (an exception's flush)
  input  logic        kill_ex, kill_all,
  // WB: a uop leaves WB, retiring, with its word (an FP load's)
  input  logic        wb_go,
  input  uop_t        wb,
  input  logic [31:0] wb_w,
  output logic        fpw_rdy,        // WB's arithmetic op with Rc = 1 has its result in
  output logic [3:0]  fpw_cr1,
  // the trace
  output logic        fw_en,
  output logic [4:0]  fw_idx,
  output logic [63:0] fw_val,
  output logic [31:0] fpscr_o,
  output logic        fp_idle
);
  localparam int QB  = $clog2(QN);
  localparam int FLW = $bits(fpu_flags_t);

  // ------------------------------------------------------------ a uop's FP kinds (fk: [5:4] the class, [3:0] its op)
  // ------------------------------------------------------------ a uop's FP kinds (fk: [5:4] the class, [3:0] its op)
  //   0 the multiply-add unit (fma_op_t), 1 the divider (div_op_t), 2 the small unit (misc_op_t), 3 an FPSCR instruction
  //   (fs_op_t); loads and stores are ld / st with fp
  function automatic logic k_unit(input uop_t u); k_unit = u.fp && !u.ld && !u.st && !u.fk[5]; endfunction
  function automatic logic k_fpr(input uop_t u);     // writes an FPR
    k_fpr = u.fp && !u.st && (u.ld || u.fk[5:4] != 2'd3) && !(u.fk[5:4] == 2'd2 && (u.fk[2:0] == 3'(MSC_FCMPU) || u.fk[2:0] == 3'(MSC_FCMPO)));
  endfunction
  // the FPSCR's readers and writers that wait for an empty queue
  function automatic logic k_fsy(input uop_t u);
    k_fsy = u.fp && !u.ld && !u.st && (u.fk[5:4] == 2'd3 || (u.fk[5:4] == 2'd2 && (u.fk[2:0] == 3'(MSC_MFFS) || u.frc)));
  endfunction
  function automatic logic k_fsw(input uop_t u); k_fsw = u.fp && !u.ld && !u.st && u.fk[5:4] == 2'd3; endfunction   // writes the FPSCR itself
  function automatic logic k_rca(input uop_t u); k_rca = u.fp && !u.ld && !u.st && u.frc && !u.fk[5]; endfunction  // arithmetic, Rc = 1
  // the FPRs an op reads: A, B, C (a store: frS in A)
  function automatic logic [2:0] k_rd(input uop_t u);
    logic [3:0] o; o = u.fk[3:0];
    if (!u.fp || u.ld) k_rd = 3'b000;
    else if (u.st) k_rd = 3'b100;
    else case (u.fk[5:4])
      2'd0: case (fma_op_t'(o))
              FMA_ADD, FMA_SUB: k_rd = 3'b110;
              FMA_MUL:          k_rd = 3'b101;
              FMA_MADD, FMA_MSUB, FMA_NMADD, FMA_NMSUB: k_rd = 3'b111;
              default:          k_rd = 3'b010;      // frsp, fctiw, fctiwz, frsqrte
            endcase
      2'd1: k_rd = o[1:0] == 2'(DIV_DIV) ? 3'b110 : 3'b010;
      2'd2: case (misc_op_t'(o[2:0]))
              MSC_FCMPU, MSC_FCMPO: k_rd = 3'b110;
              MSC_FSEL:             k_rd = 3'b111;
              MSC_MFFS:             k_rd = 3'b000;
              default:              k_rd = 3'b010;
            endcase
      default: k_rd = fs_op_t'(o[2:0]) == FS_MTFSF ? 3'b010 : 3'b000;
    endcase
  endfunction
  function automatic logic [4:0] f_c(input uop_t u); f_c = u.imm[10:6]; endfunction   // frC
  function automatic logic [4:0] f_a(input uop_t u); f_a = u.st ? u.rd : u.ra; endfunction

  function automatic logic k_cvt(input uop_t u, input logic ue);      // goes to the conversion port
    k_cvt = k_unit(u) && !u.fk[4] && (fma_op_t'(u.fk[3:0]) == FMA_CTIW || fma_op_t'(u.fk[3:0]) == FMA_CTIWZ || (fma_op_t'(u.fk[3:0]) == FMA_RSP && !ue));
  endfunction
  function automatic logic k_wbc(input uop_t u);      // the step of an FP writer that retires it (not lfd's first word)
    k_wbc = u.fp && !u.st && !(u.ld && u.fdw && !u.p4);
  endfunction

  // ------------------------------------------------------------ the FPSCR, the FPR file, the write port
  logic [31:0] fpscr_q;
  logic [31:0] pend, pend_nx, pend_c, pend_pre;
  logic        p_set;      // (c4) the head issues as a writer of an FPR
  // (c2) the store slot (below)
  logic        sw_a;                     // frS's result comes out in one of the next three cycles (made the cycle before)
  logic        sl_k, sl_s, sl_d, sl_own, sl_ok1, sl_busy;
  logic [4:0]  sl_r;
  logic [31:0] sl_w0, sl_w1;
  // W: the WB side's write, the cycle after its uop retires
  logic              w_v, w_wf, w_fs, w_dir, w_sv;
  logic [4:0]        w_rd;
  logic [63:0]       w_val;
  fpu_flags_t        w_fl;
  // the units' result
  logic              o_v, o_div;
  logic [4:0]        o_tag;
  logic [63:0]       o_res;
  fpu_flags_t        o_fl;
  // the unit ops in flight, in issue order: a_p the next number, c_p the next to retire, o_p the next result, e_p the
  // next to be written (E holds e_p .. o_p - 1)
  logic [QN-1:0]     u_v, u_c, u_k;
  logic [QB:0]       a_p, e_p, c_p;
  logic [QB-1:0]     o_p;
  wire  [QB-1:0]     a_i = a_p[QB-1:0], e_i = e_p[QB-1:0], c_i = c_p[QB-1:0];
  (* ramstyle = "MLAB, no_rw_check" *) logic [FLW+69:0] qm_x [QN];      // E: {single bit, flags, FPR, value} (c1: the bit)
  wire  [FLW+69:0]   eh = qm_x[e_i];
  fpu_flags_t        eh_fl;
  assign eh_fl = fpu_flags_t'(eh[FLW+68:69]);
  wire               e_ne   = e_i != o_p;
  // (c12) "no number free" and "no unit op in flight" as registers: the next distance between a_p and e_p made for a send
  // and for none, the send (RR's at the issue, or EX's conversion / divide) chosen last; the same for "the WB side's
  // numbers all given back" (n_p == r_p). f_none is then one LUT from registers (rc11: a_p -> u_full / u_none -> f_none ->
  // fz -> the issue)
  logic              u_full, u_none, np_rq;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && (u_full != (a_p[QB-1:0] == e_p[QB-1:0] && a_p[QB] != e_p[QB]) || u_none != (a_p == e_p) || np_rq != (n_p == r_p)))
    $fatal(1, "cf_fpx c12: the registered u_full / u_none / n_p == r_p differ from the pointers");
`endif
  wire  [QB-1:0]     c_t    = (u_v[c_i] && u_k[c_i]) ? c_i + 1'b1 : c_i;      // the op the next retirement is for
`ifdef BEO_BREAK
  wire               o_dir  = o_v && !e_ne && (u_k[o_p] || !w_v);                    // (planted: a result written before its op retires)
`elsif BWP_BREAK
  wire               o_dir  = o_v && !e_ne && (u_k[o_p] || u_c[o_p]);                // (planted: a result written in W's cycle, W's write lost)
`else
  wire               o_dir  = o_v && !e_ne && (u_k[o_p] || (u_c[o_p] && !w_v));      // written (or dropped) as it comes out
`endif
  wire               e_adv  = e_ne && (u_k[e_i] || (u_c[e_i] && !w_v));             // E's oldest written (or dropped)
  wire               p_unit = e_ne ? (e_adv && !u_k[e_i]) : (o_dir && !u_k[o_p]);    // a unit's result is written this cycle
  wire               o_live = o_v && !u_k[o_p];
  wire               o_wr   = o_dir && !u_k[o_p];                                    // ... and written from o_res this cycle
  // the port: W first, then E's oldest, then o_res
`ifdef BWP_BREAK
  wire               p_w = w_v && !p_unit;
`else
  wire               p_w = w_v;
`endif
  wire  [63:0]       p_val = p_w ? w_val : e_ne ? eh[63:0]  : o_res;
  wire  [4:0]        p_rd  = p_w ? w_rd  : e_ne ? eh[68:64] : o_tag;
  fpu_flags_t        p_fl;
  assign p_fl = p_w ? w_fl : e_ne ? eh_fl : o_fl;
  logic              o_sv;                                                          // (c1) the units' result's single bit, a register of theirs
  wire               p_sv  = p_w ? w_sv : e_ne ? eh[FLW+69] : o_sv;
  wire               w_we  = w_v && w_wf && (w_fs ? w_fl.wr : 1'b1);
  wire               p_we  = p_w ? w_we : (p_unit && p_fl.wr);
  wire               p_clr = p_w ? w_wf : p_unit;                                   // the FPR's write is no longer outstanding
  // the FPR file (c1): today's ppc_fpregfile's three MLABs, read at the next head's numbers (no keep LUT: the address is
  // already a LUT of its own), each word with its "not a single" bit
  (* ramstyle = "MLAB, no_rw_check" *) logic [64:0] fm_a [0:31];
  (* ramstyle = "MLAB, no_rw_check" *) logic [64:0] fm_b [0:31];
  (* ramstyle = "MLAB, no_rw_check" *) logic [64:0] fm_c [0:31];
  always_ff @(posedge clk) if (p_we) begin fm_a[p_rd] <= {!p_sv, p_val}; fm_b[p_rd] <= {!p_sv, p_val}; fm_c[p_rd] <= {!p_sv, p_val}; end
  wire  [64:0] rf_a = fm_a[n_fa], rf_b = fm_b[n_fb], rf_c = fm_c[n_fc];
  // the head's operand registers and their single bits
  logic [63:0] oa, ob, oc;
  logic        os_a, os_b, os_c;
  fpu_flags_t  fs_fl;
  logic [31:0] fs_flg;
  logic [3:0]  fs_flg_cr1;
  logic        sup_on;
  logic [QB-1:0] sup_p;
  assign fs_fl = p_fl;
  ppc_fpu_fpscr u_fsf (.op(FS_FLAGS), .fpscr_in(fpscr_q), .flags(fs_fl), .fm(8'd0), .frb_lo(32'd0), .fld(3'd0), .imm(4'd0), .bitn(5'd0),
                       .fpscr_out(fs_flg), .cr1(fs_flg_cr1), .crf());
  // a unit result older than the last compare applied: everything but FPCC (C is the result's: a compare leaves it)
`ifdef BSU_BREAK
  wire [31:0]  fs_un = fs_flg;      // (planted: an older result's FPCC written over a compare's)
`else
  wire [31:0]  fs_un = sup_on ? {fs_flg[31:16], fpscr_q[15:12], fs_flg[11:0]} : fs_flg;
`endif

  // ------------------------------------------------------------ RR's read (c1): the head's operand registers, o_res, W
  // the selects, made the cycle before for the next head: fw_* the units' result in this cycle is that FPR's and live; cw_*
  // W clears that FPR's pending bit in this cycle; by_* W writes it; pn_* it was pending as the cycle began; the WAW
  // cover ow_d: the result in this cycle is frD's and is written from o_res (when W does not write: !w_v here)
  logic        fw_a, fw_b, fw_c, fw_d, cw_a, cw_b, cw_c, cw_d, by_a, by_b, by_c, pn_a, pn_b, pn_c, pn_d, ow_d;
  // (c5) fwo_*: fw_* and the result's write enable (o_fl.wr), made the cycle before from the units' next result's
  // (f_wr1): the operand choice no longer waits on the output register's flags (rc4_s3: out_flags.wr -> RR's choice ->
  // the route -> fz -> the issue, -3.6 ns, 71 + 64 + 30 endpoints)
  logic        fwo_a, fwo_b, fwo_c;
  wire  [4:0]  ha_n = f_a(h), hb_n = h.rb, hc_n = f_c(h), hd_n = h.rd;
  // "the value is a single" (fpu_sgl_val), made once a value where it enters and chosen with the operand
  function automatic logic fast_n(input fma_op_t op, input logic single, input logic ra, rb, rc);      // fpu_fast_route from the bits
    case (op)
      FMA_RSQRTE:                               fast_n = 1'b1;
      FMA_ADD, FMA_SUB:                         fast_n = single & ra & rb;
      FMA_MUL:                                  fast_n = single & ra & rc;
      FMA_MADD, FMA_MSUB, FMA_NMADD, FMA_NMSUB: fast_n = single & ra & rb & rc;
      default:                                  fast_n = 1'b0;
    endcase
  endfunction
  wire         fo_a = fwo_a, fo_b = fwo_b, fo_c = fwo_c;      // o_res taken (c5: registers)
`ifdef FBY_BREAK
  wire         bw_a = 1'b0;      // (planted: W's write not forwarded into port A)
`else
  wire         bw_a = by_a;
`endif
`ifdef ASV_BREAK
  wire         rr_sa = bw_a ? w_sv : os_a,      // (planted: a forwarded unit result's bit not taken for frA)
`elsif ASV3_BREAK
  wire         rr_sa = 1'b1,                    // (planted: frA always taken for a single)
`elsif ASV2_BREAK
  wire         rr_sa = os_a,                    // (planted: frA's bit always the file's, neither forward taken)
`else
  wire         rr_sa = fo_a ? o_sv : bw_a ? w_sv : os_a,
`endif rr_sb = fo_b ? o_sv : by_b ? w_sv : os_b, rr_sc = fo_c ? o_sv : by_c ? w_sv : os_c;
  wire  [63:0] rr_a = fo_a ? o_res : bw_a ? w_val : oa, rr_b = fo_b ? o_res : by_b ? w_val : ob, rr_c = fo_c ? o_res : by_c ? w_val : oc;
  // an FPR is pending for a reader unless its result is on o_res or its write is W's, this cycle
`ifdef APD_BREAK
  wire         pd_a = pn_a && !fw_a && !cw_a, pd_b = pn_b && !fw_b && !cw_b, pd_c = pn_b && !fw_b && !cw_b;      // (planted: frC's pending test made for frB)
`else
  wire         pd_a = pn_a && !fw_a && !cw_a, pd_b = pn_b && !fw_b && !cw_b, pd_c = pn_c && !fw_c && !cw_c;
`endif
  // ... and for a writer unless its write lands this cycle (WAW)
`ifdef BWW_BREAK
  wire         pd_w = 1'b0;      // (planted: a writer does not wait for a pending write of its FPR)
`else
  wire         pd_w = pn_d && !(ow_d && !w_v) && !cw_d;
`endif

  // ------------------------------------------------------------ EX's operands and the units
  logic [63:0] fa_q, fb_q;      // (c1) EX's: the conversion port's and the divider's operands alone
  // (c7) EX's FP registers (fa_q, fb_q, the small unit's test record and value, the FPSCR instruction's, stfs's case)
  // load whenever EX is free at this edge (empty, or its uop leaving), not on the issue: they then hold RR's values at
  // the uop's issue edge and keep them while EX holds it, as before, and the issue (fz -> issue, from the head's FP
  // selects) leaves their enables (rc4 / rc5: out_flags.wr / fwo_* -> ... -> the issue -> fa_q, fb_q, mv_q, mt_q, about
  // 200 endpoints)
`ifdef EXE_BREAK
  wire         en_x = 1'b1;      // (planted: loaded while EX holds its uop)
`else
  wire         en_x = !ex_v || ex_go;
`endif
  // (c9) for fsel fa_q holds frC (fsel reads frA only through the test record, and fa_q's other readers, the divider and
  // stfs, are not fsel): mv_q (frB, or frC for fsel: c5) goes, the small unit's value reads fb_q and fa_q
  wire         h_fsel = h.fp && !h.ld && !h.st && h.fk[5:4] == 2'd2 && h.fk[2:0] == 3'(MSC_FSEL);
`ifdef FSL_BREAK
  always_ff @(posedge clk) if (en_x) begin fa_q <= rr_a; fb_q <= rr_b; end      // (planted: fsel's frC not taken)
`else
  always_ff @(posedge clk) if (en_x) begin fa_q <= h_fsel ? rr_c : rr_a; fb_q <= rr_b; end
`endif
  logic        ex_sent;                  // EX's uop went to its unit from RR
  logic        ok_fast, ok_cvt, ok_cvt1, ok_dbl, d_busy, d_inj;
  logic        divblk, inj_d, f_last;    // f_* ops blocked by a divide; d_inj_req a cycle ago; an f_* op went in last cycle
  logic        fsw_on;                   // an FPSCR writer is in flight
  logic        rca_on;                   // an arithmetic op with Rc = 1 is in flight (from its issue to its retirement)
  // the WB side's uops in flight, numbered as they issue: n_p the next number, r_p the next to retire
  logic [2:0]  n_p, r_p, ex_nt;
  (* ramstyle = "MLAB, no_rw_check" *) logic [FLW+64:0] qm_c [8];      // the small unit's value, flags and single bit, an FPSCR instruction's new FPSCR
  wire  [FLW+64:0] cr_w = qm_c[r_p];
  // (c7) the head's decode from the uop's own bits (h.fzd, made by the decode): registers, not k_* of h.fk
`ifdef FZD_BREAK
  wire           h_unit = h.fzd[3] && !h.fk[4];      // (planted: the divider's ops not taken as unit ops)
`else
  wire           h_unit = h.fzd[3];
`endif
  wire           h_cvt  = h.fzd[1] || (h.fzd[0] && !fpscr_q[5]);
  wire           h_div  = h.fzd[2];
  wire           h_rrk  = h_unit && !h.fk[4] && !h_cvt && !h.cont;      // sent from RR: the single unit, the estimate pipe, the double unit
  // (c6) from the decode's route bits (h.frt) and the operands' single bits: one LUT an operand, one for the AND (c5:
  // fast_n of h.fk, two levels an operand)
`ifdef FRT_BREAK
  wire           rr_sgl = h.frt[4] | (h.frt[3] & h.fsg & rr_sa & rr_sb);      // (planted: frC's bit not tested)
`else
  wire           rr_sgl = h.frt[4] | (h.frt[3] & h.fsg & (!h.frt[2] | rr_sa) & (!h.frt[1] | rr_sb) & (!h.frt[0] | rr_sc));
`endif
  wire           ex_unit  = ex_v && ex.fzd[3];      // (c7) the decode's bit (k_unit of EX's uop)
  wire           ex_upend = ex_unit && !ex_sent;      // EX holds a conversion or a divide, sent as it leaves
  wire           ex_cvt   = k_cvt(ex, fpscr_q[5]);
  wire           s_go  = ex_upend && ex_go && !kill_all && !kill_ex;
  wire           cv_go = s_go && !ex.fk[4], dv_go = s_go && ex.fk[4];
  wire           rr_go = iss && h_rrk;
  wire           u_v_i = rr_go || cv_go;
  // the head's unit can take it: now (RR's kinds), or as it leaves EX (the conversion port: free next cycle; behind a
  // conversion that leaves EX now it may follow at once. The divider: free, and nothing went to the units this cycle)
`ifdef FRO_BREAK
  wire           h_can = 1'b1;      // (planted: a unit op issued whether or not its unit can take it)
`else
  wire           h_can = !u_full && !divblk &&
                         (h_rrk ? (!ex_upend && (rr_sgl ? ok_fast : ok_dbl)) :
                          h_div ? (!ex_upend && !d_busy) :
                                  (ok_cvt1 && (!ex_upend || (ex_go && ex_cvt))));
`endif
  // (c1) the units: the single unit, the estimate pipe and the double unit take the head's op, tag and single bit; the
  // issue and the route are on their valid bits only. The conversion port takes EX's op and tag on ports of its own.
  logic        o_due1, o_wr1;
  logic [4:1]  o_due;
  cf_fpu_units #(.TAGW(5), .CVP(1'b1), .C1(1'b1)) u_units (
    .clk, .rst,
    .f_valid(u_v_i), .f_op(fma_op_t'(h.fk[3:0])), .f_single(h.fsg), .f_fast(rr_go && rr_sgl), .f_ctl(fpscr_q[7:0]),
    .f_a(rr_a), .f_b(rr_b), .f_c(rr_c), .f_ad(rr_a), .f_bd(rr_b), .f_cd(rr_c), .f_bc(fb_q), .f_tag(h.rd),
    .f_opc(fma_op_t'(ex.fk[3:0])), .f_tagc(ex.rd), .f_due1(o_due1), .f_due(o_due),
    .f_fast_ok(ok_fast), .f_cvt(cv_go), .f_cvt_ok(ok_cvt), .f_cvt_ok1(ok_cvt1), .f_dbl_ok(ok_dbl),
    .d_start(dv_go), .d_op(div_op_t'(ex.fk[1:0])), .d_single(ex.fsg), .d_ctl(fpscr_q[7:0]), .d_a(fa_q), .d_b(fb_q), .d_tag(ex.rd),
    .d_busy, .d_inj_req(d_inj),
    .out_valid(o_v), .out_tag(o_tag), .out_div(o_div), .out_res(o_res), .out_flags(o_fl), .out_sv(o_sv), .f_wr1(o_wr1));

  // (c1) the small unit and the FPSCR instructions in RR, from RR's choice, into registers as the uop issues (their
  // inputs cannot change between RR and EX: an FPSCR reader or writer issues with nothing outstanding, and nothing FP
  // issues behind a writer; the small unit's ops read no FPSCR but mffs's)
  // (c4) the small unit split at ppc_fpu_misc's own test record: RR makes the operand tests and the value fsel / fmr /
  // fneg / fabs / fnabs start from (frC or frB) into registers as the uop issues; EX joins the compare, makes the flags
  // and the value from those registers (c3 had the whole unit in RR: RR's choice -> the unit -> sgl_val -> ms_sv_q, 13
  // levels, rc3_s1's lead)
  typedef struct packed { logic a_s, b_s, a_nan, b_nan, a_snan, b_snan, a_zero, b_zero, hi_lt, hi_eq, lo_lt, lo_eq; } mt_t;
  mt_t         mt_n, mt_q;
  always_comb begin
    mt_n.a_s    = rr_a[63];  mt_n.b_s = rr_b[63];
    mt_n.a_nan  = rr_a[62:52] == 11'h7FF && rr_a[51:0] != 52'd0;
    mt_n.b_nan  = rr_b[62:52] == 11'h7FF && rr_b[51:0] != 52'd0;
    mt_n.a_snan = mt_n.a_nan && !rr_a[51];
    mt_n.b_snan = mt_n.b_nan && !rr_b[51];
    mt_n.a_zero = rr_a[62:0] == 63'd0;  mt_n.b_zero = rr_b[62:0] == 63'd0;
    mt_n.hi_lt  = rr_a[62:31] < rr_b[62:31];  mt_n.hi_eq = rr_a[62:31] == rr_b[62:31];
    mt_n.lo_lt  = rr_a[30:0] < rr_b[30:0];    mt_n.lo_eq = rr_a[30:0] == rr_b[30:0];
  end
  // (c5) fsel: mv_q takes frC and EX chooses between it and fb_q (frB) by the test record's frA bits (rc4: fw_a -> frA's
  // tests -> the choice -> mv_q, 7-8 levels, -3.4 ns, 130 endpoints)

  // EX: ppc_fpu_misc's join (cmp_cr), result and flags, from the registers
  logic [3:0]  ms_crc;
  logic [63:0] ms_res;
  fpu_flags_t  ms_fl;
  always_comb begin
    logic m_lt, m_eq, l, e;
    m_lt = mt_q.hi_lt | (mt_q.hi_eq & mt_q.lo_lt);
    m_eq = mt_q.hi_eq & mt_q.lo_eq;
    e = m_eq & (mt_q.a_s == mt_q.b_s) | (mt_q.a_zero & mt_q.b_zero);
    if (mt_q.a_zero & mt_q.b_zero) l = 1'b0;
    else if (mt_q.a_s != mt_q.b_s) l = mt_q.a_s;
    else                           l = mt_q.a_s ? (~m_lt & ~m_eq) : m_lt;
    ms_crc = (mt_q.a_nan | mt_q.b_nan) ? 4'b0001 : {l, ~l & ~e, e, 1'b0};
    ms_res = 64'd0; ms_fl = '0;
    case (misc_op_t'(ex.fk[2:0]))
      MSC_FCMPU, MSC_FCMPO: begin
        ms_fl.fpcc_we = 1'b1; ms_fl.fprf = {1'b0, ms_crc}; ms_fl.exc.vxsnan = mt_q.a_snan | mt_q.b_snan;
        if (misc_op_t'(ex.fk[2:0]) == MSC_FCMPO) ms_fl.exc.vxvc = (mt_q.a_snan | mt_q.b_snan) ? ~fpscr_q[7] : (mt_q.a_nan | mt_q.b_nan);
      end
      MSC_FSEL:  begin ms_fl.wr = 1'b1; ms_res = (!mt_q.a_nan && (mt_q.a_zero || !mt_q.a_s)) ? fa_q : fb_q; end
      MSC_FMR:   begin ms_fl.wr = 1'b1; ms_res = fb_q; end
      MSC_FNEG:  begin ms_fl.wr = 1'b1; ms_res = {~fb_q[63], fb_q[62:0]}; end
      MSC_FABS:  begin ms_fl.wr = 1'b1; ms_res = {1'b0, fb_q[62:0]}; end
      MSC_FNABS: begin ms_fl.wr = 1'b1; ms_res = {1'b1, fb_q[62:0]}; end
      MSC_MFFS:  begin ms_fl.wr = 1'b1; ms_res = {32'd0, fpscr_q}; end
      default: ;
    endcase
  end
  // the word's fields as the decode carries them: mtfsf's FM (bits 24:17) in bo[3:0] and bi[4:1]; mtfsfi's crfD and mcrfs's
  // in crf (bits 25:23), mcrfs's crfS in bi[4:2] (bits 20:18); mtfsfi's IMM in imm[15:12]; mtfsb0 / mtfsb1's crbD in rd
  // (c11, area) the FPSCR instruction made in EX from EX's uop, frB's register (fb_q) and the FPSCR, as the small unit beside
  // it is: RR's copy and its 40 registers (fs_new_q, fs_cr1_q, fs_crf_q) go. RR's form stays in simulation for the check.
  logic [31:0] fs_new_q;
  logic [3:0]  fs_cr1_q, fs_crf_q;
  ppc_fpu_fpscr u_fs (.op(fs_op_t'(ex.fk[2:0])), .fpscr_in(fpscr_q), .flags('0), .fm({ex.bo[3:0], ex.bi[4:1]}), .frb_lo(fb_q[31:0]),
                      .fld(ex.fk[2:0] == 3'(FS_MCRFS) ? ex.bi[4:2] : ex.bo[4:2]), .imm(ex.imm[15:12]), .bitn(ex.rd), .fpscr_out(fs_new_q), .cr1(fs_cr1_q), .crf(fs_crf_q));
`ifdef VERILATOR
  logic [31:0] fs_new, r_fs_new;
  logic [3:0]  fs_cr1, fs_crf, r_fs_cr1, r_fs_crf;
  ppc_fpu_fpscr u_rfs (.op(fs_op_t'(h.fk[2:0])), .fpscr_in(fpscr_q), .flags('0), .fm({h.bo[3:0], h.bi[4:1]}), .frb_lo(rr_b[31:0]),
                       .fld(h.fk[2:0] == 3'(FS_MCRFS) ? h.bi[4:2] : h.bo[4:2]), .imm(h.imm[15:12]), .bitn(h.rd), .fpscr_out(fs_new), .cr1(fs_cr1), .crf(fs_crf));
`endif
  // stores: frS's word for this step (stfd: the high word, then the low; stfs: converted; stfiwx: the low word). (c5)
  // stfs's conversion split where ppc_fpu_ldst's PIPE splits it: its case, shift and frS (= fa_q: Quartus merges the two)
  // into registers as the uop issues, the shift and the word's choice in EX from them (rc4: fw_a -> RR's choice -> the
  // conversion -> sd_q, 7-10 levels, -3.45 ns)
  // (c6) written out here with fa_q as the value (c5 used ppc_fpu_ldst's PIPE form, whose own 64-bit copy of frS Quartus
  // did not merge with fa_q): RR's exponent tests into three small registers, the shift and the case in EX
  logic [31:0] stfs_w;
  logic [1:0]  st_cs;
  logic [4:0]  st_sh;
  logic        st_873;
  wire  [10:0] st_e = rr_a[62:52];
  always_ff @(posedge clk) if (en_x) begin
    st_cs  <= (st_e > 11'd896 || rr_a[62:0] == 63'd0) ? 2'd0 : (st_e >= 11'd874) ? 2'd1 : 2'd2;
    st_sh  <= 5'(11'd897 - st_e);
    st_873 <= st_e == 11'd873 && rr_a[51:0] != 52'd0;
  end
  wire  [52:0] st_dn = {1'b1, fa_q[51:0]} >> st_sh;
  always_comb case (st_cs)
`ifdef STC_BREAK
    2'd0:    stfs_w = {fa_q[63:62], fa_q[57:28]};      // (planted: the exponent's bits taken one place off)
`else
    2'd0:    stfs_w = {fa_q[63:62], fa_q[58:29]};
`endif
    2'd1:    stfs_w = {fa_q[63], 8'd0, st_dn[51:29]};
    default: stfs_w = {fa_q[63], 30'd0, st_873};
  endcase
`ifdef FST_BREAK
  wire [31:0] sd_x = ex.fsg ? stfs_w : (ex.fdw && ex.p4) ? fa_q[63:32] : fa_q[31:0];      // (planted: stfd's words swapped)
`else
  wire [31:0] sd_x = ex.fsg ? stfs_w : (ex.fdw && !ex.p4) ? fa_q[63:32] : fa_q[31:0];
`endif
  // their registers: EX's view of them
  always_ff @(posedge clk) if (en_x) begin
    mt_q <= mt_n;
`ifdef VERILATOR
    r_fs_new <= fs_new; r_fs_cr1 <= fs_cr1; r_fs_crf <= fs_crf;
`endif
  end
  wire         ms_sv = fpu_sgl_val(ms_res);      // (c4) for W's bit, made in EX before qm_c's write
  // what EX's uop writes into the CR field it names: a compare's LT GT EQ UN; mcrfs's field; an Rc = 1 move's or FPSCR
  // instruction's CR1 (FPSCR[0:3] after it: a move does not change the FPSCR, and nothing is outstanding)
  wire ex_cmp = ex.fk[5:4] == 2'd2 && (ex.fk[2:0] == 3'(MSC_FCMPU) || ex.fk[2:0] == 3'(MSC_FCMPO));
`ifdef FCR_BREAK
  wire [3:0] ms_crx = {ms_crc[2], ms_crc[3], ms_crc[1:0]};      // (planted: a compare's LT and GT swapped)
`else
  wire [3:0] ms_crx = ms_crc;
`endif
  assign ex_crv = ex_cmp ? ms_crx : ex.fk[5:4] == 2'd3 ? (ex.fk[2:0] == 3'(FS_MCRFS) ? fs_crf_q : fs_cr1_q) : fpscr_q[31:28];
  assign ex_sd = sd_x;
  // loads: lfs's word made a double as it retires; lfd's high word kept from its first step
  logic [63:0] lfs_d;
  logic [31:0] lh_q;
  logic        lh_z, lh_r;
  ppc_fpu_ldst #(.PIPE(1'b0)) u_lfs (.clk, .lfs_word(wb_w), .lfs_dbl(lfs_d), .stfs_dbl(64'd0), .stfs_en(1'b1), .stfs_word());

  // ------------------------------------------------------------ RR's hazard
  wire [2:0] rdm = h.fzd[9:7];
  wire h_wr  = h.fp && !h.st && !h.cont;
  // (CMPO) 0: a compare waits in RR until no unit op is outstanding, as today's core has it (fs_idle), so the FPSCR's
  // values change in program order. 1: it does not wait; its flags are applied as it retires and an older unit result
  // written later leaves FPCC alone (sup_on): the FPSCR is the same wherever an instruction can read it, but its
  // values in between come in another order than today's, which the differential bench's FPSCR list does not accept
  localparam bit CMPO = 1'b0;
  wire h_cmp = h.fzd[4];
  wire f_none = u_none && n_p == r_p && !w_v && !ex_upend;      // nothing FP is outstanding
  always_comb begin
    fz = 1'b0;
    if (rca_on) fz = 1'b1;                                           // an Rc = 1 arithmetic op serializes everything
    else if (h.fp && !h.cont) begin
      if ((rdm[2] && pd_a && !(h.st && sl_ok1)) || (rdm[1] && pd_b) || (rdm[0] && pd_c)) fz = 1'b1;      // (c2) a store's frS may come to the slot
      if (h.fzd[6] && pd_w) fz = 1'b1;
`ifndef FSW_BREAK
      if (fsw_on) fz = 1'b1;      // (FSW_BREAK planted: FP ops issued behind an FPSCR writer)
`endif
      if (h.fzd[5] && !f_none) fz = 1'b1;
      if (!CMPO && h_cmp && !(u_none && !ex_upend)) fz = 1'b1;
      if (h_unit && !h_can) fz = 1'b1;
    end
    else if (h.fp && h.st) begin                                     // a store's later step reads frS again
      if (pd_a && !sl_own) fz = 1'b1;                                // (c2) ... or takes the slot its first step took
    end
  end

`ifdef PROF
  // (profile) fz's reason, one a cycle (the first that holds): 1 the Rc = 1 serializer, 4 a read of a pending FPR, 7 the
  // same but the reader is a store (frS), 9 a writer behind a pending write of its FPR (WAW), 10 an FPSCR writer in
  // flight or an FPSCR reader / writer waiting for nothing outstanding, 8 no number free for a unit op, 11 the unit
  // cannot take the op, 12 a store's later step,
  // 6 a compare waiting for the units to drain, 0 none
  logic [3:0] fzr;
  always_comb begin
    fzr = 4'd0;
    if (rca_on) fzr = 4'd1;
    else if (h.fp && !h.cont) begin
      if ((rdm[2] && pd_a && !(h.st && sl_ok1)) || (rdm[1] && pd_b) || (rdm[0] && pd_c)) fzr = h.st ? 4'd7 : 4'd4;
      else if (k_fpr(h) && pd_w) fzr = 4'd9;
      else if (fsw_on || (k_fsy(h) && !f_none)) fzr = 4'd10;
      else if (!CMPO && h_cmp && !(u_none && !ex_upend)) fzr = 4'd6;
      else if (h_unit && u_full) fzr = 4'd8;
      else if (h_unit && !h_can) fzr = 4'd11;
    end
    else if (h.fp && h.st && pd_a && !sl_own) fzr = 4'd12;
  end
`endif
  // ------------------------------------------------------------ the state
  wire         wb_c  = wb_go && k_wbc(wb);                 // an FP writer retires
  wire         wb_cu = wb_c && k_unit(wb);                 // ... a unit op
  wire         wb_cw = wb_c && !k_unit(wb);                // ... the WB side's: into W
  wire         l_h1  = wb_go && wb.fp && !wb.st && wb.ld && wb.fdw && !wb.p4;      // lfd's first step
  wire [63:0]  w_in  = wb.ld ? (wb.fsg ? lfs_d : {lh_q, wb_w}) : cr_w[63:0];
  wire         ex_kw = kill_ex && ex_v && ex.fp && !ex.st && !ex.cont;            // a redirect drops EX's FP writer
  always_ff @(posedge clk) begin
    if (l_h1) begin
      lh_q <= wb_w;
      // (c1) lfd's high word's part of fpu_sgl_val, as it comes: zero exponent and fraction; or an exponent in single range
      lh_z <= wb_w[30:0] == 31'd0;
      lh_r <= wb_w[30:20] != 11'd0 && (wb_w[30:20] == 11'h7FF || (wb_w[30:20] >= 11'd874 && wb_w[30:20] <= 11'd1150));
    end
    if (wb_cw) begin
      w_rd <= wb.rd; w_wf <= k_fpr(wb); w_fs <= !wb.ld; w_dir <= k_fsw(wb); w_val <= w_in; w_fl <= fpu_flags_t'(cr_w[FLW+63:64]);
`ifdef AQL_BREAK
      if (wb.ld && wb.fsg) w_val[63:32] <= lh_q;      // (planted: lfs's high half not written)
`endif
      // (c1) by parts: lfs's word is a single value; lfd's from its high word's part and the low word; the WB side's
      // other values carry their bit from RR (qm_c)
      w_sv <= wb.ld ? (wb.fsg || (lh_z && wb_w == 32'd0) || (lh_r && wb_w[28:0] == 29'd0)) : cr_w[FLW+64];
    end
    // the small unit's value or an FPSCR instruction's new FPSCR (its flags are not read) as the uop leaves EX
`ifdef AQS_BREAK
    if (ex_go && ex_v && ex.fp && !ex.ld && !ex.st && ex.fk[5]) qm_c[ex_nt + 3'd1] <= ex.fk[4] ? {1'b0, FLW'(0), 32'd0, fs_new_q} : {ms_sv, ms_fl, ms_res};      // (planted: the small unit's value under another number)
`else
    if (ex_go && ex_v && ex.fp && !ex.ld && !ex.st && ex.fk[5]) qm_c[ex_nt] <= ex.fk[4] ? {1'b0, FLW'(0), 32'd0, fs_new_q} : {ms_sv, ms_fl, ms_res};
`endif
    // E: a result that is not written as it comes out
    if (o_v) qm_x[o_p] <= {o_sv, o_fl, o_tag, o_res};      // (c1) every result, from registers: E's pointers say what is in it
  end
  // (c1) the pending bits' next value. A flush clears the bits of the FP writers in EX, M1, M2 and WB: none of them has
  // retired, every writer issued and not retired is in one of them, and WAW leaves at most one writer an FPR outstanding
`ifdef FPD_BREAK
  assign p_set = iss && h_wr && k_fpr(h) && !h.ld;      // (planted: a load's FPR not pending)
`else
  assign p_set = iss && h_wr && h.fzd[6];      // (c9) the decode's bit (k_fpr of the head)
`endif
`ifdef FPD_BREAK
  wire [31:0] p_oh = (h_wr && k_fpr(h) && !h.ld) ? 32'd1 << h.rd : 32'd0;
`else
  (* keep = 1 *) wire [31:0] p_oh = (h_wr && h.fzd[6]) ? 32'd1 << h.rd : 32'd0;
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && ((iss ? p_oh : 32'd0) != (p_set ? 32'd1 << h.rd : 32'd0))) $fatal(1, "cf_fpx c11: the issue's one-hot set differs from p_set's");
`endif
  // (c4) pend_pre: the next value but the issue's set (no issue happens in a flush's cycle, so the set comes last)
  always_comb begin
    pend_pre = pend;
    if (p_clr) pend_pre[p_rd] = 1'b0;
    if (kill_all) begin
`ifndef BKP_BREAK
      pend_pre = pend_c;      // (BKP_BREAK planted: the flushed writers' FPRs stay pending)
      if (p_clr) pend_pre[p_rd] = 1'b0;
`endif
    end else if (ex_kw && k_fpr(ex)) pend_pre[ex.rd] = 1'b0;
    // (c11) the issue's set joined last: the FPR's one-hot made from the head's registers beside the issue (rc10: m2_hwb
    // -> m2_ud -> p_set -> the decode of h.rd -> pend_nx, the decode's 1.9 ns route behind the issue, -2.87)
    pend_nx = pend_pre | ({32{iss}} & p_oh);
  end
  // pend_c: pend for the writers that have retired (b1's). Taking the flushed writers' numbers from the stages instead
  // does not work here: a stage's valid falls before the flush (fpchk 16001: M2's writer of f18 with m2_v already 0 in
  // exc_q's cycle), so b1's form stays
  always_ff @(posedge clk) begin
    logic [31:0] pc;
    if (rst) pend_c <= '0;
    else begin
      pc = pend_c;
      if (p_clr) pc[p_rd] = 1'b0;
      if (wb_c && k_fpr(wb)) pc[wb.rd] = 1'b1;
      pend_c <= pc;
    end
  end
  // (c1) the head's operand registers (the file read a cycle ahead, or kept), and the selects made for the next head:
  // c*, the next head's numbers (n_f* if the head loads another uop, its own if it stays)
  wire [4:0]     ca = h_ld ? n_fa : ha_n, cb = h_ld ? n_fb : hb_n, cc = h_ld ? n_fc : hc_n, cd = h_ld ? n_rd : hd_n;
  logic [4:0]    rdl [QN];                                     // each unit op's FPR, by its number
  wire [QB-1:0]  o_n  = o_v ? o_p + 1'b1 : o_p;                // the number of the result on the port next cycle
  wire           nx_l = o_due1 && !u_k[o_n];                   // ... there is one and it is live (a kill now empties the queue)
  wire [4:0]     nx_r = rdl[o_n];
  wire           wn_v = wb_cw && k_fpr(wb);                    // W next cycle: clears its FPR's bit
  fpu_flags_t    cr_fl;
  assign cr_fl = fpu_flags_t'(cr_w[FLW+63:64]);
  wire           wn_w = wn_v && (wb.ld || cr_fl.wr);      // ... and writes it
  wire [QB-1:0]  e_in = (o_dir || e_adv) ? e_i + 1'b1 : e_i;   // E's oldest next cycle
  // (c5) pend_pre's bit r, written out: the registered bit (pend, or pend_c at a flush) and the port's clear of r side by
  // side, so the clear (p_clr: E's and the output register's state, 4-5 levels) meets the bit's 32-way read at the end
  // instead of going through every bit before it (rc4: u_c / o_p -> pn_*, 10 levels, -3.2 ns)
  // (every input an argument: Quartus 17's elaboration stops on a function that reads the module's signals)
  wire           pk_ex = !kill_all && ex_kw && k_fpr(ex);
  wire [31:0]    pk_v  = kill_all ? pend_c : pend;
  function automatic logic pnx_f(input logic [4:0] r, input logic [31:0] pv, input logic clr, input logic [4:0] prd, input logic kx, input logic [4:0] kr);
`ifdef PNX_BREAK
    pnx_f = pv[r] && !(kx && kr == r);      // (planted: the port's clear not looked at)
`else
    pnx_f = pv[r] && !(clr && prd == r) && !(kx && kr == r);
`endif
  endfunction
  wire           pnx_na = pnx_f(n_fa, pk_v, p_clr, p_rd, pk_ex, ex.rd), pnx_ha = pnx_f(ha_n, pk_v, p_clr, p_rd, pk_ex, ex.rd);
  wire           pnx_nb = pnx_f(n_fb, pk_v, p_clr, p_rd, pk_ex, ex.rd), pnx_hb = pnx_f(hb_n, pk_v, p_clr, p_rd, pk_ex, ex.rd);
  wire           pnx_nc = pnx_f(n_fc, pk_v, p_clr, p_rd, pk_ex, ex.rd), pnx_hc = pnx_f(hc_n, pk_v, p_clr, p_rd, pk_ex, ex.rd);
  wire           pnx_nd = pnx_f(n_rd, pk_v, p_clr, p_rd, pk_ex, ex.rd), pnx_hd = pnx_f(hd_n, pk_v, p_clr, p_rd, pk_ex, ex.rd);
`ifdef CWT_BREAK
  wire           wt_k = 1'b0;      // (planted: a staying head does not take the write of its FPR)
`else
  wire           wt_k = 1'b1;
`endif
  always_ff @(posedge clk) begin
    oa <= h_ld ? ((p_we && p_rd == n_fa) ? p_val : rf_a[63:0]) : ((wt_k && p_we && p_rd == ha_n) ? p_val : oa);
    ob <= h_ld ? ((p_we && p_rd == n_fb) ? p_val : rf_b[63:0]) : ((wt_k && p_we && p_rd == hb_n) ? p_val : ob);
    oc <= h_ld ? ((p_we && p_rd == n_fc) ? p_val : rf_c[63:0]) : ((wt_k && p_we && p_rd == hc_n) ? p_val : oc);
    os_a <= h_ld ? ((p_we && p_rd == n_fa) ? p_sv : !rf_a[64]) : ((wt_k && p_we && p_rd == ha_n) ? p_sv : os_a);
    os_b <= h_ld ? ((p_we && p_rd == n_fb) ? p_sv : !rf_b[64]) : ((wt_k && p_we && p_rd == hb_n) ? p_sv : os_b);
    os_c <= h_ld ? ((p_we && p_rd == n_fc) ? p_sv : !rf_c[64]) : ((wt_k && p_we && p_rd == hc_n) ? p_sv : os_c);
    // (c4) each select made for both candidates and chosen by h_ld last; the issue's own pending bit (the set) last of all
    pn_a <= h_ld ? (pnx_na || (p_set && h.rd == n_fa)) : (pnx_ha || (p_set && h.rd == ha_n));
    pn_b <= h_ld ? (pnx_nb || (p_set && h.rd == n_fb)) : (pnx_hb || (p_set && h.rd == hb_n));
    pn_c <= h_ld ? (pnx_nc || (p_set && h.rd == n_fc)) : (pnx_hc || (p_set && h.rd == hc_n));
    pn_d <= h_ld ? (pnx_nd || (p_set && h.rd == n_rd)) : (pnx_hd || (p_set && h.rd == hd_n));
`ifdef CFS_BREAK
    fw_a <= nx_l && nx_r == ha_n;      // (planted: the forward's select made for the head that stays, whatever loads)
`else
    fw_a <= h_ld ? (nx_l && nx_r == n_fa) : (nx_l && nx_r == ha_n);
`endif
    fw_b <= h_ld ? (nx_l && nx_r == n_fb) : (nx_l && nx_r == hb_n); fw_c <= h_ld ? (nx_l && nx_r == n_fc) : (nx_l && nx_r == hc_n);
    fw_d <= h_ld ? (nx_l && nx_r == n_rd) : (nx_l && nx_r == hd_n);
`ifdef FWO_BREAK
    fwo_a <= h_ld ? (nx_l && nx_r == n_fa) : (nx_l && nx_r == ha_n);      // (planted: the next result's write enable not taken)
    fwo_b <= h_ld ? (nx_l && nx_r == n_fb) : (nx_l && nx_r == hb_n);
    fwo_c <= h_ld ? (nx_l && nx_r == n_fc) : (nx_l && nx_r == hc_n);
`elsif CFS_BREAK
    fwo_a <= nx_l && o_wr1 && nx_r == ha_n;
    fwo_b <= h_ld ? (nx_l && o_wr1 && nx_r == n_fb) : (nx_l && o_wr1 && nx_r == hb_n);
    fwo_c <= h_ld ? (nx_l && o_wr1 && nx_r == n_fc) : (nx_l && o_wr1 && nx_r == hc_n);
`else
    fwo_a <= h_ld ? (nx_l && o_wr1 && nx_r == n_fa) : (nx_l && o_wr1 && nx_r == ha_n);
    fwo_b <= h_ld ? (nx_l && o_wr1 && nx_r == n_fb) : (nx_l && o_wr1 && nx_r == hb_n);
    fwo_c <= h_ld ? (nx_l && o_wr1 && nx_r == n_fc) : (nx_l && o_wr1 && nx_r == hc_n);
`endif
    cw_a <= h_ld ? (wn_v && wb.rd == n_fa) : (wn_v && wb.rd == ha_n); cw_b <= h_ld ? (wn_v && wb.rd == n_fb) : (wn_v && wb.rd == hb_n);
    cw_c <= h_ld ? (wn_v && wb.rd == n_fc) : (wn_v && wb.rd == hc_n); cw_d <= h_ld ? (wn_v && wb.rd == n_rd) : (wn_v && wb.rd == hd_n);
    by_a <= h_ld ? (wn_w && wb.rd == n_fa) : (wn_w && wb.rd == ha_n); by_b <= h_ld ? (wn_w && wb.rd == n_fb) : (wn_w && wb.rd == hb_n);
    by_c <= h_ld ? (wn_w && wb.rd == n_fc) : (wn_w && wb.rd == hc_n);
    ow_d <= (h_ld ? nx_r == n_rd : nx_r == hd_n) && nx_l && e_in == o_n && (u_c[o_n] || (wb_cu && c_t == o_n));
    // (c8) written whenever a number is free, not on the send: a_i is not in flight then, so nothing reads rdl[a_i] before
    // the op that takes it is sent, and at that edge it gets the op's FPR as before (rc7_s3: m2_ist -> m2_ud -> the issue ->
    // rdl's enables, -3.23, 40 endpoints)
`ifdef RDL_BREAK
    rdl[a_i] <= h.rd;      // (planted: EX's sends given the head's FPR)
`else
    if (!u_full) rdl[a_i] <= (cv_go || dv_go) ? ex.rd : h.rd;
`endif
  end
  // (c2) the store slot
  // the results 2, 3 and 4 cycles from now (1 to 3 from the next cycle): their numbers follow o_n in order
  wire [QB-1:0] dn2 = o_n + QB'(o_due[1]), dn3 = dn2 + QB'(o_due[2]), dn4 = dn3 + QB'(o_due[3]);
  // (c5) made for both candidates and chosen by h_ld last (rc4_s1: h.ld -> the issue -> ca -> the compares -> sw_a, 10
  // levels, -4.10 ns)
  wire          sv2 = o_due[2] && !u_k[dn2], sv3 = o_due[3] && !u_k[dn3], sv4 = o_due[4] && !u_k[dn4];
  wire [4:0]    sr2 = rdl[dn2], sr3 = rdl[dn3], sr4 = rdl[dn4];
  function automatic logic swc_f(input logic [4:0] c, input logic v2, v3, v4, input logic [4:0] r2, r3, r4);
    swc_f = (v2 && r2 == c) || (v3 && r3 == c) || (v4 && r4 == c);
  endfunction
`ifdef SLW_BREAK
  wire         sw_n = o_due[2] || o_due[3] || o_due[4];      // (planted: any result to come taken as frS's)
`elsif SWC_BREAK
  wire         sw_n = swc_f(ha_n, sv2, sv3, sv4, sr2, sr3, sr4);                             // (planted: the compare made for the head that stays, whatever loads)
`else
  // (c6) each number's FPR compared with the two candidates first (8 x 2 compares from registers), then read at the three
  // numbers to come: the numbers' adds (o_n, dn2..dn4) and the compares side by side (rc5_s3: o_p -> dn* -> rdl[dn*] ->
  // the compares -> sw_a, 11 levels)
  logic [QN-1:0] smn, smh;
  always_comb for (int j = 0; j < QN; j++) begin smn[j] = !u_k[j] && rdl[j] == n_fa; smh[j] = !u_k[j] && rdl[j] == ha_n; end
`ifdef SWM_BREAK
  wire         sw_n = h_ld ? (o_due[2] && smn[dn2]) || (o_due[3] && smn[dn3]) : (o_due[2] && smh[dn2]) || (o_due[3] && smh[dn3]);      // (planted: the fourth cycle's result left out)
`else
  wire         sw_n = h_ld ? (o_due[2] && smn[dn2]) || (o_due[3] && smn[dn3]) || (o_due[4] && smn[dn4])
                           : (o_due[2] && smh[dn2]) || (o_due[3] && smh[dn3]) || (o_due[4] && smh[dn4]);
`endif
  // synthesis translate_off
`ifndef SWM_BREAK
  always_ff @(posedge clk) if (!rst && sw_n != (h_ld ? swc_f(n_fa, sv2, sv3, sv4, sr2, sr3, sr4) : swc_f(ha_n, sv2, sv3, sv4, sr2, sr3, sr4)))
    $fatal(1, "cf_fpx c6: the slot's compare by numbers differs");
`endif
  // synthesis translate_on
`endif
  always_ff @(posedge clk) sw_a <= sw_n;
  // (c4) a slotted store has not yet moved into WB: a register (c3 made it from the stages' valids, which put m2_v ->
  // fz -> the issue -> the selects' candidates in one path: rc3_s1, -3.15 to -3.50)
  // (an stfd's two steps may be slotted, so it counts the slotted steps between their issue and their move into WB)
  logic [1:0]  sl_n;
  wire         sl_in  = iss && fps_slot;
  wire         sl_out = (m2_go && m2_v && m2.fp && m2.st && m2.frc) || (kill_ex && ex_v && ex.fp && ex.st && ex.frc);
  always_ff @(posedge clk)
    if (rst || kill_all) sl_n <= 2'd0;
    else sl_n <= sl_n + {1'b0, sl_in} - {1'b0, sl_out};
  logic        sl_bq;
  always_ff @(posedge clk) sl_bq <= !rst && !kill_all && (sl_n + {1'b0, sl_in} - {1'b0, sl_out}) != 2'd0;
  assign       sl_busy = sl_bq;
  // synthesis translate_off
  logic        sl_fl;      // a flush in the last two cycles (the stages' valids fall around it)
  always_ff @(posedge clk) sl_fl <= kill_all || kill_ex;
  wire         sl_st = (ex_v && ex.fp && ex.st && ex.frc) || (m1_v && m1.fp && m1.st && m1.frc) || (m2_v && m2.fp && m2.st && m2.frc);
  always_ff @(posedge clk) if (!rst && !kill_all && !kill_ex && !sl_fl && sl_bq != sl_st)
    $fatal(1, "cf_fpx c4: the slot's busy register (%b) differs from the stages' slotted stores (%b)", sl_bq, sl_st);
  // synthesis translate_on
`ifdef SLB_BREAK
  assign       sl_ok1  = sw_a && !fpscr_q[7] && !fpscr_q[4];      // (planted: a second slotted store let in)
`elsif NOSLOT
  assign       sl_ok1  = 1'b0;      // (c1's behaviour: no slot)
`else
  assign       sl_ok1  = sw_a && !fpscr_q[7] && !fpscr_q[4] && !sl_busy;
`endif
`ifdef NOSLOT
  assign       fps_slot = 1'b0;
`else
  assign       fps_slot = h.fp && h.st && pd_a && (h.cont ? sl_own : sl_ok1);
`endif
  wire         cap  = sl_k && o_v && !u_k[o_p] && o_tag == sl_r;      // frS's result is on o_res
  // (c12) c11's registered case (out_stm, made in the units) taken out: it cost the double unit about 120 ALM for 0.13 ns
  // (NOTES 29.4); stfs's word of o_res is made here as in c10
  logic [31:0] o_stfs;
  ppc_fpu_ldst #(.PIPE(1'b0)) u_ostfs (.clk, .lfs_word(32'd0), .lfs_dbl(), .stfs_dbl(o_res), .stfs_en(1'b1), .stfs_word(o_stfs));
  wire [31:0]  cw0 = sl_s ? o_stfs : sl_d ? o_res[63:32] : o_res[31:0];
  assign fps_wd = m2.p4 ? (cap ? o_res[31:0] : sl_w1) : (cap ? cw0 : sl_w0);
  always_ff @(posedge clk) begin
    if (rst) begin sl_k <= 1'b0; sl_own <= 1'b0; end
    else begin
`ifdef SLC_BREAK
      if (cap) begin sl_k <= 1'b0; sl_w0 <= o_res[63:32]; sl_w1 <= o_res[31:0]; end      // (planted: stfs's word not converted)
`else
      if (cap) begin sl_k <= 1'b0; sl_w0 <= cw0; sl_w1 <= o_res[31:0]; end
`endif
      if (iss && h.fp && h.st && h.cont) sl_own <= 1'b0;
      if (iss && fps_slot && !h.cont) begin sl_k <= 1'b1; sl_r <= ha_n; sl_s <= h.fsg; sl_d <= h.fdw; sl_own <= h.fdw; end
      if (kill_all || kill_ex) sl_own <= 1'b0;
    end
  end
  // synthesis translate_off
  always_ff @(posedge clk) if (!rst) begin
    if (m2_go && m2_v && m2.fp && m2.st && m2.frc && sl_k && !cap) $fatal(1, "cf_fpx c2: a slotted store moves into WB without its word");
    if (iss && fps_slot && !h.cont && cap) $fatal(1, "cf_fpx c2: a store slotted in the cycle its word comes");
  end
  // synthesis translate_on
  always_ff @(posedge clk) begin
    logic [2:0]  rn;
    logic [QB-1:0] en;
    if (rst) begin
      a_p <= '0; e_p <= '0; c_p <= '0; o_p <= '0; u_v <= '0; u_c <= '0; u_k <= '0; pend <= '0; fpscr_q <= 32'd0; fsw_on <= 1'b0; rca_on <= 1'b0;
      divblk <= 1'b0; inj_d <= 1'b0; f_last <= 1'b0; ex_sent <= 1'b0; w_v <= 1'b0; n_p <= '0; r_p <= '0; sup_on <= 1'b0;
    end else begin
      rn = r_p;
      // the divider's block: from a divide's start to the cycle after its hand-over (d_inj_req falling)
      inj_d <= d_inj; f_last <= u_v_i;
      if (dv_go) divblk <= 1'b1; else if (divblk && !d_busy && !d_inj && !inj_d) divblk <= 1'b0;
      // the port's write: the FPSCR, the pending bits
      en = (o_dir || e_adv) ? e_i + 1'b1 : e_i;
      if (sup_on && en == sup_p) sup_on <= 1'b0;
      if (p_w) begin
        if (w_dir) begin fpscr_q <= w_val[31:0]; fsw_on <= 1'b0; end
        else if (w_fs) begin
          fpscr_q <= fs_flg;
          if (w_fl.fpcc_we) begin sup_on <= en != c_i; sup_p <= c_i; end      // unit results up to c_p are older than this compare
        end
      end else if (p_unit) fpscr_q <= fs_un;
      // the unit ops' numbers: a result out, E's oldest gone
      if (o_v) o_p <= o_p + 1'b1;
      if (o_dir || e_adv) begin
        u_v[e_i] <= 1'b0; e_p <= e_p + 1'b1;
      end
      // issue: EX's operand registers; a number for the WB side's writer; the pending bit
      if (iss) begin
        ex_sent <= rr_go;
        if (h_wr) begin
          if (!h_unit) begin ex_nt <= n_p; n_p <= n_p + 1'b1; end
          if (k_fsw(h)) fsw_on <= 1'b1;
          if (k_rca(h)) rca_on <= 1'b1;
        end
      end
      // a unit op sent: its number
      // (c8) a free number's kill and retire bits are cleared whenever it is free (nothing reads them while u_v is 0, and a
      // flush marks only numbers in flight), so only u_v and a_p wait on the send (rc7_s3: m2_ist -> the issue -> u_*)
`ifdef UKC_BREAK
      if (u_v_i || dv_go) begin u_v[a_i] <= 1'b1; a_p <= a_p + 1'b1; end      // (planted: the bits not cleared)
`else
      if (!u_full) begin u_k[a_i] <= 1'b0; u_c[a_i] <= 1'b0; end
      if (u_v_i || dv_go) begin u_v[a_i] <= 1'b1; a_p <= a_p + 1'b1; end
`endif
      // retirement
      if (a_p != c_p && u_k[c_i] && !wb_cu) c_p <= c_p + 1'b1;      // the retire point passes a flushed op
      if (wb_cu) begin u_c[c_t] <= 1'b1; c_p <= c_p + (c_t == c_i ? 2'd1 : 2'd2); end
      w_v <= wb_cw;
      if (wb_cw) rn = r_p + 3'd1;
      r_p <= rn;
      if (wb_c && k_rca(wb)) rca_on <= 1'b0;
      // flushes. An exception's: every unit op in flight that has not retired is marked (its result is dropped as it
      // comes out or as it reaches E's head), the WB side's numbers are given back, and the pending bits are those of
      // the retired writers. A redirect's: EX's uop alone (the last issued: nothing issues in a flush's cycle).
      if (kill_all) begin
`ifndef FKA_BREAK
        for (int k = 0; k < QN; k++) if (u_v[k] && !u_c[k]) u_k[k] <= 1'b1;      // (FKA_BREAK planted: a flush kills nothing)
`endif
`ifndef FKL_BREAK
        c_p <= a_p;      // (FKL_BREAK planted: the retire point not moved past the flushed ops)
`endif
        n_p <= rn;
        fsw_on <= 1'b0; rca_on <= 1'b0;
      end else if (ex_kw) begin
        if (ex_sent) u_k[a_i - 1'b1] <= 1'b1;      // sent from RR: its result still comes
        else if (!k_unit(ex)) n_p <= n_p - 1'b1;
        if (k_fsw(ex)) fsw_on <= 1'b0;
        if (k_rca(ex)) rca_on <= 1'b0;
      end
      pend <= pend_nx;
    end
  end
  // (c12) the registers above, their next value for both cases of the late term
  wire [QB:0]    pd_n  = a_p - e_p - {{QB{1'b0}}, o_dir || e_adv};      // a_p - e_p next cycle without a send
  wire [QB:0]    pd_s  = pd_n + 1'b1;                                     // ... with one
  wire           sendx = u_v_i || dv_go;
  wire [2:0]     rnx   = r_p + {2'd0, wb_cw};
  wire           np_dn = ex_kw && !ex_sent && !k_unit(ex);
  wire [2:0]     npx   = kill_all ? rnx : np_dn ? n_p - 1'b1 : n_p;          // n_p next cycle without the issue's number
  wire [2:0]     npi   = kill_all ? rnx : np_dn ? n_p - 1'b1 : n_p + 1'b1;   // ... with it
  wire           np_inc = iss && h_wr && !h_unit;
  always_ff @(posedge clk) begin
    if (rst) begin u_full <= 1'b0; u_none <= 1'b1; np_rq <= 1'b1; end
    else begin
      u_full <= sendx ? pd_s == (QB+1)'(QN) : pd_n == (QB+1)'(QN);
      u_none <= sendx ? pd_s == '0 : pd_n == '0;
      np_rq  <= np_inc ? npi == rnx : npx == rnx;
    end
  end
  // synthesis translate_off
  // (simulation) the route from the bits against the operands themselves; the results in issue order; a conversion or
  // a divide taken as it leaves EX; one write a cycle
  logic [4:0] sq_rd [QN];
  always_ff @(posedge clk) begin
    if (u_v_i || dv_go) sq_rd[a_i] <= rr_go ? h.rd : ex.rd;
`ifndef RDL_BREAK
    if (!rst) for (int k = 0; k < QN; k++) if (u_v[k] && rdl[k] != sq_rd[k]) $fatal(1, "cf_fpx c8: rdl[%0d] differs from the sent op's FPR", k);
`endif
    if (!rst) begin
`ifndef ASV_BREAK
`ifndef ASV2_BREAK
`ifndef ASV3_BREAK
      if (rr_go && rr_sgl != fpu_fast_route(fma_op_t'(h.fk[3:0]), h.fsg, rr_a, rr_b, rr_c))
        $fatal(1, "cf_fpx: RR's route from the bits differs from the operands'");
`endif
`endif
`endif
`ifndef FRO_BREAK
      if (o_v && (!u_v[o_p] || o_tag != sq_rd[o_p])) $fatal(1, "cf_fpx: a unit's result out of issue order (FPR %0d)", o_tag);
      if (cv_go && (!ok_cvt || divblk)) $fatal(1, "cf_fpx: a conversion left EX with its port not free");
      if (dv_go && (d_busy || divblk || f_last)) $fatal(1, "cf_fpx: a divide left EX with the divider not free");
      if ((u_v_i || dv_go) && u_full) $fatal(1, "cf_fpx: a unit op sent with no number free");
`endif
      if (rr_go && cv_go) $fatal(1, "cf_fpx: two ops to the units in one cycle");
      if (wb_cu && !u_v[c_t]) $fatal(1, "cf_fpx: a unit op retires without its number");
      if (kill_all && (wb_c || iss)) $fatal(1, "cf_fpx: a retirement or an issue in a flush's cycle");
    end
  end
  // (c1, simulation) every register made a cycle ahead against b1's form of it made in the cycle
  logic [63:0] fc_q;
  always_ff @(posedge clk) if (en_x) fc_q <= rr_c;
  function automatic logic pr_b1(input logic [4:0] r);
    pr_b1 = pend[r] && !(o_live && o_tag == r) && !(w_v && w_wf && w_rd == r);
  endfunction
  wire         b_fa = o_live && o_fl.wr && o_tag == ha_n, b_fb = o_live && o_fl.wr && o_tag == hb_n, b_fc = o_live && o_fl.wr && o_tag == hc_n;
  wire         b_ba = w_we && w_rd == ha_n, b_bb = w_we && w_rd == hb_n, b_bc = w_we && w_rd == hc_n;
  wire  [63:0] b_ra = b_fa ? o_res : b_ba ? w_val : fm_a[ha_n][63:0], b_rb = b_fb ? o_res : b_bb ? w_val : fm_b[hb_n][63:0],
               b_rc = b_fc ? o_res : b_bc ? w_val : fm_c[hc_n][63:0];
  wire         b_sa = b_fa ? o_sv : b_ba ? w_sv : !fm_a[ha_n][64], b_sb = b_fb ? o_sv : b_bb ? w_sv : !fm_b[hb_n][64],
               b_sc = b_fc ? o_sv : b_bc ? w_sv : !fm_c[hc_n][64];
  wire         b_pw = pend[hd_n] && !(o_wr && o_tag == hd_n) && !(w_v && w_wf && w_rd == hd_n);
  logic [63:0] c_ms_res; logic [3:0] c_ms_cr, c_ms_crc; fpu_flags_t c_ms_fl, c_ms_flc; logic [31:0] c_fs_new, c_stfs; logic [3:0] c_fs_cr1, c_fs_crf;
  logic [63:0] fa_s;      // (c9) frA as it was (fa_q holds frC for fsel)
  always_ff @(posedge clk) if (en_x) fa_s <= rr_a;
  ppc_fpu_misc #(.PIPE(1'b0)) u_cmisc (.clk, .op(misc_op_t'(ex.fk[2:0])), .ctl(fpscr_q[7:0]), .a(fa_s), .b(fb_q), .c(fc_q), .fpscr(fpscr_q),
                                       .res(c_ms_res), .cr(c_ms_cr), .flags(c_ms_fl), .cr_c(c_ms_crc), .flags_c(c_ms_flc));
  ppc_fpu_fpscr u_cfs (.op(fs_op_t'(ex.fk[2:0])), .fpscr_in(fpscr_q), .flags('0), .fm({ex.bo[3:0], ex.bi[4:1]}), .frb_lo(fb_q[31:0]),
                       .fld(ex.fk[2:0] == 3'(FS_MCRFS) ? ex.bi[4:2] : ex.bo[4:2]), .imm(ex.imm[15:12]), .bitn(ex.rd), .fpscr_out(c_fs_new), .cr1(c_fs_cr1), .crf(c_fs_crf));
  ppc_fpu_ldst #(.PIPE(1'b0)) u_cstfs (.clk, .lfs_word(32'd0), .lfs_dbl(), .stfs_dbl(fa_q), .stfs_en(1'b1), .stfs_word(c_stfs));
  wire [31:0] c_sd = ex.fsg ? c_stfs : (ex.fdw && !ex.p4) ? fa_q[63:32] : fa_q[31:0];
  always_ff @(posedge clk) if (!rst) begin
    if (h_v && h.fp) begin
      if (fw_a != (o_live && o_tag == ha_n) || fw_b != (o_live && o_tag == hb_n) || fw_c != (o_live && o_tag == hc_n))
        $fatal(1, "cf_fpx c1: a forward select made ahead differs");
      if (cw_a != (w_v && w_wf && w_rd == ha_n) || cw_b != (w_v && w_wf && w_rd == hb_n) || cw_c != (w_v && w_wf && w_rd == hc_n) ||
          by_a != b_ba || by_b != b_bb || by_c != b_bc)
        $fatal(1, "cf_fpx c1: a W select made ahead differs");
      if (pd_a != pr_b1(ha_n) || pd_b != pr_b1(hb_n) || pd_c != pr_b1(hc_n) || pd_w != b_pw)
        $fatal(1, "cf_fpx c1: a pending test made ahead differs (%b%b%b%b / %b%b%b%b)", pd_a, pd_b, pd_c, pd_w, pr_b1(ha_n), pr_b1(hb_n), pr_b1(hc_n), b_pw);
    end
    if (iss && h.fp && ((rdm[2] && (rr_a != b_ra || rr_sa != b_sa)) || (rdm[1] && (rr_b != b_rb || rr_sb != b_sb)) || (rdm[0] && (rr_c != b_rc || rr_sc != b_sc))))
      $fatal(1, "cf_fpx c1: an operand in RR differs from the file's read in RR (FPRs %0d %0d %0d)", ha_n, hb_n, hc_n);
    if (ex_go && ex_v && ex.fp && !ex.ld && !ex.st && ex.fk[5]) begin
      if (!ex.fk[4] && {ms_res, ms_fl, ms_crc} != {c_ms_res, c_ms_fl, c_ms_crc})
        $fatal(1, "cf_fpx c1: the small unit's value made in RR differs from EX's");
      if (ex.fk[4] && {r_fs_new, r_fs_cr1, r_fs_crf} != {fs_new_q, fs_cr1_q, fs_crf_q}) $fatal(1, "cf_fpx c11: an FPSCR instruction made in RR (c10's form) differs from EX's");
    end
    if (ex_v && ex.fp && ex.st && !ex.frc && sd_x != c_sd) $fatal(1, "cf_fpx c5: the store word made in two parts differs from EX's in one");
    // (c7) the decode's hazard bits against cf_fpx's own functions of the uop
    if (h_v && h.fp && (h.fzd[9:7] != k_rd(h) || h.fzd[6] != k_fpr(h) || h.fzd[5] != k_fsy(h) || h.fzd[3] != k_unit(h) ||
        h_cvt != k_cvt(h, fpscr_q[5]) || h.fzd[4] != (h.fp && !h.ld && !h.st && h.fk[5:4] == 2'd2 && (h.fk[2:0] == 3'(MSC_FCMPU) || h.fk[2:0] == 3'(MSC_FCMPO)))))
      $fatal(1, "cf_fpx c7: the decode's hazard bits differ from k_* of the head");
    // (c6) the route from the decode's bits against fast_n of the op
    if (h_v && h.fp && !h.ld && !h.st && h.fk[5:4] == 2'd0 && rr_sgl != fast_n(fma_op_t'(h.fk[3:0]), h.fsg, rr_sa, rr_sb, rr_sc))
      $fatal(1, "cf_fpx c6: the route from the decode's bits differs from fast_n");
    // (c5) the forward's value select made ahead with the next result's write enable
    if (h_v && h.fp && (fwo_a != (fw_a && o_fl.wr) || fwo_b != (fw_b && o_fl.wr) || fwo_c != (fw_c && o_fl.wr)))
      $fatal(1, "cf_fpx c5: a forward's value select made ahead differs from fw and the output's write enable");
    if (w_v && w_wf && w_sv != fpu_sgl_val(w_val)) $fatal(1, "cf_fpx c1: W's single bit by parts differs (%016X %b, lh %b%b)", w_val, w_sv, lh_z, lh_r);
  end
  // synthesis translate_on
  // WB's Rc = 1 arithmetic op: its result stands at E's head; CR1 is FPSCR[0:3] with its flags
  // (c6) a register: the same test made on the next cycle's state, from the state block's next values written out here
  // (u_v, u_k, c_p as the block below loads them; e_p, o_p, w_v as e_in, o_n, wb_cw). fpw_rdy went into WB's state machine
  // and the hold in the cycle (rc4: u_k / c_p -> c_t -> fpw_rdy -> dv_end -> run_n -> wb_res, 10-11 levels, -3.4 ns)
  logic [QN-1:0] uv_n, uk_n;
  logic [QB:0]   cp_n;
  always_comb begin
    uv_n = u_v; uk_n = u_k; cp_n = c_p;
    if (o_dir || e_adv) uv_n[e_i] = 1'b0;
    // (c7) RR's sends (rr_go: the issue) left out: fpw_rdy is read only while an Rc = 1 arithmetic op waits in WB, and
    // nothing issues from its issue to its retirement (rca_on); its own send from EX (cv_go, dv_go) is kept (rc6_s1: m2_v
    // -> m2_ud -> the issue -> uk_n -> fpw_q, -3.06)
`ifndef UKC_BREAK
    if (!u_full) uk_n[a_i] = 1'b0;
`endif
    // (c12) EX's sends (cv_go, dv_go) and a redirect's kill of EX's sent op left out as well: fpw_rdy is read only with the
    // Rc = 1 op in WB, and in the cycle before that EX holds no FP op (nothing issues behind the op, and it is itself in
    // M2 or WB); the check is now made at the read (rc11_s1: ex_v -> ex_upend -> the send -> uv_n -> ct_n -> fpw_q, -2.86)
    if (a_p != c_p && u_k[c_i] && !wb_cu) cp_n = c_p + 1'b1;
    if (wb_cu) cp_n = c_p + (c_t == c_i ? 2'd1 : 2'd2);
    if (kill_all) begin
`ifndef FKA_BREAK
      for (int k = 0; k < QN; k++) if (u_v[k] && !u_c[k]) uk_n[k] = 1'b1;
`endif
`ifndef FKL_BREAK
      cp_n = a_p;
`endif
    end
  end
  wire [QB-1:0]  cn_i = cp_n[QB-1:0];
  wire [QB-1:0]  ct_n = (uv_n[cn_i] && uk_n[cn_i]) ? cn_i + 1'b1 : cn_i;
  logic          fpw_q;
  always_ff @(posedge clk)
`ifdef FPW_BREAK
    fpw_q <= !rst && !wb_cw;      // (planted: the result's arrival not waited for)
`else
    fpw_q <= !rst && e_in != o_n && e_in == ct_n && !uk_n[e_in] && !wb_cw;
`endif
  assign fpw_rdy = fpw_q;
  // synthesis translate_off
`ifndef FPW_BREAK
  logic rca_d;
  always_ff @(posedge clk) rca_d <= rca_on;
  always_ff @(posedge clk) if (!rst && rca_on && wb_v && k_rca(wb) && fpw_q != (e_ne && e_i == c_t && !u_k[e_i] && !w_v))
    $fatal(1, "cf_fpx c6: fpw_rdy made ahead differs (%b)", fpw_q);
`endif
  always_ff @(posedge clk) if (!rst && rca_on && m2_v && k_rca(m2) && ex_v && ex.fp) $fatal(1, "cf_fpx c12: an FP op in EX behind the Rc = 1 op in M2");
  // synthesis translate_on
  assign fpw_cr1 = fs_flg_cr1;
  assign fw_en = p_we; assign fw_idx = p_rd; assign fw_val = p_val; assign fpscr_o = fpscr_q;
  assign fp_idle = f_none;
endmodule
