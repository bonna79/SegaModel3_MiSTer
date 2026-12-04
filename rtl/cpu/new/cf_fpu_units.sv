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
// The rebuilt CPU's FP arithmetic units (cpu-func): the job and ports of today's ppc_fpu_fast (rtl/cpu), with the
// units the closure track built for 140 MHz:
//  - the double unit (cf_fpu_fma, MC = 1, PRE = 1): its front and back end as multi-clock paths of two and three
//    clocks. Its operands sit in registers here, loaded on a double op alone, with each operand's exponent tests
//    and leading-zero counts (cf_fpu_pre) and the op's decode made in the issue cycle and loaded beside them, as
//    the closure track's fitted harness has them (cpu-rebuild/proto/dfpre/dfmc_top.sv). The registers stand still
//    for the three cycles between double ops (rule 7), so the unit's first path really has two clocks;
//  - the single-precision unit cf_fpu_sfn5 with Q0 = 0 (seven stages, the output register the last), in place of
//    ppc_fpu_sfma; no early forward;
//  - frsqrte's estimate pipe (ppc_fpu_rsqe) matched to the single unit's latency;
//  - the divider (ppc_fpu_div, fdiv / fdivs / fres) and the conversion port (cf_fpu_cvt, today's ppc_fpu_cvt) as
//    today.
// All results leave through the double unit's output register (one port), in issue order.
//
// Same results as ppc_fpu_fast bit for bit, values and flags (the unit bench against the reference model and
// MPFR, and a miter against ppc_fpu_fast in the form ppc_core builds it: sm3-builds/cpu-func/fpu/NOTES.md).
//
// Latencies, from the cycle an op is on the f_* port (f_valid) to the cycle its result is on out_*:
//   LD  = fma_latency(P1A ... P7) + 1 = 13   the double unit: its operand register here, then cf_fpu_fma's 12
//   LS  = 7                                  the single unit and frsqrte's estimate pipe
//   CV  = 4                                  the conversion port (frsp, fctiw, fctiwz)
//   FDD = 2 + P5A + P5 + P6A + P6 + P7 = 7   a divide, from its hand-over (d_inj_req's last cycle) to its result
//   FDP = 2 + P1A + P2 + P3 + P4A = 6        a double op's issue to S4b: it is in R4 at the end of cycle t + FDP
//                                            (only for rule 4's optional test)
// (today's ppc_fpu_fast: L = 12, LS = 6, CV = 4, FDD = 7, FDP = 5.)
//
// Issue rules for the core (one op a cycle on the f_* port):
//  1. Route: f_fast = fpu_fast_route(f_op, f_single, f_a, f_b, f_c) (ppc_fpu_pkg), as today; it may be formed a
//     cycle early from the operands as they are captured, as long as it is for these operand values. frsqrte
//     (FMA_RSQRTE) is always fast; f_fast = 0 for an eligible single op is allowed (it then takes the double unit,
//     slower, same result). f_cvt (CV != 0): frsp, fctiw, fctiwz, never with f_fast; frsp with FPSCR[UE] = 1 stays
//     on the double unit (the port does not normalise a double denormal).
//  2. Write port: an op issued in cycle t writes the result port in cycle t + LD (double), t + LS (f_fast) or
//     t + CV (f_cvt); a divide FDD cycles after its hand-over. In the core's terms (fr_at[k]: the port writes k
//     cycles from now, LD bits wide): a double op marks fr_at[LD - 1] in the next cycle's vector, a fast op
//     fr_at[LS - 1], a conversion fr_at[CV - 1], a divide fr_at[FDD - 2] from the cycle after its hand-over.
//  3. A fast op issues only when no result is due LS or more cycles ahead (no fr_at[k] set for k >= LS) and no
//     divide is between its start and its hand-over: f_fast_ok, the same test from this unit's own registers.
//     A conversion likewise for CV (f_cvt_ok). A double op only on f_dbl_ok: no other double op in the two cycles
//     before it (DS = 3, fixed: the multi-clock paths rest on it). A double op needs no port test: LD is the
//     longest latency, so it finishes after everything issued before it.
//  4. In-order results, so the FPSCR is updated in program order: rule 3 keeps a fast op or a conversion behind
//     everything issued before it; anything issued after a double op finishes after it (its mark stands at
//     LD - 1, above LS and CV). The divider: no f_* op in the cycle before d_start (the divide's EX cycle in the
//     core), in the d_start cycle, or from then until its hand-over (d_inj_req's last cycle) -- the first f_* op
//     may go in the cycle after the cycle d_inj_req falls, as ppc_core has it (fblk_q). That alone keeps a divide
//     behind every older double op: the hand-over (decided at the earliest in the cycle after d_start) waits inside
//     cf_fpu_fma while an op is anywhere from R1 to R4 (MC's mc_busy), and an op issued two or more cycles before
//     d_start is in R1 by then or past R4. So, unlike today's unit, no "older double op past S4b" test is needed
//     before a divide starts (ppc_core's fpre_q / FPRE). Keeping it is harmless: with this unit it is
//     fr_at[LD - 1 : LD - FDP + 1] with FDP = 6. A divide takes at least 9 cycles from start to result, more than
//     LS and CV. (Bench: the miter with the test off, NOTES.md.)
//  5. frsqrte runs on the estimate pipe, not on the divider (ppc_fpu_div RSQRT = 0); its significand fits a
//     single, so its consumers stay on the fast port when its exponent is in single range.
//  6. Forwarding as before: a result's write enable is always 1 while FPSCR[VE] = FPSCR[ZE] = 0. No early forward:
//     a single result's consumer takes it from out_res (the output register) or the core's own bypass.
//  7. Operands: f_a, f_b, f_c (the single unit, the estimate pipe, the conversion port, the route) and f_ad, f_bd,
//     f_cd (the double unit; the same values whenever an op goes to it) are read in the issue cycle only. The
//     double unit's are registered here; in front of that register sit each operand's exponent tests and a 53-bit
//     leading-zero count (cf_fpu_pre), so f_ad ... f_cd should come from registers in the core (each source its
//     own register, as dfmc_top's sa / sb / sc). f_op, f_single, f_ctl and f_tag likewise.
//  8. A divide's hand-over waits (inside cf_fpu_fma) while a double op is in the unit's front; under rule 4 the
//     front drains in at most five cycles. Without rule 4's block (double ops kept coming every third cycle) it can
//     wait without end: the unit bench, which issues double ops during a divide, saw one wait 41,000 cycles.

module cf_fpu_units
  import ppc_fpu_pkg::*;
#(
  parameter int TAGW   = 6,
  parameter bit P1A    = 1'b1,
  parameter bit P2     = 1'b1,
  parameter bit P3     = 1'b1,        // MC needs P3 = 1
  parameter bit P4A    = 1'b1,
  parameter bit P5A    = 1'b1,
  parameter bit P5     = 1'b1,
  parameter bit P6A    = 1'b1,        // MC needs P6A = 1
  parameter bit P6     = 1'b1,
  parameter bit P7     = 1'b1,
  // CV: frsp / fctiw / fctiwz on a port of their own (cf_fpu_cvt, latency 4) where f_cvt says; 0: they take the
  // double unit
  parameter int CV     = 4,
  parameter bit CVP    = 1'b0,
  // (c1) C1 = 1: the conversion port's op and tag on ports of their own (f_opc, f_tagc: EX's uop in the core, while
  // f_op / f_tag carry the head's for the units sent from RR); the double unit's operand register loaded whenever the
  // multi-clock rule lets it (not in the two cycles after a double op), not on dbl_i, so the route and the issue are on
  // its valid alone; fctiw / fctiwz never come to the double unit (A4: their decode bits are constants there).
  // C1 = 0 is b1's unit exactly.
  parameter bit C1     = 1'b0
) (
  input  logic            clk,
  input  logic            rst,

  input  logic            f_valid,
  input  fma_op_t         f_op,
  input  logic            f_single,
  input  logic            f_fast,     // fpu_fast_route() of this op
  input  logic [7:0]      f_ctl,
  input  logic [63:0]     f_a,
  input  logic [63:0]     f_b,
  input  logic [63:0]     f_c,
  // the double unit's operands: the same values as f_a, f_b, f_c whenever an op goes to it (f_fast = f_cvt = 0);
  // a core may give the other units their operands through a later select than these
  input  logic [63:0]     f_ad,
  input  logic [63:0]     f_bd,
  input  logic [63:0]     f_cd,
  // (b1) CVP = 1: the conversion port's operand on a port of its own (EX's operand register in the core, where the
  // other units' operands come from RR's choice); CVP = 0: it is f_b
  input  logic [63:0]     f_bc,
  input  logic [TAGW-1:0] f_tag,
  input  fma_op_t         f_opc,      // (c1, C1) the conversion port's op and tag
  input  logic [TAGW-1:0] f_tagc,
  output logic            f_due1,     // (c1) a result is on out_* next cycle (the schedule's own bit)
  output logic [4:1]      f_due,      // (c1) a result is on out_* k cycles from now (the store slot)
  output logic            f_fast_ok,  // a fast op may issue this cycle (rule 3)
  input  logic            f_cvt,      // CV: this op (frsp, fctiw, fctiwz) goes to the conversion port
  output logic            f_cvt_ok,   // CV: a conversion may issue this cycle (rule 3)
  output logic            f_cvt_ok1,  // (b1) ... next cycle, if nothing but a conversion goes this cycle
  output logic            f_dbl_ok,   // an op may go to the double unit this cycle (rule 3)

  input  logic            d_start,
  input  div_op_t         d_op,       // DIV_DIV or DIV_RES
  input  logic            d_single,
  input  logic [7:0]      d_ctl,
  input  logic [63:0]     d_a,
  input  logic [63:0]     d_b,
  input  logic [TAGW-1:0] d_tag,
  output logic            d_busy,
  output logic            d_inj_req,

  output logic            out_valid,
  output logic [TAGW-1:0] out_tag,
  output logic            out_div,
  output logic [63:0]     out_res,
  output fpu_flags_t      out_flags,
  output logic            out_sv,     // (c1) out_res is a single value (fpu_sgl_val)
  output logic            f_wr1       // (c5) the write enable of the result on out_* next cycle (with f_due1)
);

  localparam int L   = fma_latency(P1A, P2, P3, P4A, P5A, P5, P6A, P6, P7);   // cf_fpu_fma, in_valid to result
  localparam int LD  = L + 1;                                               // f_valid to result (the operand register)
  localparam int LS  = 7;                                                   // cf_fpu_sfn5 with Q0 = 0
  localparam int FDD = 2 + int'(P5A) + int'(P5) + int'(P6A) + int'(P6) + int'(P7);  // hand-over cycle to result
  // the estimate pipe matched to LS: 3 + QA + QC + DLY
  localparam bit RQA  = (LS >= 4);
  localparam bit RQC  = (LS >= 5);
`ifdef CF_RSQ_BREAK
  localparam int RDLY = (LS > 6) ? LS - 6 : 0;      // (planted: one register short)
`else
  localparam int RDLY = (LS > 5) ? LS - 5 : 0;
`endif

  // ppc_fpu_fma's op decode, made in the issue cycle for PRE: {has_a, has_b, has_c, subb, negr, cvt, cvtz, rsp}
  // (the closure track has it in its ppc_fpu_pkg as fma_dec; today's package has not)
  function automatic logic [7:0] dec_of(input fma_op_t op);
    logic has_a, has_b, has_c, subb, negr, cvt, cvtz, rsp;
    has_a = 1'b1; has_b = 1'b1; has_c = 1'b1; subb = 1'b0; negr = 1'b0; cvt = 1'b0; cvtz = 1'b0; rsp = 1'b0;
    case (op)
      FMA_ADD:   has_c = 1'b0;
      FMA_SUB:   begin has_c = 1'b0; subb = 1'b1; end
      FMA_MUL:   has_b = 1'b0;
      FMA_MADD:  ;
      FMA_MSUB:  subb = 1'b1;
      FMA_NMADD: negr = 1'b1;
      FMA_NMSUB: begin negr = 1'b1; subb = 1'b1; end
      FMA_RSP:   begin has_a = 1'b0; has_c = 1'b0; rsp = 1'b1; end
      FMA_CTIW:  begin has_a = 1'b0; has_c = 1'b0; cvt = 1'b1; end
      FMA_CTIWZ: begin has_a = 1'b0; has_c = 1'b0; cvt = 1'b1; cvtz = 1'b1; end
      default:   ;
    endcase
    dec_of = {has_a, has_b, has_c, subb, negr, cvt, cvtz, rsp};
  endfunction

  logic            inj_valid, inj_next, inj_ready, inj_special, inj_sign, inj_sticky, inj_single;
  logic            inj_xx_en, inj_invalid, inj_zdiv;
  logic [51:0]     inj_payload;
  logic [55:0]     inj_q;
  logic [13:0]     inj_e, inj_e0c;
  logic [7:0]      inj_sden;
  logic            inj_cap;
  logic [7:0]      inj_ctl;
  fpu_exc_t        inj_exc;
  logic [TAGW-1:0] inj_tag;

  ppc_fpu_div #(.TAGW(TAGW), .RSQRT(1'b0)) u_div (
    .clk (clk), .rst (rst),
    .start (d_start), .op (d_op), .single (d_single), .ctl (d_ctl), .a (d_a), .b (d_b), .tag (d_tag),
    .busy (d_busy),
    .inj_valid (inj_valid), .inj_next (inj_next), .inj_ready (inj_ready), .inj_special (inj_special),
    .inj_payload (inj_payload), .inj_sign (inj_sign), .inj_q (inj_q), .inj_sticky (inj_sticky),
    .inj_e (inj_e), .inj_e0c (inj_e0c), .inj_sden (inj_sden), .inj_cap (inj_cap), .inj_single (inj_single), .inj_ctl (inj_ctl), .inj_xx_en (inj_xx_en),
    .inj_exc (inj_exc), .inj_invalid (inj_invalid), .inj_zdiv (inj_zdiv), .inj_tag (inj_tag)
  );
  assign d_inj_req = inj_valid;

  // ------------------------------------------------------- the fast port
  wire is_rsq = (f_op == FMA_RSQRTE);
  logic            sf_v, rq_v;
  logic [TAGW-1:0] sf_tag, rq_tag;
  logic [63:0]     sf_res, rq_res;
  fpu_flags_t      sf_flags, rq_flags;

  cf_fpu_sfn5 #(.TAGW(TAGW), .Q0(1'b0)) u_sfn (
    .clk (clk), .rst (rst),
    .in_valid (f_valid & f_fast & ~is_rsq), .in_op (f_op), .in_ctl (f_ctl),
    .in_a (f_a), .in_b (f_b), .in_c (f_c), .in_tag (f_tag),
    .o_valid (sf_v), .o_tag (sf_tag), .o_res (sf_res), .o_flags (sf_flags)
  );


  // the conversion port (CV): its results join the fast port's at the double unit's output register
  logic            cv_v;
  logic [TAGW-1:0] cv_tag;
  logic [63:0]     cv_res;
  fpu_flags_t      cv_flags;
  generate if (CV != 0) begin : g_cvt
    cf_fpu_cvt #(.TAGW(TAGW)) u_cvt (.o_sv (cv_sv),
      .clk (clk), .rst (rst),
      .in_valid (f_valid & f_cvt), .in_op (C1 ? f_opc : f_op), .in_ctl (f_ctl), .in_b (CVP ? f_bc : f_b), .in_tag (C1 ? f_tagc : f_tag),
      .o_valid (cv_v), .o_tag (cv_tag), .o_res (cv_res), .o_flags (cv_flags)
    );
  end else begin : g_nocvt
    assign cv_v = 1'b0; assign cv_tag = '0; assign cv_res = '0; assign cv_flags = '0; assign cv_sv = 1'b0;
  end endgenerate

  // the three never finish in one cycle (the single unit and the estimate pipe have one latency, one issue a cycle;
  // rule 3 keeps the conversion port off their cycles)
  wire             x_valid = sf_v | rq_v | cv_v;
  wire [TAGW-1:0]  x_tag   = sf_v ? sf_tag : cv_v ? cv_tag : rq_tag;
  wire [63:0]      x_res   = sf_v ? sf_res : cv_v ? cv_res : rq_res;
  fpu_flags_t      x_flags;
  assign x_flags = sf_v ? sf_flags : cv_v ? cv_flags : rq_flags;
  // (c1) the result's single bit beside it: the single unit's always 1 (a single op's result; checked at the output);
  // the conversion port's from its own C3 registers (frsp: 1; fctiw: {hi, lo} is a single value only for 0 or for the
  // negative saturation 0xFFFFFFFF_80000000); the estimate pipe's from its result register
  logic            cv_sv;
  wire             x_sv = sf_v ? 1'b1 : cv_v ? cv_sv : fpu_sgl_val(rq_res);

  // ------------------------------------------------- the double unit's operands
  // Loaded on a double op alone (dfmc_top's r* registers): with rule 3's spacing they stand for the cycle after
  // the op reaches the unit and the one after that, which is what MC's two-clock first path needs. Each operand's
  // exponent tests and counts, frB's normalise bit and the op's decode are made from the port in the issue cycle
  // and loaded beside them (PRE).
  wire             dbl_i = f_valid & ~f_fast & ~f_cvt;
  fma_op_t         f_cop;                          // (c1) the conversion port's op
  assign f_cop = C1 ? f_opc : f_op;
  logic            dbl_q, dbl_b;
  logic            dr_v;
  logic [3:0]      dr_op;                           // (a plain vector, as dfmc_top's r_op: no enum register to re-encode)
  logic            dr_single;
  logic [7:0]      dr_ctl;
  logic [63:0]     dr_a, dr_b, dr_c;
  logic [TAGW-1:0] dr_tag;
  logic [10:0]     dr_ka, dr_kb, dr_kc;
  logic [7:0]      dr_dec;
  logic            dr_bn;

  logic [10:0]     pk_a, pk_b, pk_c;
`ifdef CF_KEEPCTIW
  wire  [7:0]      pk_dec = dec_of(f_op);      // (measurement: fctiw / fctiwz kept in the double unit, for its area)
`else
  wire  [7:0]      pk_dec = dec_of(f_op) & ((C1 && CV != 0) ? 8'b1111_1001 : 8'hFF);
`endif
  // frB normalised (cf_fpu_fma's bnrm: b_e0 & (single_e | UE) & ~cvt)
  wire             pk_bn  = pk_b[10] & (((f_single & ~pk_dec[2]) | pk_dec[0]) | f_ctl[5]) & ~pk_dec[2];
  cf_fpu_pre #(.LZ(1'b0)) u_pka (.clk (clk), .x (f_ad), .k (pk_a));
  cf_fpu_pre #(.LZ(1'b1)) u_pkb (.clk (clk), .x (f_bd), .k (pk_b));
  cf_fpu_pre #(.LZ(1'b0)) u_pkc (.clk (clk), .x (f_cd), .k (pk_c));

  always_ff @(posedge clk) begin
    dr_v <= !rst && dbl_i;
`ifdef CF_DOP_BREAK
    if (1'b1) begin                                 // (planted: loaded every cycle)
`else
    if (C1 ? !dbl_b : dbl_i) begin                  // (c1) C1: whenever the rule lets it; only dr_v says an op is there
`endif
      dr_op  <= f_op;   dr_single <= f_single;  dr_ctl <= f_ctl;  dr_tag <= f_tag;
      dr_a   <= f_ad;   dr_b <= f_bd;  dr_c <= f_cd;
      dr_ka  <= pk_a;   dr_kb <= pk_b; dr_kc <= pk_c;
      dr_dec <= pk_dec; dr_bn <= pk_bn;
    end
  end

  // (c6) with C1 the estimate pipe starts a cycle later from the double unit's operand registers (dr_b, dr_ctl, dr_tag:
  // loaded from the same port in the issue cycle whenever no double op is in its two cycles, which a fast op's issue
  // implies) and has one delay register less at its end: the same latency, and RR's choice no longer runs into its first
  // stage (rc5: by_b / fwo_b -> rr_b -> ra_q, 9-11 levels, -3.77 ns, the lead on seed 2)
  logic rq_iv;
  always_ff @(posedge clk) rq_iv <= !rst && f_valid && f_fast && is_rsq;
  generate if (C1 && RDLY >= 1) begin : g_rqd
    ppc_fpu_rsqe #(.TAGW(TAGW), .QA(RQA), .QC(RQC), .DLY(RDLY - 1)) u_rsqe (
      .clk (clk), .rst (rst),
`ifdef RQD_BREAK
      .in_valid (rq_iv), .in_ctl (dr_ctl), .in_b (dr_a), .in_tag (dr_tag),      // (planted: frA's register taken)
`else
      .in_valid (rq_iv), .in_ctl (dr_ctl), .in_b (dr_b), .in_tag (dr_tag),
`endif
      .o_valid (rq_v), .o_tag (rq_tag), .o_res (rq_res), .o_flags (rq_flags)
    );
    // synthesis translate_off
    always_ff @(posedge clk) if (!rst && f_valid && f_fast && is_rsq && dbl_b) $fatal(1, "cf_fpu_units c6: frsqrte issued with the double unit's operand registers held");
    // synthesis translate_on
  end else begin : g_rq
    ppc_fpu_rsqe #(.TAGW(TAGW), .QA(RQA), .QC(RQC), .DLY(RDLY)) u_rsqe (
      .clk (clk), .rst (rst),
      .in_valid (f_valid & f_fast & is_rsq), .in_ctl (f_ctl), .in_b (f_b), .in_tag (f_tag),
      .o_valid (rq_v), .o_tag (rq_tag), .o_res (rq_res), .o_flags (rq_flags)
    );
  end endgenerate

  // synthesis translate_off
  // (simulation) the counts of the zero the registers start from: cf_fpu_fma checks its exponent sums against the
  // raw exponents in every cycle, not only on a valid op
  initial begin
    dr_a = '0;  dr_b = '0;  dr_c = '0;
    dr_ka = 11'h5C0;  dr_kb = 11'h5C0;  dr_kc = 11'h5C0;
  end
  // synthesis translate_on

  cf_fpu_fma #(.TAGW(TAGW), .P1A(P1A), .P2(P2), .P3(P3), .P4A(P4A), .P5A(P5A), .P5(P5), .P6A(P6A), .P6(P6), .P7(P7),
               .SH4(1'b0), .IT(1'b0), .MC(1'b1), .PRE(1'b1)) u_fma (
    .clk (clk), .rst (rst),
    .in_valid (dr_v), .in_op (fma_op_t'(dr_op)), .in_single (dr_single), .in_ctl (dr_ctl),
    .in_a (dr_a), .in_b (dr_b), .in_c (dr_c), .in_tag (dr_tag),
    .in_ka (dr_ka), .in_kb (dr_kb), .in_kc (dr_kc), .in_dec (dr_dec), .in_bn (dr_bn),
    .inj_valid (inj_valid), .inj_next (inj_next), .inj_ready (inj_ready), .inj_special (inj_special),
    .inj_payload (inj_payload), .inj_sign (inj_sign), .inj_q (inj_q), .inj_sticky (inj_sticky),
    .inj_e (inj_e), .inj_e0c (inj_e0c), .inj_sden (inj_sden), .inj_cap (inj_cap), .inj_single (inj_single), .inj_ctl (inj_ctl), .inj_xx_en (inj_xx_en),
    .inj_exc (inj_exc), .inj_invalid (inj_invalid), .inj_zdiv (inj_zdiv), .inj_tag (inj_tag),
    .x_valid (x_valid), .x_tag (x_tag), .x_res (x_res), .x_flags (x_flags), .x_sv (x_sv),
    .out_valid (out_valid), .out_tag (out_tag), .out_div (out_div), .out_res (out_res),
    .out_flags (out_flags), .out_sv (out_sv), .out_wr_nx (f_wr1)
  );

  // ------------------------------------------------- write-port schedule
  // due[k]: the port carries a result k cycles from now (k = 0 is out_valid in this cycle, not tracked)
  localparam int DLM = LD - 1;                      // a double op's mark
`ifdef CF_LAT_BREAK
  localparam int DLX = L - 1;                       // (planted: the operand register's cycle left out)
`else
  localparam int DLX = DLM;
`endif
  logic [LD-1:0] due;
  always_ff @(posedge clk)
    if (rst) due <= '0;
    else     due <= (due >> 1) |
                    ({LD{dbl_i}}             & (LD'(1) << DLX)) |
                    ({LD{f_valid &  f_fast}} & (LD'(1) << (LS - 1))) |
                    ({LD{f_valid &  f_cvt}}  & (LD'(1) << ((CV != 0 ? CV : LS) - 1))) |
                    ({LD{inj_ready}}         & (LD'(1) << (FDD - 1)));
`ifdef CF_ORD_BREAK
  assign f_fast_ok = ((due >> (LS + 1)) == '0) && !d_busy;   // (planted: a result due LS cycles ahead let through)
`else
  assign f_fast_ok = ((due >> LS) == '0) && !d_busy;
`endif
  assign f_cvt_ok  = CV != 0 && ((due >> (CV != 0 ? CV : LS)) == '0) && !d_busy;
  assign f_cvt_ok1 = CV != 0 && ((due >> ((CV != 0 ? CV : LS) + 1)) == '0) && !d_busy;
  // DS = 3: no double op in the two cycles after another; dbl_b: one may not go this cycle (declared above)
  always_ff @(posedge clk) begin
    dbl_q <= !rst && dbl_i;
    dbl_b <= !rst && (dbl_i || dbl_q);
  end
  assign f_dbl_ok = !dbl_b;
  assign f_due1   = due[1];
  assign f_due    = due[4:1];

  // synthesis translate_off
  always_ff @(posedge clk) if (!rst && dbl_b && dbl_i) $fatal(1, "cf_fpu_units: a double op less than three cycles after another");
  initial if (LS >= LD || CV >= LS) $error("cf_fpu_units: LS = %0d, LD = %0d, CV = %0d", LS, LD, CV);
  initial if (!P3 || !P6A) $error("cf_fpu_units: the double unit's MC needs P3 = P6A = 1");
  initial if (CV != 0 && CV != 4) $error("cf_fpu_units: CV = %0d is not supported", CV);
  always_ff @(posedge clk)
    if (!rst && f_valid && f_cvt && (f_fast || CV == 0 || !(f_cop == FMA_RSP || f_cop == FMA_CTIW || f_cop == FMA_CTIWZ)))
      $fatal(1, "cf_fpu_units: f_cvt with op %0d (fast %b, CV %0d)", f_cop, f_fast, CV);
  always_ff @(posedge clk) begin
    if (!rst && out_valid && out_sv != fpu_sgl_val(out_res)) $fatal(1, "cf_fpu_units: the result's single bit differs from its value");
    if (!rst && C1 && dbl_i && CV != 0 && (f_op == FMA_CTIW || f_op == FMA_CTIWZ))
      $fatal(1, "cf_fpu_units: fctiw / fctiwz sent to the double unit with the conversion port built");
  end
  always_ff @(posedge clk)
    if (!rst && dbl_i && {f_ad, f_bd, f_cd} != {f_a, f_b, f_c})
      $fatal(1, "cf_fpu_units: the double unit's operands differ from the port's");
`ifndef CF_NOCHK
  // the port's own order: every result arrives in the cycle the schedule has it due (CF_NOCHK leaves this out for
  // the planted-fault runs, so that the benches' own checks are what catch them)
  always_ff @(posedge clk)
    if (!rst && out_valid != due[0]) $fatal(1, "cf_fpu_units: a result off its schedule (valid %b, due %b)", out_valid, due[0]);
`endif
  // synthesis translate_on

endmodule

// ===========================================================================
// cf_fpu_cvt: today's ppc_fpu_cvt (rtl/cpu/ppc_fpu_fast.sv), copied with its name changed so that the rebuilt CPU
// does not need ppc_fpu_fast's file; nothing else differs.
// frsp, fctiw and fctiwz on a port of their own (cpu140 kit item 1a, review140's plan; the 603e runs
// them 1-1-1, table 6-5, where the double unit takes twelve). Fully pipelined, one op a cycle, latency 4 to the
// result port: three registers (C1 ... C3) and S4 combinational into the double unit's output register, as the
// single unit's S6 is. Results are the double unit's bit for bit (PEM D.4.1-D.4.2, as ppc_fpu_ref.h has them).
//   S1  classes; fctiw's right shift (1075 - e, clamped to 63) and range; frsp's rounding place P in the significand
//       (29, or 926 - e for a tiny value, clamped to 54), tininess, the overflow candidates
//   S2  fctiw: the integer, guard and sticky; frsp: the kept bits, guard, sticky, LSB, the increment's place; both:
//       the rounding decision
//   S3  the increment: frsp's 54-bit add (its carry is the exponent's step), fctiw's 33-bit add and range check
//   S4  frsp: overflow (OE = 1 scales by 2^-192, else Table 3-15's defaults), a tiny result's flush (NI), the
//       result, FPRF; fctiw: the sign, saturation, frD's undefined high word as the double unit gives it
// frsp never shifts: a tiny result stays a normalised double with its low bits cleared at P (PEM D.4.1), so no
// leading-zero count is needed. The one case that would need one, frsp of a double denormal with FPSCR[UE] = 1, is
// never routed here (ppc_core: frsp goes to the double unit while UE = 1); in_ctl's UE is not read.
module cf_fpu_cvt
  import ppc_fpu_pkg::*;
#(
  parameter int TAGW = 6
) (
  input  logic            clk,
  input  logic            rst,
  input  logic            in_valid,
  input  fma_op_t         in_op,      // FMA_RSP, FMA_CTIW, FMA_CTIWZ
  input  logic [7:0]      in_ctl,     // FPSCR[24:31]: VE OE UE ZE XE NI RN
  input  logic [63:0]     in_b,
  input  logic [TAGW-1:0] in_tag,
  output logic            o_valid,
  output logic [TAGW-1:0] o_tag,
  output logic [63:0]     o_res,
  output fpu_flags_t      o_flags,
  output logic            o_sv        // (c1) o_res is a single value
);
  // ------------------------------------------------------------------ S1
  wire        s1  = in_b[63];
  wire [10:0] e1v = in_b[62:52];
  wire [51:0] f1v = in_b[51:0];
  wire        e0  = e1v == 11'd0;
  wire        eo  = e1v == 11'h7FF;
  wire        fz  = f1v == 52'd0;
  wire        rsp = in_op == FMA_RSP;
  // fctiw: x = m * 2^(e - 1075); the integer is m >> (1075 - e). e < 1012 (or a denormal): shift 63, everything sticky
  wire [11:0] rsw = 12'd1075 - {1'b0, e1v};
  wire [5:0]  rs1 = (e1v < 11'd1012) ? 6'd63 : rsw[5:0];
  wire        big1 = e1v >= 11'd1055;                  // |x| >= 2^32 (finite): out of range whatever the rounding
  // frsp: E = e - 1023 < -126 is tiny; its LSB moves up from bit 29 by -126 - E: P = 926 - e
  wire        tny1 = e1v < 11'd897;                    // (a denormal too)
  wire [11:0] plw  = 12'd926 - {1'b0, e1v};
  wire [5:0]  p1   = !tny1 ? 6'd29 : (e1v <= 11'd872) ? 6'd54 : plw[5:0];
  typedef struct packed {
    logic            v, rsp, cvz, s, nan, snan, inf, zero, tny, big, ve, oe, ni;
    logic [1:0]      rn;
    logic [10:0]     e;
    logic [52:0]     m;
    logic [5:0]      rs, p;
    logic [TAGW-1:0] tag;
  } c1_t;
  c1_t c1;
  always_ff @(posedge clk) begin
    c1.v    <= !rst && in_valid;
    c1.rsp  <= rsp;
    c1.cvz  <= in_op == FMA_CTIWZ;
    c1.s    <= s1;
    c1.nan  <= eo && !fz;
    c1.snan <= eo && !fz && !f1v[51];
    c1.inf  <= eo && fz;
    c1.zero <= e0 && fz;
    c1.tny  <= tny1;
    c1.big  <= big1;
    c1.ve   <= in_ctl[7];
    c1.oe   <= in_ctl[6];
    c1.ni   <= in_ctl[2];
    c1.rn   <= (in_op == FMA_CTIWZ) ? 2'b01 : in_ctl[1:0];
    c1.e    <= e1v;
    c1.m    <= {!e0, f1v};
    c1.rs   <= rs1;
    c1.p    <= rsp ? p1 : rs1;                         // (k1s) one rounding place for both: fctiw's is its shift
    c1.tag  <= in_tag;
  end
  // ------------------------------------------------------------------ S2
  // fctiw: the integer (at most 33 bits matter: rs >= 21 wherever the value is in range), the guard m[rs - 1], the
  // sticky m[rs - 2 : 0]
  wire [52:0] ish = c1.m >> c1.rs;
  // (k1s) the rounding place P is frsp's place or fctiw's shift (the integer's LSB sits at m[rs]): one thermometer
  // (keep: j >= P) and one one-hot (ph: j == P) give the LSB, the guard (ph one up) and the sticky (keep one up, not)
  logic [53:0] keep_r, ph_r;
  always_comb
    for (int j = 0; j < 54; j++) begin
      keep_r[j] = 7'(j) >= {1'b0, c1.p};
      ph_r[j]   = 7'(j) == {1'b0, c1.p};
    end
  wire        g2   = |(c1.m & ph_r[53:1]);              // m[P - 1]
  wire        st2  = |(c1.m & ~keep_r[53:1]);           // m[P - 2 : 0]
  wire        lsb2 = |(c1.m & ph_r[52:0]);              // m[P]
  logic       up2;
  always_comb
    case (c1.rn)
      2'b00:   up2 = g2 & (st2 | lsb2);
      2'b01:   up2 = 1'b0;
      2'b10:   up2 = !c1.s & (g2 | st2);
      default: up2 = c1.s & (g2 | st2);
    endcase
  typedef struct packed {
    logic            v, rsp, s, nan, snan, inf, zero, tny, big, ve, oe, ni, up, ix, pz;
    logic [1:0]      rn;
    logic [10:0]     e;
    logic [52:0]     kv, inc;                           // frsp: the kept bits and the increment at P
    logic [32:0]     iv;                                // fctiw: the integer
    logic [51:0]     f;                                 // frB's fraction (a NaN's payload)
    logic [TAGW-1:0] tag;
  } c2_t;
  c2_t c2;
  always_ff @(posedge clk) begin
    c2.v    <= !rst && c1.v;
    c2.rsp  <= c1.rsp;  c2.s <= c1.s;  c2.nan <= c1.nan;  c2.snan <= c1.snan;  c2.inf <= c1.inf;
    c2.zero <= c1.zero; c2.tny <= c1.tny; c2.big <= c1.big;
    c2.ve   <= c1.ve;   c2.oe <= c1.oe;  c2.ni <= c1.ni;   c2.rn <= c1.rn;    c2.e <= c1.e;
    c2.up   <= up2;
    c2.ix   <= g2 | st2;
    c2.pz   <= c1.p >= 6'd53;                          // frsp: nothing kept (the result is 0 or 2^-149)
    c2.kv   <= c1.m & keep_r[52:0];
    c2.inc  <= ph_r[52:0];
    c2.iv   <= ish[32:0];
    c2.f    <= c1.m[51:0];
    c2.tag  <= c1.tag;
  end
  // ------------------------------------------------------------------ S3
  wire [53:0] rr3 = {1'b0, c2.kv} + {1'b0, c2.up ? c2.inc : 53'd0};
  wire [33:0] ir3 = {1'b0, c2.iv} + {33'd0, c2.up};
  typedef struct packed {
    logic            v, rsp, s, nan, snan, inf, zero, tny, ovr, ve, oe, ni, up, ix, pz, c;
    logic [1:0]      rn;
    logic [10:0]     e;
    logic [51:0]     r;                                 // frsp: the rounded fraction (0 on a carry)
    logic [31:0]     ia;                                // fctiw: the magnitude
    logic [51:0]     f;
    logic [TAGW-1:0] tag;
  } c3_t;
  c3_t c3;
  always_ff @(posedge clk) begin
    c3.v   <= !rst && c2.v;
    c3.rsp <= c2.rsp;  c3.s <= c2.s;  c3.nan <= c2.nan;  c3.snan <= c2.snan;  c3.inf <= c2.inf;  c3.zero <= c2.zero;
    c3.tny <= c2.tny;  c3.ve <= c2.ve;  c3.oe <= c2.oe;  c3.ni <= c2.ni;  c3.rn <= c2.rn;
    c3.up  <= c2.up;   c3.ix <= c2.ix;  c3.pz <= c2.pz;  c3.e <= c2.e;  c3.f <= c2.f;  c3.tag <= c2.tag;
    // frsp: a carry out of the significand (bit 53) is the exponent's step, the fraction then 0
    c3.c   <= rr3[53];
    c3.r   <= rr3[53] ? 52'd0 : rr3[51:0];
    // fctiw: out of range after rounding (D.4.2): above 2^31 - 1, or below -2^31
    c3.ovr <= c2.big || (c2.s ? ir3 > 34'h080000000 : ir3 > 34'h07FFFFFFF);
    c3.ia  <= ir3[31:0];
  end
  // ------------------------------------------------------------------ S4
  wire [11:0] eb   = {1'b0, c3.e} + {11'd0, c3.c};     // frsp: the rounded result's biased double exponent
  wire        ovf  = !c3.tny && eb > 12'd1150;         // E > 127 after rounding
  wire        toinf = (c3.rn == 2'b00) || (c3.rn == 2'b10 && !c3.s) || (c3.rn == 2'b11 && c3.s);
  wire        fin  = !c3.nan && !c3.inf && !c3.zero;
  logic [63:0] rs_r;                                   // frsp's result
  logic        rs_fr, rs_fi, rs_ox, rs_ux;
  always_comb begin
    rs_fr = 1'b0; rs_fi = 1'b0; rs_ox = 1'b0; rs_ux = 1'b0;
    if (c3.nan)       rs_r = {c3.s, 11'h7FF, 1'b1, c3.f[50:29], 29'd0};   // quiet(frB) & ~0x1FFFFFFF
    else if (!fin)    rs_r = {c3.s, c3.e, c3.f};                          // infinity, zero: frB
    else begin
      rs_fr = c3.up; rs_fi = c3.ix;
      if (ovf) begin
        rs_ox = 1'b1;
        if (c3.oe) rs_r = {c3.s, 11'(eb - 12'd192), c3.r};
        else begin
          rs_r  = toinf ? {c3.s, 11'h7FF, 52'd0} : {c3.s, 63'h47EF_FFFF_E000_0000};
          rs_fr = 1'b0; rs_fi = 1'b1;
        end
      end else if (c3.tny) begin
        rs_ux = c3.ix;
        if (c3.pz)                                    // n = up: 0 or 2^-149, which NI flushes
          rs_r = (c3.up && !c3.ni) ? {c3.s, 11'd874, 52'd0} : {c3.s, 63'd0};
        else if (c3.ni && eb < 12'd897)               // still denormal in single: delivered as zero
          rs_r = {c3.s, 63'd0};
        else
          rs_r = {c3.s, eb[10:0], c3.r};
      end else
        rs_r = {c3.s, eb[10:0], c3.r};
    end
  end
  // fctiw
  wire        iv_inv = c3.nan || c3.inf || (fin && c3.ovr);
  wire        bigp   = c3.inf ? !c3.s : !c3.nan && !c3.s;
  wire [31:0] ilo    = iv_inv ? (bigp ? 32'h7FFF_FFFF : 32'h8000_0000) : (c3.s ? 32'd0 - c3.ia : c3.ia);
  wire [63:0] ir_r   = {(iv_inv && ilo[31]) ? 32'hFFFF_FFFF : 32'd0, ilo};
  // the flags (ppc_fpu_ref.h: frsp as an arithmetic op on single, fctiw as D.4.2)
  wire        inv    = c3.rsp ? c3.snan : iv_inv;
  wire        wr     = !(inv && c3.ve);
  fpu_flags_t fl;
  always_comb begin
    fl = '0;
    fl.wr      = wr;
    fl.frfi_we = 1'b1;
    if (c3.rsp) begin
      fl.fr = wr && rs_fr;  fl.fi = wr && rs_fi;
      fl.fprf_we = wr;
      fl.fprf    = fprf_of(rs_r, 1'b1);
      fl.exc.ox  = rs_ox;  fl.exc.ux = rs_ux;  fl.exc.xx = wr && rs_fi;
      fl.exc.vxsnan = c3.snan;
    end else begin
      fl.fr = !iv_inv && c3.up;  fl.fi = !iv_inv && c3.ix;
      fl.exc.xx  = !iv_inv && c3.ix;
      fl.exc.vxsnan = c3.snan;
      fl.exc.vxcvi  = iv_inv;
    end
  end
  assign o_valid = c3.v;
  assign o_tag   = c3.tag;
  assign o_res   = c3.rsp ? rs_r : ir_r;
  assign o_flags = fl;
  // (c1) frsp's result is always a single value; fctiw's {hi, lo}: hi = 0 gives a single value only for lo = 0 (+0.0),
  // hi = FFFFFFFF only with lo = 80000000 (the negative saturation: low 29 bits zero, exponent 7FF)
  assign o_sv = c3.rsp ? 1'b1 : iv_inv ? !bigp : (c3.ia == 32'd0);
endmodule
