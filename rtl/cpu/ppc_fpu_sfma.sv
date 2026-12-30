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
// PowerPC 603e single-precision multiply-add path (study D-21): fadds, fsubs,
// fmuls, fmadds, fmsubs, fnmadds, fnmsubs whose operands are all held exactly
// in single (ppc_fpu_pkg::fpu_fast_route). Pipelined, one op a cycle, latency
// sfma_latency(Q1 ... Q5) with the double unit's output register as the last
// stage (6 with every boundary in).
//
// It gives the double unit's results bit for bit, by the same construction:
// the exact product and the aligned addend added in a window, normalised,
// rounded once to single [PEM 3.3.5, D.2]. Only the widths differ, because
// every operand is a 24-bit significand with an exponent in -149 ... 127:
//   V[74:0], V[i] weighs 2^(E0 + i - 1):
//   V[48:1]  the 48-bit product (its leading one at V[48] or V[47]);
//   V[74:51] the addend before alignment, shifted right by sh;
//   V[0]     sticky: every addend bit shifted to or below it.
// The anchors, the special operands riding the datapath, the zero-sum sign,
// the rounding at a place moved up by d = -126 - E for a tiny result with
// UE=0, the flags and FPRF are ppc_fpu_fma's (see its header), restricted to
// single. Two things are done differently for the shorter pipe:
//  - a tiny result's guard, round and LSB are read from the unnormalised sum
//    at the fixed place 2^-149 (V[-148 - E0]), beside the leading-zero count,
//    instead of through masks after the normalise shift;
//  - the rounding carry selects between two finished results, so the add is
//    not in front of the exponent, FPRF and overflow logic.
//
// EF = 1 (study R117, needs Q5): an op may take an operand from the op in R5 a cycle before that op's
// result reaches the output register (in_sel = 3: its consumer issues LS - 1 cycles after it). S5 keeps in R5
// the result's sign, its exponent field for both outcomes of S6's rounding carry kc (c1 or c2), and the
// fraction bits S1 classifies; S1 runs twice, for kc = 0 and kc = 1, and R1 keeps both versions of the fields
// that depend on it (r1x_q), chosen in S2 by kc as registered (r1_k). The significands R1 takes (frA, frC
// into the multiplier, frB into the alignment shift) are the result's own, from S6 in that cycle. The
// operands come in by a 4:1 select per operand (in_sel: 0 the operand register, 1 its held copy, 2 the
// output register, 3 R5), so S1 sees one select level as with ppc_core's FP operand bypass. Valid only for
// a producer issued with OE = UE = 0 (its result is then a single value; ppc_core's fr_sf).
//
// Stages (R1 ... R5 optional; the last is the double unit's output register):
//   S1  classify, special result, exponent sums, alignment shift, anchor -> R1 (DSP in)
//   S2  24 x 24 product; alignment shift and its sticky                   -> R2 (DSP out)
//   S3  P +- addend and addend - P, sign                                   -> R3
//   S4  select; leading and trailing zeros; a tiny result's guard and LSB  -> R4
//   S5  normalise; rounding place, guard / sticky; exponent candidates     -> R5
//   S6  round, exponent, overflow, defaults, NaN / inf / zero, flags        -> output register

(* altera_attribute = "-name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
module ppc_fpu_sfma
  import ppc_fpu_pkg::*;
#(
  parameter int TAGW = 6,
  parameter bit Q1 = 1'b1,
  parameter bit Q2 = 1'b1,
  parameter bit Q3 = 1'b1,
  parameter bit Q4 = 1'b1,
  parameter bit Q5 = 1'b1,
  parameter bit EF = 1'b0
) (
  input  logic            clk,
  input  logic            rst,

  input  logic            in_valid,
  input  fma_op_t         in_op,      // FMA_ADD ... FMA_NMSUB, single form
  input  logic [7:0]      in_ctl,     // FPSCR[24:31]: VE OE UE ZE XE NI RN
  input  logic [63:0]     in_a,
  input  logic [63:0]     in_b,
  input  logic [63:0]     in_c,
  input  logic [TAGW-1:0] in_tag,
  // EF: the operands by source (in_sel per operand, A B C: 0 in_*q, 1 in_*x, 2 in_fo, 3 R5); in_a ... in_c
  // are not used then
  input  logic [2:0][1:0] in_sel,
  input  logic [63:0]     in_aq, in_bq, in_cq, in_ax, in_bx, in_cx, in_fo,

  // the finished result, combinational from R5: into the output register
  output logic            o_valid,
  output logic [TAGW-1:0] o_tag,
  output logic [63:0]     o_res,
  output logic [1:0]      o_ncl,      // (fcl) {e1, nan} of o_res (fcls_of)
  output fpu_flags_t      o_flags
);

  localparam int EW = 13;
  typedef logic signed [EW-1:0] exp_t;

  // travels with an op to the end
  typedef struct packed {
    logic [TAGW-1:0] tag;
    logic            negr, special, sp_isnan;
    logic [1:0]      rmode;
    logic            ve, oe, ue, ni;
    logic            invalid;
    logic            vxsnan, vximz, vxisi;
  } side_t;

  // ================================================================== S1
  typedef struct packed {
    logic [23:0] ma, mc, b;
    logic [6:0]  sh;
    exp_t        e0p, e0b;                // E0's two values, chosen in S2 by e0s
    logic        e0s;
    // for S2: the NaN operand choice, and the signs' inputs (the special
    // value and the signs are formed there, so the NaN tests are not in
    // front of R1's addend and signs: R63 batches 3 and 4, fa_q / fb_q into R1)
    logic        a_nan, pb_nan, c_nan, a_s, b_s, c_s, pinf, sp_, sbe, has_b;
    logic        pon;
    side_t       sd;
  } r1_t;

  // S1 as a function of the op and its operands (only bits 63:29 of each are read), so EF can form it for
  // both outcomes of the producer's rounding carry
  function automatic r1_t s1f(input fma_op_t op, input logic [7:0] ctl, input logic [63:0] a, b, c,
                              input logic [TAGW-1:0] tag);
    logic has_b, has_c, subb, negr;
    logic [10:0] a_e, b_e, c_e;
    logic a_zero, b_zero, c_zr, a_e1, b_e1, c_e1, a_fz, b_fz, c_fz, a_inf, b_inf, a_nan, b_nan, a_snan, b_snan;
    logic c_zero, c_inf, c_nan, c_snan, a_s, b_s, c_s;
    logic pb_nan, nan_any, vxsnan, sp_, sbe, imz, pinf, isi, special, sp_isnan, prod_on, prod_live, add_on;
    exp_t ep0, sh_raw, e0b, shc, shn, epc, epn, dc, dn;
    logic sh_neg, sh_big, e0_b;
    logic [6:0] sh;
    logic [23:0] b_nrm, ma, mc;
    r1_t  d;
    has_b = 1'b1; has_c = 1'b1; subb = 1'b0; negr = 1'b0;
    case (op)
      FMA_ADD:   has_c = 1'b0;
      FMA_SUB:   begin has_c = 1'b0; subb = 1'b1; end
      FMA_MUL:   has_b = 1'b0;
      FMA_MSUB:  subb = 1'b1;
      FMA_NMADD: negr = 1'b1;
      FMA_NMSUB: begin negr = 1'b1; subb = 1'b1; end
      default:   ;
    endcase

    // An operand is a zero (exponent 0; the route lets no double denormal
    // through), an infinity or NaN (exponent all ones), or a normalised value
    // with a 24-bit significand. fadds multiply frA by 1.0.
    a_e = a[62:52]; b_e = b[62:52]; c_e = c[62:52];
    a_zero = (a_e == 11'd0); b_zero = (b_e == 11'd0); c_zr = (c_e == 11'd0);
    a_e1 = (a_e == 11'h7FF); b_e1 = (b_e == 11'h7FF); c_e1 = (c_e == 11'h7FF);
    a_fz = (a[51:29] == 23'd0); b_fz = (b[51:29] == 23'd0); c_fz = (c[51:29] == 23'd0);
    a_inf = a_e1 & a_fz; b_inf = b_e1 & b_fz;
    a_nan = a_e1 & ~a_fz; b_nan = b_e1 & ~b_fz;
    a_snan = a_nan & ~a[51]; b_snan = b_nan & ~b[51];
    c_zero = has_c & c_zr; c_inf = has_c & c_e1 & c_fz; c_nan = has_c & c_e1 & ~c_fz;
    c_snan = c_nan & ~c[51];
    a_s = a[63]; b_s = b[63]; c_s = has_c & c[63];

    // special operands, as ppc_fpu_fma's S1b [PEM 3.3.1.7, D-4]
    pb_nan  = has_b & b_nan;
    nan_any = a_nan | pb_nan | c_nan;
    vxsnan  = a_snan | (has_b & b_snan) | c_snan;
    sp_     = a_s ^ c_s;
    sbe     = b_s ^ subb;
    imz     = has_c & ~a_nan & ~c_nan & ((a_inf & c_zero) | (a_zero & c_inf));
    pinf    = (a_inf | c_inf) & ~a_nan & ~c_nan & ~imz;
    isi     = has_b & pinf & b_inf & (sp_ != sbe);
    // special = nan_any | imz | isi | pinf | binf, which is exactly "an operand
    // the op reads has an all-ones exponent" (each infinity case needs one, and
    // any infinity read is one of them): three levels instead of six
    special  = a_e1 | (has_c & c_e1) | (has_b & b_e1);
    sp_isnan = nan_any | imz | isi;

    // (the special result's sign and the effective operation are formed in
    // S2, from these registered: sp_sign2 below)
    prod_on   = ~special;
    prod_live = prod_on & ~a_zero & ~c_zero;
    add_on    = special | (has_b & ~b_zero);

    // unbiased exponents; sh puts the addend's hidden bit at V[74 - sh].
    // ea + ec - eb + 27 is formed for both values of has_c from the raw
    // fields (one three-input add each, with has_c, the op's, choosing after),
    // and E0's choice between eb - 73 and ep0 is registered and made in S2,
    // where E0 is first used: the has_c mux in front of the adders and the
    // E0 mux after them led the core's spike (fc_q into R1, R63)
    shc    = exp_t'({2'b00, a_e}) + exp_t'({2'b00, c_e}) - exp_t'({2'b00, b_e}) - exp_t'(996);
    shn    = exp_t'({2'b00, a_e}) - exp_t'({2'b00, b_e}) + exp_t'(27);
    // the shift's tests from ea + ec - eb and ea - eb, one three-input and one two-input add, the
    // constants in the compares and in the seven bits the shift keeps (shc = dc - 996, shn = dn + 27): the
    // constant was a second carry chain behind the first (bB100_s1: out_res -> the operand select -> Add8 ->
    // Add10 -> sh_big -> r1x_q.sh, two chains, 4.8 ns of cells)
    dc     = exp_t'({2'b00, a_e}) + exp_t'({2'b00, c_e}) - exp_t'({2'b00, b_e});
    dn     = exp_t'({2'b00, a_e}) - exp_t'({2'b00, b_e});
    epc    = exp_t'({2'b00, a_e}) + exp_t'({2'b00, c_e}) - exp_t'(2092);
    epn    = exp_t'({2'b00, a_e}) - exp_t'(1069);
    sh_raw = has_c ? shc : shn;                   // ea + ec - eb + 27 (the checks' form)
    ep0    = has_c ? epc : epn;                   // ea + ec - 46
    e0b    = exp_t'({2'b00, b_e}) - exp_t'(1096); // eb - 73
    sh_neg = has_c ? dc < exp_t'(996) : dn < exp_t'(-27);         // (shc < 0, shn < 0)
    sh_big = has_c ? dc > exp_t'(1123) : dn > exp_t'(100);        // (shc > 127, shn > 127)
    // (i5) R1 takes sh and e0s from ppc_fpu_sfma_sh, not from here: the forms below are left for this
    // function's other use (the R104 check), and synthesis drops them
    // E0 = eb - 73 for a special result, no live product, or an addend above
    // the window; else ep0
    e0_b   = special || !prod_live || (add_on && sh_neg);
    if (special || !prod_live)  sh = 7'd0;
    else if (!add_on)           sh = 7'd127;
    else if (sh_neg)            sh = 7'd0;
    else if (sh_big)            sh = 7'd127;
    else                        sh = has_c ? 7'(dc[6:0] + 7'd28) : 7'(dn[6:0] + 7'd27);   // (sh_raw[6:0])

    // The addend frB. A special result (a NaN operand's payload quieted, an
    // infinity or the default QNaN) takes its place in S2, after the alignment
    // shift, which is 0 for it.
    b_nrm = {24{has_b & ~b_zero}} & {1'b1, b[51:29]};
    ma = {~a_zero, a[51:29]};
    mc = has_c ? {~c_zr, c[51:29]} : 24'h80_0000;

    d.ma = ma;  d.mc = mc;  d.b = b_nrm;  d.sh = sh;  d.e0p = ep0;  d.e0b = e0b;  d.e0s = e0_b;
    d.a_nan = a_nan;  d.pb_nan = pb_nan;  d.c_nan = c_nan;  d.a_s = a_s;  d.b_s = b_s;  d.c_s = c_s;
    d.pinf = pinf;  d.sp_ = sp_;  d.sbe = sbe;  d.has_b = has_b;  d.pon = prod_on;
    d.sd.tag      = tag;
    d.sd.negr     = negr;
    d.sd.special  = special;
    d.sd.sp_isnan = sp_isnan;
    d.sd.rmode    = ctl[1:0];
    d.sd.ve       = ctl[7];
    d.sd.oe       = ctl[6];
    d.sd.ue       = ctl[5];
    d.sd.ni       = ctl[2];
    d.sd.invalid  = vxsnan | imz | isi;
    d.sd.vxsnan   = vxsnan;
    d.sd.vximz    = imz;
    d.sd.vxisi    = isi;
    return d;
  endfunction

  // the fields of R1 that depend on an EF operand's rounding carry (the exponent, and the classes an overflow
  // to infinity, a flush or a result below the rounding place change); the signs, the NaN tests (an EF NaN is
  // the producer's special result, whatever kc) and the significands do not
  typedef struct packed {
    logic [6:0] sh;
    exp_t       e0p, e0b;
    logic       e0s, pinf, pon, special, sp_isnan, invalid, vximz, vxisi;
  } r1k_t;
  function automatic r1k_t r1k_of(input r1_t d);
    r1k_of = {d.sh, d.e0p, d.e0b, d.e0s, d.pinf, d.pon, d.sd.special, d.sd.sp_isnan, d.sd.invalid, d.sd.vximz, d.sd.vxisi};
  endfunction
  function automatic r1_t r1_with(input r1_t d, input r1k_t k);
    r1_with = d;
    {r1_with.sh, r1_with.e0p, r1_with.e0b, r1_with.e0s, r1_with.pinf, r1_with.pon, r1_with.sd.special,
     r1_with.sd.sp_isnan, r1_with.sd.invalid, r1_with.sd.vximz, r1_with.sd.vxisi} = k;
  endfunction

  // EF: what R5 holds for the result's consumer (S5 below) and the S6 values the consumer's R1 takes
  typedef struct packed {
    logic        s;                       // the result's sign
    logic [10:0] e0, e1;                  // its exponent field for kc = 0 / kc = 1
    logic        q, nz;                   // fraction bit 51 and "fraction not zero" where it matters (e = 7FF)
  } xf_t;
  xf_t        xf5;                        // R5's (below)
  logic       xkc6, xh6;                  // S6: the rounding carry (c1 or c2); the result's exponent is not 0
  logic [22:0] xm6;                       // S6: the result's fraction bits 51:29

  // R1 and R4 are kept where they are (preserve): Quartus merged R1 with
  // the double unit's identical operand register (a route across both units,
  // +0.06 ns), and retimed R4 into S5's normalise shift (-0.19 ns)
  r1_t  s1_d;
  (* preserve *) r1_t r1_q;
  logic r1_v;
  r1_t  r1e;                              // R1 as S2 sees it (EF: the kc version chosen)
`ifdef VERILATOR
  // the alignment shift as it was formed before (shc / shn, their tests), for the checks
  function automatic logic [6:0] sh_ref(input fma_op_t op, input logic [63:0] a, b, c);
    logic has_b, has_c, spc, plive, addon, neg, big;
    exp_t shc, shn, raw;
    has_b = op != FMA_MUL;
    has_c = !(op == FMA_ADD || op == FMA_SUB);
    shc = exp_t'({2'b00, a[62:52]}) + exp_t'({2'b00, c[62:52]}) - exp_t'({2'b00, b[62:52]}) - exp_t'(996);
    shn = exp_t'({2'b00, a[62:52]}) - exp_t'({2'b00, b[62:52]}) + exp_t'(27);
    raw = has_c ? shc : shn;
    neg = has_c ? shc < 0 : shn < 0;
    big = has_c ? shc > exp_t'(127) : shn > exp_t'(127);
    spc   = (a[62:52] == 11'h7FF) | (has_c & (c[62:52] == 11'h7FF)) | (has_b & (b[62:52] == 11'h7FF));
    plive = !spc && a[62:52] != 11'd0 && !(has_c && c[62:52] == 11'd0);
    addon = spc | (has_b & (b[62:52] != 11'd0));
    if (spc || !plive)  sh_ref = 7'd0;
    else if (!addon)    sh_ref = 7'd127;
    else if (neg)       sh_ref = 7'd0;
    else if (big)       sh_ref = 7'd127;
    else                sh_ref = raw[6:0];
  endfunction
  // (i5) E0's choice as it was formed before (e0_b: shc < 0 / shn < 0 from the constant adds)
  function automatic logic e0s_ref(input fma_op_t op, input logic [63:0] a, b, c);
    logic has_b, has_c, spc, plive, addon, neg;
    exp_t shc, shn;
    has_b = op != FMA_MUL;
    has_c = !(op == FMA_ADD || op == FMA_SUB);
    shc = exp_t'({2'b00, a[62:52]}) + exp_t'({2'b00, c[62:52]}) - exp_t'({2'b00, b[62:52]}) - exp_t'(996);
    shn = exp_t'({2'b00, a[62:52]}) - exp_t'({2'b00, b[62:52]}) + exp_t'(27);
    neg = has_c ? shc < 0 : shn < 0;
    spc   = (a[62:52] == 11'h7FF) | (has_c & (c[62:52] == 11'h7FF)) | (has_b & (b[62:52] == 11'h7FF));
    plive = !spc && a[62:52] != 11'd0 && !(has_c && c[62:52] == 11'd0);
    addon = spc | (has_b & (b[62:52] != 11'd0));
    e0s_ref = spc || !plive || (addon && neg);
  endfunction
`endif
  // (i5) the alignment shift's amount and the special flag again, on register copies of their own
  // (dont_merge: the same next values as r1_q's / r1x_q's / r1_k's), one set for each third of the shifter's
  // outputs; r1_q, r1x_q and r1_k are kept for their other loads (the sticky, R2's fields). The amount's select
  // r1e.sh drove 35-36 loads a bit into the shifter (f23_s2: r1_k -> r1e.sh[1] (21) -> ShiftRight0 (35) ->
  // ShiftRight0 2.28 -> al2 -> r2_q.al, 4 levels with 8.4 ns of route, -0.978 ns at 100 MHz)
  // (sgx) six sets, not three: each copy's select (shg, one kept LUT a bit) drove about 25 of al2's selects a level,
  // a 6.0 ns route over S2's four levels on k02b (q_sh / x_sh / k -> r2_q.al: 129 rows, 18 below -1 ns, -65 ns on 4 fits)
  localparam int NSG = 6;
  (* keep = 1 *) logic [NSG-1:0][6:0] shg;   // r1e.sh, group by group (kept: the select of r1_k stays one LUT)
  (* keep = 1 *) logic [NSG-1:0]      spg;   // r1e.sd.special, group by group
  genvar gq;
  generate if (!EF) begin : g_s1
    // (i5) the shift and E0's choice from ppc_fpu_sfma_sh (its LUT levels kept), in place of s1f's
    r1_t        s1_f;
    logic [6:0] sh_m;
    logic       e0s_m;
    assign s1_f = s1f(in_op, in_ctl, in_a, in_b, in_c, in_tag);
    ppc_fpu_sfma_sh u_sh (.a_e (in_a[62:52]), .b_e (in_b[62:52]), .c_e (in_c[62:52]), .has_b (in_op != FMA_MUL),
                          .has_c (!(in_op == FMA_ADD || in_op == FMA_SUB)), .sh (sh_m), .e0s (e0s_m));
    always_comb begin
      s1_d     = s1_f;
      s1_d.sh  = sh_m;
      s1_d.e0s = e0s_m;
    end
    for (gq = 0; gq < NSG; gq++) begin : g_shc
      (* dont_merge *) logic [6:0] q_sh;
      (* dont_merge *) logic       q_sp;
      if (Q1) begin : g_q
        always_ff @(posedge clk) begin
          q_sh <= s1_d.sh;
          q_sp <= s1_d.sd.special;
        end
      end else begin : g_c
        assign q_sh = s1_d.sh;
        assign q_sp = s1_d.sd.special;
      end
      assign shg[gq] = q_sh;
      assign spg[gq] = q_sp;
    end
`ifdef VERILATOR
    always_ff @(posedge clk) if (!rst && s1_d.sh != sh_ref(in_op, in_a, in_b, in_c)) $fatal(1, "ppc_fpu_sfma: the shift's new form");
    always_ff @(posedge clk) if (!rst && s1_d.e0s != e0s_ref(in_op, in_a, in_b, in_c)) $fatal(1, "ppc_fpu_sfma: e0s's new form (i5)");
`endif
    assign r1e  = r1_q;
  end else begin : g_s1ef
    // the operands, one 4:1 select each, for kc = 0 and kc = 1 (only the exponent differs: an R5 operand is
    // {sign, its exponent for that kc, fraction 51:29 standing for its class bits})
    logic [63:0] xo [2];
    logic [63:0] opk [2][3];
    logic [63:0] srcq [3], srcx [3];
    assign srcq[0] = in_aq;  assign srcq[1] = in_bq;  assign srcq[2] = in_cq;
    assign srcx[0] = in_ax;  assign srcx[1] = in_bx;  assign srcx[2] = in_cx;
    always_comb
      for (int k = 0; k < 2; k++) begin
        xo[k] = {xf5.s, (k == 1) ? xf5.e1 : xf5.e0, xf5.q, 21'd0, xf5.nz, 29'd0};
        for (int p = 0; p < 3; p++)
          case (in_sel[p])
            2'd0:    opk[k][p] = srcq[p];
            2'd1:    opk[k][p] = srcx[p];
            2'd2:    opk[k][p] = in_fo;
            default: opk[k][p] = xo[k];
          endcase
      end
    r1_t s1_0, s1_1, s1_0f, s1_1f;
    assign s1_0f = s1f(in_op, in_ctl, opk[0][0], opk[0][1], opk[0][2], in_tag);
    assign s1_1f = s1f(in_op, in_ctl, opk[1][0], opk[1][1], opk[1][2], in_tag);
    // (i5) the shift and E0's choice for kc = 0 and kc = 1 from ppc_fpu_sfma_sh (its LUT levels kept)
    wire        hb1 = (in_op != FMA_MUL);
    wire        hc1 = !(in_op == FMA_ADD || in_op == FMA_SUB);
    logic [6:0] sh_m0, sh_m1;
    logic       e0s_m0, e0s_m1;
    ppc_fpu_sfma_sh u_sh0 (.a_e (opk[0][0][62:52]), .b_e (opk[0][1][62:52]), .c_e (opk[0][2][62:52]), .has_b (hb1),
                           .has_c (hc1), .sh (sh_m0), .e0s (e0s_m0));
    ppc_fpu_sfma_sh u_sh1 (.a_e (opk[1][0][62:52]), .b_e (opk[1][1][62:52]), .c_e (opk[1][2][62:52]), .has_b (hb1),
                           .has_c (hc1), .sh (sh_m1), .e0s (e0s_m1));
    always_comb begin
      s1_0     = s1_0f;
      s1_0.sh  = sh_m0;
      s1_0.e0s = e0s_m0;
      s1_1     = s1_1f;
      s1_1.sh  = sh_m1;
      s1_1.e0s = e0s_m1;
    end
`ifdef VERILATOR
    always_ff @(posedge clk)
      if (!rst && (s1_0.sh != sh_ref(in_op, opk[0][0], opk[0][1], opk[0][2]) || s1_1.sh != sh_ref(in_op, opk[1][0], opk[1][1], opk[1][2])))
        $fatal(1, "ppc_fpu_sfma: the shift's new form");
    always_ff @(posedge clk)
      if (!rst && (s1_0.e0s != e0s_ref(in_op, opk[0][0], opk[0][1], opk[0][2]) || s1_1.e0s != e0s_ref(in_op, opk[1][0], opk[1][1], opk[1][2])))
        $fatal(1, "ppc_fpu_sfma: e0s's new form (i5)");
`endif
    // the significands of R5 operands: S6's result now
    wire hb = !(in_op == FMA_MUL);
    wire hc = !(in_op == FMA_ADD || in_op == FMA_SUB);
    always_comb begin
      s1_d = s1_0;
      if (in_sel[0] == 2'd3) s1_d.ma = {xh6, xm6};
      if (in_sel[2] == 2'd3 && hc) s1_d.mc = {xh6, xm6};
      if (in_sel[1] == 2'd3) s1_d.b = {24{hb & xh6}} & {1'b1, xm6};
    end
    wire fw = (in_sel[0] == 2'd3) || (in_sel[1] == 2'd3) || (in_sel[2] == 2'd3);
    r1k_t r1x_q;
    logic r1_k;
    always_ff @(posedge clk) begin
      r1x_q <= r1k_of(s1_1);
      r1_k  <= fw & xkc6;
    end
    assign r1e = r1_k ? r1_with(r1_q, r1x_q) : r1_q;
    for (gq = 0; gq < NSG; gq++) begin : g_shc
      (* dont_merge *) logic [6:0] q_sh, x_sh;
      (* dont_merge *) logic       q_sp, x_sp, k;
      if (Q1) begin : g_q
        always_ff @(posedge clk) begin
          q_sh <= s1_d.sh;
          q_sp <= s1_d.sd.special;
        end
      end else begin : g_c
        assign q_sh = s1_d.sh;
        assign q_sp = s1_d.sd.special;
      end
      always_ff @(posedge clk) begin
        x_sh <= s1_1.sh;
        x_sp <= s1_1.sd.special;
        k    <= fw & xkc6;
      end
      assign shg[gq] = k ? x_sh : q_sh;
      assign spg[gq] = k ? x_sp : q_sp;
    end
`ifdef R104_CHECK
    // an R5 operand is the result S6 forms now: R1, its kc version chosen, is S1 of these operands with that
    // result in place
    logic [63:0] chk [3];
    r1_t ref1, eff1;
    always_comb begin
      for (int p = 0; p < 3; p++) chk[p] = (in_sel[p] == 2'd3) ? o_res : opk[0][p];
      ref1 = s1f(in_op, in_ctl, chk[0], chk[1], chk[2], in_tag);
      eff1 = (fw & xkc6) ? r1_with(s1_d, r1k_of(s1_1)) : s1_d;
    end
    always_ff @(posedge clk)
      if (!rst && in_valid && fw) begin
        if (!o_valid) $fatal(1, "sfma EF: an R5 operand with R5 empty");
        if (r5_q.sd.oe || r5_q.sd.ue) $fatal(1, "sfma EF: the producer has OE or UE set");
        if (ref1 != eff1) $fatal(1, "sfma EF: R1 %h against %h (kc %0d, sel %h; result %h, R5 e0 %h e1 %h s %b q %b nz %b, tiny %b zero %b rtz %b den_at %b ovf0 %b ovf_at %b)",
                                 eff1, ref1, xkc6, in_sel, o_res, xf5.e0, xf5.e1, xf5.s, xf5.q, xf5.nz, r5_q.tiny, r5_q.zero, r5_q.rtz, r5_q.den_at, r5_q.ovf0, r5_q.ovf_at);
      end
`endif
  end endgenerate
  generate if (Q1) begin : g_r1
    always_ff @(posedge clk) begin
      if (rst) r1_v <= 1'b0;
      else     r1_v <= in_valid;
      r1_q <= s1_d;
    end
  end else begin : g_c1
    assign r1_v = in_valid;
    assign r1_q = s1_d;
  end endgenerate

  // ================================================================== S2
  wire [47:0] prod2 = r1_q.ma * r1_q.mc;

  // the addend at V[74:51], shifted right; bit j ends at V[51 + j - sh] and is
  // sticky when that is 0 or below (a compare per bit, not a second shifter)
  // A special result goes in unshifted (its sh is 0), chosen after the
  // shift: a NaN operand's payload, quieted (frA's, frB's, frC's in that
  // order; ma, b and mc hold them), else infinity (payload 0) or the
  // default QNaN (its quiet bit)
  wire        nan2 = r1e.a_nan | r1e.pb_nan | r1e.c_nan;
  wire [22:0] nf2  = r1e.a_nan ? r1e.ma[22:0] : r1e.pb_nan ? r1e.b[22:0] : r1e.mc[22:0];
  wire [23:0] spv2 = nan2 ? {1'b0, nf2 | (23'd1 << 22)} : {1'b0, r1e.sd.sp_isnan, 22'd0};
  // (i5) one shifter, written out level by level (by sh[1:0], sh[3:2], sh[5:4], sh[6]), each level's
  // selects for its bits 73:49, 48:24 and 23:0 from that third's copies, and the special select likewise: the
  // select nets a third as long, no mux duplicated (a module fit with a whole shifter a third, 2026-12-05: +60-90
  // ALM). Bit i of a level is the level before at i + its step times the select, 0 past bit 73 (the index clamped
  // there, so nothing reads past the end).
  function automatic int sg(input int i);                 // (sgx) sixths: 73:62, 61:49, 48:37, 36:24, 23:12, 11:0
    sg = (i >= 62) ? 0 : (i >= 49) ? 1 : (i >= 37) ? 2 : (i >= 24) ? 3 : (i >= 12) ? 4 : 5;
  endfunction
  wire [73:0] sps2 = {spv2, 50'd0};
  wire [73:0] v0_2 = {r1e.b, 50'd0};
  logic [73:0] v1_2, v2_2, v3_2, al2;
  always_comb begin
    for (int i = 0; i < 74; i++) begin
      v1_2[i] = 1'b0;
      for (int k = 0; k < 4; k++) if (shg[sg(i)][1:0] == 2'(k)) v1_2[i] = (i + k < 74) & v0_2[(i + k < 74) ? i + k : 0];
    end
    for (int i = 0; i < 74; i++) begin
      v2_2[i] = 1'b0;
      for (int k = 0; k < 4; k++) if (shg[sg(i)][3:2] == 2'(k)) v2_2[i] = (i + 4 * k < 74) & v1_2[(i + 4 * k < 74) ? i + 4 * k : 0];
    end
    for (int i = 0; i < 74; i++) begin
      v3_2[i] = 1'b0;
      for (int k = 0; k < 4; k++) if (shg[sg(i)][5:4] == 2'(k)) v3_2[i] = (i + 16 * k < 74) & v2_2[(i + 16 * k < 74) ? i + 16 * k : 0];
    end
    for (int i = 0; i < 74; i++)
      al2[i] = spg[sg(i)] ? sps2[i] : shg[sg(i)][6] ? ((i + 64 < 74) & v3_2[(i + 64 < 74) ? i + 64 : 0]) : v3_2[i];
  end
`ifdef VERILATOR
  wire [73:0] al2_ref = r1e.sd.special ? {spv2, 50'd0} : {r1e.b, 50'd0} >> r1e.sh;
  always_ff @(posedge clk)
    if (!rst) begin
      for (int g = 0; g < NSG; g++)
        if (shg[g] != r1e.sh || spg[g] != r1e.sd.special)
          $fatal(1, "ppc_fpu_sfma: the shift's copies, group %0d: %h %b against %h %b (i5)", g, shg[g], spg[g], r1e.sh, r1e.sd.special);
      if (al2 != al2_ref) $fatal(1, "ppc_fpu_sfma: al2 by thirds %h against %h (i5)", al2, al2_ref);
    end
`endif
  logic [23:0] lost2;
  always_comb
    for (int j = 0; j < 24; j++) lost2[j] = (8'(j) + 8'd51 <= {1'b0, r1e.sh});
  wire st2 = !r1e.sd.special && |(r1e.b & lost2);
  // the signs, as S1 had them (sp_sign: the special result's)
  logic sp_sign2;
  always_comb begin
    if (r1e.a_nan)                              sp_sign2 = r1e.a_s;
    else if (r1e.pb_nan)                        sp_sign2 = r1e.b_s;
    else if (r1e.c_nan)                         sp_sign2 = r1e.c_s;
    else if (r1e.sd.vximz | r1e.sd.vxisi)      sp_sign2 = 1'b0;
    else if (r1e.pinf)                          sp_sign2 = r1e.sp_;
    else                                        sp_sign2 = r1e.sbe;
  end
  wire r_sp2  = r1e.sd.special ? sp_sign2 : r1e.sp_;
  wire r_sb2  = r1e.sd.special ? sp_sign2 : (r1e.has_b ? r1e.sbe : r1e.sp_);
  wire effs2  = ~r1e.sd.special & (r_sp2 ^ r_sb2);

  typedef struct packed {
    logic [47:0] p;
    logic [74:0] al;
    exp_t        e0;
    logic        sp, sb, effsub, pon;
    side_t       sd;
  } r2_t;
  r2_t  s2_d, r2_q;
  logic r2_v;
  always_comb begin
    s2_d.p = prod2;  s2_d.al = {al2, st2};  s2_d.e0 = r1e.e0s ? r1e.e0b : r1e.e0p;
    s2_d.sp = r_sp2;  s2_d.sb = r_sb2;  s2_d.effsub = effs2;  s2_d.pon = r1e.pon;  s2_d.sd = r1e.sd;
  end
  generate if (Q2) begin : g_r2
    always_ff @(posedge clk) begin
      if (rst) r2_v <= 1'b0;
      else     r2_v <= r1_v;
      r2_q <= s2_d;
    end
  end else begin : g_c2
    assign r2_v = r1_v;
    assign r2_q = s2_d;
  end endgenerate

  // ================================================================== S3
  // T1 = P +- addend, T2 = addend - P (used when T1 < 0); 76 bits, bit 75 the
  // sign. Both are registered and the select made in S4: behind the 76-bit
  // carry it missed by 0.11 ns.
  wire [75:0] pw  = {27'd0, (r2_q.pon ? r2_q.p : 48'd0), 1'b0};
  wire [75:0] aw  = {1'b0, r2_q.al};
  wire [75:0] ax  = r2_q.effsub ? ~aw : aw;
  wire [75:0] t1  = pw + ax + {75'd0, r2_q.effsub};
  wire [75:0] t2  = aw + ~pw + 76'd1;
  wire        neg3 = r2_q.effsub & t1[75];

  // a tiny result rounds at 2^-149 = V[-148 - E0]: its guard's place, for S4
  exp_t pd3;
  assign pd3 = exp_t'(-149) - r2_q.e0;

  typedef struct packed {
    logic [74:0] t1, t2;
    logic        neg;
    exp_t        e0, pd;
    logic        sign, effsub;
    side_t       sd;
  } r3_t;
  r3_t  s3_d, r3_q;
  logic r3_v;
  always_comb begin
    s3_d.t1 = t1[74:0];  s3_d.t2 = t2[74:0];  s3_d.neg = neg3;  s3_d.e0 = r2_q.e0;  s3_d.pd = pd3;
    s3_d.sign = neg3 ? r2_q.sb : r2_q.sp;  s3_d.effsub = r2_q.effsub;  s3_d.sd = r2_q.sd;
  end
  // the select into each of S4's two counts from a copy of neg of its own
  // (neg drove 150 selects; it led S4 on two seeds in the core's spike)
  logic n3_lz, n3_tz;
  generate if (Q3) begin : g_r3
    (* preserve *) logic n3a, n3b;
    always_ff @(posedge clk) begin
      if (rst) r3_v <= 1'b0;
      else     r3_v <= r2_v;
      r3_q <= s3_d;
      n3a  <= neg3;
      n3b  <= neg3;
    end
    assign n3_lz = n3a;
    assign n3_tz = n3b;
  end else begin : g_c3
    assign r3_v = r2_v;
    assign r3_q = s3_d;
    assign n3_lz = neg3;
    assign n3_tz = neg3;
  end endgenerate

  // ================================================================== S4
  wire [74:0] s4  = r3_q.neg ? r3_q.t2 : r3_q.t1;
  wire [74:0] s4l = n3_lz ? r3_q.t2 : r3_q.t1;       // = s4
  wire [74:0] s4t = n3_tz ? r3_q.t2 : r3_q.t1;       // = s4
  // A special result is not shifted: a stopper at V[74] stops the count at 0.
  wire force4 = r3_q.sd.special;
  logic [6:0] lz4, tz4;
  ppc_fpu_lzc #(.W(75)) u_lz (.clk (clk), .x (s4l | {force4, 74'd0}), .n (lz4));
  logic [74:0] s_rev;
  always_comb for (int i = 0; i < 75; i++) s_rev[i] = s4t[74 - i];
  ppc_fpu_lzc #(.W(75)) u_tz (.clk (clk), .x (s_rev), .n (tz4));
  wire zero4 = (s4 == 75'd0);

  // a tiny result's guard V[pd] and LSB V[pd + 1], from the unshifted sum
  wire pd_in = (r3_q.pd >= 0) && (r3_q.pd <= exp_t'(74));
  wire pl_in = (r3_q.pd >= exp_t'(-1)) && (r3_q.pd <= exp_t'(73));
  wire [6:0] pdi = r3_q.pd[6:0];
  wire [6:0] pli = pdi + 7'd1;
  wire g_den4 = pd_in & s4[pdi];
  wire l_den4 = pl_in & s4[pli];

  // E = E0 + 73 - lz: the compares S5 needs, as constants against lz
  //   E < -126: lz > E0 + 199      E == -127: lz == E0 + 200
  //   E > 127:  lz < E0 - 54       E == 127:  lz == E0 - 54
  //   E < -151: lz > E0 + 224 (wholly below the guard bit at 2^-150)
  //   E + 1023 (+ 192, - 192) = E0 + 1096 (+ 192, - 192) - lz
  // E0 + 199 is clamped to -26 ... 75 (lz is 0 ... 75), so S5's tests and the
  // rounding place d = lz - (E0 + 199) come from one 8-bit subtract (two
  // 13-bit compares and a 13-bit subtract in front of the masks missed by
  // 0.5 ns on one seed)
  exp_t k199;
  assign k199 = r3_q.e0 + exp_t'(199);
  typedef struct packed {
    logic [74:0] s;
    logic [6:0]  lz, tz;
    logic        zero, g_den, l_den;
    exp_t        pd, k200, k54, kb;
    logic [7:0]  kc, k24;
    logic        sign, effsub;
    side_t       sd;
  } r4_t;
  r4_t  s4_d;
  (* preserve *) r4_t r4_q;
  logic r4_v;
  always_comb begin
    s4_d.s = s4;  s4_d.lz = lz4;  s4_d.tz = tz4;  s4_d.zero = zero4;
    s4_d.g_den = g_den4;  s4_d.l_den = l_den4;  s4_d.pd = r3_q.pd;
    s4_d.k200 = r3_q.e0 + exp_t'(200);
    s4_d.k54  = r3_q.e0 - exp_t'(54);
    s4_d.kc   = (k199 < exp_t'(-26)) ? 8'hE6 : (k199 > exp_t'(75)) ? 8'd75 : k199[7:0];
    // (xfe) kc + 24 for EF's t >= 24 / t >= 25 compares (S5): the same clamp, its in-range value
    // (e0 + 223)[7:0] from e0's low byte, so it sits beside kc (not behind it); FE = E6 + 24, 99 = 75 + 24
    s4_d.k24  = (k199 < exp_t'(-26)) ? 8'hFE : (k199 > exp_t'(75)) ? 8'd99 : (r3_q.e0[7:0] + 8'd223);
    s4_d.kb   = r3_q.e0 + exp_t'(1096);
    s4_d.sign = r3_q.sign;  s4_d.effsub = r3_q.effsub;  s4_d.sd = r3_q.sd;
  end
  generate if (Q4) begin : g_r4
    always_ff @(posedge clk) begin
      if (rst) r4_v <= 1'b0;
      else     r4_v <= r3_v;
      r4_q <= s4_d;
    end
  end else begin : g_c4
    assign r4_v = r3_v;
    assign r4_q = s4_d;
  end endgenerate

  // ================================================================== S5
  // Normalise: only the top 27 bits are kept, n[74:48].
  wire [74:0] n5 = r4_q.s << r4_q.lz;

  exp_t lz5;
  assign lz5 = exp_t'({6'd0, r4_q.lz});
  wire force5 = r4_q.sd.special;
  // (ltz) E < -126 and E < -151 as the signs of t - 1 and t - 26 (t = lz - kc = -126 - E, -76 ... 101 with kc
  // clamped to -26 ... 75, so each fits a nine-bit add of lz and ~kc and its bit 8 is the sign), and t's low five bits
  // from t5_5: t - 1 is the add keep5 / one5 already read (tle0). Before, dd5 was a 13-bit subtract and lt126 / lt151
  // two compares after it (cmb2_s6 at 100 MHz: r4_q.lz -> Add18 x5 -> LessThan30 x3 -> s5_d.tiny -> Add26 -> bnu0.v[7]
  // -> r5_q.xf.e0[7], -0.649 ns, 8 levels; cmb3_s7 / s8 the same row, -0.262 / -0.257). Exact for the clamped kc.
  wire [8:0]  tm1_5 = {2'b00, r4_q.lz} + {~r4_q.kc[7], ~r4_q.kc};               // t - 1
  wire [8:0]  t26_5 = {2'b00, r4_q.lz} + {~r4_q.kc[7], ~r4_q.kc} - 9'd25;       // t - 26
  wire [4:0]  t5_5  = r4_q.lz[4:0] - r4_q.kc[4:0];                             // t's low five bits
  wire lt126  = ~tm1_5[8];                      // E < -126 (t > 0)
  wire lt151  = ~t26_5[8];                      // E < -151 (t > 25)
  wire tiny5  = ~force5 & ~r4_q.zero & lt126;
  wire sden5  = ~r4_q.sd.ue & tiny5;          // denormalised: rounds at 2^-149
  wire far5   = sden5 & lt151;
  wire [4:0] d5 = !sden5 ? 5'd0 : far5 ? 5'd25 : t5_5;
`ifdef VERILATOR
  exp_t dd5;                                    // -126 - E, as it was formed before (the check)
  assign dd5 = lz5 - exp_t'({{5{r4_q.kc[7]}}, r4_q.kc});
  always_ff @(posedge clk)
    if (!rst && ({lt126, lt151, t5_5} != {dd5 > 0, dd5 > exp_t'(25), dd5[4:0]}))
      $fatal(1, "ltz: lt126 / lt151 / t5_5 against dd5 (lz %0d kc %h)", r4_q.lz, r4_q.kc);
`endif

  // the rounding place in z = {00, n[74:48]}: LSB at bit 3 + d
  wire [28:0] z5 = {2'b00, n5[74:48]};
  // (i5) keep and one, the rounding place as a mask and a one-hot, straight from t = lz - kc (= dd5,
  // -75 ... 101) without d5: with sden5 = en5 & (t >= 1) and d5 = min(t, 25) then, bit i = 3 + j keeps for
  // j >= d5, so keep[3 + j] = !en5 | t <= 0 | (t <= 24 & t[4:0] <= j) for j = 0 ... 24, keep[28] = 1; one[3] =
  // !sden5, one[3 + j] = sden5 & t == j for j = 1 ... 24, one[28] = en5 & t >= 25. t <= 0 and t >= 25 are the
  // signs of two adds of lz and ~kc of their own, t[4:0] a five-bit subtract, so each bit is two LUTs behind a
  // chain. Before: r4_q.lz -> Add26 (dd5) -> LessThan38 (three LUTs) -> far5 (57) -> Add27 (two) -> LessThan52 ->
  // r5_q.keep, 8 levels (f23_s3 -0.53 ns at 100 MHz). d5 and far5 stay for their other loads (rtz, x, the
  // exponent candidates, EF's fields).
  // (kept: t <= j and t == j a LUT on t[4:0] each, the 1 ... 24 window a LUT on the signs and R4's three flags,
  // each bit a LUT of those; en5 is not kept, so each LUT takes the flags themselves: a module fit with it kept
  // built it on a term shared with tiny5 and put four LUTs between r4_q.zero and r5_q.one)
  wire en5 = ~r4_q.sd.ue & ~force5 & ~r4_q.zero;
  // (xfe) t >= 25 and t >= 24 as the sign of one two-operand add of R4's lz and k24 = kc + 24 (-2 ... 99): t - 25
  // was lz + ~kc, then - 24, two chains (EF's exponents and keep / one read t >= 25 now from the one chain)
  wire [8:0]  dt25_5 = {2'b00, r4_q.lz} + {~r4_q.k24[7], ~r4_q.k24};         // lz - k24 - 1 = t - 25
  wire [8:0]  dt24_5 = {r4_q.k24[7], r4_q.k24} + {2'b11, ~r4_q.lz};          // k24 - lz - 1 = 23 - t
  wire        tge24_5 = dt24_5[8];
  wire        tle0  = tm1_5[8];
  wire        tge25 = ~dt25_5[8];
`ifdef VERILATOR
  wire [8:0]  t25_5 = {2'b00, r4_q.lz} + {~r4_q.kc[7], ~r4_q.kc} - 9'd24;       // t - 25, as it was formed before
  always_ff @(posedge clk)
    if (!rst && !$isunknown({r4_q.lz, r4_q.kc, r4_q.k24}) && {tge25, tge24_5} != {~t25_5[8], ~t25_5[8] | (t5_5 == 5'd24 && !tle0)})
      $fatal(1, "xfe: t >= 25 / t >= 24 from k24 (lz %0d kc %h k24 %h)", r4_q.lz, r4_q.kc, r4_q.k24);
`endif
  (* keep = 1 *) wire win5  = en5 & ~tle0 & ~tge25;                             // sden5 and t <= 24
  (* keep = 1 *) logic [24:0] tle5, teq5;                                       // t[4:0] <= j, t[4:0] == j
  always_comb
    for (int j = 0; j <= 24; j++) begin
      tle5[j] = (t5_5 <= 5'(j));
      teq5[j] = (t5_5 == 5'(j));
    end
  logic [28:0] keep5, one5;
  always_comb begin
    keep5 = '0;  one5 = '0;
    for (int j = 0; j <= 24; j++) begin
      keep5[3 + j] = ~en5 | tle0 | (~tge25 & tle5[j]);
      if (j != 0) one5[3 + j] = win5 & teq5[j];
    end
    keep5[28] = 1'b1;
    one5[3]   = ~en5 | tle0;
    one5[28]  = en5 & tge25;
  end
`ifdef VERILATOR
  logic [28:0] keep5_ref, one5_ref;
  always_comb
    for (int i = 0; i < 29; i++) begin
      keep5_ref[i] = (6'(i) >= 6'd3 + {1'b0, d5});
      one5_ref[i]  = (6'(i) == 6'd3 + {1'b0, d5});
    end
  always_ff @(posedge clk)
    if (!rst && (keep5 != keep5_ref || one5 != one5_ref))
      $fatal(1, "ppc_fpu_sfma: keep / one %h %h against %h %h (lz %0d kc %h d5 %0d; i5)", keep5, one5, keep5_ref, one5_ref, r4_q.lz, r4_q.kc, d5);
`endif

  // guard, sticky, LSB: a normalised result's at fixed places of n, a
  // denormalised one's from S4 (sticky: a one below V[pd], tz < pd)
  wire [7:0] tzlz = {1'b0, r4_q.tz} + {1'b0, r4_q.lz};
  wire st_n  = ~r4_q.zero & (tzlz < 8'd48);
  wire x_den = ~r4_q.zero & (exp_t'({6'd0, r4_q.tz}) < r4_q.pd);
  wire lsb5  = sden5 ? r4_q.l_den : n5[51];
  wire g5    = sden5 ? r4_q.g_den : n5[50];
  wire x5    = sden5 ? x_den : (n5[49] | n5[48] | st_n);

  // the delivered biased exponent's candidates (FMA's bnu0/1/2, bo0/1):
  // E + 1023 (+ 192 when tiny with UE=1), plus 0, 1 or 2; overflowing with
  // OE=1, E + 1023 - 192 plus 0 or 1. Wholly below the guard, E reads -151.
  // FPRF's single denormal class (FMA: delivered exponent below 897) needs no
  // compare here: with single operands an exponent-adjusted result is never
  // below 897 (a tiny product is at least 2^-298, +192 gives 917; an addend
  // that cancels it is at least 2^-149), so it is exactly a denormalised result
  // that did not round up to 2^-126.
  typedef struct packed {
    logic [10:0] v;
  } bexp_t;
  function automatic bexp_t bx_of(input exp_t v);
    bx_of.v = v[10:0];
  endfunction
  exp_t bn5, bu5, bo5, base5;
  assign bn5   = far5 ? exp_t'(872) : (r4_q.kb - lz5);
  assign bu5   = r4_q.kb + exp_t'(192) - lz5;
  assign bo5   = r4_q.kb - exp_t'(192) - lz5;
  assign base5 = (tiny5 & r4_q.sd.ue) ? bu5 : bn5;
  // bnu0/1/2 each formed from kb and lz on an add of its own, the tiny and
  // far selects last: base5 + 1 and + 2 after the selects were two carry
  // chains behind lz's compares (a D-36 round-1 uncached full build, r4_q.lz
  // into r5_q.bnu2). base5 itself is left for the check below.
  // (the constants written out, in the form the lines above use)
  exp_t bnj5 [0:2];
  // (xfe) bu_s5 one fixed cell of R4's flags and t - 1's sign (it chooses the sums EF's cells read; as
  // tiny5 & UE the map made it a second LUT behind tiny5's, probe 02:14)
  function automatic logic [63:0] bu5_mask();             // {force, zero, ue, t - 1's sign}: ~force & ~zero & ue & t >= 1
    for (int n = 0; n < 64; n++) bu5_mask[n] = !n[0] && !n[1] && n[2] && !n[3];
  endfunction
  localparam logic [63:0] BU5_M = bu5_mask();
  wire  bu_s5;
  ppc_lut6c #(.M (BU5_M)) u_bu5 (.i ({2'd0, tm1_5[8], r4_q.sd.ue, r4_q.zero, force5}), .o (bu_s5));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && !$isunknown({tm1_5, r4_q.sd.ue, r4_q.zero, force5}) && bu_s5 != (tiny5 & r4_q.sd.ue))
    $fatal(1, "xfe: bu_s5's cell");
`endif
  // (xfe) bnu0 / bnu1 without far5's constant (m0_5 / m1_5) are what EF's cells read; far5 then picks the
  // constant for the registers (bu_s5 and far5 are never both set: UE = 1 against UE = 0)
  exp_t m0_5, m1_5;
  assign m0_5 = bu_s5 ? (r4_q.kb + exp_t'(192) - lz5) : (r4_q.kb - lz5);
  assign m1_5 = bu_s5 ? (r4_q.kb + exp_t'(193) - lz5) : (r4_q.kb + exp_t'(1) - lz5);
  assign bnj5[0] = far5 ? exp_t'(872) : m0_5;
  assign bnj5[1] = far5 ? exp_t'(873) : m1_5;
  assign bnj5[2] = bu_s5 ? (r4_q.kb + exp_t'(194) - lz5) : far5 ? exp_t'(874) : (r4_q.kb + exp_t'(2) - lz5);
`ifdef VERILATOR
  always_ff @(posedge clk)
    for (int j = 0; j < 3; j++)
      if (!rst && bnj5[j] != base5 + exp_t'(j)) $fatal(1, "sfma bnu%0d against base5 + %0d", j, j);
`endif

  // EF: the result as its consumer's S1 sees it, for both outcomes of S6's rounding carry kc (with OE = UE = 0,
  // the producers EF is used for): S6's cases in its order. A special result's fraction is s[73:51] (it is not
  // shifted); with kc = 1 a result below the rounding place (rtz) is not 0, and with the rounding place at
  // d = 25 (far5, or exactly 25) the carry is c2 (bnu2)
  // (xfe) EF's exponents as fixed cells: each bit is h | s & m (e1: h | ~kill & s & m), with the case's
  // selects one cell after the compares. Before, xf.e0 / e1 took lt151 (two carry chains: t - 1, then - 25) -> far5 ->
  // three LUTs of the case (k02b's fits: r4_q.lz / kc -> r5_q.xf.e0 / e1, 67 rows, 17 deep, -41.1 ns over 4 fits,
  // L6). The case by t = lz - kc (kc clamped) and the registered flags, today's order folded:
  //   e0: force 7FF; zero 0; t <= 0: lz < k54 ? om : kb - lz; tiny, UE = 1: kb + 192 - lz;
  //       tiny, UE = 0: NI or t >= 24 (rtz: d5 >= 24 is t >= 24 there; far5 implies it) ? 0 : kb - lz
  //   e1: force 7FF; zero 0; t <= 0: lz <= k54 ? om : kb + 1 - lz; tiny, UE = 1: kb + 193 - lz;
  //       tiny, UE = 0: NI and t >= 2 (fl1: lz == k200 is t == 1) ? 0 : t >= 25 (d5 == 25) ? 874 : kb + 1 - lz
  // (at t >= 25 bnu2 is 874: far5's constant, and kb + 2 - lz at t = 25, where lz = e0 + 224 and kb = e0 + 1096).
  // Wherever a sum is taken it is m0_5 / m1_5 (kb - lz or kb + 192 - lz by bu_s5, + 1 for e1; far5 never selects).
  // ppc_sfma_xfe holds the cells; the table check covers every e0, lz 0 ... 75 and the flags (r28f/xfetab).
  // The compares, each the sign of one two-operand add of registers (no carry-in, so one chain: as compares the map
  // built the byte test as a ripple of six LUTs, probe 02:03): t >= 1 is lt126 (tm1_5); t >= 2 is lz > k200, lz - k200 - 1
  // >= 0 (exact with tiny: k200 = k199 + 1, and where k199 wraps kc is 75, so t <= 0); t >= 24 is k24 - lz - 1 < 0 and
  // t >= 25 is lz - k24 - 1 >= 0 (above, with keep / one), with k24 = kc + 24 (-2 ... 99); lz < k54 is k54 - lz - 1 >= 0
  // (R5's ovf0 reads it too), lz <= k54 is lz - k54 - 1 < 0. Fourteen bits for the thirteen-bit operands, nine for the
  // bytes: no add overflows.
  wire [13:0] dovl5  = {r4_q.k54[12], r4_q.k54} + {1'b1, ~lz5};             // k54 - lz - 1
  wire [13:0] dovle5 = {1'b0, lz5} + {~r4_q.k54[12], ~r4_q.k54};             // lz - k54 - 1
  wire [13:0] dt2_5  = {1'b0, lz5} + {~r4_q.k200[12], ~r4_q.k200};           // lz - k200 - 1
  wire ovl5    = ~dovl5[13];
  wire ovle5   = dovle5[13];
  wire tge2_5  = ~dt2_5[13];
  logic [10:0] xe0_5, xe1_5;
  ppc_sfma_xfe u_xfe (.tiny (lt126), .tge2 (tge2_5), .tge24 (tge24_5), .tge25 (tge25), .ovl (ovl5), .ovle (ovle5),
                      .force_ (force5), .zero (r4_q.zero), .ue (r4_q.sd.ue), .ni (r4_q.sd.ni),
                      .rmode (r4_q.sd.rmode), .sign (r4_q.sign),
                      .m0 (m0_5[10:0]), .m1 (m1_5[10:0]), .e0 (xe0_5), .e1 (xe1_5));
  xf_t xf_s5;
  always_comb begin
    automatic logic flip5 = r4_q.sd.negr & ~(force5 & r4_q.sd.sp_isnan);
    automatic logic zs5 = r4_q.effsub ? (r4_q.sd.rmode == 2'b11) : r4_q.sign;
    xf_s5.s  = ((~force5 & r4_q.zero) ? zs5 : r4_q.sign) ^ flip5;
    xf_s5.e0 = xe0_5;
    xf_s5.e1 = xe1_5;
    xf_s5.q  = force5 & r4_q.s[73];
    xf_s5.nz = force5 & (r4_q.s[73:51] != 23'd0);
  end
`ifdef VERILATOR
  // (xfe) today's EF exponents, every evaluation (fatal), and k24 against kc + 24
  logic [10:0] xe0_r, xe1_r;
  always_comb begin
    automatic logic rtz5   = (d5 >= 5'd24);
    automatic logic toinf5 = (r4_q.sd.rmode == 2'b00) || (r4_q.sd.rmode == 2'b10 && !r4_q.sign) ||
                             (r4_q.sd.rmode == 2'b11 && r4_q.sign);
    automatic logic [10:0] om5 = toinf5 ? 11'h7FF : 11'h47E;
    automatic logic ov0 = ~force5 & ~r4_q.zero & ~tiny5 & ~far5 & (lz5 < r4_q.k54);
    automatic logic ov1 = ~force5 & ~r4_q.zero & ~tiny5 & ~far5 & (lz5 <= r4_q.k54);
    automatic logic fl0 = r4_q.sd.ni & tiny5 & ~r4_q.sd.ue;
    automatic logic fl1 = fl0 & ~(~far5 & (lz5 == r4_q.k200));
    xe0_r = force5 ? 11'h7FF : r4_q.zero ? 11'd0 : ov0 ? om5 : (rtz5 || fl0) ? 11'd0 : bnj5[0][10:0];
    xe1_r = force5 ? 11'h7FF : r4_q.zero ? 11'd0 : ov1 ? om5 : fl1 ? 11'd0 : (d5 == 5'd25) ? bnj5[2][10:0] : bnj5[1][10:0];
  end
  always_ff @(posedge clk)
    if (!rst && !$isunknown({r4_q.lz, r4_q.kc, r4_q.k24, r4_q.k54, r4_q.k200, r4_q.kb, r4_q.zero, r4_q.sd, r4_q.sign}) &&
        (xe0_5 != xe0_r || xe1_5 != xe1_r || r4_q.k24 != r4_q.kc + 8'd24 || r4_q.lz > 7'd75 ||
         {ovl5, ovle5, tge2_5} != {lz5 < r4_q.k54, lz5 <= r4_q.k54, lz5 > r4_q.k200} || (sden5 & tge24_5) != (d5 >= 5'd24)))
      $fatal(1, "xfe: EF exponents %h %h against %h %h (lz %0d kc %h k24 %h)", xe0_5, xe1_5, xe0_r, xe1_r,
             r4_q.lz, r4_q.kc, r4_q.k24);
`endif

  typedef struct packed {
    logic [28:0] z, keep, one;
    logic        lsb, g, x, rtz;
    logic        tiny, zero, ovf0, ovf_at, den_at;
    bexp_t       bnu0, bnu1, bnu2, bo0, bo1;
    logic        sign, effsub;
    side_t       sd;
    xf_t         xf;                      // EF (S1 above)
  } r5_t;
  r5_t  s5_d, r5_q;
  logic r5_v;
  always_comb begin
    s5_d.z = z5;  s5_d.keep = keep5;  s5_d.one = one5;
    s5_d.lsb = lsb5;  s5_d.g = g5;  s5_d.x = x5 | far5;
    s5_d.rtz = sden5 & tge24_5;               // nothing kept above the rounding place (d5 >= 24; xfe: t >= 24 there)
    s5_d.tiny = tiny5;  s5_d.zero = r4_q.zero;
    s5_d.ovf0   = ~far5 & ovl5;                // (xfe) lz < k54 from its chain
    s5_d.ovf_at = ~far5 & (lz5 == r4_q.k54);
    s5_d.den_at = ~far5 & (lz5 == r4_q.k200);
    s5_d.bnu0 = bx_of(bnj5[0]);
    s5_d.bnu1 = bx_of(bnj5[1]);
    s5_d.bnu2 = bx_of(bnj5[2]);
    s5_d.bo0  = bx_of(bo5);
    s5_d.bo1  = bx_of(bo5 + exp_t'(1));
    s5_d.sign = r4_q.sign;  s5_d.effsub = r4_q.effsub;  s5_d.sd = r4_q.sd;
    s5_d.xf = xf_s5;
  end
  generate if (Q5) begin : g_r5
    always_ff @(posedge clk) begin
      if (rst) r5_v <= 1'b0;
      else     r5_v <= r4_v;
      r5_q <= s5_d;
    end
  end else begin : g_c5
    assign r5_v = r4_v;
    assign r5_q = s5_d;
  end endgenerate

  // ================================================================== S6
  side_t sd6;
  assign sd6 = r5_q.sd;
  wire spc6 = sd6.special;
  wire g6 = r5_q.g, x6 = r5_q.x, lsb6 = r5_q.lsb;
  logic inc6;
  always_comb begin
    case (sd6.rmode)
      2'b00:   inc6 = g6 & (x6 | lsb6);
      2'b01:   inc6 = 1'b0;
      2'b10:   inc6 = ~r5_q.sign & (g6 | x6);
      default: inc6 = r5_q.sign & (g6 | x6);
    endcase
    if (spc6) inc6 = 1'b0;
  end
  wire inexact6 = ~spc6 & (g6 | x6);
  wire rzero6   = ~inc6 & r5_q.rtz;

  // the kept bits masked at the adder's inputs (behind the normalise shift
  // in S5 the mask missed by 0.39 ns)
  wire [28:0] rr6 = (r5_q.z & r5_q.keep) + (inc6 ? r5_q.one : 29'd0);
  wire        c2  = rr6[28], c1 = rr6[27];
  wire [22:0] frac6 = rr6[25:3];

  // Table 3-15 defaults for a disabled overflow
  wire to_inf = (sd6.rmode == 2'b00) || (sd6.rmode == 2'b10 && !r5_q.sign) ||
                (sd6.rmode == 2'b11 && r5_q.sign);
  wire [62:0] ovf_mag = to_inf ? {11'h7FF, 52'd0} : 63'h47EF_FFFF_E000_0000;
  wire zsign = r5_q.effsub ? (sd6.rmode == 2'b11) : r5_q.sign;
  wire flip  = sd6.negr & ~(spc6 & sd6.sp_isnan);

  // The two outcomes of the rounding carry c1, side by side; c2 (a single
  // rounded up from wholly below 2^-150) only ever with c1 = 0. The add is
  // then only in front of the fraction and the final select.
  logic [63:0] res_k [2];
  logic [4:0]  cls_k [2];
  logic        ovf_k [2], ovfd_k [2];
  genvar k;
  generate for (k = 0; k < 2; k++) begin : g_fin
    wire   ovf     = ~spc6 & ~r5_q.zero & ~r5_q.tiny & (r5_q.ovf0 | (r5_q.ovf_at & (k == 1)));
    wire   ovf_dis = ovf & ~sd6.oe;
    bexp_t bsel;
    assign bsel    = (ovf & sd6.oe) ? ((k == 1) ? r5_q.bo1 : r5_q.bo0)
                                    : (c2 ? r5_q.bnu2 : (k == 1) ? r5_q.bnu1 : r5_q.bnu0);
    wire   res_den = r5_q.tiny & ~sd6.ue & ~rzero6 & ~(r5_q.den_at & (k == 1));
    wire   flush   = sd6.ni & res_den;
    wire   den_c   = r5_q.tiny & ~sd6.ue & ~(r5_q.den_at & (k == 1)) & ~(ovf & sd6.oe);
    logic [63:0] r;
    logic [4:0]  c;
    always_comb begin
      if (spc6)                 begin r = {r5_q.sign, 11'h7FF, frac6, 29'd0};
                                      c = sd6.sp_isnan ? FPRF_QNAN : FPRF_PINF; end
      else if (r5_q.zero)       begin r = {zsign, 63'd0};  c = FPRF_PZERO; end
      else if (ovf_dis)         begin r = {r5_q.sign, ovf_mag};  c = to_inf ? FPRF_PINF : FPRF_PNORM; end
      else if (rzero6 || flush) begin r = {r5_q.sign, 63'd0};  c = FPRF_PZERO; end
      else                      begin r = {r5_q.sign, bsel.v, frac6, 29'd0};
                                      c = den_c ? FPRF_PDEN : FPRF_PNORM; end
      if (flip) r[63] = ~r[63];
    end
    assign res_k[k]  = r;
    assign cls_k[k]  = c;
    assign ovf_k[k]  = ovf;
    assign ovfd_k[k] = ovf_dis;
  end endgenerate

  wire [63:0] res6 = c1 ? res_k[1] : res_k[0];
  // EF: the rounding carry, and the result's significand for a consumer's R1 (exponent not 0: not a zero,
  // not rounded to zero, not flushed)
  assign xkc6 = c1 | c2;
  assign xh6  = spc6 | ~(r5_q.zero | rzero6 | (sd6.ni & r5_q.tiny & ~sd6.ue & ~rzero6 & ~(r5_q.den_at & c1)));
  assign xm6  = res6[51:29];
  assign xf5  = r5_q.xf;
  wire [4:0]  cls6 = c1 ? cls_k[1] : cls_k[0];
  wire        ovf6 = c1 ? ovf_k[1] : ovf_k[0];
  wire        ovd6 = c1 ? ovfd_k[1] : ovfd_k[0];
  wire [4:0]  fprf6 = (cls6 == FPRF_QNAN || !res6[63]) ? cls6 :
                      (cls6 == FPRF_PINF)  ? FPRF_NINF  :
                      (cls6 == FPRF_PZERO) ? FPRF_NZERO :
                      (cls6 == FPRF_PDEN)  ? FPRF_NDEN  : FPRF_NNORM;

  wire wr6 = ~(sd6.invalid & sd6.ve);
  logic fr6, fi6;
  always_comb begin
    fr6 = inc6 & ~ovd6;
    fi6 = inexact6 | ovd6;
    if (sd6.invalid) begin fr6 = 1'b0; fi6 = 1'b0; end
  end

  assign o_valid = r5_v;
  assign o_tag   = sd6.tag;
  assign o_res   = res6;
  // (fcl) {e1, nan} of res6 from S6's kinds: the exponent is all ones for the special kind and for a disabled
  // overflow to infinity (per kc version, c1 choosing last as res6 does); a special's fraction is a NaN's payload
  // (quieted) or the default QNaN's bit exactly when sp_isnan (its FPRF is QNaN then), infinity's 0 otherwise. A normal
  // value's exponent is never 7FF here: every operand is a single value, so the scaled OE / UE exponents stay inside
  // 725 ... 1280 - 192. Checked against fcls_of(out_rsx) every cycle the port carries a result (ppc_fpu_fma)
  wire        e1_6 = spc6 | ((c1 ? ovfd_k[1] : ovfd_k[0]) & to_inf);
  assign o_ncl   = {e1_6, spc6 & sd6.sp_isnan};
  always_comb begin
    o_flags            = '0;
    o_flags.wr         = wr6;
    o_flags.frfi_we    = 1'b1;
    o_flags.fr         = fr6;
    o_flags.fi         = fi6;
    o_flags.fprf_we    = wr6;
    o_flags.fpcc_we    = 1'b0;
    o_flags.fprf       = fprf6;
    o_flags.exc.vxsnan = sd6.vxsnan;
    o_flags.exc.vximz  = sd6.vximz;
    o_flags.exc.vxisi  = sd6.vxisi;
    o_flags.exc.ox     = ovf6;
    o_flags.exc.ux     = r5_q.tiny & (sd6.ue | inexact6);
    o_flags.exc.xx     = fi6;
  end

endmodule

// (i5) the single unit's alignment shift sh and E0's choice e0s for one set of operand exponents, as
// ppc_fpu_sfma's s1f forms them: sh = ea + ec - eb - 996 (has_c) or ea - eb + 27, clamped to 0 ... 127; 0 for a
// special result or no live product (z), 127 for no addend; e0s for z and for sh below 0.
// Both forms are one: ea - eb + 27 is ea + 1023 - eb - 996, so without has_c ec is taken as 1023 (as fadds
// multiplies by 1.0). The constants go on eb, beside ea + ec, so the clamp's tests are sign bits of the second
// chain: (ea + ec) - (eb + 996) is sh itself (its sign: below 0; its low seven bits: the amount) and (ea + ec) -
// (eb + 1124) is sh - 128 (its sign: not above 127); after it one LUT, with the case ({s1, s0}: 00 sh 0, 01 127,
// 1x the clamped form) made from the exponents' tests beside the chains.
// Quartus 17 puts every add with a constant on a chain of its own (a probe of six add forms, 2026-12-05: x + y + K
// and x + y + z + 1 are two chains, x + y + z one) and a kept wire on a chain's output costs a LUT, so nothing here
// leans on a three-input chain and no chain output is kept. Module fits of ppc_fpu_sfma (2026-12-05) on the way:
// the clamp's tests as LUTs on one add put the three operands and the +1 on two chains and the tests in five LUTs;
// z -> o -> sc kept in a row put the case five LUTs behind the operand select; ea - eb's form apart cost two LUTs
// of its own before the last. Before: (ea + ec) - eb, then the compares against 996 and 1123 (two LUTs), the has_c
// select and the clamp (f23_s3 at 100 MHz: rsx_q -> Mux183 -> Add8 -> Add9 -> LessThan4 -> LessThan6 -> sh_big ->
// r1x_q.sh, 7 levels).
module ppc_fpu_sfma_sh (
  input  logic [10:0] a_e, b_e, c_e,
  input  logic        has_b, has_c,
  output logic [6:0]  sh,
  output logic        e0s
);
  wire [10:0] ce  = has_c ? c_e : 11'd1023;
  wire [12:0] u   = {2'b00, a_e} + {2'b00, ce};                         // ea + ec
  wire [12:0] bn  = {2'b00, b_e} + 13'd996;
  wire [12:0] bk  = {2'b00, b_e} + 13'd1124;
  wire [12:0] shu = u - bn;                                              // sh before the clamp
  wire [12:0] sbu = u - bk;                                              // sh - 128
  // the case from the exponents' tests (s1f's special, prod_live, add_on). (szc) No test is formed on its own:
  // z, s1 and s0 were the tests (L3, frC's L4 behind has_c's decode) -> z (L5) -> s1 / s0 (L6) -> sh (L7), the
  // map building z apart for e0s (rq33_120: ex_u.fop -> Equal1 -> always2 -> tc1 -> z -> s1 -> sh -> x_sh, ex_fs ->
  // the operand select -> tc0 (two LUTs of compare) -> z -> s0 -> sh -> q_sh; 213 rows, -155 ns on 4 fits at
  // 120 MHz). Now each exponent's two tests are six-bit partials of the select's bits (L2), three kept groups of
  // them (L3) and sh / e0s one LUT of the groups and the chains' bits (L4).
  // ea == 0 or ea == 7FF is "all eleven bits equal": bits 5:0 all equal and bits 10:5 all equal, bit 5 in both.
  // Every cell is fixed (ppc_lut6c): as kept wires the map built qa1 / qc2 / pb0h on s1f's own four-bit compares (L3),
  // g1 at L4 and g1 & ~tbk as a cell of its own before sh (L6; probe r26A_szc 10:30)
  function automatic logic [63:0] szc_mask(input int t);
    logic [5:0] v;
    for (int n = 0; n < 64; n++) begin
      v = n[5:0];
      case (t)
        0: szc_mask[n] = (v == 6'd0) || (v == 6'h3F);                        // all equal
        1: szc_mask[n] = v[5] && (v[4:0] == 5'h1F);                          // {has_b, b[10:6]} all ones
        2: szc_mask[n] = (v == 6'h3F);                                       // b[5:0] all ones
        3: szc_mask[n] = v[5] && (v[4:0] != 5'd0);                           // {has_b, b[10:6]} not 0
        4: szc_mask[n] = (v != 6'd0);                                        // b[5:0] not 0
        5: szc_mask[n] = !(v[0] && v[1]) && !(v[4] && v[2] && v[3]);          // g1 {-, has_c, qc2, qc1, qa2, qa1}
        6: szc_mask[n] = v[0] && v[1];                                       // tbk {-, -, -, -, pb1h, pb1l}
        7: szc_mask[n] = v[1] || (v[2] && v[0]);                             // tba {-, -, -, has_b, pb0h, pb0l}
        8: szc_mask[n] = v[5] && !v[4] && (!v[3] || (!v[2] && (!v[1] || v[0])));   // sh {g1, tbk, tba, shu12, sbu12, shu[i]}
        default: szc_mask[n] = !v[5] || v[4] || (v[3] && v[2]);              // e0s {g1, tbk, tba, shu12, -, -}
      endcase
    end
  endfunction
  localparam logic [63:0] SZ_EQ = szc_mask(0), SZ_1H = szc_mask(1), SZ_1L = szc_mask(2), SZ_0H = szc_mask(3),
                          SZ_0L = szc_mask(4), SZ_G1 = szc_mask(5), SZ_BK = szc_mask(6), SZ_BA = szc_mask(7),
                          SZ_SH = szc_mask(8), SZ_E0 = szc_mask(9);
  wire qa1, qa2, qc1, qc2, pb1h, pb1l, pb0h, pb0l, g1, tbk, tba;
  ppc_lut6c #(.M (SZ_EQ)) u_qa1 (.i (a_e[5:0]),  .o (qa1));
  ppc_lut6c #(.M (SZ_EQ)) u_qa2 (.i (a_e[10:5]), .o (qa2));
  ppc_lut6c #(.M (SZ_EQ)) u_qc1 (.i (c_e[5:0]),  .o (qc1));
  ppc_lut6c #(.M (SZ_EQ)) u_qc2 (.i (c_e[10:5]), .o (qc2));
  ppc_lut6c #(.M (SZ_1H)) u_b1h (.i ({has_b, b_e[10:6]}), .o (pb1h));
  ppc_lut6c #(.M (SZ_1L)) u_b1l (.i (b_e[5:0]), .o (pb1l));
  ppc_lut6c #(.M (SZ_0H)) u_b0h (.i ({has_b, b_e[10:6]}), .o (pb0h));
  ppc_lut6c #(.M (SZ_0L)) u_b0l (.i (b_e[5:0]), .o (pb0l));
  // g1: no frA / frC case (!(ta1 | ta0 | tc1 | tc0)); tbk: tb1 (frB all ones, read); tba: tad (an addend)
  ppc_lut6c #(.M (SZ_G1)) u_g1  (.i ({1'b0, has_c, qc2, qc1, qa2, qa1}), .o (g1));
  ppc_lut6c #(.M (SZ_BK)) u_bk  (.i ({4'd0, pb1h, pb1l}), .o (tbk));
  ppc_lut6c #(.M (SZ_BA)) u_ba  (.i ({3'd0, has_b, pb0h, pb0l}), .o (tba));
  // z = ~g1 | tbk; s1 = ~z & tba; s0 = ~z & ~tba: sh[i] = g1 & ~tbk & (~tba | (~shu12 & (~sbu12 | shu[i]))), e0s = ~g1 |
  // tbk | (tba & shu12)
  genvar gs;
  generate for (gs = 0; gs < 7; gs++) begin : g_sh
    ppc_lut6c #(.M (SZ_SH)) u_sh (.i ({g1, tbk, tba, shu[12], sbu[12], shu[gs]}), .o (sh[gs]));
  end endgenerate
  ppc_lut6c #(.M (SZ_E0)) u_e0 (.i ({g1, tbk, tba, shu[12], 2'd0}), .o (e0s));
`ifdef VERILATOR
  // (szc) the tests as they were, against the groups, every evaluation
  wire ta1 = (a_e == 11'h7FF), tc1 = has_c & (c_e == 11'h7FF), tb1 = has_b & (b_e == 11'h7FF);
  wire ta0 = (a_e == 11'd0), tc0 = has_c & (c_e == 11'd0), tad = has_b & (b_e != 11'd0);
  wire zr = ta1 | tc1 | tb1 | ta0 | tc0;
  wire s1r = ~zr & tad, s0r = ~zr & ~tad;
  logic [6:0] shr;
  always_comb for (int i = 0; i < 7; i++) shr[i] = s1r ? (~shu[12] & (~sbu[12] | shu[i])) : s0r;
  wire e0sr = zr | (s1r & shu[12]);
  always_comb if (g1 != ~(ta1 | ta0 | tc1 | tc0) || tbk != tb1 || tba != tad || sh != shr || e0s != e0sr)
    if (!$isunknown({a_e, b_e, c_e, has_b, has_c})) $fatal(1, "szc: the shift case's groups");
`endif
endmodule

// (xfe) the single unit's EF exponent fields as fixed cells. Inputs: the compares of t = lz - kc (tiny is
// t >= 1) and of lz against k54, R4's flags, and the two sums m0 (kb - lz, or kb + 192 - lz with UE = 1 and tiny) and m1
// (the same + 1). Register terms (one cell of R4's flags each): nfz = ~force & ~zero; rn = nfz & ~UE & ~NI; nu = nfz &
// ~UE; kq = nfz & ~UE & NI; nt = nfz & toinf. Selects (one cell after the compares):
//   s0 = nfz & ~tiny & ~ovl | tiny & (nfz & UE | rn & ~tge24);  s1 = nfz & ~tiny & ~ovle | tiny & (nfz & UE | nu & ~tge25);
//   kill = kq & tiny & tge2;  h = force | n & ~tiny & ov (n = nfz where om's bit is 1, nt where it is toinf), e1's h also
//   | rn & tiny & tge25 where 874 has the bit (nfz & UE is nfz & ~nu).
// Bit b: e0 = h | s0 & m0[b]; e1 = h | ~kill & s1 & m1[b]. om = toinf ? 7FF : 47E.
module ppc_sfma_xfe (
  input  logic        tiny, tge2, tge24, tge25, ovl, ovle,
  input  logic        force_, zero, ue, ni, sign,
  input  logic [1:0]  rmode,
  input  logic [10:0] m0, m1,
  output logic [10:0] e0, e1
);
  function automatic logic [63:0] xfe_mask(input int t);
    logic [5:0] v;
    for (int n = 0; n < 64; n++) begin
      v = n[5:0];
      case (t)
        0: xfe_mask[n] = !v[0] && !v[1];                                         // nfz {force, zero}
        1: xfe_mask[n] = !v[0] && !v[1] && !v[2] && !v[3];                       // rn {force, zero, ue, ni}
        2: xfe_mask[n] = !v[0] && !v[1] && !v[2];                                // nu {force, zero, ue}
        3: xfe_mask[n] = !v[0] && !v[1] && !v[2] && v[3];                        // kq {force, zero, ue, ni}
        4: xfe_mask[n] = !v[0] && !v[1] && ((!v[2] && !v[3]) || (v[2] && !v[3] && !v[4]) || (v[2] && v[3] && v[4]));
                                                                                 // nt {force, zero, rmode[1], rmode[0], sign}
        5: xfe_mask[n] = (v[0] && !v[3] && !v[4]) || (v[3] && ((v[0] && !v[1]) || (v[2] && !v[5])));
                                                                                 // s0 {nfz, nu, rn, tiny, ovl, tge24}
        6: xfe_mask[n] = (v[0] && !v[2] && !v[3]) || (v[2] && ((v[0] && !v[1]) || (v[1] && !v[4])));
                                                                                 // s1 {nfz, nu, tiny, ovle, tge25}
        7: xfe_mask[n] = v[0] || (v[1] && !v[2] && v[3]);                        // h {force, nfz / nt, tiny, ov}
        8: xfe_mask[n] = v[0] && v[1] && v[2];                                   // kill {kq, tiny, tge2}
        9: xfe_mask[n] = v[0] || (v[1] && !v[3] && v[5]) || (v[2] && v[3] && v[4]);
                                                                                 // h {force, nfz / nt, rn, tiny, tge25, ovle}
        10: xfe_mask[n] = v[0] || (v[1] && v[2]);                                // e0 {h, s0, m0[b]}
        default: xfe_mask[n] = v[1] || (!v[0] && v[2] && v[3]);                  // e1 {kill, h, s1, m1[b]}
      endcase
    end
  endfunction
  localparam logic [63:0] XM_NFZ = xfe_mask(0), XM_RN = xfe_mask(1), XM_NU = xfe_mask(2), XM_KQ = xfe_mask(3),
                          XM_NT = xfe_mask(4), XM_S0 = xfe_mask(5), XM_S1 = xfe_mask(6), XM_H = xfe_mask(7),
                          XM_KL = xfe_mask(8), XM_HC = xfe_mask(9), XM_F0 = xfe_mask(10), XM_F1 = xfe_mask(11);
  // om's bits that are toinf (0, 7, 8, 9; the others 1) and 874's ones (1, 3, 5, 6, 8, 9)
  localparam logic [10:0] OMT = 11'b01110000001, C874 = 11'b01101101010;
  wire nfz, rn, nu, kq, nt, s0, s1, kill, h01, h0t, h11, h1t, h1c1, h1ct;
  ppc_lut6c #(.M (XM_NFZ)) u_nfz (.i ({4'd0, zero, force_}), .o (nfz));
  ppc_lut6c #(.M (XM_RN))  u_rn  (.i ({2'd0, ni, ue, zero, force_}), .o (rn));
  ppc_lut6c #(.M (XM_NU))  u_nu  (.i ({3'd0, ue, zero, force_}), .o (nu));
  ppc_lut6c #(.M (XM_KQ))  u_kq  (.i ({2'd0, ni, ue, zero, force_}), .o (kq));
  ppc_lut6c #(.M (XM_NT))  u_nt  (.i ({1'd0, sign, rmode[0], rmode[1], zero, force_}), .o (nt));
  ppc_lut6c #(.M (XM_S0))  u_s0  (.i ({tge24, ovl, tiny, rn, nu, nfz}), .o (s0));
  ppc_lut6c #(.M (XM_S1))  u_s1  (.i ({1'd0, tge25, ovle, tiny, nu, nfz}), .o (s1));
  ppc_lut6c #(.M (XM_KL))  u_kl  (.i ({3'd0, tge2, tiny, kq}), .o (kill));
  ppc_lut6c #(.M (XM_H))   u_h01 (.i ({2'd0, ovl, tiny, nfz, force_}), .o (h01));
  ppc_lut6c #(.M (XM_H))   u_h0t (.i ({2'd0, ovl, tiny, nt, force_}), .o (h0t));
  ppc_lut6c #(.M (XM_H))   u_h11 (.i ({2'd0, ovle, tiny, nfz, force_}), .o (h11));
  ppc_lut6c #(.M (XM_H))   u_h1t (.i ({2'd0, ovle, tiny, nt, force_}), .o (h1t));
  ppc_lut6c #(.M (XM_HC))  u_hc1 (.i ({ovle, tge25, tiny, rn, nfz, force_}), .o (h1c1));
  ppc_lut6c #(.M (XM_HC))  u_hct (.i ({ovle, tge25, tiny, rn, nt, force_}), .o (h1ct));
  genvar b;
  generate for (b = 0; b < 11; b++) begin : g_b
    localparam bit T = OMT[b], C = C874[b];
    wire h0 = T ? h0t : h01;
    wire h1 = C ? (T ? h1ct : h1c1) : (T ? h1t : h11);
    ppc_lut6c #(.M (XM_F0)) u_e0 (.i ({3'd0, m0[b], s0, h0}), .o (e0[b]));
    ppc_lut6c #(.M (XM_F1)) u_e1 (.i ({2'd0, m1[b], s1, h1, kill}), .o (e1[b]));
  end endgenerate
endmodule
