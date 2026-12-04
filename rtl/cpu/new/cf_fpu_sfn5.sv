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
// cpu-func: a copy of cpu-rebuild/proto/fpas/ppc_fpu_sfn5.sv with the module named cf_fpu_sfn5; nothing else is changed.
// cf_fpu_units uses it with Q0 = 0 (seven stages).
//
// PowerPC 603e single-precision multiply-add path rebuilt for 140 MHz (study R202): the ops and results of
// ppc_fpu_sfma (fadds, fsubs, fmuls, fmadds, fmsubs, fnmadds, fnmsubs with every operand held exactly in
// single), bit for bit, in 8 stages (7 with Q0 = 0) with the double unit's output register the last. The same
// construction as ppc_fpu_sfma (the exact product and the aligned addend added in the 75-bit window, the
// leading-zero count, the normalise, one rounding [PEM 3.3.5, D.2]; see its header for the window, the
// anchors and the tiny / overflow cases); what differs is where the work sits:
//  - S1 makes the alignment's first mux levels (PL = 2: two, by the amount's low four bits; PL = 1: one, by its
//    low two, as plain logic) beside the exponent sums, which are a 3:2 compression of ea, ec' and ~eb and one add
//    with the constant folded (ec' is 1.0's exponent for fadds / fsubs); S2 makes the rest (two or three levels);
//    S1 registers each operand's class bits, S2 forms the special cases, the clamps and the signs from them;
//  - the addend's sticky is a compare of frB's trailing-zero count (S1) against the amount (S2), not a mask;
//  - a special result (a NaN operand's payload quieted, an infinity, the default QNaN) does not ride the
//    datapath: S2 forms its sign and fraction and they travel to S7, which chooses them first;
//  - S3's adds by carry select (the product spans V[48:1]); S4's counts on T1 and T2 apart, chosen last;
//  - the normalise is two stages: S5 the shift by the count's 16s and the range tests and exponent candidates,
//    S6 the rest of the shift, the rounding place's masks (from S5's registered d), the guard, sticky and LSB,
//    the kept bits masked and the rounding carry's lookahead, which S7's selects take instead of the add's top;
//  - no early forward (the consumer of a single result takes it from the output register: R202).
// Stages (LS = 7 + Q0; R1 ... R6 and the output register):
//   S0  (Q0) the operands registered
//   S1  operand classes, exponent sums, the alignment's first levels, frB's trailing zeros, DSP inputs -> R1
//   S2  24 x 24 product (DSP); special cases, clamps, the rest of the alignment and its sticky; E0, signs,
//       the special value                                                                    -> R2
//   S3  P +- addend and addend - P                                                         -> R3
//   S4  select; leading / trailing zeros; a tiny result's guard and LSB; the anchors' constants -> R4
//   S5  shift by the count's 16s; range tests, d, exponent candidates, sticky tests        -> R5
//   S6  shift by the count's low four bits; masks; guard, sticky, LSB; kept bits; carry lookahead -> R6
//   S7  round, exponent, overflow, defaults, NaN / inf / zero, flags                        -> output register

(* altera_attribute = "-name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
module cf_fpu_sfn5
  import ppc_fpu_pkg::*;
#(
  parameter int TAGW = 6,
  parameter bit Q0   = 1'b1,          // the input register stage (LS 8; 0: LS 7, which does not close 140 alone)
  parameter int PL   = 1,             // the alignment's mux levels made in S1 (1 or 2: 2 is slower)
  parameter bit AS   = 1'b1,          // (sfn5) the amount as two adds from the exponents, the op's choice after them
  parameter bit KC   = 1'b1,          // (sfn5) S4's clamped anchor kc made in S3 (its add and both range tests), chosen in S4
  parameter bit GR   = 1'b1,          // (sfn5) S4's first group with a one found on T1 and on T2 apart, the sign's choice last
  parameter bit SR   = 1'b1,          // (sfn5) S7 restructured: the rounding mode's two cases from S6, both fractions made, the special last
  parameter bit SK   = 1'b1,          // (sfn5) S6's masks made for the count's own place from R5's dd, the tiny / far tests choosing last
  parameter bit GT   = 1'b1           // (sfn5) S5's dd > 0 / dd > 25 for every group's count in parallel, the group choosing last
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

  // the finished result, combinational from R6: into the output register
  output logic            o_valid,
  output logic [TAGW-1:0] o_tag,
  output logic [63:0]     o_res,
  output fpu_flags_t      o_flags
);

  localparam int EW = 13;
  typedef logic signed [EW-1:0] exp_t;
  localparam int BQW = (PL == 2) ? 39 : 27;          // the pre-shifted addend's width

  typedef struct packed {
    logic [TAGW-1:0] tag;
    logic            negr, special, sp_isnan;
    logic [1:0]      rmode;
    logic            ve, oe, ue, ni;
    logic            invalid;
    logic            vxsnan, vximz, vxisi;
  } side_t;

  // the special result from S2 on: its sign and fraction
  typedef struct packed {
    logic        s;
    logic [22:0] f;
  } spr_t;

  // ================================================================== S0
  // per operand: exponent 0, exponent all ones, fraction 0, fraction bit 22 (quiet), sign
  typedef struct packed {
    logic e0, e1, fz, q, s;
  } cls_t;
  // what S1 starts from: with Q0 a register (the operands' fields, the op's decode, the class bits, frB's trailing
  // zeros and the amount's 3:2 compression formed in front of it), else the same, combinational
  typedef struct packed {
    logic [10:0]     ae, be, xc;          // ea, eb, ec' (1.0's exponent 3FF for fadds / fsubs)
    logic [10:0]     ce;                  // (sfn5) ec as it is, for the amount's add with frC
    logic [22:0]     fa, fb, fc;
    cls_t            ca, cb, cc;
    logic            sp, nl, bz;          // special; no live product (a zero factor, when not special); frB an addend
    logic            has_b, has_c, subb, negr;
    logic [12:0]     s3, c3;              // ea + ec' + ~eb as a sum and a carry vector
    logic [4:0]      tzb;                 // frB's trailing zeros
    logic [7:0]      ctl;
    logic [TAGW-1:0] tag;
  } s0_t;
  s0_t  s0_d, i_s;
  logic i_v;
  // frB's trailing zeros (S2's sticky), a balanced tree on {1, fraction} reversed (a zero frB's is not read)
  logic [23:0] brv0;
  logic [4:0]  tzb0;
  always_comb for (int j = 0; j < 24; j++) brv0[j] = (j == 0) ? 1'b1 : in_b[52 - j];
  ppc_fpu_lzc #(.W(24)) u_tzb (.clk (clk), .x (brv0), .n (tzb0));
  always_comb begin
    logic has_b, has_c, subb, negr;
    logic [10:0] a_e, b_e, c_e;
    logic [12:0] xa, xc, xb;
    has_b = 1'b1; has_c = 1'b1; subb = 1'b0; negr = 1'b0;
    case (in_op)
      FMA_ADD:   has_c = 1'b0;
      FMA_SUB:   begin has_c = 1'b0; subb = 1'b1; end
      FMA_MUL:   has_b = 1'b0;
      FMA_MSUB:  subb = 1'b1;
      FMA_NMADD: negr = 1'b1;
      FMA_NMSUB: begin negr = 1'b1; subb = 1'b1; end
      default:   ;
    endcase
    a_e = in_a[62:52]; b_e = in_b[62:52]; c_e = in_c[62:52];
    s0_d.ae = a_e;  s0_d.be = b_e;  s0_d.xc = has_c ? c_e : 11'h3FF;  s0_d.ce = c_e;
    s0_d.fa = in_a[51:29];  s0_d.fb = in_b[51:29];  s0_d.fc = in_c[51:29];
    s0_d.ca.e0 = (a_e == 11'd0);  s0_d.ca.e1 = (a_e == 11'h7FF);  s0_d.ca.fz = (in_a[51:29] == 23'd0);
    s0_d.ca.q = in_a[51];  s0_d.ca.s = in_a[63];
    s0_d.cb.e0 = (b_e == 11'd0);  s0_d.cb.e1 = (b_e == 11'h7FF);  s0_d.cb.fz = (in_b[51:29] == 23'd0);
    s0_d.cb.q = in_b[51];  s0_d.cb.s = in_b[63];
    s0_d.cc.e0 = (c_e == 11'd0);  s0_d.cc.e1 = (c_e == 11'h7FF);  s0_d.cc.fz = (in_c[51:29] == 23'd0);
    s0_d.cc.q = in_c[51];  s0_d.cc.s = in_c[63];
    s0_d.sp = (a_e == 11'h7FF) | (has_c & (c_e == 11'h7FF)) | (has_b & (b_e == 11'h7FF));
    s0_d.nl = (a_e == 11'd0) | (has_c & (c_e == 11'd0));
    s0_d.bz = has_b & (b_e != 11'd0);
    s0_d.has_b = has_b;  s0_d.has_c = has_c;  s0_d.subb = subb;  s0_d.negr = negr;
    // ea + ec' - eb - 996 (= the amount sh, ea + ec - eb + 27 unbiased) is S1's one add of this 3:2 compression
    // of ea, ec' and ~eb with the constant (+1 for -eb folded)
    xa = {2'b00, a_e};  xc = {2'b00, has_c ? c_e : 11'h3FF};  xb = ~{2'b00, b_e};
    s0_d.s3 = xa ^ xc ^ xb;
    s0_d.c3 = {(xa[11:0] & xc[11:0]) | (xa[11:0] & xb[11:0]) | (xc[11:0] & xb[11:0]), 1'b0};
    s0_d.tzb = tzb0;
    s0_d.ctl = in_ctl;  s0_d.tag = in_tag;
  end
  generate if (Q0) begin : g_r0
    always_ff @(posedge clk) begin
      if (rst) i_v <= 1'b0;
      else     i_v <= in_valid;
      i_s <= s0_d;
    end
  end else begin : g_c0
    assign i_v = in_valid;
    assign i_s = s0_d;
  end endgenerate

  // ================================================================== S1
  typedef struct packed {
    logic [23:0]    ma, mc;               // the multiplier's inputs (DSP input registers: not preserved)
  } r1m_t;
  typedef struct packed {
    logic [23:0]    b;                    // frB as the addend (0 for fmuls or a zero), for S2's unshifted case
    logic [BQW-1:0] bq;                   // {1, frB's fraction} moved down by the amount's low 2 x PL bits
    logic [6:0]     sh;                   // the amount's bits 6:0 (bits below 2 x PL are in bq)
    logic [5:0]     shh;                  // its bits 12:7 (S2: below 0, above 127)
    logic [4:0]     tzb;                  // frB's trailing zeros
    exp_t           e0p, e0b;
    cls_t           ca, cb, cc;
    logic           sp, nl, bz;
    logic           has_b, has_c, subb;
    logic [22:0]    fa, fc;               // frA's and frC's fractions (a NaN's payload)
    side_t          sd;                   // (special ... vxisi: formed in S2)
  } r1_t;

  r1_t  s1_d;
  r1m_t s1_m;
  always_comb begin
    logic [12:0] shr, ep0, e0b;
    logic [3:0] slo;
    logic [23:0] bu;
    // (sfn5, AS) the amount made twice from the exponents themselves, with frC's exponent and with 1.0's, and the op's
    // choice (has_c) last: r_op -> the decode -> ec' -> the 3:2 -> the add -> the amount's top bits was the single
    // unit's most frequent failing path as an island at 135 (seven fits of ten, to -0.44; NOTES 186). The 3:2 form
    // (s3, c3) stays for the amount's low bits (slo) and the checks.
    if (AS) begin
      logic [12:0] shr_c, shr_1;
`ifdef AS_BREAK
      shr_1 = {2'b00, i_s.ae} + ~{2'b00, i_s.be} + 13'd29;                // (planted: the constant one too many)
`else
      shr_1 = {2'b00, i_s.ae} + ~{2'b00, i_s.be} + 13'd28;                // ea + 3FF - eb - 996 + 1 - 8192
`endif
`ifdef AS2_BREAK
      shr_c = {2'b00, i_s.ae} + {2'b00, i_s.ce} + ~{2'b00, i_s.be} + 13'd7325;          // (planted: the top bits 128 too many)
`else
      shr_c = {2'b00, i_s.ae} + {2'b00, i_s.ce} + ~{2'b00, i_s.be} + 13'd7197;
`endif
      shr = i_s.has_c ? shr_c : shr_1;
    end else
      shr = i_s.s3 + i_s.c3 + 13'd7197;             // - 996 + 1
    ep0 = {2'b00, i_s.ae} + {2'b00, i_s.xc} + 13'd6100;   // ea + ec' - 2092 = E0 for a product anchor (ea + ec - 46)
    e0b = {2'b00, i_s.be} + 13'd7096;             // eb - 1096 (eb - 73)
    // shr's low bits on their own: bit 0 ~s3[0], bit 1 s3[1] ^ c3[1] ^ s3[0] (no carry chain), bits 3:2 a short add
    slo = i_s.s3[3:0] + i_s.c3[3:0] + 4'd13;
    slo[1:0] = {i_s.s3[1] ^ i_s.c3[1] ^ i_s.s3[0], ~i_s.s3[0]};
    // the pre-shift takes {1, fraction} whatever frB is: S2 discards it for a zero frB or none (zero2, raw2)
    bu = {1'b1, i_s.fb};
    if (PL == 2) s1_d.bq = BQW'({bu, 15'd0} >> slo);
    else         s1_d.bq = BQW'({bu, 3'd0} >> slo[1:0]);
    s1_d.b   = {24{i_s.bz}} & bu;
    s1_d.sh  = shr[6:0];
    s1_d.shh = shr[12:7];
    s1_d.tzb = i_s.tzb;
    s1_d.e0p = exp_t'(ep0);
    s1_d.e0b = exp_t'(e0b);
    s1_d.ca = i_s.ca;  s1_d.cb = i_s.cb;  s1_d.cc = i_s.cc;
    s1_d.sp = i_s.sp;  s1_d.nl = i_s.nl;  s1_d.bz = i_s.bz;
    s1_d.has_b = i_s.has_b;  s1_d.has_c = i_s.has_c;  s1_d.subb = i_s.subb;
    s1_d.fa = i_s.fa;  s1_d.fc = i_s.fc;
    // the multiplier's inputs ungated: S3 takes the product only where it is live (pon)
    s1_m.ma = {1'b1, i_s.fa};
    s1_m.mc = i_s.has_c ? {1'b1, i_s.fc} : 24'h80_0000;
    s1_d.sd.tag      = i_s.tag;
    s1_d.sd.negr     = i_s.negr;
    s1_d.sd.rmode    = i_s.ctl[1:0];
    s1_d.sd.ve       = i_s.ctl[7];
    s1_d.sd.oe       = i_s.ctl[6];
    s1_d.sd.ue       = i_s.ctl[5];
    s1_d.sd.ni       = i_s.ctl[2];
    {s1_d.sd.special, s1_d.sd.sp_isnan, s1_d.sd.invalid, s1_d.sd.vxsnan, s1_d.sd.vximz, s1_d.sd.vxisi} = '0;
  end
  // R1 kept where it is (preserve): as ppc_fpu_sfma's, Quartus would merge it with the double unit's operand
  // register; the multiplier's inputs apart, so they can be the DSP's own registers
  (* preserve *) r1_t r1_q;
  logic r1_v;
  always_ff @(posedge clk) begin
    if (rst) r1_v <= 1'b0;
    else     r1_v <= i_v;
    r1_q  <= s1_d;
  end

  // ================================================================== S2
  // the product, at R2 either way: Q0 = 0, the DSP's input registers are R1's and its output register R2; Q0 = 1,
  // the DSP takes the operands as S0 registers them (its input registers), its output register is at R1 and R2
  // a register of the fabric's, so S3's add does not start with the route out of the DSP
  logic [47:0] p2_q;
  generate if (!Q0) begin : g_m1
    r1m_t r1m_q;
    (* multstyle = "dsp" *) logic [47:0] pm;
    always_ff @(posedge clk) begin
      r1m_q <= s1_m;
      pm    <= r1m_q.ma * r1m_q.mc;
    end
    assign p2_q = pm;
  end else begin : g_m0
    logic [23:0] dma, dmc;
    (* multstyle = "dsp" *) logic [47:0] pm;
    (* preserve *) logic [47:0] pf;
    always_ff @(posedge clk) begin
      dma <= {1'b1, in_a[51:29]};
      dmc <= (in_op == FMA_ADD || in_op == FMA_SUB) ? 24'h80_0000 : {1'b1, in_c[51:29]};
      pm  <= dma * dmc;
      pf  <= pm;
    end
    assign p2_q = pf;
  end endgenerate

  // the classes, special operands [PEM 3.3.1.7, D-4], as ppc_fpu_sfma's S1 (from S1's per-operand bits)
  wire hb2 = r1_q.has_b, hc2 = r1_q.has_c;
  wire a_inf = r1_q.ca.e1 & r1_q.ca.fz, a_nan = r1_q.ca.e1 & ~r1_q.ca.fz, a_snan = a_nan & ~r1_q.ca.q;
  wire b_inf = r1_q.cb.e1 & r1_q.cb.fz, b_nan = r1_q.cb.e1 & ~r1_q.cb.fz, b_snan = b_nan & ~r1_q.cb.q;
  wire c_zero = hc2 & r1_q.cc.e0, c_inf = hc2 & r1_q.cc.e1 & r1_q.cc.fz, c_nan = hc2 & r1_q.cc.e1 & ~r1_q.cc.fz;
  wire c_snan = c_nan & ~r1_q.cc.q;
  wire a_zero = r1_q.ca.e0, b_zero = r1_q.cb.e0;
  wire a_s = r1_q.ca.s, b_s = r1_q.cb.s, c_s = hc2 & r1_q.cc.s;
  wire pb_nan  = hb2 & b_nan;
  wire nan_any = a_nan | pb_nan | c_nan;
  wire vxsnan  = a_snan | (hb2 & b_snan) | c_snan;
  wire sp_     = a_s ^ c_s;
  wire sbe     = b_s ^ r1_q.subb;
  wire imz     = hc2 & ~a_nan & ~c_nan & ((a_inf & c_zero) | (a_zero & c_inf));
  wire pinf    = (a_inf | c_inf) & ~a_nan & ~c_nan & ~imz;
  wire isi     = hb2 & pinf & b_inf & (sp_ != sbe);
  wire special = r1_q.ca.e1 | (hc2 & r1_q.cc.e1) | (hb2 & r1_q.cb.e1);
  wire sp_isnan = nan_any | imz | isi;
  wire prod_live = ~r1_q.sp & ~r1_q.nl;
  wire add_on    = r1_q.sp | r1_q.bz;

  // the clamps from the amount's high bits: below 0 (raw: the addend unshifted, E0 from it), above 127 (none in the
  // window); a special result, or no live product, takes the raw case as ppc_fpu_sfma's sh = 0
  wire neg2  = r1_q.shh[5];
  wire big2  = ~neg2 & (|r1_q.shh[4:0]);
  wire raw2  = r1_q.sp | r1_q.nl | (r1_q.bz & neg2);
  wire zero2 = ~r1_q.sp & ~r1_q.nl & ~(r1_q.bz & neg2) & (~r1_q.bz | big2);
  // the rest of the alignment: V[74:1] = {b, 50'd0} >> sh, from bq = {b, 15'd0} >> sh[3:0] (PL = 2) or
  // {b, 3'd0} >> sh[1:0] (PL = 1); the bits shifted out below V[1] are the sticky's
  logic [73:0] w2, al2;
  always_comb begin
    logic [73:0] w0, w1;
    w0 = (PL == 2) ? {r1_q.bq, 35'd0} : {r1_q.bq, 47'd0};
    if (PL == 1)
      w0 = r1_q.sh[3:2] == 2'd0 ? w0 : r1_q.sh[3:2] == 2'd1 ? w0 >> 4 : r1_q.sh[3:2] == 2'd2 ? w0 >> 8 : w0 >> 12;
    w1 = r1_q.sh[5:4] == 2'd0 ? w0 : r1_q.sh[5:4] == 2'd1 ? w0 >> 16 : r1_q.sh[5:4] == 2'd2 ? w0 >> 32 : w0 >> 48;
    w2 = r1_q.sh[6] ? w1 >> 64 : w1;
    al2 = raw2 ? {r1_q.b, 50'd0} : zero2 ? 74'd0 : w2;
  end
  // sticky: a one of frB at a place j <= sh - 51, i.e. its lowest one there (sh is 0 ... 127 where it is read:
  // sh - tzb - 51 is -74 ... 127)
  wire [7:0] stc2 = {1'b0, r1_q.sh} - {3'b000, r1_q.tzb} - 8'd51;
  wire st2 = ~raw2 & r1_q.bz & (zero2 | ~stc2[7]);

  // the special result (S7 chooses it first): a NaN operand's payload quieted (frA's, frB's, frC's in that
  // order), else infinity (fraction 0) or the default QNaN (its quiet bit)
  wire [22:0] nf2 = a_nan ? r1_q.fa : pb_nan ? r1_q.b[22:0] : r1_q.fc;
  logic sp_sign2;
  always_comb begin
    if (a_nan)              sp_sign2 = a_s;
    else if (pb_nan)        sp_sign2 = b_s;
    else if (c_nan)         sp_sign2 = c_s;
    else if (imz | isi)     sp_sign2 = 1'b0;
    else if (pinf)          sp_sign2 = sp_;
    else                    sp_sign2 = sbe;
  end
  // the product's and the addend's signs and the effective operation (a special op's are not read)
  wire r_sb2 = hb2 ? sbe : sp_;
  wire effs2 = ~special & hb2 & (sp_ ^ sbe);

  typedef struct packed {
    logic [74:0] al;
    exp_t        e0;
    logic        pon, sp, sb, effsub;
    spr_t        spr;
    side_t       sd;
  } r2_t;
  r2_t  r2_q;
  logic r2_v;
  always_ff @(posedge clk) begin
    if (rst) r2_v <= 1'b0;
    else     r2_v <= r1_v;
    r2_q.al     <= {al2, st2};
    r2_q.e0     <= raw2 ? r1_q.e0b : r1_q.e0p;      // E0 = eb - 73 for a special, no live product, the addend above
    r2_q.pon    <= prod_live;
    r2_q.sp     <= sp_;
    r2_q.sb     <= r_sb2;
    r2_q.effsub <= effs2;
    r2_q.spr.s  <= sp_sign2;
    r2_q.spr.f  <= nan_any ? (nf2 | (23'd1 << 22)) : {sp_isnan, 22'd0};
    r2_q.sd     <= r1_q.sd;
    r2_q.sd.special  <= special;
    r2_q.sd.sp_isnan <= sp_isnan;
    r2_q.sd.invalid  <= vxsnan | imz | isi;
    r2_q.sd.vxsnan   <= vxsnan;
    r2_q.sd.vximz    <= imz;
    r2_q.sd.vxisi    <= isi;
  end

  // ================================================================== S3
  // T1 = P +- addend, T2 = addend - P (used when T1 < 0), as ppc_fpu_sfma's, by carry select: the product spans
  // V[48:1], so bits 75:49 are the addend's alone plus the carry out of bit 48 (T1: +0 / +1; T2: -1 / +0)
  wire [48:0] pl3 = {r2_q.pon ? p2_q : 48'd0, 1'b0};
  wire [75:0] aw  = {1'b0, r2_q.al};
  wire [75:0] ax  = r2_q.effsub ? ~aw : aw;
  // (the carry-in through a low bit of its own: one chain each, not a second add behind the first)
  wire [50:0] t1w = {1'b0, pl3, r2_q.effsub} + {1'b0, ax[48:0], r2_q.effsub};
  wire [50:0] t2w = {1'b0, aw[48:0], 1'b1} + {1'b0, ~pl3, 1'b1};
  wire [49:0] t1l = t1w[50:1], t2l = t2w[50:1];
  wire [26:0] t1h0 = ax[75:49], t1h1 = ax[75:49] + 27'd1;
  wire [26:0] t2h0 = aw[75:49] - 27'd1, t2h1 = aw[75:49];
  wire [75:0] t1  = {t1l[49] ? t1h1 : t1h0, t1l[48:0]};
  wire [75:0] t2  = {t2l[49] ? t2h1 : t2h0, t2l[48:0]};
  wire        neg3 = r2_q.effsub & t1[75];
  exp_t pd3;
  assign pd3 = exp_t'(-149) - r2_q.e0;

  typedef struct packed {
    logic [74:0] t1, t2;
    logic        neg;
    exp_t        e0, pd;
    logic        sign, effsub;
    spr_t        spr;
    side_t       sd;
  } r3_t;
  r3_t  r3_q;
  logic r3_v;
  (* preserve *) logic n3a, n3b;
  always_ff @(posedge clk) begin
    if (rst) r3_v <= 1'b0;
    else     r3_v <= r2_v;
    r3_q.t1 <= t1[74:0];  r3_q.t2 <= t2[74:0];  r3_q.neg <= neg3;  r3_q.e0 <= r2_q.e0;  r3_q.pd <= pd3;
    r3_q.sign <= neg3 ? r2_q.sb : r2_q.sp;  r3_q.effsub <= r2_q.effsub;  r3_q.spr <= r2_q.spr;  r3_q.sd <= r2_q.sd;
    n3a <= neg3;  n3b <= neg3;
  end
  // (sfn5, KC) kc's add and its two range tests a stage early, from R2's E0 (R3 only copies it): r3_q.e0 -> + 199 ->
  // the two compares -> the select -> r4_q.kc was six levels, -0.406 in the island fit probeG85i seed 2 (NOTES 187)
  exp_t       k3s;
  assign k3s = r2_q.e0 + exp_t'(199);
  (* preserve *) logic [7:0] k3_v;
  (* preserve *) logic       k3_lo, k3_hi;
  // (sfn5, GT) kc + 25 beside kc, its own add from E0 (k3s + 25 = E0 + 224), for S5's per-group test dd > 25
  exp_t       k3t;
  assign k3t = r2_q.e0 + exp_t'(224);
  (* preserve *) logic [7:0] k3_v25;
  always_ff @(posedge clk) k3_v25 <= k3t[7:0];
  always_ff @(posedge clk) begin
`ifdef KC_BREAK
    k3_v <= k3s[7:0] ^ 8'd1;      // (planted: the anchor's low bit turned)
`else
    k3_v <= k3s[7:0];
`endif
`ifdef KC2_BREAK
    k3_lo <= k3s < exp_t'(-20);      // (planted: the low clamp six too high)
`else
    k3_lo <= k3s < exp_t'(-26);
`endif
    k3_hi <= k3s > exp_t'(75);
  end

  // ================================================================== S4
  // the sum's magnitude s4 = neg ? T2 : T1. The leading-zero count in two halves: here each 16-bit group's count
  // and has-a-one on T1 and T2, chosen per group, and the first group with a one (the last is T[10:0] padded with
  // ones, as ppc_fpu_lzc pads, so an all-zero sum counts 75); S5 assembles lz. T2 = -T1 where neg can be 1 (an
  // effective subtraction), so the trailing zeros and the zero test are T1's; the trailing-zero tree has a
  // register inside it (its count comes in S5)
  wire [74:0] s4 = r3_q.neg ? r3_q.t2 : r3_q.t1;
  logic [15:0] g1 [5], g2 [5];
  logic [4:0]  c1g [5], c2g [5];
  always_comb
    for (int g = 0; g < 4; g++) begin
      g1[g] = r3_q.t1[74 - 16*g -: 16];
      g2[g] = r3_q.t2[74 - 16*g -: 16];
    end
  assign g1[4] = {r3_q.t1[10:0], 5'h1F};
  assign g2[4] = {r3_q.t2[10:0], 5'h1F};
  genvar gi;
  generate for (gi = 0; gi < 5; gi++) begin : g_lz16
    ppc_fpu_lzc #(.W(16)) u_l1 (.clk (clk), .x (g1[gi]), .n (c1g[gi]));
    ppc_fpu_lzc #(.W(16)) u_l2 (.clk (clk), .x (g2[gi]), .n (c2g[gi]));
  end endgenerate
  logic [4:0]      v4;
  logic [4:0][3:0] c4;
  always_comb
    for (int g = 0; g < 5; g++) begin
      v4[g] = n3a ? (g2[g] != 16'd0) : (g1[g] != 16'd0);
      c4[g] = n3a ? c2g[g][3:0] : c1g[g][3:0];
    end
  // (sfn5, GR) the group's has-a-one tests and the first group made on T1 and T2 each, from R3's registers, kept; neg's
  // copy chooses between the two finished numbers: r3_q.t1 -> the 16-bit tests -> neg's choice -> the priority ->
  // r4_q.grp was six to seven levels, -0.65 / -0.34 in island fits (probeG84g s3, probeG85ni s2; NOTES 187)
  (* keep = 1 *) logic [4:0] v41, v42;
  always_comb for (int g = 0; g < 5; g++) begin v41[g] = g1[g] != 16'd0; v42[g] = g2[g] != 16'd0; end
  function automatic logic [2:0] fgrp(input logic [4:0] v);
    fgrp = v[0] ? 3'd0 : v[1] ? 3'd1 : v[2] ? 3'd2 : v[3] ? 3'd3 : 3'd4;
  endfunction
  (* keep = 1 *) wire [2:0] gr1 = fgrp(v41);
`ifdef GR_BREAK
  (* keep = 1 *) wire [2:0] gr2 = fgrp({v42[4:1], 1'b0});      // (planted: T2's first group never taken)
`else
  (* keep = 1 *) wire [2:0] gr2 = fgrp(v42);
`endif
  wire [2:0] grp4 = GR ? (n3a ? gr2 : gr1) : (v4[0] ? 3'd0 : v4[1] ? 3'd1 : v4[2] ? 3'd2 : v4[3] ? 3'd3 : 3'd4);
  logic [74:0] t1rev;
  logic [6:0]  tz5;
  always_comb for (int i = 0; i < 75; i++) t1rev[i] = r3_q.t1[74 - i];
  ppc_fpu_lzc #(.W(75), .REG(1'b1), .CUT(4)) u_tz (.clk (clk), .x (t1rev), .n (tz5));
  wire zero4 = ~r3_q.neg & (r3_q.t1 == 75'd0);
  // the anchors' constants, as ppc_fpu_sfma's S4 (E = E0 + 73 - lz)
  exp_t k199;
  assign k199 = r3_q.e0 + exp_t'(199);
  typedef struct packed {
    logic [74:0]     s;
    logic [2:0]      grp;
    logic [4:0][3:0] c;
    logic            zero;
    exp_t            pd, k200, k54, kb;
    logic [7:0]      kc;
    logic [7:0]      k25;             // (GT) kc + 25, clamped as kc is
    logic            sign, effsub;
    spr_t            spr;
    side_t           sd;
  } r4_t;
  (* preserve *) r4_t r4_q;
  logic r4_v;
  always_ff @(posedge clk) begin
    if (rst) r4_v <= 1'b0;
    else     r4_v <= r3_v;
    r4_q.s <= s4;  r4_q.grp <= grp4;  r4_q.c <= c4;  r4_q.zero <= zero4;  r4_q.pd <= r3_q.pd;
    r4_q.k200 <= r3_q.e0 + exp_t'(200);
    r4_q.k54  <= r3_q.e0 - exp_t'(54);
    if (KC) r4_q.kc <= k3_lo ? 8'hE6 : k3_hi ? 8'd75 : k3_v;
    else    r4_q.kc <= (k199 < exp_t'(-26)) ? 8'hE6 : (k199 > exp_t'(75)) ? 8'd75 : k199[7:0];
`ifdef GT_BREAK
    if (KC) r4_q.k25 <= k3_lo ? 8'hFF : k3_hi ? 8'd100 : k3_v;      // (planted: kc taken for kc + 25)
`else
    if (KC) r4_q.k25 <= k3_lo ? 8'hFF : k3_hi ? 8'd100 : k3_v25;
`endif
    else    r4_q.k25 <= (k199 < exp_t'(-26)) ? 8'hFF : (k199 > exp_t'(75)) ? 8'd100 : k199[7:0] + 8'd25;
    r4_q.kb   <= r3_q.e0 + exp_t'(1096);
    r4_q.sign <= r3_q.sign;  r4_q.effsub <= r3_q.effsub;  r4_q.spr <= r3_q.spr;  r4_q.sd <= r3_q.sd;
  end

  // ================================================================== S5
  // lz = 16 x the first group with a one + that group's count; the shift by its 16s; dd = lz - kc (-126 - E),
  // ({grp, 0000} - kc beside the group's count, then one add); a tiny result's guard V[pd] and LSB V[pd + 1]
  wire [3:0]  lzl5 = r4_q.c[r4_q.grp];
  wire [6:0]  lz5  = {r4_q.grp, lzl5};
  wire [74:0] m5 = r4_q.grp == 3'd0 ? r4_q.s : r4_q.grp == 3'd1 ? (r4_q.s << 16) : r4_q.grp == 3'd2 ? (r4_q.s << 32) :
                   r4_q.grp == 3'd3 ? (r4_q.s << 48) : (r4_q.s << 64);
  exp_t a5, dd5;
  assign a5  = exp_t'({6'd0, r4_q.grp, 4'd0}) - exp_t'({{5{r4_q.kc[7]}}, r4_q.kc});
  assign dd5 = a5 + exp_t'({9'd0, lzl5});
  // dd > 0 and dd > 25 as the sign bits of adds of their own beside dd's (S6's tests start from them)
  exp_t dm1, dm26;
  assign dm1  = a5 + exp_t'({9'd0, lzl5}) - exp_t'(1);
  assign dm26 = a5 + exp_t'({9'd0, lzl5}) - exp_t'(26);
  // (sfn5, GT) dd = 16 grp + c[grp] - kc, so dd > 0 is {g, c[g]} > kc and dd > 25 is {g, c[g]} > kc + 25: one compare a group
  // from R4's registers (signed by the top bit turned, no signed cast), the group choosing last. r4_q.grp -> the count's
  // 5:1 -> a5's add -> the three-input add -> its sign was five levels and two chains, -0.461 / -0.064 (probeG85s s1 / s2)
  logic [4:0] gt0g, gt25g;
  always_comb
    for (int g = 0; g < 5; g++) begin
      gt0g[g]  = {1'b1, 3'(g), r4_q.c[g]} > {~r4_q.kc[7], r4_q.kc[6:0]};
      gt25g[g] = {1'b1, 3'(g), r4_q.c[g]} > {~r4_q.k25[7], r4_q.k25[6:0]};
    end
`ifdef GT2_BREAK
  wire gt0_5  = r4_q.grp == 3'd0 ? gt0g[0]  : r4_q.grp == 3'd1 ? gt0g[0]  : r4_q.grp == 3'd2 ? gt0g[2]  : r4_q.grp == 3'd3 ? gt0g[3]  : gt0g[4];      // (planted: group 1 takes group 0's test)
`elsif GT3_BREAK
  wire gt0_5  = r4_q.grp == 3'd0 ? gt0g[0]  : r4_q.grp == 3'd1 ? gt0g[1]  : r4_q.grp == 3'd2 ? gt0g[2]  : r4_q.grp == 3'd3 ? gt0g[2]  : gt0g[4];      // (planted: group 3 takes group 2's test)
`else
  wire gt0_5  = r4_q.grp == 3'd0 ? gt0g[0]  : r4_q.grp == 3'd1 ? gt0g[1]  : r4_q.grp == 3'd2 ? gt0g[2]  : r4_q.grp == 3'd3 ? gt0g[3]  : gt0g[4];
`endif
`ifdef COVGT
  int covgt[5];
  always_ff @(posedge clk) if (!rst && r4_v) for (int g = 1; g < 5; g++) if (r4_q.grp == 3'(g) && gt0g[g] != gt0g[g-1]) begin
    covgt[g] <= covgt[g] + 1; if (covgt[g] == 0 || covgt[g] == 999) $display("COVGT group %0d decides against group %0d: %0d", g, g - 1, covgt[g] + 1); end
`endif
  wire gt25_5 = r4_q.grp == 3'd0 ? gt25g[0] : r4_q.grp == 3'd1 ? gt25g[1] : r4_q.grp == 3'd2 ? gt25g[2] : r4_q.grp == 3'd3 ? gt25g[3] : gt25g[4];
  wire pd_in = (r4_q.pd >= 0) && (r4_q.pd <= exp_t'(74));
  wire pl_in = (r4_q.pd >= exp_t'(-1)) && (r4_q.pd <= exp_t'(73));
  wire [6:0] pdi = r4_q.pd[6:0];
  wire [6:0] pli = pdi + 7'd1;
  wire g_den5 = pd_in & r4_q.s[pdi];
  wire l_den5 = pl_in & r4_q.s[pli];
  typedef struct packed {
    logic [74:0] m;
    logic [6:0]  lz, tz;
    exp_t        dd;
    logic        gt0, gt25;               // dd > 0, dd > 25
    logic        zero, g_den, l_den;
    exp_t        pd, k200, k54, kb;
    logic        sign, effsub;
    spr_t        spr;
    side_t       sd;
  } r5_t;
  r5_t  r5_q;
  logic r5_v;
  always_ff @(posedge clk) begin
    if (rst) r5_v <= 1'b0;
    else     r5_v <= r4_v;
    r5_q.m <= m5;  r5_q.lz <= lz5;  r5_q.tz <= tz5;  r5_q.dd <= dd5;  r5_q.zero <= r4_q.zero;
    r5_q.gt0 <= GT ? gt0_5 : ~dm1[EW-1];  r5_q.gt25 <= GT ? gt25_5 : ~dm26[EW-1];
    r5_q.g_den <= g_den5;  r5_q.l_den <= l_den5;
    r5_q.pd <= r4_q.pd;  r5_q.k200 <= r4_q.k200;  r5_q.k54 <= r4_q.k54;  r5_q.kb <= r4_q.kb;
    r5_q.sign <= r4_q.sign;  r5_q.effsub <= r4_q.effsub;  r5_q.spr <= r4_q.spr;  r5_q.sd <= r4_q.sd;
  end

  // ================================================================== S6
  // the tests on lz and the rounding place d, as ppc_fpu_sfma's S5 (from the registered dd and lz); the rest
  // of the normalise (only n[74:48] is kept); the masks; guard, sticky, LSB; the exponent candidates raw
  exp_t lz6;
  assign lz6 = exp_t'({6'd0, r5_q.lz});
  wire force6 = r5_q.sd.special;
  wire lt126  = r5_q.gt0;
  wire lt151  = r5_q.gt25;
  wire tiny6  = ~force6 & ~r5_q.zero & lt126;
  wire sden6  = ~r5_q.sd.ue & tiny6;
  wire far6   = sden6 & lt151;
  wire [4:0] d6 = !sden6 ? 5'd0 : far6 ? 5'd25 : r5_q.dd[4:0];
  wire [7:0] tzlz = {1'b0, r5_q.tz} + {1'b0, r5_q.lz};
  wire st_n  = ~r5_q.zero & (tzlz < 8'd48);
  wire x_den = ~r5_q.zero & (exp_t'({6'd0, r5_q.tz}) < r5_q.pd);
  wire [74:0] n6a = r5_q.lz[1:0] == 2'd0 ? r5_q.m : r5_q.lz[1:0] == 2'd1 ? r5_q.m << 1 :
                    r5_q.lz[1:0] == 2'd2 ? r5_q.m << 2 : r5_q.m << 3;
  wire [74:0] n6  = r5_q.lz[3:2] == 2'd0 ? n6a : r5_q.lz[3:2] == 2'd1 ? n6a << 4 :
                    r5_q.lz[3:2] == 2'd2 ? n6a << 8 : n6a << 12;
  // the rounding place in z = {00, n[74:48]}: LSB at bit 3 + d
  wire [28:0] z6 = {2'b00, n6[74:48]};
  logic [28:0] keep6, one6;
  // (sfn5, SK) the masks for d = dd made from R5's dd alone, the two fixed ones constant, and the tiny / far tests (from R5's
  // gt0, gt25, zero, special, UE: one LUT each) choosing last: r5_q.gt0 / sd.special -> tiny -> d's choice -> the masks
  // -> r6_q.keep / one was six levels, S6's failing family in the island fits (NOTES 190, 192)
  logic [28:0] kdd, odd;
  always_comb
    for (int i = 0; i < 29; i++) begin
      kdd[i] = (6'(i) >= 6'd3 + {1'b0, r5_q.dd[4:0]});
      odd[i] = (6'(i) == 6'd3 + {1'b0, r5_q.dd[4:0]});
    end
`ifdef SK_BREAK
  localparam logic [28:0] K0 = 29'h1FFF_FFF8, O0 = 29'h0000_0008, K25 = 29'h1000_0000, O25 = 29'h0800_0000;      // (planted: d = 25's masks a place low)
`else
  localparam logic [28:0] K0 = 29'h1FFF_FFF8, O0 = 29'h0000_0008, K25 = 29'h1000_0000, O25 = 29'h1000_0000;
`endif
  always_comb
    for (int i = 0; i < 29; i++) begin
      if (SK) begin
        keep6[i] = sden6 ? (far6 ? K25[i] : kdd[i]) : K0[i];
        one6[i]  = sden6 ? (far6 ? O25[i] : odd[i]) : O0[i];
      end else begin
        keep6[i] = (6'(i) >= 6'd3 + {1'b0, d6});
        one6[i]  = (6'(i) == 6'd3 + {1'b0, d6});
      end
    end
  wire lsb6 = sden6 ? r5_q.l_den : n6[51];
  wire g6   = sden6 ? r5_q.g_den : n6[50];
  wire x6   = sden6 ? x_den : (n6[49] | n6[48] | st_n);
  typedef struct packed {
    logic [10:0] v;
  } bexp_t;
  function automatic bexp_t bx_of(input exp_t v);
    bx_of.v = v[10:0];
  endfunction
  exp_t bo6, bn6 [0:2], bu6 [0:2];
  assign bo6 = r5_q.kb - exp_t'(192) - lz6;
  always_comb
    for (int j = 0; j < 3; j++) begin
      bn6[j] = r5_q.kb + exp_t'(j) - lz6;
      bu6[j] = r5_q.kb + exp_t'(192 + j) - lz6;
    end

  typedef struct packed {
    logic [28:0] z, keep, one;
    logic        lsb, g, x, rtz, d25, far, bu;
    logic        tiny, zero, ovf0, ovf_at, den_at;
    bexp_t       bn0, bn1, bn2, bu0, bu1, bu2, bo0, bo1;
    logic        sign, effsub;
    logic        rne, rup;      // (sfn5, SR) round to nearest; round away from zero (toward the infinity of the result's sign)
    spr_t        spr;
    side_t       sd;
  } r6_t;
  r6_t  r6_q;
  logic r6_v;
  always_ff @(posedge clk) begin
    if (rst) r6_v <= 1'b0;
    else     r6_v <= r5_v;
    r6_q.z <= z6;  r6_q.keep <= keep6;  r6_q.one <= one6;
    r6_q.lsb <= lsb6;  r6_q.g <= g6;  r6_q.x <= x6 | far6;
    r6_q.rtz <= (d6 >= 5'd24);  r6_q.d25 <= (d6 == 5'd25);  r6_q.far <= far6;  r6_q.bu <= tiny6 & r5_q.sd.ue;
    r6_q.tiny <= tiny6;  r6_q.zero <= r5_q.zero;
    r6_q.ovf0   <= ~far6 & (lz6 < r5_q.k54);
    r6_q.ovf_at <= ~far6 & (lz6 == r5_q.k54);
    r6_q.den_at <= ~far6 & (lz6 == r5_q.k200);
    r6_q.bn0 <= bx_of(bn6[0]);  r6_q.bn1 <= bx_of(bn6[1]);  r6_q.bn2 <= bx_of(bn6[2]);
    r6_q.bu0 <= bx_of(bu6[0]);  r6_q.bu1 <= bx_of(bu6[1]);  r6_q.bu2 <= bx_of(bu6[2]);
    r6_q.bo0 <= bx_of(bo6);
    r6_q.bo1 <= bx_of(bo6 + exp_t'(1));
    r6_q.sign <= r5_q.sign;  r6_q.effsub <= r5_q.effsub;  r6_q.spr <= r5_q.spr;  r6_q.sd <= r5_q.sd;
    r6_q.rne <= r5_q.sd.rmode == 2'b00;
`ifdef SR_BREAK
    r6_q.rup <= (r5_q.sd.rmode == 2'b10 && !r5_q.sign) || (r5_q.sd.rmode == 2'b11 && !r5_q.sign);      // (planted: -inf's sign taken as +inf's)
`else
    r6_q.rup <= (r5_q.sd.rmode == 2'b10 && !r5_q.sign) || (r5_q.sd.rmode == 2'b11 && r5_q.sign);
`endif
  end

  // ================================================================== S7
  // as ppc_fpu_sfma's S6, the special result from the side band
  side_t sd7;
  assign sd7 = r6_q.sd;
  wire spc7 = sd7.special;
  wire g7 = r6_q.g, x7 = r6_q.x, lsb7 = r6_q.lsb;
  logic inc7;
  always_comb begin
    case (sd7.rmode)
      2'b00:   inc7 = g7 & (x7 | lsb7);
      2'b01:   inc7 = 1'b0;
      2'b10:   inc7 = ~r6_q.sign & (g7 | x7);
      default: inc7 = r6_q.sign & (g7 | x7);
    endcase
    if (spc7) inc7 = 1'b0;
    // (sfn5, SR) the increment from R6's two mode bits, g, x and the LSB: one LUT; the special case is no longer in it (a
    // special result does not read the fraction, and its FR is cleared below). r6_q.sd.special / r6_q.sign / rmode -> the
    // increment -> the add -> the result was six to eight levels, the single unit's most frequent failing family in the
    // island fits (eleven of eighteen; NOTES 190)
    if (SR) inc7 = r6_q.rne ? (g7 & (x7 | lsb7)) : (r6_q.rup & (g7 | x7));
  end
  wire inexact7 = ~spc7 & (g7 | x7);
  wire rzero7   = ~inc7 & r6_q.rtz;
  // the kept bits masked at the adder's inputs; the carries by lookahead (every kept bit from the rounding place
  // up is one; with d = 25 the place is above z: rr = one at bit 28), not the add's top (checked below)
  wire [28:0] rr7 = (r6_q.z & r6_q.keep) + (inc7 ? r6_q.one : 29'd0);
  // (cpu-rebuild, sfn2) S7 as it was drawn, held in that shape: the rounding carry chooses between two finished results at
  // the last LUT. In the fits Quartus had folded the carry into the overflow, the class and the result's priority
  // (r6_q.z -> c1 in four LUTs -> the overflow flag -> the class -> the result: ten LUTs, -0.7 to -2.0 ns at 140 in the
  // chip, NOTES 162-163). Here: "every kept bit is one" as a tree of three levels with the carry (ok7 in threes, in
  // fours, then the carry with inc7 and d25), each finished result and each finished flag set kept, and one 2:1 by the
  // carry into the output register. Same stage, same values (the miter in proto/fpisl/tb_sfn2).
  wire [23:0] ok7 = r6_q.z[26:3] | ~r6_q.keep[26:3];
  (* keep = 1 *) wire [7:0] on1 = {&ok7[23:21], &ok7[20:18], &ok7[17:15], &ok7[14:12], &ok7[11:9], &ok7[8:6], &ok7[5:3], &ok7[2:0]};
`ifdef SFN2_BREAK
  (* keep = 1 *) wire [1:0] on2 = {&on1[7:4], &on1[3:1]};      // (planted: the lowest three kept bits left out of the carry)
`else
  (* keep = 1 *) wire [1:0] on2 = {&on1[7:4], &on1[3:0]};
`endif
  (* keep = 1 *) wire       c1  = inc7 & on2[1] & on2[0] & ~r6_q.d25;
  wire        ones7 = on2[1] & on2[0];
  wire        c2  = inc7 & r6_q.d25;
  // the delivered exponent's candidates (ppc_fpu_sfma's bnu0 / 1 / 2): +192 when tiny with UE = 1, 872 + j
  // wholly below the guard
  wire [10:0] bnu0 = r6_q.bu ? r6_q.bu0.v : r6_q.far ? 11'd872 : r6_q.bn0.v;
  wire [10:0] bnu1 = r6_q.bu ? r6_q.bu1.v : r6_q.far ? 11'd873 : r6_q.bn1.v;
  wire [10:0] bnu2 = r6_q.bu ? r6_q.bu2.v : r6_q.far ? 11'd874 : r6_q.bn2.v;
  // (sfn5, SR) both fractions made from registers, the increment choosing between them last (it was at the add's input)
  wire [28:0] fa0 = r6_q.z & r6_q.keep;
  wire [28:0] fa1 = fa0 + r6_q.one;
`ifdef SR2_BREAK
  wire [22:0] frac7 = SR ? (inc7 ? fa1[25:3] : fa1[25:3]) : rr7[25:3];      // (planted: always the incremented fraction)
`else
  wire [22:0] frac7 = SR ? (inc7 ? fa1[25:3] : fa0[25:3]) : rr7[25:3];
`endif

  wire to_inf = (sd7.rmode == 2'b00) || (sd7.rmode == 2'b10 && !r6_q.sign) ||
                (sd7.rmode == 2'b11 && r6_q.sign);
  wire [62:0] ovf_mag = to_inf ? {11'h7FF, 52'd0} : 63'h47EF_FFFF_E000_0000;
  wire zsign = r6_q.effsub ? (sd7.rmode == 2'b11) : r6_q.sign;
  wire flip  = sd7.negr & ~(spc7 & sd7.sp_isnan);

  logic [63:0] res_k [2];
  logic [4:0]  cls_k [2], fprf_k [2];
  logic        ovf_k [2], ovfd_k [2], fr_k [2], fi_k [2];
  genvar k;
  generate for (k = 0; k < 2; k++) begin : g_fin
    wire   ovf     = ~spc7 & ~r6_q.zero & ~r6_q.tiny & (r6_q.ovf0 | (r6_q.ovf_at & (k == 1)));
    wire   ovf_dis = ovf & ~sd7.oe;
    bexp_t bsel;
    assign bsel.v  = (ovf & sd7.oe) ? ((k == 1) ? r6_q.bo1.v : r6_q.bo0.v)
                                    : (c2 ? bnu2 : (k == 1) ? bnu1 : bnu0);
    wire   res_den = r6_q.tiny & ~sd7.ue & ~rzero7 & ~(r6_q.den_at & (k == 1));
    wire   flush   = sd7.ni & res_den;
    wire   den_c   = r6_q.tiny & ~sd7.ue & ~(r6_q.den_at & (k == 1)) & ~(ovf & sd7.oe);
    logic [63:0] r;
    logic [4:0]  c;
    always_comb begin
      if (spc7)                 begin r = {r6_q.spr.s, 11'h7FF, r6_q.spr.f, 29'd0};
                                      c = sd7.sp_isnan ? FPRF_QNAN : FPRF_PINF; end
      else if (r6_q.zero)       begin r = {zsign, 63'd0};  c = FPRF_PZERO; end
      else if (ovf_dis)         begin r = {r6_q.sign, ovf_mag};  c = to_inf ? FPRF_PINF : FPRF_PNORM; end
      else if (rzero7 || flush) begin r = {r6_q.sign, 63'd0};  c = FPRF_PZERO; end
      else                      begin r = {r6_q.sign, bsel.v, frac7, 29'd0};
                                      c = den_c ? FPRF_PDEN : FPRF_PNORM; end
      if (flip) r[63] = ~r[63];
    end
    // (sfn2) this side finished and kept: the result, its FPRF, the overflow flag, FR and FI
    (* keep = 1 *) wire [63:0] rk = r;
    (* keep = 1 *) wire [4:0]  fk = (c == FPRF_QNAN || !r[63]) ? c :
                                    (c == FPRF_PINF)  ? FPRF_NINF  :
                                    (c == FPRF_PZERO) ? FPRF_NZERO :
                                    (c == FPRF_PDEN)  ? FPRF_NDEN  : FPRF_NNORM;
    (* keep = 1 *) wire        ok = ovf;
    (* keep = 1 *) wire        rf = ~sd7.invalid & inc7 & ~ovf_dis & ~(SR & spc7);
    (* keep = 1 *) wire        xf = ~sd7.invalid & (inexact7 | ovf_dis);
    assign res_k[k]  = rk;
    assign cls_k[k]  = c;
    assign fprf_k[k] = fk;
    assign ovf_k[k]  = ok;
    assign ovfd_k[k] = ovf_dis;
    assign fr_k[k]   = rf;
    assign fi_k[k]   = xf;
  end endgenerate

  wire [63:0] res7 = c1 ? res_k[1] : res_k[0];
  wire [4:0]  cls7 = c1 ? cls_k[1] : cls_k[0];
  wire        ovf7 = c1 ? ovf_k[1] : ovf_k[0];
  wire        ovd7 = c1 ? ovfd_k[1] : ovfd_k[0];
  wire [4:0]  fprf7 = c1 ? fprf_k[1] : fprf_k[0];      // (sfn2) each side's FPRF finished, chosen by the carry

  wire wr7 = ~(sd7.invalid & sd7.ve);
  wire fr7 = c1 ? fr_k[1] : fr_k[0];      // (sfn2)
  wire fi7 = c1 ? fi_k[1] : fi_k[0];

  assign o_valid = r6_v;
  assign o_tag   = sd7.tag;
  assign o_res   = res7;
  always_comb begin
    o_flags            = '0;
    o_flags.wr         = wr7;
    o_flags.frfi_we    = 1'b1;
    o_flags.fr         = fr7;
    o_flags.fi         = fi7;
    o_flags.fprf_we    = wr7;
    o_flags.fpcc_we    = 1'b0;
    o_flags.fprf       = fprf7;
    o_flags.exc.vxsnan = sd7.vxsnan;
    o_flags.exc.vximz  = sd7.vximz;
    o_flags.exc.vxisi  = sd7.vxisi;
    o_flags.exc.ox     = ovf7;
    o_flags.exc.ux     = r6_q.tiny & (sd7.ue | inexact7);
    o_flags.exc.xx     = fi7;
  end

`ifdef VERILATOR
  // the sticky by the trailing-zero compare against ppc_fpu_sfma's per-bit form, and the alignment against the
  // one-shifter form (sh clamped as there)
  logic [6:0] shc1;
  logic [23:0] lost1;
  always_comb begin
    shc1 = raw2 ? 7'd0 : zero2 ? 7'd127 : r1_q.sh;
    for (int j = 0; j < 24; j++) lost1[j] = (8'(j) + 8'd51 <= {1'b0, shc1});
  end
  always_ff @(posedge clk)
    if (!rst && r1_v && !special) begin
      if (st2 != |(r1_q.b & lost1))
        $fatal(1, "sfn: S2 sticky %b against the mask's (sh %0d, tzb %0d, b %h)", st2, shc1, r1_q.tzb, r1_q.b);
      if (al2 != ({r1_q.b, 50'd0} >> shc1)) $fatal(1, "sfn: S2 alignment differs (sh %0d)", shc1);
    end
  // S3's carry select against the one-add form; S5's assembled count against the count of the magnitude
  wire [75:0] t1x = {27'd0, r2_q.pon ? p2_q : 48'd0, 1'b0} + ax + {75'd0, r2_q.effsub};
  wire [75:0] t2x = aw + ~{27'd0, r2_q.pon ? p2_q : 48'd0, 1'b0} + 76'd1;
  logic [6:0] lzx, tzx;
  logic [74:0] s5rev;
  always_comb for (int i = 0; i < 75; i++) s5rev[i] = r4_q.s[74 - i];
  ppc_fpu_lzc #(.W(75)) u_lzx (.clk (clk), .x (r4_q.s), .n (lzx));
  ppc_fpu_lzc #(.W(75)) u_tzx (.clk (clk), .x (s5rev), .n (tzx));
  always_ff @(posedge clk) begin
    if (!rst && r2_v && (t1 != t1x || (r2_q.effsub && t2 != t2x))) $fatal(1, "sfn: S3 carry select differs");
    if (!rst && r4_v && !r4_q.sd.special && (lz5 != lzx || (r4_q.s != 75'd0 && tz5 != tzx) || r4_q.zero != (r4_q.s == 75'd0)))
      $fatal(1, "sfn: S5 counts lz %0d / %0d tz %0d / %0d", lz5, lzx, tz5, tzx);
    // S5's two sign bits against dd's compares
    if (!rst && r5_v && (r5_q.gt0 != (r5_q.dd > 0) || r5_q.gt25 != (r5_q.dd > exp_t'(25))))
      $fatal(1, "sfn: S5 dd tests (dd %0d)", r5_q.dd);
    // S7's carries against the add's
    if (!rst && r6_v && !spc7 && (c1 != rr7[27] || c2 != rr7[28]))
      $fatal(1, "sfn: S7 lookahead c1 %b c2 %b against the add's %b %b (d25 %b)", c1, c2, rr7[27], rr7[28], r6_q.d25);
  end
`endif

endmodule
