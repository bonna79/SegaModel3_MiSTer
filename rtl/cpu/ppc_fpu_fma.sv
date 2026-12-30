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
// PowerPC 603e multiply-add unit: fadd, fsub, fmul, fmadd, fmsub, fnmadd,
// fnmsub in both precisions, frsp, fctiw and fctiwz. Fully pipelined, one
// operation a cycle, fixed latency fma_latency(P1A ... P7) (ppc_fpu_pkg): 12
// with every boundary in. Standalone at 120 MHz (slow 100C) that closed on one
// seed of three (+0.07 ns; the others 116-117 MHz); 11 (P5A = 0) reached
// 113-117 MHz. The stages are routing-bound, about 1.4 ns a LUT level. Its back
// end also rounds the iterative unit's quotients and roots (inj_* port), so
// the FPU has one normaliser, one rounder and one result port.
//
// One rounding of the infinitely precise result [PEM 3.3.5, 4.2.2.2, D.2]:
// the 106-bit product and the aligned addend are added exactly in a 162-bit
// window, normalised, and rounded once to double or single. Single-precision
// operations use the full double operands (the manual leaves non-single
// operands undefined, PEM 3.3.4; the exact result rounded once is what the
// same datapath gives, and that is the choice taken).
//
// The window V[161:0] (V[i] weighs 2^(E0 + i - 1)):
//   V[106:1]   the product. A denormal multiplicand is normalised first, in
//              groups of 16 bits, so the product's leading one is at V[75]
//              or above (V[106] or V[105] for normal operands).
//   V[161:109] the addend before alignment; shifted right by sh.
//   V[0]       sticky: the OR of every addend bit shifted to or below it.
// The addend starts two places above the product's top. When it dominates
// (would be shifted by less than zero) E0 is anchored on it instead, and the
// product, then placed higher than its weight, still lies wholly below the
// addend's round bit: it only ever acts as a sticky. For that the addend's
// leading one must be at V[161], so a denormal frB is normalised too wherever
// the result is fully normalised (single precision, frsp, UE=1); a double with
// UE=0 keeps frB as it is and its denormal cap (below) fixes the rounding
// place at 2^-1074, under which the product stays.
//
// Denormal results: a tiny double with UE=0 is denormalised by capping the
// normalise shift where V[161] weighs 2^-1022 (s_den). The anchor is raised
// to keep s_den >= 0, which only ever moves values lying wholly below the
// guard bit. A single-precision result is always fully normalised and rounded
// at a place moved up by d = -126 - E, so it stays a normalised double as the
// FPR holds it [PEM D.4.1].
//
// Special operands (NaN, infinity) ride the datapath: the addend is replaced
// by the result's 52-bit fraction, the product forced to zero, the shift and
// the rounding forced off; S8 sets the exponent to all ones. fctiw rides it
// too: frB aligned so that the integer's LSB is the double LSB, rounded with
// the double rounder, range-checked after rounding [PEM D.4.2].
//
// Stages. R1, R4 and R8 are always registers; P1A ... P7 make the others
// optional so the boundaries can move (each removed one is a cycle less):
//   S1a unpack, classify, special results, LZC of the fractions     -> R1a (P1A)
//   S1b normalise A, C (and B), exponents, alignment shift, anchor  -> R1 (DSP in)
//   S2  products on four DSPs, lh + hl in the chain-out adder;
//       coarse alignment (by 16)                                    -> R2 (P2)
//   S3  P = {hh, ll} + (lh + hl) << 27; fine alignment, sticky       -> R3 (P3)
//   S4a low 82 bits of P +- addend and of addend - P                -> R4a (P4A)
//   S4b high 81 bits, sign, select; or the injected quotient; the
//       denormal cap's stopper bit                                  -> R4
//   S5a both counts' first four levels (S | stopper, and reversed S) -> R5a (P5A)
//   S5b the rest: the leading-zero count is the normalise shift;
//       trailing zeros for the sticky                               -> R5 (P5)
//   S6a normalise shift, first two levels                           -> R6a (P6A)
//   S6b last two levels; sticky (tz + s < 106), exponent, tininess,
//       rounding place, guard / round / sticky there                -> R6 (P6)
//   S7  round: the increment, fctiw candidates                       -> R7 (P7)
//   S8  exponent, overflow, defaults, NaN / inf / zero, fctiw, flags  -> R8
//
// IT = 1 (dfront, study R200): the front (S1a ... S4b) built for one op every three cycles at the same latency, the
// back end (R4 on) and the divider's injection unchanged. The multiplicands are normalised in S1a, so the products
// run a cycle earlier (c1); the addend is never normalised by a shifter of its own: one funnel places it into the
// window 55 bits a cycle (c2 ... c4), its alignment shift and normalise count folded into one place per chunk, V[0]
// its sticky; T1 and T2 run on one pair of 55-bit adders, a chunk a cycle with the carries registered (c3 ... c5).
// R4 receives the same bits as from the pipelined front (IT = 0), which stays for every other spacing and for
// moving the stage boundaries.
//
// Against my Model 1 / Model 2 FP units (rtl/tgp/fp_add.sv, fp_mul.sv, IEEE
// single, a separate adder and multiplier, 4 stages each): the same split of
// the work into align / add / normalise / round, and two of their timing
// lessons reused -- the alignment shift comes from the exponents alone
// (fp_add R739), and no sticky mask is built with a second shifter (fp_add
// R512; here a trailing-zero count against the shift after normalising, and a
// compare per addend bit for the alignment). Different: one fused unit with
// double width, a 162-bit window instead of 27 bits, denormals in and out, all
// four rounding modes and the full FPSCR flag set; theirs flush or round to
// nearest only. Their 4-stage split ran at 80-98 MHz; 120 MHz with double
// width takes 12.

// The side-band fields pass through several registers unchanged, which
// Quartus turns into altshift_taps RAM (three M10K) unless told not to; M10K
// binds as hard as ALM on this part (study 8.4, R26's fetch queue).
(* altera_attribute = "-name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
module ppc_fpu_fma
  import ppc_fpu_pkg::*;
#(
  parameter int TAGW = 6,
  parameter bit P1A = 1'b1,
  parameter bit P2  = 1'b1,
  parameter bit P3  = 1'b1,
  parameter bit P4A = 1'b1,
  parameter bit P5A = 1'b1,
  parameter bit P5  = 1'b1,
  parameter bit P6A = 1'b1,
  parameter bit P6  = 1'b1,
  parameter bit P7  = 1'b1,
  // SH4 (cpu140): S4a and S4b take turns on one pair of adders (T1, T2: the low halves for the op in S4a, the high
  // halves for the op in S4b). Needs P4A and every op at least two cycles after the one before it (ppc_core DBK)
  parameter bit SH4 = 1'b0,
  // IT (dfront): the iterative front -- every op at least three cycles after the one before it (ppc_fpu_fast
  // rule 8 with DS = 3), the latency kept; one pair of 55-bit adders, one funnel for the addend (see g_it)
  parameter bit IT  = 1'b0,
  // NCV = 1: fctiw / fctiwz never come here (the core's conversion port takes them, ppc_fpu_fast rule 7),
  // so their decode is constant and the unit's integer-conversion logic folds away
  parameter bit NCV = 1'b0,
  // CLI = 1: the operands' classes (fcls_t: exponent zero / all ones, fraction zero, NaN, SNaN) come in on
  // in_acl ... in_ccl, made by the core on each source of an operand and chosen with it, in place of the tests here
  // on in_a ... in_c (the core's operand select -> the NaN test -> b0_sc -> b0_n0 -> q1.b, -1.57 ns at 100 MHz)
  parameter bit CLI = 1'b0,
  // (pnx) PNX = 1: frA's / frB's NaN terms and frC's raw NaN gated by has_c, as the core makes them (each one cell
  // of the op's operand bit, the bypass selects and the three NaN sources), into the special fraction's cells (g_bnc)
  parameter bit PNX = 1'b0
) (
  input  logic            clk,
  input  logic            rst,

  // issue: operands straight from the core's EX-stage registers
  input  logic            in_valid,
  input  fma_op_t         in_op,
  input  logic            in_single,  // opcode 59 form (frsp: 0, it rounds to single anyway)
  input  logic [7:0]      in_ctl,     // FPSCR[24:31]: VE OE UE ZE XE NI RN
  input  logic [63:0]     in_a,
  input  logic [63:0]     in_b,
  input  logic [63:0]     in_c,
  input  fcls_t           in_acl,     // CLI: fcls_of(in_a) ... fcls_of(in_c)
  input  fcls_t           in_bcl,
  input  fcls_t           in_ccl,
  input  logic [2:0]      in_pnx,     // PNX: {has_c & frC's NaN, has_b & frB's NaN, has_a & frA's NaN} (= pc_n0, pb_n0, pa_n0)
  // (cn2) CLI: frA's and frC's coarse normalise counts (fcn_of) for the sources other than the unit's own result
  // (the bypass copy, the operand register), and whether the operand is that result this cycle (the core's ex_fbl)
  input  logic [1:0]      in_acn,
  input  logic [1:0]      in_ccn,
  input  logic            in_afl,
  input  logic            in_cfl,
  // (fsa) CLI: in_acn's own terms, so frA's shift count is one cell: the core's register count (fcn_of(fa_q)),
  // the bypass copy's (cnx_a) and the select between them (ex_fbh_c[0]); in_acn = in_ahc ? in_acx : in_acf
  input  logic [1:0]      in_acx, in_acf,
  input  logic            in_ahc,
  input  logic [TAGW-1:0] in_tag,

  // the iterative unit's result, rounded here (enters at R4)
  input  logic            inj_valid,
  input  logic            inj_next,   // inj_valid will be high next cycle (and not yet taken)
  output logic            inj_ready,  // the injection is taken this cycle
  input  logic            inj_special,// NaN or infinity: inj_payload is the fraction
  input  logic [51:0]     inj_payload,
  input  logic            inj_sign,
  input  logic [55:0]     inj_q,      // q[55] weighs 2^inj_e; 0 with inj_sticky 0 is an exact zero
  input  logic            inj_sticky,
  input  logic [13:0]     inj_e,
  input  logic [13:0]     inj_e0c,    // E0 = inj_e - 55, raised to -1182 under the denormal cap
  input  logic [7:0]      inj_sden,   // the cap's shift limit (255: none)
  input  logic            inj_cap,
  input  logic            inj_single,
  input  logic [7:0]      inj_ctl,
  input  logic            inj_xx_en,  // XX follows FI (0 for fres and frsqrte)
  input  fpu_exc_t        inj_exc,
  input  logic            inj_invalid,
  input  logic            inj_zdiv,
  input  logic [TAGW-1:0] inj_tag,

  // a finished result from another unit (ppc_fpu_fast: the single unit, the
  // estimate pipe), taken into this unit's output register; the issue rules
  // keep it out of cycles that carry a result of this unit's own
  input  logic            x_valid,
  input  logic [TAGW-1:0] x_tag,
  input  logic [63:0]     x_res,
  input  fpu_flags_t      x_flags,
  input  logic [1:0]      x_ncl,      // (fcl) {e1, nan} of x_res (fcls_of), made in the unit that finishes it

  output logic            out_valid,
  output logic [TAGW-1:0] out_tag,
  output logic            out_div,    // the result is the iterative unit's
  output logic [63:0]     out_res,
  output logic [1:0]      out_cnr,    // (cn4) the count of out_rsx (cn3's cells), for the core's bypass copies
  output logic [63:0]     out_rsx,    // out_res again, a register of its own: the single unit's operand
                                      // and the core's operand classes
  output logic [2:0]      out_ncl,    // (fcl) {e1, nan, snan} of out_res (fcls_of), a register beside it
  output fpu_flags_t      out_flags
);
  // (R140) the restructurings' own checks; R140_NOCHK turns them off for the planted-fault runs
`ifdef R140_NOCHK
  localparam bit R1C = 1'b0;
`else
  localparam bit R1C = 1'b1;
`endif

  localparam int EW = 14;  // signed exponents: the product of two denormals reaches -2252
  typedef logic signed [EW-1:0] exp_t;

  // unbiased exponent; a denormal (or zero) reads as -1022 with a hidden 0
  function automatic exp_t xe(input logic [10:0] e);
    xe = (e == 11'd0) ? exp_t'(-1022) : exp_t'({3'b000, e}) - exp_t'(1023);
  endfunction
  // the same with e's zero test given (the operand's class)
  function automatic exp_t xez(input logic [10:0] e, input logic z);
    xez = z ? exp_t'(-1022) : exp_t'({3'b000, e}) - exp_t'(1023);
  endfunction
  function automatic logic [63:0] fes_mask();               // (fes) i = {10, 11, c0, c1, a_e0, has_c}
    for (int n = 0; n < 64; n++) fes_mask[n] = n[0] ? (n[1] ? n[2] : n[3]) : (n[1] ? n[4] : n[5]);
  endfunction
  localparam logic [63:0] FES_M = fes_mask();

  // everything that travels with an operation to the end
  typedef struct packed {
    logic [TAGW-1:0] tag;
    logic            div;      // the iterative unit's result
    logic            single;   // round to single, single FPRF class
    logic            negr;     // fnmadd / fnmsub
    logic            cvt, cvt_spc, cvt_nan, cvt_big;
    logic            special, sp_isnan;
    logic [1:0]      rmode;
    logic            ve, oe, ue, ze, ni;
    logic            xx_en;
    logic            invalid, zdiv;
    fpu_exc_t        exc;
  } side_t;

  // ================================================================= S1a
  logic has_a, has_b, has_c, subb, negr, cvt, cvtz, rsp;
  always_comb begin
    has_a = 1'b1; has_b = 1'b1; has_c = 1'b1; subb = 1'b0; negr = 1'b0;
    cvt = 1'b0; cvtz = 1'b0; rsp = 1'b0;
    case (in_op)
      FMA_ADD:   has_c = 1'b0;
      FMA_SUB:   begin has_c = 1'b0; subb = 1'b1; end
      FMA_MUL:   has_b = 1'b0;
      FMA_MADD:  ;
      FMA_MSUB:  subb = 1'b1;
      FMA_NMADD: negr = 1'b1;
      FMA_NMSUB: begin negr = 1'b1; subb = 1'b1; end
      FMA_RSP:   begin has_a = 1'b0; has_c = 1'b0; rsp = 1'b1; end
      FMA_CTIW:  if (!NCV) begin has_a = 1'b0; has_c = 1'b0; cvt = 1'b1; end
      FMA_CTIWZ: if (!NCV) begin has_a = 1'b0; has_c = 1'b0; cvt = 1'b1; cvtz = 1'b1; end
      default:   ;
    endcase
  end

`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && NCV && in_valid && (in_op == FMA_CTIW || in_op == FMA_CTIWZ))
      $fatal(1, "ppc_fpu_fma: fctiw / fctiwz reached the double unit with NCV set");
`endif

  // fadd and fsub multiply frA by 1.0
  // (frC is classified as it arrives and 1.0 substituted after the tests,
  // so the op decode is not in front of them: 0.85 ns measured)
  wire        a_s = in_a[63], b_s = in_b[63], c_s = has_c & in_c[63];
  wire [10:0] a_e = in_a[62:52], b_e = in_b[62:52];
  wire [51:0] a_f = in_a[51:0], b_f = in_b[51:0], c_f = has_c ? in_c[51:0] : 52'd0;
  wire [10:0] c_er = in_c[62:52];

  // the operands' classes: the core's (CLI) or tested here, the same tests (frC's raw: has_c applied below)
  fcls_t ka, kb, kc;
  assign ka = CLI ? in_acl : fcls_of(in_a);
  assign kb = CLI ? in_bcl : fcls_of(in_b);
  assign kc = CLI ? in_ccl : fcls_of(in_c);
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (CLI && !rst && {in_acl, in_bcl, in_ccl} != {fcls_of(in_a), fcls_of(in_b), fcls_of(in_c)})
      $fatal(1, "ppc_fpu_fma CLI: an operand's class against its tests");
`endif
  wire c_e0r = kc.e0;                                  // frC's exponent zero, whatever the op
  wire a_e0 = ka.e0, b_e0 = kb.e0, c_e0 = has_c & c_e0r;
  wire a_e1 = ka.e1, b_e1 = kb.e1, c_e1 = has_c & kc.e1;
  wire a_f0 = ka.f0, b_f0 = kb.f0, c_f0 = ~has_c | kc.f0;

  wire a_zero = a_e0 & a_f0, b_zero = b_e0 & b_f0, c_zero = c_e0 & c_f0;
  wire a_inf  = a_e1 & a_f0, b_inf  = b_e1 & b_f0, c_inf  = c_e1 & c_f0;
  // (as a_e1 & ~a_f0 ..., c_e1 & ~c_f0 = has_c & e1 & ~f0; the SNaNs with ~bit 51)
  wire a_nan  = ka.nan, b_nan = kb.nan, c_nan = has_c & kc.nan;
  wire a_snan = ka.snan, b_snan = kb.snan, c_snan = has_c & kc.snan;

  // Leading zeros of the 53-bit significands {hidden, fraction}, beside the
  // exponent decode: the normalise shift itself, 0 for a normal number and
  // lz(fraction) + 1 for a denormal (53 for a zero, whose value stays 0), so
  // no denormal test or select follows the count. Counting the fraction alone
  // and selecting by "denormal" after it missed 112 MHz by 0.26 ns once the
  // fast port shared the operand registers.
  logic [5:0] lzfb;
  ppc_fpu_lzc #(.W(53)) u_lzb (.clk (clk), .x({~b_e0, b_f}), .n(lzfb));
  // The multiplicands are normalised coarsely (area pass 4): shifted left by 16 k, k the number of
  // all-zero 16-bit groups from the top of {hidden, fraction} (bits 52:37, 36:21, 20:5; 3 for bits 4:0
  // or zero), so a denormal keeps at most 15 leading zeros (4 in the last group). The product of the
  // two then has its leading one at V[75] or above, not V[106] / V[105]: it is the same value, E0
  // follows the shift, and S6's count and normalise shift take the rest. Exact, since the product
  // lies in V[106:1] either way and the kept 56 bits and the guard sit at least 19 places above V[1]
  // whenever the product leads; where the addend leads, as before.
  function automatic logic [1:0] cn53(input logic [52:0] x);
    cn53 = (x[52:37] != 16'd0) ? 2'd0 : (x[36:21] != 16'd0) ? 2'd1 : (x[20:5] != 16'd0) ? 2'd2 : 2'd3;
  endfunction
  // (frC counted raw and 1.0's count, 0, chosen after: the op decode was in
  // front of the count, R63 batch 3)
  // (cn2) with CLI: the result's own count made here from out_rsx (the unit's result register, = the operand
  // when in_afl / in_cfl), the other sources' from the core, chosen by the core's select last. Before, the count
  // tested the chosen operand: the core's select (fa_x / fc_x, 16 loads, across from the core to the unit) and then
  // three LUTs of 16-bit zero tests (stk4n_s3: ex_fbl_d -> fc_x (2.57 ns) -> Equal10 x3 -> nc -> q1_chi, -1.435 ns at
  // 100 MHz; the family on every later fit, 5-51 endpoints a seed); the result's own value went out to the core's
  // select and back
  // (cn3) the result's count as fixed cells (ppc_lut6c), so the map cannot share its zero tests with the core's
  // class tests of the same register (fcls_of(fo_rsx)): in cn2 it did, and the core's fraction-zero test became four
  // levels with the unit's group tests in the middle (stB_s2: rsx_q -> u_fma|Equal9 x2 -> Equal484 x2 -> cl_b.f0 -> u_rsqe,
  // -1.342 ns; rsx_q -> ... -> cl_fo.nan -> cl_b.nan -> b0_sc -> b0_n0 -> q1.b, 51 endpoints)
  localparam logic [63:0] CN_OR = 64'hFFFF_FFFF_FFFF_FFFE;   // any input set
  localparam logic [63:0] CN_H1 = 64'h1111_1111_1111_1111;   // !i0 && !i1 (i2..i5 copies of i0 / i1)
  localparam logic [63:0] CN_H0 = 64'h4545_4545_4545_4545;   // !i0 && (i1 || !i2) (i3..i5 copies)
  wire [1:0]  cn_rsx;
  assign out_cnr = cn_rsx;
  wire [62:0] xr = out_rsx[62:0];
  wire [4:0]  cn_a;  wire [2:0] cn_b, cn_c;  wire cn_za, cn_zb, cn_zc;
  ppc_lut6c #(.M (CN_OR)) u_ca0 (.i (xr[62:57]), .o (cn_a[0]));
  ppc_lut6c #(.M (CN_OR)) u_ca1 (.i (xr[56:51]), .o (cn_a[1]));
  ppc_lut6c #(.M (CN_OR)) u_ca2 (.i (xr[50:45]), .o (cn_a[2]));
  ppc_lut6c #(.M (CN_OR)) u_ca3 (.i (xr[44:39]), .o (cn_a[3]));
  ppc_lut6c #(.M (CN_OR), .DUP (18'o333000)) u_ca4 (.i ({xr[38], xr[38], xr[38], xr[37], xr[37], xr[37]}), .o (cn_a[4]));
  ppc_lut6c #(.M (CN_OR), .DUP (18'o443210)) u_cza (.i ({cn_a[4], cn_a}), .o (cn_za));          // {~e0, frac[51:37]} != 0
  ppc_lut6c #(.M (CN_OR)) u_cb0 (.i (xr[36:31]), .o (cn_b[0]));
  ppc_lut6c #(.M (CN_OR)) u_cb1 (.i (xr[30:25]), .o (cn_b[1]));
  ppc_lut6c #(.M (CN_OR), .DUP (18'o333210)) u_cb2 (.i ({xr[24], xr[24], xr[24:21]}), .o (cn_b[2]));
  ppc_lut6c #(.M (CN_OR), .DUP (18'o210210)) u_czb (.i ({cn_b, cn_b}), .o (cn_zb));              // frac[36:21] != 0
  ppc_lut6c #(.M (CN_OR)) u_cc0 (.i (xr[20:15]), .o (cn_c[0]));
  ppc_lut6c #(.M (CN_OR)) u_cc1 (.i (xr[14:9]), .o (cn_c[1]));
  ppc_lut6c #(.M (CN_OR), .DUP (18'o333210)) u_cc2 (.i ({xr[8], xr[8], xr[8:5]}), .o (cn_c[2]));
  ppc_lut6c #(.M (CN_OR), .DUP (18'o210210)) u_czc (.i ({cn_c, cn_c}), .o (cn_zc));              // frac[20:5] != 0
  ppc_lut6c #(.M (CN_H1)) u_cn1 (.i ({cn_zb, cn_za, cn_zb, cn_za, cn_zb, cn_za}), .o (cn_rsx[1]));
  ppc_lut6c #(.M (CN_H0)) u_cn0 (.i ({cn_zc, cn_zb, cn_za, cn_zc, cn_zb, cn_za}), .o (cn_rsx[0]));
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (CLI && !rst && cn_rsx != cn53({out_rsx[62:52] != 11'd0, out_rsx[51:0]}))
      $fatal(1, "ppc_fpu_fma cn3: the result's count cells");
`endif
  wire [1:0] cna   = CLI ? (in_afl ? cn_rsx : in_acn) : cn53({~a_e0, a_f});
  wire [1:0] cnc_r = CLI ? (in_cfl ? cn_rsx : in_ccn) : cn53({~c_e0r, in_c[51:0]});
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (CLI && !rst && (cna != cn53({~a_e0, a_f}) || cnc_r != cn53({~c_e0r, in_c[51:0]}) || in_acn != (in_ahc ? in_acx : in_acf)))
      $fatal(1, "ppc_fpu_fma cn2: the coarse counts against the operands' tests");
`endif
  wire [1:0] cnc   = has_c ? cnc_r : 2'd0;

  wire single_e = (in_single & ~cvt) | rsp;
  // frB only where it is normalised, see the header (a zero frB counts too:
  // its value stays 0, and its exponent is then unused)
  wire       bnrm = b_e0 & (single_e | in_ctl[5]) & ~cvt;
  wire [1:0] na = cna;          // in groups of 16
  wire [1:0] nc = cnc;
  wire [5:0] nb = bnrm ? lzfb : 6'd0;

  exp_t ea0, ec0, eb0, esum, ep00, sh_cvt;
  assign ea0    = xez(a_e, a_e0);
  assign ec0    = xez(c_er, c_e0r);
  assign eb0    = xez(b_e, b_e0);
  // both sums formed, frC's (or 1.0's, exponent 0) picked after the adds:
  // the op decode in front of them missed 120 MHz by 0.32 ns
  exp_t esum_c, esum_1, ep00_c, ep00_1;
  // (frC's exponent, the late one, through the stfs and zero logic in front,
  // goes into one add after the others' part: as written left to right it
  // went through three carry chains, a D-36 cached full build's fc_q into
  // esum; the sums are the same modulo the width: one chain after ec0)
  // xe(e) = e' - 1023, e' being e with bit 0 forced to 1 where e = 0 (a zero
  // exponent's -1022), so frB's and frC's exponents go into the sums raw,
  // with no xe adder in front, and each sum is one (ternary) add after them.
  // (Round 3 of the 100 MHz pass: frB's xe, then ea0 - eb0, + 56 and + ec0
  // were four carry chains from fb_q into esum.)
  wire  [10:0] b_x = {b_e[10:1], b_e[0] | b_e0};
  wire  [10:0] c_x = {c_er[10:1], c_er[0] | c_e0r};
  exp_t ea56, ea1079, ea1127;
  assign ea56   = ea0 + exp_t'(56);
  assign ea1079 = ea0 + exp_t'(1079);
  assign ea1127 = ea0 - exp_t'(1127);
  assign esum_1 = ea1079 - exp_t'({3'b000, b_x});
  assign ep00_1 = ea0 - exp_t'(104);
  assign esum_c = ea56 + exp_t'({3'b000, c_x}) - exp_t'({3'b000, b_x});
  assign ep00_c = ea1127 + exp_t'({3'b000, c_x});
`ifdef VERILATOR
  always_ff @(posedge clk)
    if ({esum_1, esum_c, ep00_c} != {ea0 - eb0 + exp_t'(56), ea0 + ec0 - eb0 + exp_t'(56), ea0 + ec0 - exp_t'(104)})
      $fatal(1, "fma exponent sums from raw exponents");
`endif
  assign esum   = has_c ? esum_c : esum_1;
  // (fes) the sum for each value of frA's exponent-zero test (a_e0, the operand class's e0: late from the
  // result's forward), a_e0 and has_c choosing last in a fixed cell a bit: through ea0's select the test was in front
  // of the ternary add (r7stk13_s2: rsx_q -> Equal480 x3 -> cl_am.e0~3 (54 loads, 1.91 ns) -> Add3's chain -> q1.esum,
  // -0.598 / -1.038 ns; q1.esum fails on four stk13 seeds). With a_e0 = 1, ea0 is -1022 and frA's exponent is not read.
  // (esx) the four sums without their constants, each one chain: frA + frC - frB as a + c + ~b (no carry-in, so
  // one ternary chain: the sum less 1), c - b, a + ~b and 0 - b. Each is today's sum less an offset that depends on has_c
  // alone: esum = esum_f + es_off, es_off = has_c ? -966 : 57 (xe()'s -1023 and the window's +56 / +1079, less the ~b's 1
  // where it is not added back). The offset reaches the iterative front's c1 adds through nsk = es_off - sac (one fixed cell
  // a bit in c1 of has_c and the coarse counts), where sac was subtracted: sh_raw = esum + sbb - sac = q1.esum + sbb + nsk, a ternary
  // with no carry-in where it was two chains. Quartus 17 puts an add with a constant, or x + y + z + 1, on two chains
  // (ppc_fpu_sfma_sh's note): today's sums were two chains each between the operand select and q1.esum (g00, 4 fits:
  // 23 deep rows at L5). The pipelined front (IT = 0) keeps esum as it was.
  exp_t es_c1, es_c0, es_11, es_10;
  assign es_c1 = exp_t'({3'b000, c_x}) - exp_t'({3'b000, b_x});                                       // + -966
  assign es_c0 = exp_t'({3'b000, a_e}) + exp_t'({3'b000, c_x}) + (exp_t'({3'b000, b_x}) ^ {EW{1'b1}});              // + -966
  assign es_11 = exp_t'(0) - exp_t'({3'b000, b_x});                                                   // + 57
  assign es_10 = exp_t'({3'b000, a_e}) + (exp_t'({3'b000, b_x}) ^ {EW{1'b1}});                                      // + 57
  exp_t esum_f;                                        // (esx) the sum less its offset: the IT front's q1.esum
  exp_t es_off;
  // (esx) nsk's cells: i = {0, has_c, na[1:0], nc[1:0]}
  function automatic logic [63:0] nsk_mask(input int bit_i);
    logic [EW-1:0] v; int nn;
    for (int n = 0; n < 64; n++) begin
      nn = (((n >> 2) & 3) + (n & 3)) * 16;
      v  = EW'(((n >> 4) & 1) ? (-966 - nn) : (57 - nn));
      nsk_mask[n] = v[bit_i];
    end
  endfunction
  genvar nkb;
  assign es_off = has_c ? exp_t'(-966) : exp_t'(57);
  genvar fesb;
  generate
  for (fesb = 0; fesb < EW; fesb = fesb + 1) begin : g_fes
    ppc_lut6c #(.M (FES_M)) u_fe (.i ({es_10[fesb], es_11[fesb], es_c0[fesb], es_c1[fesb], a_e0, has_c}), .o (esum_f[fesb]));
  end
  endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && exp_t'(esum_f + es_off) != esum) $fatal(1, "esx: esum by frA's e0, less its offset");
`endif
  assign ep00   = has_c ? ep00_c : ep00_1;
  assign sh_cvt = exp_t'(52) - eb0;

  // The operand classes and the decoded operation, registered: the special-
  // operand logic and its consequences are formed in S1b, beside the
  // normalise shift (behind the decode here they missed 120 MHz by 0.34 ns).
  typedef struct packed {
    logic has_a, has_b, has_c, subb, negr, cvt, cvtz, single_e;
    logic a_s, b_s, c_s;
    logic a_zero, a_inf, a_nan, a_snan;
    logic b_zero, b_inf, b_nan, b_snan, b_e1;
    logic c_zero, c_inf, c_nan, c_snan;
    logic [7:0]      ctl;
    logic [TAGW-1:0] tag;
  } cls_t;
  cls_t k1;
  always_comb begin
    k1.has_a = has_a;  k1.has_b = has_b;  k1.has_c = has_c;  k1.subb = subb;  k1.negr = negr;
    k1.cvt = cvt;  k1.cvtz = cvtz;  k1.single_e = single_e;
    k1.a_s = a_s;  k1.b_s = b_s;  k1.c_s = c_s;
    k1.a_zero = a_zero;  k1.a_inf = a_inf;  k1.a_nan = a_nan;  k1.a_snan = a_snan;
    k1.b_zero = b_zero;  k1.b_inf = b_inf;  k1.b_nan = b_nan;  k1.b_snan = b_snan;  k1.b_e1 = b_e1;
    k1.c_zero = c_zero;  k1.c_inf = c_inf;  k1.c_nan = c_nan;  k1.c_snan = c_snan;
    k1.ctl = in_ctl;  k1.tag = in_tag;
  end

  typedef struct packed {
    logic [52:0] a, b, c;
    logic [1:0]  na, nc;          // the multiplicands' coarse shifts, in groups of 16
    logic [5:0]  nb;
    exp_t        esum, ep00, eb0, sh_cvt;
    cls_t        k;
  } r1a_t;

  r1a_t s1a_d;
  always_comb begin
    s1a_d.a = {~a_e0, a_f};
    s1a_d.b = {~b_e0, b_f};
    s1a_d.c = {~c_e0, c_f};
    s1a_d.na = na;  s1a_d.nb = nb;  s1a_d.nc = nc;
    s1a_d.esum = esum;  s1a_d.ep00 = ep00;  s1a_d.eb0 = eb0;  s1a_d.sh_cvt = sh_cvt;
    s1a_d.k = k1;
  end

  // IT: the multiplicands normalised in c0, so the products run in c1; a NaN operand's fraction by the NaN
  // priority (frA, frB, frC) in frB's place; fctiw's alignment shift clamped as S1b's sh_cv
  wire [52:0] a_n0  = {~a_e0, a_f} << {cna, 4'b0000};
  wire [52:0] c_n0  = {~c_e0, c_f} << {cnc, 4'b0000};
  // (fsc) with CLI, the multiplicands' coarse shift in fixed cells, each count's select before the shift
  // instead of after it. Left to synthesis the select and the shift were four LUTs after the counts (t100_s2 at 100 MHz:
  // rsx_q -> u_cb1 -> u_czb -> u_cn1 -> cnc_r~4 -> nc[1]~0 -> ShiftLeft1~8 (37 loads) -> ShiftLeft1~25 -> q1_chi asdata,
  // -0.782 ns; fa_q -> the core's count -> na[0]~0 -> q1_ahi[16]~0 (40 loads) -> q1_ahi's sclr, the zero fill as a
  // synchronous clear; 47 of the FMA family's 122 rows on t100's five fits through the clear). Now:
  // - frA is left to synthesis: its select and shift are already two LUTs after the counts (the map folds the core's
  //   in_acn select into na), and a fixed na cell would put that select a level in front of it;
  // - frC, bits 47:0: three one-hot selects sl_k = has_c && (in_cfl ? cn_rsx : in_ccn) == k (one cell each), then each
  //   bit one cell, OR of sl_k && {~c_e0r, frC}[b - 16 k] (with has_c 0 every select is 0 and the bit 0);
  // - frC, bits 52:48: the shift by each count in a cell of its own (cn_rsx's and in_ccn's), then a cell of has_c,
  //   in_cfl and the two (bit 52 is 1 without has_c, as {~c_e0, c_f} is then {1, 0}).
  // The counts come in at the same depth as before; each bit is two cells after them. No cell has a constant input:
  // an unused data input takes a copy of the bit's own term, which its mask ignores.
  function automatic logic [63:0] fsc_mx(input int nd);     // {d3, d2, d1, d0, s1, s0}: d[s], 0 past the nd terms
    for (int n = 0; n < 64; n++) fsc_mx[n] = ((n % 4) < nd) && n[2 + n % 4];
  endfunction
  function automatic logic [63:0] fsc_sl(input int k);      // {ccn0, ccn1, cnr0, cnr1, in_cfl, has_c}: sl_k
    for (int n = 0; n < 64; n++) fsc_sl[n] = n[0] && ((n[1] ? {n[2], n[3]} : {n[4], n[5]}) == k[1:0]);
  endfunction
  function automatic logic [63:0] fsc_oh(input int nd);     // {d2, d1, d0, sl2, sl1, sl0}: OR of sl_k && d_k, k < nd
    for (int n = 0; n < 64; n++) fsc_oh[n] = (n[0] && n[3]) || (nd > 1 && n[1] && n[4]) || (nd > 2 && n[2] && n[5]);
  endfunction
  function automatic logic [63:0] fsc_ch(input bit one);    // {x, x, shC, shR, in_cfl, has_c}: has_c ? (in_cfl ? shR : shC) : one
    for (int n = 0; n < 64; n++) fsc_ch[n] = n[0] ? (n[1] ? n[2] : n[3]) : one;
  endfunction
  wire [52:0] a_nq, c_nq;
  genvar fsc_k, fsc_b;
  // (fsa) frA's coarse shift in fixed cells as well: na_s (two cells, in_afl ? cn_rsx : in_ahc ? in_acx : in_acf,
  // the core's select folded in), then each bit one cell, a 4:1 select of {~a_e0, a_f} by 16-bit groups. Left to synthesis
  // the zero fill was a synchronous clear: na[k]~N -> ShiftLeft0~0 (40 loads) -> q1_alo / q1_ahi's sclr (s8x_s8 at 100 MHz:
  // rsx_q -> u_cb0 -> u_czb -> u_cn0 -> na[0]~0 -> ShiftLeft0~0 -> q1_alo[8]'s sclr, -0.588 ns; 25 rows on s8). The count
  // enters at the same depth (the map had folded in_acn's select into na); each bit is one cell after na_s, into D.
  function automatic logic [63:0] fsa_na();                 // {acf, acx, ahc, acn_rsx, in_afl, in_afl}
    for (int n = 0; n < 64; n++) fsa_na[n] = n[0] ? n[2] : (n[3] ? n[4] : n[5]);
  endfunction
  // (fsl) masks, inputs listed i5 .. i0: 0 sl0 {ccn0, ccn1, za, za, cfl, hc}; 1 sl1 {ccn0, ccn1, zb, za, cfl,
  // hc}; 2 sl2 {c2, zc, zb, za, cfl, hc}; 3 na_s[1] {acf1, acx1, ahc, zb, za, afl}; 4 na_s[0] {nq0, nq0, zc, zb, za,
  // afl}; 5 nq0 {acf0, acx0, ahc x4}; 6 c2 {ccn1, ccn0 x5}
  function automatic logic [63:0] fsl_m(input int k);
    for (int n = 0; n < 64; n++)
      case (k)
        0: fsl_m[n] = n[0] && (n[1] ? n[2] : (!n[4] && !n[5]));
        1: fsl_m[n] = n[0] && (n[1] ? (!n[2] && n[3]) : (!n[4] && n[5]));
        2: fsl_m[n] = n[0] && (n[1] ? (!n[2] && !n[3] && n[4]) : n[5]);
        3: fsl_m[n] = n[0] ? (!n[1] && !n[2]) : (n[3] ? n[4] : n[5]);
        4: fsl_m[n] = n[0] ? (!n[1] && (n[2] || !n[3])) : n[4];
        5: fsl_m[n] = n[0] ? n[4] : n[5];
        default: fsl_m[n] = n[5] && !n[0];
      endcase
  endfunction
  generate if (CLI) begin : g_fsc
    wire [52:0] dc = {~c_e0r, in_c[51:0]};
    wire [52:0] da = {~a_e0, a_f};
    // (fsl) the selects from the zone tests (tools/fsl24b.py): na_s[1] one cell {in_afl, za, zb, in_ahc, acx1,
    // acf1}; na_s[0] one cell {in_afl, za, zb, zc, nq0}, nq0 = in_ahc ? in_acx[0] : in_acf[0]; sl0 {has_c, in_cfl, za,
    // ccn1, ccn0}, sl1 {has_c, in_cfl, za, zb, ccn1, ccn0}, sl2 {has_c, in_cfl, za, zb, zc, c2}, c2 = in_ccn == 2
    wire [1:0]  na_s;
    wire        fsl_nq0, fsl_c2;
    ppc_lut6c #(.M (fsl_m(5))) u_nq0 (.i ({in_acf[0], in_acx[0], in_ahc, in_ahc, in_ahc, in_ahc}), .o (fsl_nq0));
    ppc_lut6c #(.M (fsl_m(6))) u_c2q (.i ({in_ccn[1], in_ccn[0], in_ccn[0], in_ccn[0], in_ccn[0], in_ccn[0]}), .o (fsl_c2));
    ppc_lut6c #(.M (fsl_m(3))) u_na1 (.i ({in_acf[1], in_acx[1], in_ahc, cn_zb, cn_za, in_afl}), .o (na_s[1]));
    ppc_lut6c #(.M (fsl_m(4))) u_na0 (.i ({fsl_nq0, fsl_nq0, cn_zc, cn_zb, cn_za, in_afl}), .o (na_s[0]));
    wire [2:0]  sl;
    ppc_lut6c #(.M (fsl_m(0))) u_sl0 (.i ({in_ccn[0], in_ccn[1], cn_za, cn_za, in_cfl, has_c}), .o (sl[0]));
    ppc_lut6c #(.M (fsl_m(1))) u_sl1 (.i ({in_ccn[0], in_ccn[1], cn_zb, cn_za, in_cfl, has_c}), .o (sl[1]));
    ppc_lut6c #(.M (fsl_m(2))) u_sl2 (.i ({fsl_c2, cn_zc, cn_zb, cn_za, in_cfl, has_c}), .o (sl[2]));
`ifdef VERILATOR
    for (fsc_k = 0; fsc_k < 3; fsc_k++) begin : g_slk
      always_ff @(posedge clk)
        if (!rst && sl[fsc_k] != (has_c && ((in_cfl ? cn_rsx : in_ccn) == 2'(fsc_k)))) $fatal(1, "fsl: sl[%0d]", fsc_k);
    end
    always_ff @(posedge clk)
      if (!rst && na_s != (in_afl ? cn_rsx : in_ahc ? in_acx : in_acf)) $fatal(1, "fsl: na_s");
`endif
    for (fsc_b = 0; fsc_b < 53; fsc_b++) begin : g_b
      localparam int ND = fsc_b / 16 + 1;                          // terms d[fsc_b], d[fsc_b - 16], ... that exist
      ppc_lut6c #(.M (fsc_mx(ND))) u_a (.i ({da[ND > 3 ? fsc_b - 48 : fsc_b], da[ND > 2 ? fsc_b - 32 : fsc_b],
                                            da[ND > 1 ? fsc_b - 16 : fsc_b], da[fsc_b], na_s[1], na_s[0]}), .o (a_nq[fsc_b]));
      if (fsc_b < 48) begin : g_lo
        ppc_lut6c #(.M (fsc_oh(ND))) u_c (.i ({dc[ND > 2 ? fsc_b - 32 : fsc_b], dc[ND > 1 ? fsc_b - 16 : fsc_b], dc[fsc_b], sl[2], sl[1], sl[0]}),
                                          .o (c_nq[fsc_b]));
      end else begin : g_hi
        wire shr, shc;
        ppc_lut6c #(.M (fsc_mx(4))) u_r (.i ({dc[fsc_b - 48], dc[fsc_b - 32], dc[fsc_b - 16], dc[fsc_b], cn_rsx[1], cn_rsx[0]}), .o (shr));
        ppc_lut6c #(.M (fsc_mx(4))) u_k (.i ({dc[fsc_b - 48], dc[fsc_b - 32], dc[fsc_b - 16], dc[fsc_b], in_ccn[1], in_ccn[0]}), .o (shc));
        ppc_lut6c #(.M (fsc_ch(fsc_b == 52))) u_o (.i ({shr, shr, shc, shr, in_cfl, has_c}), .o (c_nq[fsc_b]));
      end
    end
  end else begin : g_nfsc
    assign a_nq = a_n0;  assign c_nq = c_n0;
  end endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (a_nq != a_n0 || c_nq != c_n0)) $fatal(1, "fsc: the shift cells against the shift");
`endif
  wire        pa_n0 = has_a & a_nan, pb_n0 = has_b & b_nan, pc_n0 = has_c & c_nan;
  wire [51:0] nanf0 = pa_n0 ? a_f : pb_n0 ? b_f : pc_n0 ? c_f : 52'd0;
  wire [7:0]  shcv0 = (sh_cvt > exp_t'(255)) ? 8'd255 : sh_cvt[7:0];
  // frB, or (not fctiw) a NaN operand's fraction quieted in its place: the special result's fraction
  // (bits 50:0 are frA's, frC's or frB's: one select per bit from two decisions; frB's NaN is frB's own fraction)
  wire        b0_sa = ~cvt & pa_n0, b0_sc = ~cvt & ~pa_n0 & ~pb_n0 & pc_n0, b0_nan = ~cvt & (pa_n0 | pb_n0 | pc_n0);
  // (bnc2) bits 50:0 as fixed cells of the three NaN terms and the three fractions, b0_sc gone from them:
  // bnc's cells were LUT(pa_n0, b0_sc, a_f, b_f, c_f), b0_sc a LUT after pc_n0 / pb_n0 with 53 loads, and the class
  // chain into q1.b ran through it on 42 of 43 failing paths of r5stk4_s6 and every one of r5stk4_s1's 56 (fc_q ->
  // the class tests -> cl_c.nan -> b0_sc~1 (51 loads) -> g_bnc -> q1.b, -0.822 ns; the rule found bnc's cell on the
  // worst, -1.134 on s6). Each bit is pa ? a_f : (!pb & pc) ? frC : b_f: under cvt pa_n0 and pc_n0 are 0 (has_a,
  // has_c), so b0_sa / b0_sc are not needed; with pc_n0 set has_c is 1, so frC's raw bit stands for c_f.
  // (bnc3) frC's NaN raw (kc.nan) in the cell, has_c folded into frB's term (pbx = pb_n0 | ~has_c): bnc2's map built
  // pc_n0 = has_c & kc.nan as a LUT of its own (k1.c_nan), so the class chain into q1.b stayed at 8. With pbx set the
  // bit is frB's whichever frC's class (no frC: has_c 0; under cvt has_a and has_c are both 0).
  wire        pbx_n0 = pb_n0 | ~has_c;
  function automatic logic [63:0] bnc_mask();   // {kc.nan, pbx_n0, pa_n0, in_c, b_f, a_f}
    for (int n = 0; n < 64; n++) bnc_mask[n] = n[3] ? n[0] : (!n[4] && n[5]) ? n[2] : n[1];
  endfunction
  localparam logic [63:0] BNC_M = bnc_mask();
  wire [50:0] b0_nf;
  genvar bnk;
  generate
  // (pnx) with PNX the cells read the core's three terms, each made in one cell after the NaN tests (the
  // bypass select, has_* from registers loaded with ex_u): bnc's mask unchanged, since its (!pbx_n0 & kc.nan) =
  // (!pb_n0 & has_c & kc.nan) = !pb_n0 & pc_n0. pa_n0 / pbx_n0 were a LUT of the op's decode after the core's select
  // cell (rq33_120: rsx_q -> u_clo -> u_cda -> pa_n0 -> g_bnc -> q1.b, L6; fb_q -> u_clb -> u_cdb -> pbx_n0 -> g_bnc, L5,
  // -1.69 ns at 120 MHz); kc.nan's path (u_csc) keeps its depth. pa_n0 / pb_n0 / pbx_n0 stay for their other readers.
  wire bn_c = PNX ? in_pnx[2] : kc.nan, bn_b = PNX ? in_pnx[1] : pbx_n0, bn_a = PNX ? in_pnx[0] : pa_n0;
  for (bnk = 0; bnk < 51; bnk = bnk + 1) begin : g_bnc
    ppc_lut6c #(.M (BNC_M)) u_bn (.i ({bn_c, bn_b, bn_a, in_c[bnk], b_f[bnk], a_f[bnk]}), .o (b0_nf[bnk]));
  end
  endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (PNX && !rst && in_pnx != {has_c & kc.nan, has_b & b_nan, has_a & a_nan})
      $fatal(1, "pnx: in_pnx %b against the op's terms %b", in_pnx, {has_c & kc.nan, has_b & b_nan, has_a & a_nan});
`endif
  wire [52:0] b0_n0 = {~b0_nan & ~b_e0, b0_nan | (b0_sa ? a_f[51] : b0_sc ? c_f[51] : b_f[51]), b0_nf};
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && in_valid && b0_nf != (b0_sa ? a_f[50:0] : b0_sc ? c_f[50:0] : b_f[50:0]))
    $fatal(1, "bnc3: b0's fraction cells");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (IT && !rst && in_valid && b0_n0 != ((~cvt & (pa_n0 | pb_n0 | pc_n0)) ? {1'b0, nanf0 | (52'd1 << 51)} : {~b_e0, b_f}))
    $fatal(1, "ppc_fpu_fma: b0 by bit");
`endif

  typedef struct packed {
    logic [52:0] b;                 // frB, or the NaN operand's fraction quieted
    logic [1:0]  na, nc;
    logic [5:0]  nb;
    exp_t        esum, ep00, ebm;  // ebm: frB's exponent - 160
    logic [7:0]  shcv;
    cls_t        k;
  } r1i_t;

  // IT: an addend place clamped to 0 ... 108
  function automatic logic [63:0] fuq_mask();               // (fuq2) i = {u_s, special, u_n, u_t, sgn, pl_ns}:
    for (int n = 0; n < 64; n++) fuq_mask[n] = n[4] ? n[5] : (!n[0] || n[1]) ? n[2] : n[3];   // top = !pl_ns || sgn
  endfunction
  localparam logic [63:0] FUQ_M = fuq_mask();
  function automatic logic [63:0] fsp_mask();               // (fuq3) i = {nan_any, pinf, imz, b_inf, has_b, cvt}
    for (int n = 0; n < 64; n++) fsp_mask[n] = !n[0] && (n[5] || n[4] || n[3] || (n[1] && n[2]));
  endfunction
  localparam logic [63:0] FSP_M = fsp_mask();
  function automatic logic [6:0] uclamp(input exp_t x);
    uclamp = (x < 0) ? 7'd0 : (x > exp_t'(108)) ? 7'd108 : x[6:0];
  endfunction
  typedef struct packed {
    logic [53:0]  ll, x;
    logic [51:0]  hh;
    logic [177:0] alc;
    logic         cst;
    logic [3:0]   shf;
    logic         pon;
    exp_t         e0;
    logic         sp, sb, effsub;
    side_t        sd;
  } r2_t;

  typedef struct packed {
    logic [105:0] p;
    logic [161:0] al;
    exp_t         e0;
    logic         sp, sb, effsub;
    side_t        sd;
  } r3_t;

  typedef struct packed {
    logic [81:0] t1, t2;
    logic        c1, c2;
    logic [80:0] p_hi, a_hi;         // bits 162:82 of pw, alw
    logic [7:0]  sden;
    logic        cap;
    exp_t        e0;
    logic        sp, sb, effsub;
    side_t       sd;
  } r4a_t;

  // what the front hands R4 (beside the divider's injection)
  logic         f4_v, v_pre4b;
  logic [161:0] f4_s;
  logic         f4_sign, f4_effsub, f4_cap;
  exp_t         f4_e0;
  logic [7:0]   f4_sden;
  side_t        f4_sd;

  generate if (!IT) begin : g_pf
  // ============================================================ the pipelined front (S1a ... S4b)
  r1a_t r1a_q;
  logic r1a_v;
  if (P1A) begin : g_r1a
    always_ff @(posedge clk) begin
      if (rst) r1a_v <= 1'b0;
      else     r1a_v <= in_valid;
      r1a_q <= s1a_d;
    end
  end else begin : g_c1a
    assign r1a_v = in_valid;
    assign r1a_q = s1a_d;
  end

  // ================================================================= S1b
  cls_t kq;
  assign kq = r1a_q.k;

  // special operands: NaN priority frA, frB, frC [PEM 3.3.1.7]; the product
  // meets the addend as two separate instructions would [PEM D-4]
  wire pa_nan  = kq.has_a & kq.a_nan;
  wire pb_nan  = kq.has_b & kq.b_nan;
  wire pc_nan  = kq.has_c & kq.c_nan;
  wire nan_any = pa_nan | pb_nan | pc_nan;
  wire vxsnan  = (kq.has_a & kq.a_snan) | (kq.has_b & kq.b_snan) | (kq.has_c & kq.c_snan);

  wire sp_  = kq.a_s ^ kq.c_s;                 // product sign
  wire sbe  = kq.b_s ^ kq.subb;                // addend sign as added
  wire imz  = kq.has_a & kq.has_c & ~kq.a_nan & ~kq.c_nan & ((kq.a_inf & kq.c_zero) | (kq.a_zero & kq.c_inf));
  wire pinf = kq.has_a & (kq.a_inf | kq.c_inf) & ~kq.a_nan & ~(kq.has_c & kq.c_nan) & ~imz;
  wire isi  = kq.has_b & pinf & kq.b_inf & (sp_ != sbe);
  wire binf = kq.has_b & kq.b_inf;

  // fctiw: NaN and infinity are invalid converts; |frB| >= 2^53 never fits
  wire cvt_nan = kq.cvt & kq.b_nan;
  wire cvt_spc = kq.cvt & (kq.b_nan | kq.b_inf);
  wire cvt_big = kq.cvt & ~kq.b_e1 & (r1a_q.eb0 > exp_t'(52));

  wire special = ~kq.cvt & (nan_any | imz | isi | pinf | binf);
  // the special result's sign, and which fraction it takes
  logic       sp_sign;
  logic [1:0] sp_sel;   // 0 frA's NaN, 1 frB's, 2 frC's, 3 none (default QNaN or infinity)
  always_comb begin
    if (pa_nan)          begin sp_sign = kq.a_s;  sp_sel = 2'd0; end
    else if (pb_nan)     begin sp_sign = kq.b_s;  sp_sel = 2'd1; end
    else if (pc_nan)     begin sp_sign = kq.c_s;  sp_sel = 2'd2; end
    else if (imz | isi)  begin sp_sign = 1'b0; sp_sel = 2'd3; end
    else if (pinf)       begin sp_sign = sp_;  sp_sel = 2'd3; end
    else                 begin sp_sign = sbe;  sp_sel = 2'd3; end
  end

  // Which of product and addend take part. A zero product still has a sign
  // (the zero-sum rule) but no value; an absent one (frsp, fctiw) takes the
  // addend's sign, so the operation is an addition.
  wire prod_on   = kq.has_a & ~special;
  wire prod_live = prod_on & ~kq.a_zero & ~kq.c_zero;
  wire add_on    = special | (kq.has_b & ~kq.b_zero);
  wire r_sp      = special ? sp_sign : (kq.has_a ? sp_ : sbe);
  wire r_sb      = special ? sp_sign : (kq.has_b ? sbe : sp_);
  wire effsub    = ~special & (r_sp ^ r_sb);

  side_t s1_sd;
  always_comb begin
    s1_sd          = '0;
    s1_sd.tag      = kq.tag;
    s1_sd.single   = kq.single_e;
    s1_sd.negr     = kq.negr;
    s1_sd.cvt      = kq.cvt;
    s1_sd.cvt_spc  = cvt_spc;
    s1_sd.cvt_nan  = cvt_nan;
    s1_sd.cvt_big  = cvt_big;
    s1_sd.special  = special;
    s1_sd.sp_isnan = nan_any | imz | isi;
    s1_sd.rmode    = kq.cvtz ? 2'b01 : kq.ctl[1:0];
    s1_sd.ve       = kq.ctl[7];
    s1_sd.oe       = kq.ctl[6];
    s1_sd.ue       = kq.ctl[5];
    s1_sd.ze       = kq.ctl[4];
    s1_sd.ni       = kq.ctl[2];
    s1_sd.xx_en    = 1'b1;
    s1_sd.invalid  = vxsnan | imz | isi | cvt_spc;
    s1_sd.exc.vxsnan = vxsnan;
    s1_sd.exc.vximz  = imz;
    s1_sd.exc.vxisi  = isi;
    s1_sd.exc.vxcvi  = cvt_spc;
  end

  wire [52:0] a_nrm = r1a_q.a << {r1a_q.na, 4'b0000};
  wire [52:0] c_nrm = r1a_q.c << {r1a_q.nc, 4'b0000};
  wire [52:0] b_nrm = r1a_q.b << r1a_q.nb;

  exp_t ep0, ebn, sh_raw;
  // the normalise amounts, summed on 8 bits first so only one 14-bit add follows
  wire [7:0] sac = {1'b0, {1'b0, r1a_q.na} + {1'b0, r1a_q.nc}, 4'b0000};
  wire [7:0] sbb = {2'b00, r1a_q.nb};
  assign ep0    = r1a_q.ep00 - exp_t'({6'd0, sac});
  assign ebn    = r1a_q.eb0 - exp_t'({6'd0, sbb});
  assign sh_raw = r1a_q.esum + exp_t'({6'd0, sbb}) - exp_t'({6'd0, sac});

  // V[i] weighs 2^(E0 + i - 1). Product-anchored E0 = ep0, the addend's hidden
  // bit then at V[161 - sh], sh = ep0 - eb + 160. Addend-anchored E0 = eb - 160.
  // fctiw: V[161] weighs 2^52, so the integer's LSB lands on the double LSB.
  exp_t e0;
  logic [7:0] sh, sh_o;
  wire spc1 = special;
  always_comb begin
    if (kq.cvt) begin
      e0 = exp_t'(-108);
      sh_o = (r1a_q.sh_cvt > exp_t'(255)) ? 8'd255 : r1a_q.sh_cvt[7:0];
    end else if (spc1 || !prod_live) begin
      e0 = ebn - exp_t'(160);
      sh_o = 8'd0;
    end else if (!add_on || sh_raw < 0) begin
      e0 = add_on ? (ebn - exp_t'(160)) : ep0;
      sh_o = add_on ? 8'd0 : 8'd255;
    end else begin
      e0 = ep0;
      sh_o = (sh_raw > exp_t'(255)) ? 8'd255 : sh_raw[7:0];
    end
  end
  // sh as above with the special-operand decision last (timing, study R104: kq's classes through
  // imz, pinf, isi and special into the coarse shift copies was a 110 MHz system build's FPU path).
  // Where special is clear, prod_live is has_a & ~a_zero & ~c_zero and add_on is has_b & ~b_zero.
  wire       pl_ns = kq.has_a & ~kq.a_zero & ~kq.c_zero;
  wire       ab_ns = kq.has_b & ~kq.b_zero;
  wire [7:0] sh_ns = !pl_ns ? 8'd0 : !ab_ns ? 8'd255 : (sh_raw < 0) ? 8'd0 :
                     (sh_raw > exp_t'(255)) ? 8'd255 : sh_raw[7:0];
  wire [7:0] sh_cv = (r1a_q.sh_cvt > exp_t'(255)) ? 8'd255 : r1a_q.sh_cvt[7:0];
  assign sh = kq.cvt ? sh_cv : (sh_ns & {8{~special}});
`ifdef R104_CHECK
  always_ff @(posedge clk) if (!rst && r1a_v && sh != sh_o) $fatal(1, "fma sh restructured");
`endif

  // a NaN operand quieted, the default QNaN, or zero (infinity)
  logic [51:0] sp_frac;
  always_comb
    case (sp_sel)
      2'd0:    sp_frac = r1a_q.a[51:0] | (52'd1 << 51);
      2'd1:    sp_frac = r1a_q.b[51:0] | (52'd1 << 51);
      2'd2:    sp_frac = r1a_q.c[51:0] | (52'd1 << 51);
      default: sp_frac = s1_sd.sp_isnan ? (52'd1 << 51) : 52'd0;
    endcase
  wire [52:0] b_use = spc1 ? {1'b0, sp_frac} : (add_on ? b_nrm : 53'd0);

  // ------------------------------------------------------------- R1
  // DSP operands: 53 = 26 + 27 bits each. The product is forced to zero in S3
  // (pon), not on the DSP inputs: gated here it sat behind the special-operand
  // logic, 0.4 ns over.
  logic [26:0] r1_alo, r1_clo;
  logic [25:0] r1_ahi, r1_chi;
  logic [52:0] r1_b;
  logic [7:0]  r1_sh;
  // the coarse shift drives 178 muxes and 53 compares: a copy per slice
  // (one register missed 120 MHz by 0.21 ns on its fanout)
  (* preserve *) logic [3:0] r1_shc [4];
  exp_t        r1_e0;
  logic        r1_v, r1_sp, r1_sb, r1_effsub, r1_pon;
  side_t       r1_sd;

  always_ff @(posedge clk) begin
    if (rst) r1_v <= 1'b0;
    else     r1_v <= r1a_v;
    r1_alo    <= a_nrm[26:0];
    r1_ahi    <= a_nrm[52:27];
    r1_pon    <= prod_on;
    r1_clo    <= c_nrm[26:0];
    r1_chi    <= c_nrm[52:27];
    r1_b      <= b_use;
    r1_sh     <= sh;
    for (int k = 0; k < 4; k++) r1_shc[k] <= sh[7:4];
    r1_e0     <= e0;
    r1_sp     <= r_sp;
    r1_sb     <= r_sb;
    r1_effsub <= effsub;
    r1_sd     <= s1_sd;
  end

  // ================================================================== S2
  // Four 27x27 products. The two middle ones have the same weight; written as
  // one sum they map onto two DSP blocks joined by the chain-out adder.
  wire [53:0] pp_ll = r1_alo * r1_clo;
  wire [51:0] pp_hh = r1_ahi * r1_chi;
  wire [53:0] pp_x  = r1_alo * r1_chi + r1_ahi * r1_clo;

  // Coarse alignment: the addend at V[161:109] of a frame extended 16 places
  // below V[0], shifted right by 16 * sh[7:4]. Bits that leave the extension
  // are the coarse sticky -- a compare per addend bit (bit i sits at 125 + i
  // and is lost when that is below 16k), not a second shifter (fp_add R512).
  logic [177:0] alc_k [4];
  logic [177:0] alc;
  always_comb begin
    for (int k = 0; k < 4; k++) alc_k[k] = {r1_b, 125'd0} >> {r1_shc[k], 4'b0000};
    for (int i = 0; i < 178; i++) alc[i] = alc_k[i / 45][i];
  end
  logic [52:0] c_lost;
  always_comb
    for (int i = 0; i < 53; i++) c_lost[i] = (9'(i) + 9'd125 < {1'b0, r1_shc[3], 4'b0000});
  wire cst2 = |(r1_b & c_lost);


  r2_t  s2_d, r2_q;
  logic r2_v;
  always_comb begin
    s2_d.ll = pp_ll;  s2_d.x = pp_x;  s2_d.hh = pp_hh;
    s2_d.alc = alc;  s2_d.cst = cst2;  s2_d.shf = r1_sh[3:0];  s2_d.pon = r1_pon;
    s2_d.e0 = r1_e0;  s2_d.sp = r1_sp;  s2_d.sb = r1_sb;  s2_d.effsub = r1_effsub;  s2_d.sd = r1_sd;
  end

  if (P2) begin : g_r2
    always_ff @(posedge clk) begin
      if (rst) r2_v <= 1'b0;
      else     r2_v <= r1_v;
      r2_q <= s2_d;
    end
  end else begin : g_c2
    assign r2_v = r1_v;
    assign r2_q = s2_d;
  end

  // ================================================================== S3
  wire [105:0] prod = r2_q.pon ? ({r2_q.hh, r2_q.ll} + {25'd0, r2_q.x, 27'd0}) : 106'd0;

  // Fine alignment by sh[3:0]. Every bit of the frame that ends at or below
  // V[0] (frame position 16) is sticky: the extension always, and a frame bit
  // j in 17..31 when j - 16 <= shift.
  wire [177:0] alf = r2_q.alc >> r2_q.shf;
  logic [15:0] f_lost;
  always_comb
    for (int j = 0; j < 16; j++) f_lost[j] = (5'(j) + 5'd1 <= {1'b0, r2_q.shf});
  wire ast3 = r2_q.cst | (|r2_q.alc[16:0]) | (|(r2_q.alc[32:17] & f_lost));
  wire [161:0] al3 = {alf[177:17], ast3};


  r3_t  s3_d, r3_q;
  logic r3_v;
  always_comb begin
    s3_d.p = prod;  s3_d.al = al3;
    s3_d.e0 = r2_q.e0;  s3_d.sp = r2_q.sp;  s3_d.sb = r2_q.sb;  s3_d.effsub = r2_q.effsub;  s3_d.sd = r2_q.sd;
  end

  if (P3) begin : g_r3
    always_ff @(posedge clk) begin
      if (rst) r3_v <= 1'b0;
      else     r3_v <= r2_v;
      r3_q <= s3_d;
    end
  end else begin : g_c3
    assign r3_v = r2_v;
    assign r3_q = s3_d;
  end

  // ================================================================= S4a
  // T1 = P + addend or P - addend; T2 = addend - P (used when T1 < 0); 163
  // bits with bit 162 the sign. Two binary adders, cut at bit 82.
  wire [162:0] pw   = {56'd0, r3_q.p, 1'b0};
  wire [162:0] alw  = {1'b0, r3_q.al};
  wire         sub4 = r3_q.effsub;
  wire [162:0] alx  = sub4 ? ~alw : alw;

  // (SH4: from the shared pair below, in the cycles no op is in S4b)
  wire [82:0]  t1_lo, t2_lo;
  wire [82:0]  sh_t1, sh_t2;                            // SH4: the shared pair's outputs

  // The denormal cap (doubles, UE=0): V[161] may weigh no less than 2^-1022.
  // E0 is raised to -1182 if it is lower; s_den = E0 + 1182 is how far the
  // normalise shift may go. Over 161 it never limits. Formed here, a stage
  // before it is used, so S4b only selects it (the iterative unit forms its
  // own the same way).
  wire  cap4a = ~r3_q.sd.single & ~r3_q.sd.ue & ~r3_q.sd.special & ~r3_q.sd.cvt;
  exp_t e0c4a, sden4a;
  assign e0c4a  = (cap4a && r3_q.e0 < exp_t'(-1182)) ? exp_t'(-1182) : r3_q.e0;
  assign sden4a = e0c4a + exp_t'(1182);


  r4a_t s4a_d, r4a_q;
  logic r4a_v;
  always_comb begin
    s4a_d.t1 = t1_lo[81:0];  s4a_d.c1 = t1_lo[82];
    s4a_d.t2 = t2_lo[81:0];  s4a_d.c2 = t2_lo[82];
    s4a_d.p_hi = pw[162:82];  s4a_d.a_hi = alw[162:82];
    s4a_d.sden = (!cap4a || sden4a > exp_t'(161)) ? 8'd255 : sden4a[7:0];
    s4a_d.cap = cap4a;
    s4a_d.e0 = e0c4a;  s4a_d.sp = r3_q.sp;  s4a_d.sb = r3_q.sb;  s4a_d.effsub = sub4;  s4a_d.sd = r3_q.sd;
  end

  if (P4A) begin : g_r4a
    always_ff @(posedge clk) begin
      if (rst) r4a_v <= 1'b0;
      else     r4a_v <= r3_v;
      r4a_q <= s4a_d;
    end
  end else begin : g_c4a
    assign r4a_v = r3_v;
    assign r4a_q = s4a_d;
  end

  // ================================================================= S4b
  wire [80:0] x_hi  = r4a_q.effsub ? ~r4a_q.a_hi : r4a_q.a_hi;
  wire [80:0] t1_hi, t2_hi;
  if (SH4) begin : g_sh4
    // one pair of 83-bit adders: the op in S4b's high halves when there is one (r4a_v), else S4a's low halves; the
    // two are never in those stages together (ops two or more cycles apart)
    wire        hi = r4a_v;
    wire [82:0] a1 = hi ? {2'b00, r4a_q.p_hi} : {1'b0, pw[81:0]};
    wire [82:0] b1 = hi ? {2'b00, x_hi}       : {1'b0, alx[81:0]};
    wire [82:0] a2 = hi ? {2'b00, r4a_q.a_hi} : {1'b0, alw[81:0]};
    wire [82:0] b2 = hi ? {2'b00, ~r4a_q.p_hi} : {1'b0, ~pw[81:0]};
    assign sh_t1 = a1 + b1 + {82'd0, hi ? r4a_q.c1 : sub4};
    assign sh_t2 = a2 + b2 + {82'd0, hi ? r4a_q.c2 : 1'b1};
    assign t1_lo = sh_t1;  assign t2_lo = sh_t2;
    assign t1_hi = sh_t1[80:0];  assign t2_hi = sh_t2[80:0];
    // synthesis translate_off
    always_ff @(posedge clk) if (!rst && r4a_v && r3_v) $fatal(1, "ppc_fpu_fma SH4: ops in S4a and S4b together");
    initial if (!P4A) $error("ppc_fpu_fma: SH4 needs P4A");
    // synthesis translate_on
  end else begin : g_sep4
    assign t1_lo = {1'b0, pw[81:0]} + {1'b0, alx[81:0]} + {82'd0, sub4};
    assign t2_lo = {1'b0, alw[81:0]} + {1'b0, ~pw[81:0]} + 83'd1;
    assign t1_hi = r4a_q.p_hi + x_hi + {80'd0, r4a_q.c1};
    assign t2_hi = r4a_q.a_hi + ~r4a_q.p_hi + {80'd0, r4a_q.c2};
    assign sh_t1 = '0;  assign sh_t2 = '0;
  end
  wire        neg4  = r4a_q.effsub & t1_hi[80];
  assign f4_v      = r4a_v;
  assign v_pre4b   = P4A ? r3_v : P3 ? r2_v : P2 ? r1_v : r1a_v;
  assign f4_s      = neg4 ? {t2_hi[79:0], r4a_q.t2} : {t1_hi[79:0], r4a_q.t1};
  assign f4_sign   = neg4 ? r4a_q.sb : r4a_q.sp;
  assign f4_effsub = r4a_q.effsub;
  assign f4_e0     = r4a_q.e0;
  assign f4_sden   = r4a_q.sden;
  assign f4_cap    = r4a_q.cap;
  assign f4_sd     = r4a_q.sd;
  end else begin : g_it
    // ============================================================ the iterative front (IT)
    // One op every three cycles or more (ppc_fpu_fast rule 8 with DS = 3), R4 still six cycles after issue. Cycle c0
    // is S1a above plus the multiplicands normalised (so the products run in c1, a cycle earlier than the pipelined
    // front's) and a NaN operand's fraction put in frB's place; R1a then holds the op for c1 ... c3 (the next op
    // reaches c0 no earlier than c3), so the special operands, E0 and the addend's places are formed from it in each
    // of those cycles by the same logic. c2 and c3: the product's sum, its low 54 bits then its high 52, on one adder;
    // c2 ... c4: the funnel places the addend into the window 55 bits a cycle; c3 ... c5: T1 / T2 on one pair of
    // 55-bit adders, a chunk a cycle, low first, the carries registered; c5 the sign and the select into R4. Each
    // register a later cycle reads holds its op until the next op overwrites it, three or more cycles on.
    //
    // The addend is placed without being normalised first: frB's bit i goes to V[109 + i - d], d = sh - nb, sh the
    // pipelined front's alignment shift and nb its normalise count, so one funnel does both shifts. Chunk j
    // (V[55j + 54 : 55j]) bit k is frB[k + d - 109 + 55j]; u_j = clamp(d - 54 + 55j, 0, 108) selects it from
    // {55 zeros, frB, 55 zeros}, and V[0] is the sticky: every bit i with i + 55 <= u_0. The window is bit for bit the
    // pipelined front's (the bench's miter compares R4 with k1t's unit every cycle, DF_MITER).

    // ---------------------------------------------------------------- R1a: c0 -> c1 ... c3 (loaded at the end of c0)
    r1i_t        q1;
    logic        v1, v2, v3, v4, v5;                   // an op in c1 ... c5
    logic [26:0] q1_alo, q1_clo;                       // the DSPs' operand registers (nothing else reads them)
    logic [25:0] q1_ahi, q1_chi;
    always_ff @(posedge clk) begin
      if (rst) begin v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; v4 <= 1'b0; v5 <= 1'b0; end
      else     begin v1 <= in_valid; v2 <= v1; v3 <= v2; v4 <= v3; v5 <= v4; end
      // held in c1 and c2, loaded in every other cycle: an op's c0 never falls in another's c1 or c2, and the enable
      // is two registers, not the core's late in_valid (core.wb_got -> q1_alo -2.27 ns at 140 standalone with it)
      if (!v1 && !v2) begin
        q1.b    <= b0_n0;
        q1.na   <= na;  q1.nc <= nc;  q1.nb <= nb;
        q1.esum <= esum_f;  q1.ep00 <= ep00;  q1.ebm <= eb0 - exp_t'(160);  q1.shcv <= shcv0;   // (fes; esx: less es_off)
        q1.k    <= k1;
        q1_alo  <= a_nq[26:0];  q1_ahi <= a_nq[52:27];     // (fsc) the shift cells
        q1_clo  <= c_nq[26:0];  q1_chi <= c_nq[52:27];
      end
    end

    // ---------------------------------------------------------------- c1 ... c3: from R1a
    cls_t kq;
    assign kq = q1.k;
    // special operands, as the pipelined front's S1b [PEM 3.3.1.7, D-4]
    wire pa_nan  = kq.has_a & kq.a_nan;
    wire pb_nan  = kq.has_b & kq.b_nan;
    wire pc_nan  = kq.has_c & kq.c_nan;
    wire nan_any = pa_nan | pb_nan | pc_nan;
    wire vxsnan  = (kq.has_a & kq.a_snan) | (kq.has_b & kq.b_snan) | (kq.has_c & kq.c_snan);
    wire sp_  = kq.a_s ^ kq.c_s;
    wire sbe  = kq.b_s ^ kq.subb;
    wire imz  = kq.has_a & kq.has_c & ~kq.a_nan & ~kq.c_nan & ((kq.a_inf & kq.c_zero) | (kq.a_zero & kq.c_inf));
    wire pinf = kq.has_a & (kq.a_inf | kq.c_inf) & ~kq.a_nan & ~(kq.has_c & kq.c_nan) & ~imz;
    wire isi  = kq.has_b & pinf & kq.b_inf & (sp_ != sbe);
    wire binf = kq.has_b & kq.b_inf;
    wire cvt_nan = kq.cvt & kq.b_nan;
    wire cvt_spc = kq.cvt & (kq.b_nan | kq.b_inf);
    wire cvt_big = kq.cvt & ~kq.b_e1 & (q1.ebm > exp_t'(-108));    // E(frB) > 52
    wire special = ~kq.cvt & (nan_any | imz | isi | pinf | binf);
    logic sp_sign;
    always_comb begin
      if (pa_nan)          sp_sign = kq.a_s;
      else if (pb_nan)     sp_sign = kq.b_s;
      else if (pc_nan)     sp_sign = kq.c_s;
      else if (imz | isi)  sp_sign = 1'b0;
      else if (pinf)       sp_sign = sp_;
      else                 sp_sign = sbe;
    end
    wire prod_on   = kq.has_a & ~special;
    wire prod_live = prod_on & ~kq.a_zero & ~kq.c_zero;
    wire add_on    = special | (kq.has_b & ~kq.b_zero);
    wire r_sp      = special ? sp_sign : (kq.has_a ? sp_ : sbe);
    wire r_sb      = special ? sp_sign : (kq.has_b ? sbe : sp_);
    wire effsub    = ~special & (r_sp ^ r_sb);

    side_t s1_sd;
    always_comb begin
      s1_sd          = '0;
      s1_sd.tag      = kq.tag;
      s1_sd.single   = kq.single_e;
      s1_sd.negr     = kq.negr;
      s1_sd.cvt      = kq.cvt;
      s1_sd.cvt_spc  = cvt_spc;
      s1_sd.cvt_nan  = cvt_nan;
      s1_sd.cvt_big  = cvt_big;
      s1_sd.special  = special;
      s1_sd.sp_isnan = nan_any | imz | isi;
      s1_sd.rmode    = kq.cvtz ? 2'b01 : kq.ctl[1:0];
      s1_sd.ve       = kq.ctl[7];
      s1_sd.oe       = kq.ctl[6];
      s1_sd.ue       = kq.ctl[5];
      s1_sd.ze       = kq.ctl[4];
      s1_sd.ni       = kq.ctl[2];
      s1_sd.xx_en    = 1'b1;
      s1_sd.invalid  = vxsnan | imz | isi | cvt_spc;
      s1_sd.exc.vxsnan = vxsnan;
      s1_sd.exc.vximz  = imz;
      s1_sd.exc.vxisi  = isi;
      s1_sd.exc.vxcvi  = cvt_spc;
    end

    exp_t ep0, ebn160, sh_raw;
    wire [7:0] sac = {1'b0, {1'b0, q1.na} + {1'b0, q1.nc}, 4'b0000};
    wire [7:0] sbb = {2'b00, q1.nb};
    assign ep0    = q1.ep00 - exp_t'({6'd0, sac});
    assign ebn160 = q1.ebm - exp_t'({6'd0, sbb});      // the pipelined front's ebn - 160
    // (esx) nsk = esum's offset less sac = (has_c ? -966 : 57) - 16 (na + nc), one fixed cell a bit of
    // {has_c, na, nc} (all registers of R1a), where sac's own LUT was: no register of its own (a probe had one at L6)
    exp_t nsk;
    for (nkb = 0; nkb < EW; nkb = nkb + 1) begin : g_nsk
      ppc_lut6c #(.M (nsk_mask(nkb))) u_nk (.i ({1'b0, kq.has_c, q1.na, q1.nc}), .o (nsk[nkb]));
    end
    assign sh_raw = q1.esum + exp_t'({6'd0, sbb}) + nsk;   // (esx) = esum + sbb - sac, one ternary
`ifdef VERILATOR
    always_ff @(posedge clk) if (!rst && nsk != exp_t'((kq.has_c ? exp_t'(-966) : exp_t'(57)) - exp_t'({6'd0, sac})))
      $fatal(1, "esx: nsk against the op's offset less sac");
`endif

    exp_t e0;
    always_comb begin
      if (kq.cvt)                       e0 = exp_t'(-108);
      else if (special || !prod_live)   e0 = ebn160;
      else if (!add_on || sh_raw < 0)   e0 = add_on ? ebn160 : ep0;
      else                              e0 = ep0;
    end

    // The addend's place for the chunk the funnel takes next cycle, u_j = clamp(d + cj): j = 0 in c1, 1 in c2, 2 in
    // c3 (cj = -54, 1, 56). d for the cases of the pipelined front's sh, each case's place formed and chosen last:
    // the product anchors E0 (d = esum - sac, sh_raw >= 0; beyond 255 every bit is sticky either way), the addend at
    // the window's top (d = -nb; a special's fraction d = 0), fctiw (d = sh_cv).
    // d = da + db: da = sh_cv, 0, 0 or esum; db = 0, 0, -nb or -sac; one ternary add with cj, one clamp
    wire  pl_ns = kq.has_a & ~kq.a_zero & ~kq.c_zero;
    wire  top   = ~pl_ns | (sh_raw < 0);
    exp_t cj, da, db, xu;
    assign cj = v1 ? exp_t'(-54) : v2 ? exp_t'(1) : exp_t'(56);
    assign da = kq.cvt ? exp_t'({6'd0, q1.shcv}) : (special || top) ? exp_t'(0) : q1.esum;
    assign db = (kq.cvt || special) ? exp_t'(0) : top ? (exp_t'(0) - exp_t'({8'd0, q1.nb})) : nsk;   // (esx: es_off - sac)
    assign xu = da + db + cj;
    // (fuq) u for each value of top, each with its own add and clamp, and top chosen last in a fixed cell of
    // its own two terms (pl_ns and sh_raw's sign) for each bit: through top -> da / db -> the ternary add -> the clamp
    // the operands' leading zeros were two carry chains and two LUTs deeper (r7stk13_s2: q1.na -> sac -> sh_raw ->
    // top (27 loads) -> Add20 -> Add19 -> the clamp -> uq, -1.310 ns at slow -40; uq fails on all five stk13 seeds)
    // (fuq2) a special operand chosen in the same cell: fuq's two adds took special (a NaN, infinity, 0 x inf ...)
    // as an operand select, and its cell then came after their clamps, one LUT more from the class registers (r8stk16_s2's
    // worst at slow -40: q1.k.a_inf -> special -> xu_n's add -> the clamp -> the cell -> uq, -1.014 ns). With special set
    // (never with cvt) d is 0, so u is the clamp of cj alone (v1: 0, v2: 1, else 56), from registers; the two adds are
    // made for special = 0.
    exp_t xu_t, xu_n;
    assign xu_t = (kq.cvt ? exp_t'({6'd0, q1.shcv}) : exp_t'(0)) + (kq.cvt ? exp_t'(0) : (exp_t'(0) - exp_t'({8'd0, q1.nb}))) + cj;
    assign xu_n = (kq.cvt ? exp_t'({6'd0, q1.shcv}) : q1.esum) + (kq.cvt ? exp_t'(0) : nsk) + cj;   // (esx)
    wire [6:0] u_t = uclamp(xu_t), u_n = uclamp(xu_n), u_s = uclamp(cj);
    // (fuq3) the cells' special from a fixed cell of its own terms as the map builds special (cvt, has_b, b_inf,
    // imz, pinf, nan_any; isi implies pinf): read as the net special, the map rebuilt special from sp_isnan for every
    // reader, and r1_b's enable went 4 -> 7 LUTs (p8c_stk18)
    wire sp_c;
    ppc_lut6c #(.M (FSP_M)) u_fsp (.i ({nan_any, pinf, imz, kq.b_inf, kq.has_b, kq.cvt}), .o (sp_c));
`ifdef VERILATOR
    always_ff @(posedge clk) if (!rst && sp_c != special) $fatal(1, "fuq3: special's cell");
`endif
    wire [6:0] u;
    genvar fqb;
    for (fqb = 0; fqb < 7; fqb = fqb + 1) begin : g_fuq
      ppc_lut6c #(.M (FUQ_M)) u_fq (.i ({u_s[fqb], sp_c, u_n[fqb], u_t[fqb], sh_raw[EW-1], pl_ns}), .o (u[fqb]));
    end
`ifdef VERILATOR
    always_ff @(posedge clk) if (!rst && u != uclamp(xu)) $fatal(1, "fuq2: u by special and top's two cases");
`endif

    // the addend unplaced: frB, a NaN operand's fraction quieted (c0 put it in frB's place), the default QNaN, or zero
    // (as special ? (nan_any ? q1.b : {0, sp_isnan, 0}) : (add_on ? q1.b : 0): one enable for all bits but 51)
    // (fuq4) the addend's enable from fuq3's special cell too (add_on without special is has_b && !b_zero): with
    // special's da / db selects gone (fuq), the map rebuilt special for its other readers from sp_isnan, and r1_b's enable
    // went 4 -> 7 LUTs (p8c_stk18, p8c_fuq3)
    wire        en_b  = sp_c ? nan_any : (kq.has_b & ~kq.b_zero);
    wire        b51   = sp_c ? (nan_any ? q1.b[51] : s1_sd.sp_isnan) : (kq.has_b & ~kq.b_zero & q1.b[51]);
`ifdef VERILATOR
    always_ff @(posedge clk) if (!rst && (en_b != (special ? nan_any : add_on) || b51 != (special ? (nan_any ? q1.b[51] : s1_sd.sp_isnan) : (add_on & q1.b[51]))))
      $fatal(1, "fuq4: en_b / b51");
`endif
    wire [52:0] b_use = {q1.b[52] & en_b, b51, q1.b[50:0] & {51{en_b}}};

    // ---------------------------------------------------------------- R1: c1 -> c2 ... c4
    logic [52:0] r1_b;
    exp_t        r1_e0;
    logic        r1_cap;
    always_ff @(posedge clk)
      if (v1) begin
        r1_b   <= b_use;
        r1_e0  <= e0;
        r1_cap <= ~kq.single_e & ~kq.ctl[5] & ~special & ~kq.cvt;
      end
    // the products: four 27x27 on DSPs (lh + hl in the chain-out adder), their outputs registered (R1a holds the
    // operands, so the products stand in c2 and c3)
    // (fmp) the three products and their registers in an instance of their own (ppc_fmp), exempt in the qsf
    // from the CPU's NEVER ALLOW so the fitter can pack p2_ll / p2_hh / p2_x into the DSPs' output registers, as cmb5's
    // mdp did for the integer multiplier (ppc_mdp). Unpacked they were LAB registers a route from the DSPs (r19s1b_s6 at
    // 100 MHz: q1_chi -> Mult2 -> Mult3 -> (2.58 ns) p2_x[29], -0.766 / -0.850 ns, the seed's CPU worst). The same
    // registers in the same cycle.
    logic [53:0] p2_ll, p2_x;
    logic [51:0] p2_hh;
    ppc_fmp u_fmp (.clk (clk), .alo (q1_alo), .ahi (q1_ahi), .clo (q1_clo), .chi (q1_chi), .p_ll (p2_ll), .p_hh (p2_hh),
                   .p_x (p2_x));
    // the funnel's place: u_0 in c2, u_1 in c3, u_2 in c4
    logic [6:0] uq;
    always_ff @(posedge clk) uq <= u;

    // ---------------------------------------------------------------- c2, c3: P = {hh, ll} + x << 27 in two chunks
    // c2: P[53:0] = {ll[53:27] + x[26:0], ll[26:0]}; c3: P[105:54] = hh + x[53:27] + the carry. Zero without a product.
    wire [51:0] pa_a = v2 ? {25'd0, p2_ll[53:27]} : p2_hh;
    wire [26:0] pa_b = v2 ? p2_x[26:0] : p2_x[53:27];
    logic       pcq;
    wire [52:0] psum = {1'b0, pa_a} + {26'd0, pa_b} + {52'd0, ~v2 & pcq};
    logic [53:0] pq;                                   // P[53:0] in c3, P[105:54] in c4
    logic        subq;
    always_ff @(posedge clk) begin
      pcq <= psum[27];
      if (v2) pq <= prod_on ? {psum[26:0], p2_ll[26:0]} : 54'd0;
      if (v3) pq <= prod_on ? {2'b00, psum[51:0]} : 54'd0;
      if (v2) subq <= effsub;                         // c3 ... c5
    end

    // ---------------------------------------------------------------- c2 ... c4: the funnel
    // In four levels (64, 16s, 4s, 1s), each level's shifted-out bits ORed as it goes: with the bit that lands at
    // the bottom, V[0]'s sticky (every bit shifted to or below it; used in c2 only)
    wire [162:0] fw  = {55'd0, r1_b, 55'd0};
    wire [162:0] fl1 = fw >> {uq[6], 6'd0};
    wire         sl1 = uq[6] & (|fw[63:0]);
    wire [162:0] fl2 = fl1 >> {uq[5:4], 4'd0};
    wire         sl2 = sl1 | ((uq[5:4] != 2'd0) & (|fl1[15:0])) | (uq[5] & (|fl1[31:16])) | ((uq[5:4] == 2'd3) & (|fl1[47:32]));
    wire [162:0] fl3 = fl2 >> {uq[3:2], 2'd0};
    wire         sl3 = sl2 | ((uq[3:2] != 2'd0) & (|fl2[3:0])) | (uq[3] & (|fl2[7:4])) | ((uq[3:2] == 2'd3) & (|fl2[11:8]));
    wire [162:0] fsh = fl3 >> uq[1:0];
    wire         sl4 = sl3 | ((uq[1:0] != 2'd0) & fl3[0]) | (uq[1] & fl3[1]) | ((uq[1:0] == 2'd3) & fl3[2]);
`ifdef DF_PLANT
    wire st0 = (sl4 | fsh[0]) ^ (uq == 7'd70);        // a planted fault (bench only): the miter must fire
`else
    wire st0 = sl4 | fsh[0];
`endif
`ifdef VERILATOR
    // against the plain forms: one shift, and a compare per frB bit for the sticky
    logic [52:0] th;
    always_comb for (int i = 0; i < 53; i++) th[i] = ({1'b0, uq} >= 8'(i) + 8'd55);
    always_ff @(posedge clk)
      if (!rst && (fsh != (fw >> uq) || (v2 && (sl4 | fsh[0]) != (|(r1_b & th)))))
        $fatal(1, "ppc_fpu_fma IT: the funnel's levels");
`endif
    logic [54:0] ach;                                  // the chunk the adders take next cycle
    always_ff @(posedge clk) ach <= {fsh[54:1], v2 ? st0 : fsh[0]};

    // ---------------------------------------------------------------- c3 ... c5: T1 = P +- addend, T2 = addend - P
    // P sits at V[106:1]: chunk 0 takes P[53:0], chunk 1 P[105:54], chunk 2 nothing
    wire [54:0] pin = v3 ? {pq[53:0], 1'b0} : v4 ? {3'b000, pq[51:0]} : 55'd0;
    logic       c1q, c2q;
    wire [55:0] t1s = {1'b0, pin} + {1'b0, ach ^ {55{subq}}} + {55'd0, v3 ? subq : c1q};
    wire [55:0] t2s = {1'b0, ach} + {1'b0, ~pin} + {55'd0, v3 | c2q};
    logic [54:0] t1a, t1b, t2a, t2b;
    always_ff @(posedge clk) begin
      c1q <= t1s[55];
      c2q <= t2s[55];
      if (v3) begin t1a <= t1s[54:0]; t2a <= t2s[54:0]; end
      if (v4) begin t1b <= t1s[54:0]; t2b <= t2s[54:0]; end
    end

    // what R4 takes besides the sum, at the end of c3 (R1a and R1 still hold the op); the denormal cap as the
    // pipelined front's S4a forms it
    // (k = E0 + 1182: E0 < -1182 is k < 0, and then s_den = 0)
    exp_t k_i, e0c_i, sden_i;
    assign k_i    = r1_e0 + exp_t'(1182);
    assign e0c_i  = (r1_cap && k_i < 0) ? exp_t'(-1182) : r1_e0;
    assign sden_i = (k_i < 0) ? exp_t'(0) : k_i;
    logic        s5_sp, s5_sb, s5_cap;
    exp_t        s5_e0;
    logic [7:0]  s5_sden;
    side_t       s5_sd;
    always_ff @(posedge clk)
      if (v3) begin
        s5_sp <= r_sp;  s5_sb <= r_sb;  s5_cap <= r1_cap;  s5_e0 <= e0c_i;  s5_sd <= s1_sd;
        s5_sden <= (!r1_cap || sden_i > exp_t'(161)) ? 8'd255 : sden_i[7:0];
      end

    // c5: chunk 2's sum gives T1's sign (V[162])
    wire neg4 = subq & t1s[52];
    assign f4_v      = v5;
    assign v_pre4b   = v4;
    assign f4_s      = neg4 ? {t2s[51:0], t2b, t2a} : {t1s[51:0], t1b, t1a};
    assign f4_sign   = neg4 ? s5_sb : s5_sp;
    assign f4_effsub = subq;
    assign f4_e0     = s5_e0;
    assign f4_sden   = s5_sden;
    assign f4_cap    = s5_cap;
    assign f4_sd     = s5_sd;

    // synthesis translate_off
    always_ff @(posedge clk)
      if (!rst && in_valid && (v1 || v2)) $fatal(1, "ppc_fpu_fma IT: ops less than three cycles apart");
    initial if (!(P1A && P2 && P3 && P4A)) $error("ppc_fpu_fma: IT needs P1A = P2 = P3 = P4A = 1");
    initial if (SH4) $error("ppc_fpu_fma: IT and SH4 are exclusive");
    // synthesis translate_on
  end endgenerate

  // the injected quotient: q[55] at V[56], so E0 = e - 55; a special puts its
  // fraction where the addend's would be, unshifted
  wire [161:0] inj_s = inj_special ? {1'b0, inj_payload, 109'd0}
                                   : {105'd0, inj_q, inj_sticky};

  side_t inj_sd;
  always_comb begin
    inj_sd          = '0;
    inj_sd.tag      = inj_tag;
    inj_sd.div      = 1'b1;
    inj_sd.single   = inj_single;
    inj_sd.special  = inj_special;
    inj_sd.sp_isnan = inj_special & (inj_payload != 52'd0);
    inj_sd.rmode    = inj_ctl[1:0];
    inj_sd.ve       = inj_ctl[7];
    inj_sd.oe       = inj_ctl[6];
    inj_sd.ue       = inj_ctl[5];
    inj_sd.ze       = inj_ctl[4];
    inj_sd.ni       = inj_ctl[2];
    inj_sd.xx_en    = inj_xx_en;
    inj_sd.invalid  = inj_invalid;
    inj_sd.zdiv     = inj_zdiv;
    inj_sd.exc      = inj_exc;
  end

  // The hand-over takes R4's slot when no operation is in S4b. Decided a
  // cycle ahead, from the valid that will be in S4b then, so the select of
  // the 162-bit mux is a register of its own (the divider's state bit drove it
  // directly and the stage missed by 0.5 ns).
  (* preserve *) logic take_q [4];
  always_ff @(posedge clk)
    for (int k = 0; k < 4; k++) take_q[k] <= ~rst & inj_next & ~v_pre4b;
  assign inj_ready = take_q[0];
  wire   take_inj  = take_q[0];

  wire [161:0] s4 = take_q[1] ? inj_s : f4_s;
  side_t sd4;
  assign sd4 = take_q[2] ? inj_sd : f4_sd;
  exp_t e04;
  assign e04 = take_inj ? exp_t'(inj_e0c) : f4_e0;

  // The normalise shift is min(lz, s_den) under the denormal cap, 0 when
  // forced (special, fctiw). Rather than a compare and a mux after the count,
  // a stopper one is planted at bit 161 - s_den (bit 161 when forced) and the
  // count of S | stopper is the shift; the stopper is decoded here, beside
  // the adder. Whether the cap bites -- the result is tiny, lz > s_den -- is
  // S's own bit at the stopper: 0 there and a count of s_den (tested in S6).
  wire [7:0] sden4 = take_q[3] ? inj_sden : f4_sden;
  wire       cap4  = take_q[3] ? inj_cap  : f4_cap;
  wire       force4 = sd4.special | sd4.cvt;
  // (stopk) the stopper kept as two one-hots, its place's sixteen (stg) and its place in the sixteen (sto): bit
  // 161 - j is stg[j / 16] & sto[j % 16], the same bit as the 162-bit decode gave
  logic [10:0] stg4;
  logic [15:0] sto4;
  always_comb begin
    for (int k = 0; k < 11; k++) stg4[k] = force4 ? (k == 0) : (cap4 && sden4 != 8'd255 && sden4[7:4] == 4'(k));
    for (int m = 0; m < 16; m++) sto4[m] = force4 ? (m == 0) : (sden4[3:0] == 4'(m));
  end

  typedef struct packed {
    logic [161:0] s;
    logic [10:0]  stg;
    logic [15:0]  sto;
    exp_t         e0;
    logic [7:0]   sden;     // 255: no cap
    logic         cap;
    logic         sign, effsub;
    side_t        sd;
  } r4_t;

  // R4 is kept where it is (preserve: not retimed): moved forward past the
  // stopper and the count's first level, the injected s_den path missed
  // 120 MHz by 0.46 ns
  (* preserve *) r4_t r4;
  logic r4_v;
  always_ff @(posedge clk) begin
    if (rst) r4_v <= 1'b0;
    else     r4_v <= f4_v | take_inj;
    r4.s      <= s4;
    r4.e0     <= e04;
    r4.sden   <= sden4;
    r4.cap    <= cap4;
    r4.stg    <= stg4;
    r4.sto    <= sto4;
    r4.sign   <= take_inj ? inj_sign : f4_sign;
    r4.effsub <= take_inj ? 1'b0 : f4_effsub;
    r4.sd     <= sd4;
  end

  // ================================================================== S5
  // The counts are trees; P5A cuts both after their fourth level (S5a | S5b),
  // the rest of S5 is formed in S5a and registered beside them.
  wire force5 = r4.sd.special | r4.sd.cvt;
  logic [7:0] lz;
  logic [161:0] r4_stop;
  always_comb for (int i = 0; i < 162; i++) r4_stop[i] = r4.stg[(161 - i) >> 4] & r4.sto[(161 - i) & 15];
  ppc_fpu_lzc #(.W(162), .REG(P5A), .CUT(4)) u_lz (.clk (clk), .x(r4.s | r4_stop), .n(lz));
  wire zero5 = (r4.s == 162'd0);
  // trailing zeros, for the sticky: S6 sets it when the lowest one lands
  // below the kept 56 bits (tz + s < 106); gathering the dropped bits through
  // the shifter's four levels measured 0.4 ns longer
  logic [161:0] s_rev;
  always_comb for (int i = 0; i < 162; i++) s_rev[i] = r4.s[161 - i];
  logic [7:0] tz;
  ppc_fpu_lzc #(.W(162), .REG(P5A), .CUT(4)) u_tz (.clk (clk), .x(s_rev), .n(tz));
  wire sbit5 = |(r4.s & r4_stop);   // S's own bit where the stopper went

  // S6 compares the shift against these instead of forming E = E0 + 160 - s
  // and then comparing E: E < -126 is s > E0 + 286 (and E < -151 is
  // s > E0 + 311, tested as s - (E0 + 286) > 25), E < -1022 is s > E0 + 1182.
  exp_t k286, k1182;
  assign k286  = r4.e0 + exp_t'(286);
  assign k1182 = r4.e0 + exp_t'(1182);

  typedef struct packed {
    logic [161:0] s;
    logic [7:0]   sden;
    logic         zero, sbit, cap;
    exp_t         e0, k286, k1182;
    logic         sign, effsub;
    side_t        sd;
  } r5a_t;
  r5a_t s5a_d, q5;
  logic v5a;
  always_comb begin
    s5a_d.s = r4.s;  s5a_d.sden = r4.sden;
    s5a_d.zero = zero5;  s5a_d.sbit = sbit5;  s5a_d.cap = r4.cap & (r4.sden != 8'd255) & ~force5;
    s5a_d.e0 = r4.e0;  s5a_d.k286 = k286;  s5a_d.k1182 = k1182;
    s5a_d.sign = r4.sign;  s5a_d.effsub = r4.effsub;  s5a_d.sd = r4.sd;
  end
  generate if (P5A) begin : g_r5a
    always_ff @(posedge clk) begin
      if (rst) v5a <= 1'b0;
      else     v5a <= r4_v;
      q5 <= s5a_d;
    end
  end else begin : g_c5a
    assign v5a = r4_v;
    assign q5  = s5a_d;
  end endgenerate

  typedef struct packed {
    logic [161:0] s;
    logic [7:0]   sh;
    logic [7:0]   sden, tz;
    logic         zero, sbit, cap;
    exp_t         e0, k1182;
    logic [8:0]   k286c;    // E0 + 286 clamped to -26 ... 162 (see S6)
    logic         sign, effsub;
    side_t        sd;
  } r5_t;

  r5_t  s5_d, r5_q;
  logic r5_v;
  // the shift drives 162 muxes on each of four levels: a copy per level
  (* preserve *) logic [7:0] shd [4];
  always_comb begin
    s5_d.s = q5.s;  s5_d.sh = lz;  s5_d.sden = q5.sden;  s5_d.tz = tz;
    s5_d.zero = q5.zero;  s5_d.sbit = q5.sbit;  s5_d.cap = q5.cap;
    s5_d.e0 = q5.e0;  s5_d.k1182 = q5.k1182;
    s5_d.k286c = (q5.k286 < exp_t'(-26)) ? 9'h1E6 : (q5.k286 > exp_t'(162)) ? 9'd162 : q5.k286[8:0];
    s5_d.sign = q5.sign;  s5_d.effsub = q5.effsub;  s5_d.sd = q5.sd;
  end

  generate if (P5) begin : g_r5
    always_ff @(posedge clk) begin
      if (rst) r5_v <= 1'b0;
      else     r5_v <= v5a;
      r5_q <= s5_d;
      for (int k = 0; k < 4; k++) shd[k] <= lz;
    end
  end else begin : g_c5
    assign r5_v = v5a;
    assign r5_q = s5_d;
    always_comb for (int k = 0; k < 4; k++) shd[k] = lz;
  end endgenerate


  // ================================================================== S6
  // Normalise: shift left by s, keep V[161:106]. Four 4:1 levels, coarse
  // first; Quartus drops what cannot reach the kept 56 bits. The 162-bit mux
  // tree is routing-bound (about 2.2 ns a level measured), so P6A can cut it
  // after the second level (S6a | S6b).
  logic [161:0] n1, n2, n3;
  logic [55:0]  n4;
  always_comb begin
    case (shd[0][7:6])
      2'd0:    n1 = r5_q.s;
      2'd1:    n1 = r5_q.s << 64;
      default: n1 = r5_q.s << 128;
    endcase
    case (shd[1][5:4])
      2'd0: n2 = n1;
      2'd1: n2 = n1 << 16;
      2'd2: n2 = n1 << 32;
      default: n2 = n1 << 48;
    endcase
  end

  // Everything of S6 that does not need the shifted value -- sticky,
  // exponent, tininess, the rounding place and its masks, the exponent
  // compares -- is formed here beside the first two levels.
  wire st6 = ~r5_q.zero && ({1'b0, r5_q.tz} + {1'b0, r5_q.sh} < 9'd106);

  exp_t em6;
  assign em6 = r5_q.e0 + exp_t'(160) - exp_t'({6'd0, r5_q.sh});

  // tiny under the cap: the count stopped at s_den and S had no one there
  wire capped6 = r5_q.cap && (r5_q.sh == r5_q.sden) && !r5_q.sbit;
  wire force6 = r5_q.sd.special | r5_q.sd.cvt;
  exp_t sh6, dd6;
  assign sh6 = exp_t'({6'd0, r5_q.sh});
  // -126 - E = s - (E0 + 286); with E0 + 286 clamped to -26 ... 162 (s is
  // 0 ... 162) the single tests and the rounding place d come from one short
  // subtract (two compares and a 14-bit subtract in front of the masks missed
  // 112 MHz by 0.07 ns on one seed)
  assign dd6 = sh6 - exp_t'({{5{r5_q.k286c[8]}}, r5_q.k286c});
  wire lt126  = dd6 > 0;              // E < -126
  wire lt151  = dd6 > exp_t'(25);     // E < -151
  wire lt1022 = sh6 > r5_q.k1182;   // E < -1022
  logic tiny6;
  always_comb begin
    if (force6 || r5_q.zero)  tiny6 = 1'b0;
    else if (r5_q.sd.single)  tiny6 = lt126;
    else if (!r5_q.sd.ue)     tiny6 = capped6;
    else                      tiny6 = lt1022;
  end

  // single, UE=0, tiny: the rounding place moves up by d = -126 - E; beyond
  // 25 the value lies wholly below the guard bit and reads as a sticky at
  // E = -151
  wire       sgl_den = r5_q.sd.single & ~r5_q.sd.ue & tiny6;
  wire       far6 = sgl_den & lt151;
  wire [4:0] d6 = !sgl_den ? 5'd0 : far6 ? 5'd25 : dd6[4:0];
  exp_t em6f;
  assign em6f = far6 ? exp_t'(-151) : em6;

  // the rounding place, decoded here for S7: bit k of {00, n}, k = 3 for a
  // double (and fctiw, whose LSB is the integer's), 32 + d for a single
  logic [57:0] keep6, one6;
  always_comb
    for (int i = 0; i < 58; i++) begin
      keep6[i] = r5_q.sd.single ? (7'(i) >= 7'd32 + {2'b00, d6}) : (i >= 3);
      one6[i]  = r5_q.sd.single ? (7'(i) == 7'd32 + {2'b00, d6}) : (i == 3);
    end

  wire sgl6 = r5_q.sd.single;
  exp_t emax6, adj6;
  assign emax6 = sgl6 ? exp_t'(127) : exp_t'(1023);
  assign adj6  = sgl6 ? exp_t'(192) : exp_t'(1536);

  typedef struct packed {
    logic        st, tiny, wfar;   // wfar: wholly below the guard bit
    logic [57:0] keep, one;
    logic        ovf0, ovf_at, den_at;
    exp_t        bias_n, bias_o, bias_u;   // E + 1023, then - adj / + adj
  } m6_t;
  m6_t m6d, m6q;
  always_comb begin
    m6d.st = st6;  m6d.tiny = tiny6;  m6d.wfar = far6;  m6d.keep = keep6;  m6d.one = one6;
    m6d.ovf0 = (em6f > emax6);  m6d.ovf_at = (em6f == emax6);  m6d.den_at = (em6f == exp_t'(-127));
    m6d.bias_n = em6f + exp_t'(1023);
    m6d.bias_o = em6f + exp_t'(1023) - adj6;
    m6d.bias_u = em6f + exp_t'(1023) + adj6;
  end

  // what the rest of S6 needs; the window itself only from bit 91 up
  r5_t         q6;
  logic [70:0] n2q;
  logic        v6a;
  (* preserve *) logic [3:0] shl6 [2];
  generate if (P6A) begin : g_r6a
    always_ff @(posedge clk) begin
      if (rst) v6a <= 1'b0;
      else     v6a <= r5_v;
      q6  <= r5_q;
      m6q <= m6d;
      n2q <= n2[161:91];
      for (int k = 0; k < 2; k++) shl6[k] <= shd[2 + k][3:0];
    end
  end else begin : g_c6a
    assign v6a = r5_v;
    assign q6  = r5_q;
    assign m6q = m6d;
    assign n2q = n2[161:91];
    always_comb for (int k = 0; k < 2; k++) shl6[k] = shd[2 + k][3:0];
  end endgenerate

  always_comb begin
    case (shl6[0][3:2])
      2'd0: n3 = {n2q, 91'd0};
      2'd1: n3 = {n2q, 91'd0} << 4;
      2'd2: n3 = {n2q, 91'd0} << 8;
      default: n3 = {n2q, 91'd0} << 12;
    endcase
    case (shl6[1][1:0])
      2'd0:    n4 = n3[161:106];
      2'd1:    n4 = n3[160:105];
      2'd2:    n4 = n3[159:104];
      default: n4 = n3[158:103];
    endcase
  end
  // Guard, round and sticky at the rounding place [PEM D.4.1 "Round Single"]:
  // LSB at bit k of {00, n} -- k = 3 for a double (and fctiw, whose LSB is the
  // integer's), 32 + d for a single. Each is ORed here in six groups of ten
  // bits and the groups ORed in S7 (the whole 58-bit select behind the last
  // shift levels left 0.18 ns at 120 MHz).
  wire [57:0] kp6 = m6q.keep, on6 = m6q.one;
  wire [57:0] z6  = m6q.wfar ? 58'd0 : {2'b00, n4};
  wire [57:0] g_m = on6 >> 1, r_m = on6 >> 2;
  wire [59:0] z_l = {2'b00, z6 & on6}, z_g = {2'b00, z6 & g_m}, z_r = {2'b00, z6 & r_m};
  wire [59:0] z_x = {2'b00, z6 & ~kp6 & ~g_m & ~r_m};
  logic [5:0] lsb6, g6, rb6, x6;
  always_comb
    for (int k = 0; k < 6; k++) begin
      lsb6[k] = |z_l[10*k +: 10];
      g6[k]   = |z_g[10*k +: 10];
      rb6[k]  = |z_r[10*k +: 10];
      x6[k]   = |z_x[10*k +: 10];
    end


  typedef struct packed {
    logic [57:0] rt, one;       // the value truncated at the rounding place; its LSB
    logic [5:0]  lsb, g, rb, x;  // in groups, ORed in S7
    logic        xst;            // the sticky below the kept bits
    logic        tiny, zero;
    logic        ovf0, ovf_at, den_at;
    exp_t        bias_n, bias_o, bias_u;   // E + 1023, then - adj / + adj
    logic        sign, effsub;
    side_t       sd;
  } r6_t;

  r6_t  s6_d, r6_q;
  logic r6_v;
  always_comb begin
    s6_d.rt = z6 & kp6;  s6_d.one = on6;
    s6_d.lsb = lsb6;  s6_d.g = g6;  s6_d.rb = rb6;  s6_d.x = x6;  s6_d.xst = m6q.st | m6q.wfar;
    s6_d.tiny = m6q.tiny;  s6_d.zero = q6.zero;
    s6_d.ovf0 = m6q.ovf0;  s6_d.ovf_at = m6q.ovf_at;  s6_d.den_at = m6q.den_at;
    s6_d.bias_n = m6q.bias_n;  s6_d.bias_o = m6q.bias_o;  s6_d.bias_u = m6q.bias_u;
    s6_d.sign = q6.sign;  s6_d.effsub = q6.effsub;  s6_d.sd = q6.sd;
  end

  generate if (P6) begin : g_r6
    always_ff @(posedge clk) begin
      if (rst) r6_v <= 1'b0;
      else     r6_v <= v6a;
      r6_q <= s6_d;
    end
  end else begin : g_c6
    assign r6_v = v6a;
    assign r6_q = s6_d;
  end endgenerate

  // ================================================================== S7
  // Round: the increment for the rounding mode, applied beside the truncated
  // value.
  wire lsb7 = |r6_q.lsb, g7 = |r6_q.g, rb7 = |r6_q.rb, x7 = (|r6_q.x) | r6_q.xst;
  wire [57:0] one = r6_q.one;

  wire inexact7 = ~r6_q.sd.special & (g7 | rb7 | x7);
  logic inc7;
  always_comb begin
    case (r6_q.sd.rmode)
      2'b00:   inc7 = g7 & (rb7 | x7 | lsb7);
      2'b01:   inc7 = 1'b0;
      2'b10:   inc7 = ~r6_q.sign & (g7 | rb7 | x7);
      default: inc7 = r6_q.sign & (g7 | rb7 | x7);
    endcase
    if (r6_q.sd.special) inc7 = 1'b0;
  end

  // truncated and incremented values side by side; inc picks one
  wire [57:0] rt7 = r6_q.rt;
  wire [57:0] ri7 = rt7 + one;
  wire [57:0] rr7 = inc7 ? ri7 : rt7;

  // fctiw candidates: the integer magnitude is r[56:3]; its range check and
  // negation for both outcomes of the rounding
  // (fctiw rounds as a double: the integer is rt[56:3]; built beside the
  // rounding add)
  wire [53:0] mt7 = rt7[56:3];
  wire [31:0] mp7 = mt7[31:0] + 32'd1;
  wire [31:0] mn7 = 32'd0 - mt7[31:0];
  // magnitude over 2^31 - 1 (+) or 2^31 (-); rounded up, over by one less
  wire big_t = r6_q.sign ? (mt7 >  54'h8000_0000) : (mt7 >  54'h7FFF_FFFF);
  wire big_i = r6_q.sign ? (mt7 >= 54'h8000_0000) : (mt7 >= 54'h7FFF_FFFF);
  wire [31:0] lo_t = r6_q.sign ? mn7 : mt7[31:0];
  wire [31:0] lo_i = r6_q.sign ? ~mt7[31:0] : mp7;

  // The biased exponent of the delivered value is one of five, picked in S8
  // once the rounding carry is known: E + 1023 (+ 1536 / 192 when tiny with
  // UE=1), plus 0, 1 or 2; or, overflowing with OE=1, E + 1023 - adj plus 0
  // or 1. Formed here with the tests FPRF needs on each, so S8 only selects.
  // Only the low 11 bits are delivered (see the model's pack()).
  typedef struct packed {
    logic [10:0] v;
    logic        e0, e1, lt897;
  } bexp_t;
  function automatic bexp_t bx_of(input exp_t v);
    bx_of.v     = v[10:0];
    bx_of.e0    = (v[10:0] == 11'd0);
    bx_of.e1    = (v[10:0] == 11'h7FF);
    bx_of.lt897 = (v[10:0] < 11'd897);
  endfunction
  exp_t base_nu;
  assign base_nu = (r6_q.tiny & r6_q.sd.ue) ? r6_q.bias_u : r6_q.bias_n;
  bexp_t bnu0, bnu1, bnu2, bo0, bo1;
  assign bnu0 = bx_of(base_nu);
  assign bnu1 = bx_of(base_nu + exp_t'(1));
  assign bnu2 = bx_of(base_nu + exp_t'(2));
  assign bo0  = bx_of(r6_q.bias_o);
  assign bo1  = bx_of(r6_q.bias_o + exp_t'(1));

  typedef struct packed {
    logic [57:0] r;
    logic        inc, inexact, rzero;
    logic        cvt_big;
    logic [31:0] cvt_lo;
    logic        ovf0, ovf_at, den_at;
    bexp_t       bnu0, bnu1, bnu2, bo0, bo1;
    logic        tiny, zero;
    logic        sign, effsub;
    side_t       sd;
  } r7_t;

  r7_t  s7_d, r7_q;
  logic r7_v;
  always_comb begin
    s7_d.r = rr7;  s7_d.inc = inc7;  s7_d.inexact = inexact7;
    s7_d.rzero = ~inc7 & (rt7 == 58'd0);
    s7_d.cvt_big = inc7 ? big_i : big_t;
    s7_d.cvt_lo  = inc7 ? lo_i : lo_t;
    s7_d.ovf0 = r6_q.ovf0;  s7_d.ovf_at = r6_q.ovf_at;  s7_d.den_at = r6_q.den_at;
    s7_d.bnu0 = bnu0;  s7_d.bnu1 = bnu1;  s7_d.bnu2 = bnu2;  s7_d.bo0 = bo0;  s7_d.bo1 = bo1;
    s7_d.tiny = r6_q.tiny;  s7_d.zero = r6_q.zero;
    s7_d.sign = r6_q.sign;  s7_d.effsub = r6_q.effsub;  s7_d.sd = r6_q.sd;
  end

  generate if (P7) begin : g_r7
    always_ff @(posedge clk) begin
      if (rst) r7_v <= 1'b0;
      else     r7_v <= r6_v;
      r7_q <= s7_d;
    end
  end else begin : g_c7
    assign r7_v = r6_v;
    assign r7_q = s7_d;
  end endgenerate
  // (kcp) r7_q.sd.single and r7_q.tiny again, one copy for each of S8's four fraction groups (dont_merge: the
  // same next values as r7_q's), for the group's kind cells and masks below
  localparam int KG = 4;
  (* dont_merge *) logic [KG-1:0] sgl_c, tny_c;
  generate if (P7) begin : g_kc7
    always_ff @(posedge clk) begin
      sgl_c <= {KG{s7_d.sd.single}};
      tny_c <= {KG{s7_d.tiny}};
    end
  end else begin : g_kc7c
    assign sgl_c = {KG{s7_d.sd.single}};
    assign tny_c = {KG{s7_d.tiny}};
  end endgenerate

  // ================================================================== S8
  side_t sd8;
  assign sd8 = r7_q.sd;
  wire [57:0] r8 = r7_q.r;
  wire        c2 = r8[57], c1 = r8[56];
  wire        sgl8 = sd8.single;
  // (kcp) NCV: fctiw / fctiwz never reach this unit (the core routes every one to the conversion port: ppc_core
  // id_cvr = CVL != 0 && frc for xo 14 / 15, ex_fcvt <= id_cvr, and u_fis's issue to this unit needs !ex_fcvt; ppc_fpu_fast
  // dbl_i = f_vd), so S8's cvt term is 0 and synthesis drops it (r7_q.sd.cvt had 46 loads). With NCV = 0 it is today's.
  wire        cvt8 = ~NCV & sd8.cvt;
`ifdef VERILATOR
  // the shadow: today's term, r7_q.sd.cvt, is 0 in every cycle with NCV out of reset (FPGA power-up 0 as well)
  always_ff @(posedge clk) if (!rst && NCV && sd8.cvt) $fatal(1, "kcp: r7_q.sd.cvt set with NCV (an fctiw in the double unit)");
`endif
  wire        spc8 = sd8.special;

  // overflow on the rounded result, unbounded exponent [PEM 3.3.6.2.1]
  wire ovf     = ~spc8 & ~cvt8 & ~r7_q.zero & ~r7_q.tiny & (r7_q.ovf0 | (r7_q.ovf_at & c1));
  wire ovf_dis = ovf & ~sd8.oe;

  // biased exponent of the delivered value; c2 only for a single rounded up
  // from wholly below 2^-150
  bexp_t bsel;
  assign bsel = (ovf & sd8.oe) ? (c1 ? r7_q.bo1 : r7_q.bo0)
                               : (c2 ? r7_q.bnu2 : c1 ? r7_q.bnu1 : r7_q.bnu0);
  wire        dbl_den = ~sgl8 & (r8[56:55] == 2'b00);
  wire [10:0] bexp  = dbl_den ? 11'd0 : bsel.v;
  wire [51:0] frac8 = sgl8 ? {r8[54:32], 29'd0} : r8[54:3];

  // NI=1: a denormalised result is delivered as a zero of the same sign
  // (603e 2.3.4.2; PROVISIONAL, flags as for NI=0)
  wire res_den = r7_q.tiny & ~sd8.ue & ~r7_q.rzero & (sgl8 ? ~(r7_q.den_at & c1) : dbl_den);
  wire flush   = sd8.ni & res_den;

  // Table 3-15 defaults for a disabled overflow
  wire to_inf = (sd8.rmode == 2'b00) || (sd8.rmode == 2'b10 && !r7_q.sign) ||
                (sd8.rmode == 2'b11 && r7_q.sign);
  wire [62:0] ovf_mag = to_inf ? {11'h7FF, 52'd0}
                               : (sgl8 ? 63'h47EF_FFFF_E000_0000 : 63'h7FEF_FFFF_FFFF_FFFF);

  // exact zero: x + -x is +0 except toward -inf; a zero product keeps its
  // own sign [PEM 3.3.2]
  wire zsign = r7_q.effsub ? (sd8.rmode == 2'b11) : r7_q.sign;

  // fctiw: range checked after rounding [PEM D.4.2]. UNDEFINED frD[0-31]
  // [PEM 8-62]: Supermodel's -- zero for an in-range result, the sign
  // extension of the clamped word otherwise
  wire cvt_inv = cvt8 & (sd8.cvt_spc | sd8.cvt_big | r7_q.cvt_big);
  wire [31:0] cvt_lo = cvt_inv ? ((r7_q.sign | sd8.cvt_nan) ? 32'h8000_0000 : 32'h7FFF_FFFF) : r7_q.cvt_lo;
  wire [31:0] cvt_hi = (cvt_inv & cvt_lo[31]) ? 32'hFFFF_FFFF : 32'd0;

  // fnmadd / fnmsub: rounded, then negated; a NaN is never negated
  wire flip = sd8.negr & ~(spc8 & sd8.sp_isnan);

  // the result and its class side by side, so FPRF does not wait on the mux;
  // cls_n is fprf_of() of the normal-path value from the precomputed tests
  wire [63:0] res_n = {r7_q.sign, bexp, frac8};
  wire n_e0 = dbl_den | bsel.e0, n_e1 = ~dbl_den & bsel.e1, n_f0 = (frac8 == 52'd0);
  wire [4:0] cls_n = (n_e1 & ~n_f0) ? FPRF_QNAN : n_e1 ? FPRF_PINF : (n_e0 & n_f0) ? FPRF_PZERO :
                     (n_e0 | (sgl8 & bsel.lt897)) ? FPRF_PDEN : FPRF_PNORM;
  logic [63:0] res8;
  logic [4:0]  cls8;
  always_comb begin
    if (cvt8)                 begin res8 = {cvt_hi, cvt_lo};             cls8 = 5'd0; end
    else if (spc8)            begin res8 = {r7_q.sign, 11'h7FF, r8[54:3]};
                                    cls8 = sd8.sp_isnan ? FPRF_QNAN : FPRF_PINF; end
    else if (r7_q.zero)       begin res8 = {zsign, 63'd0};               cls8 = FPRF_PZERO; end
    else if (ovf_dis)         begin res8 = {r7_q.sign, ovf_mag};         cls8 = to_inf ? FPRF_PINF : FPRF_PNORM; end
    else if (r7_q.rzero || flush) begin res8 = {r7_q.sign, 63'd0};       cls8 = FPRF_PZERO; end
    else                      begin res8 = res_n;                        cls8 = cls_n; end
    if (!cvt8 && flip) res8[63] = ~res8[63];
    if (sgl8) res8[28:0] = 29'd0;
  end
  // The result as one-hot kinds ANDed with their values and ORed (R140), in place of res8's priority
  // chain: cvt8, spc8, the zero, ovf_dis, rzero / flush, then the normal value, each in front of the next,
  // were eight levels from r7_q into out_res (the 110 MHz full build c7_s1: r7_q.sd.cvt -> ovf -> ovf_dis
  // -> the chain -> out_res, -1.94 ns, and the same into the single unit's operand select once out_res was
  // retimed forward, -2.24). Every kind is formed from r7_q in two or three levels; a fraction bit is then
  // one LUT of the kinds and its values. res8 above still gives cls8 (its value bits are not used).
  (* keep = 1 *) wire k_b   = ~cvt8 & ~spc8 & ~r7_q.zero;                 // none of the first three
  (* keep = 1 *) wire k_ovd = ~r7_q.tiny & ~sd8.oe & (r7_q.ovf0 | (r7_q.ovf_at & c1));   // ovf_dis but for k_b
  (* keep = 1 *) wire k_ove = ~r7_q.tiny &  sd8.oe & (r7_q.ovf0 | (r7_q.ovf_at & c1));   // ovf & oe but for k_b
  (* keep = 1 *) wire k_fla = sd8.ni & r7_q.tiny & ~sd8.ue;
  (* keep = 1 *) wire k_rzf = r7_q.rzero | (k_fla & (sgl8 ? ~(r7_q.den_at & c1) : (~c1 & ~r8[55])));  // rzero | flush
  (* keep = 1 *) wire k_ovf = k_b & k_ovd;
  (* keep = 1 *) wire k_n   = k_b & ~k_ovd & ~k_rzf;
  (* keep = 1 *) wire k_spc = ~cvt8 & spc8;
  (* keep = 1 *) wire k_sn  = k_spc | k_n;                                   // the fraction is r8's
  (* keep = 1 *) wire k_ovm = k_ovf & ~to_inf;                               // ovf_mag's fraction is all ones
  wire [63:0] cvt_v = {cvt_hi, cvt_lo};
  wire [10:0] bsn = k_ove ? (c1 ? r7_q.bo1.v : r7_q.bo0.v) :                // the normal value's exponent
                    (c2 ? r7_q.bnu2.v : c1 ? r7_q.bnu1.v : r7_q.bnu0.v);
  wire        k_ne  = k_n & ~dbl_den;
  // (fcl) {e1, nan} of res8f, from the kinds as res8f's exponent and fraction are formed: its exponent is all
  // ones for the special kind, a disabled overflow to infinity, a normal value whose exponent is 7FF (bsn's own test, a
  // register: OE = 1 scaling of a single wraps there), and fctiw's invalid negative word (high word FFFFFFFF); its
  // fraction is frac8 for the special and normal kinds (n_f0 its zero test, a register's), 0 for the overflow,
  // cvt_hi[19:0] = FFFFF for the fctiw word. Its bit 51 is r8[54] for the special and normal kinds (a NaN's payload is
  // quieted, but a normal value whose scaled exponent wraps to 7FF keeps its own fraction: an SNaN's encoding, written),
  // 1 for the fctiw word. Exact for every r7_q, valid or not (checked every cycle below)
  wire        bsn_e1 = k_ove ? (c1 ? r7_q.bo1.e1 : r7_q.bo0.e1) : (c2 ? r7_q.bnu2.e1 : c1 ? r7_q.bnu1.e1 : r7_q.bnu0.e1);
  wire        cvt_e1 = cvt8 & cvt_inv & (r7_q.sign | sd8.cvt_nan);
  logic       ke_ne, ke_ovf;                         // (kcp) k_ne / k_ovf as fixed cells (below)
  wire        kf_e1  = k_spc | (ke_ne & bsn_e1);
  wire [2:0]  ncl8   = {kf_e1 | (k_ovf & to_inf) | cvt_e1, (kf_e1 & ~n_f0) | cvt_e1, kf_e1 & ~n_f0 & ~r8[54]};
  // ovf_mag's exponent: 7FF to infinity, else 47E (single) or 7FE
  wire [10:0] ovf_e = to_inf ? 11'h7FF : sgl8 ? 11'h47E : 11'h7FE;
  // (kcp) the fraction's kinds per group of 13 bits, as fixed cells from the group's copies, two levels to k_ovm and
  // three to k_sn where the keep chain above was four (k02b s5: r7_q.sd.single -> flush -> k_rzf -> k_n -> k_sn (52 loads) ->
  // the bit -> out_res, -1.25 ns; s6: r7_q.tiny -> k_ovd -> k_ovf -> k_ovm (33) -> out_res, -1.37 ns). Each group's k_sn /
  // k_ovm / mask drive its 13 bits (x2: out_res and rsx_q). Same functions as the chain's (checked every cycle):
  //   kb3 = ~cvt8 & ~spc8 & ~zero; ovd = ~tiny & ~oe & (ovf0 | (ovf_at & c1)); fz = sgl ? ~(den_at & c1) : (~c1 & ~r8[55]);
  //   rzf = rzero | (ni & tiny & ~ue & fz); k_sn = (~cvt8 & spc8) | (kb3 & ~ovd & ~rzf); k_ovm = kb3 & ovd & ~to_inf
  function automatic logic [63:0] kcp_m(input int w);
    logic [63:0] m;
    logic [5:0]  i;
    for (int n = 0; n < 64; n++) begin
      i = n[5:0];
      case (w)
        0: m[n] = ~i[0] & ~i[1] & ~i[2];                                    // kb3: {-, -, -, zero, spc8, cvt8}
        1: m[n] = ~i[0] & ~i[1] & (i[2] | (i[3] & i[4]));                   // ovd: {-, c1, ovf_at, ovf0, oe, tiny}
        2: m[n] = i[0] ? ~(i[1] & i[2]) : (~i[2] & ~i[3]);                   // fz: {-, -, r8_55, c1, den_at, sgl}
        3: m[n] = i[0] | (i[1] & i[2] & ~i[3] & i[4]);                      // rzf: {-, fz, ue, tiny, ni, rzero}
        4: m[n] = (~i[0] & i[1]) | (~i[0] & ~i[1] & ~i[2] & ~i[3] & ~i[4]); // k_sn: {-, rzf, ovd, zero, spc8, cvt8}
        5: m[n] = i[0] & i[1] & ~((~i[2] & ~i[3]) | (i[2] & ~i[3] & ~i[4]) | (i[2] & i[3] & i[4]));
        6: m[n] = i[0] & ~i[1] & ~i[2] & ~(~i[3] & ~i[4] & ~i[5]);          // ke_ne: {r8_55, c1, sgl, rzf, ovd, kb3}
        default: m[n] = i[0] & i[1];                                        // ke_ovf: {-, -, -, -, ovd, kb3}
                                                                            // k_ovm: {-, sign, rm0, rm1, ovd, kb3}
      endcase
    end
    return m;
  endfunction
  localparam logic [63:0] KCP_KB = kcp_m(0), KCP_OD = kcp_m(1), KCP_FZ = kcp_m(2), KCP_RZ = kcp_m(3), KCP_SN = kcp_m(4),
                          KCP_OM = kcp_m(5), KCP_NE = kcp_m(6), KCP_OF = kcp_m(7);
  logic [KG-1:0] kg_b, kg_od, kg_fz, kg_rz, kg_sn, kg_om;
  genvar kg;
  generate for (kg = 0; kg < KG; kg++) begin : g_kcp
    ppc_lut6c #(.M (KCP_KB)) u_kb (.i ({3'b000, r7_q.zero, spc8, cvt8}), .o (kg_b[kg]));
    ppc_lut6c #(.M (KCP_OD)) u_od (.i ({1'b0, c1, r7_q.ovf_at, r7_q.ovf0, sd8.oe, tny_c[kg]}), .o (kg_od[kg]));
    ppc_lut6c #(.M (KCP_FZ)) u_fz (.i ({2'b00, r8[55], c1, r7_q.den_at, sgl_c[kg]}), .o (kg_fz[kg]));
    ppc_lut6c #(.M (KCP_RZ)) u_rz (.i ({1'b0, kg_fz[kg], sd8.ue, tny_c[kg], sd8.ni, r7_q.rzero}), .o (kg_rz[kg]));
    ppc_lut6c #(.M (KCP_SN)) u_sn (.i ({1'b0, kg_rz[kg], kg_od[kg], r7_q.zero, spc8, cvt8}), .o (kg_sn[kg]));
    ppc_lut6c #(.M (KCP_OM)) u_om (.i ({1'b0, r7_q.sign, sd8.rmode[0], sd8.rmode[1], kg_od[kg], kg_b[kg]}), .o (kg_om[kg]));
  end endgenerate
  // the exponent's kinds (k_ne = k_n & ~dbl_den, k_ovf = k_b & k_ovd) from group 3's cells: k_ne at L3 where the chain made
  // it L5, for the exponent bits and S8's {e1, nan, snan}
  ppc_lut6c #(.M (KCP_NE)) u_kne (.i ({r8[55], c1, sgl_c[KG-1], kg_rz[KG-1], kg_od[KG-1], kg_b[KG-1]}), .o (ke_ne));
  ppc_lut6c #(.M (KCP_OF)) u_kof (.i ({4'b0000, kg_od[KG-1], kg_b[KG-1]}), .o (ke_ovf));
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst) begin
      if ({ke_ne, ke_ovf} != {k_ne, k_ovf})
        $fatal(1, "kcp: the exponent's kinds k_ne %b k_ovf %b against %b %b", ke_ne, ke_ovf, k_ne, k_ovf);
      if (sgl_c != {KG{sgl8}} || tny_c != {KG{r7_q.tiny}})
        $fatal(1, "kcp: the copies %b %b against sd.single %b, tiny %b", sgl_c, tny_c, sgl8, r7_q.tiny);
      if (kg_sn != {KG{k_sn}} || kg_om != {KG{k_ovm}})
        $fatal(1, "kcp: the group kinds k_sn %b k_ovm %b against %b %b", kg_sn, kg_om, k_sn, k_ovm);
    end
`endif
  logic [63:0] res8f;
  always_comb begin
    for (int b = 0; b < 52; b++)
      res8f[b] = ((cvt8 & cvt_v[b]) | (kg_sn[b / 13] & r8[b + 3]) | kg_om[b / 13]) & ~(sgl_c[b / 13] & (b < 29));
    for (int e = 0; e < 11; e++)
      res8f[52 + e] = (cvt8 & cvt_v[52 + e]) | k_spc | (ke_ovf & ovf_e[e]) | (ke_ne & bsn[e]);
    res8f[63] = cvt8 ? cvt_v[63] : ((k_b ? r7_q.sign : (spc8 ? r7_q.sign : zsign)) ^ flip);
  end
  // (the zero kind is spc8 = 0, cvt8 = 0, zero = 1: its sign is zsign; every other kind's is r7_q.sign)
`ifdef VERILATOR
  always_ff @(posedge clk) if (R1C && !rst && r7_v && res8f != res8) $fatal(1, "ppc_fpu_fma: S8 by kinds %016X against the chain %016X", res8f, res8);
  always_ff @(posedge clk) if (!rst && ncl8 != {fcls_of(res8f).e1, fcls_of(res8f).nan, fcls_of(res8f).snan})
    $fatal(1, "fcl: S8's {e1, nan, snan} %b against res8f %016X's", ncl8, res8f);
`endif
  // the class with the delivered sign (a NaN's sign is not part of its class)
  wire [4:0] fprf8 = (cls8 == FPRF_QNAN || !res8[63]) ? cls8 :
                     (cls8 == FPRF_PINF)  ? FPRF_NINF  :
                     (cls8 == FPRF_PZERO) ? FPRF_NZERO :
                     (cls8 == FPRF_PDEN)  ? FPRF_NDEN  : FPRF_NNORM;

  wire        invalid8 = sd8.invalid | cvt_inv;
  // VE=1 invalid and ZE=1 zero divide: no result, FPRF unchanged, FR FI
  // cleared [PEM 3.3.6.1]
  wire        wr8 = ~(invalid8 & sd8.ve) & ~(sd8.zdiv & sd8.ze);
  logic       fr8, fi8;
  fpu_exc_t   exc8;
  always_comb begin
    fr8 = r7_q.inc & ~ovf_dis;
    fi8 = r7_q.inexact | ovf_dis;
    if (invalid8 | sd8.zdiv) begin fr8 = 1'b0; fi8 = 1'b0; end
    exc8       = sd8.exc;
    exc8.vxcvi = sd8.exc.vxcvi | cvt_inv;
    exc8.ox    = sd8.exc.ox | ovf;
    exc8.ux    = sd8.exc.ux | (r7_q.tiny & (sd8.ue | r7_q.inexact));
    exc8.xx    = sd8.exc.xx | (sd8.xx_en & fi8);
  end

  fpu_flags_t flags8;
  always_comb begin
    flags8.wr      = wr8;
    flags8.frfi_we = 1'b1;
    flags8.fr      = fr8;
    flags8.fi      = fi8;
    // UNDEFINED FPRF after fctiw [PEM 8-62]: Supermodel leaves it unchanged
    flags8.fprf_we = wr8 & ~cvt8;
    flags8.fpcc_we = 1'b0;
    flags8.fprf    = fprf8;
    flags8.exc     = exc8;
  end

  always_ff @(posedge clk) begin
    if (rst) out_valid <= 1'b0;
    else     out_valid <= r7_v | x_valid;
    out_tag   <= x_valid ? x_tag : sd8.tag;
    out_div   <= ~x_valid & sd8.div;
    out_res   <= x_valid ? x_res : res8f;
    out_flags <= x_valid ? x_flags : flags8;
  end
  // out_res's copy (dont_merge: the same next value) for the single unit's operand select and the core's
  // operand classes alone: out_res drove 20 loads a bit (the core's operand selects, its bypass copies, the forward,
  // the single unit's six), 1.70 ns in front of the single unit's shift (bB100_s1: out_res -> Mux179 -> the shift's
  // adds -> r1x_q.sh)
  (* dont_merge *) logic [63:0] rsx_q;
  always_ff @(posedge clk) rsx_q <= x_valid ? x_res : res8f;
  assign out_rsx = rsx_q;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && out_rsx != out_res) $fatal(1, "ppc_fpu_fma: out_rsx");
`endif
  // (fcl) the result's {e1, nan} registered beside it, so the core's forwarded-operand class reads a register:
  // its NaN, SNaN and e1 tests of rsx_q were two to three LUTs from rsx_q in front of the double unit's NaN fraction (q1.b
  // via u_clo -> u_pnc -> g_bnc, 147 rows on k01's four fits) and the estimate pipe's stage A clear (u_sf, 60 rows). The
  // other units' results are quiet (their NaN payloads are quieted, every operand of the single unit is a single value so
  // no scaled exponent wraps, fctiw's word has bit 51 set), so their snan is 0; S8's comes from its kinds. Checked with
  // the class every cycle the port carries a result (the small unit and FP loads write in WB, never here)
  logic [2:0] ncl_q = 3'b000;                         // (fcls_of(0): the all-zero power-up of rsx_q)
  always_ff @(posedge clk) ncl_q <= x_valid ? {x_ncl, 1'b0} : ncl8;
  assign out_ncl = ncl_q;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && out_valid && out_ncl != {fcls_of(out_rsx).e1, fcls_of(out_rsx).nan, fcls_of(out_rsx).snan})
      $fatal(1, "fcl: out_ncl %b against out_rsx %016X's (div %0d, tag %0d)", out_ncl, out_rsx, out_div, out_tag);
`endif

`ifdef DF_MITER
  // (dfront, benches only) the miter: k1t's unit (sim/fpu/ppc_fpu_fma_ref.sv, the pipelined front with SH4) beside
  // this one on the same inputs; R4, the hand-over and every result must agree in every cycle
  generate if (IT) begin : g_miter
    logic            m_ready, m_ov, m_od;
    logic [TAGW-1:0] m_ot;
    logic [63:0]     m_or;
    fpu_flags_t      m_of;
    ppc_fpu_fma_ref #(.TAGW(TAGW), .SH4(1'b1)) u_ref (
      .clk (clk), .rst (rst),
      .in_valid (in_valid), .in_op (in_op), .in_single (in_single), .in_ctl (in_ctl),
      .in_a (in_a), .in_b (in_b), .in_c (in_c), .in_tag (in_tag),
      .inj_valid (inj_valid), .inj_next (inj_next), .inj_ready (m_ready), .inj_special (inj_special),
      .inj_payload (inj_payload), .inj_sign (inj_sign), .inj_q (inj_q), .inj_sticky (inj_sticky),
      .inj_e (inj_e), .inj_e0c (inj_e0c), .inj_sden (inj_sden), .inj_cap (inj_cap), .inj_single (inj_single),
      .inj_ctl (inj_ctl), .inj_xx_en (inj_xx_en), .inj_exc (inj_exc), .inj_invalid (inj_invalid), .inj_zdiv (inj_zdiv),
      .inj_tag (inj_tag),
      .x_valid (x_valid), .x_tag (x_tag), .x_res (x_res), .x_flags (x_flags),
      .out_valid (m_ov), .out_tag (m_ot), .out_div (m_od), .out_res (m_or), .out_flags (m_of)
    );
    longint n_r4;
    always_ff @(posedge clk)
      if (rst) n_r4 <= 0;
      else begin
        if (m_ready != inj_ready) $fatal(1, "dfront miter: hand-over %0d against %0d", inj_ready, m_ready);
        if (u_ref.r4_v != r4_v) $fatal(1, "dfront miter: R4 valid %0d against %0d", r4_v, u_ref.r4_v);
        if (r4_v) begin
          n_r4 <= n_r4 + 1;
          if (u_ref.r4.s != r4.s) $fatal(1, "dfront miter: R4 s %041X against %041X", r4.s, u_ref.r4.s);
          if (u_ref.r4.stop != r4_stop ||   // (stopk) k1t's unit keeps the 162-bit stopper: compared with the two one-hots' decode
              u_ref.r4.e0 != r4.e0 || u_ref.r4.sden != r4.sden || u_ref.r4.cap != r4.cap ||
              u_ref.r4.sign != r4.sign || u_ref.r4.effsub != r4.effsub || u_ref.r4.sd != r4.sd)
            $fatal(1, "dfront miter: R4 fields: e0 %0d / %0d sden %0d / %0d cap %0d / %0d sign %0d / %0d effsub %0d / %0d sd %0h / %0h",
                   r4.e0, u_ref.r4.e0, r4.sden, u_ref.r4.sden, r4.cap, u_ref.r4.cap, r4.sign, u_ref.r4.sign,
                   r4.effsub, u_ref.r4.effsub, r4.sd, u_ref.r4.sd);
        end
        if (m_ov != out_valid || (out_valid && (m_ot != out_tag || m_od != out_div || m_or != out_res || m_of != out_flags)))
          $fatal(1, "dfront miter: result %0d %016X against %0d %016X", out_valid, out_res, m_ov, m_or);
      end
    final $display("dfront miter: %0d R4 entries compared", n_r4);
  end endgenerate
`endif

  // a bench catches a schedule that lets two results meet here
  // synthesis translate_off
  always_ff @(posedge clk)
    if (!rst && r7_v && x_valid) $error("ppc_fpu_fma: result port clash, tags %0d %0d", sd8.tag, x_tag);
  // synthesis translate_on

endmodule

// (cn3) a fixed LUT cell (as ppc_core's ppc_lut6, which the FPU bench does not compile): synthesis neither merges
// nor restructures it
module ppc_lut6c #(parameter logic [63:0] M = 64'd0, parameter logic [17:0] DUP = 18'o543210) (input logic [5:0] i, output logic o);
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

// (fmp) the iterative front's four 27 x 27 products, registered: lo * lo, hi * hi, and lo * hi + hi * lo on two
// DSPs joined by the chain-out adder (ppc_fpu_fma IT). An instance of its own so the qsf can exempt it from the CPU's
// ADV_NETLIST_OPT_ALLOWED NEVER ALLOW and the fitter can pack the registers into the DSPs (ppc_muldiv's ppc_mdp).
module ppc_fmp (
  input  logic        clk,
  input  logic [26:0] alo, clo,
  input  logic [25:0] ahi, chi,
  output logic [53:0] p_ll, p_x,
  output logic [51:0] p_hh
);
  always_ff @(posedge clk) begin
    p_ll <= alo * clo;
    p_hh <= ahi * chi;
    p_x  <= alo * chi + ahi * clo;
  end
endmodule
