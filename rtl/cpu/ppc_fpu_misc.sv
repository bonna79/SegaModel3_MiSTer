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
// PowerPC 603e small FP operations, combinational (the core registers the
// result in its EX stage, as it does the integer ALU's): fcmpu, fcmpo, fsel,
// fmr, fneg, fabs, fnabs, mffs. None of them rounds, so none goes through the
// multiply-add pipeline and its latency.
//
//  - fcmpu / fcmpo [PEM 8-60, 8-61]: CR field LT GT EQ UN, also written to
//    FPCC (FPRF's C bit, FR and FI unchanged). +0 = -0. VXSNAN for an SNaN;
//    fcmpo also VXVC for a QNaN, or for an SNaN when VE = 0.
//  - fsel [PEM 8-84]: frA >= 0 (either zero) selects frC, else frB; a NaN
//    frA selects frB. No exception, no FPSCR change.
//  - fmr, fneg, fabs, fnabs: bit copies, the FPSCR untouched [PEM 4.2.2.6].
//  - mffs: frD[32-63] = FPSCR. UNDEFINED frD[0-31] [PEM 8-125]: Supermodel
//    writes zero.
//
// The compare is a magnitude compare of the two images with the signs
// applied, so no subtractor is spent on it.
//
// cr_c / flags_c (study R174, ppc_core F1C): a compare's CR field and FPSCR flags from the operand tests before
// PIPE's register, for a compare that leaves EX in one cycle; they are what cr / flags give a cycle later.
//
// PIPE = 0: combinational. From registered operands to a registered result
// it measured 8.85 ns standalone (the NaN test steering a 64-bit select, and
// the 63-bit compare), 0.52 ns over 120 MHz. PIPE = 1 registers the operand
// tests and the compare, and makes the select a cycle later: two cycles.

module ppc_fpu_misc
  import ppc_fpu_pkg::*;
#(
  parameter bit PIPE = 1'b0,
  // CLI = 1: frA's and frB's classes from acl / bcl (made by the core on each source of an operand and
  // chosen with it), not tested here (the core's operand select -> the NaN test -> cr_c -> m.cmpv, -0.92 ns at 100 MHz)
  parameter bit CLI  = 1'b0
) (
  input  logic        clk,
  input  misc_op_t    op,
  input  logic [7:0]  ctl,     // FPSCR[24:31] (VE for fcmpo)
  input  logic [63:0] a,       // frA
  input  logic [63:0] b,       // frB
  input  logic [63:0] c,       // frC (fsel)
  input  fcls_t       acl,     // CLI: fcls_of(a), fcls_of(b)
  input  fcls_t       bcl,
  input  logic [31:0] fpscr,   // mffs
  output logic [63:0] res,
  output logic [3:0]  cr,      // compares: LT GT EQ UN
  output fpu_flags_t  flags,
  output logic [3:0]  cr_c,    // compares: cr and flags before the PIPE register (from a, b and op this cycle)
  output fpu_flags_t  flags_c
);

  // ----------------------------------------------- operand tests, compare
  typedef struct packed {
    misc_op_t    op;
    logic        ve;
    logic [63:0] b, c;
    logic [31:0] fpscr;
    logic        a_s, b_s, a_nan, b_nan, a_snan, b_snan, a_zero, b_zero;
    logic        hi_lt, hi_eq, lo_lt, lo_eq;   // the magnitude compare in halves
    logic        k_lt, k_gt;                   // key(a) < key(b), key(b) < key(a)
  } t_t;

  // the compare on keys: key(x) = x[63] ? ~x : {1, x[62:0]} orders every non-NaN image as its value, but
  // for -0 below +0; so a < b is key(a) < key(b) and a = b is neither, with +0 = -0 from the classes. Each order is one
  // subtraction's borrow out, a carry chain from the operand select, with the key's XOR in the chain's own LUTs; the
  // halves' compares and their join took four LUT levels from fa_x / fb_x to cr_c (s2_s1: fb_q -> fb_x -> LessThan0 ->
  // Equal0 -> m_eq -> cr_c -> m.cmpv, -1.665 ns at 100 MHz). The halves stay for the registered form (crv), which the
  // check below holds the keys' form to every cycle.
  wire [63:0] ka = {~a[63], a[62:0] ^ {63{a[63]}}};
  wire [63:0] kb = {~b[63], b[62:0] ^ {63{b[63]}}};
  wire [64:0] kd_ab = {1'b0, ka} - {1'b0, kb};
  wire [64:0] kd_ba = {1'b0, kb} - {1'b0, ka};

  t_t t0, t;
  always_comb begin
    t0.op     = op;
    t0.ve     = ctl[7];
    t0.b      = b;
    t0.c      = c;
    t0.fpscr  = fpscr;
    t0.a_s    = a[63];
    t0.b_s    = b[63];
    if (CLI) begin                             // (a NaN: e1 && !f0; an SNaN: and !bit 51; a zero: e0 && f0)
      t0.a_nan  = acl.nan;
      t0.b_nan  = bcl.nan;
      t0.a_snan = acl.snan;
      t0.b_snan = bcl.snan;
      t0.a_zero = acl.e0 & acl.f0;
      t0.b_zero = bcl.e0 & bcl.f0;
    end else begin
      t0.a_nan  = (a[62:52] == 11'h7FF) && (a[51:0] != 0);
      t0.b_nan  = (b[62:52] == 11'h7FF) && (b[51:0] != 0);
      t0.a_snan = t0.a_nan & ~a[51];
      t0.b_snan = t0.b_nan & ~b[51];
      t0.a_zero = (a[62:0] == 63'd0);
      t0.b_zero = (b[62:0] == 63'd0);
    end
    // ordered compare of two non-NaN images: magnitudes as integers, then
    // signs; in two halves, joined after the (optional) register
    t0.hi_lt  = a[62:31] < b[62:31];
    t0.hi_eq  = a[62:31] == b[62:31];
    t0.lo_lt  = a[30:0] < b[30:0];
    t0.lo_eq  = a[30:0] == b[30:0];
    t0.k_lt   = kd_ab[64];
    t0.k_gt   = kd_ba[64];
  end

  generate if (PIPE) begin : g_pipe
    always_ff @(posedge clk) t <= t0;
  end else begin : g_comb
    assign t = t0;
  end endgenerate

  // compare outcome from a test record (t0 before the register, t after)
  // on the keys: e from neither order (or both zeros), l from key(a) < key(b) but for two zeros
  function automatic logic [3:0] cmp_cr(input t_t x);
    logic l, e;
    e = (~x.k_lt & ~x.k_gt) | (x.a_zero & x.b_zero);
    l = x.k_lt & ~(x.a_zero & x.b_zero);
    cmp_cr = (x.a_nan | x.b_nan) ? 4'b0001 : {l, ~l & ~e, e, 1'b0};
  endfunction
  always_comb begin
    cr_c    = cmp_cr(t0);
    flags_c = '0;
    flags_c.fpcc_we    = 1'b1;
    flags_c.fprf       = {1'b0, cr_c};
    flags_c.exc.vxsnan = t0.a_snan | t0.b_snan;
    if (t0.op == MSC_FCMPO)
      flags_c.exc.vxvc = (t0.a_snan | t0.b_snan) ? ~t0.ve : (t0.a_nan | t0.b_nan);
  end
`ifdef VERILATOR
  logic ck_go = 1'b0;                     // (no reset here: the core's selects are reset in its first cycle)
  always_ff @(posedge clk) ck_go <= 1'b1;
  // (from the second cycle, as t's keys and halves come from the same t0 once it has loaded)
  always_ff @(posedge clk) if (ck_go && cmp_cr(t) != crv) $fatal(1, "ppc_fpu_misc: the compare function against crv");
  always_ff @(posedge clk) if (CLI && ck_go && {acl, bcl} != {fcls_of(a), fcls_of(b)}) $fatal(1, "ppc_fpu_misc CLI: an operand's class");
`endif

  // ----------------------------------------------------- result, flags
  wire a_nan = t.a_nan, b_nan = t.b_nan, a_snan = t.a_snan, b_snan = t.b_snan;
  wire a_zero = t.a_zero, b_zero = t.b_zero;
  wire mag_lt = t.hi_lt | (t.hi_eq & t.lo_lt);
  wire mag_eq = t.hi_eq & t.lo_eq;
  logic lt, gt, eq;
  always_comb begin
    eq = mag_eq & (t.a_s == t.b_s) | (a_zero & b_zero);
    if (a_zero & b_zero)      lt = 1'b0;
    else if (t.a_s != t.b_s)  lt = t.a_s;
    else                      lt = t.a_s ? (~mag_lt & ~mag_eq) : mag_lt;
    gt = ~lt & ~eq;
  end

  wire unord = a_nan | b_nan;
  wire [3:0] crv = unord ? 4'b0001 : {lt, gt, eq, 1'b0};

  always_comb begin
    res   = 64'd0;
    cr    = crv;
    flags = '0;
    case (t.op)
      MSC_FCMPU, MSC_FCMPO: begin
        flags.fpcc_we    = 1'b1;
        flags.fprf       = {1'b0, crv};
        flags.exc.vxsnan = a_snan | b_snan;
        if (t.op == MSC_FCMPO)
          flags.exc.vxvc = (a_snan | b_snan) ? ~t.ve : unord;
      end
      MSC_FSEL:  begin flags.wr = 1'b1; res = (!a_nan && (a_zero || !t.a_s)) ? t.c : t.b; end
      MSC_FMR:   begin flags.wr = 1'b1; res = t.b; end
      MSC_FNEG:  begin flags.wr = 1'b1; res = {~t.b[63], t.b[62:0]}; end
      MSC_FABS:  begin flags.wr = 1'b1; res = {1'b0, t.b[62:0]}; end
      MSC_FNABS: begin flags.wr = 1'b1; res = {1'b1, t.b[62:0]}; end
      MSC_MFFS:  begin flags.wr = 1'b1; res = {32'd0, t.fpscr}; end
      default: ;
    endcase
  end

endmodule
