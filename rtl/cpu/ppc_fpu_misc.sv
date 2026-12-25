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
  output logic        sv,      // (svf2) fpu_sgl_val(res), from t's own single-value bits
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
    logic        b_sv, c_sv, fz;               // (svf2) fpu_sgl_val(b), fpu_sgl_val(c), fpscr == 0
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
  // (svf3) fpu_sgl_val of frB and frC in three levels: the low 29 and the next 23 fraction bits' zero tests and
  // the exponent's three tests as kept nets (two levels each), then one LUT of them; left to synthesis (svf2's map) the
  // test was five levels after fb_x's select
  wire sv_b3, sv_c3;
  ppc_sgv3 u_svb (.x (b), .sv (sv_b3));
  ppc_sgv3 u_svc (.x (c), .sv (sv_c3));
  always_comb begin
    t0.op     = op;
    t0.ve     = ctl[7];
    t0.b      = b;
    t0.c      = c;
    t0.fpscr  = fpscr;
    t0.b_sv   = sv_b3;
    t0.c_sv   = sv_c3;
    t0.fz     = fpscr == 32'd0;
    t0.a_s    = a[63];
    t0.b_s    = b[63];
    if (CLI) begin                             // (a NaN: e1 && !f0; an SNaN: and !bit 51; a zero: e0 && f0)
      t0.a_nan  = acl.nan;
      t0.b_nan  = bcl.nan;
      t0.a_snan = acl.snan;
      t0.b_snan = bcl.snan;
      t0.a_zero = acl.z;                       // (clp4: = acl.e0 & acl.f0)
      t0.b_zero = bcl.z;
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
  // (fcp) FPCC's LT / GT / EQ for the flags (the core's cm_fl.fprf) as fixed cells of the six operand tests,
  // one LUT each, apart from cr_c's LUTs, which the core's CR value (m.cmpv) reads. The map shared cr_c[3]~0 (l and the
  // NaN test) between m.cmpv's cells and fprf's, and the fitter placed it by m.cmpv, 32 LAB columns from the FPU, so the
  // fprf paths went out and back (c95_s6 at 95.238 MHz: fa_q -> u_cla -> u_cza -> l~0 -> cr_c[3]~0 (1.79 ns d32) ->
  // cr_c[2]~1 (1.69 ns d31) -> cm_fl.fprf[2], -0.328 ns at slow 100). UN (fprf[0]) stays cr_c[0].
  // i = {b_nan, a_nan, b_zero, a_zero, k_gt, k_lt}; k: 1 EQ, 2 GT, 3 LT
  function automatic logic [63:0] fcp_mask(input int k);
    logic nan, zz, l, e;
    for (int n = 0; n < 64; n++) begin
      nan = n[5] | n[4]; zz = n[3] & n[2];
      l   = n[0] & ~zz;
      e   = (~n[0] & ~n[1]) | zz;
      fcp_mask[n] = ~nan & ((k == 3) ? l : (k == 2) ? (~l & ~e) : e);
    end
  endfunction
  localparam logic [63:0] FCP_E = fcp_mask(1), FCP_G = fcp_mask(2), FCP_L = fcp_mask(3);
  wire [3:1] fprf_c;
  ppc_lut6c #(.M (FCP_E)) u_fce (.i ({t0.b_nan, t0.a_nan, t0.b_zero, t0.a_zero, t0.k_gt, t0.k_lt}), .o (fprf_c[1]));
  ppc_lut6c #(.M (FCP_G)) u_fcg (.i ({t0.b_nan, t0.a_nan, t0.b_zero, t0.a_zero, t0.k_gt, t0.k_lt}), .o (fprf_c[2]));
  ppc_lut6c #(.M (FCP_L)) u_fcl (.i ({t0.b_nan, t0.a_nan, t0.b_zero, t0.a_zero, t0.k_gt, t0.k_lt}), .o (fprf_c[3]));
  // (fcm) and the CR value's LT / GT / EQ (the core's m.cmpv, through cr_c) as three more cells of the same six
  // tests, private to m.cmpv: with fcp alone, cr_c[3:1] stayed synthesis's (l~0 -> cr_c[3]~0 -> mx.cmpv, two LUTs after the
  // tests, and fcp's map re-cut m.cmpv[1] a level deeper); the FP compare into m.cmpv leads xr2_s7 (rsx_q -> m.cmpv[2],
  // -0.661), xvf_s5 (fb_q -> m.cmpv[3], -0.682), st4_s3 / s5 (-0.525 / -0.411). UN (cr_c[0]) stays synthesis's.
  wire [3:1] crv_c;
  ppc_lut6c #(.M (FCP_E)) u_fme (.i ({t0.b_nan, t0.a_nan, t0.b_zero, t0.a_zero, t0.k_gt, t0.k_lt}), .o (crv_c[1]));
  ppc_lut6c #(.M (FCP_G)) u_fmg (.i ({t0.b_nan, t0.a_nan, t0.b_zero, t0.a_zero, t0.k_gt, t0.k_lt}), .o (crv_c[2]));
  ppc_lut6c #(.M (FCP_L)) u_fml (.i ({t0.b_nan, t0.a_nan, t0.b_zero, t0.a_zero, t0.k_gt, t0.k_lt}), .o (crv_c[3]));
  wire [3:0] cr_cs = cmp_cr(t0);
  // (vxc) VXVC as one fixed cell, i = {fcmpo, ve, b_snan, a_snan, b_nan, a_nan}: fcmpo && ((a_snan || b_snan) ?
  // !ve : (a_nan || b_nan)) (PEM fcmpo). Synthesis built it after cr_c[0] (a_nan | b_nan), one LUT deeper (rsc_s7: rsx_q ->
  // u_clo -> u_csb -> cr_c[0] -> vxvc~0 -> cm_fl.exc.vxvc, -0.596 ns); fcmpo and ve are from registers (tools/vxc24b.py)
  wire vxc_fo = (t0.op == MSC_FCMPO);
  wire vxc_c;
  ppc_lut6c #(.M (64'h000EFFFE00000000)) u_vxc (.i ({vxc_fo, t0.ve, t0.b_snan, t0.a_snan, t0.b_nan, t0.a_nan}), .o (vxc_c));
  always_comb begin
    cr_c    = {crv_c, cr_cs[0]};
    flags_c = '0;
    flags_c.fpcc_we    = 1'b1;
    flags_c.fprf       = {1'b0, fprf_c, cr_cs[0]};
    flags_c.exc.vxsnan = t0.a_snan | t0.b_snan;
    flags_c.exc.vxvc   = vxc_c;
  end
`ifdef VERILATOR
  logic ck_go = 1'b0;                     // (no reset here: the core's selects are reset in its first cycle)
  always_ff @(posedge clk) ck_go <= 1'b1;
  // (from the second cycle, as t's keys and halves come from the same t0 once it has loaded)
  always_ff @(posedge clk) if (ck_go && cmp_cr(t) != crv) $fatal(1, "ppc_fpu_misc: the compare function against crv");
  always_ff @(posedge clk) if (CLI && ck_go && {acl, bcl} != {fcls_of(a), fcls_of(b)}) $fatal(1, "ppc_fpu_misc CLI: an operand's class");
  always_ff @(posedge clk) if (fprf_c != cr_cs[3:1] || crv_c != cr_cs[3:1]) $fatal(1, "ppc_fpu_misc r15 fcp / fcm: the cells against cmp_cr");
  always_ff @(posedge clk)
    if (vxc_c != ((t0.op == MSC_FCMPO) && ((t0.a_snan || t0.b_snan) ? !t0.ve : (t0.a_nan || t0.b_nan))))
      $fatal(1, "vxc: u_vxc against the fcmpo VXVC expression");
  // (vxc) and against the unit's registered path, which the FPU bench checks against its reference
  logic vxc_q;
  always_ff @(posedge clk) vxc_q <= flags_c.exc.vxvc;
  wire vxc_cmp = PIPE ? vxc_q : flags_c.exc.vxvc;
  always_ff @(posedge clk) if (ck_go && vxc_cmp != flags.exc.vxvc) $fatal(1, "vxc: flags_c's VXVC against flags'");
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
  // (svf2) the result's single-value bit (fpu_sgl_val, which ignores the sign) by the same case: a move's is
  // frB's, fsel's the chosen operand's, mffs's {0, FPSCR}'s (a zero exponent: single only if the fraction is zero),
  // and 0's otherwise (1). The operands' bits are tested beside the class tests, before t's register; the core
  // registered fpu_sgl_val(res) after the case (svf: 3 + 4 LUTs from t into wb_fsv_q)
  always_comb
    case (t.op)
      MSC_FSEL:                       sv = (!a_nan && (a_zero || !t.a_s)) ? t.c_sv : t.b_sv;
      MSC_FMR, MSC_FNEG, MSC_FABS, MSC_FNABS: sv = t.b_sv;
      MSC_MFFS:                       sv = t.fz;
      default:                        sv = 1'b1;
    endcase
`ifdef VERILATOR
  always_ff @(posedge clk) if (ck_go && sv != fpu_sgl_val(res)) $fatal(1, "ppc_fpu_misc svf2: sv against the result's test");
  always_ff @(posedge clk)
    if (ck_go && (t.b_sv != fpu_sgl_val(t.b) || t.c_sv != fpu_sgl_val(t.c))) $fatal(1, "ppc_fpu_misc svf3: the operands' bits");
`endif

endmodule

// (svf3) fpu_sgl_val(x) in three LUT levels: (x[62:0] == 0) || (x[28:0] == 0 && (e == 7FF || 874 <= e <= 1150)),
// with e == 0 && x[51:29] == 0 && x[28:0] == 0 the zero case (a denormal exponent with a non-zero fraction is not single)
module ppc_sgv3
  import ppc_fpu_pkg::*;
(input logic [63:0] x, output logic sv);
  wire [10:0] e = x[62:52];
  (* keep = 1 *) wire z_lo  = x[28:0] == 29'd0;
  (* keep = 1 *) wire z_mid = x[51:29] == 23'd0;
  (* keep = 1 *) wire e_0   = e == 11'd0;
  (* keep = 1 *) wire e_1   = e == 11'h7FF;
  (* keep = 1 *) wire e_in  = (e >= 11'd874) && (e <= 11'd1150);
  assign sv = z_lo && ((e_0 && z_mid) || e_1 || e_in);
endmodule
