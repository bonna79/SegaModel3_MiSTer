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
// PowerPC multiply and divide.
//
// Multiply: 33 x 33 signed on the DSPs, result three cycles after start (the
// CPI model's figure, study R22). mullw, mulhw, mulhwu and mulli share the one
// product. The operands are the core's EX operand registers, stable while the
// multiply is in EX, so the DSPs take them in the start cycle with no
// register of their own (and are kept from making one, below); the partial products are registered (at the DSP
// outputs) and summed in the next cycle into the product register. With the
// operands registered here instead, Quartus put the product register at the
// DSP outputs and the 64-bit sum of the partial products fell in the result
// cycle, in front of OV and the core's result select (R23 timing).
//
// Divide: radix-4 restoring on magnitudes, two quotient bits a cycle, 19 cycles to the result (the 603e: 37).
// (idiv4) The shifted remainder 4R + two dividend bits against D, 2D and 3D on three subtractors side by
// side (3D registered in the cycle the magnitudes are formed), the largest that fits taken: the digits of two of
// the radix-2 restoring steps this unit ran before (35 cycles), so the same quotient, remainder and OV; checked
// every step against the two radix-2 steps chained. Two quotient bits a cycle as two chained radix-2 steps put two
// 33-bit chains in series; here it is one chain and the select. Sega Rally 2 runs about 8,500 divw in 7 frames.
//
// The manual leaves divide by zero and 0x80000000 / -1 undefined, the one place
// an emulator is followed over it (study D-17). This follows Supermodel, the
// emulator the games are known to run on: divw by zero gives 0
// for a non-negative dividend and -1 for a negative one, 0x80000000 / -1 gives
// -1, divwu by zero gives 0, and each sets OV.

module ppc_muldiv
  import ppc_pkg::*;
(
  input  logic        clk,
  input  logic        rst,
  input  logic        start,
  input  logic        en,          // EX holds a multiply or divide (a register)
  input  alu_op_t     op,
  input  logic        sg,          // (mdu) op != OP_MULHU, a register in the core
  input  logic [31:0] x,           // rA
  input  logic [31:0] y,           // rB or the mulli immediate
  output logic        done,        // result valid this cycle
  output logic [31:0] result,
  output logic        ov
);

  // ------------------------------------------------------------- multiply
  logic        m_go1, m_go2, m_lo2;
  alu_op_t     m_op1;
  logic signed [65:0] prod;
  // The operands reach the DSPs through a gate (en), so the fitter cannot
  // pack a copy of the core's operand registers into the DSPs' input
  // registers: it did, and the forwarding mux in front of those registers
  // then ended in the DSP column, 1.3 to 1.7 ns away (the leading paths of
  // every seed). The DSPs take the operands as inputs and register only
  // their outputs.
  wire  [31:0]        xg = x & {32{en}};
  wire  [31:0]        yg = y & {32{en}};
  // (mdu) the sign extension from sg, a register beside ex_u.op (the compare of op was two LUTs in front of
  // the DSPs: rnna_s2 ex_u.op -> Equal530 -> mb[32] -> Mult0, -0.398 ns at 100 MHz)
  wire  signed [32:0] ma = {sg & xg[31], xg};
  wire  signed [32:0] mb = {sg & yg[31], yg};
  // (mdo) the product as three partial products, each registered as it leaves its DSP, and their sum into prod
  // the next cycle (prod_p's and prod's cycles as before). Written as one 33 x 33 multiply, synthesis split it into
  // partials itself and put both pipeline registers (prod_p, prod) behind them as LAB registers (Mult0~*_pl[0] / [1]),
  // with no DSP output register: the DSP's result went 1.9 ns out to a LAB (r8stk19_s1's worst: op_x -> xg -> the DSP
  // (3.73 ns) -> Mult0~add_lh_hlmac_pl[0] (1.92 ns route), -0.699 ns at 100 MHz). Here each product register is the
  // DSP's own output register and the partials' sum is in front of prod (in the old netlist it was after it, in the
  // result cycle). ma = mh * 2^18 + ml (mh = ma[32:18] signed, ml = ma[17:0] unsigned), the same for mb:
  // ma * mb = mh * nh * 2^36 + (mh * nl + ml * nh) * 2^18 + ml * nl. Checked every cycle against ma * mb.
  wire  signed [14:0] mdo_mh = ma[32:18];
  wire  signed [14:0] mdo_nh = mb[32:18];
  wire  signed [18:0] mdo_ml = {1'b0, ma[17:0]};
  wire  signed [18:0] mdo_nl = {1'b0, mb[17:0]};
  wire         [17:0] mdo_mu = ma[17:0];
  wire         [17:0] mdo_nu = mb[17:0];
  logic        [35:0] p_ll;                            // ml * nl (unsigned)
  logic signed [33:0] p_mid;                           // mh * nl + ml * nh
  logic signed [29:0] p_hh;                            // mh * nh
  // (mdp) the three products and their registers in an instance of their own (ppc_mdp below), so the qsf can
  // allow the fitter's register packing on it alone: the line on the whole of u_md packed these 98 bits into the DSPs'
  // output registers but opened the divider to physical synthesis as well (24 duplicates, +97 ALM on r9stk27q_s1), and
  // the same line on the registers' names is ignored. A hierarchy change only: the logic is the same.
  ppc_mdp u_mp (.clk, .mu(mdo_mu), .nu(mdo_nu), .mh(mdo_mh), .nh(mdo_nh), .ml(mdo_ml), .nl(mdo_nl),
                .p_ll, .p_mid, .p_hh);
  wire         [65:0] mdo_s = {p_hh, 36'd0} + {{14{p_mid[33]}}, p_mid, 18'd0} + {30'd0, p_ll};
`ifdef VERILATOR
  logic signed [65:0] mdo_ref;
  logic               mdo_seen;
  always_ff @(posedge clk) begin mdo_ref <= ma * mb; mdo_seen <= !rst; end
  always_ff @(posedge clk) if (!rst && mdo_seen && mdo_s != mdo_ref) $fatal(1, "mdo: partial products %h against %h", mdo_s, mdo_ref);
`endif

  always_ff @(posedge clk) begin
    if (rst) begin
      m_go1 <= 1'b0;
      m_go2 <= 1'b0;
    end else begin
      m_go1 <= start && (op == OP_MUL || op == OP_MULH || op == OP_MULHU);
      m_go2 <= m_go1;
    end
    if (start) m_op1 <= op;
    prod   <= mdo_s;
    m_lo2 <= (m_op1 == OP_MUL);                        // mullw: the low word
  end

  wire        m_ov  = (prod[63:32] != {32{prod[31]}});

  // --------------------------------------------------------------- divide
  logic        d_busy, d_fin, d_neg, d_special, d_first, d_sgn;
  logic [5:0]  d_cnt;
  logic [31:0] d_q, d_div, d_spec, d_res_q;
  logic [32:0] d_r;
  logic [33:0] d_div3;                                 // (idiv4) 3 * |divisor|, < 3 * 2^32

  wire        d_start  = start && (op == OP_DIV || op == OP_DIVU);
  // operands are registered raw on start; magnitudes, signs and the special
  // cases come from the registers one cycle later (R23 timing)
  // (dvr) the raw operands are held in d_q and d_div themselves (the registers the magnitudes go into on the
  // next cycle), not in d_x / d_y of their own: 64 registers fewer, the same cycles; each register's load on start is
  // its synchronous load (asdata x / y), so its next-value LUT is as before
  wire        x_neg    = d_sgn && d_q[31];
  wire        y_neg    = d_sgn && d_div[31];
  wire [31:0] x_mag    = x_neg ? -d_q : d_q;
  wire [31:0] y_mag    = y_neg ? -d_div : d_div;
  wire        d_zero   = (d_div == 32'd0);
  wire        d_ovf    = d_sgn && (d_q == 32'h8000_0000) && (d_div == 32'hFFFF_FFFF);
  // the special cases are checked on the second cycle, from registered compares,
  // not on the forwarded operands of the start cycle (R23 timing)
  // (idiv4) radix 4: X = 4R + the next two dividend bits (R < D, so X < 4D < 2^34) against D, 2D and 3D; each
  // trial subtract's borrow is its compare (area pass 4). 3D >= 2D >= D, so ge3 -> ge2 -> ge1
  wire [33:0] d_x4     = {d_r[31:0], d_q[31:30]};
  wire [34:0] d_s1     = {1'b0, d_x4} - {3'b000, d_div};
  wire [34:0] d_s2     = {1'b0, d_x4} - {2'b00, d_div, 1'b0};
  wire [34:0] d_s3     = {1'b0, d_x4} - {1'b0, d_div3};
  wire        d_ge1    = !d_s1[34], d_ge2 = !d_s2[34], d_ge3 = !d_s3[34];
  wire [32:0] d_rn     = d_ge2 ? (d_ge3 ? d_s3[32:0] : d_s2[32:0]) : (d_ge1 ? d_s1[32:0] : d_x4[32:0]);
  wire [1:0]  d_dig    = {d_ge2, d_ge3 | (d_ge1 & !d_ge2)};
  // 3|y| from the raw divisor in one three-operand add: y, or for a negative signed y, ~y = |y| - 1 and 3(|y| - 1) + 3
  wire [31:0] d_dx     = d_div ^ {32{y_neg}};
  wire [33:0] d_d3n    = {2'b00, d_dx} + {1'b0, d_dx, 1'b0} + {32'd0, y_neg, y_neg};
  wire [31:0] d_res    = d_special ? d_spec : (d_neg ? -d_q : d_q);

  // (mds) The start reaches d_busy alone. k17's fits had the start capture as idiv4's rows into u_md:
  // ex_valid / ex_lsf -> md_start -> d_start -> d_res_q / d_q / d_div / d_r, L4 (k15 -64 ns, k17 -183 over 8 fits;
  // d_res_q -3 -> -96), because d_start was in the next-value select or the enable of every divide register.
  //   - Idle (!d_busy), the raw operands, d_sgn and the cleared d_r / d_cnt are taken every cycle. The core starts a
  //     divide only with u_md idle (md_start needs !ex_md_busy, which covers d_busy up to done; checked below), so the
  //     start's edge loads them as before and the other idle loads are never read.
  //   - d_stp says this cycle is a recurrence step: !d_special && d_cnt != 32, made a cycle ahead (checked below), so
  //     the step / finish selects are registers, not the 6-bit compare.
  //   - d_spec / d_neg / d_div3 load whenever d_first (d_first is 1 while idle): they are read only after the first
  //     cycle, which loads them from the registered operands as before.
  //   - d_res_q takes d_res every cycle: it is read only under d_fin, the cycle after the finishing one, where it holds
  //     the finishing cycle's d_res as before.
  logic d_stp;
  always_ff @(posedge clk) begin
    if (!d_busy) begin
      d_first   <= 1'b1;
      d_special <= 1'b0;
      d_sgn     <= (op == OP_DIV);
      d_q       <= x;                                  // (dvr) raw, as d_x was
      d_div     <= y;                                  // (dvr) raw, as d_y was
      d_r       <= 33'd0;
      d_cnt     <= 6'd0;
      d_stp     <= 1'b0;
    end else if (d_first) begin
      d_first   <= 1'b0;
      d_special <= d_zero || d_ovf;
      d_q       <= x_mag;
      d_div     <= y_mag;
      d_stp     <= !(d_zero || d_ovf);
    end else if (d_stp) begin
      d_r   <= d_rn;
      d_q   <= {d_q[29:0], d_dig};
      d_cnt <= d_cnt + 6'd2;
      d_stp <= (d_cnt != 6'd30);                       // (idiv4) 16 steps of two bits
    end
    if (d_first) begin
      d_spec    <= (d_zero && !x_neg) ? 32'd0 : 32'hFFFF_FFFF;
      d_neg     <= x_neg ^ y_neg;
      d_div3    <= d_d3n;
    end
    d_res_q <= d_res;                                  // the quotient is final in the finishing cycle
  end
  always_ff @(posedge clk) begin
    d_fin <= 1'b0;
    if (rst) begin
      d_busy <= 1'b0;
    end else if (d_start) begin
      d_busy <= 1'b1;
    end else if (d_busy && !d_first && !d_stp) begin
      d_busy <= 1'b0;
      d_fin  <= 1'b1;
    end
  end
`ifdef VERILATOR
  // (mds) the start only when idle, and d_stp against the compare it stands for
  always_ff @(posedge clk)
    if (!rst && ((d_start && d_busy) || (d_busy && !d_first && d_stp != (!d_special && d_cnt != 6'd32))))
      $fatal(1, "mds: start %b busy %b, d_stp %b against special %b cnt %0d", d_start, d_busy, d_stp, d_special, d_cnt);
`endif
`ifdef VERILATOR
  // (idiv4) every step against the radix-2 unit's two restoring steps chained (its digits and remainder), and 3D
  wire [32:0] dk_r2a = {d_r[31:0], d_q[31]};
  wire [33:0] dk_sa  = {1'b0, dk_r2a} - {2'b00, d_div};
  wire [32:0] dk_ra  = !dk_sa[33] ? dk_sa[32:0] : dk_r2a;
  wire [32:0] dk_r2b = {dk_ra[31:0], d_q[30]};
  wire [33:0] dk_sb  = {1'b0, dk_r2b} - {2'b00, d_div};
  wire [32:0] dk_rb  = !dk_sb[33] ? dk_sb[32:0] : dk_r2b;
  always_ff @(posedge clk)
    if (!rst && d_busy && !d_first && d_stp &&
        (d_rn != dk_rb || d_dig != {!dk_sa[33], !dk_sb[33]} || d_div3 != 34'(d_div) * 34'd3 || d_r[32] || d_cnt[0]))
      $fatal(1, "idiv4: radix-4 step %h %h against two radix-2 steps %h %h (D %h, 3D %h)", d_dig, d_rn,
             {!dk_sa[33], !dk_sb[33]}, dk_rb, d_div, d_div3);
`endif

  assign done   = m_go2 || d_fin;
  // The result's sign is applied as the divide finishes, a cycle before d_fin,
  // so the negation's carry chain is off the core's result path (R23 timing).
  // The result is an AND-OR of one-hot selects, zero when not done, so the
  // core can OR its held copy in with no mux level (the MMU work's timing).
  assign result = ({32{d_fin}} & d_res_q) | ({32{m_go2 && m_lo2}} & prod[31:0]) |
                  ({32{m_go2 && !m_lo2}} & prod[63:32]);
  assign ov     = d_fin ? d_special : m_ov;

endmodule

// (mdp) ppc_muldiv's three partial products, each registered as it leaves its DSP (see ppc_muldiv).
module ppc_mdp (
  input  logic               clk,
  input  logic        [17:0] mu,
  input  logic        [17:0] nu,
  input  logic signed [14:0] mh,
  input  logic signed [14:0] nh,
  input  logic signed [18:0] ml,
  input  logic signed [18:0] nl,
  output logic        [35:0] p_ll,                     // ml * nl (unsigned)
  output logic signed [33:0] p_mid,                    // mh * nl + ml * nh
  output logic signed [29:0] p_hh                      // mh * nh
);
  always_ff @(posedge clk) begin
    p_ll  <= mu * nu;
    p_mid <= mh * nl + ml * nh;
    p_hh  <= mh * nh;
  end
endmodule
