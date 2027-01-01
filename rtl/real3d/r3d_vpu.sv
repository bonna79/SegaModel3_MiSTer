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
// Real3D geometry engine: the one FP32 pool every stage runs on. Four lanes,
// each one r3d_fp_mul feeding one r3d_fp_add (4 multipliers, 4 adders), plus
// the shared correctly rounded divide / reciprocal unit. Every lane runs the
// same micro-instruction on its own data (a vertex, a matrix column, a clip
// component). Transform, light, projection, clip, the matrix stack, the model
// set-up and the frustum set-up's arithmetic all run here; no stage has an
// FP unit of its own.
//
// MAC: r = (a * b) + c, rounded twice exactly as two IEEE ops. A pure product
// uses c = -0, which IEEE addition leaves unchanged for every value, so MAME's
// separate multiplies and adds are reproduced bit for bit in its order. A pure
// add is (a * 1) + c. Post-ops, std::max / std::min / std::clamp semantics
// (NaN passes): SM_LIGHT = 0 (MAME) 1 max(r, 0), 3 clamp(r, 0, 255);
// SM_LIGHT = 1 (Supermodel's shader, sun clamp on) 1 clamp(r, 0, 1), 2 min(r, 1).
// A word with the tr bit reads broadcast port 0 transposed under SM_LIGHT
// (bank and the entry's low two bits swapped): the normal transform.
//   a  lane register file port A, or a side memory word (T&L inputs,
//      projection queue) read by the caller
//   b  lane register file port B | broadcast port 0
//   c  none (-0) | lane register file port B | broadcast port 1, optionally
//      negated
// The micro-code's constants are broadcast entries (bank 1, R_BC_K..), which
// the controller loads at the start of a frame through the external port.
// DIV: r = b / a, correctly rounded, optionally |r|; RECIP is DIV with b = 1.
// The four lanes go through r3d_recip one a cycle.
//
// The matrix stack is the upper half of each lane's register file block (256
// words, the registers use 128): an operand flagged astk reads word
// {1, sp_a, ra[1:0]}, a result flagged dstk writes {1, sp_d, dst[1:0]}; both
// latched at kernel start.
//
// A word may write both its lane register and the side memory at the same
// address (wrf and wside set): the set-up's copies of its inputs.
//
// Results: lane register, broadcast entry (lane j writes bank j: a matrix
// product lands column j in bank j, immediately readable as a broadcast
// operand), or a side memory (vertex store, projection output) written by the
// caller from sw_*.
//
// Timing (cycles from issue, the cycle the micro-word is out of the ROM):
// register files and side memories are read synchronously (+1), operands are
// registered at +1, product at +5, sum at +11 (the adder's align stage is
// split, PIPE_A2, and its add from its byte normalise, PIPE_B2: study D-50),
// chosen for write-back at +12 and written from a register at the end of +13,
// readable by an instruction issued at +14. DIV lane k is
// written at the end of +15+k. The micro-code generator (sim/real3d/gen_ucode.py) schedules
// around these figures, so the engine has no interlocks. A word with valid = 0
// holds the sequencer for ra more cycles. The external port loads and reads
// the register files while the engine is idle; a read returns the cycle after
// the address.
//
// SUBNORM: 0 (default) flush-to-zero FP units; 1 the subnormal-keeping ones.
// No subnormal reaches the geometry in 800 frames; under Verilator, subn_cnt
// counts every subnormal operand or result, and every flushed result, at a
// unit input or output.

module r3d_vpu
  import r3d_ucode_pkg::*;
#(
  parameter bit SUBNORM  = 1'b0,
  parameter bit SM_LIGHT = 1'b1,
  // measurement (m2-notes section 14): a third register-file read, port C,
  // a third block RAM copy per lane; csel = 3 takes c from it at the bc1
  // field's address
  parameter bit SETUP_3R = 1'b0,
  // the broadcast file in block RAM (8 x 32 x 32, read registered either way)
  parameter bit BC_M10K  = 1'b0,
  // the ROM with the set-up kernels (r3d_ucode_su: the default ROM's kernels at
  // the same addresses, then SETUP4 and SETUP2; r3d_geo SETUP_OUT)
  parameter bit SU_ROM   = 1'b0,
  // the adders' shifts in DSP blocks (r3d_fp_add DSP_SHIFT, study R98)
  parameter bit FP_DSP   = 1'b0,
  // r3d140: the adders' align shifts in DSP blocks between their registers (r3d_fp_add DSP_AL)
  parameter bit FP_DSPAL = 1'b0,
  // MUL_PRE (r3d140): the multipliers a stage longer (r3d_fp_mul PRE), product at +6, sum at +12, write-back chosen
  // at +13 and written at the end of +14: the micro-code must be built with gen_ucode.py's MAC_W 14 (13 at 0)
  parameter bit MUL_PRE  = 1'b1,
  // OVL (r3d_geo ENG_OVL, macro M3_R3OVL; the idea is bonna79's): a kernel may start in the last one's drain. Every
  // kernel ends with one wait word and the end word (gen_ucode.py puts the end word at its last write + 1); while that
  // wait counts down nothing is left to issue and the end word is already out of the ROM (tl_n). A start then jumps to
  // the new entry at once: its first issue is at the start + 2 and its first write 14 clocks after that, after every
  // write of the old kernel, whose operations travel down the write-back line with their own destinations. ovok: a start
  // now is in reach (at most 14 clocks of the old kernel left: a divide's lanes write up to +19). ovb: the drained
  // kernel's own busy, 1 until the clock its running would have fallen. rto: the running kernel's owner one-hot (own_in,
  // the starter's tag, taken at start), obo: the drained kernel's owner one-hot while it still writes; a machine's wait
  // is then !(running && rto[x]) && !obo[x], three registers (r3d_geo's vb_m / vb_p / vb_s as AND-ORs of 2-bit tags and
  // a 5-bit count were new depth in front of the main machine's shared enable; a one-register form made from next
  // values put its own register at L6-7). Every output is a register but ovok_n / xr_n, the next values of ovok / xr for
  // r3d_geo's registers made a clock early. 0: as before.
  parameter bit OVL      = 1'b0,
  // FTT (r3d_geo FT_TAIL, macro M3_R3FTT): in a kernel's drain the external port's read address goes to the register
  // files from the drain's second clock (xr), so a machine reads results written before the drain while the last ones
  // still travel. The register files' read select is running && !xr (two registers; one more input of the same LUT).
  // 0: the external read only with the engine idle, as before.
  parameter bit FTT      = 1'b0,
  // GRD (r3d_geo MDL_SHORT / CULLT_SHORT): flags on the broadcast file's write port for the short kernels' exact
  // guard. g_top[4i + j]: entry BC_TOP + i, bank j last written with a word the short model kernel takes exactly as
  // MODEL does (j < 3: exponent below 190, finite and |x| < 2^63; j = 3: +0 in rows 0-2, 1.0 in row 3). g_cu[k]:
  // entry BC_CU, bank k + 1, last written with a finite word. Registers beside the write port; 0: none.
  parameter bit GRD      = 1'b0,
  // XK: the set-up output ROM with the short kernels (MODELS, CULLTS; r3d_geo MDL_SHORT / CULLT_SHORT). 0: those words 0
  parameter bit XK       = 1'b0
) (
  input  logic        clk,
  input  logic        rst,

  input  logic        start,
  input  logic [9:0]  entry,
  input  logic [4:0]  sp_a,
  input  logic [4:0]  sp_d,
  output logic        busy,

  // external access, idle only
  input  logic [3:0]  ext_we,
  input  logic [7:0]  ext_waddr,
  input  logic [31:0] ext_wdata [4],
  input  logic        ext_bwe,
  input  logic [1:0]  ext_bbank,
  input  logic [4:0]  ext_baddr,
  input  logic [31:0] ext_bdata,
  input  logic [6:0]  ext_raddr,
  output logic [31:0] ext_rdata [4],

  // side memories: read address in the issue cycle, data the cycle after
  output logic [6:0]  sa_addr,
  input  logic [31:0] sa_data [4],
  output logic [3:0]  sw_we,
  output logic [6:0]  sw_addr,
  output logic [31:0] sw_data [4],
  // OVL / FTT / GRD (all registers but the *_n next values)
  input  logic [1:0]  own_in,
  output logic [2:0]  rto,
  output logic [2:0]  obo,
  output logic        ovok,
  output logic        ovok_n,
  output logic        ovb,
  output logic        xr,
  output logic        xr_n,
  output logic [15:0] g_top,
  output logic [1:0]  g_cu
);

  // ---- micro-instruction ---------------------------------------------------
  logic [UW-1:0] uw;
  logic        u_e;      // (vue) the ROM's end bit of uw, from its own register
  logic [9:0]  pc;
  logic        running, fetch;
  logic [6:0]  wcnt;

  // explicit port connections: with implicit ones (.clk) Quartus 17 wants
  // r3d_ucode_su declared even when SU_ROM = 0, and the default build's file
  // lists do not carry it
  generate if (SU_ROM) begin : g_rom_su
    r3d_ucode_su #(.XK(XK)) u_rom (.clk(clk), .addr(pc), .q(uw), .e(u_e));
  end else begin : g_rom
    r3d_ucode u_rom (.clk(clk), .addr(pc), .q(uw), .e(u_e));
  end endgenerate

  function automatic logic [31:0] fld(input logic [UW-1:0] w, input int lo, input int n);
    fld = 32'((w >> lo) & ((UW'(1) << n) - UW'(1)));
  endfunction

  logic       u_valid, u_end, u_div, u_absr, u_aside, u_negc, u_wrf, u_wbc, u_wside, u_astk, u_dstk, u_tr;
  logic [4:0] spa_q, spd_q;
  logic [3:0] u_lanes;
  logic [6:0] u_ra, u_rb, u_dst, u_bc0, u_bc1;
  logic       u_bsel;
  logic [1:0] u_csel, u_post;
  logic [4:0] u_dstb;
  logic       live;
  assign live    = running && !fetch && wcnt == 7'd0;
  assign u_valid = uw[U_VALID] && live;
  assign u_end   = u_e && live;   // the kernel's last word: u_e is !uw[U_VALID] && uw[U_RB] (vue)
`ifdef VERILATOR
  logic vue_ok = 1'b0;
  always_ff @(posedge clk) begin
    if (rst) vue_ok <= 1'b1;
    if (!rst && vue_ok && u_e != (!uw[U_VALID] && uw[U_RB])) $fatal(1, "r3d_vpu: u_e (vue)");
  end
`endif
  assign u_div   = uw[U_DIV];
  assign u_absr  = uw[U_ABSR];
  assign u_lanes = 4'(fld(uw, U_LANES, UW_LANES));
  assign u_aside = uw[U_ASIDE];
  assign u_ra    = 7'(fld(uw, U_RA, UW_RA));
  assign u_rb    = 7'(fld(uw, U_RB, UW_RB));
  assign u_bsel  = uw[U_BSEL];
  assign u_csel  = 2'(fld(uw, U_CSEL, UW_CSEL));
  assign u_negc  = uw[U_NEGC];
  assign u_tr    = uw[U_TR];
  assign u_bc0   = (SM_LIGHT && u_tr) ? {uw[U_BC0 +: 2], uw[U_BC0 + 2 +: 3], uw[U_BC0 + 5 +: 2]} : 7'(fld(uw, U_BC0, UW_BC0));
  assign u_bc1   = 7'(fld(uw, U_BC1, UW_BC1));
  assign u_post  = 2'(fld(uw, U_POST, UW_POST));
  assign u_dst   = 7'(fld(uw, U_DST, UW_DST));
  assign u_wrf   = uw[U_WRF];
  assign u_wbc   = uw[U_WBC];
  assign u_dstb  = 5'(fld(uw, U_DSTB, UW_DSTB));
  assign u_wside = uw[U_WSIDE];
  assign u_astk  = uw[U_ASTK];
  assign u_dstk  = uw[U_DSTK];

  // program counter: a wait word (valid = 0, ra = n) holds it n more cycles
  // OVL: a start is taken first, running or not (r3d_geo starts in a running kernel only in its drain, tl_n, checked
  // below), so the program counter's next value is the entry under start in front of the rest, as for an idle start
  logic tl_n;
  assign tl_n = OVL && running && !fetch && u_e;
  always_ff @(posedge clk) begin
    if (rst) begin
      running <= 1'b0; fetch <= 1'b0; pc <= '0; wcnt <= '0;
    end else if (OVL && start) begin
      running <= 1'b1; fetch <= 1'b1; wcnt <= '0;
      pc <= entry;
      spa_q <= sp_a; spd_q <= sp_d;
    end else if (!running) begin
      wcnt <= '0;
      if (start) begin
        running <= 1'b1;
        fetch <= 1'b1;          // first word comes out of the ROM next cycle
        pc <= entry;
        spa_q <= sp_a; spd_q <= sp_d;
      end
    end else if (fetch) begin
      fetch <= 1'b0;
      pc <= pc + 10'd1;
    end else if (wcnt != 7'd0) begin
      wcnt <= wcnt - 7'd1;
      if (wcnt == 7'd1) pc <= pc + 10'd1;
    end else begin
      if (u_end) running <= 1'b0;
      else if (!uw[U_VALID] && u_ra != 7'd0) wcnt <= u_ra;
      else pc <= pc + 10'd1;
    end
  end
  assign busy = running | start;

  // running's next value (OVL: a start, or running and not its end word; else as the block above)
  logic run_n;
  assign run_n = OVL ? (start || (running && !u_end)) : (running ? !u_end : start);
`ifdef VERILATOR
  logic run_nq;
  always_ff @(posedge clk) run_nq <= run_n && !rst;
  always_ff @(posedge clk) if (!rst && running != run_nq && !$isunknown(run_nq)) $fatal(1, "r3d_vpu: run_n against running");
`endif
  generate if (OVL) begin : g_ovl
    // oc: the drained kernel's clocks left, loaded at an overlapped start with its clocks to its end word (the wait's
    // count, 0 at the end word itself); ovb = oc != 0 as a register of its own. ot / rt: the drained / running kernel's
    // owner tag.
    logic [4:0] oc;
    logic       ok_q, ob_q;
    logic [1:0] rt_q, ot_q;
    logic [2:0] ro_q, oo_q;
    logic       ovs;
    logic       ob_n;
    logic [1:0] rtn, otn;
    assign ovs  = running && start;
    assign ob_n = ovs ? (wcnt != 7'd0) : (oc > 5'd1);
    assign rtn  = start ? own_in : rt_q;
    assign otn  = ovs ? rt_q : ot_q;
    assign ovok_n = tl_n && wcnt <= 7'd14 && !start;
    always_ff @(posedge clk) begin
      if (rst) begin oc <= '0; ok_q <= 1'b0; ob_q <= 1'b0; rt_q <= '0; ot_q <= '0; ro_q <= 3'b001; oo_q <= '0; end
      else begin
        if (ovs) oc <= 5'(wcnt);
        else if (oc != 5'd0) oc <= oc - 5'd1;
        ok_q <= ovok_n; ob_q <= ob_n; rt_q <= rtn; ot_q <= otn;
        if (start) ro_q <= {own_in == 2'd2, own_in == 2'd1, own_in == 2'd0};
        oo_q <= ovs ? ((wcnt != 7'd0) ? ro_q : 3'b000) : (oc > 5'd1) ? oo_q : 3'b000;
      end
    end
    assign ovok = ok_q; assign ovb = ob_q; assign rto = ro_q; assign obo = oo_q;
`ifdef VERILATOR
    always_ff @(posedge clk) begin
      if (!rst && ovs && !tl_n) $fatal(1, "r3d_vpu: OVL start outside a kernel's drain");
      if (!rst && ovs && wcnt > 7'd14) $fatal(1, "r3d_vpu: OVL start more than 14 clocks before the end");
      if (!rst && ovs && oc != 5'd0) $fatal(1, "r3d_vpu: OVL start with a drained kernel still pending");
      if (!rst && ob_q != (oc != 5'd0)) $fatal(1, "r3d_vpu: ovb against the drained kernel's count");
      for (int o = 0; o < 3; o++)
        if (!rst && (ro_q[o] != (rt_q == 2'(o)) || oo_q[o] != (ob_q && ot_q == 2'(o)))) $fatal(1, "r3d_vpu: rto / obo against the tags");
    end
`endif
  end else begin : g_novl
    assign ovok = 1'b0; assign ovok_n = 1'b0; assign ovb = 1'b0;
    assign rto = 3'b111; assign obo = 3'b000;
  end endgenerate

  // ---- issue-cycle fields registered for the read cycle (+1) ---------------
  logic       r_aside, r_negc, r_bsel;
  logic [1:0] r_csel;
  logic [1:0] r_bk0, r_bk1;
  always_ff @(posedge clk) begin
    r_aside <= u_aside; r_negc <= u_negc; r_bsel <= u_bsel; r_csel <= u_csel;
    r_bk0 <= u_bc0[6:5]; r_bk1 <= u_bc1[6:5];
  end
  assign sa_addr = u_ra;

  // ---- broadcast banks (lane j writes bank j), read synchronously ----------
  logic [31:0] bc_wdata [4];
  logic [3:0]  bc_we;
  logic [4:0]  bc_waddr [4];
  logic [31:0] bc0_q [4], bc1_q [4];

  genvar j, l;
  generate
  for (j = 0; j < 4; j++) begin : g_bank
    r3d_ram #(.W(32), .A(5), .SYNC(1'b1), .BLOCK(BC_M10K)) u_m0 (.clk, .we(bc_we[j]), .wa(bc_waddr[j]), .wd(bc_wdata[j]), .ra(u_bc0[4:0]), .rq(bc0_q[j]));
    r3d_ram #(.W(32), .A(5), .SYNC(1'b1), .BLOCK(BC_M10K)) u_m1 (.clk, .we(bc_we[j]), .wa(bc_waddr[j]), .wd(bc_wdata[j]), .ra(u_bc1[4:0]), .rq(bc1_q[j]));
  end
  endgenerate
  logic [31:0] bc0_v, bc1_v;
  assign bc0_v = bc0_q[r_bk0];
  assign bc1_v = bc1_q[r_bk1];

  // ---- control pipeline to write-back (+12) --------------------------------
  typedef struct packed {
    logic       v;
    logic       div;
    logic       absr;
    logic [3:0] lanes;
    logic [1:0] post;
    logic [7:0] dst;
    logic       wrf, wbc, wside;
    logic [4:0] dstb;
  } wctl_t;
  // wq[1] and wq[2] are registers (the divide issues at +2); +3 to +12 is r3d_dline, its last clock wq[12]
  // (area pass: 10 x 25 flip-flops before). The subnormal monitor's +6 tap is the bench's alone.
  localparam int ML = MUL_PRE ? 1 : 0;
  localparam int WB = 12 + ML;            // the write-back's stage
  wctl_t wq [1:WB];
  // (r3d140: the line a step shorter, wq[12] a register in ALMs beside the MAC's write flag: the block's output
  // through the lane's write selects was a write-back path of every lane)
  wctl_t wq11;
  logic  mac12;
  r3d_dline #(.W($bits(wctl_t)), .D(9 + ML)) u_wq (.clk, .en(1'b1), .d(wq[2]), .q(wq11));
  always_ff @(posedge clk) begin wq[WB] <= wq11; mac12 <= wq11.v && !wq11.div; end
`ifdef VERILATOR
  always_ff @(posedge clk) for (int q = 3; q <= 6 + ML; q++) wq[q] <= wq[q-1];
`endif
  always_ff @(posedge clk) begin
    wq[1].v     <= u_valid;
    wq[1].div   <= u_div;
    wq[1].absr  <= u_absr;
    wq[1].lanes <= u_lanes;
    wq[1].post  <= u_post;
    wq[1].dst   <= u_dstk ? {1'b1, spd_q, u_dst[1:0]} : {1'b0, u_dst};
    wq[1].wrf   <= u_wrf;
    wq[1].wbc   <= u_wbc;
    wq[1].wside <= u_wside;
    wq[1].dstb  <= u_dstb;
    wq[2] <= wq[1];
  end
  logic mac10;
  assign mac10 = mac12;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && mac10 != (wq[WB].v && !wq[WB].div)) $fatal(1, "vpu: mac12");
`endif

  // ---- divide / reciprocal: four lanes through one unit ---------------------
  logic [31:0] opA [4], opB [4];
  logic [31:0] dq_x [1:3], dq_a [1:3];
  logic [3:0]  dq_v;
  logic        div_go;
  logic [1:0]  dlane;
  logic [31:0] d_x, d_a;
  logic        d_v;
  logic [31:0] d_out;
  logic        d_ov, d_tiny;
  // Beside r3d_recip (latency 12) travel only {valid, lane}; a DIV's
  // destination waits in a 4-entry ring, written when it issues and retired
  // after its lane 3 comes out. The schedule keeps DIVs four cycles apart, so
  // at most four are in flight.
  typedef struct packed {
    logic [3:0] lanes;
    logic       absr, wrf, wbc;
    logic [7:0] dst;
    logic [4:0] dstb;
  } dtag_t;
  dtag_t      dring [4];
  logic [1:0] dwp, drp;
  logic       dv [0:11];
  logic [1:0] dl [0:11];
  dtag_t      dcur;              // the ring entry at the write-back, registered

  assign div_go = wq[2].v && wq[2].div;           // operands registered: +2
  always_ff @(posedge clk) begin
    if (rst) begin
      dq_v <= '0;
    end else if (div_go) begin
      for (int k = 1; k < 4; k++) begin dq_x[k] <= opA[k]; dq_a[k] <= opB[k]; end
      dq_v <= 4'b1110;
      dlane <= 2'd1;
    end else if (dq_v != '0) begin
      dq_v <= {1'b0, dq_v[3:1]};
      dlane <= dlane + 2'd1;
      // lanes 2 and 3 move down, so the unit's input is always dq_[1] (timing, study R104)
      dq_x[1] <= dq_x[2]; dq_a[1] <= dq_a[2];
      dq_x[2] <= dq_x[3]; dq_a[2] <= dq_a[3];
    end
  end
  always_ff @(posedge clk) begin
    if (rst) begin
      dwp <= '0; drp <= '0;
    end else begin
      if (div_go) begin
        dring[dwp].lanes <= wq[2].lanes; dring[dwp].absr <= wq[2].absr; dring[dwp].wrf <= wq[2].wrf;
        dring[dwp].wbc <= wq[2].wbc; dring[dwp].dst <= wq[2].dst; dring[dwp].dstb <= wq[2].dstb;
        dwp <= dwp + 2'd1;
      end
      if (dv[11] && dl[11] == 2'd3) drp <= drp + 2'd1;
    end
  end
  // the entry is written twelve cycles or more before it is needed and only
  // changes when the last lane retires, so it can be read a cycle early
  // (dcr) the read index as a register, drd, a clock ahead: (dv[11] && dl[11] == 3) ? drp + 1 : drp next clock is
  // drp + (that select now) + (the select next clock), and the select next clock is dv[10] && dl[10] == 3 (dv[11] and
  // dl[11] load them, with the reset's clear). dv[11] -> the select -> dring's 4:1 -> dcur was 2 levels with the
  // select's LUT placed away from both (u3 s3: dv[11]~DUPLICATE -> dcur.dst / dstb / wrf / lanes, 5.7 + 4.9 ns
  // hops, -1.768 ns, 18 endpoints); dcur is now one 4:1 from two registers. Same index every clock; zero cycles.
  logic [1:0] drd;
  wire        d_sel  = dv[11] && dl[11] == 2'd3;
  wire        d_seln = dv[10] && dl[10] == 2'd3;
  always_ff @(posedge clk) begin
    if (rst) drd <= 2'd0;
    else drd <= drp + {1'b0, d_sel} + {1'b0, d_seln};
    dcur <= dring[drd];
  end
`ifdef VERILATOR
  /* verilator lint_off PROCASSINIT */
  logic dcr_on = 1'b0;
  /* verilator lint_on PROCASSINIT */
  always_ff @(posedge clk) begin
    if (rst) dcr_on <= 1'b1;
    if (dcr_on && !rst && drd != (d_sel ? drp + 2'd1 : drp)) $fatal(1, "r3d_vpu: dcr, dcur's read index");
  end
`endif

  always_comb begin
    if (div_go) begin d_v = 1'b1; d_x = opA[0]; d_a = opB[0]; end
    else begin d_v = dq_v[1]; d_x = dq_x[1]; d_a = dq_a[1]; end
  end

  // (r3d140 variant: the divide's operands registered before the unit, a clock more a divide (gen_ucode.py DIV_W 16):
  // wq[2].div through div_go's select into the unit's unpack was wq.div -> i_div c0, -2.71 ns in the 140 MHz full fit)
  logic        d_vr, d_gor;
  logic [1:0]  d_lr;
  logic [31:0] d_xr, d_ar;
  always_ff @(posedge clk) begin
    d_vr <= d_v && !rst; d_xr <= d_x; d_ar <= d_a; d_gor <= div_go; d_lr <= dlane;
  end
  r3d_recip i_div (.clk, .in_valid(d_vr), .div(1'b1), .a(d_ar), .x(d_xr), .out_valid(d_ov), .result(d_out), .tiny(d_tiny));

  always_ff @(posedge clk) begin
    dv[0] <= d_vr && !rst;
    dl[0] <= d_gor ? 2'd0 : d_lr;
    for (int q = 1; q <= 11; q++) begin dv[q] <= dv[q-1] && !rst; dl[q] <= dl[q-1]; end
  end
  // the result of the value entered at cycle n is out at n+12, beside dv[11]
  logic [31:0] d_res;
  assign d_res = dcur.absr ? {1'b0, d_out[30:0]} : d_out;

  // ---- lanes -----------------------------------------------------------------
  logic [7:0] ra_mux;
  // FTT: xr, the drain a clock late (a read is served from the drain's second clock to its end; an overlapped start
  // ends it at its own clock); the register files' read select running && !xr
  logic ra_k;
  generate if (FTT) begin : g_ftt
    logic xr_q;
    assign xr_n = !rst && running && !fetch && u_e && !start;
    always_ff @(posedge clk) xr_q <= xr_n;
    assign xr = xr_q; assign ra_k = running && !xr_q;
  end else begin : g_noftt
    assign xr = 1'b0; assign xr_n = 1'b0; assign ra_k = running;
  end endgenerate
  assign ra_mux = ra_k ? (u_astk ? {1'b1, spa_q, u_ra[1:0]} : {1'b0, u_ra}) : {1'b0, ext_raddr};

`ifdef VERILATOR
  logic [31:0] subn_cnt /* verilator public_flat_rd */;
  logic [3:0]  sn_ev;
  function automatic logic issub(input logic [31:0] x);
    issub = (x[30:23] == 8'd0) && (x[22:0] != 23'd0);
  endfunction
`endif

  generate
  for (l = 0; l < 4; l++) begin : g_lane
    logic        we;
    logic [7:0]  wa;
    logic [31:0] wd;
    logic [31:0] a_q, b_q;
    // register file: two copies, one per read port, in block RAM
    r3d_ram #(.W(32), .A(8), .SYNC(1'b1), .BLOCK(1'b1)) u_rfa (.clk, .we, .wa, .wd, .ra(ra_mux), .rq(a_q));
    r3d_ram #(.W(32), .A(8), .SYNC(1'b1), .BLOCK(1'b1)) u_rfb (.clk, .we, .wa, .wd, .ra({1'b0, u_rb}), .rq(b_q));
    logic [31:0] c_q;
    // (rfc) the third copy's write address and enable from copies of wa / we, loaded exactly as they are
    // (dont_merge, the originals kept for u_rfa / u_rfb; the copies load below, after we / wa): wa -> u_rfc's address
    // register was a route of 11.3 ns with no logic (g_lane[2].wa -> u_rfc, -2.093 ns in one 100 MHz fit), the third
    // block placed away from the first two
    (* dont_merge *) logic [7:0] wa_c;
    (* dont_merge *) logic       we_c;
    if (SETUP_3R) begin : g_rfc
      r3d_ram #(.W(32), .A(8), .SYNC(1'b1), .BLOCK(1'b1)) u_rfc (.clk, .we(we_c), .wa(wa_c), .wd, .ra({1'b0, u_bc1}), .rq(c_q));
    end else begin : g_norfc
      assign c_q = 32'd0;
    end
    assign ext_rdata[l] = a_q;

    // operands, registered at +1
    logic [31:0] b_op, c_op;
    always_ff @(posedge clk) begin
      opA[l] <= r_aside ? sa_data[l] : a_q;
      b_op <= r_bsel ? bc0_v : b_q;
      case (r_csel)
        2'd0: c_op <= 32'h8000_0000;                     // -0: a pure product
        2'd1: c_op <= {b_q[31] ^ r_negc, b_q[30:0]};
        2'd3: c_op <= SETUP_3R ? {c_q[31] ^ r_negc, c_q[30:0]} : {bc1_v[31] ^ r_negc, bc1_v[30:0]};
        default: c_op <= {bc1_v[31] ^ r_negc, bc1_v[30:0]};
      endcase
    end
    assign opB[l] = b_op;

    // the addend four clocks behind c_op, beside the product: r3d_dline, three clocks in an MLAB and the last in
    // its output register, every clock the word of the four-register line it replaces (c_d[1:4], 518 flip-flops
    // in merge4b_s3)
    logic [31:0] prod, c_d4;
    logic        pv, p_unf, s_unf;
    // (r3d140: three steps in the line and the fourth a register in ALMs: the block's output register straight into
    // the adder's stage A was every lane's u_cd -> p_big / p_exp / p_shamt, -1.84 ns in the 140 MHz full fit)
    logic [31:0] c_d3;
    r3d_dline #(.W(32), .D(3 + ML)) u_cd (.clk, .en(1'b1), .d(c_op), .q(c_d3));
    always_ff @(posedge clk) c_d4 <= c_d3;
    // (ad9) the addend's and the product's exponent-zero tests as registers beside them, for the adder's
    // compare (EZ_IN): c_d4's test made from c_d3, the product's in the multiplier's pack
    logic c_d4z, prod_ez;
    always_ff @(posedge clk) c_d4z <= c_d3[30:23] == 8'h00;
    // (r3d140) no reset into the FP units: in_valid is 1 and their out_valid unread, and nothing takes a result
    // before an operation issued after the reset reaches it; the reset was an asynchronous clear of every stage
    // register from rst_geo, the base140_s1 fit's whole recovery failure (368 endpoints, -0.767 ns, TNS -272)
    r3d_fp_mul #(.SUBNORM(SUBNORM), .PRE(MUL_PRE)) u_mul (
      .clk, .rst_n(1'b1), .in_valid(1'b1), .a(opA[l]), .b(b_op),
      .out_valid(pv), .result(prod), .overflow(), .underflow(p_unf), .invalid(), .res_ez(prod_ez));
    logic [31:0] sum;
    logic        sv;
    r3d_fp_add #(.SUBNORM(SUBNORM), .PIPE_A2(1'b1), .DSP_SHIFT(FP_DSP), .NORM_B(1'b1), .PIPE_B2(1'b1), .DSP_AL(FP_DSPAL),
                 .EZ_IN(1'b1), .SWB(1'b1)) u_add (
      .clk, .rst_n(1'b1), .in_valid(1'b1), .a(prod), .b(c_d4), .sub(1'b0), .a_ez(prod_ez), .b_ez(c_d4z),
      .out_valid(sv), .result(sum), .overflow(), .underflow(s_unf), .invalid());

    // post-op at +12: which constant replaces the sum, pz +0 or pk the clamp
    // (1.0 Supermodel, 255 MAME). Only the flags are decided at +12; they are
    // registered beside the raw result and applied on the way into each
    // memory at +13, the cycle that otherwise only routes the register to the
    // memory's input (the clamp's compare and its 32-bit select in front of
    // the write-back register missed 10 ns at -40C, R73's lateack_s3)
    logic        pz, pk;
    logic        neg, isnan, iszero;
    localparam logic [31:0] PK = SM_LIGHT ? 32'h3f80_0000 : 32'h437f_0000;
    always_comb begin
      isnan  = (sum[30:23] == 8'hff) && (sum[22:0] != 23'd0);
      iszero = (sum[30:0] == 31'd0);
      neg    = sum[31] && !isnan && !iszero;
      pz = 1'b0; pk = 1'b0;
      if (SM_LIGHT) begin
        if (wq[WB].post == 2'd1 && neg) pz = 1'b1;
        else if ((wq[WB].post == 2'd1 || wq[WB].post == 2'd2) && !sum[31] && !isnan && sum[30:0] > 31'h3f80_0000)
          pk = 1'b1;
      end else begin
        if ((wq[WB].post == 2'd1 || wq[WB].post == 2'd3) && neg) pz = 1'b1;
        else if (wq[WB].post == 2'd3 && !sum[31] && !isnan && sum[30:0] > 31'h437f_0000) pk = 1'b1;
      end
    end

    logic div_wb;
    assign div_wb = dv[11] && d_ov && dl[11] == l && dcur.lanes[l];

    // write-back: the result, the divide's or the external port's, chosen at
    // +12 and registered with its post-op flags; each memory is written at
    // +13 from the register, the flags' constant put in on the way
    logic        we_n, bwe_n;
    logic [7:0]  wa_n;
    logic [4:0]  bwa_n;
    logic [31:0] wd_n, bwd_n;
    // the lane's result, the MAC's or the divide's (the schedule never lets
    // both write in one cycle), chosen once for both files
    logic        mac_l;
    logic [31:0] rr;
    // (wbs) the write-back's select from the lane's own registers: run_l a copy of running, ml_q of mac_l
    // (mac10 && wq[WB].lanes[l]) and mlw_q of mac_l && wq[WB].wrf, each loaded with its original's next value (wq11
    // is what wq[WB] and mac12 load, with no reset on any of them). running (the program counter's, 31-35 loads a lane)
    // and wq[WB].lanes / mac12 into the 32-bit select were a 5.3 ns and a 3.7 ns hop from the shared part into the
    // lane (running / wq.lanes -> wd_n -> swr_r, 15-24 endpoints at -1.10 / -1.14 ns, rak_s1 / s2). Same values every
    // clock; zero cycles.
    (* dont_merge *) logic run_l, ml_q, mlw_q;
    always_ff @(posedge clk) begin
      ml_q  <= wq11.v && !wq11.div && wq11.lanes[l];
      mlw_q <= wq11.v && !wq11.div && wq11.lanes[l] && wq11.wrf;
    end
    always_ff @(posedge clk) begin
      if (rst) run_l <= 1'b0;
      else if (!run_l) begin if (start) run_l <= 1'b1; end
      else if (!fetch && wcnt == 7'd0 && u_end && !(OVL && start)) run_l <= 1'b0;
    end
`ifdef VERILATOR
    /* verilator lint_off PROCASSINIT */
    logic wbs_on = 1'b0;
    /* verilator lint_on PROCASSINIT */
    always_ff @(posedge clk) begin
      if (rst) wbs_on <= 1'b1;   // from the first reset on: no comparison of initial values
      if (wbs_on && !rst && (run_l != running || ml_q != (mac10 && wq[WB].lanes[l]) || mlw_q != (mac10 && wq[WB].lanes[l] && wq[WB].wrf)))
        $fatal(1, "r3d_vpu: the write-back select's lane copies (wbs)");
    end
`endif
    // (sws) swr_r is loaded from sum, not wd_n. A side memory is written only by a MAC write-back (sw_we[l] is
    // mac10 && wside && lanes[l]) while the engine runs (study V3's check below), and in that clock wd_n is rr = sum
    // (ml_q is set, so rr is sum; run_l is set, so every arm of wd_n's select is rr): sw_data is the same at every
    // clock a side memory or the store's forward takes it. wd_n keeps one load (wd_r, by the lane's register file)
    // where it had two 17-22 LABs apart (u3 s6 / s3: 1.6-4.9 % of the geometry box's demand), and the VPU's results
    // -> swr_r family (u_add / i_div result, ml_q, dcur.wrf -> wd_n -> swr_r, 2-4 levels; u3 s3 -1.723) becomes
    // u_add's result register -> swr_r, no logic. swd_r is that register already (the check's alone).
    assign mac_l = ml_q;
    assign rr = mac_l ? sum : d_res;
    always_comb begin
      we_n = 1'b0; wa_n = ext_waddr; wd_n = run_l ? rr : ext_wdata[l];
      if (mlw_q) begin
        we_n = 1'b1; wa_n = wq[WB].dst; wd_n = rr;
      end else if (div_wb && dcur.wrf) begin
        we_n = 1'b1; wa_n = dcur.dst; wd_n = rr;
      end else if (!run_l && ext_we[l]) begin
        we_n = 1'b1;
      end
      bwe_n = 1'b0; bwa_n = ext_baddr; bwd_n = ext_bdata;
      if (mac_l && wq[WB].wbc) begin
        bwe_n = 1'b1; bwa_n = wq[WB].dstb; bwd_n = rr;
      end else if (div_wb && dcur.wbc) begin
        bwe_n = 1'b1; bwa_n = dcur.dstb; bwd_n = rr;
      end else if (!run_l && ext_bwe && ext_bbank == l) begin
        bwe_n = 1'b1;
      end
    end
    // (wdr) wd_r for the lane's own register file, and swr_r, a copy loaded exactly as wd_r (the same next
    // value every clock), for the geometry's side memories (the vertex store, the projection output, the set-up's
    // output) and the store's forward: wd_r into u_vsa / u_so / u_vsc was a route of 9.6-10.7 ns with no logic (7
    // loads, the side memories far from the lane's) in the 95 MHz fits. Each copy can sit by its own memories. Both
    // dont_merge, so the fit keeps two. bwd_r stays one register: its two loads are the broadcast file's two blocks
    // in this module; swd_r has no load in a build (SM_LIGHT's side word is wd_r's value) and is the check's alone.
    (* dont_merge *) logic [31:0] wd_r;
    (* dont_merge *) logic [31:0] swr_r;
    logic [31:0] bwd_r, swd_r;
    logic        wpz, wpk, spz, spk;
    always_ff @(posedge clk) begin
      we <= we_n && !rst; wa <= wa_n; wd_r <= wd_n; swr_r <= sum;   // (sws) swr_r from the MAC's sum, not wd_n
      wpz <= mlw_q && pz; wpk <= mlw_q && pk;
      bc_we[l] <= bwe_n && !rst; bc_waddr[l] <= bwa_n; bwd_r <= bwd_n;
      sw_we[l] <= mac10 && wq[WB].wside && wq[WB].lanes[l] && !rst;
      swd_r <= sum; spz <= pz; spk <= pk;
    end
    // (rfc) u_rfc's copies, the same next values as we / wa
    always_ff @(posedge clk) begin we_c <= we_n && !rst; wa_c <= wa_n; end
`ifdef VERILATOR
    /* verilator lint_off PROCASSINIT */
    logic rfc_on = 1'b0;
    /* verilator lint_on PROCASSINIT */
    always_ff @(posedge clk) begin
      rfc_on <= 1'b1;
      if (rfc_on && (we_c != we || wa_c != wa)) $fatal(1, "r3d_vpu: u_rfc's write port copies (rfc)");
    end
`endif
    // the micro-code puts post-op results only in the lane registers, and, with
    // MAME's rows, the shade clamp (post 3) into a side memory; never into the
    // broadcast file (gen_ucode.py asserts it), so only those carry the select
    assign wd = wpz ? 32'd0 : wpk ? PK : wd_r;
    assign bc_wdata[l] = bwd_r;
    // GRD: the short kernels' guard flags from the broadcast write port's registers (every writer, kernel or external,
    // goes through bc_we / bc_waddr / bwd_r)
    if (GRD) begin : g_grd
      // the word's tests registered first (gq_*), then the flag of the entry written: two short stages, the flags a
      // clock behind the broadcast file (r3d_geo decides a kernel later than that; its check reads the words themselves)
      logic [3:0] tf;
      logic       cf;
      logic       gq_we, gq_e, gq_z, gq_one, gq_fin;
      logic [4:0] gq_wa;
      always_ff @(posedge clk) begin
        gq_we <= bc_we[l] && !rst; gq_wa <= bc_waddr[l];
        gq_e <= bwd_r[30:23] < 8'd190; gq_fin <= bwd_r[30:23] != 8'hff; gq_z <= bwd_r == 32'd0; gq_one <= bwd_r == 32'h3f80_0000;
      end
      always_ff @(posedge clk) begin
        if (rst) begin tf <= '0; cf <= 1'b0; end
        else if (gq_we) begin
          for (int i = 0; i < 4; i++)
            if (gq_wa == 5'(R_BC_TOP + i))
`ifdef MDL_PLANT
              tf[i] <= (l == 3) ? gq_z : gq_e;
`else
              tf[i] <= (l == 3) ? ((i == 3) ? gq_one : gq_z) : gq_e;
`endif
          if (gq_wa == 5'(R_BC_CU)) cf <= gq_fin;
        end
      end
      assign g_top[l] = tf[0]; assign g_top[4 + l] = tf[1]; assign g_top[8 + l] = tf[2]; assign g_top[12 + l] = tf[3];
      if (l == 1) begin : g_cu1 assign g_cu[0] = cf; end
      if (l == 2) begin : g_cu2 assign g_cu[1] = cf; end
    end else begin : g_nogrd
      assign g_top[l] = 1'b0; assign g_top[4 + l] = 1'b0; assign g_top[8 + l] = 1'b0; assign g_top[12 + l] = 1'b0;
      if (l == 1) begin : g_cu1 assign g_cu[0] = 1'b0; end
      if (l == 2) begin : g_cu2 assign g_cu[1] = 1'b0; end
    end
    assign sw_data[l] = SM_LIGHT ? swr_r : spz ? 32'd0 : spk ? PK : swr_r;
`ifdef VERILATOR
    // (sws) swr_r against wd_r (what it was loaded with before) at every clock its value is taken: the side
    // memories and the store's forward take sw_data only under sw_we[l], which is loaded in the same clock as swr_r
    always_ff @(posedge clk)
      if (!rst && sw_we[l] && swr_r != wd_r) $fatal(1, "r3d_vpu: sws, the side memories' word against wd_r");
`endif
`ifdef VERILATOR
    // (study V3) the side memory's word from wd_r: a MAC write-back only while the engine runs (gen_ucode.py ends a
    // kernel after its last write), so wd_r holds rr = sum at every side write; and the old register beside it
    logic [31:0] swd_chk;
    always_ff @(posedge clk) begin
      swd_chk <= sum;
      if (!rst && mac_l && !running) $fatal(1, "r3d_vpu: a MAC write-back with the engine idle");
      if (!rst && sw_we[l] && wd_r != swd_chk) $fatal(1, "r3d_vpu: the side word from wd_r");
    end
`endif
`ifdef VERILATOR
    always_ff @(posedge clk)
      if (mac10 && wq[WB].lanes[l] && (pz || pk) && (wq[WB].wbc || (SM_LIGHT && wq[WB].wside)))
        $error("r3d_vpu: a post-op result into a memory without the post-op select");
`endif

`ifdef VERILATOR
    // subnormal monitor: operands at +2 (multiplier and divider inputs), the
    // product and the addend at +6, the sum at +12; flushed results by flag
    always_comb begin
      sn_ev[l] = 1'b0;
      if (wq[2].v && wq[2].lanes[l] && (issub(opA[l]) || issub(b_op))) sn_ev[l] = 1'b1;
      if (wq[6 + ML].v && !wq[6 + ML].div && wq[6 + ML].lanes[l] && (issub(prod) || issub(c_d4) || p_unf)) sn_ev[l] = 1'b1;
      if (mac10 && wq[WB].lanes[l] && (issub(sum) || s_unf)) sn_ev[l] = 1'b1;
    end
`endif
  end
  endgenerate
  always_ff @(posedge clk) sw_addr <= wq[WB].dst[6:0];

`ifdef VERILATOR
  // pool occupancy: instructions issued, and lane operations (issue x lanes)
  logic [31:0] iss_cnt /* verilator public_flat_rd */;
  logic [31:0] lop_cnt /* verilator public_flat_rd */;
  // study R99: MAC words using lane 2 or 3 (a second pass on a two-lane pool)
  logic [31:0] hi_cnt /* verilator public_flat_rd */;
  always_ff @(posedge clk) begin
    if (rst) hi_cnt <= '0;
    else if (u_valid && !u_div && (u_lanes[3:2] != 2'b00)) hi_cnt <= hi_cnt + 32'd1;
  end
  always_ff @(posedge clk) begin
    if (rst) begin iss_cnt <= '0; lop_cnt <= '0; end
    else if (u_valid) begin
      iss_cnt <= iss_cnt + 32'd1;
      lop_cnt <= lop_cnt + 32'(u_lanes[0]) + 32'(u_lanes[1]) + 32'(u_lanes[2]) + 32'(u_lanes[3]);
    end
  end
  always_ff @(posedge clk) begin
    if (rst) subn_cnt <= '0;
    else subn_cnt <= subn_cnt + 32'(sn_ev[0]) + 32'(sn_ev[1]) + 32'(sn_ev[2]) + 32'(sn_ev[3])
                   + 32'(dv[11] && dcur.lanes[dl[11]] && d_tiny);
  end
`endif

endmodule
