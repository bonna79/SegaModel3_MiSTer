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
// The second SDRAM (study D-66, D-68): the CPU's work RAM on a memory of its
// own, so its fills and cast-outs no longer queue behind the Real3D's ROM and
// texture traffic on the first SDRAM. The bus's work-RAM transactions (m3_bus
// s_w2: both masters', the 53C810's included) come here instead of to the
// first SDRAM's port; everything else stays where it was.
//
//   m3_bus s_* (s_w2) --> m3_sdr_port --> m2_sdram port 0 --> SDRAM2 pins
//
// The port and the controller are the first SDRAM's, with port 0's options
// (write bursts, the line fill as one sixteen-column read from the critical
// word, posted line writes, fast dispatch, the bank hash), on the same clock,
// so a work-RAM access costs what it did, less the waiting for other ports.
// Port 0 is in m2_sdram's priority class (PRI / PRI_TOP): today it is alone,
// and when the sound board's clients come onto this memory (D-63, port 1 on)
// it stays ahead of them. Port 1 is that place, tied off.
//
// The work RAM keeps its SDRAM byte address, SDR_RAM (0x6400000-0x6BFFFFF), so
// the bus's s_sa needs no other base: on the 128 MB module that is the second
// chip, as snd2's map reserves for the CPU (R178: free from 0x4800000).
//
// The start-up probe (snd2's, R178): once the controller is up, four words at
// the work RAM's base are written (the controller's write port, which nothing
// else uses here) with four patterns and read back as their group on port 0,
// then the same with the patterns inverted. With no module the DQ lines float
// (weak pull-ups; a floating bus can hold the last value driven, so the four
// words differ from each other and from their inverses). SDRAM2_EN low counts
// as missing without a try. ok rises when it passed and m3_system holds the
// game in reset until then; missing is sticky, and the OSD says so every 4.5 s
// (info_req: hps_io's info 1, Model3.sv's "I," line). The probe owns port 0
// only before ok, while the bus is held: its address is a mux on port 0's
// (a register select), its request an OR (the port's is low then).
//
// The pins are always driven (d130, cl3/NOTES.md: a floating second SDRAM
// cost the 130 MHz build its margin): straight from m2_sdram's registers, so
// they pack into the I/O cells (sys_dual_sdram.tcl's FAST_OUTPUT_REGISTER).
// Idle is m2_sdram's NOP; on the 128 MB module nCS picks one chip or the
// other, so NOP is how both are left alone, as on the first SDRAM.

module m3_sdr2
  import ppc_cache_pkg::*;
#(
  parameter int          AW       = 26,
  parameter int          CLK_MHZ  = 120,
  parameter int          T_REFI   = 924,
  parameter int          T_RC     = 8,
  parameter int          T_RAS    = 6,
  parameter int          T_RCD    = 2,                // sys140: tRCD and tRP (15 ns) in clocks, m3_system's from its clock
  parameter int          T_RP     = 2,
  parameter bit          CAPCLK   = 1'b0,             // sys140: m2_sdram's CAPCLK / CAPPIPE (dq_r on clk_cap, one more register)
  parameter bit          CAPPIPE  = 1'b0,
  parameter bit          OPIPE    = 1'b0,             // sys140: a register stage on the pins (m3_sdr_opipe; m2_sdram XLAT 1)
  parameter int          CAPX     = 0,                // sys140: m2_sdram's CAPX (more capture registers)
  parameter bit          CAL      = 1'b0,             // sys140: the read-capture calibration (m3_sdr_cal) after the probe
  parameter bit          XCAL     = 1'b0,             // area-sys: the calibration is m3_system's shared engine (x_*), not one here
  parameter bit          CPROBE   = 1'b1,             // area-sys: with CAL, the start-up probe runs first (0: no probe; see below)
  parameter logic [26:0] PROBE_SA = 27'h640_0000,     // the probe's four words: the work RAM's base (SDR_RAM)
  parameter bit          L16      = 1'b1,
  parameter bit          LW1      = 1'b1,
  parameter bit          PAIR     = 1'b1,
  parameter bit          PW       = 1'b1,
  parameter bit          FWD      = 1'b1,
  parameter bit          FREQ     = 1'b1,
  parameter int          PW_DLY   = 8,
  parameter bit          BXOR     = 1'b1,
  parameter bit          WRT      = 1'b0,             // m2_sdram WRT: S_WRRC waits tWR only
  parameter bit          EAK      = 1'b0,             // m2_sdram EAK: a write's acknowledge a clock sooner
  parameter int          RFD      = 0,                // m2_sdram RFD: refreshes owed while work waits
  parameter int          WTA      = 0,                // m2_sdram WTA: a write WTA clocks after the last READ
  parameter bit          BXC      = 1'b0,             // m2_sdram BXC: the work RAM over both chips' banks (DCHIP1 off)
  parameter bit          FDSP     = 1'b1,
  parameter bit          HITRD    = 1'b0,
  parameter bit          DSPC     = 1'b0,             // m2_sdram DSPC: PRECHARGE / ACTIVATE from S_DISPATCH
  parameter bit          HRL      = 1'b0,             // m2_sdram HRL: HITRD's read guard loaded a clock later
  parameter bit          DLSEL    = 1'b0,             // m2_sdram DLSEL: the delivery's word select after the capture slots
  parameter int          INFO_BIT = 28                // the OSD message's period: 2^(INFO_BIT+1) clocks (4.1 s at 130 MHz)
) (
  input  logic          clk,
  input  logic          clk_cap,       // sys140: the DQ capture clock (CAPCLK)
  input  logic          mem_rst_n,     // the memory's reset (PLL lock)
  input  logic          ra_clr,        // m3_sdr_port's (the game's reset)
  input  logic          en,            // SDRAM2_EN (static)
  output logic          ok,            // the probe passed: the game may run
  output logic          missing,       // the probe failed (sticky)
  output logic          info_req,      // hps_io info_req: the OSD's message while missing
  // sys140: the calibration (CAL): the capture clock's offset to the stepper and its state, the OSD's choice, results
  input  logic [4:0]    cal_osd,
  output logic [5:0]    cal_off,
  input  logic          cal_settled,
  output logic [6:0]    cal_width,
  output logic [5:0]    cal_last,
  output logic [5:0]    cal_flags,
  // area-sys (XCAL): the shared engine (m3_sdr_cal NS 2, in m3_system), whose transactions come in on s_* (m3_system
  // selects them there for both SDRAMs' ports at once, so there is no select here): the probe's end (the module
  // there, or not), this SDRAM's done and no-window flag, and s_idle for the engine's other-SDRAM traffic
  output logic          x_go,
  output logic          x_skip,
  input  logic          x_done,
  input  logic          x_none,
  output logic          s_idle,

  // the bus's work-RAM transactions (m3_bus s_*, s_w2)
  input  logic          s_req,
  input  logic [1:0]    s_cmd,
  input  logic [AW:0]   s_sa,
  input  logic          s_swap,
  input  logic          s_zero,
  input  logic [3:0]    s_be,
  input  logic [31:0]   s_wdata,
  input  logic [3:0]    s_wbe,
  output logic          s_ack,
  output logic          s_wnext,
  output logic          s_rvalid,
  output logic [31:0]   s_rdata,

  // the pins
  input  logic [2:0]    rd_lat_sel,
  output logic          sd_cs_n, sd_ras_n, sd_cas_n, sd_we_n,
  output logic [1:0]    sd_ba,
  output logic [12:0]   sd_a,
  output logic [15:0]   sd_dq_o,
  output logic          sd_dq_oe,
  input  logic [15:0]   sd_dq_i
);

  logic        mem_ready;
  logic        en_s1, en_s2;
  always_ff @(posedge clk) begin en_s1 <= en; en_s2 <= en_s1; end

  // ---- sys140: the calibration (CAL). It starts once the probe is over with the module there (SDRAM2_EN), owns
  // the port's s_* until it is done (the bus is held off: ok is still low, so the game is in reset), and then `ok`
  // says the calibration found a passing window (the probe's own reads were at the generated phase, which may be
  // outside it). Without CAL: done from reset, ok the probe's, as before
  logic        k_req, k_done, k_go, k_own, k_none;
  logic [1:0]  k_cmd;
  logic [AW:0] k_sa;
  logic [3:0]  k_be, k_wbe;
  logic [31:0] k_wdata;
  generate if (XCAL) begin : g_xcal
    // (the engine's lines here are its BASE_B, PROBE_SA ^ 0x100000 as below; m3_system forces the address's top bits)
    assign k_req = 1'b0; assign k_cmd = '0; assign k_sa = '0; assign k_be = '0; assign k_wbe = '0; assign k_wdata = '0;
    assign k_done = x_done; assign k_own = 1'b0; assign k_none = x_none;
    assign cal_off = '0; assign cal_width = '0; assign cal_last = '0; assign cal_flags = '0;
    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_cal = &{1'b0, cal_osd, cal_settled};
    /* verilator lint_on UNUSEDSIGNAL */
  end else begin : g_cal
    m3_sdr_cal #(.AW(AW), .EN(CAL), .BASE(PROBE_SA ^ 27'h010_0000), .TWO_CHIPS(1'b0)) u_cal (   // (1 MiB past the probe's words)
      .clk, .rst(!mem_rst_n), .start(k_go), .skip_b(1'b0), .done(k_done), .busy(),
      .s_req(k_req), .s_cmd(k_cmd), .s_sa(k_sa), .s_be(k_be), .s_wdata(k_wdata), .s_wbe(k_wbe),
      .s_ack, .s_wnext, .s_rvalid, .s_rdata, .s_idle(1'b1),
      .osd(cal_osd), .off(cal_off), .settled(cal_settled), .c_width(cal_width), .c_centre(),
      .c_last(cal_last), .c_off(), .c_flags(cal_flags), .pass_map());
    assign k_own = !k_done; assign k_none = cal_flags[0];
    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_x = &{1'b0, x_done, x_none};
    /* verilator lint_on UNUSEDSIGNAL */
  end endgenerate
  wire         q_cal = CAL && k_own;
  wire         q_req = q_cal ? k_req : s_req;
  wire  [1:0]  q_cmd = q_cal ? k_cmd : s_cmd;
  wire  [AW:0] q_sa  = q_cal ? k_sa : s_sa;
  wire         q_swap = !q_cal && s_swap, q_zero = !q_cal && s_zero;
  wire  [3:0]  q_be  = q_cal ? k_be : s_be;
  wire  [31:0] q_wdata = q_cal ? k_wdata : s_wdata;
  wire  [3:0]  q_wbe = q_cal ? k_wbe : s_wbe;

  // ---- the bus's port
  logic        sp_req, sp_we, sp_long, sp_lo, sp_ack;
  logic [AW:1] sp_addr;
  logic [15:0] sp_din;
  logic [1:0]  sp_be;
  logic [63:0] sp_dout;
  logic [3:0]  wb_col;
  logic [15:0] wb_din;
  logic [1:0]  wb_be;
  m3_sdr_port #(.AW(AW), .L16(L16), .LW1(LW1), .PAIR(PAIR), .RA(1'b0), .PW(PW), .FWD(FWD), .FREQ(FREQ), .PW_DLY(PW_DLY)) u_port (
    .clk, .rst(!mem_rst_n), .ra_clr,
    .s_req(q_req), .s_cmd(q_cmd), .s_sa(q_sa), .s_swap(q_swap), .s_zero(q_zero), .s_be(q_be), .s_wdata(q_wdata), .s_wbe(q_wbe),
    .s_ack, .s_wnext, .s_rvalid, .s_rdata, .s_idle,
    .p_req(sp_req), .p_we(sp_we), .p_addr(sp_addr), .p_din(sp_din), .p_be(sp_be), .p_long(sp_long),
    .p_dout(sp_dout), .p_lo(sp_lo), .p_ack(sp_ack), .wb_col, .wb_din, .wb_be);


  // ---- the start-up probe
  typedef enum logic [1:0] { PR_IDLE, PR_W, PR_R, PR_DONE } pr_t;
  pr_t         pr_s;
  logic        pr_act;          // the probe owns port 0 (register: the address mux's select)
  logic        pr_wreq, pr_rreq, pr_pass;
  logic  [1:0] pr_i;
  logic        pr_inv;
  logic [15:0] pr_d;
  logic        wr_ack;
  localparam logic [AW:1] PA = PROBE_SA[AW:1];      // 4-word aligned: the four words are {PA[AW:3], i}
  function automatic logic [15:0] ppat(input logic [1:0] i, input logic inv);
    logic [15:0] v;
    case (i) 2'd0: v = 16'h5AA5; 2'd1: v = 16'h3CC3; 2'd2: v = 16'h0FF0; default: v = 16'h9669; endcase
    ppat = inv ? ~v : v;
  endfunction
  // area-sys: with CAL the probe's verdict was never used (ok and missing are the calibration's: no passing window is
  // a missing module, which also catches the pull-ups' FFFF and a floating bus), so with CPROBE 0 there is no probe:
  // the calibration starts once the controller is up, and the probe's port-0 select and the controller's write port
  // (nothing else here uses it) go at synthesis
  localparam bit NOPR = CAL && !CPROBE;
  always_ff @(posedge clk) begin
    if (!mem_rst_n) begin
      pr_s <= PR_IDLE; pr_act <= !NOPR; pr_wreq <= 1'b0; pr_rreq <= 1'b0; pr_i <= '0; pr_inv <= 1'b0;
      pr_pass <= 1'b1; pr_d <= '0; ok <= 1'b0; missing <= 1'b0;
    end else if (NOPR) begin
      if (mem_ready) pr_s <= PR_DONE;
      if (pr_s == PR_DONE) begin
        if (!en_s2) begin ok <= 1'b0; missing <= 1'b1; end                        // no module: no calibration
        else if (k_done) begin ok <= !k_none; missing <= k_none; end              // no passing window: missing
      end
    end else case (pr_s)
      PR_IDLE: if (mem_ready) begin
        if (!en_s2) begin pr_s <= PR_DONE; pr_pass <= 1'b0; end
        else begin pr_s <= PR_W; pr_i <= '0; end
      end
      PR_W: begin
        if (!pr_wreq && !wr_ack) begin pr_wreq <= 1'b1; pr_d <= ppat(pr_i, pr_inv); end
        else if (pr_wreq && wr_ack) begin
          pr_wreq <= 1'b0; pr_i <= pr_i + 2'd1;
          if (pr_i == 2'd3) pr_s <= PR_R;
        end
      end
      PR_R: begin
        if (!pr_rreq && !sp_ack) pr_rreq <= 1'b1;
        else if (pr_rreq && sp_ack) begin
          pr_rreq <= 1'b0;
          if (sp_dout != {ppat(2'd3, pr_inv), ppat(2'd2, pr_inv), ppat(2'd1, pr_inv), ppat(2'd0, pr_inv)}) pr_pass <= 1'b0;
          pr_inv <= ~pr_inv; pr_i <= '0;
          pr_s <= pr_inv ? PR_DONE : PR_W;
        end
      end
      default: begin
        pr_act <= 1'b0;
        if (!CAL) begin ok <= pr_pass; missing <= !pr_pass; end
        else if (!en_s2) begin ok <= 1'b0; missing <= 1'b1; end                // no module: no calibration
        else if (k_done) begin ok <= !k_none; missing <= k_none; end              // no passing window: missing
      end
    endcase
  end
  assign k_go = (pr_s == PR_DONE) && !pr_act && en_s2;
  assign x_go = k_go;
  assign x_skip = (pr_s == PR_DONE) && !pr_act && !en_s2;      // the probe is over and there is no module
  logic [INFO_BIT:0] inf_cnt;
  always_ff @(posedge clk) begin
    if (!missing) begin inf_cnt <= '0; info_req <= 1'b0; end
    else begin inf_cnt <= inf_cnt + 1'd1; info_req <= inf_cnt[INFO_BIT:INFO_BIT-1] == 2'b01; end
  end

  // ---- the controller: port 0 the bus's (the CPU's work RAM; the probe's reads before ok), port 1 reserved
  localparam int NP = 2;
  logic [NP-1:0]         c_req, c_we, c_ack, c_lo, c_long;
  logic [NP-1:0][AW:1]   c_addr;
  logic [NP-1:0][15:0]   c_din;
  logic [NP-1:0][1:0]    c_be;
  logic [NP-1:0][63:0]   c_dout;
  assign c_req  = {1'b0, sp_req | pr_rreq};
  assign c_we   = {1'b0, sp_we && !pr_act};
  assign c_addr = {{AW{1'b0}}, pr_act ? PA : sp_addr};
  assign c_din  = {16'd0, sp_din};
  assign c_be   = {2'b00, sp_be};
  assign c_long = {1'b0, sp_long && !pr_act};
  assign sp_ack = c_ack[0]; assign sp_lo = c_lo[0]; assign sp_dout = c_dout[0];
  localparam logic [NP-1:0] P0 = NP'(1);
  // (area130) every address here is the work RAM's (8 MiB from PROBE_SA, SDR_RAM) or the probe's, so on the
  // 128 MB module all on the second chip (byte address bit 26): m2_sdram keeps row state for that chip alone
  // (DCHIP1). Port 1's clients (D-63) would end it.
  localparam bit W2_C1 = (PROBE_SA >= 27'h400_0000) && ({1'b0, PROBE_SA} + 28'h80_0000 <= 28'h800_0000);
  logic [1:0] sd_dqm_unused;
  logic       sd_cke_unused;
  // sys140: the controller's pin outputs, straight to the pins or through m3_sdr_opipe (OPIPE)
  logic        q_cs_n, q_ras_n, q_cas_n, q_we_n, q_dq_oe;
  logic [1:0]  q_ba;
  logic [12:0] q_a;
  logic [15:0] q_dq_o;
  generate if (OPIPE) begin : g_op
    m3_sdr_opipe u_op (.clk, .i_cke(1'b1), .i_cs_n(q_cs_n), .i_ras_n(q_ras_n), .i_cas_n(q_cas_n), .i_we_n(q_we_n),
      .i_ba(q_ba), .i_a(q_a), .i_dqm(2'b00), .i_dq_o(q_dq_o), .i_dq_oe(q_dq_oe),
      .sd_cke(), .sd_cs_n, .sd_ras_n, .sd_cas_n, .sd_we_n, .sd_ba, .sd_a, .sd_dqm(), .sd_dq_o, .sd_dq_oe);
  end else begin : g_nop
    assign {sd_cs_n, sd_ras_n, sd_cas_n, sd_we_n, sd_ba, sd_a, sd_dq_o, sd_dq_oe} =
           {q_cs_n, q_ras_n, q_cas_n, q_we_n, q_ba, q_a, q_dq_o, q_dq_oe};
  end endgenerate
  m2_sdram #(.RH5(BXC), .WRT(WRT), .EAK(EAK), .RFD(RFD), .WTA(WTA),   // (rh5) the second module's controller as it was; (r5b) the first's forms with BXC
             .BHI(BXC),   // (bhx) nor bhi's cells: no round-24 row through this controller's row-hit tree
             .COL_BITS(10), .NP(NP), .T_REFI(T_REFI), .T_RC(T_RC), .T_RAS(T_RAS), .T_RCD(T_RCD), .T_RP(T_RP), .CAPCLK(CAPCLK), .CAPPIPE(CAPPIPE), .XLAT(OPIPE ? 1 : 0), .CAPX(CAPX), .ACK_HOLD(1),
             .INIT_NOP(CLK_MHZ * 110), .DUAL(1'b1), .MASK_ON_A(1'b1),
             .PRI(P0), .PRI_TOP(P0), .BXOR(BXOR),
             .WB(P0), .L16(L16 ? P0 : NP'(0)), .PAIR(PAIR ? P0 : NP'(0)), .FDSP(FDSP), .HITRD(HITRD), .DSPC(DSPC), .HRL(HRL), .DLSEL(DLSEL),
             .SHD(P0), .DCHIP1(W2_C1 && !BXC), .BXC(BXC)) u_sdram (   // with BXC half the work RAM is on chip 0
    .clk, .clk_cap, .rst_n(mem_rst_n), .ready(mem_ready), .rd_lat_sel,
    .sd_cke(sd_cke_unused), .sd_cs_n(q_cs_n), .sd_ras_n(q_ras_n), .sd_cas_n(q_cas_n), .sd_we_n(q_we_n), .sd_ba(q_ba),
    .sd_a(q_a), .sd_dqm(sd_dqm_unused), .sd_dq_o(q_dq_o), .sd_dq_oe(q_dq_oe), .sd_dq_i,
    .wr_req(pr_wreq), .wr_addr({PA[AW:3], pr_i}), .wr_din(pr_d), .wr_be(2'b11), .wr_ack,
    .p_req(c_req), .p_we(c_we), .p_addr(c_addr), .p_din(c_din), .p_be(c_be), .p_dout(c_dout), .p_ack(c_ack),
    .p_long(c_long), .p_lo(c_lo), .wb_col, .wb_din, .wb_be, .p_pw2('0),   // (no pair writes)
`ifdef M3_R3B
    .wb_grant(),
`endif
    .dbg_req(), .dbg_grant());

  /* verilator lint_off UNUSEDSIGNAL */
  wire _unused = &{1'b0, sd_dqm_unused, sd_cke_unused, c_ack[1], c_lo[1], c_dout[1]};
  /* verilator lint_on UNUSEDSIGNAL */

`ifdef VERILATOR
  // the probe owns port 0 only while the bus has nothing there
  always_ff @(posedge clk)
    if (mem_rst_n && pr_act && (s_req || sp_req)) $fatal(1, "m3_sdr2: a bus request while the probe owns port 0");
`endif

endmodule
