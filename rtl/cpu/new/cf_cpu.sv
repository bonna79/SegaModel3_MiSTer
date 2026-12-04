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
// The rebuilt 603e (cpu-func: the 135 MHz pipeline, `ipipe`) as a drop-in for ppc_cpu: the same parameters, ports and
// memory protocol (ppc_cache_pkg), so m3_system takes either. The pipeline's two memory ports (the fetch side's and the
// data side's, each one transaction at a time) go onto the one port through cf_biu, as ppc_cpu's arbiter does for its
// two caches. Parameters ppc_cpu has that shape its own core (BTB, FETCH2, DIRN, LA, LU2, FAST, EWL, WV, RPE, F1S, F1C,
// RPX) are accepted and not used: the rebuild has its own forms of them or not yet (WV: a store miss fills; see
// sm3-builds/cpu-func/NOTES.md).

module cf_cpu
  import ppc_cache_pkg::*;
#(
  parameter logic [31:0] RESET_PC = 32'hFFF0_0100,
  parameter logic [31:0] PVR      = 32'h0006_0101,
  parameter logic [31:0] PVR2     = PVR,
  parameter bit          BTB      = 1'b1,
  parameter bit          FETCH2   = 1'b0,
  parameter int          DIRN     = 0,
  parameter bit          LA       = 1'b1,
  parameter bit          SNOOP    = 1'b1,
  parameter bit          LU2      = 1'b1,
  parameter bit          ISB      = 1'b0,
  parameter bit          FAST     = 1'b1,
  parameter bit          EWL      = 1'b0,
  parameter bit          WV       = 1'b1,
  parameter bit          RPE      = 1'b1,
  parameter bit          F1S      = 1'b1,
  parameter bit          F1C      = 1'b1,
  parameter bit          RPX      = 1'b1,
  // the FP issue (cf_fpx: build with +define+CF_FP); 0 leaves the FP instructions illegal
`ifdef CF_FP
  parameter bit          FPI      = 1'b1
`else
  parameter bit          FPI      = 1'b0
`endif
)(
  input  logic        clk,
  input  logic        rst,
  input  logic        pvr_alt,

  output logic        m_req,
  output logic [1:0]  m_cmd,
  output logic [31:0] m_addr,
  output logic [3:0]  m_be,
  output logic [31:0] m_wdata,
  output logic [3:0]  m_wbe,
  input  logic        m_ack,
  input  logic        m_wnext,
  input  logic        m_rvalid,
  input  logic [31:0] m_rdata,

  input  logic        sn_req,
  input  logic [31:5] sn_addr,
  input  logic        sn_inv,
  output logic        sn_ack,

  input  logic        tb_tick,
  input  logic        ext_int,
  output logic        dec_wr,
  output logic [31:0] dec_val,
  output logic [7:0]  ev,
  output logic [5:0]  ev_mmu,
  output logic [3:0]  ev_btb,

  output logic        rt_valid,
  output logic        rt_last,
  output logic [31:0] rt_pc,
  output logic [31:0] rt_insn,
  output logic        rt_gpr_we,
  output logic [4:0]  rt_gpr,
  output logic        rt_gpr_sh,
  output logic [1:0]  rt_irq,
  output logic [31:0] rt_gpr_val,
  output logic [31:0] rt_cr,
  output logic [31:0] rt_xer,
  output logic [31:0] rt_lr,
  output logic [31:0] rt_ctr,
  output logic [31:0] rt_msr,
  output logic [31:0] rt_srr0,
  output logic [31:0] rt_srr1,
  output logic [31:0] rt_fpscr,
  output logic        rt_fpq,
  output logic        rt_fw_en,
  output logic [4:0]  rt_fw_idx,
  output logic [63:0] rt_fw_val,
  output logic [10:0] rt_dly,
  output logic        t_dreq,
  output logic        t_dwe,
  output logic [31:0] t_daddr,
  output logic [3:0]  t_dwimg,
  output logic [2:0]  t_dop,
  output logic        t_dvalid,
  output logic [31:0] t_drdata,
  output logic [3:0]  t_dbe,
  output logic [31:0] t_dwdata,
  output logic        t_drsv,
  output logic        t_dcnd,
  output logic        t_dxlp,
  output logic        t_dxgo,
  output logic        t_dxcan,
  output logic [19:0] t_dxpa,
  output logic [3:0]  t_dxwimg
);

  // ------------------------------------------------------------ the pipeline
  logic        im_req, im_ack, im_rvalid;
  logic [1:0]  im_cmd;
  logic [31:0] im_addr;
  logic        dm_req, dm_ack, dm_wnext, dm_rvalid;
  logic [1:0]  dm_cmd;
  logic [31:0] dm_addr, dm_wdata;
  logic [3:0]  dm_be;
  logic        rv, rexc, rwe, rmore;
  logic [3:0]  rcause;
  logic [29:0] rpc;
  logic [4:0]  rrd;
  logic [31:0] rval, ccr, clr, cctr, cxer, cmsr, csrr0, csrr1;
  logic        cca, rrfi;

  logic        f_en, f_idle;
  logic [4:0]  f_idx;
  logic [63:0] f_val;
  logic [31:0] f_fpscr;
  ipipe #(.ROTF(1'b1), .BUS(1'b1), .FP(FPI), .INVT(20'hF00FF), .RPC(RESET_PC[31:2]), .MSR0(32'h0000_0040), .PVRA(PVR), .PVRB(PVR2), .HID0R(32'd0)) u_ip (
    .pvr_alt, .sn_req, .sn_inv, .sn_addr, .sn_ack,
    .clk, .rst,
    .im_req, .im_cmd, .im_addr, .im_ack, .im_rvalid,
    .dm_req, .dm_cmd, .dm_addr, .dm_be, .dm_wdata, .dm_ack, .dm_wnext, .dm_rvalid, .m_rdata,
    .im_we(1'b0), .im_way(2'd0), .tg_i(1'b0), .inj_ipw(1'b0), .inj_imiss(1'b0), .ev_req(1'b0), .ev_way(2'd0), .ev_set(7'd0),
    .im_wa(11'd0), .im_wd(32'd0), .tg_we(1'b0), .tg_way(2'd0), .tg_set(8'd0), .tg_d(20'd0),
    .ext_int, .tb_tick, .inj_miss(1'b0), .inj_exc(1'b0), .inj_pw(1'b0), .inj_n(4'd0),
    .rt_v(rv), .rt_exc(rexc), .rt_we(rwe), .rt_cause(rcause), .rt_pc(rpc), .rt_rd(rrd), .rt_val(rval),
    .c_cr(ccr), .c_lr(clr), .c_ctr(cctr), .c_ca(cca), .c_xer(cxer),
    .rt_more(rmore), .c_msr(cmsr), .c_srr0(csrr0), .c_srr1(csrr1), .dec_wr, .dec_val,
    .fw_en(f_en), .fw_idx(f_idx), .fw_val(f_val), .fpscr(f_fpscr), .fp_idle(f_idle), .rt_rfi(rrfi));

  // ------------------------------------------------------------ the memory port
  cf_biu u_biu (
    .clk, .rst,
    .im_req, .im_cmd, .im_addr, .im_ack, .im_rvalid,
    .dm_req, .dm_cmd, .dm_addr, .dm_be, .dm_wdata, .dm_ack, .dm_wnext, .dm_rvalid,
    .m_req, .m_cmd, .m_addr, .m_be, .m_wdata, .m_wbe, .m_ack, .m_wnext, .m_rvalid);


  // ------------------------------------------------------------ the trace, as ppc_cpu's (a record a uop)
  assign rt_valid   = rv;
  assign rt_last    = !rmore || rexc;      // (an exception record ends its instruction, as in ppc_cpu's trace)
  assign rt_pc      = {rpc, 2'b00};
  assign rt_insn    = rrfi ? 32'h4C00_0064 : 32'd0;      // (only rfi is told apart: the replay bench's handler accounting)
  assign rt_gpr_we  = rwe && !rexc;
  assign rt_gpr     = rrd;
  assign rt_gpr_sh  = 1'b0;
  assign rt_irq     = (rv && rexc && rcause == 4'd9) ? 2'd1 : (rv && rexc && rcause == 4'd10) ? 2'd2 : 2'd0;
  assign rt_gpr_val = rval;
  assign rt_cr      = ccr;
  assign rt_xer     = cxer;
  assign rt_lr      = clr;
  assign rt_ctr     = cctr;
  assign rt_msr     = cmsr;
  assign rt_srr0    = csrr0;
  assign rt_srr1    = csrr1;
  assign rt_fpscr   = f_fpscr;
  assign rt_fpq     = f_idle;
  assign rt_fw_en   = f_en;
  assign rt_fw_idx  = f_idx;
  assign rt_fw_val  = f_val;
  assign rt_dly     = 11'd0;
  assign ev         = {3'd0, 1'b0, 1'b0, 2'd0, rv && !rmore};      // ev[0]: an instruction retired (m3_cpu_mon)
  assign ev_mmu     = {2'd0, (rv && rexc) ? rcause : 4'd0};
  assign ev_btb     = 4'd0;
  assign {t_dreq, t_dwe, t_daddr, t_dwimg, t_dop, t_dvalid, t_drdata, t_dbe, t_dwdata, t_drsv, t_dcnd} = '0;
  assign {t_dxlp, t_dxgo, t_dxcan, t_dxpa, t_dxwimg} = '0;
endmodule

// The two sides' memory ports onto ppc_cpu's one, as ppc_cpu's own arbiter: one transaction at a time, the data side first
// when both ask; a transaction belongs to its side from its grant to its completion (eight read beats, eight write beats,
// one read beat, or a single write's acknowledge), and every response goes to that side alone.
module cf_biu
  import ppc_cache_pkg::*;
(
  input  logic        clk, rst,
  input  logic        im_req,
  input  logic [1:0]  im_cmd,
  input  logic [31:0] im_addr,
  output logic        im_ack, im_rvalid,
  input  logic        dm_req,
  input  logic [1:0]  dm_cmd,
  input  logic [31:0] dm_addr,
  input  logic [3:0]  dm_be,
  input  logic [31:0] dm_wdata,
  output logic        dm_ack, dm_wnext, dm_rvalid,
  output logic        m_req,
  output logic [1:0]  m_cmd,
  output logic [31:0] m_addr,
  output logic [3:0]  m_be,
  output logic [31:0] m_wdata,
  output logic [3:0]  m_wbe,
  input  logic        m_ack, m_wnext, m_rvalid
);
  logic        own, od, acked;
  logic [2:0]  beats;
  wire         sel_d = own ? od : dm_req;
  wire         ask   = own ? !acked : (dm_req || im_req);
  assign m_req   = ask && (sel_d ? dm_req : im_req);
  assign m_cmd   = sel_d ? dm_cmd  : im_cmd;
  assign m_addr  = sel_d ? dm_addr : im_addr;
  assign m_be    = sel_d ? dm_be   : 4'hF;
  assign m_wdata = dm_wdata;
  assign m_wbe   = 4'hF;
  assign dm_ack    = m_ack && sel_d;
  assign im_ack    = m_ack && !sel_d;
  assign dm_rvalid = m_rvalid && own && od;
  assign im_rvalid = m_rvalid && own && !od;
  assign dm_wnext  = m_wnext && own && od;
  wire one_beat = m_cmd == MC_RD;
  always_ff @(posedge clk) begin
    if (rst) begin
      own <= 1'b0; acked <= 1'b0;
    end else if (!own) begin
      if (m_req && m_ack) begin
        own <= m_cmd != MC_WR; od <= sel_d; acked <= 1'b1;
        beats <= one_beat ? 3'd0 : 3'd7;
      end else if (m_req) begin
        own <= 1'b1; od <= sel_d; acked <= 1'b0;
      end
    end else if (!acked) begin
      if (m_ack) begin
        acked <= 1'b1;
        beats <= one_beat ? 3'd0 : 3'd7;
        if (m_cmd == MC_WR) own <= 1'b0;
      end
    end else if (m_rvalid || m_wnext) begin
      if (beats == 3'd0) own <= 1'b0;
      else beats <= beats - 3'd1;
    end
  end
endmodule
