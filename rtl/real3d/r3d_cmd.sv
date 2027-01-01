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
// Real3D command and status (D-37 stage B): the CPU's and the 53C810's
// accesses to the Real3D's windows, the status word, the ping-pong flip and
// the frame sequence.
//
// Host port (from m3_bus): h_go strobes one access while h_rdy; writes are
// posted (one held here until its target takes it), a read answers on h_rv the
// cycle after. Write data is the little-endian value (the bus word
// byte-reversed, as Supermodel's handlers pass it); read data is in the CPU's
// byte order.
//
//   84000000-3F  status (reads). Word 0 is Supermodel's 0xFDFFFFFF with bit 25
//                the ping-pong bit (FFFFFFFD / FFFFFFFF on the bus), words
//                5-8 its line-of-sight floats (0 in its trace), the rest
//                FFFFFFFF. VF3 reads all nine words through the SDK's
//                little-endian copy (0x63F68 / 0x64230). TOT = 1 reports the
//                Stat_Pckt fields instead: gp_done, rend_done and tot_clks,
//                the last frame's drawing in 33.33 MHz ticks (study 5.3, the
//                section 10 risk row); off by default, as no game has been
//                seen to need it.
//   88000000     command port: the frame's data is complete (Supermodel's
//                Flush): the texture words so far are flushed for upload
//   8C/8E/98     culling and polygon RAM: r3d_mem
//   90, 94       VROM port, texture FIFO: r3d_texup
//   9C           buffer configuration: kept in m3_bus with the JTAG (this
//                design's double buffer needs no update-buffer sizes)
//
// The ping-pong bit flips at the start of the line in tile register 08 (when
// it is below 512), as stage A's m3_bus did. Supermodel's DrawFrame needs the
// command port and a write of tile register 0C before the flip; both clear at
// every flip. A frame is drawn when both came since the last flip and the
// Real3D can take it (the geometry idle, r3d_mem's banks in step, a store bank
// free, no upload running); otherwise it is dropped and the last image stays.
// LATE (D-85, macro M3_R3LATE): a frame the Real3D cannot take at its flip is
// not dropped. It waits with the host held (sw_wait, as for any draw, so
// nothing written after the flip reaches it) and begins as soon as the Real3D
// can take it. A frame whose geometry runs a little past the flip then costs
// that little, not a whole frame of the geometry idle until the next flip. What
// the Real3D does with a frame kicked while it is busy is not documented
// (R189, R191): dropping and starting late are both this core's ways of
// coping with its own speed. With LATE the frame-busy row's swap wait counts
// the late waits too.
//
// A draw: at the flip, r3d_mem swaps its banks and the geometry starts on
// bank R (busy until its records are all out), and the rasteriser begins a
// frame. Flushed textures are uploaded once no earlier frame is still to be
// drawn (they would read the old sheets), and the rasteriser's frame ends only
// when the geometry and the upload are both done, so its replay sees them.
// Layer buffers: four, a frame drawing into a free one; a finished frame is
// shown from the next vertical blank. The Mercury's block-culling bit (its
// JTAG mode word, bit 2) is taken at the draw and hides that frame's 3D.

`timescale 1ns/1ps

module r3d_cmd #(
  parameter bit TOT = 1'b0,
  // sys-timing: HDP 1 takes the decode of a word going in as the FIFO's head from h_dec (m3_bus forms it beside the
  // address select), not from h_addr[31:24] after the select. The same five bits (checked in the bench); 0: as before
  parameter bit HDP = 1'b0,
  // PFQ: the FIFO takes a write while it holds fewer than PFQ words (0: PFN). With r3d_mem's G2, 28: the
  // words held between the host and the SDRAM stay at most what they were
  parameter int PFQ = 0
) (
  input  logic          clk,
  input  logic          rst,

  // host
  input  logic          h_go,
  output logic          h_rdy,
  input  logic          h_we,
  input  logic [31:0]   h_addr,
  input  logic [4:0]    h_dec,          // HDP: hdec(h_addr[31:24])
  input  logic [31:0]   h_wdata,
  output logic          h_rv,
  output logic [31:0]   h_rdata,

  // tile generator registers (m3_bus's tg_reg_*, little-endian values)
  input  logic          tg_reg_we,
  input  logic [5:0]    tg_reg_addr,
  input  logic [31:0]   tg_reg_wdata,

  // video: a pulse at each line start, and the line (384 starts the blanking)
  input  logic          ln_start,
  input  logic [9:0]    ln,

  // JTAG mode words (m3_jtag)
  input  logic          mw_we,
  input  logic [3:0]    mw_dev,
  input  logic [31:0]   mw_val,

  // r3d_mem
  output logic          m_valid,
  input  logic          m_ready,
  output logic [1:0]    m_reg,
  output logic [19:0]   m_addr,
  output logic [1:0]    m_regh,         // (hdh) m_reg from the head decode's copies, read by r3d_mem's hit compare only
  output logic [1:0]    m_a18h,         // (hdh) m_addr[19:18] from the same copies
  output logic [31:0]   m_data,
  output logic          m_swap,
  input  logic          m_can_swap,
  output logic          m_rbusy,

  // r3d_texup
  output logic          t_valid,
  input  logic          t_ready,
  output logic          t_vrom,
  output logic [31:0]   t_data,
  output logic          t_flush,
  input  logic          t_pend,
  output logic          t_mark,
  input  logic          t_mpend,
  output logic          t_go,
  input  logic          t_busy,

  // geometry: started at the draw; g_busy until its last record is taken
  output logic          g_start,
  input  logic          g_busy,

  // rasteriser
  input  logic          f_ready,
  output logic          f_begin,
  output logic          f_end,
  output logic [1:0]    f_buf,          // the layer buffer, with f_end
  input  logic          r_done,         // a frame's layer is complete (in f_end order)
  input  logic          r_busy,         // the rasteriser is replaying (TOT's rend_done)

  // compositor
  output logic [1:0]    show_buf,
  output logic          show_3d,

  output logic          pingpong,
  output logic          flip,
  output logic [15:0]   n_draw,         // frames drawn (begun)
  output logic [15:0]   n_drop,         // frames submitted but dropped
  output logic          o_swait         // (r3d75, the frame-busy build's row 6) a draw waits for the swap: the host is held
);

  // ===========================================================================
  // the held access
  // ===========================================================================
  logic        b_v;
  logic [7:0]  b_hi;                    // address bits 31:24
  logic [21:2] b_a;
  logic [31:0] b_d;
  logic        sw_wait;                   // a draw waits for the writes before the flip
`ifdef M3_DMAFAST
  // (study R144; on in Model3.qsf and the system bench) the held access as a FIFO of PFN posted writes: a write is
  // taken whenever there is room, so the bus and the DMA move on while the windows drain; a read does not wait for
  // them (below), the swap waits for them all, as with the one held access
`ifdef M3_R3B
  // (with r3d_mem's 8E bursts the windows drain near the bus's rate: 32 posted writes, in MLAB; without them the
  // windows drain at about a third of it and 8,192 are a bench model, not buildable)
  localparam int PFN = 32;
`else
  localparam int PFN = 8192;
`endif
  localparam int PFW = $clog2(PFN);
  localparam int PFL = (PFQ > 0 && PFQ < PFN) ? PFQ : PFN;   // (pfq)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && pf_n > (PFW+1)'(PFL)) $fatal(1, "r3d_cmd: pfq, the FIFO past its limit");
`endif
  // {address bits 31:24, 21:2, data}: one 60-bit word, three MLABs (three arrays took four: 8 bits used one)
  (* ramstyle = "MLAB, no_rw_check" *) logic [59:0] pf [0:PFN-1];
  logic [PFW-1:0] pf_w, pf_r;
  logic [PFW:0]   pf_n, pf_max /* verilator public_flat_rd */;
  wire         pf_pop;
  // (cfq) three of the count's tests as registers, loaded with pf_n: qv = (pf_n != 0), q1 = (pf_n == 1), qfull =
  // (pf_n >= PFN), each 0 at power-up and in reset as pf_n's tests are (pf_n powers up 0). The head's load ran pf_n's compares (== pop, >= 2, < PFN through h_rdy and push) into its 59-load
  // select (pf_n -> hd_tex 5 levels, pdl_s3 -0.701; sw_wait -> hd_mem, crq_s2 -0.360). Each flag's next value is the
  // four (push, pop) cases of compares on pf_n, picked last by push and pop; b_v, h_rdy, push and the head's selects
  // read the flags. pf_n stays for pf_r1's companions, pf_max and the checks.
  logic        qv, q1, qfull;
  assign b_v = qv;
  // r3d140: the head as registers of its own ({b_hi, b_a, b_d} = pf[pf_r] whenever the FIFO holds a word, and its
  // target's decode beside it), loaded from the entry after it on a pop or from the word going in when it is the only
  // one; the MLAB is read at pf_r + 1 only. Its read was the head straight into r3d_mem's and r3d_texup's inputs
  // (r3d_cmd pf -> r3d_mem's MLABs, states and DDR3 words: 249 endpoints, -2.16 ns in the 130 MHz full fits)
  logic [PFW-1:0] pf_r1;                   // pf_r + 1
  // (the MLAB's one read as a wire: the same read written twice in the head's load stopped Quartus 17's synthesis
  // with an internal error, VRFX operators.cpp 2349, splitting it as a dual-read RAM)
  wire  [59:0]    pf_q1 = pf[pf_r1];
  logic [59:0]    pf_hw;                   // the word going in
  logic           hd_mem, hd_tex, hd_cmd, hd_8e, hd_8c;
  // (hdh) hd_8e / hd_8c's copies for r3d_mem's hit compare (g_hit, g_same's load), loaded with them from the same D
  (* dont_merge *) logic hd_8e_h, hd_8c_h;
  logic [4:0]     hd_d;                    // the head decode's next value
  function automatic logic [4:0] hdec(input logic [7:0] hi);   // {mem, tex, cmd, 8E, 8C}
    hdec = {hi == 8'h8C || hi == 8'h8E || hi == 8'h98, hi == 8'h90 || hi == 8'h94, hi == 8'h88, hi == 8'h8E, hi == 8'h8C};
  endfunction
`ifdef M3_DMAFAST_RW
  assign h_rdy = !sw_wait && (h_we ? pf_n < (PFW+1)'(PFN) : pf_n == '0);
`else
  // (a read is the status word or FFFFFFFF, which no posted write changes: it does not wait for the drain; with
  // the wait, the DMA device's register read held the bus for the whole drain, and the CPU's fills behind it)
  // (h_rdy does not look at h_we: m3_bus forms its strobe from h_rdy, so that was a loop)
  assign h_rdy = !sw_wait && !qfull;    // (cfq) !qfull is pf_n < PFN
`endif
`else
  assign h_rdy = !b_v && !sw_wait;
`endif

`ifdef M3_DMAFAST
  wire  b_mem = hd_mem, b_tex = hd_tex, b_cmd = hd_cmd;
  // 0x90 against 0x94, the two addresses hd_tex stands for, is bit 26: the texture port's VROM flag takes two
  // registers, not the byte's compare (b_hi -> the compare -> r3d_texup's enables, 110 failing endpoints at 140 MHz)
  wire  b_90  = hd_tex && !b_hi[2];
  assign m_reg   = hd_8c ? 2'd0 : hd_8e ? 2'd1 : 2'd2;
  assign m_addr  = hd_8e ? {2'd0, b_a[19:2]} : b_a[21:2];
  assign m_regh  = hd_8c_h ? 2'd0 : hd_8e_h ? 2'd1 : 2'd2;   // (hdh)
  assign m_a18h  = hd_8e_h ? 2'd0 : b_a[21:20];
`ifdef VERILATOR
  logic hdh_v = 1'b0;
  always_ff @(posedge clk) begin
    hdh_v <= 1'b1;
    if (hdh_v && {hd_8e_h, hd_8c_h} != {hd_8e, hd_8c})
      $fatal(1, "r3d_cmd: hdh, the head decode's copies %0d %0d / %0d %0d", hd_8e_h, hd_8c_h, hd_8e, hd_8c);
  end
  always_ff @(posedge clk) if (!rst && HDP && h_go && h_dec != hdec(h_addr[31:24])) $fatal(1, "r3d_cmd: h_dec");
  always_ff @(posedge clk) if (!rst && b_v && ({b_hi, b_a, b_d} != pf[pf_r] || {hd_mem, hd_tex, hd_cmd, hd_8e, hd_8c} != hdec(b_hi) ||
                                               pf_r1 != pf_r + 1'b1))
    $fatal(1, "r3d_cmd: the FIFO's head registered");
  always_ff @(posedge clk) if (!rst && (qv != (pf_n != '0) || q1 != (pf_n == (PFW+1)'(1)) || qfull != (pf_n >= (PFW+1)'(PFL)) ||
                                        pf_push != (h_go && h_we && !sw_wait && pf_n < (PFW+1)'(PFL)) ||
                                        pf_sel_in != (pf_push && pf_n == (PFW+1)'(pf_pop))))
    $fatal(1, "r3d_cmd: the count's flags registered (cfq)");
`endif
`else
  wire  b_mem = (b_hi == 8'h8C) || (b_hi == 8'h8E) || (b_hi == 8'h98);
  wire  b_tex = (b_hi == 8'h90) || (b_hi == 8'h94);
  wire  b_cmd = (b_hi == 8'h88);
  wire  b_90  = (b_hi == 8'h90);
  assign m_reg   = (b_hi == 8'h8C) ? 2'd0 : (b_hi == 8'h8E) ? 2'd1 : 2'd2;
  assign m_addr  = (b_hi == 8'h8E) ? {2'd0, b_a[19:2]} : b_a[21:2];
  assign m_regh  = m_reg;           // (hdh)
  assign m_a18h  = m_addr[19:18];
`endif
  assign m_valid = b_v && b_mem;
  assign m_data  = b_d;
  assign t_valid = b_v && b_tex;
  assign t_vrom  = b_90;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && b_v && b_90 != (b_hi == 8'h90)) $fatal(1, "r3d_cmd: the VROM flag from the registered decode");
`endif
  assign t_data  = b_d;
  assign t_flush = b_v && b_cmd && t_ready;

  // ===========================================================================
  // the flip, the draw signals, the mode word
  // ===========================================================================
  logic [8:0]  fl_line;
  logic        fl_on;
  logic        cmd_seen, tg_seen;
  logic        merc_bc;                   // Mercury mode word bit 2
  always_ff @(posedge clk) begin
    if (rst) begin fl_line <= 9'd0; fl_on <= 1'b1; merc_bc <= 1'b0; end
    else begin
      if (tg_reg_we && tg_reg_addr == 6'h02) begin fl_line <= tg_reg_wdata[8:0]; fl_on <= (tg_reg_wdata[31:9] == 23'd0); end
      if (mw_we && mw_dev == 4'd1) merc_bc <= mw_val[2];
    end
  end
  assign flip = ln_start && ln == {1'b0, fl_line} && fl_on && ln < 10'd384;
  wire   vbl  = ln_start && ln == 10'd384;

  // ===========================================================================
  // the sequence
  // ===========================================================================
  logic        g_run;                     // the geometry of the frame begun is running
  logic        g_seen;                    // ... and has raised g_busy
  logic        x_need, x_run;             // this frame's upload: wanted, running
  logic        e_wait;                    // a begun frame waits for its f_end
  logic        blk;                       // this frame's block culling
  logic [1:0]  inf_n;                     // frames ended, not yet done
  logic [1:0]  inf_q [2];                 // their buffers, oldest first
  logic [1:0]  pend_i;
  logic        pend_v, show_v;
  logic [3:0]  hide;                      // block culling, by buffer
  logic [22:0] tot, tot_l;                // 33.33 MHz ticks of the frame drawing, and the last
  logic [1:0]  t3;

  // status word 0 as the Real3D holds it: {spare 4, gp_done, dp_done,
  // ping_pong, update_done, rend_done, tot_clks 23}
  wire  [31:0] st0 = TOT ? {4'hF, !g_run, 1'b1, pingpong, 1'b1, !r_busy, tot_l}
                         : {6'h3F, pingpong, 25'h1FF_FFFF};
  function automatic logic [31:0] bswap(input logic [31:0] v);
    bswap = {v[7:0], v[15:8], v[23:16], v[31:24]};
  endfunction

  wire  [3:0]  used = (show_v ? (4'd1 << show_buf) : 4'd0) | (pend_v ? (4'd1 << pend_i) : 4'd0) |
                      ((inf_n != 2'd0) ? (4'd1 << inf_q[0]) : 4'd0) | ((inf_n == 2'd2) ? (4'd1 << inf_q[1]) : 4'd0);
  wire  [1:0]  free_i = !used[0] ? 2'd0 : !used[1] ? 2'd1 : !used[2] ? 2'd2 : 2'd3;
  wire         can_start = !g_run && !e_wait && f_ready;
`ifdef M3_R3LATE
  localparam bit LATE = 1'b1;
`else
  localparam bit LATE = 1'b0;
`endif
  logic        sw_late;                   // LATE: the draw waiting began late (it also waits for can_start)
  wire         end_now = e_wait && g_seen && !g_busy && !x_need && !x_run && !(&used);

`ifdef M3_DMAFAST
  // the FIFO: a write pushed as the host's strobe is taken; the head popped as its target takes it
  // (cfq) push and the head's take of the word going in as fixed cells: push = h_go && h_we && !sw_wait && !qfull
  // (h_go && h_rdy && h_we), and sel_in = push && (pop ? q1 : !qv) (pf_n == pop: pop implies pf_n >= 1)
  wire pf_push, pf_sel_in;
  r3d_cmd_lut6 #(.M(64'h0008_0008_0008_0008)) u_push (.i({h_go, h_go, qfull, sw_wait, h_we, h_go}), .o(pf_push));
  // (ppg) the pop one cell a head group, read only by that group's select and enable: pf_pop's function on its six
  // inputs (rq7l s6: pf_pop -> 1.82 ns on 22 loads -> the head's select, -0.740)
  wire [3:0] pf_popg;
  genvar ppg_k;
  generate for (ppg_k = 0; ppg_k < 4; ppg_k = ppg_k + 1) begin : g_ppg
`ifdef PPG_FAULT
    localparam logic [63:0] PM = (ppg_k == 3) ? 64'hA8AA_2022_888A_0002 : 64'hAAAA_2222_888A_0002;   // (ppg) PPG_FAULT
`else
    localparam logic [63:0] PM = 64'hAAAA_2222_888A_0002;   // b_v && (b_mem ? m_ready : (b_tex || b_cmd) ? t_ready : 1)
`endif
    r3d_cmd_lut6 #(.M(PM)) u_ppg (.i({t_ready, m_ready, b_cmd, b_tex, b_mem, b_v}), .o(pf_popg[ppg_k]));
  end endgenerate
  r3d_cmd_lut6 #(.M(64'h8A02_8A02_8A02_8A02)) u_selin (.i({pf_push, pf_push, q1, qv, pf_popg[0], pf_push}), .o(pf_sel_in));
  // (hsl) the head's select one cell a group: u_selin for group 0, a copy for each of groups 1-3 (same inputs and
  // mask), so no group's select shares a net with another's (g2k s5: u_selin -> 62 sloads, 2.41 ns, -0.528)
  wire [3:1] pf_sli;
  genvar hsl_k;
  generate for (hsl_k = 1; hsl_k < 4; hsl_k = hsl_k + 1) begin : g_hsl
`ifdef HSL_FAULT
    localparam logic [63:0] SM = (hsl_k == 3) ? 64'h0A02_8A02_8A02_8A02 : 64'h8A02_8A02_8A02_8A02;   // (hsl) HSL_FAULT
`else
    localparam logic [63:0] SM = 64'h8A02_8A02_8A02_8A02;   // (hsl) u_selin's mask
`endif
    r3d_cmd_lut6 #(.M(SM)) u_hsl (.i({pf_push, pf_push, q1, qv, pf_popg[hsl_k], pf_push}), .o(pf_sli[hsl_k]));   // (ppg)
  end endgenerate
  // (hen) the head's enable, pf_sel_in || (pf_pop && !q1), from push / pop / q1 / qv directly, one cell a group
  wire [3:0] pf_hen;
  genvar hen_k;
  generate for (hen_k = 0; hen_k < 4; hen_k = hen_k + 1) begin : g_hen
`ifdef HEN2_FAULT
    localparam logic [63:0] HM = (hen_k == 3) ? 64'hA0F0A0F0AAFAAAFA : 64'h0000A0F00000AAFA;   // (hen2) HEN2_FAULT
`else
    localparam logic [63:0] HM = 64'h0000A0F00000AAFA;   // (hen2) en = !rst && (sel_in || pop && !q1)
`endif
    r3d_cmd_lut6 #(.M(HM)) u_hen (.i({qv, rst, q1, pf_popg[hen_k], pf_push, pf_push}), .o(pf_hen[hen_k]));   // (ppg)
  end endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (pf_hen != {4{!rst && (pf_sel_in || (pf_pop && !q1))}}) $fatal(1, "r3d_cmd: hen2, the head's enable");   // (lpk) also u_hen's folded mask
  always_ff @(posedge clk) if (pf_sli != {3{pf_sel_in}}) $fatal(1, "r3d_cmd: hsl, a copy of the head's select");
  always_ff @(posedge clk) if (pf_popg != {4{pf_pop}}) $fatal(1, "r3d_cmd: ppg, a group's copy of the pop");
`endif
`ifdef M3_DMAFAST_FAULT
  // (a planted fault: one word in 8,192 through the FIFO has its low bit flipped; the comparison must catch it)
  assign pf_hw = {h_addr[31:24], h_addr[21:2], h_wdata ^ {31'd0, pf_w == PFW'(PFN - 1)}};
`else
  assign pf_hw = {h_addr[31:24], h_addr[21:2], h_wdata};
`endif
  assign pf_pop = b_v && (b_mem ? m_ready : (b_tex || b_cmd) ? t_ready : 1'b1);
  always_ff @(posedge clk)
    if (rst) begin pf_w <= '0; pf_r <= '0; pf_r1 <= PFW'(1); pf_n <= '0; pf_max <= '0; qv <= 1'b0; q1 <= 1'b0; qfull <= 1'b0; end
    else begin
      if (pf_push) begin pf[pf_w] <= pf_hw; pf_w <= pf_w + 1'b1; end
      // the head: loaded in the always_ff below (hen2)
      if (pf_pop) begin pf_r <= pf_r + 1'b1; pf_r1 <= pf_r1 + 1'b1; end
      pf_n <= pf_n + (PFW+1)'(pf_push) - (PFW+1)'(pf_pop);
      if (pf_n > pf_max) pf_max <= pf_n;
      // (cfq) the flags of pf_n's next value, with push and pop chosen last
      case ({pf_push, pf_pop})
        2'b10:   begin qv <= 1'b1;                      q1 <= pf_n == '0;               qfull <= pf_n >= (PFW+1)'(PFL - 1); end
        2'b01:   begin qv <= pf_n != (PFW+1)'(1);       q1 <= pf_n == (PFW+1)'(2);      qfull <= 1'b0; end   // (pfq: pf_n <= PFL, so not full after a pop)
        default: begin qv <= pf_n != '0;                q1 <= pf_n == (PFW+1)'(1);      qfull <= pf_n >= (PFW+1)'(PFL); end
      endcase
    end
  // (hen2) the head: the word going in on pf_sel_in (cfq: pf_push && pf_n == pf_pop), else pf_q1 (pf_pop &&
  // pf_n >= 2), each group on its own copy of the enable, which carries !rst (no reset branch here: the head has no reset
  // value, and the cells are 0 in reset, so it loads on the same clocks as when these sat in the else of the reset above)
  assign hd_d = pf_sli[3] ? (HDP ? h_dec : hdec(pf_hw[59:52])) : hdec(pf_q1[59:52]);
  always_ff @(posedge clk) begin
    if (pf_hen[0]) b_d[15:0]  <= pf_sel_in ? pf_hw[15:0]  : pf_q1[15:0];
    if (pf_hen[1]) b_d[31:16] <= pf_sli[1] ? pf_hw[31:16] : pf_q1[31:16];   // (hsl) groups 1-3 on their own select
    if (pf_hen[2]) b_a        <= pf_sli[2] ? pf_hw[51:32] : pf_q1[51:32];
    if (pf_hen[3]) begin
      b_hi <= pf_sli[3] ? pf_hw[59:52] : pf_q1[59:52];
      {hd_mem, hd_tex, hd_cmd, hd_8e, hd_8c} <= hd_d;
      {hd_8e_h, hd_8c_h} <= hd_d[1:0];            // (hdh) the copies, the same D
    end
  end
`endif
  always_ff @(posedge clk) begin
    h_rv <= 1'b0; m_swap <= 1'b0; g_start <= 1'b0; f_begin <= 1'b0; f_end <= 1'b0; t_go <= 1'b0; t_mark <= 1'b0;
    if (rst) begin
`ifndef M3_DMAFAST
      b_v <= 1'b0;
`endif
      pingpong <= 1'b0; cmd_seen <= 1'b0; tg_seen <= 1'b0;
      g_run <= 1'b0; g_seen <= 1'b0; m_rbusy <= 1'b0; sw_wait <= 1'b0; sw_late <= 1'b0; x_need <= 1'b0; x_run <= 1'b0;
      e_wait <= 1'b0;
      inf_n <= '0; pend_v <= 1'b0; show_v <= 1'b0; show_buf <= 2'd0; hide <= '0;
      n_draw <= '0; n_drop <= '0; tot <= '0; tot_l <= 23'h7F_FFFF; t3 <= '0;
    end else begin
      // ---- the host
      if (h_go && h_rdy) begin
        if (h_we) begin
`ifndef M3_DMAFAST
          b_v <= 1'b1; b_hi <= h_addr[31:24]; b_a <= h_addr[21:2]; b_d <= h_wdata;
`endif
        end else begin
          h_rv <= 1'b1;
          if (h_addr[5:2] == 4'd0) h_rdata <= bswap(st0);
          else if (h_addr[5:2] >= 4'd5 && h_addr[5:2] <= 4'd8) h_rdata <= 32'd0;
          else h_rdata <= 32'hFFFF_FFFF;
        end
      end
`ifdef M3_DMAFAST
      if (b_v && b_cmd && t_ready) cmd_seen <= 1'b1;
`else
      if (b_v) begin
        if (b_mem) begin if (m_ready) b_v <= 1'b0; end
        else if (b_tex) begin if (t_ready) b_v <= 1'b0; end
        else if (b_cmd) begin if (t_ready) begin b_v <= 1'b0; cmd_seen <= 1'b1; end end
        else b_v <= 1'b0;
      end
`endif
      if (tg_reg_we && tg_reg_addr == 6'h03) tg_seen <= 1'b1;

      // ---- the flip: a draw begins, or the frame is dropped
      if (flip) begin
        pingpong <= !pingpong;
        cmd_seen <= 1'b0; tg_seen <= 1'b0;
        if (cmd_seen && tg_seen) begin
          if (can_start) sw_wait <= 1'b1;
          else if (LATE) begin sw_wait <= 1'b1; sw_late <= 1'b1; end
          else n_drop <= n_drop + 16'd1;
        end
      end
      // the swap: once the write held at the flip has gone in and r3d_mem's
      // banks are in step (the host waits meanwhile, so nothing after the flip
      // reaches the frame); LATE's draw also waits until the Real3D can take it
      if (sw_wait && !b_v && m_can_swap && (!sw_late || can_start)) begin
        sw_wait <= 1'b0; sw_late <= 1'b0;
        m_swap <= 1'b1; m_rbusy <= 1'b1;
        g_start <= 1'b1; g_run <= 1'b1; g_seen <= 1'b0;
        f_begin <= 1'b1; e_wait <= 1'b1;
        x_need <= 1'b1; t_mark <= 1'b1; blk <= merc_bc;
        n_draw <= n_draw + 16'd1;
        tot <= '0;
      end

      // ---- the geometry: busy rises, then falls with its last record taken
      if (g_run) begin
        if (g_busy) g_seen <= 1'b1;
        else if (g_seen) begin g_run <= 1'b0; m_rbusy <= 1'b0; end
      end

      // ---- uploads. A frame's: what was flushed by its flip (the mark), once
      // nothing before it is left to draw (it would read the old sheets).
      // Between frames, whatever has been flushed, so the ring never fills.
      // An upload always ends at the mark, so one between frames marks first.
      if (!x_run && !t_busy && inf_n == 2'd0 && !t_mark) begin
        if (x_need) begin
          x_need <= 1'b0;
          if (t_mpend) begin t_go <= 1'b1; x_run <= 1'b1; end
        end else if (!e_wait && !sw_wait && t_pend) begin
          t_mark <= 1'b1; x_need <= 1'b1;
        end
      end
      if (x_run && !t_go && !t_busy) x_run <= 1'b0;

      // ---- the frame's end: geometry and upload done, a buffer free
      if (end_now) begin
        f_end <= 1'b1; f_buf <= free_i; e_wait <= 1'b0;
        for (int i = 0; i < 4; i++) if (free_i == 2'(i)) hide[i] <= blk;
      end
      // the queue of frames ended: push at inf_n, pop the head when one is done
      // (at most one is in flight when another ends: the store has two banks)
      if (r_done) begin
        pend_i <= inf_q[0]; pend_v <= 1'b1;
        inf_q[0] <= (end_now && inf_n == 2'd1) ? free_i : inf_q[1];
      end else if (end_now) begin
        if (inf_n == 2'd0) inf_q[0] <= free_i;
        else inf_q[1] <= free_i;
      end
      inf_n <= inf_n + {1'b0, end_now} - {1'b0, r_done};
      if (vbl && pend_v && !(r_done)) begin show_buf <= pend_i; show_v <= 1'b1; pend_v <= 1'b0; end

      // ---- TOT: the frame's drawing in 33.33 MHz ticks (every third clock)
      t3 <= (t3 == 2'd2) ? 2'd0 : t3 + 2'd1;
      if (t3 == 2'd2 && tot != 23'h7F_FFFF) tot <= tot + 23'd1;
      if (r_done) tot_l <= tot;
    end
  end
  assign show_3d = show_v && !hide[show_buf];
  assign o_swait = sw_wait;

endmodule

// (cfq) one six-input LUT as a cell of its own (m3_sdr_cal_lut6's pattern): under Quartus a Cyclone V lcell_comb
// with the mask and dont_touch; in simulation the mask read at the inputs. Every input a signal.
module r3d_cmd_lut6 #(parameter logic [63:0] M = 64'd0) (input logic [5:0] i, output logic o);
`ifdef ALTERA_RESERVED_QIS
  // (lpk) only the pins M depends on are driven, compacted onto dataa..; the others are left undriven, so the
  // fitter sees a smaller atom that can share its ALM (a constant-tied pin kept every small fixed cell a 6-input LUT)
  function automatic logic [5:0] lpk_dep();
    logic [5:0] d;
    d = 6'd0;
    for (int k = 0; k < 6; k++)
      for (int n = 0; n < 64; n++)
        if ((((n >> k) & 1) == 0) && (M[n] != M[n | (1 << k)])) d[k] = 1'b1;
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
      cm[n] = M[x];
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
  assign o = M[i];
`endif
endmodule
