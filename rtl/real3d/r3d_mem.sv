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
// Real3D memory windows (study D-6, D-37 stage B): the CPU's and the 53C810's
// writes to culling RAM (8C, 8E) and polygon RAM (98), into the memories the
// geometry reads.
//
//   8C  low culling RAM, one copy in SDRAM (word form: the Real3D's 32-bit
//       value, little-endian, at byte SDR_8C + 4a)
//   8E  high culling RAM, two copies in SDRAM (SDR_8E0, SDR_8E1)
//   98  polygon RAM, two copies in DDR3 (64-bit words DDR_P0, DDR_P1; word a
//       in lane a[0] of beat a / 2)
//
// Why two copies (sim/system/notes.md, Stage B). The geometry of frame N must
// read the memories as they were at frame N's ping-pong flip (Supermodel: the
// writes after the flip wait in its update buffers until the next vertical
// blank, and it draws at the end of the frame). VF3 rewrites the same 19,348
// polygon RAM words in every vertical blank and its 8E words before every
// flip, while the geometry needs up to 77% of a frame (R79), so one copy
// cannot be read for that long. A true ping-pong (writes to one copy, swapped
// at the flip) is wrong: polygon RAM's models are written once.
//
// So both copies are written. Bank R is the geometry's; W is the other. A
// write always goes to W at once; it goes to R at once too unless R is busy
// (r_busy: the geometry is reading it) or earlier writes to R are still
// deferred. A deferred write leaves only its address: it extends the open run
// (consecutive words of one window) or starts a new one, and closed runs wait
// in a FIFO. Once R is free, each run is copied from W to R; a copy reads W,
// which always holds the newest data, so the order of the copies does not
// matter, and a write that lands during a copy defers again. Anything outside
// the pending runs is equal in W and R, so a copy may round out to whole
// beats. VF3 makes at most 37 polygon RAM runs and 6 8E runs a frame (trace,
// frames 1-1500). swap exchanges the banks, only when nothing is deferred,
// so the new W equals the new R.
//
// Writes go first; copies run between them, a burst at a time. With the run
// FIFO full a waiting write cannot be taken, so the copies go first then.
//
// Ports: SDRAM m2_sdram's p_ contract (16-bit writes; 64-bit reads, p_long
// 0); DDR3 m2_ddr3's contract with byte enables (be live with din).

`timescale 1ns/1ps

module r3d_mem #(
  parameter int          AW      = 26,
  parameter logic [26:0] SDR_8C  = 27'h6D0_0000,
  parameter logic [26:0] SDR_8E0 = 27'h710_0000,
  parameter logic [26:0] SDR_8E1 = 27'h720_0000,
  parameter bit          E1X     = 1'b0,           // the second 8E copy bank-staggered (e8, below)
  parameter bit          G2      = 1'b0,           // the taking group takes words while the written group's bursts run
  parameter bit          PW2     = 1'b0,           // the group's W and R bursts as one m2_sdram pair write (needs E1X)
  parameter bit          NGAP    = 1'b0,           // the next SDRAM request in the clock after the acknowledge (gap unused)
  parameter logic [24:0] DDR_P0  = 25'h10_0000,
  parameter logic [24:0] DDR_P1  = 25'h18_0000,
  parameter int          LD      = 8,              // log2 closed runs held (M10K)
  parameter int          CB      = 4               // log2 beats a polygon RAM copy burst
) (
  input  logic          clk,
  input  logic          rst,

  // writes: w_reg 0 8C, 1 8E, 2 98; w_addr the word in the window
  input  logic          w_valid,
  output logic          w_ready,
  input  logic [1:0]    w_reg,
  input  logic [19:0]   w_addr,
  input  logic [1:0]    w_regh,          // (hdh) w_reg's copy (r3d_cmd's head decode copies), read by the hit compare only
  input  logic [1:0]    w_a18h,          // (hdh) w_addr[19:18]'s copy, the same
  input  logic [31:0]   w_data,

  input  logic          swap,
  input  logic          r_busy,
  output logic          bank,            // R
  output logic          can_swap,

  // SDRAM
  output logic          s_req,
  output logic          s_we,
  output logic [AW:1]   s_addr,
  output logic [15:0]   s_din,
  output logic [1:0]    s_be,
  input  logic          s_ack,
  input  logic [63:0]   s_dout,
`ifdef M3_R3B
  // (study R144; on in Model3.qsf and the system bench) the SDRAM port is a write-burst port (m2_sdram WB): every
  // write is two columns, or eight with s_long; column k's word and lanes are s_wbd / s_wbb while the controller
  // asks for k (s_wbc)
  output logic          s_long,
  input  logic          s_lo,            // (r3d75) a long read's first four columns are on s_dout
  input  logic [3:0]    s_wbc,
  output logic [15:0]   s_wbd,
  output logic [1:0]    s_wbb,
  output logic          s_pw2,           // PW2: the burst is a pair write; its second target is s_addr XOR PW2_X
`endif

  // DDR3
  output logic          d_req,
  output logic          d_we,
  output logic [24:0]   d_addr,
  output logic [7:0]    d_blen,
  output logic [63:0]   d_din,
  output logic [7:0]    d_be,
  input  logic          d_wacc,
  input  logic          d_rvalid,
  input  logic          d_ack,
  input  logic [63:0]   d_dout,

  output logic [15:0]   n_runs,          // runs deferred, all time
  output logic [15:0]   n_copy           // copy transfers, all time
);

  localparam int RL = 19;                // run length bits

  // ===========================================================================
  // the sequence
  // ===========================================================================
  typedef enum logic [3:0] {
    S_IDLE, S_SW, S_DW, S_RUN, S_POP, S_CP, S_SR, S_SW2, S_DR, S_DST, S_GW, S_GR, S_GRUN, S_PW, S_PR
  } st_t;
  st_t          st;
  logic [1:0]   cw;                       // the write's window
  logic [20:0]  ca;                       // its word
  logic [20:0]  pa;                       // the copy's position
  logic         cp_v;                     // a copy started and not finished (it pauses for a waiting write)
`ifndef M3_R3B
  logic [31:0]  cd;                       // its data (with M3_R3B: g_d's word 0, below)
`endif
  logic         to_r;                     // the second pass: bank R
  logic         dfr;                      // the write defers its R copy
`ifndef M3_R3B
  logic         sh;                       // SDRAM half (0 low, 1 high)
`endif
  logic [1:0]   sk;                       // copy: the half of the pair's four
`ifdef M3_R3B
  // r3d75 (D-75): an 8E copy moves an aligned four-word group, one eight-column read (its first four columns on
  // s_lo, kept here; the last four on s_ack, which m2_sdram holds) and one eight-column write, where it took a
  // two-word pair, one read and two two-column writes. Outside the pending runs W and R are equal, so the
  // group's other words copy as they are (the pair already rounded so).
  logic [63:0]  cq;
`endif
  // copy: the SDRAM pair read is s_dout itself, which m2_sdram holds until this port's next read (S_SW2 only writes)
  logic         cwin;                     // copy: 0 8E, 1 98
  logic [20:0]  cend;                     // copy: last word
  logic [CB:0]  cn, ci;                   // copy: beats this burst, beats moved
  logic         gap;                      // the SDRAM request edge

  // ===========================================================================
  // the run FIFO {window (0 8E, 1 98), start, length}, and the open run
  // ===========================================================================
  (* ramstyle = "M10K, no_rw_check" *) logic [RL+20:0] rf [1 << LD];
  logic [LD:0]    rf_wp, rf_rp;
  logic [RL+20:0] rf_q;
  wire            rf_empty = (rf_wp == rf_rp);
  logic [LD:0]    rf_n;                    // (rmp) rf_wp - rf_rp, stepped with the pointers
  logic           rf_ne;                   // (rmp) !rf_empty as a register
  // (rfn) from the count register rf_n (rf_wp - rf_rp every clock: rmp), not the pointers' subtract
  wire            rf_full  = rf_n == (LD+1)'(1 << LD);
  logic           o_v, o_win;
  logic [19:0]    o_st;
  logic [RL-1:0]  o_n;
`ifndef M3_R3B
  wire            o_ext  = o_v && o_win == cw[1] && ca[19:0] == o_st + 20'(o_n) && o_n != {RL{1'b1}};
`endif
`ifdef M3_R3B
  wire            rf_push;                // (below, with the group)
`else
  wire            rf_push = (st == S_RUN) && !o_ext && o_v;
`endif
  always_ff @(posedge clk) begin
    if (rf_push) rf[rf_wp[LD-1:0]] <= {o_win, o_st, o_n};
    rf_q <= rf[rf_rp[LD-1:0]];
  end

  // the copy buffer: a polygon RAM burst
  (* ramstyle = "M10K, no_rw_check" *) logic [63:0] cbuf [1 << CB];
  logic [63:0]  cb_q;
  wire  [CB-1:0] cb_ra = CB'(ci) + CB'(d_wacc);
  always_ff @(posedge clk) begin
    if (st == S_DR && d_rvalid) cbuf[CB'(ci)] <= d_dout;
    cb_q <= cbuf[cb_ra];
  end

`ifdef M3_R3B
  // ---- 8E gathered: up to four words of one aligned group (eight columns, inside a row), written to W as one
  // eight-column burst, then to R the same way, or deferred as a four-word run. A group is written as soon as it
  // is full, or when the next write is not one of its free words, or when no write is waiting (so nothing ever
  // waits in it behind a copy, a swap or the bus), always from S_IDLE, so every order the single words kept holds:
  // W before R, W before any copy reads it, both before a swap.
  logic [17:0]  g_grp;                    // the group: word address bits 19:2
  logic [3:0]   g_m;                      // its words present
  // (g2) the taking group: words go into a_e / a_o, its fields are c_*; at the flush they move to g_* (and
  // g_e / g_o), the written group, which the bursts read. gs: the written group's bursts run (S_GW .. S_GRUN, S_PW, S_PR)
  logic         c_v, c_win, c_same, gs;
  logic [17:0]  c_grp;
  logic [3:0]   c_m;
  logic [2:0]   c_age;
  (* ramstyle = "logic" *) logic [31:0] a_e [2];
  (* ramstyle = "logic" *) logic [31:0] a_o [2];
  // the group's words, in an MLAB with one read: the column the controller asks for (s_wbc) during the burst, and
  // word 0 while the request is formed (column 0 is s_din, latched with the request). A single 8C or 98 write
  // keeps its word in word 0 too (no group is open then, nor is one opened before the write is done).
  // r3d75 (D-75): polygon RAM's words are gathered the same way: an aligned four-word group (two DDR3 beats) is one
  // two-beat burst to W, then to R or deferred as a four-word run, where each word was two one-beat writes. g_win:
  // the group's window (0 8E, 1 polygon RAM). The words are kept by parity (g_e even, g_o odd, two MLABs) so a
  // beat's two words read together; word w is g_e / g_o [w[1]] by w[0].
  logic         g_win;
  // (area-r3d: in registers, not MLABs: each of the two reads, g_q and d_din, took its own copy, four memories of two
  // words in eight MLABs, 80 ALMs, for 128 bits; the words are the same, written on the same edges)
  (* ramstyle = "logic" *) logic [31:0] g_e [2];
  (* ramstyle = "logic" *) logic [31:0] g_o [2];
  logic [1:0]   g_ra;
  wire  [31:0]  g_q = g_ra[0] ? g_o[g_ra[1]] : g_e[g_ra[1]];
  logic         pb;                       // the polygon RAM group's beat being written
  // (hdh) the compare reads w_regh / w_a18h, equal to w_reg / w_addr[19:18] every clock
  // (g2) the taking group's
  wire          g_hit   = w_valid && w_regh == {c_win, !c_win} && c_v && c_grp == {w_a18h, w_addr[17:2]} && !c_m[w_addr[1:0]];
`ifdef VERILATOR
  logic hdh_v = 1'b0;
  always_ff @(posedge clk) begin
    hdh_v <= 1'b1;
    if (hdh_v && (w_regh != w_reg || w_a18h != w_addr[19:18])) $fatal(1, "r3d_mem: hdh, the hit compare's copies");
  end
`endif
  // (the next word of a line comes a few clocks behind the last: a group waits up to G_AGE clocks for it)
  localparam logic [2:0] G_AGE = 3'd6;
  // (the age flush only when no write for the group is offered: w_ready takes a hit, so a hit in the clock the age
  // ran out was acknowledged and then dropped by the flush; sm3-builds/sr2dma)
  wire          g_flush = c_v && (c_m == 4'hF || (w_valid && !g_hit) || swap || (c_age == G_AGE && !g_hit));   // (g2: c_*)
  // S_RUN (a word) and S_GRUN (a group's four) extend the open run or close it in one form: one sum, one
  // comparison and one adder for both
  wire          x_g     = st == S_GRUN;
  wire [19:0]   x_st    = x_g ? {g_grp, 2'b00} : ca[19:0];
  wire [RL-1:0] x_n     = x_g ? RL'(4) : RL'(1);
  wire          x_win   = x_g ? g_win : cw[1];
  wire          x_ext   = o_v && o_win == x_win && x_st == o_st + 20'(o_n) &&
                          (x_g ? o_n <= {RL{1'b1}} - RL'(4) : o_n != {RL{1'b1}});
  // A group written again after it was flushed, while it is still the open run's last group, is inside that run
  // already: the copy reads W, which has its new words, so it needs no run of its own. Sega Rally 2 moves 8E in
  // ten-word DMAs, one after another: every other one starts in the group the last one ended in, which flushed
  // in the gap between them. Without this each such group closed the run and opened a new one, about 270 a
  // frame; with the geometry on bank R the 256-entry run FIFO filled, w_ready fell until the geometry finished,
  // and the DMA and the CPU's poll of it waited that long (sm3-builds/sr2dma). g_same: the group opened is the
  // last one (g_grp still holds it; the compare is g_hit's); o_lgv: that group went into the open run last.
  logic         g_same, o_lgv;
  wire          x_in    = x_g && o_v && o_lgv && g_same;
  // (in reset too: a word is only read after it is taken, and the burst's lanes mask the rest)
  wire          g_we    = ((st == S_IDLE && !g_flush) || (G2 && gs)) && w_valid && w_ready;   // (g2: into the taking group)
  // (g2) the written group done (its R burst, or its run): a full taking group is flushed at once
  wire          hand    = G2 && ((st == S_GR && s_ack) || (PW2 && st == S_GW && s_ack && s_pw2) || (st == S_PR && d_ack) || st == S_GRUN);
  wire          g_fl    = (st == S_IDLE && g_flush) || (hand && c_v && c_m == 4'hF);
  wire          rf_af   = rf_n >= (LD+1)'((1 << LD) - 1);        // (g2) room for fewer than two runs
`ifdef M3_R3B_FAULT3
  // (a planted fault: a single 8C / 98 write's word kept in word 1, where the request does not read it)
  wire  [1:0]   g_wa    = (w_reg != 2'd0) ? w_addr[1:0] : 2'd1;
`else
  wire  [1:0]   g_wa    = (w_reg != 2'd0) ? w_addr[1:0] : 2'd0;
`endif
  always_ff @(posedge clk) begin   // (g2) words into the taking group; its words to the written group at the flush
    if (g_we) begin if (g_wa[0]) a_o[g_wa[1]] <= w_data; else a_e[g_wa[1]] <= w_data; end
    // (gce) with G2, in every clock the written group is not in use and at a full hand-over (g_fl's clocks
    // among them); without G2 gs is not cleared, so the flush as before
    if (G2 ? (!gs || (hand && c_v && c_m == 4'hF)) : g_fl) begin g_e[0] <= a_e[0]; g_e[1] <= a_e[1]; g_o[0] <= a_o[0]; g_o[1] <= a_o[1]; end
  end
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && g_fl && g_we) $fatal(1, "r3d_mem: g2, a word taken in a flush's clock");
  // (gce) the old copy (at the flush only) as a shadow; equal to g_e / g_o whenever the bursts can read them
  logic [31:0] gce_e [2], gce_o [2];
  always_ff @(posedge clk) if (g_fl) begin gce_e[0] <= a_e[0]; gce_e[1] <= a_e[1]; gce_o[0] <= a_o[0]; gce_o[1] <= a_o[1]; end
  always_ff @(posedge clk) if (!rst && G2 && g_fl && !(!gs || (hand && c_v && c_m == 4'hF))) $fatal(1, "r3d_mem: gce, a flush outside the copy's clocks");
  always_ff @(posedge clk) if (!rst && G2 && (st == S_GW || st == S_GR || st == S_PW || st == S_PR) && !gs) $fatal(1, "r3d_mem: gce, a burst state without gs");
  always_ff @(posedge clk) if (!rst && G2 && gs && (gce_e[0] != g_e[0] || gce_e[1] != g_e[1] || gce_o[0] != g_o[0] || gce_o[1] != g_o[1]))
    $fatal(1, "r3d_mem: gce, the written group differs from the flush's copy while it is in use");
  always_ff @(posedge clk) if (!rst && rf_push && rf_full) $fatal(1, "r3d_mem: a run pushed into a full FIFO");
`endif
  always_comb begin
`ifdef M3_R3B_FAULT
    // (a planted fault: the group's columns 2-7 one word late, so the burst writes words out of order)
    g_ra = s_req ? s_wbc[2:1] + 2'((st == S_GW) || (st == S_GR)) : 2'd0;
`elsif M3_R3B_FAULT2
    // (a planted fault: column 0 read at the column address, as the two reads were one without the request's word 0)
    g_ra = s_wbc[2:1];
`else
    g_ra = s_req ? s_wbc[2:1] : 2'd0;
`endif
  end
  assign        rf_push = (st == S_RUN || st == S_GRUN) && !x_ext && !x_in && o_v;
`endif
  wire          wbank   = !bank;
  // (e1x) the 8E copies' SDRAM word address: with E1X the second copy's 16-bit word offset has bit 11 (byte
  // address bit 12) inverted. m2_sdram's BXOR takes the bank from the address's bank bits XOR byte bits 13:12, so the
  // two copies of every word sit in different banks of the chip, and a group's W and R bursts both find their rows
  // open instead of closing each other's (same bank, rows 0x200 apart). It is a permutation inside the copy's 1 MiB
  // window, the same for every access to it: these writes and copies, and m3_system's culling reads (cb_sdr).
  function automatic logic [AW:1] e8(input logic c1, input logic [AW:1] off);
    e8 = AW'((c1 ? SDR_8E1 : SDR_8E0) >> 1) + (off ^ (AW'(E1X && c1) << 11));
  endfunction
  wire          bk      = to_r ? bank : wbank;
`ifdef M3_R3B
  // (pwx) the R copy is the W copy XOR m2_sdram's PW2_X, whichever bank is W (checked at each pair's request)
`endif
`ifndef M3_R3B
  wire [26:0]   sbase   = (cw == 2'd0) ? SDR_8C : bk ? SDR_8E1 : SDR_8E0;
`endif
  wire [24:0]   pbase   = bk ? DDR_P1 : DDR_P0;
  wire          pending = o_v || rf_ne || cp_v;   // (rmp) rf_ne for !rf_empty
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && (rf_ne != !rf_empty || rf_n != rf_wp - rf_rp)) $fatal(1, "r3d_mem: rmp, the run FIFO's count");
  always_ff @(posedge clk) if (rf_full != ((rf_wp - rf_rp) == (LD+1)'(1 << LD)))
    $fatal(1, "r3d_mem: rfn, rf_full from rf_n at rf_n %0d rf_wp %0d rf_rp %0d", rf_n, rf_wp, rf_rp);
`endif
  wire          copy_go = !r_busy && pending;

`ifdef M3_R3B
  // (a write is taken into the group, or alone with no group open)
  // (g2) in S_IDLE as before (any write with no group taking); while the bursts run, 8E / polygon RAM words of the
  // taking group, with room for both groups' runs
  wire          acc_ok  = (st == S_IDLE) ? !rf_full : (G2 && gs && !rf_af);
  assign w_ready  = acc_ok && !swap && ((!c_v && (st == S_IDLE || w_regh != 2'd0)) || g_hit);
  assign can_swap = (st == S_IDLE) && !pending && !c_v;
  // the burst's other columns: a word's high half (S_SW), the group's words (S_GW, S_GR), a copy pair's halves
  // (S_SW's column 1 is word 0's high half: s_wbc 1)
  always_comb begin
    case (st)
      S_SW:  begin s_wbd = a_e[0][31:16]; s_wbb = 2'b11; end   // (g2: the taking group's word 0)
      // (r3d75: the group's columns, 0-3 in cq, 4-7 in s_dout, which m2_sdram holds until this port's next read)
      S_SW2: begin
        case (s_wbc[2:0])
          3'd1: s_wbd = cq[31:16];     3'd2: s_wbd = cq[47:32];     3'd3: s_wbd = cq[63:48];
          3'd4: s_wbd = s_dout[15:0];  3'd5: s_wbd = s_dout[31:16]; 3'd6: s_wbd = s_dout[47:32];
          3'd7: s_wbd = s_dout[63:48]; default: s_wbd = cq[15:0];
        endcase
        s_wbb = 2'b11;
      end
      default: begin
        s_wbd = s_wbc[0] ? g_q[31:16] : g_q[15:0];
        s_wbb = g_m[s_wbc[2:1]] ? 2'b11 : 2'b00;
      end
    endcase
  end
`else
  assign w_ready  = (st == S_IDLE) && !swap && !rf_full;
  assign can_swap = (st == S_IDLE) && !pending;
`endif
`ifdef M3_R3B
  // (a copy's burst from the copy buffer; a polygon RAM group's beat pb, its words' lanes)
  assign d_din    = (st == S_DST) ? cb_q : {g_o[pb], g_e[pb]};
  assign d_be     = (st == S_DST) ? 8'hFF : {{4{g_m[{pb, 1'b1}]}}, {4{g_m[{pb, 1'b0}]}}};
`else
  assign d_din    = (st == S_DST) ? cb_q : {cd, cd};
`endif

  always_ff @(posedge clk) begin
    gap <= 1'b0;
    if (rst) begin
      st <= S_IDLE; bank <= 1'b0; s_req <= 1'b0; d_req <= 1'b0;
      rf_wp <= '0; rf_rp <= '0; rf_n <= '0; rf_ne <= 1'b0; o_v <= 1'b0; cp_v <= 1'b0; n_runs <= '0; n_copy <= '0;
`ifdef M3_R3B
      c_v <= 1'b0; gs <= 1'b0; s_long <= 1'b0; s_pw2 <= 1'b0;
`endif
    end else begin
      if (swap && st == S_IDLE) bank <= !bank;
      case (st)
        S_IDLE: begin
          to_r <= 1'b0;
`ifndef M3_R3B
          sh <= 1'b0;
`endif
`ifdef M3_R3B
          if (g_flush) begin
            st <= c_win ? S_PW : S_GW; pb <= 1'b0; gs <= 1'b1;
            g_grp <= c_grp; g_m <= c_m; g_win <= c_win; g_same <= c_same; c_v <= 1'b0;   // (g2: the flush)
          end else if (w_valid && w_ready && w_reg != 2'd0) begin
            // (g2: the word goes into the taking group, below the case)
          end else if (c_v) begin
            // (no copy while a group is open: it would read W before it)
          end else
`endif
          if (w_valid && w_ready) begin
            cw <= w_reg; ca <= {1'b0, w_addr};
`ifndef M3_R3B
            cd <= w_data;
`endif
            dfr <= r_busy || pending;
            st <= (w_reg == 2'd2) ? S_DW : S_SW;
          end else if (copy_go && !swap && (!w_valid || rf_full)) begin   // a full FIFO must drain, or the bus waits for ever
            st <= cp_v ? S_CP : S_POP;
          end
        end

        // ---- one 32-bit word to SDRAM, its two halves
        S_SW: begin
          if (!s_req && (NGAP || !gap) && !s_ack) begin   // (ng)
            s_req <= 1'b1; s_we <= 1'b1;
`ifdef M3_R3B
            // (only 8C's words come here, as one two-column burst: 8E's all go into the group)
            s_addr <= AW'(SDR_8C[26:1]) + AW'({ca[19:0], 1'b0});
            s_din <= a_e[0][15:0]; s_be <= 2'b11;   // (g2)
`else
            s_addr <= AW'(sbase[26:1]) + (AW'({ca[19:0], sh}) ^ (AW'(E1X && cw != 2'd0 && bk) << 11));   // (e1x: 8E's second copy)
            s_din <= sh ? cd[31:16] : cd[15:0]; s_be <= 2'b11;
`endif
          end
          if (s_ack) begin
            s_req <= 1'b0; gap <= 1'b1;
`ifdef M3_R3B
            st <= S_IDLE;                           // (8C: one copy)
`else
            sh <= !sh;
            if (sh) begin
              if (cw == 2'd0 || to_r) st <= S_IDLE;
              else if (dfr) st <= S_RUN;
              else to_r <= 1'b1;
            end
`endif
          end
        end

        // ---- one 32-bit word to DDR3: one beat, its lane
        S_DW: begin
          if (!d_req) begin
            d_req <= 1'b1; d_we <= 1'b1; d_blen <= 8'd1;
            d_addr <= pbase + 25'(ca[19:1]);
`ifndef M3_R3B
            d_be <= ca[0] ? 8'hF0 : 8'h0F;
`endif
          end
          if (d_ack) begin
            d_req <= 1'b0;
            if (to_r) st <= S_IDLE;
            else if (dfr) st <= S_RUN;
            else to_r <= 1'b1;
          end
        end

        // ---- a deferred write: extend the open run, or close it and open one
`ifdef M3_R3B
        S_RUN, S_GRUN: begin
          if (x_in) ;                                // (the group is the open run's last: nothing to add)
          else if (x_ext) o_n <= o_n + x_n;
          else begin
            if (o_v) begin rf_wp <= rf_wp + 1'b1; rf_n <= rf_n + 1'b1; rf_ne <= 1'b1; end   // (rmp)
            o_v <= 1'b1; o_win <= x_win; o_st <= x_st; o_n <= x_n;
            n_runs <= n_runs + 16'd1;
          end
          o_lgv <= x_g;
          st <= S_IDLE;
        end
`else
        S_RUN: begin
          if (o_ext) o_n <= o_n + 1'b1;
          else begin
            if (o_v) begin rf_wp <= rf_wp + 1'b1; rf_n <= rf_n + 1'b1; rf_ne <= 1'b1; end   // (rmp)
            o_v <= 1'b1; o_win <= cw[1]; o_st <= ca[19:0]; o_n <= RL'(1);
            n_runs <= n_runs + 16'd1;
          end
          st <= S_IDLE;
        end
`endif

        // ---- copies, W to R. Take a run: a closed one first (rf_q has been
        // valid since its last push or pop: two cycles at least), else the open one
        S_POP: begin
          logic          win;
          logic [19:0]   s0;
          logic [RL-1:0] n0;
          if (!rf_empty) begin
            {win, s0, n0} = rf_q; rf_rp <= rf_rp + 1'b1;
            rf_n <= rf_n - 1'b1; rf_ne <= (rf_n != (LD+1)'(1));   // (rmp)
          end else begin
            win = o_win; s0 = o_st; n0 = o_n; o_v <= 1'b0;
          end
          cwin <= win; cp_v <= 1'b1;
          cend <= {1'b0, s0} + 21'(n0) - 21'd1;
`ifdef M3_R3B
          pa <= win ? {1'b0, s0[19:1], 1'b0} : {1'b0, s0[19:2], 2'b00};
`else
          pa <= {1'b0, s0[19:1], 1'b0};
`endif
          st <= S_CP;
        end
        // the next piece of the run, or the run is done
        S_CP: begin
          if (pa > cend) begin st <= S_IDLE; cp_v <= 1'b0; end
          // (between pieces a waiting write goes first: a long run's copy no longer holds the bus's writes for its
          // whole length; the rest of it resumes from S_IDLE, and pending holds the swap and defers writes meanwhile)
          else if (w_valid && !rf_full) st <= S_IDLE;
          else begin
            n_copy <= n_copy + 16'd1;
            if (cwin) begin
              // polygon RAM: up to 2^CB beats, not past the run's last beat
              logic [19:0] left;
              left = cend[20:1] - pa[20:1];
              cn <= (left >= 20'((1 << CB) - 1)) ? (CB+1)'(1 << CB) : (CB+1)'(left) + 1'b1;
              ci <= '0;
              st <= S_DR;
            end else begin
              sk <= 2'd0;
              st <= S_SR;
            end
          end
        end
        // 8E: read the pair {pa, pa + 1} from W, then write its four halves to R
        S_SR: begin
          if (!s_req && (NGAP || !gap) && !s_ack) begin   // (ng)
            s_req <= 1'b1; s_we <= 1'b0;
`ifdef M3_R3B
            s_long <= 1'b1;
            s_addr <= e8(wbank, AW'({pa[19:2], 3'b000}));
`else
            s_addr <= e8(wbank, AW'({pa[19:0], 1'b0}));
`endif
          end
`ifdef M3_R3B
          if (s_lo) cq <= s_dout;
`endif
          if (s_ack) begin
            s_req <= 1'b0; gap <= 1'b1;
`ifdef M3_R3B
            s_long <= 1'b0;
`endif
            st <= S_SW2;
          end
        end
        S_SW2: begin
          if (!s_req && (NGAP || !gap) && !s_ack) begin   // (ng)
            s_req <= 1'b1; s_we <= 1'b1;
`ifdef M3_R3B
            s_long <= 1'b1;                          // (the group's eight columns; column 0 here, 1-7 from s_wbd)
            s_addr <= e8(bank, AW'({pa[19:2], 3'b000}));
            s_din <= cq[15:0];
`else
            s_addr <= e8(bank, AW'({pa[19:1], sk}));
            case (sk)
              2'd0: s_din <= s_dout[15:0];
              2'd1: s_din <= s_dout[31:16];
              2'd2: s_din <= s_dout[47:32];
              default: s_din <= s_dout[63:48];
            endcase
`endif
            s_be <= 2'b11;
          end
          if (s_ack) begin
            s_req <= 1'b0; gap <= 1'b1;
`ifdef M3_R3B
            s_long <= 1'b0;
            pa <= pa + 21'd4; st <= S_CP;
`else
            sk <= sk + 2'd1;
            if (sk == 2'd3) begin pa <= pa + 21'd2; st <= S_CP; end
`endif
          end
        end
`ifdef M3_R3B
        // ---- the 8E group: one eight-column burst to W, then to R or deferred as a four-word run
        S_GW, S_GR: begin
          if (!s_req && (NGAP || !gap) && !s_ack) begin   // (ng)
            s_req <= 1'b1; s_we <= 1'b1; s_long <= 1'b1;
            s_addr <= e8(st == S_GR ? bank : wbank, AW'({g_grp, 3'b000}));
            s_pw2 <= PW2 && st == S_GW && !(r_busy || pending);   // (the R copy now, in the same transaction)
            s_din <= g_q[15:0]; s_be <= g_m[0] ? 2'b11 : 2'b00;     // (g_ra 0: no request is out)
          end
          if (s_ack) begin
            s_req <= 1'b0; gap <= 1'b1; s_long <= 1'b0; s_pw2 <= 1'b0;
            if (st == S_GR || (PW2 && s_pw2)) begin o_lgv <= 1'b0; st <= S_IDLE; end   // (pw2: both copies written)
            else if (r_busy || pending) st <= S_GRUN;
            else st <= S_GR;
          end
        end
        // ---- the polygon RAM group: one two-beat burst to W, then to R or deferred as a four-word run
        S_PW, S_PR: begin
          if (!d_req) begin
            d_req <= 1'b1; d_we <= 1'b1; d_blen <= 8'd2;
            d_addr <= (((st == S_PR) ? bank : wbank) ? DDR_P1 : DDR_P0) + 25'({g_grp, 1'b0});
          end
          if (d_wacc) pb <= 1'b1;
          if (d_ack) begin
            d_req <= 1'b0; pb <= 1'b0;
            if (st == S_PR) begin o_lgv <= 1'b0; st <= S_IDLE; end
            else if (r_busy || pending) st <= S_GRUN;
            else st <= S_PR;
          end
        end
`endif
        // polygon RAM: read the burst from W, then write it to R
        S_DR: begin
          if (!d_req) begin
            d_req <= 1'b1; d_we <= 1'b0; d_blen <= 8'(cn);
            d_addr <= (wbank ? DDR_P1 : DDR_P0) + 25'(pa[19:1]);
          end
          if (d_rvalid) ci <= ci + 1'b1;
          if (d_ack) begin
            d_req <= 1'b0; ci <= '0;
            st <= S_DST;
          end
        end
        S_DST: begin
          if (!d_req) begin
            d_req <= 1'b1; d_we <= 1'b1; d_blen <= 8'(cn);
`ifndef M3_R3B
            d_be <= 8'hFF;
`endif
            d_addr <= (bank ? DDR_P1 : DDR_P0) + 25'(pa[19:1]);
          end
          if (d_wacc) ci <= ci + 1'b1;
          if (d_ack) begin
            d_req <= 1'b0;
            pa <= pa + {15'd0, cn, 1'b0};
            st <= S_CP;
          end
        end
        default: st <= S_IDLE;
      endcase
`ifdef M3_R3B
      // (g2) the taking group: a word (in S_IDLE, or with G2 while the bursts run), else its age (held at G_AGE)
      if (g_we && w_reg != 2'd0) begin
        if (!c_v) begin
          c_v <= 1'b1; c_grp <= w_addr[19:2]; c_m <= 4'd1 << w_addr[1:0]; c_win <= w_reg[1];
          c_same <= c_grp == {w_a18h, w_addr[17:2]} && c_win == w_regh[1];   // (g_hit's compare)
        end else c_m <= c_m | (4'd1 << w_addr[1:0]);
        c_age <= 3'd0;
      end else if (c_v && c_age != G_AGE) c_age <= c_age + 3'd1;
      // the written group done: the taking group, if full, flushed straight to its W burst
      if (hand) begin
        gs <= 1'b0;
        if (c_v && c_m == 4'hF) begin
          st <= c_win ? S_PW : S_GW; pb <= 1'b0; gs <= 1'b1;
          g_grp <= c_grp; g_m <= c_m; g_win <= c_win; g_same <= c_same; c_v <= 1'b0;
        end
      end
`endif
    end
  end

`ifdef VERILATOR
  // (pw2) the pair's choice at the request is the one the acknowledge would make; only with E1X
  initial if (PW2 && !E1X) $fatal(1, "r3d_mem: PW2 needs E1X (the two copies in different banks)");
  localparam logic [31:0] PW2_X = 32'(((SDR_8E0 ^ SDR_8E1) >> 1) ^ (27'(E1X) << 11));
  always_ff @(posedge clk) if (!rst && PW2 && s_req && s_pw2 && e8(bank, AW'({g_grp, 3'b000})) != (s_addr ^ AW'(PW2_X)))
    $fatal(1, "r3d_mem: pwx, the R copy is not the W copy XOR PW2_X");
  always_ff @(posedge clk) if (!rst && PW2 && st == S_GW && s_ack && s_pw2 != !(r_busy || pending))
    $fatal(1, "r3d_mem: pw2, the pair's choice moved between the request and the acknowledge");
`endif
`ifdef VERILATOR
  // the copy's pair is s_dout through S_SW2: m2_sdram holds a port's p_dout until that port's next read
  logic [63:0] sq_chk;
  always_ff @(posedge clk) begin
    if (st == S_SR && s_ack) sq_chk <= s_dout;
    if (st == S_SW2 && s_dout != sq_chk) $fatal(1, "r3d_mem: s_dout moved during the copy's writes");
  end
`endif

endmodule
