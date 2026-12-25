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
// The DDR3 master with reads in flight (study D-33). One f2sdram port, two
// kinds of client:
//
//   port L   m2_ddr3's consumer contract exactly (D-20): req held to ack, one
//            transaction at a time, reads and write bursts, rvalid a beat,
//            wacc / wnext a write beat, ack at the end. Model 2's
//            m2_ddr3 rules all hold: the address and burst count are latched
//            for the burst (its R362), a write's byte enables are the
//            source's beat by beat (R661), and no request is taken in the
//            cycle its own ack is out (R660).
//   ports P  pipelined reads: p_req with p_addr / p_blen held until p_ack;
//            p_ack is the read taken into the master's command queue, not the
//            data. The data comes back later, in order, one p_rvalid a beat on
//            the shared dout. Several reads may be in flight; the port never
//            waits for a read's data before taking the next. With p_we a P
//            request is a write burst instead: its beats go out on p_din, one
//            a p_wacc (taken this cycle; the next beat's word the cycle after),
//            as port L's do.
//
// A read of either kind is tracked in a 2^QB-entry queue from the cycle the
// bridge takes it (DDRAM_BUSY low) to its last beat. Avalon returns read data
// in command order, so the queue's head names the owner of every beat; a
// write between reads changes nothing. The command itself sits in a 2-entry
// queue whose head drives the pins from registers, so p_ack depends on no
// pin and the port can still take a command every cycle.
//
// PIPE = 0 takes a read only when no read is in flight or queued: one read at
// a time, as m2_ddr3 behaves, with the same ports (D-33's switch).
//
// Debug: for every read, the cycles from the first cycle its command is on
// the pins to its first beat (m2_ddr3's dbg_lat for a one-beat read: Model 2
// R351's 13 typical, 50 worst), with the port that owns it; the reads the
// bridge holds now, and the most it has held. A client sees two cycles more
// than the pin figure: the command register and dout's.

`timescale 1ns/1ps

module m3_ddr3p #(
  parameter bit PIPE = 1'b1,
  parameter int NP   = 1,          // pipelined read ports
  parameter int QB   = 5,          // log2 reads tracked in flight
  parameter bit RQREG = 1'b0,      // the read queue in registers, not an MLAB
  parameter int MAXQ = 1 << QB,    // reads queued or in flight at most (1 .. 2^QB)
  // sys-timing: RLF 1 keeps "the next beat is the head read's last" (rbeat + 1 == the head's count) in a flag
  // register, set from the head and the beat count as each is loaded, so a beat's r_last is one gate after
  // DDRAM_DOUT_READY, not an 8-bit add and compare before the queue's read address (rbeat -> r_last -> the queue's
  // read -> rh: -2.73 ns at 140 MHz). The same value at every clock (checked in the bench); 0: the add and compare
  parameter bit RLF  = 1'b0,
  // (wbq) WBQ 1: wbeats's next value made twice, for port L's request high and low, and the request chosen
  // last by a fixed cell a bit; 0: the one next-value cone through the take (as before)
  parameter bit WBQ  = 1'b1
) (
  input  logic        clk,
  input  logic        rst_n,
  input  logic [28:0] base,        // 64-bit word address of addr 0 (Model 2 R654)

  // ---- port L: m2_ddr3's contract
  input  logic        req,
  input  logic        we,
  input  logic [24:0] addr,
  input  logic [7:0]  blen,
  input  logic [63:0] din,
  input  logic [7:0]  be,
  output logic        wnext,
  output logic        wacc,
  output logic        rvalid,
  output logic        ack,

  // ---- ports P: pipelined reads
  input  logic [NP-1:0]        p_req,
  input  logic [NP-1:0][24:0]  p_addr,
  input  logic [NP-1:0][7:0]   p_blen,
  input  logic [NP-1:0]        p_we,
  input  logic [NP-1:0][63:0]  p_din,
  output logic [NP-1:0]        p_ack,
  output logic [NP-1:0]        p_rvalid,
  output logic [NP-1:0]        p_wacc,

  output logic [63:0] dout,        // every read's beats, L's and P's

  // ---- the framework's DDRAM port
  output logic        DDRAM_CLK,
  input  logic        DDRAM_BUSY,
  output logic [7:0]  DDRAM_BURSTCNT,
  output logic [28:0] DDRAM_ADDR,
  output logic [63:0] DDRAM_DIN,
  output logic [7:0]  DDRAM_BE,
  output logic        DDRAM_WE,
  output logic        DDRAM_RD,
  input  logic [63:0] DDRAM_DOUT,
  input  logic        DDRAM_DOUT_READY,

  // ---- debug
  output logic        dbg_lat_v,   // a read's first beat this cycle (registered)
  output logic [15:0] dbg_lat,     // its latency, pins, cycles
  output logic [3:0]  dbg_lat_src, // 0 port L, 1 + k port P k
  output logic [15:0] dbg_lat_max,
  output logic [QB:0] dbg_acc,     // reads the bridge has taken and not finished
  output logic [QB:0] dbg_acc_max,
  output logic        dbg_take,    // a read taken by the bridge this cycle (combinational)
  output logic [3:0]  dbg_take_src,
  output logic        dbg_done,    // a read's last beat this cycle (combinational)
  output logic [3:0]  dbg_done_src,
  output logic        dbg_idle,    // nothing queued, nothing in flight, port L free
  output logic [7:0]  dbg_st,      // {slot 1, slot 0, slot 0 a write, L busy, reads queued or in flight [3:0]}
  output logic [31:0] dbg_rdy,     // DDRAM_DOUT_READY pulses seen, all of them
  output logic [31:0] dbg_rq       // {head owner 4, head beats 8, beats received 8, write ptr 6, read ptr 6}
);

  localparam int SB = 4;           // source field: 0 L, 1 + k P k
  localparam int Q  = 1 << QB;

  assign DDRAM_CLK = clk;

  // ===========================================================================
  // the command queue: two entries, the head on the pins
  // ===========================================================================
  logic          c_v  [2];
  logic          c_wr [2];
  logic [28:0]   c_a  [2];
  logic [7:0]    c_n  [2];
  logic [7:0]    c_be [2];
  logic [SB-1:0] c_s  [2];
  logic [15:0]   c_t;              // when the head first went on the pins
  logic [7:0]    wbeats;           // write beats still to give, the head's
`ifdef VERILATOR
  logic [7:0]    wb_o;             // (wbq) today's wbeats, by today's rules
  always_ff @(posedge clk) if (rst_n && wbeats != wb_o) $fatal(1, "m3_ddr3p: wbeats with the request chosen last (wbq)");
`endif

  assign DDRAM_RD       = c_v[0] && !c_wr[0];
  assign DDRAM_WE       = c_v[0] &&  c_wr[0];
  assign DDRAM_ADDR     = c_a[0];
  assign DDRAM_BURSTCNT = c_n[0];
  logic [63:0] pdin;
  always_comb begin
    pdin = din;                                         // port L's live beat, or a P port's
    for (int k = 0; k < NP; k++) if (c_s[0] == SB'(k + 1)) pdin = p_din[k];
  end
  assign DDRAM_DIN      = pdin;
  assign DDRAM_BE       = c_wr[0] ? be : c_be[0];       // R661
  wire   wtake          = DDRAM_WE && !DDRAM_BUSY;      // a write beat taken
  assign wacc           = wtake && c_s[0] == '0;        // R660
  always_comb for (int k = 0; k < NP; k++) p_wacc[k] = wtake && c_s[0] == SB'(k + 1);

  wire take    = c_v[0] && !DDRAM_BUSY;                 // the pins' command, or a write beat, is taken
  wire rd_take = take && !c_wr[0];
  wire head_go = rd_take || (wtake && wbeats == 8'd1);  // the head leaves

  // ===========================================================================
  // reads in flight: the queue from the bridge's take to the last beat
  // ===========================================================================
  // The queue is read synchronously: rh is the head, read a cycle ahead (the
  // entry that will be the head next cycle), with the write forwarded when it
  // lands on that entry in the same cycle. (The board, fit_s12: an
  // asynchronous read of the 64-deep MLAB built by Quartus 17 gave the head as
  // zero, so every beat went to port L; the bench could not see it.)
  logic [QB:0]   rq_wp, rq_rp;
  logic [7:0]    left;             // (rqn2) beats of the head read still to come (rh_n - the beats received)
  logic [SB+8+16-1:0] rh;
  wire  [SB-1:0] rh_s = rh[SB+24-1 -: SB];
  wire  [7:0]    rh_n = rh[23:16];
  wire  [15:0]   rh_t = rh[15:0];
  logic          rl_q;             // RLF: left == 1
  wire           r_last = DDRAM_DOUT_READY && (RLF ? rl_q : (left == 8'd1));
  // RQREG: the two candidates (the head staying, or the next one) come from
  // registers only, and the port's late signals (the beat's valid, BUSY
  // through rd_take) only pick between them at the end. Reading the queue at
  // rp_next missed 125 MHz by 0.39 ns from DOUT_READY through the 64:1 read
  // mux (fit_s24). The MLAB form keeps the single read at rp_next.
  wire  [QB:0]   rp_next = rq_rp + (QB+1)'(r_last);
  wire  [QB:0]   rp_1 = rq_rp + (QB+1)'(1);
  wire  [SB+8+16-1:0] rq_new = {c_s[0], c_n[0], c_t};
  wire  [SB+8+16-1:0] rh_d, rh_rd; // the head for the next clock; the queue's read before the forward
  wire           rh_fw;            // the entry going in is that head
  logic [SB+8+16-1:0] rq1_w;       // (rqn) the queue's entry after the head, as the MLAB form reads it
  generate if (RQREG) begin : g_rqr
    (* ramstyle = "logic" *) logic [SB+8+16-1:0] rq [Q];
    wire fw0 = rq_wp[QB-1:0] == rq_rp[QB-1:0];
    wire fw1 = rq_wp[QB-1:0] == rp_1[QB-1:0];
    wire [SB+8+16-1:0] rq0 = rq[rq_rp[QB-1:0]];
    wire [SB+8+16-1:0] rq1 = rq[rp_1[QB-1:0]];
    always_ff @(posedge clk) if (rd_take) rq[rq_wp[QB-1:0]] <= rq_new;
    assign rh_d = r_last ? ((rd_take && fw1) ? rq_new : rq1) : ((rd_take && fw0) ? rq_new : rq0);
    assign rh_fw = rd_take && (r_last ? fw1 : fw0);
    assign rh_rd = r_last ? rq1 : rq0;
    assign rq1_w = rq1;
  end else begin : g_rqm
    (* ramstyle = "MLAB, no_rw_check" *) logic [SB+8+16-1:0] rq [Q];
    always_ff @(posedge clk) if (rd_take) rq[rq_wp[QB-1:0]] <= rq_new;
    // (rqn) the queue read at the next entry only; the head that stays is rh (rh == rq[rq_rp] at every clock:
    // the head's slot is written only through the forward). r_last picks last.
    wire [SB+8+16-1:0] rq1 = rq[rp_1[QB-1:0]];
    assign rq1_w = rq1;
    assign rh_rd = r_last ? rq1 : rh;
    assign rh_fw = rd_take && (r_last ? rq_wp[QB-1:0] == rp_1[QB-1:0] : rq_wp[QB-1:0] == rq_rp[QB-1:0]);
    assign rh_d = rh_fw ? rq_new : rh_rd;
`ifdef VERILATOR
    wire [SB+8+16-1:0] rh_rd_o = rq[rp_next[QB-1:0]];
    wire               rh_fw_o = rd_take && rq_wp[QB-1:0] == rp_next[QB-1:0];
`ifndef RQN_FAULT
    always_ff @(posedge clk) if (rst_n && rq_wp != rq_rp && (rh_fw != rh_fw_o || rh_d != (rh_fw_o ? rq_new : rh_rd_o)))
      $fatal(1, "m3_ddr3p: rqn, the head from rh / rq[rp_1] is not rq[rp_next]");
`endif
`endif
  end endgenerate
  always_ff @(posedge clk) rh <= rh_d;
  // RLF: the flag for the next clock, from the head and the beat count that clock will have: the count is 0 after a
  // last beat (and in reset), one more after any other beat, else as it is
  // (the three compares made for the entry going in and for the entry read, then picked as the head is: with one
  // compare after the head's select the flag was the port's worst path, c_wr -> rd_take -> the forward -> rh_d ->
  // the compare, 7 levels, in the first full fit)
  // (rqn2) left's next value: the entry going in (the forward), else after a last beat the entry read (the
  // next head), else one less on a beat, else as it is; the flag is left's next value == 1, its four cases' compares
  // made on registers and the queue's read and picked last
  wire  [7:0]    n_nw = c_n[0], n_rd = rq1_w[23:16];
  wire  [7:0]    left_d = rh_fw ? n_nw : r_last ? n_rd : DDRAM_DOUT_READY ? left - 8'd1 : left;
`ifdef RQN_FAULT
  wire           rl_d = rh_fw ? (n_nw == 8'd1) : r_last ? (n_rd == 8'd1) : DDRAM_DOUT_READY ? (left == 8'd3) : rl_q;
`else
  wire           rl_d = rh_fw ? (n_nw == 8'd1) : r_last ? (n_rd == 8'd1) : DDRAM_DOUT_READY ? (left == 8'd2) : rl_q;
`endif
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) left <= 8'd0;
    else left <= left_d;
  always_ff @(posedge clk) rl_q <= !rst_n ? 1'b0 : rl_d;
`ifdef VERILATOR
  // the old count and flag beside (rbeat_o: the beats received, reset on a last beat), checked while a read is the head
  logic [7:0] rbeat_o;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) rbeat_o <= 8'd0;
    else if (DDRAM_DOUT_READY) rbeat_o <= r_last ? 8'd0 : rbeat_o + 8'd1;
  always_ff @(posedge clk) if (rst_n && rq_wp != rq_rp) begin
    if (left != rh_n - rbeat_o) $fatal(1, "m3_ddr3p: rqn2, left is not rh_n - the beats received");
`ifndef RQN_FAULT
    if (RLF && rl_q != (rbeat_o + 8'd1 == rh_n)) $fatal(1, "m3_ddr3p: rqn2, the last-beat flag");
`endif
  end
`endif
  assign dbg_rq = {rh_s, rh_n, 8'(rh_n - left), 6'(rq_wp), 6'(rq_rp)};
  assign dbg_take = rd_take;
  assign dbg_take_src = c_s[0];
  assign dbg_done = r_last;
  assign dbg_done_src = rh_s;
  assign dbg_idle = !c_v[0] && !c_v[1] && (inflt == '0) && !l_busy;
  assign dbg_st   = {c_v[1], c_v[0], c_wr[0], l_busy, (inflt > (QB+2)'(15)) ? 4'hF : 4'(inflt)};
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) dbg_rdy <= '0;
    else if (DDRAM_DOUT_READY) dbg_rdy <= dbg_rdy + 32'd1;
  end

  // reads queued or in flight: the cap on taking another
  logic [QB+1:0] inflt;
  wire  [1:0]    n_rdq = {1'b0, c_v[0] && !c_wr[0]} + {1'b0, c_v[1] && !c_wr[1]};
  wire           rd_room = PIPE ? (inflt < (QB+2)'(MAXQ)) : (inflt == '0);

  // ===========================================================================
  // taking a command: port L first (one at a time, held to ack), then P
  // ===========================================================================
  logic          l_busy;           // L's transaction taken and not yet acknowledged
  wire           q_room = !c_v[1] || head_go;          // a slot will be free at the edge
  wire           l_take = req && !l_busy && !ack && q_room && (we || rd_room);
  logic [NP-1:0] p_win;
  logic [$clog2(NP+1)-1:0] p_last;
  always_comb begin
    p_win = '0;
    if (!l_take && !(req && !l_busy && !ack) && q_room) begin
      // round robin from the port after the last taken
      for (int j = NP; j >= 1; j--)
        if (p_req[(int'(p_last) + j) % NP] && (p_we[(int'(p_last) + j) % NP] || rd_room)) begin
          p_win = '0; p_win[(int'(p_last) + j) % NP] = 1'b1;
        end
    end
  end
  assign p_ack = p_win;
  wire           p_take = |p_win;

  // the new command
  logic          n_wr;
  logic [24:0]   n_a;
  logic [7:0]    n_n, n_be;
  logic [SB-1:0] n_s;
  always_comb begin
    n_wr = 1'b0; n_a = addr; n_n = (blen == 8'd0) ? 8'd1 : blen; n_be = be; n_s = '0;
    if (l_take) begin n_wr = we; end
    else begin
      n_be = 8'hff;
      for (int k = 0; k < NP; k++) if (p_win[k]) begin
        n_a = p_addr[k]; n_n = (p_blen[k] == 8'd0) ? 8'd1 : p_blen[k]; n_s = SB'(k + 1); n_wr = p_we[k];
      end
    end
  end
  wire           n_v = l_take || p_take;
  // (ddra) the new command's beat count with the take chosen last: p_rr is the round robin alone (p_win
  // without the L port's gate and q_room), n_n2 = l_take ? L's count : the round robin's winner's. Whenever a command
  // is taken (n_v) n_n2 is n_n: with l_take both are L's; with p_take (so !l_take, the gate open and q_room) p_win is
  // p_rr. n_n is read only with n_v (nn0's load from the new command, c_n[1]), so every register is today's every
  // clock and every take is on today's clock (p_ack, l_take untouched). L's request -> l_take -> p_win -> the n_n
  // select -> nn0 -> wbeats was 6-8 cells (rst4n_s5 -0.825 from the store's m_req): the count now waits on l_take only
  // at its last select.
  // (ddrb) the round robin of the count's select as a private copy: ddra's p_rr was the same function as p_win's
  // round-robin half, so synthesis shared it and the P ports' acks ran through ddra's node (cmb1_s1: u_tc f_req ->
  // p_rr -> f_ack -> the fill queue's read, 8 @ -0.081; cmb1_s3: xmem b_req -> p_rr -> p_ack -> b_addr's enable,
  // 8 @ -0.005; the node rule: a fix may not touch another family's path). With two P ports (m3_system's NP 2) the
  // round robin's choice of port 1 is one six-input function, rr1 = e1 && (p_last == 0 || !e0), e_k = p_req[k] &&
  // (p_we[k] || rd_room), built as a fixed LUT cell (dont_touch: neither shared with p_win nor split), its inputs nets
  // that already exist. n_n2 is n_n whenever n_v, as in ddra (checked). Other NP: ddra's loop.
  logic [7:0]    n_np, n_n2;
  generate if (NP == 2) begin : g_rr2
    logic rr1;
    m3_ddr3p_lut6 #(.M(64'h00A8_A8A8_08A8_A8A8)) u_rr1 (.i({p_we[0], p_req[0], p_last[0], rd_room, p_we[1], p_req[1]}), .o(rr1));
    always_comb n_np = rr1 ? ((p_blen[1] == 8'd0) ? 8'd1 : p_blen[1]) : ((p_blen[0] == 8'd0) ? 8'd1 : p_blen[0]);
`ifdef VERILATOR
    // the cell against the round robin it stands for, and p_last's high bit (never set with two ports)
    wire e0 = p_req[0] && (p_we[0] || rd_room), e1 = p_req[1] && (p_we[1] || rd_room);
    always_ff @(posedge clk) if (rst_n && (rr1 != (e1 && (p_last[0] == 1'b0 || !e0)) || p_last[1]))
      $fatal(1, "m3_ddr3p: the count's private round robin (ddrb)");
`endif
  end else begin : g_rrn
    logic [NP-1:0] p_rr;
    always_comb begin
      p_rr = '0;
      for (int j = NP; j >= 1; j--)
        if (p_req[(int'(p_last) + j) % NP] && (p_we[(int'(p_last) + j) % NP] || rd_room)) begin
          p_rr = '0; p_rr[(int'(p_last) + j) % NP] = 1'b1;
        end
      n_np = '0;
      for (int k = 0; k < NP; k++) if (p_rr[k]) n_np = (p_blen[k] == 8'd0) ? 8'd1 : p_blen[k];
    end
  end endgenerate
  always_comb n_n2 = l_take ? ((blen == 8'd0) ? 8'd1 : blen) : n_np;
`ifdef VERILATOR
  always_ff @(posedge clk) if (rst_n && n_v && n_n2 != n_n) $fatal(1, "m3_ddr3p: the new command's count chosen last (ddra)");
`endif

  // (wbq) wbeats's next value with port L's request chosen last. The request (m3_system: the DDR3 arbiter's
  // owner select of seven masters' requests, AND the gate) reached wbeats through l_take, then n_n2 / nn0 (its value)
  // or n_v / load0 (its load): u_ld x_req -> wbeats, 5-6 levels, r2g_s5 7 @ -0.596, r2g_s1 1 @ -0.167. The next value
  // is a function of req and of registers and inputs that do not depend on req (l_busy, ack, q_room / head_go, we,
  // rd_room, the P ports' requests, blen, the queue), so it is wb1 when req is high and wb0 when it is low, each made
  // without req; one fixed cell a bit (m3_ddr3p_lut6, a 2:1 select, dont_touch) picks between them by req, so req is
  // one LUT from wbeats's D. With req high: l_take = l_ok, and no P port is taken unless L's gate is shut (l_busy or
  // ack); with req low: l_take 0 and a P port is taken whenever q_room and one is eligible (p_win's gate). The value
  // taken is n_n2's (L's count with l_take, the round robin's port's otherwise: ddrb's n_np, equal to n_n whenever a
  // P port is taken). Every register equals today's every clock (the shadow below); no take, ack or load moves.
  logic [7:0]    wbd;              // wbeats's next value (WBQ)
  generate if (WBQ) begin : g_wbq
    wire        lg    = !l_busy && !ack;
    wire        l_ok  = lg && q_room && (we || rd_room);     // l_take == req && l_ok
    logic       p_any;
    always_comb begin
      p_any = 1'b0;
      for (int k = 0; k < NP; k++) if (p_req[k] && (p_we[k] || rd_room)) p_any = 1'b1;
    end
    wire        p_tk0 = q_room && p_any;                     // p_take with req low
    wire        p_tk1 = q_room && !lg && p_any;              // p_take with req high
    wire [7:0]  l_cnt = (blen == 8'd0) ? 8'd1 : blen;
    wire [7:0]  w_dec = (wtake && wbeats != 8'd1) ? wbeats - 8'd1 : wbeats;
    wire        w_hd  = head_go && c_v[1];                   // the second slot moves up: its count
    wire        w_ld  = head_go || !c_v[0];                  // slot 0 free at the edge: a new command goes there
    wire [7:0]  wb0   = w_hd ? c_n[1] : (w_ld && p_tk0) ? n_np : w_dec;
    wire [7:0]  wb1   = w_hd ? c_n[1] : (w_ld && l_ok) ? l_cnt : (w_ld && p_tk1) ? n_np : w_dec;
    genvar b;
    for (b = 0; b < 8; b++) begin : g_b
      m3_ddr3p_lut6 #(.M(64'hCACA_CACA_CACA_CACA)) u_wb (.i({req, req, req, req, wb1[b], wb0[b]}), .o(wbd[b]));
    end
  end else begin : g_nwbq
    assign wbd = '0;
  end endgenerate

  logic [15:0]   now;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      c_v[0] <= 1'b0; c_v[1] <= 1'b0; c_wr[0] <= 1'b0; c_wr[1] <= 1'b0;
      c_a[0] <= '0; c_a[1] <= '0; c_n[0] <= 8'd1; c_n[1] <= 8'd1; c_be[0] <= 8'hff; c_be[1] <= 8'hff;
      c_s[0] <= '0; c_s[1] <= '0; c_t <= '0; wbeats <= 8'd1;
`ifdef VERILATOR
      wb_o <= 8'd1;
`endif
      rq_wp <= '0; rq_rp <= '0; inflt <= '0;
      l_busy <= 1'b0; ack <= 1'b0; wnext <= 1'b0; rvalid <= 1'b0; p_rvalid <= '0; dout <= '0;
      p_last <= '0; now <= '0;
      dbg_lat_v <= 1'b0; dbg_lat <= '0; dbg_lat_src <= '0; dbg_lat_max <= '0;
      dbg_acc <= '0; dbg_acc_max <= '0;
    end else begin
      now <= now + 16'd1;
      ack <= 1'b0; wnext <= 1'b0; rvalid <= 1'b0; p_rvalid <= '0; dbg_lat_v <= 1'b0;

      // ---- the queue: the head leaves, the second moves up, the new one goes in
      if (wtake) begin
        if (c_s[0] == '0) wnext <= 1'b1;
        if (wbeats != 8'd1) begin if (!WBQ) wbeats <= wbeats - 8'd1; end   // (wbq: wbd below with WBQ)
        else if (c_s[0] == '0) ack <= 1'b1;            // L's write done (m2_ddr3: with the last wnext)
        // a write's latency: its first beat taken
        if (wbeats == c_n[0]) begin
          dbg_lat_v <= 1'b1; dbg_lat <= now - c_t; dbg_lat_src <= c_s[0];
        end
      end
      begin
        logic          v0, v1;
        logic          w0;
        logic [28:0]   a0;
        logic [7:0]    nn0, be0;
        logic [SB-1:0] s0;
        logic          load0;
        v0 = c_v[0]; v1 = c_v[1];
        w0 = c_wr[0]; a0 = c_a[0]; nn0 = c_n[0]; be0 = c_be[0]; s0 = c_s[0];
        load0 = 1'b0;
        if (head_go) begin
          v0 = v1; w0 = c_wr[1]; a0 = c_a[1]; nn0 = c_n[1]; be0 = c_be[1]; s0 = c_s[1];
          v1 = 1'b0;
          load0 = c_v[1];
        end
        if (n_v) begin
          if (!v0) begin
            v0 = 1'b1; w0 = n_wr; a0 = base + 29'(n_a); nn0 = n_n2; be0 = n_be; s0 = n_s; load0 = 1'b1;
          end else begin
            v1 = 1'b1;
            c_wr[1] <= n_wr; c_a[1] <= base + 29'(n_a); c_n[1] <= n_n2; c_be[1] <= n_be; c_s[1] <= n_s;
          end
        end
        c_v[0] <= v0; c_v[1] <= v1;
        c_wr[0] <= w0; c_a[0] <= a0; c_n[0] <= nn0; c_be[0] <= be0; c_s[0] <= s0;
        if (load0) begin c_t <= now + 16'd1; if (!WBQ) wbeats <= nn0; end
        if (WBQ) wbeats <= wbd;                         // (wbq)
`ifdef VERILATOR
        // (wbq) the shadow: wbeats's next value by today's rules, compared below every clock out of reset
        wb_o <= (load0) ? nn0 : (wtake && wbeats != 8'd1) ? wbeats - 8'd1 : wbeats;
`endif
      end
      if (l_take) l_busy <= 1'b1;
      if (ack) l_busy <= 1'b0;
      if (p_take) for (int k = 0; k < NP; k++) if (p_win[k]) p_last <= ($clog2(NP+1))'(k);

      // ---- reads in flight
      if (rd_take) rq_wp <= rq_wp + 1'b1;
      inflt <= inflt + (QB+2)'(n_v && !n_wr) - (QB+2)'(r_last);
      begin
        logic [QB:0] acc;
        acc = dbg_acc + (QB+1)'(rd_take) - (QB+1)'(r_last);
        dbg_acc <= acc;
        if (acc > dbg_acc_max) dbg_acc_max <= acc;
      end

      // ---- read data: the head's owner
      if (DDRAM_DOUT_READY) begin
        dout <= DDRAM_DOUT;
        if (rh_s == '0) rvalid <= 1'b1;
        for (int k = 0; k < NP; k++) if (rh_s == SB'(k + 1)) p_rvalid[k] <= 1'b1;
        if (left == rh_n) begin   // (rqn2) the head's first beat
          logic [15:0] l;
          l = now - rh_t;
          dbg_lat_v <= 1'b1; dbg_lat <= l; dbg_lat_src <= rh_s;
          if (l > dbg_lat_max) dbg_lat_max <= l;
        end
        if (r_last) begin
          rq_rp <= rq_rp + 1'b1;
          if (rh_s == '0) ack <= 1'b1;                 // L's read done, with its last rvalid
        end
      end
    end
  end

endmodule

// (ddrb) one six-input LUT as a cell of its own (the CPU's ppc_lut6c pattern, A1): under Quartus a Cyclone
// V lcell_comb with the mask and dont_touch, so synthesis and physical synthesis neither share its terms with other logic
// nor split it; in simulation the mask read at the inputs. Every input must be a signal.
module m3_ddr3p_lut6 #(parameter logic [63:0] M = 64'd0) (input logic [5:0] i, output logic o);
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
