// SPDX-License-Identifier: GPL-3.0-or-later
//
// Sega Model 3 core for MiSTer FPGA: format DC board measurement (bonna79 cpu-measure, test builds only)
//
module m3_cpu_uart #(
  parameter int CLK_HZ = 135_000_000,
  parameter int REPORT_CYCLES = CLK_HZ,        // a report a second (the bench sets fewer)
  parameter int DIVISOR = (CLK_HZ + 57_600) / 115_200,
  parameter bit LRU8 = 1'b0                    // the 8-entry model (area): off reads 0
) (
  input  logic        clk,
  input  logic        rst_n,
  input  logic [1:0]  game,
  input  logic        f_end,
  input  logic        vblank_start,
  input  logic        rt_valid,
  input  logic [31:0] rt_pc,
  input  logic [7:0]  ev,
  input  logic [5:0]  ev_mmu,
  input  logic        t_dreq,
  input  logic        t_dxlp,
  input  logic [19:0] t_daddr_pg,
  input  logic        t_dxgo,
  input  logic [19:0] t_dxpa,
  output logic        uart_tx
);

// Format DC (cpu-measure): 12 words once a second, B0..BB, for the author's CPU rebuild (a board baseline of
// today's CPU in real races). Words 1-B are free-running counters: the decoder takes the difference between
// reports (mod 2^32, the 16-bit halves mod 2^16). Observation only: nothing here feeds back into the core.
//   B0 {DC, 5'0, model FIFO overflow seen, game, report number}  game 0 other, 1 Daytona 2, 2 Sega Rally 2
//   B1 {3D frames ended, vblanks}
//   B2 instructions retired
//   B3 idle: clocks with the last retirement in the game's frame-wait loops (m3_frame_busy's windows: Daytona 2
//      4C6CC-4C6D4, 4C73C-4C744, 4C754-4C760; Sega Rally 2 7887C-78894, 78928-78930). Busy = clocks - idle
//   B4 the DMA wait: clocks with the last retirement in the game's Real3D DMA waits (format DB's windows)
//   B5 DTLB misses taken (ev_mmu 0)       B6 ITLB misses taken (ev_mmu 1)
//   B7 today's data micro-TLB misses (ev_mmu 4, a replay each)
//   B8 data accesses seen by the model (one per D-cache request; a pending page's request at its page)
//   B9 misses of a 4-entry LRU micro-TLB of 4 KiB pages over B8 (every access, BAT, real mode and pages alike:
//      the rebuild's data path, func NOTES 11), keyed on the physical page
//   BA the same with 8 entries
//   BB data memory wait clocks (ev 5)
localparam int TICK_W = $clog2(REPORT_CYCLES);
logic [TICK_W-1:0] tick;
logic [31:0] c_ret, c_idle, c_win, c_dtlb, c_itlb, c_utlb, c_acc, c_m4, c_m8, c_dmw;
logic [15:0] c_fend, c_vbl, report_seq;
logic        f_end_q, vbl_q, in_idle, in_win, ovf;
logic [7:0]  ev_q;
logic [5:0]  evm_q;
logic [3:0]  word_idx;
logic [3:0]  ch;
logic active, valid, ready;
logic [7:0] data;
logic [31:0] word_q, word_m;
logic [3:0] nibble;
// the model's input: the request trace a clock late, then a 4-deep FIFO (at most two events a clock: a page
// given, d_xgo, and a new request in the same clock; the older, the page given, goes in first)
logic        rq_v, gq_v;
logic [19:0] rq_pg, gq_pg;
logic [19:0] fq [0:3];
logic [1:0]  f_wr, f_rd;
logic [2:0]  f_n;
logic        m_v;
logic [19:0] m_pg;
logic [19:0] t4 [0:3];
logic [3:0]  v4;
logic [19:0] t8 [0:7];
logic [7:0]  v8;
wire [17:0] pw = rt_pc[19:2];
wire idle_d2 = (pw >= 18'h131B3 && pw <= 18'h131B5) || (pw >= 18'h131CF && pw <= 18'h131D1) ||
               (pw >= 18'h131D5 && pw <= 18'h131D8);
wire idle_r2 = (pw >= 18'h1E21F && pw <= 18'h1E225) || (pw >= 18'h1E24A && pw <= 18'h1E24C);
wire win_d2 = (pw >= 18'hAD9 && pw <= 18'hADF) || (pw >= 18'h14A9 && pw <= 18'h14B1);
wire win_r2 = (pw >= 18'h1BD1A && pw <= 18'h1BD37) || (pw >= 18'h1BD43 && pw <= 18'h1BD56);
// the LRU lists' hits (entry 0 the most recent)
logic [3:0] h4;
logic [7:0] h8;
always_comb begin
  for (int i = 0; i < 4; i++) h4[i] = v4[i] && t4[i] == m_pg;
  for (int i = 0; i < 8; i++) h8[i] = v8[i] && t8[i] == m_pg;
end

always_comb begin
  case (word_idx)
    4'd0:  word_m = {8'hDC, 5'd0, ovf, game, report_seq};
    4'd1:  word_m = {c_fend, c_vbl};
    4'd2:  word_m = c_ret;
    4'd3:  word_m = c_idle;
    4'd4:  word_m = c_win;
    4'd5:  word_m = c_dtlb;
    4'd6:  word_m = c_itlb;
    4'd7:  word_m = c_utlb;
    4'd8:  word_m = c_acc;
    4'd9:  word_m = c_m4;
    4'd10: word_m = c_m8;
    default: word_m = c_dmw;
  endcase
end
always_ff @(posedge clk) begin
  if (active && ready && !valid && ch == 4'd2) word_q <= word_m;
    f_end_q <= f_end;
  vbl_q <= vblank_start;
  ev_q <= ev;
  evm_q <= ev_mmu;
  rq_v <= t_dreq && !t_dxlp;
  rq_pg <= t_daddr_pg;
  gq_v <= t_dxgo;
  gq_pg <= t_dxpa;
  if (!rst_n) begin
    tick <= '0; report_seq <= '0; ovf <= 1'b0;
    c_ret <= '0; c_idle <= '0; c_win <= '0; c_dtlb <= '0; c_itlb <= '0; c_utlb <= '0; c_acc <= '0;
    c_m4 <= '0; c_m8 <= '0; c_dmw <= '0; c_fend <= '0; c_vbl <= '0;
    in_idle <= 1'b0; in_win <= 1'b0;
    f_wr <= '0; f_rd <= '0; f_n <= '0; m_v <= 1'b0; v4 <= '0; v8 <= '0;
    active <= 1'b0; valid <= 1'b0; word_idx <= '0; ch <= '0;
  end else begin
    if (f_end_q) c_fend <= c_fend + 16'd1;
    if (vbl_q) c_vbl <= c_vbl + 16'd1;
    if (rt_valid) begin
      c_ret <= c_ret + 32'd1;
      in_idle <= (game == 2'd1 && idle_d2) || (game == 2'd2 && idle_r2);
      in_win <= (game == 2'd1 && win_d2) || (game == 2'd2 && win_r2);
    end
    if (in_idle) c_idle <= c_idle + 32'd1;
    if (in_win) c_win <= c_win + 32'd1;
    if (evm_q[0]) c_dtlb <= c_dtlb + 32'd1;
    if (evm_q[1]) c_itlb <= c_itlb + 32'd1;
    if (evm_q[4]) c_utlb <= c_utlb + 32'd1;
    if (ev_q[5]) c_dmw <= c_dmw + 32'd1;
    // the FIFO: push the page given, then the request; pop one a clock into the model
    begin : b_fifo
      logic [1:0] w;
      logic [2:0] n;
      w = f_wr; n = f_n;
      if (f_n != 3'd0) begin f_rd <= f_rd + 2'd1; n = n - 3'd1; end
      if (gq_v) begin if (n != 3'd4) begin fq[w] <= gq_pg; w = w + 2'd1; n = n + 3'd1; end else ovf <= 1'b1; end
      if (rq_v) begin if (n != 3'd4) begin fq[w] <= rq_pg; w = w + 2'd1; n = n + 3'd1; end else ovf <= 1'b1; end
      f_wr <= w; f_n <= n;
    end
    m_v <= f_n != 3'd0;
    m_pg <= fq[f_rd];
    // the model: move to front (a hit at k: entries 1..k take their predecessor; a miss: all of them do)
    if (m_v) begin
      c_acc <= c_acc + 32'd1;
      if (h4 == 4'd0) c_m4 <= c_m4 + 32'd1;
      if (LRU8 && h8 == 8'd0) c_m8 <= c_m8 + 32'd1;
      t4[0] <= m_pg; v4[0] <= 1'b1;
      for (int i = 1; i < 4; i++) if ((h4 & ((4'd1 << i) - 4'd1)) == 4'd0) begin t4[i] <= t4[i-1]; v4[i] <= v4[i-1]; end
      if (LRU8) begin
        t8[0] <= m_pg; v8[0] <= 1'b1;
        for (int i = 1; i < 8; i++) if ((h8 & ((8'd1 << i) - 8'd1)) == 8'd0) begin t8[i] <= t8[i-1]; v8[i] <= v8[i-1]; end
      end
    end
    valid <= 1'b0;
    if (tick == TICK_W'(REPORT_CYCLES - 1)) begin
      tick <= '0;
      if (!active && ready) begin
        report_seq <= report_seq + 16'd1;
        word_idx <= '0; ch <= '0; active <= 1'b1;
      end
    end else tick <= tick + 1'b1;
    if (active && ready && !valid) begin
      valid <= 1'b1;
      case (ch)
        4'd0: data <= 8'h42;                       // B
        4'd1: data <= (word_idx < 4'd10) ? (8'h30 + {4'd0, word_idx}) : (8'h37 + {4'd0, word_idx});
        4'd2: data <= 8'h20;
        4'd11: data <= 8'h0D;
        4'd12: data <= 8'h0A;
        default: data <= (nibble < 4'd10) ? (8'h30 + {4'd0, nibble}) : (8'h37 + {4'd0, nibble});
      endcase
      if (ch == 4'd12) begin
        ch <= '0;
        if (word_idx == 4'd11) active <= 1'b0;
        else word_idx <= word_idx + 1'b1;
      end else ch <= ch + 1'b1;
    end
  end
end
always_comb begin
  nibble = 4'd0;
  if (ch >= 4'd3 && ch <= 4'd10)
    nibble = word_q[31 - 4*(ch - 3) -: 4];
end
m3_uart_tx #(.DIVISOR(DIVISOR)) u_boot_tx (
  .clk, .rst_n, .data, .valid, .ready, .tx(uart_tx));
endmodule
