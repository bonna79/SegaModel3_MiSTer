// SPDX-License-Identifier: GPL-3.0-or-later
//
// Sega Model 3 core for MiSTer FPGA
//
// This program is free software: you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation, either version 3 of the License, or (at your option)
// any later version. See LICENSE for the full text.
//
// NVRAM SAVE (M3_NVSAVE): the MRA's <nvram index="2"> written back by Main.
//
// The file is the one m3_loader's index 2 takes: bytes 0-0x1FFFF the backup
// RAM (SDRAM at BACKUP, 16-bit words in the loader's order), then 64 words of
// the 93C46 from byte 0x20000 (131,200 bytes in the MRA). Main reads it back
// (arcade_nvm_save) when the OSD opens after the core raised
// ioctl_upload_req, and on the OSD's "Save settings": an upload of index 2,
// one 16-bit word a strobe, the address rising by 2, with no wait (Main's
// spi_read does not look at ioctl_wait). So ioctl_din must follow
// ioctl_addr within a strobe's interval (several HPS register accesses, some
// tens of clk_sys clocks).
//
// The backup RAM is read through an SDRAM port that the build leaves idle
// (port 3, the geometry's VROM reader, not built when VROM is in DDR3), four
// words a request, into a ring of four lines kept up to three lines ahead of
// the address Main is on: Main reads in order, so the word it asks for is
// already here. The EEPROM is read through the 93C46's second read port
// (m3_93c46 DUMP).
//
// The request: a write to the backup RAM (the bus's writes on SDRAM port 0
// inside BACKUP's 128 KiB) or to the EEPROM sets dirty; req is dirty while no
// upload runs, so it rises after the first write since the last save and Main
// saves the next time the OSD opens. A save clears dirty when it starts.

module m3_nvsave #(
  parameter int          AW     = 25,
  parameter logic [26:0] BACKUP = 27'h620_0000
) (
  input  logic          clk,
  input  logic          rst,          // memory reset (PLL lock)

  // Main's upload, in clk_sys (Model3.sv's copies of hps_io's fields)
  input  logic          up,           // ioctl_upload with ioctl_index 2
  input  logic [26:0]   addr,         // ioctl_addr (bytes)
  output logic [15:0]   din,          // ioctl_din

  // SDRAM read port (4-word bursts, word-addressed)
  output logic          p_req,
  output logic [AW:1]   p_addr,
  input  logic          p_ack,
  input  logic [63:0]   p_dout,

  // the 93C46's dump port: q follows a by one clock
  output logic [5:0]    ee_a,
  input  logic [15:0]   ee_q,

  // writes that make the NVRAM dirty (one-clock pulses)
  input  logic          bk_wr,
  input  logic          ee_wr,
  output logic          req           // ioctl_upload_req (a level; hps_io takes its rising edge)
);
  wire  [16:0] w    = addr[17:1];     // the word Main is on
  wire         w_ee = w[16];          // 0x10000 and up: the EEPROM
  wire  [13:0] cur  = w[15:2];        // its line

  logic        up_d;
  // the ring in MLAB (no M10K left in the 480i build, and in registers it took some 200 ALMs with its read mux):
  // each slot the four words and the line's number, written at the acknowledge, read at Main's line
  (* ramstyle = "MLAB, no_rw_check" *) logic [77:0] slot [4];
  logic [3:0]  val;
  logic [3:0]  rv;                    // slot i holds line i from the refresh (the save's start keeps lines 0-3)
  logic [14:0] nf;                    // next line to fetch in a save (14: past the end)
  logic [1:0]  f_s;
  logic [13:0] f_t;
  logic        f_sv;                  // the request in flight is the save's (not the refresh's)
  logic        gap;                   // a clock between an acknowledge and the next request (as r3d_vrom_rd)
  logic        dirty;
  // between saves, lines 0-3 are read again every 4,096 clocks or so (about 30 us at 140 MHz), one at a time, so that the save's first words
  // are here before Main asks for them (its first read comes two HPS commands after the upload starts)
  logic [11:0] r_cnt;
  logic [1:0]  r_ln;

  // a save's fetch: in order, up to three lines past Main's
  wire [14:0] lim  = {1'b0, cur} + 15'd3;
  wire        f_go = up && up_d && !p_req && !gap && !nf[14] && (nf <= lim);
  wire        r_go = !up && !p_req && !gap && (r_cnt == 12'd0);

  always_ff @(posedge clk) begin
    if (rst) begin
      up_d <= 1'b0; p_req <= 1'b0; val <= '0; nf <= '0; dirty <= 1'b0; req <= 1'b0;
      r_cnt <= '0; r_ln <= '0; gap <= 1'b0; rv <= '0;
    end else begin
      up_d <= up;
      gap  <= 1'b0;
      if (bk_wr || ee_wr) dirty <= 1'b1;
      if (up && !up_d) begin
        // a save starts: lines 0-3 kept if the refresh holds them all, else from line 0
        dirty <= 1'b0;
        if (val == 4'b1111 && rv == 4'b1111) nf <= 15'd4;
        else begin nf <= '0; val <= '0; end
      end
      if (r_cnt != 12'd0) r_cnt <= r_cnt - 12'd1;
      if (f_go || r_go) begin
        p_req  <= 1'b1;
        p_addr <= AW'(BACKUP[26:1]) + AW'({f_go ? nf[13:0] : {12'd0, r_ln}, 2'b00});
        f_s    <= f_go ? nf[1:0] : r_ln;
        f_t    <= f_go ? nf[13:0] : {12'd0, r_ln};
        f_sv   <= f_go;
        if (r_go) begin r_ln <= r_ln + 2'd1; r_cnt <= 12'hfff; end
      end else if (p_req && p_ack) begin
        p_req <= 1'b0; gap <= 1'b1;
        slot[f_s] <= {f_t, p_dout}; rv[f_s] <= !f_sv;
        if (!(up && !up_d)) val[f_s] <= 1'b1;
        if (f_sv && up && up_d) nf <= nf + 15'd1;
      end
      req <= dirty && !up;
    end
  end

  // the word: registered (Main's next read is many clocks away)
  wire [1:0]  rs = cur[1:0];
  wire [77:0] sl  = slot[rs];
  wire        hit = val[rs] && (sl[77:64] == cur);
  wire [63:0] ln  = sl[63:0];
  // clock 1: ee_a and the backup word; clock 2: ee_q; clock 3: din (bw holds while the address does)
  logic [1:0]  w_ee_d;
  logic [15:0] bw;
  always_ff @(posedge clk) begin
    ee_a   <= w[5:0];
    w_ee_d <= {w_ee_d[0], w_ee};
    bw     <= !hit ? 16'h0000 : ln[{w[1:0], 4'd0} +: 16];
    din    <= w_ee_d[1] ? ee_q : bw;
  end
endmodule
