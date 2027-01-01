// SPDX-License-Identifier: GPL-3.0-or-later
//
// Sega Model 2 core for MiSTer FPGA
// Copyright (C) 2026 alphanu1
//
// This program is free software: you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation, either version 3 of the License, or (at your option)
// any later version. See LICENSE for the full text.
//
// Single-chip 16-bit SDR SDRAM controller with a per-master round-robin
// arbiter, for the port map in docs/00-decisions.md D8 -- and, with DUAL
// (R891), the MiSTer 128 MB module's two chips on one chip-select line.
//
// THE 128 MB MODULE (R891), from MiSTer-devel/PSX_MiSTer rtl/sdram.sv, a
// working core for it (GPL-3.0-or-later; the scheme is followed, no code is
// copied): SDRAM_nCS selects the lower chip and, inverted on the module, the
// upper (PSX: `SDRAM_nCS = chip`, chip = byte address bit 26); each chip's
// DQML/DQMH are wired to A11/A12, so the byte mask travels on A[12:11] in the
// column phase (PSX: `{SDRAM_DQMH,SDRAM_DQML} = SDRAM_A[12:11]`, the CAS word
// {~be, ...}); both chips are brought up and refreshed (PSX: REFRESH to chip
// 0, then chip 1, each interval). R18/R19's eleventh column bit put a column
// bit on A11 -- the module's DQM -- which is why it aliased.
//
// PROVENANCE
//
// The state machine follows meathax's System 32 controller
// (third_party/s32/rtl/mem/sdram.sv, GPL-3.0, so licence-compatible per D7).
// That is deliberate. It encodes two hazards that were found the hard way and
// are invisible from a datasheet:
//
//   - Requests must be latched on the REQUEST RISING EDGE, not sampled as a
//     level qualified by !pend && !ack. The level-sampled version has a
//     one-cycle drop window: a requester that issues its next request in
//     direct response to an ack presents a pulse whose first cycle is blocked
//     by the still-clearing pend and whose second by the stretched ack. The
//     transaction vanishes and the port hangs forever. Which transactions hit
//     the window depends on arbitration history, so it appears as "adding an
//     unrelated master broke the CPU".
//
//   - Completion must clear pend on the ack RISING EDGE and must do so BEFORE
//     the new-request latch in the same process, so a chained request landing
//     on the very edge that clears pend wins rather than vanishing.
//
// Reimplementing from scratch would have meant rediscovering both.
//
// WHAT IS DIFFERENT HERE
//
//   - Ports are a generic array rather than six copy-pasted blocks. Six
//     near-identical hand-written port blocks is six chances to transpose an
//     index, and the arbiter becomes a loop instead of a priority ladder
//     repeated once per rotation position.
//   - Any port may write. D8 puts V60 work RAM in external memory, so p0
//     needs a write path; s32's read ports are read-only because all of its
//     RAM is internal.
//   - DQ is split into dq_i/dq_o/dq_oe. The tri-state lives at the top level
//     where the physical pin is, which keeps this module and the device model
//     straightforwardly simulatable.
//   - Timing is parameterised, in clock cycles, and the same numbers are
//     handed to sdram_model in simulation. Hardcoded cycle counts silently
//     stop being correct when the clock changes, and nothing catches it.
//   - dbg_req/dbg_grant are brought out for bw_monitor, so telemetry does not
//     have to reach inside the module.
//
// REQUEST CONTRACT
//
// One transaction per request RISING EDGE. The address, write data and byte
// enables are sampled on that edge. A request held high is serviced exactly
// once — a requester expecting re-service per ack from a held level will
// hang. Requesters must be single-outstanding.

`timescale 1ns/1ps

module m2_sdram #(
  // GEOMETRY. COL_BITS is the only free variable: the MiSTer SDRAM connector
  // gives 13 address pins and 2 bank pins, so with 13 row bits the module size is
  // decided entirely by the column count.
  //
  //    9 -> 8192 x 512  x 4 =  32 MB   (the 32 MB modules)
  //   10 -> 8192 x 1024 x 4 =  64 MB
  //   11 -> 8192 x 2048 x 4 = 128 MB   NOT the MiSTer 128 MB module, which
  //                                    is two 64 MB chips: COL_BITS 10 and
  //                                    DUAL (R891; R19 measured 11 aliasing)
  //
  // Column bits map to A0..A9 then A11, A12 -- SKIPPING A10, which is the
  // auto-precharge flag. That is why ten column bits taken as [10:1] aliases:
  // it puts a column bit where the precharge flag lives. See the note below.
  parameter int unsigned COL_BITS = 9,
  parameter int unsigned ROW_BITS = 13,
  parameter int unsigned BA_BITS  = 2,
  parameter int unsigned NP = 5,      // read/write ports, see D8

  // Device timing, in clk cycles. Defaults suit -7E parts around 100 MHz.
  parameter int unsigned T_RCD  = 2,
  parameter int unsigned T_RP   = 2,
  parameter int unsigned T_RC   = 7,
  parameter int unsigned T_RAS  = 5,
  parameter int unsigned T_WR   = 2,
  // WRT: S_WRRC waits T_WR only, not max(T_WR, T_RAS - T_RCD): every PRECHARGE checks tRAS itself (bank_pre_ok's
  // ras_ok, the refresh's !ras_any), so a write's own wait is its write recovery. 0: as it was
  parameter bit          WRT    = 1'b0,
  // EAK: a write's acknowledge from S_WR's last column, a clock before S_WRRC's first (its words are all taken). 0: as it was
  parameter bit          EAK    = 1'b0,
  // RFD: refreshes that may be owed while the controller has work; one is served when it is quiet, or at
  // once when RFD are owed. 0: each refresh as soon as S_IDLE is reached, as it was
  parameter int unsigned RFD    = 0,
  // WTA: a write may be taken WTA clocks after the last READ was issued (2 or more; its WRITE then reaches the
  // pins WTA + 2 clocks after that READ, CL + 1 + (WTA - 2) after its word), not once every read tag has drained (the
  // capture side's depth). 0: pipe_busy as it was
  parameter int unsigned WTA    = 0,
  parameter int unsigned CL     = 2,

  // Refresh cadence. 8192 rows per 64 ms is one per 781 cycles at 100 MHz;
  // the margin below that absorbs a transfer in flight when the timer fires.
  parameter int unsigned T_REFI = 700,

  // Power-up delay. JEDEC wants >100 us of NOP before the first command.
  parameter int unsigned INIT_NOP = 10000,

  // Ack hold. Requesters on a slower synchronous clock must see exactly one
  // rising edge with ack high, so this is 2 for a clk/2 requester.
  parameter int unsigned ACK_HOLD = 2,

  // R574: A PRIORITY CLASS AHEAD OF THE ROUND-ROBIN. Ports set in PRI are
  // granted before the rotation, unless ports outside it are waiting and PRI
  // has already taken PRI_CAP grants in a row -- then one round-robin grant
  // goes through, so nothing starves. Default none: the controller exactly as
  // it was. PRI_CAP must be at least 1.
  parameter logic [NP-1:0] PRI     = '0,
  parameter int unsigned   PRI_CAP = 2,
  // R822: PORTS GRANTED FIRST WITHIN THE CLASS. The class grants its lowest
  // set port; a port in PRI_TOP (and in PRI) goes ahead of every other class
  // member. 0 leaves the class exactly as it was.
  parameter logic [NP-1:0] PRI_TOP = '0,
  // R877: AGE ESCALATION. A port in AGE that has been ready (pending, not in
  // flight) for AGE_T cycles is taken into the class AND to its top until it
  // is granted -- a bounded wait for a blocking requester outside the class
  // (the 2A sound board's 68000, slot fills and DSP) without moving it ahead
  // of the class the rest of the time. The aged bits are registers, so the
  // class masks stay register AND register: no logic level is added to the
  // select. Default none: the controller exactly as it was.
  parameter logic [NP-1:0] AGE     = '0,
  parameter int unsigned   AGE_T   = 48,
  // R891: THE MiSTer 128 MB MODULE -- TWO 64 MB CHIPS ON ONE CHIP-SELECT LINE.
  // The module puts SDRAM_nCS on the first chip and its inverse on the second
  // (the scheme MiSTer-devel/PSX_MiSTer's rtl/sdram.sv drives: `SDRAM_nCS =
  // chip`, chip = byte address bit 26). DUAL = 1 adds a top word-address bit
  // (AW + 1) that drives sd_cs_n per transaction: 0 the lower 64 MB, 1 the
  // upper. Each chip has its own four banks, so the row state is kept for
  // eight; both chips are brought up (each step of the bring-up goes to chip
  // 0, then a cycle later to chip 1) and both are refreshed (precharge-all and
  // REFRESH to chip 0, then to chip 1, every T_REFI). Below 64 MB nothing
  // moves: the address decode is the single chip's with a 0 above it, so a
  // 64 MB module (one chip; the chip-1 commands are deselects to it) runs as
  // before. 0: the controller exactly as it was.
  parameter bit            DUAL      = 1'b0,
  // (Model 3, area130) WITH DUAL: EVERY ADDRESS ON THE SECOND CHIP. 1 when every port's and the write port's
  // addresses are in the upper 64 MB (the chip bit always set, as the second SDRAM's work RAM is): the chip bit of
  // the row state's index is taken as 1, so only chip 1's four banks keep row state and chip 0's are not built.
  // Both chips are still brought up and refreshed as above; the commands are the same, clock for clock, for every
  // such address (checked in simulation). 0: the controller exactly as it was.
  parameter bit            DCHIP1    = 1'b0,
  // R891: THE BYTE MASK ON A12:A11 DURING THE COLUMN PHASE. On these modules
  // the chips' DQML/DQMH are wired to A11/A12, not to the connector's DQM pins
  // (R82, R871: the board dropped every byte enable). A WRITE carries ~be on
  // A[12:11], a READ 00; the top level drives the DQM pins from A[12:11] too,
  // so a module wired either way sees the mask. Needs COL_BITS <= 10 (A11 free
  // in the column phase). 0: as it was (the mask on sd_dqm only).
  parameter bit            MASK_ON_A = 1'b0,
  // WRITE BURSTS (Model 3, sim/system/notes.md "posted writes"). A port set in
  // WB writes two columns a request, or eight with p_long, from one ACTIVATE
  // and one dispatch. Column 0 is p_din / p_be, latched with the request as
  // for any write; column k + 1's word and mask are read from wb_din / wb_be
  // while S_WR issues column k (wb_col = k + 1), so the requester keeps the
  // words and presents the one wb_col names. The address must not cross a row
  // (two columns: 32-bit aligned; eight: 16-byte aligned). Default none: the
  // controller exactly as it was.
  parameter logic [NP-1:0] WB        = '0,
  // BANK HASH (Model 3, study R107). With BXOR the bank bits of every address are XORed with two
  // row bits (the byte address's bits 13:12 on the module's 10-column rows) as the request is
  // latched, the write port's too, so each region is spread over the four banks of its chip and
  // a line and its cast-out victim (same index bits 11:5) usually fall in different banks. It is
  // a permutation of the device's words, the same for every port, so the memory reads back as
  // written; only a model that pokes the device's array directly must apply it too (the bench's
  // sdram_dev, bxor). Needs ROW_BITS >= 3. 0: the controller exactly as it was.
  parameter bit            BXOR      = 1'b0,
  // BXC: with DUAL, the chip bit XORed with row bit 3 as well (in bhash, so every port and the write
  // port see one permutation): a region on one chip uses both chips' eight banks. 0: as before
  parameter bit            BXC       = 1'b0,
  // CSW: with DUAL, the chip bit inverted for every address whose bits 25:20 (byte address, COL_BITS 10) are
  // CSW_W: the two 1 MiB windows of that pattern trade chips (in bhash: every port and the write port). 0: as before
  parameter bit            CSW       = 1'b0,
  parameter logic [5:0]    CSW_W     = 6'h2C,
  // SIXTEEN-COLUMN LINE READS (Model 3, study R107). A port set in L16 (and in WB) reads sixteen
  // columns on p_long instead of eight, from one dispatch, wrapping inside its 16-column line from
  // the address given (rd_wrap): four-word groups arrive on p_lo three times, the last with p_ack.
  // Default none: the controller exactly as it was.
  parameter logic [NP-1:0] L16       = '0,
  // PAIRS (Model 3, study R107): a port in PAIR (and in L16 and WB) gets its sixteen-column read two
  // words at a time, on p_lo seven times and the last pair with p_ack, each pair in p_dout[31:0] as
  // soon as its second word is in, so the first 32-bit word arrives two clocks sooner. Default none.
  parameter logic [NP-1:0] PAIR      = '0,
  // PAIR WRITES: a port in PW2 (and in WB; one port at most) sets p_pw2 with an eight-column write (p_long) to
  // have the same eight columns written again, in the same transaction, at its address XOR PW2_X: after the first burst's
  // last column xfer_addr's row / bank / chip bits take that XOR and its column goes back to the burst's start, S_DISPATCH
  // decides the row as for any transaction, and S_WR writes the columns again (wb_col goes on 9-15: the requester's select
  // reads its low three bits). One acknowledge, after the second burst. The second target is in another bank (PW2_X must
  // change it: the first's tWR is not waited for; checked in simulation). Default none: the controller exactly as it was.
  parameter logic [NP-1:0] PW2       = '0,
  // (pwx) the second target is the first XOR PW2_X (a word address; above the column bits): the requester's
  // two addresses always differ by it
  parameter logic [31:0]   PW2_X     = 32'h0,
  // FAST DISPATCH (Model 3, study R112): port 0's read goes from its request straight to S_DISPATCH, in the
  // clock the request rises, when the controller is empty (S_IDLE, no port pending, nothing selected or
  // handed off, no refresh or loader write waiting). It is the transaction the arbiter would grant two
  // clocks later; nothing else is waiting, so no other port is passed. 0: the controller exactly as it was.
  parameter bit            FDSP      = 1'b0,
  // READ FROM DISPATCH (Model 3, study R112): a read whose row is open issues its first READ from
  // S_DISPATCH instead of a clock later from S_RD. 0: the controller exactly as it was.
  parameter bit            HITRD     = 1'b0,
  // PRECHARGE AND ACTIVATE FROM DISPATCH (Model 3, the memory-latency work). S_DISPATCH issues the ACTIVATE of a
  // closed bank itself, and the PRECHARGE of a bank open on another row when that bank may be precharged
  // (bank_pre_ok, S_MISS's own test), instead of handing each to S_ACT / S_MISS a clock later: one clock on every
  // transaction whose row is not open. S_MISS is still where a PRECHARGE waits for tRAS or for read data in
  // flight. 0: the controller exactly as it was.
  parameter bit            DSPC      = 1'b0,
  // HITRD'S READ GUARD LOADED A CLOCK LATER (Model 3, the memory-latency work). With HITRD the READ issued from
  // S_DISPATCH loaded that bank's read guard (rd_bank_cnt, rd_ok) there, behind the row comparator: 25 failing
  // endpoints at 140 MHz. HRL 1 notes the READ and its bank in four registers (hr_q, hr_b) and loads the guard the
  // clock after with the count one less; bank_pre_ok also reads hr_q for that one clock, so the permission to
  // PRECHARGE is the same in every clock (checked in the bench against the old load). 0: loaded in S_DISPATCH.
  parameter bit            HRL       = 1'b0,
  // BLC (Model 3, sdb): with DSPC, the bank registers S_DISPATCH writes (bank_open, ras_cnt, ras_ok) take their bank's
  // own row compare, not row_hit (below). The same values every clock. 0: through row_hit as before.
  parameter bit            BLC       = 1'b1,
  // SDC (Model 3, sdc): S_DISPATCH's internal registers (state, xfer_addr, tag_v, rd_issued, wb_col, wait_cnt, the
  // READ's guard) decide on a row_hit of their own, row_hit_i, from each bank's own compare selected through fixed LUT
  // cells; the command registers (cmd, sd_ba, sd_a) keep row_hit. The same value (checked). 0: row_hit for both.
  // RH5: sd_a's S_DISPATCH write chosen by the row hit at one fixed cell a bit (see rh5 below). 0: as
  // it was (the second SDRAM's, m3_sdr2).
  parameter bit            RH5       = 1'b1,
  parameter bit            BHI       = 1'b1,   // (bhx) bhi's u_ai cells; 0: bhi = bh (the second controller)
  parameter bit            SDC       = 1'b1,
  // THE DELIVERY'S WORD SELECT AFTER THE CAPTURE SLOTS (Model 3, the capture hop at 140 MHz). The arriving word is
  // written into cap[its index] at the same edge the delivery stage (dl_data) is loaded, so a clock later the four
  // slots hold what dl_data holds; DLSEL 1 forms the delivery from the slots and three select bits registered at
  // that edge, and p_dout's registers load it in the clock they loaded dl_data: the same data at the same edges.
  // dq_r then reaches four registers a bit, all straight (cap[0..3]), instead of six with a LUT in front of two
  // (dl_data's word select: the registers that kept the capture clock's transfer into clk failing after sites).
  // dl_data's 64 registers have no reader left and go; cap[3], which nothing read before, stays. Holds for the
  // burst lengths the controller issues (1, 2, 4, 8, 16 words and pair reads ending on an odd word: checked in
  // the bench against dl_data in every delivery). 0: dl_data.
  parameter bit            DLSEL     = 1'b0,
  // ONE READ REGISTER FOR SEVERAL PORTS (Model 3, the bridges pass). The ports set in SHD get their p_dout
  // from one 64-bit register, loaded with every delivery, instead of one register each. Only for a port
  // that takes p_dout in the cycles its p_lo or p_ack is high and never after (the delivery and its strobe
  // leave the stage together, one delivery a clock), and with ACK_HOLD 1, so p_ack is one clock. Between
  // its strobes such a port's p_dout shows other ports' words. Default none: the controller as it was.
  parameter logic [NP-1:0] SHD       = '0,
  // sys140 (D-81): CAPCLK 1 clocks dq_r, the DQ pins' input register, from clk_cap: clk_sys's rate at a phase of its
  // own, so the read capture moves without moving the pin clock that times the commands and the write data. The
  // capture logic still reads dq_r at clk's next edge (cap, dl_data), so no clock is added: from dq_r's edge
  // (clk_cap, at d after clk's) to that edge is T - d, a timed path between two outputs of one PLL. 0: clk.
  parameter bit            CAPCLK    = 1'b0,
  // sys140: CAPPIPE 1 puts one more register (clk_cap) after dq_r, so the word crosses from the I/O cells to the
  // capture logic in two hops (at 140 MHz dq_r -> cap / dl_data was -1.1 to -2.2 ns with the I/O cell's clock
  // arriving 1.6 ns late), and every capture depth one clock deeper: rd_lat_sel's CL + n is then CL + n + 1
  // inside, the same pin timing (the bench's device answers when it did)
  parameter bit            CAPPIPE   = 1'b0,
  // sys140: XLAT clocks of register stage outside this module between its pin outputs and the pins (m3_sdr_opipe):
  // every command and write reaches the device that much later, so the read capture is that much deeper too
  parameter int unsigned   XLAT      = 0,
  // sys140: with CAPCLK and CAPPIPE, CAPX more registers on clk_cap between the I/O cells and dq_r (each a clock of
  // read latency, counted in the capture depth): the word crosses from the pins to the capture logic in CAPX + 2
  // hops (t3_s1: the second SDRAM's two hops were 0.3 ns short between them, its controller 10 ns from its pins)
  parameter int unsigned   CAPX      = 0
) (
  input  logic                 clk,
  input  logic                 clk_cap,      // CAPCLK: dq_r's clock (unused without it)
  input  logic                 rst_n,
  output logic                 ready,

  // Read capture depth. **0 IS CL+3, NOT CL+2**, and the ordering is that way
  // round on purpose: an unconnected port reads as zero, and zero has to be the
  // value that matches sdram_model, so forgetting to wire it degrades to
  // "works" rather than to "every burst arrives one word late".
  //
  // It was the other way round for one commit and tb_m1_boot, which does not
  // wire this port and is built with -Wno-PINMISSING, silently got the hardware
  // phase against the simulation model. The V60 halted after a single
  // instruction and the trace read "0 distinct addresses" — a testbench
  // reporting a clean absence of the thing it was measuring.
  //
  //   0 -> CL+3  (sdram_model, and the safe default)
  //   1 -> CL+2  (the board: its device is clocked on the inverse of clk_sys)
  //   2 -> CL+4
  //   3 -> CL+5
  input  logic [2:0]           rd_lat_sel,

  // SDRAM device
  output logic                 sd_cke,
  output logic                 sd_cs_n,
  output logic                 sd_ras_n,
  output logic                 sd_cas_n,
  output logic                 sd_we_n,
  output logic [1:0]           sd_ba,
  output logic [12:0]          sd_a,
  output logic [1:0]           sd_dqm,
  output logic [15:0]          sd_dq_o,
  output logic                 sd_dq_oe,
  input  logic [15:0]          sd_dq_i,

  // ROM download. Highest priority while it is active; game logic is held in
  // reset during download, so starving the other ports costs nothing.
  input  logic                 wr_req,
  input  logic [AW:1]          wr_addr,
  input  logic [15:0]          wr_din,
  input  logic [1:0]           wr_be,
  output logic                 wr_ack,

  // Masters. Word-addressed; a burst port's address must be burst-aligned.
  input  logic [NP-1:0]        p_req,
  input  logic [NP-1:0]        p_we,
  input  logic [NP-1:0][AW:1]  p_addr,
  input  logic [NP-1:0][15:0]  p_din,
  input  logic [NP-1:0][1:0]   p_be,
  output logic [NP-1:0][63:0]  p_dout,
  output logic [NP-1:0]        p_ack,
  // R787: EIGHT-WORD READS. A port with p_long set (quasi-static, sampled as
  // its request is arbitrated) bursts eight words instead of blen()'s length.
  // The first four are delivered on p_dout with a one-cycle p_lo -- no ack --
  // and the last four replace them with p_ack, as any burst ends. Only the
  // texel cache's miss ports use it (Model2.sv); tie to 0 elsewhere.
  input  logic [NP-1:0]        p_long,
  input  logic [NP-1:0]        p_pw2,        // PW2: a pair write, sampled with the request
  output logic [NP-1:0]        p_lo,
  // WB ports' write data, column by column (above)
  output logic [3:0]           wb_col,
  // (wbx) wb_col again for the masters' word selects: x0 for port 0's, x1 for r3d_mem's (left open elsewhere)
  output logic [3:0]           wb_col_x0,
  output logic [3:0]           wb_col_x1,
  input  logic [15:0]          wb_din,
  input  logic [1:0]           wb_be,

  // Telemetry taps for bw_monitor. `dbg_req` is the latched pending state
  // rather than the raw input, because demand is "asking and not yet served",
  // which a one-cycle request pulse would not show.
  output logic [NP-1:0]        dbg_req,
  output logic [NP-1:0]        dbg_grant
`ifdef M3_R3B
  // (Model 3, study R144) the transfer's port, so the system can give each write-burst port's columns
  , output logic [$clog2(NP+1)-1:0] wb_grant
`endif
);

  // Burst length per port, in 16-bit words. D8: p1 is tile character fetch and
  // p2 is polygon/TGP data, both of which are consumed in runs, so they burst.
  // The rest are single-word random access.
  //
  // p3 is the coprocessor's read-only regions — copro_data and the math tables.
  // A coprocessor fetch is one 32-bit word, so it needs TWO 16-bit words, and
  // only 1 and 4 are available: the capture below assembles the non-single case
  // from cap[2], cap[1], cap[0], so a length of 2 would take two of those from
  // stale slots. So it bursts 4 and the requester picks its half — see
  // m1_integrated, which aligns the address down and selects on bit 1.
  // PORT 0 BURSTS FOUR TOO. It used to return a single word, and a single-word
  // read carries A10 -- auto-precharge -- on its FIRST command, because the
  // first word is also the last. The row therefore closes tRCD+1 cycles after
  // it was activated, which is inside tRAS on a real device and tolerated by a
  // behavioural model. Ports 1 to 3 burst four and issue the precharge on the
  // fourth, comfortably clear of it.
  //
  // That is the asymmetry the board showed: the tilemap copy engine and the
  // character fetch read correctly on ports 2 and 3 while the CPU on port 0
  // read zero from the same SDRAM, at every capture depth the OSD offers.
  //
  // A 64-bit p_dout holds four words, so the CPU's 32-bit access now takes ONE
  // transaction instead of two -- which also removes the held-acknowledge
  // hazard of study R32 rather than working around it.
  function automatic logic [3:0] blen(input int unsigned p);
    case (p)
      // ALL FOUR PORTS BURST FOUR. Port 4 joined them for the read-back sweep,
      // which folds four words per request; and a single-word read auto-
      // precharges on its first command, which R33 records.
      // Port 5 is the sound board's 68000 fetching its program ROM, and it
      // joins them for the same reason rather than taking the single-word
      // path: a single-word read auto-precharges on its first command (R33),
      // and a four-word burst also gives the 68000's sequential fetch three
      // free words out of every four.
      // 6 and 7 are the MULTIPCMs' sample fetches; a voice reads
      // consecutive bytes, so four words at a time gives it seven of
      // every eight without a second request.
      0, 1, 2, 3, 4, 5, 6, 7: blen = 4'd4;
      // 8 AND 9 BURST FOUR BECAUSE EVERY PORT MUST BURST THE SAME, AND THAT IS
      // A CONSTRAINT OF THIS CONTROLLER, NOT A PREFERENCE.
      //
      // The TGP wants a PAIR -- its word is 32 bits and this memory's is 16, so
      // one lookup is two SDRAM words and the other two are thrown away. Two
      // was tried, and it corrupted OTHER PORTS' data.
      //
      // `rd_total` is a single global register (see the read-issue block). A
      // transaction that is granted while another is still issuing overwrites
      // its burst length, and `tag_last` is then computed against the wrong
      // count: the earlier transaction completes early and is composed from
      // however many words had arrived. Port 0 -- the i960 -- came back with
      // two of its four words and zeros above them. Nothing in this controller
      // detects it and nothing bounds which port is hit.
      //
      // Every port bursting four makes rd_total invariant, so the defect cannot
      // fire. It is a real defect and it is recorded (R108) rather than fixed
      // here, because fixing it means reworking the issue sequencing and this
      // change is on the path to first light for the coprocessor. **Adding a
      // port with a different burst length reintroduces silent cross-port
      // corruption.** The cost of uniformity is two wasted words per TGP
      // lookup on a port that blocks on every one of them anyway.
      // 10 IS THE GEOMETRIZER'S DISPLAY-LIST WALK, and it bursts four for the
      // same reason 8 and 9 do: every port must burst the same or the read tag
      // stream desynchronises and OTHER ports get corrupt data (R108). The walk
      // reads one dword at a time and discards the other pair, which is the
      // same bargain the TGP already makes.
      // R290: TEN AGAIN -- the texel fetch shares port 3 rather than adding an
      // eleventh. The case arm stays because the cost of listing a port that
      // does not exist is nothing and the cost of forgetting one is silent
      // cross-port corruption.
      // 10 IS THE TEXEL FETCH (R275), and it bursts four because EVERY PORT
      // MUST. This case list ended at 9 with `default: blen = 1`, so adding a
      // port would have given it a one-word burst -- and the paragraph above
      // says exactly what that does: `rd_total` is one global register, a
      // transaction granted while another is issuing overwrites it, and the
      // EARLIER one completes early with zeros above the words that arrived.
      // Not on the new port: on whichever port was mid-transaction. Silent
      // cross-port corruption, from a line nobody would have looked at.
      // R329: 8 AND 9 BURST TWO, WHICH IS WHAT THEY ACTUALLY CONSUME.
      //
      // Both take 32 bits -- Model2.sv's `tgp_tbl_rdata_r <= p_dout[8][31:0]`
      // and `tgp_dat_rdata_r <= p_dout[9][31:0]` -- so words 2 and 3 were
      // fetched and thrown away on every lookup. A row-hit read costs
      // S_IDLE + S_SEL + S_DISPATCH (3) + one CAS per word + cap_depth (6), so
      // this takes 13 cycles to 11: 15% off a read the COPROCESSOR BLOCKS ON,
      // and two CAS slots per lookup handed back to every other master.
      //
      // THE UNIFORMITY RULE ABOVE IS STALE, and this is the evidence. The
      // defect it guards against is `rd_total` being overwritten by a
      // transaction granted while another is still issuing. `rd_total` is
      // written at exactly two places, BOTH INSIDE S_IDLE, and the FSM does not
      // return to S_IDLE until `rd_issued + 1 == rd_total`. It cannot be in
      // S_IDLE and S_RD at once, so nothing can be granted mid-burst and the
      // window is structurally closed. R296 tried this and the 3,407 bench
      // failures were all on words 2 and 3 OF PORTS 8 AND 9 -- the bench's own
      // burst_of() mirror still saying four -- with NO OTHER PORT AFFECTED,
      // which is the cross-port corruption the rule exists to prevent.
      //
      // Alignment is not a constraint here: S_RD issues one C_READ per cycle
      // and walks the column itself, so the device is in BL=1 and there is no
      // burst boundary to align to. Port 9's odd `tgp_dat_half_r` start is
      // fine -- it gets {addr, addr+1}, which is what it asked for.
      //
      // 10 IS THE TEXEL FETCH AND KEEPS FOUR: `tex_m_data = p_dout[10]` uses
      // all 64 bits, one cache line, eight texels.
      8, 9:  blen = 4'd2;
      // R789: 11 AND 12 ARE THE TEXEL CACHE'S THIRD AND FOURTH MISS PORTS --
      // one line each, four words, as 10 and 2 are. The default arm below
      // would read them ONE word.
      10, 11, 12: blen = 4'd4;
      default: blen = 4'd1;
    endcase
  endfunction

  localparam int unsigned WRRC_N = WRT ? T_WR : ((T_WR > T_RAS - T_RCD) ? T_WR : T_RAS - T_RCD);   // (wrt) S_WRRC's count
  localparam logic [3:0] C_NOP   = 4'b0111;   // {cs,ras,cas,we}
  localparam logic [3:0] C_ACT   = 4'b0011;
  localparam logic [3:0] C_READ  = 4'b0101;
  localparam logic [3:0] C_WRITE = 4'b0100;
  localparam logic [3:0] C_PRE   = 4'b0010;
  localparam logic [3:0] C_REF   = 4'b0001;
  localparam logic [3:0] C_MRS   = 4'b0000;

  // Round trip from the edge that issues a READ to the edge that can read the
  // captured word, counted term by term rather than guessed:
  //
  //   +1  cmd is registered, so the device sees the command one edge later
  //   +CL the device presents data CL edges after it samples the command
  //   +1  dq_i is registered into dq_r, which is what puts the pin-to-register
  //       path in the input IOE instead of in a core timing arc
  //   +1  the capture logic reads dq_r, which is a register output
  //
  // CL+3. The first version of this said CL+2 — the outbound register was
  // counted and the capture read was not — and every read returned zero.
  // This off-by-one has now cost the project six debugging sessions across
  // four modules, which is why it is spelled out instead of asserted.
  //
  // THAT DERIVATION IS AGAINST sdram_model, AND THE BOARD DISAGREES.
  //
  // The model samples commands and presents data on the same clock edge the
  // controller uses. The board does not: SDRAM_CLK is the inverse of clk_sys,
  // so the device samples and drives half a period away, and the model's own
  // header says that forwarded-clock phase is "deliberately not modelled
  // here". Every term above is right and the total is still a simulation
  // figure.
  //
  // Measured on hardware: the assembled line came back shifted right by one
  // 16-bit word — the controller tagged the burst's word 1 as word 0. The
  // V60's reset vector read FE104E where the ROM holds 4EF3D6, which is
  // exactly bits [39:16] of the same burst. It hid for a session because the
  // only other address fetched is word 0, where the ROM is 000d 000d 000d
  // 000d and a one-word shift is invisible.
  //
  // So the capture point is selectable at run time rather than guessed one
  // Quartus build at a time. `rd_lat_sel` picks CL+2 through CL+5; the
  // pipeline is always the longest of those and the tag is injected at the
  // chosen depth. Simulation ties it to 1 and keeps CL+3, so every existing
  // harness measures what it always measured.
  localparam int unsigned XP         = (CAPPIPE ? 1 : 0) + XLAT + CAPX;   // sys140: the extra capture registers, the output stages
  localparam int unsigned RD_LAT     = CL + 5 + XP;   // pipeline depth, the maximum
  localparam int unsigned RD_LAT_DEF = CL + 4 + XP;   // what the board wants

  // Which stage the tag is injected at, so it reaches slot 0 after that many
  // cycles. Registered off the selector to keep a slow OSD bit out of the
  // command path.
  logic [3:0] cap_depth;
  // Synchronous, like the command block below — see the note there. Mixing the two
  // disciplines on one reset net is what verilator's SYNCASYNCNET flags, and it is
  // a real smell rather than a nuisance: half the module would reset on a different
  // event from the other half.
  always_ff @(posedge clk) begin
    if (!rst_n) cap_depth <= 4'(RD_LAT_DEF);
    else case (rd_lat_sel)
      // INDEX n IS CL+n. The order used to be CL+2, CL+0, CL+1, CL+3, CL+4,
      // CL+5 -- chosen so that an unconnected selector landed on the value the
      // board wanted -- and that made the calibration sweep's pass mask
      // MEANINGLESS AS A SHAPE. A capture window is a contiguous run of depths
      // that work, and finding its centre is the whole point of sweeping it;
      // you cannot do that when bit 1 is two cycles from bit 0 and bit 2 is
      // back between them.
      //
      // The default now comes from the calibration rather than from index 0.
      3'd0:    cap_depth <= 4'(CL + 0 + XP);
      3'd1:    cap_depth <= 4'(CL + 1 + XP);
      3'd2:    cap_depth <= 4'(CL + 2 + XP);
      3'd3:    cap_depth <= 4'(CL + 3 + XP);
      3'd4:    cap_depth <= 4'(CL + 4 + XP);
      default: cap_depth <= 4'(CL + 5 + XP);
    endcase
  end

  localparam int unsigned WIDX = NP;          // write port's grant index

  // ADDRESS DECODE
  //
  // A 32 MB module is 8192 rows x 512 columns x 4 banks of 16-bit words, so
  // 13 + 9 + 2 = 24 bits, which is exactly the [AW:1] word address the ports
  // supply. Column is therefore NINE bits.
  //
  // s32's controller takes the column from [10:1] — ten bits — which with 13
  // row bits and 2 bank bits needs 25 address bits and so overlaps bit 10
  // between row and column. Copying that here would have aliased every
  // address pair differing only in bit 10 onto one location, which reads as
  // sporadic data corruption rather than as an address fault.
  // Word-address width implied by the geometry: bank + row + column.
  // R891: plus the chip bit on a dual-chip module, at the TOP, so the lower
  // 64 MB decode exactly as the single chip does.
  localparam int unsigned CHB = DUAL ? 1 : 0;              // chip-select bits
  localparam int unsigned AW  = CHB + BA_BITS + ROW_BITS + COL_BITS;
  localparam int unsigned NB  = 4 << CHB;                  // banks with row state
  localparam int unsigned BW  = 2 + CHB;                   // {chip, bank} index width
  initial begin
    if (MASK_ON_A && COL_BITS > 10)
      $error("m2_sdram: MASK_ON_A needs COL_BITS <= 10 -- A11 carries the mask, not a column bit");
    if (SHD != '0 && ACK_HOLD != 1)
      $error("m2_sdram: SHD needs ACK_HOLD 1 -- a held p_ack could see the next port's word");
  end

  // Column value placed on the address bus, skipping A10.
  function automatic logic [12:0] col_a(input logic [AW:1] a);
    logic [11:0] c;
    c = 12'(a[COL_BITS:1]);
    col_a       = '0;
    col_a[9:0]  = c[9:0];
    col_a[10]   = 1'b0;      // no auto-precharge: the row stays open
    col_a[11]   = c[10];
    col_a[12]   = c[11];
  endfunction

  logic [3:0]  cmd;
  // R891: on a dual-chip module the chip select is its own register, set with
  // each transaction (S_DISPATCH, ahead of its first command) and by each step
  // of the bring-up and the refresh. A NOP is a NOP or a deselect to both
  // chips whichever way it points, so it needs no reset.
  logic        cs_sel;
  assign {sd_ras_n, sd_cas_n, sd_we_n} = cmd[2:0];
  assign sd_cs_n = DUAL ? cs_sel : cmd[3];
  assign sd_cke = 1'b1;

  typedef enum logic [3:0] {
    S_INIT, S_IDLE, S_SEL, S_DISPATCH, S_MISS, S_PRE_XFER, S_ACT, S_RCD,
    S_RD, S_WR, S_WRRC, S_PRE_REF, S_REFW,
    S_PRE1, S_REF1                       // R891: the second chip's precharge-all and refresh
  } state_t;
  state_t state;

  // ---------------------------------------------------------------- mailbox
  // Metadata is captured with the request because arbitration may delay a
  // port long after the producer moved on to its next address.
  logic [NP-1:0]        pend;
  logic [NP-1:0][AW:1]  addr_p;
  logic [NP-1:0][15:0]  din_p;
  logic [NP-1:0][1:0]   be_p;
  logic [NP-1:0]        we_p;
  logic [NP-1:0]        long_p;   // R787: p_long, latched with the request as we_p is
  logic [NP-1:0]        pw2_p;    // p_pw2, the same
  localparam bit        PW2E = |PW2;
  // (pwx) PW2_X as the controller's address (bhash is linear but for CSW: BXOR, BXC)
  function automatic logic [AW:1] pw2xh();
    logic [AW:1] x;
    x = AW'(PW2_X);
    pw2xh = x;
    if (BXOR) pw2xh[AW-CHB:AW-CHB-1] = x[AW-CHB:AW-CHB-1] ^ x[COL_BITS+3:COL_BITS+2];
    if (BXC && DUAL) pw2xh[AW] = x[AW] ^ x[COL_BITS+4];
  endfunction
  localparam logic [AW:1] PW2_XH = pw2xh();
  logic                 wr_pend;
  logic [AW:1]          wr_addr_p;
  logic [15:0]          wr_din_p;
  logic [1:0]           wr_be_p;

  // R107: the bank hash (BXOR above): bank ^= row[2:1]
  function automatic logic [AW:1] bhash(input logic [AW:1] a);
    bhash = a;
    if (BXOR) bhash[AW-CHB:AW-CHB-1] = a[AW-CHB:AW-CHB-1] ^ a[COL_BITS+3:COL_BITS+2];
    if (BXC && DUAL) bhash[AW] = a[AW] ^ a[COL_BITS+4];   // (BXC)
    if (CSW && DUAL && a[AW-1:AW-6] == CSW_W) bhash[AW] = !bhash[AW];   // (CSW)
  endfunction

  logic [NP-1:0] req_d, ack_d;
  logic          wr_req_d, wr_ack_d;

  assign dbg_req = pend;

  int unsigned i;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      pend <= '0; wr_pend <= 1'b0;
      req_d <= '0; ack_d <= '0; wr_req_d <= 1'b0; wr_ack_d <= 1'b0;
      addr_p <= '0; din_p <= '0; be_p <= '0; we_p <= '0; long_p <= '0; pw2_p <= '0;
      wr_addr_p <= '0; wr_din_p <= '0; wr_be_p <= '0;
    end else begin
      req_d    <= p_req;
      ack_d    <= p_ack;
      wr_req_d <= wr_req;
      wr_ack_d <= wr_ack;

      // Completion first, so a request edge landing on the same edge that
      // clears pend overrides it below rather than vanishing. See the header.
      for (i = 0; i < NP; i = i + 1)
        if (p_ack[i] && !ack_d[i]) pend[i] <= 1'b0;
      if (wr_ack && !wr_ack_d) wr_pend <= 1'b0;

      for (i = 0; i < NP; i = i + 1) begin
        if (p_req[i] && !req_d[i]) begin
          pend[i]   <= 1'b1;
          addr_p[i] <= bhash(p_addr[i]);   // R107 (BXOR)
          din_p[i]  <= p_din[i];
          be_p[i]   <= p_be[i];
          we_p[i]   <= p_we[i];
          long_p[i] <= p_long[i];   // R787
          pw2_p[i]  <= PW2[i] && p_pw2[i];      // (pw2)
        end
      end
      if (wr_req && !wr_req_d) begin
        wr_pend   <= 1'b1;
        wr_addr_p <= bhash(wr_addr);       // R107 (BXOR)
        wr_din_p  <= wr_din;
        wr_be_p   <= wr_be;
      end
    end
  end

  // ------------------------------------------------------------- arbitration
  // Round-robin over pending read/write ports, rotating after every grant so a
  // master that always has a request outstanding — the V60 during a cache miss
  // storm — cannot hold the bus. The write port sits above the rotation and
  // only matters during ROM download.
  // R498: THE ROUND-ROBIN POSITION IS THE MASK. rr_next is gone -- it existed
  // only to be rotated by, and nothing rotates now. rr_mask holds the ports at
  // or above the next-to-serve position directly.
  logic [NP-1:0]         rr_mask;
  logic [$clog2(NP)-1:0] rr_grant;
  logic                  rr_valid;

  // ROTATE THE REQUEST MASK ONCE, THEN PRIORITY-ENCODE.
  //
  // This was a loop that rotated PER CANDIDATE. Two forms of that, both of
  // which the Kaneko core measured on the same controller at 96 MHz:
  //
  //   (rr_next + j) % NP     free while NP is a power of two, a REAL DIVIDER
  //                          once it is not -- and NP is 5 here, so never
  //                          free. Cost them 3.023 ns at NP=9.
  //   compare and subtract   NP adders in a priority chain, which closed at
  //                          +0.615 ns and went to -0.009 the moment four
  //                          debug counters were added.
  //
  // Both are the same mistake: doing the rotation once per candidate when it
  // only has to happen once. Rotate the pending mask right by rr_next so bit 0
  // is the port whose turn it is, take the lowest set bit, and rotate the index
  // back -- one barrel shift, one priority encode over single bits, one adder,
  // rather than NP adders in series.
  //
  // Technique from sega-model1-mister's sibling Kaneko16 core, `b5b2019`; the
  // arithmetic here is ours and single-tier, since this controller has no
  // urgent class. Behaviour is identical -- round-robin from rr_next -- and
  // m2_sdram's 123,927 checks say so, unchanged to the number.
  //
  // WE ARE AT 40 MHz AND THIS IS NOT ON OUR CRITICAL PATH TODAY. It is here
  // because pll.v records the 40 MHz as "DELIBERATELY AND TEMPORARILY", and
  // this is the path that decides whether raising it is a settings change or a
  // week of surgery.
  localparam int unsigned PW = $clog2(NP);

  function automatic logic [NP-1:0] rot_r(input logic [NP-1:0] m,
                                          input logic [PW-1:0] n);
    logic [2*NP-1:0] dbl;
    begin
      dbl   = {m, m};
      // The index is widened deliberately: dbl is 2*NP bits, so a PW-bit
      // index is one bit short of addressing it and the tool is right to say
      // so. n is always < NP, so the extra bit is always zero.
      rot_r = dbl[{1'b0, n} +: NP];
    end
  endfunction

  // Lowest set bit. Written high-to-low so the last assignment wins and the
  // result is the LOWEST index set, which is the nearest port in rotation
  // order.
  function automatic logic [PW-1:0] low_idx(input logic [NP-1:0] m);
    int li;
    begin
      low_idx = '0;
      for (li = NP-1; li >= 0; li = li - 1) if (m[li]) low_idx = PW'(li);
    end
  endfunction

  wire [NP-1:0]  arb_ready = pend & ~inflight;

  // REVERTED TO THE ROTATE (R290). R288 replaced this with two priority
  // encoders to shorten the path, `tb_m2_sdram` agreed to the transaction, and
  // THE BOARD DID NOT BOOT: the i960 sat in one load/store loop for four
  // minutes, the display list stayed zeros and the coprocessor never left
  // reset. The bench cannot see whatever that is, so the rewrite goes back and
  // the path is shortened by REMOVING the eleventh port instead -- the texel
  // fetch shares port 3 with the glyph cache, which is idle 89% of the time.
  //
  // Kept in the file, disabled, because the reasoning was right even if
  // something about it is not: the rotate-encode-add chain IS the depth that
  // made the eleventh port cost 0.37 ns.
  //
  // ORIGINAL COMMENT, for when this is tried again with a way to test it:
  // TWO PRIORITY ENCODERS IN PARALLEL, NOT A ROTATE THEN AN ENCODER THEN A
  // MODULAR ADD (R288).
  //
  // Round-robin from `rr_next` is "the lowest pending port at or above
  // rr_next, wrapping to the lowest overall". Written as a rotate of the mask,
  // an encode of the rotated mask and an add-with-conditional-subtract to undo
  // the rotation, the whole thing is ONE chain: barrel rotate -> priority scan
  // -> adder -> comparator -> subtract. Adding the eleventh port (R275's texel
  // fetch) made that chain the worst path in the design -- `pend[5]` to
  // `grant[*]`, -0.371 ns on the 100 MHz memory clock, measured with
  // report_timing rather than guessed.
  //
  // Written as two encoders it is the same answer with half the depth: the
  // "at or above" mask is a decode of rr_next that computes in parallel with
  // pend, and the two scans run side by side. Nothing about the ORDER changes,
  // which is what tb_m2_sdram's per-port transaction counts check.
  // R498: THE "AT OR ABOVE" MASK IS A REGISTER, WHICH TAKES rr_next OUT OF THE
  // PATH ALTOGETHER.
  //
  // R288 tried this as two priority encoders and R290 reverted it because THE
  // BOARD DID NOT BOOT -- "the i960 sat in one load/store loop for four
  // minutes" -- with the note that it should be retried "when this is tried
  // again with a way to test it". That way now exists: R477 added MAX LATENCY
  // to tb_m2_sdram, and it is the number that catches a starved port where
  // counts and values do not. R477's own arbiter shortcut took it from 163 to
  // 14,445 and was caught by nothing else.
  //
  // WHAT IS DIFFERENT FROM R288. Its "at or above" mask was a combinational
  // decode of rr_next, so rr_next still reached the state logic through it.
  // Here the mask is REGISTERED beside rr_next -- both are written on the arm
  // that takes a grant, where there is a whole cycle -- so the arbitration
  // that feeds `state` starts at two registers, `arb_ready` and `rr_mask`, and
  // rr_next does not appear in it at all.
  //
  // Round-robin is "the lowest pending port at or above rr_next, wrapping to
  // the lowest overall". The rotate said that by moving rr_next to bit 0; this
  // says it by masking, and the two scans run side by side instead of end to
  // end. The ORDER is identical, which is what tb_m2_sdram's per-port
  // transaction counts check.
  wire [NP-1:0]  arb_hi    = arb_ready & rr_mask;
  wire [NP-1:0]  low_hi    = arb_hi    & (~arb_hi    + {{(NP-1){1'b0}}, 1'b1});
  wire [NP-1:0]  low_all   = arb_ready & (~arb_ready + {{(NP-1){1'b0}}, 1'b1});
  // One-hot, and it is the granted port in REAL coordinates -- no rotation to
  // undo, so the modular add and its conditional subtract are gone too.
  wire [NP-1:0]  rr_sel    = (|arb_hi) ? low_hi : low_all;
  // R574: THE PRIORITY CLASS. The texel cache's miss ports wait ~9-17 cycles a
  // miss for the bus under round-robin (R574); a band's span walk is waiting on
  // exactly those misses. pri_capped is a register, so the class adds a 2:1 mux
  // after the existing select and nothing in front of it.
  logic [$clog2(PRI_CAP+1)-1:0] pri_run;          // PRI grants in a row with others waiting
  wire           pri_capped = (pri_run == ($clog2(PRI_CAP+1))'(PRI_CAP));
  // R877: the aged ports (registers) widen the class and its top
  localparam int unsigned AGW = $clog2(AGE_T + 1);
  logic [NP-1:0]  aged;
  logic [AGW-1:0] age_cnt [NP];
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      aged <= '0;
      for (int a = 0; a < NP; a++) age_cnt[a] <= '0;
    end else begin
      for (int a = 0; a < NP; a++) begin
        if (!AGE[a] || !arb_ready[a]) begin
          age_cnt[a] <= '0; aged[a] <= 1'b0;
        end else if (age_cnt[a] == AGW'(AGE_T)) aged[a] <= 1'b1;
        else age_cnt[a] <= age_cnt[a] + 1'b1;
      end
    end
  end
  wire [NP-1:0]  pri_m      = PRI | (aged & AGE);
  wire [NP-1:0]  pri_ready  = arb_ready & pri_m;
  wire           oth_ready  = |(arb_ready & ~pri_m);
  wire [NP-1:0]  low_cls    = pri_ready & (~pri_ready + {{(NP-1){1'b0}}, 1'b1});
  // R822: a PRI_TOP port, if one is ready, before the rest of the class.
  wire [NP-1:0]  top_ready  = pri_ready & (PRI_TOP | (aged & AGE));
  wire [NP-1:0]  low_top    = top_ready & (~top_ready + {{(NP-1){1'b0}}, 1'b1});
  wire [NP-1:0]  low_pri    = (|top_ready) ? low_top : low_cls;
  wire           use_pri    = (|pri_ready) && !(oth_ready && pri_capped);
  wire [NP-1:0]  arb_sel    = use_pri ? low_pri : rr_sel;
  // R498: arb_rot, arb_idx and arb_sum are gone with the rotate -- the barrel
  // rotate, the encode of its output, the modular add and its conditional
  // subtract were the chain this entry exists to remove.

  // R421: KEEP rr_next OUT OF THE STATE DECISION.
  //
  //   m2_sdram|rr_next[0] -> m2_sdram|state.S_PRE_REF     -0.474 on clk_mem
  //
  // S_PRE_REF's own condition -- ref_pend && !pipe_busy && !ras_any -- does not
  // mention rr_next at all. state is ONE-HOT, so that flip-flop's D input is
  // the whole if/else chain, and the else-if arm drags the arbiter in behind
  // it. Two terms there hang off rr_next, and both are avoidable.
  //
  // rr_valid: a rotate is a PERMUTATION, so |rot_r(m, n) == |m for every n.
  // The barrel rotate was feeding an OR-reduction that cannot depend on it.
  //
  // we_p[rr_grant]: selecting by rr_grant is rotate -> priority encode -> add
  // -> compare -> subtract -> NP:1 mux, all in series. The granted port in
  // ROTATED coordinates is just the lowest set bit of arb_rot, so isolating
  // that bit and AND-ing against a rotate of we_p answers the same question
  // with the two rotates side by side instead of end to end.
  //
  // rr_grant itself is unchanged and still feeds grant/inflight/rr_next --
  // those are registered on the arm that was taken, and were not the offender.
  // R498: the granted port is already in real coordinates, so selecting its
  // write flag is one AND and one OR -- no second barrel rotate of we_p.
  wire           we_gr     = |(arb_sel & we_p);     // == we_p[rr_grant]
  // R787: the same one AND and one OR for the eight-word flag, so the burst
  // length adds nothing to the arbiter's path but a 2:1 in front of blen().
  wire           long_gr   = |(arb_sel & long_p);   // == long_p[rr_grant]

  always_comb begin
    rr_valid = |arb_ready;                          // R421: no rotate needed
    rr_grant = low_idx(arb_sel);                    // R498: one-hot -> index
  end

  // R959: THE GRANT'S REGISTERS FROM THE ONE-HOT, NOT THE INDEX. rr_mask,
  // inflight and nxt_total were written through rr_grant -- one-hot -> index
  // (low_idx), then + 1 and a shift, an index decode, blen() of an index -- and
  // pend / inflight / rr_mask -> rr_mask and -> nxt_total were the failing
  // clk_mem paths (s1458 -0.576, s1466 -0.193, s1474 -0.177, s1353 -0.238).
  // Whenever a grant is taken (rr_valid) arb_sel is one-hot -- rr_sel is the
  // lowest set bit of a non-zero mask, low_pri of one when use_pri -- so:
  //   ones << (rr_grant + 1), all ones at NP-1  ==  bit i set iff a bit below
  //     i is set in arb_sel (gr_above), all ones when arb_sel[NP-1];
  //   inflight[rr_grant] <= 1  ==  each bit of arb_sel set;
  //   blen(rr_grant)  ==  the OR of blen(p) over arb_sel's bits (blen_gr);
  //   we_p[rr_grant]  ==  we_gr (above).
  // rr_grant stays for nxt_grant, a register of its own.
  logic [NP-1:0] gr_above;
  logic [3:0]    blen_gr;
  always_comb begin
    gr_above = '0;
    for (int g = 1; g < NP; g++) gr_above[g] = gr_above[g-1] | arb_sel[g-1];
    if (arb_sel[NP-1]) gr_above = '1;
    blen_gr = '0;
    for (int g = 0; g < NP; g++) if (arb_sel[g]) blen_gr = blen_gr | blen(g);
  end

  // ------------------------------------------------------------- transfer
  logic [$clog2(NP+1)-1:0] grant;
  logic                    grant_is_wr;
  logic [AW:1]             xfer_addr;
  logic [3:0]              rd_total, rd_issued, rd_captured;
  logic                    is_write;
  logic [15:0]             din_r;
  logic [1:0]              be_r;
  logic [15:0]             cap_buf [4];
  // WB: column 0 of a burst write is p_din / p_be as for any write; columns
  // 1 on are read from wb_din / wb_be into din_r / be_r while S_WR issues the
  // column before (wb_col = the column after this one; writes have no read
  // tags, so rd_issued is free to count them)
  // registered (4 flip-flops): set wherever rd_issued is, to its value + 1, so it is rd_issued + 1
  // on every clock as before, with no adder between rd_issued and the requester's word select
  // (wbx) wb_col's two copies, written wherever wb_col is with the same value; dont_merge keeps them apart
  (* dont_merge *) logic [3:0] wbx0;
  (* dont_merge *) logic [3:0] wbx1;
  assign wb_col_x0 = wbx0;
  assign wb_col_x1 = wbx1;
`ifdef VERILATOR
  always_ff @(posedge clk) if (rst_n && (wbx0 != wb_col || wbx1 != wb_col)) $fatal(1, "m2_sdram: wbx, a copy of wb_col differs");
  always_ff @(posedge clk) if (rst_n && wb_col != 4'(rd_issued + 4'd1)) $fatal(1, "m2_sdram: wb_col is not rd_issued + 1");
  always_ff @(posedge clk) if (rst_n && state == S_INIT && |tag_v) $fatal(1, "m2_sdram: a read tag live in S_INIT (cin)");
  always_ff @(posedge clk) if (rst_n && state == S_INIT && (|tag_v || |tag_p || |tag_w || |cen || |tag_last || |tag_pr))
    $fatal(1, "m2_sdram: tsi, a read tag register not zero in S_INIT");
  always_ff @(posedge clk) if (rst_n) for (int k = 0; k < 4; k++) if (cen[k] != {2{tag_v[0] && tag_w[0][1:0] == 2'(k)}}) $fatal(1, "m2_sdram: cinb's enable registers");
  always_ff @(posedge clk) if (rst_n && cap_depth < 4'd2) $fatal(1, "m2_sdram: cap_depth under 2 (cinb)");
`endif

  // ------------------------------------------- the prefetch handoff (R387)
  // One transaction deep. The front stage fills it, the back stage drains it.
  // nxt_addr is a REGISTER, not the array: see the prefetch block for why the
  // ten-way mux must have exactly one reader.
  logic                    nxt_valid;   // handoff holds a selected transaction
  logic                    pf_sel;      // front stage is in its mux cycle
  logic [$clog2(NP)-1:0]   nxt_grant;
  logic [AW:1]             nxt_addr;
  logic [15:0]             nxt_din;
  logic [1:0]              nxt_be;
  logic [3:0]              nxt_total;
  // R104: an eight-column read by a WB port (the bus's line fill, m3_sdr_port) wraps inside its
  // 16-column line, so it may start at the critical word's pair: rd_wrap holds the column increment
  // to the low four bits. Every other read walks the row as before (they start eight-aligned, where
  // the two are the same).
  logic                    nxt_wrap, rd_wrap;
  logic                    nxt_pair, rd_pair;   // R107: a PAIR port's sixteen-column read
  logic                    nxt_pw2, rd_pw2;     // a PW2 port's pair write; rd_pw2 falls as its second target starts
  logic                    pw_sw;               // (psw) S_WR && rd_pw2 && rd_issued + 1 == rd_total, a clock ahead
  logic                    nxt_is_write;
  // HOW LONG THE DEDICATED WRITE PORT HAS BEEN WAITING. See the prefetch
  // block: it buys the write a bounded wait without handing it the bus.
  logic [9:0]              wr_wait;

  // ROW STATE IS PER BANK
  //
  // The device holds one open row in each of its four banks, and the first
  // version of this controller tracked a single one and closed all four with
  // a precharge-all on every row change. With five masters interleaving, that
  // meant p0's access evicted p1's row and almost every transfer became a row
  // miss — a 16-cycle transfer instead of 10. Tracking each bank separately
  // and precharging only the bank actually being reused is what lets the
  // masters coexist, because D8 puts them in different address regions and
  // therefore usually in different banks.
  // R891: NB = 4 banks, or 8 on a dual-chip module -- each chip holds its own
  // four, so the index is {chip, bank} and a row open on chip 0's bank 1 says
  // nothing about chip 1's.
  logic [NB-1:0]  bank_open;
  logic [ROW_BITS-1:0] bank_row [NB];
  // Cycles still owed to tRAS before that bank's row may be precharged. With
  // auto-precharge the device enforced this internally; taking that back means
  // taking the obligation back with it.
  logic [3:0]  ras_cnt [NB];

  logic [BW-1:0]  tbank;               // {chip, bank} (R891)
  logic [ROW_BITS-1:0] trow;
  // DCHIP1: the chip bit taken as set (every transaction's is: checked below)
  assign tbank = xfer_addr[AW:AW-BW+1] | ((DUAL && DCHIP1) ? BW'(1 << (BW - 1)) : BW'(0));
  assign trow  = xfer_addr[AW-BW:COL_BITS+1];
  // R891: the bank pins: the two bits under the chip bit
  wire  [1:0]  tba  = xfer_addr[AW-CHB:AW-CHB-1];

  // A transfer whose bank and row are already open skips PRECHARGE and
  // ACTIVATE. This is the entire reason locality is worth anything: measured
  // before it existed, sequential traffic ran at exactly the same rate as
  // random — 0.263 words/cycle either way on a 4-word burst port — because
  // every read closed the row behind itself.
  logic        row_hit;
  assign row_hit = bank_open[tbank] && (bank_row[tbank] == trow);
  // (sdc) row_hit_i: the same hit for S_DISPATCH's internal registers, from each bank's own compare (bh[b], shared
  // with BLC's per-bank writes) and tbank's select as fixed LUT cells (dont_touch: synthesis can neither merge it with
  // row_hit's select-then-compare nor fold it back into one cell). row_hit's compare is placed by the fitter beside the
  // command pins' registers (r2d_s5: xfer_addr -> Mux2 -> Equal1 at X53_Y15 -> xfer_addr's enable at X50_Y39, 2.0 +
  // 1.3 + 1.9 ns of hops, -0.939 ns; r2b_s6 bank_open the same way): the internal registers no longer share that cell.
  logic [NB-1:0] bh;
  logic [NB-1:0] bhi;   // (bhi) the internal tree's own copy of bh
  logic          row_hit_i;
  // (rhf) each bank's hit, bh[b], as two levels of fixed LUT cells (dont_touch) where synthesis built three: the
  // row compare in two (Equal~3 -> Equal~6) and bank_open's AND in a third (bh[b]). Four cells take three bit pairs of
  // bank_row[b] against trow each, a fifth the last pair with bank_open[b], and one cell ANDs the five. The row hit's
  // family (xfer_addr -> the compare -> bh -> g_rhi8 -> state / tag_v / xfer_addr's enable / wait_cnt, 6-7 levels) failed on
  // 14 of 102 fits at 95 MHz (the census of R237; fhx s5 -0.362, s2 -0.340, fcm2r3b s7 -0.015). The same value (checked below);
  // zero cycles. ROW_BITS 13 only (every build); otherwise as before.
  // (d1f2) a mask with pin k taken as a constant, and DUAL && DCHIP1 (tbank[2] = 1)
  function automatic logic [63:0] m_pin(input logic [63:0] m, input int k, input bit v);
    logic [63:0] r;
    for (int n = 0; n < 64; n++) r[n] = m[v ? (n | (1 << k)) : (n & ~(1 << k))];
    return r;
  endfunction
  localparam bit D1F = DUAL && DCHIP1;
  genvar bhf_b, bhf_k;   // (Quartus 17 rejects a genvar declared in the loop)
  generate if (SDC && ROW_BITS == 13) begin : g_bhf
    for (bhf_b = 0; bhf_b < NB; bhf_b++) begin : g_b
      // (d1f) DUAL && DCHIP1: chip 0's banks are never indexed (tbank's chip bit is 1), their bank_open stays 0 from reset,
      // so their hit is 0: no cells (Quartus had them reading constants)
      if (DUAL && DCHIP1 && bhf_b < NB / 2) begin : g_z
`ifdef D1F_FAULT
        assign bh[bhf_b] = (bhf_b == 0);
`else
        assign bh[bhf_b] = 1'b0;
`endif
        assign bhi[bhf_b] = bh[bhf_b];
      end else begin : g_l
      logic [4:0] c;
      for (bhf_k = 0; bhf_k < 4; bhf_k++) begin : g_k
        m2_sdram_lut6 #(.M(64'h9009_0000_0000_9009)) u_c (
          .i({bank_row[bhf_b][3 * bhf_k + 2], trow[3 * bhf_k + 2], bank_row[bhf_b][3 * bhf_k + 1], trow[3 * bhf_k + 1],
              bank_row[bhf_b][3 * bhf_k], trow[3 * bhf_k]}), .o(c[bhf_k]));
      end
      // o = open && trow[12] == bank_row[12]; i[2], i[4], i[5] carry open again and the mask reads only i[3]
      m2_sdram_lut6 #(.M(64'h9900_9900_9900_9900)) u_o (
        .i({bank_open[bhf_b], bank_open[bhf_b], bank_open[bhf_b], bank_open[bhf_b], bank_row[bhf_b][12], trow[12]}), .o(c[4]));
      // o = c0 && c1 && c2 && c3 && c4; i[5] carries c0 again
      m2_sdram_lut6 #(.M(64'h8000_0000_8000_0000)) u_a (.i({c[0], c[4], c[3], c[2], c[1], c[0]}), .o(bh[bhf_b]));
      // (bhi) the same cell again for g_rhi8's u_h0 / u_h1 only; (bhx) only with BHI
      if (BHI) begin : g_ai
`ifdef BHI_FAULT
      m2_sdram_lut6 #(.M((bhf_b == 3) ? 64'h8000_0000_8000_0001 : 64'h8000_0000_8000_0000)) u_ai (.i({c[0], c[4], c[3], c[2], c[1], c[0]}), .o(bhi[bhf_b]));
`else
      m2_sdram_lut6 #(.M(64'h8000_0000_8000_0000)) u_ai (.i({c[0], c[4], c[3], c[2], c[1], c[0]}), .o(bhi[bhf_b]));
`endif
      end else begin : g_ain
        assign bhi[bhf_b] = bh[bhf_b];
      end
      end
    end
  end else begin : g_bhb
    always_comb for (int b = 0; b < NB; b++) bh[b] = bank_open[b] && (bank_row[b] == trow);
    assign bhi = bh;
  end endgenerate
`ifdef VERILATOR
  // (d1f) chip 0's banks under DUAL && DCHIP1 are checked after reset only (their bh is the constant 0, bank_open is
  // whatever it powered up as until reset clears it), every clock, with their premise
  logic d1f_ok = 1'b0;
  always_ff @(posedge clk) d1f_ok <= rst_n;
  always_comb for (int b = 0; b < NB; b++)
    if ((!(DUAL && DCHIP1 && b < NB / 2) || d1f_ok) && bh[b] != (bank_open[b] && (bank_row[b] == trow)))
      $fatal(1, "m2_sdram: bh's fixed cells (rhf)");
  always_ff @(posedge clk) if (rst_n && d1f_ok && DUAL && DCHIP1)
    for (int b = 0; b < NB / 2; b++) if (bank_open[b]) $fatal(1, "m2_sdram: DCHIP1, a chip-0 bank open (d1f)");
  always_comb if (bhi != bh) $fatal(1, "m2_sdram: bhi, the tree's bank hits against bh");
`endif
  // (rh5) the hit's two halves and tbank[2] for rh5's cells (the whole hit and 0 where there are no halves)
  localparam bit RH5E = RH5 && SDC && DSPC && HITRD;   // rh5's arms are those of this configuration
  logic rh2_hl, rh2_hh, rh2_t2;
  logic [12:0] rh5_hl, rh5_hh;   // (rh5c) the halves each of rh5's cells reads
  logic [1:0]  cst_hl, cst_hh;   // (cst) the halves the column-step cells read: [0] bits 1-5, [1] bits 6 up
  logic        cs9_ev, cs9_od;   // (cs9) the internal tree's even / odd halves, what the column-step cells read now
  localparam bit CSTE = RH5E;    // (cst) rh5's configuration
  generate if (SDC && NB == 8) begin : g_rhi8
    logic h_lo, h_hi;
    assign rh2_t2 = tbank[BW-1];
    // (rh5b) rh5's cells on their own copies of the halves: u_h0 / u_h1 keep u_h2 as their only load
    if (RH5E) begin : g_hr
      // (rh5c) one pair of copies a group of rh5's cells: sd_a bits 0-3, 4-6, 7-9, 10-12
      logic [3:0] h_lor, h_hir;
      m2_sdram_lut6 #(.M(64'hFF00_F0F0_CCCC_AAAA)) u_h0r0 (.i({tbank[1], tbank[0], bh[3], bh[2], bh[1], bh[0]}), .o(h_lor[0]));
      m2_sdram_lut6 #(.M(64'hFF00_F0F0_CCCC_AAAA)) u_h1r0 (.i({tbank[1], tbank[0], bh[7], bh[6], bh[5], bh[4]}), .o(h_hir[0]));
      m2_sdram_lut6 #(.M(64'hFF00_F0F0_CCCC_AAAA)) u_h0r1 (.i({tbank[1], tbank[0], bh[3], bh[2], bh[1], bh[0]}), .o(h_lor[1]));
      m2_sdram_lut6 #(.M(64'hFF00_F0F0_CCCC_AAAA)) u_h1r1 (.i({tbank[1], tbank[0], bh[7], bh[6], bh[5], bh[4]}), .o(h_hir[1]));
      m2_sdram_lut6 #(.M(64'hFF00_F0F0_CCCC_AAAA)) u_h0r2 (.i({tbank[1], tbank[0], bh[3], bh[2], bh[1], bh[0]}), .o(h_lor[2]));
      m2_sdram_lut6 #(.M(64'hFF00_F0F0_CCCC_AAAA)) u_h1r2 (.i({tbank[1], tbank[0], bh[7], bh[6], bh[5], bh[4]}), .o(h_hir[2]));
      m2_sdram_lut6 #(.M(64'hFF00_F0F0_CCCC_AAAA)) u_h0r3 (.i({tbank[1], tbank[0], bh[3], bh[2], bh[1], bh[0]}), .o(h_lor[3]));
      m2_sdram_lut6 #(.M(64'hFF00_F0F0_CCCC_AAAA)) u_h1r3 (.i({tbank[1], tbank[0], bh[7], bh[6], bh[5], bh[4]}), .o(h_hir[3]));
      assign rh5_hl[3:0] = {4{h_lor[0]}}; assign rh5_hh[3:0] = {4{h_hir[0]}};
      assign rh5_hl[6:4] = {3{h_lor[1]}}; assign rh5_hh[6:4] = {3{h_hir[1]}};
      assign rh5_hl[9:7] = {3{h_lor[2]}}; assign rh5_hh[9:7] = {3{h_hir[2]}};
      assign rh5_hl[12:10] = {3{h_lor[3]}}; assign rh5_hh[12:10] = {3{h_hir[3]}};
      // (cs9) cst's copy pairs (u_h0s0 / u_h1s0 / u_h0s1 / u_h1s1) removed: the column-step cells read cs9_ev / cs9_od
      assign cst_hl = {2{h_lo}}; assign cst_hh = {2{h_hi}};   // (no reader since cs9)
      assign rh2_hl = h_lo; assign rh2_hh = h_hi;
    end else begin : g_hn
      assign rh2_hl = h_lo; assign rh2_hh = h_hi;
      assign rh5_hl = {13{h_lo}}; assign rh5_hh = {13{h_hi}};
      assign cst_hl = {2{h_lo}}; assign cst_hh = {2{h_hi}};
    end
    // (rhg) the internal select by even / odd bank (tbank[2:1] first, tbank[0] last): the copies above read
    // {tbank[1:0], bh[3:0] / bh[7:4]}, these three cells another set. h_lo / h_hi here are the even / odd halves (rh2_hl /
    // rh2_hh, assigned from them, have no reader). u_h2's three spare inputs repeat its own selects and bh[0].
    logic h_ev, h_od;
`ifdef RHG_FAULT
    m2_sdram_lut6 #(.M(64'hF0F0_F0F0_CCCC_AAAA)) u_h0 (.i({tbank[2], tbank[1], bhi[6], bhi[4], bhi[2], bhi[0]}), .o(h_ev));
`elsif D1F2_FAULT
    m2_sdram_lut6 #(.M(D1F ? m_pin(64'hFF00_F0F0_CCCC_AAAA, 5, 1'b0) : 64'hFF00_F0F0_CCCC_AAAA)) u_h0 (.i({tbank[2], tbank[1], bhi[6], bhi[4], bhi[2], bhi[0]}), .o(h_ev));
`else
    // (d1f2) DUAL && DCHIP1: tbank[2] is 1, the masks with it taken so (3 live pins)
    m2_sdram_lut6 #(.M(D1F ? m_pin(64'hFF00_F0F0_CCCC_AAAA, 5, 1'b1) : 64'hFF00_F0F0_CCCC_AAAA)) u_h0 (.i({tbank[2], tbank[1], bhi[6], bhi[4], bhi[2], bhi[0]}), .o(h_ev));
`endif
    m2_sdram_lut6 #(.M(D1F ? m_pin(64'hFF00_F0F0_CCCC_AAAA, 5, 1'b1) : 64'hFF00_F0F0_CCCC_AAAA)) u_h1 (.i({tbank[2], tbank[1], bhi[7], bhi[5], bhi[3], bhi[1]}), .o(h_od));
    // (bhi) u_h2's spare inputs on its own selects only, none on a bank hit
    m2_sdram_lut6 #(.M(64'hCACA_CACA_CACA_CACA)) u_h2 (.i({tbank[2], tbank[1], tbank[1], tbank[0], h_od, h_ev}), .o(row_hit_i));
    assign h_lo = h_ev; assign h_hi = h_od;
    assign cs9_ev = h_ev; assign cs9_od = h_od;   // (cs9)
  end else if (SDC && NB == 4) begin : g_rhi4
    assign cs9_ev = row_hit_i; assign cs9_od = row_hit_i;   // (cs9) one hit, both halves
    assign rh2_hl = row_hit_i; assign rh2_hh = row_hit_i; assign rh2_t2 = 1'b0;
    assign rh5_hl = {13{row_hit_i}}; assign rh5_hh = {13{row_hit_i}};
    assign cst_hl = {2{row_hit_i}}; assign cst_hh = {2{row_hit_i}};
    m2_sdram_lut6 #(.M(64'hFF00_F0F0_CCCC_AAAA)) u_h0 (.i({tbank[1], tbank[0], bh[3], bh[2], bh[1], bh[0]}), .o(row_hit_i));
  end else begin : g_rhin
    assign rh2_hl = row_hit_i; assign rh2_hh = row_hit_i; assign rh2_t2 = 1'b0;
    assign cs9_ev = row_hit_i; assign cs9_od = row_hit_i;   // (cs9)
    assign rh5_hl = {13{row_hit_i}}; assign rh5_hh = {13{row_hit_i}};
    assign cst_hl = {2{row_hit_i}}; assign cst_hh = {2{row_hit_i}};
    assign row_hit_i = row_hit;
  end endgenerate
`ifdef VERILATOR
  always_comb if (row_hit_i != row_hit) $fatal(1, "m2_sdram: row_hit_i (sdc)");
`endif

  // THE ROW COMPARATOR MUST NOT REACH cmd. S_DISPATCH was added to keep the
  // port mux out of the command cone, and it does, but row_hit was still
  // computed and acted on in the same cycle -- so xfer_addr's bank and row
  // bits ran through four 4:1 muxes and a 13-bit compare into cmd, and that
  // was the critical path of the whole design (xfer_addr[25]->cmd[0]).
  //
  // The hit leg is left alone: it writes state and never cmd, so it costs
  // nothing to leave combinational, and a row hit is the case worth being
  // fast. Only a MISS pays the extra cycle, and a miss is already buying
  // tRP + tRCD, so one cycle is inside the noise.
  logic [BW-1:0] dsp_bank;

  // Refresh needs every bank closed, so it must wait for the longest
  // outstanding tRAS rather than just the one it happens to look at.
  // R603: FROM ras_ok, NOT THE COUNTERS. R410 keeps ras_ok[b] equal to
  // (ras_cnt[b] == 0) as a register -- set as the counter steps off 1, cleared
  // as it loads T_RAS - 1 -- so this is the same bit with four 4-bit compares
  // taken out of the refresh decision (s339: ras_cnt -> sd_a, +0.002 ns, the
  // thinnest path on clk_mem). Exact while T_RAS >= 2 (it is 5); T_RAS = 1
  // would load 0 and clear ras_ok, which R410's ras_ok already gets wrong.
  logic [NB-1:0] ras_ok; // ras_cnt[b] == 0 (R410; declared here for R603)
  logic ras_any;
  assign ras_any = !(&ras_ok);

  logic [15:0]              init_cnt;
  // R581: the bring-up steps, decoded one count early (see S_INIT).
  logic                     ini_pre, ini_ref, ini_mrs, ini_rdy;
  // R891: the same three steps a cycle later, for the second chip
  logic                     ini_pre_d, ini_ref_d, ini_mrs_d;
  always_ff @(posedge clk) begin
    ini_pre <= (init_cnt == 16'd401);
    ini_ref <= (init_cnt == 16'd361) || (init_cnt == 16'd351) || (init_cnt == 16'd341)
            || (init_cnt == 16'd331) || (init_cnt == 16'd321) || (init_cnt == 16'd311)
            || (init_cnt == 16'd301) || (init_cnt == 16'd291);
    ini_mrs <= (init_cnt == 16'd201);
    ini_rdy <= (init_cnt == 16'd2);
    ini_pre_d <= DUAL && ini_pre;
    ini_ref_d <= DUAL && ini_ref;
    ini_mrs_d <= DUAL && ini_mrs;
  end
  logic [$clog2(T_REFI+1)-1:0] ref_cnt;
  logic                     ref_pend;
  logic [3:0]               ref_owe;   // (rfd) ticks not yet served
  logic [3:0]               wait_cnt;
  logic [15:0]              dq_r;
  // the DQ pins' input register (FAST_INPUT_REGISTER: in the I/O cells), on clk_cap with CAPCLK (sys140). Its reset
  // to zero is kept without CAPCLK: the controller as it was
  genvar gx;                             // (an explicit genvar: Quartus 17 rejects the inline form)
  generate if (CAPCLK && CAPPIPE) begin : g_dqcp
    logic [15:0] dq_c;                   // the I/O cells' register
    logic [15:0] dq_x [CAPX + 1];        // dq_x[0] = dq_c, then CAPX more
    always_ff @(posedge clk_cap) dq_c <= sd_dq_i;
    assign dq_x[0] = dq_c;
    for (gx = 1; gx <= CAPX; gx = gx + 1) begin : g_x
      always_ff @(posedge clk_cap) dq_x[gx] <= dq_x[gx - 1];
    end
    always_ff @(posedge clk_cap) dq_r <= dq_x[CAPX];
  end else if (CAPCLK) begin : g_dqcap
    always_ff @(posedge clk_cap) dq_r <= sd_dq_i;
  end else if (CAPPIPE) begin : g_dqp
    logic [15:0] dq_c;
    logic [15:0] dq_x [CAPX + 1];
    always_ff @(posedge clk) dq_c <= sd_dq_i;
    assign dq_x[0] = dq_c;
    for (gx = 1; gx <= CAPX; gx = gx + 1) begin : g_x
      always_ff @(posedge clk) dq_x[gx] <= dq_x[gx - 1];
    end
    always_ff @(posedge clk) dq_r <= !rst_n ? 16'd0 : dq_x[CAPX];
    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_cap = clk_cap;
    /* verilator lint_on UNUSEDSIGNAL */
  end else begin : g_dqclk
    always_ff @(posedge clk) dq_r <= !rst_n ? 16'd0 : sd_dq_i;
    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_cap = clk_cap;
    /* verilator lint_on UNUSEDSIGNAL */
  end endgenerate

  // TAGGED READ CAPTURE
  //
  // The first version had one shared capture buffer and stalled each transfer
  // until its own data had drained — S_RDW waiting for the pipeline to empty.
  // That is five dead cycles on a ten-cycle row-hit burst, 40% of the
  // transfer, spent idle waiting for words already in flight.
  //
  // Instead every CAS carries a tag naming the port it belongs to and which
  // word of that port's burst it is. Capture then depends only on the tag, so
  // the issue side never waits: it can activate a row or issue the next
  // transfer's CAS while earlier data is still on its way back. Per-port
  // buffers are what make that safe — a shared one would interleave two
  // masters' words into the same array.
  logic [RD_LAT-1:0]        tag_v;
  // PW BITS, NOT THREE. This was `[2:0]` while PW = $clog2(NP) is 4 for the
  // ten ports the core instantiates, so ports 8 and 9 ALIASED ONTO 0 AND 1 in
  // the read-tag pipeline: their data was delivered into p_dout[0]/p_dout[1]
  // and acknowledged there, corrupting the i960's own reads with the
  // coprocessor's table fetches.
  //
  // It was latent only because nothing drove ports 8 and 9 -- the undriven
  // signals lint_top could not see (R107) were the only thing holding it off.
  // Wiring the coprocessor would have fired it on the first table lookup, and
  // the symptom would have been random CPU data corruption with a perfectly
  // healthy-looking coprocessor.
  logic [RD_LAT-1:0][PW-1:0] tag_p;      // port index
  logic [RD_LAT-1:0][2:0]   tag_w;      // word index within the burst (R787: 0-7)
  // R557: the read-data stage between the pin register and the ports.
  logic                     dl_v;
  logic [PW-1:0]            dl_p;
  logic [63:0]              dl_data;
  logic                     dl_lo;      // R787: the stage holds an eight-word read's first half
  logic [RD_LAT-1:0]        tag_last;
  logic [RD_LAT-1:0]        tag_pr;     // R107: the word belongs to a PAIR read
  // ONE SET OF CAPTURE SLOTS, NOT ONE PER PORT, because two ports' words can
  // never interleave in this pipeline and the per-port index was costing both
  // area and the third-worst path on clk_mem.
  //
  // THE FSM IS SINGLE-THREADED AND S_RD ISSUES ONE READ PER CYCLE for the
  // whole burst, injecting every tag at the same cap_depth and only returning
  // to S_IDLE after the last of them. So a burst's tags occupy CONSECUTIVE
  // slots and reach slot 0 on consecutive cycles, and the state machine cannot
  // be in S_RD for two ports at once. The next burst's first tag is at least
  // S_IDLE -> S_SEL -> S_DISPATCH -> S_RD behind the previous burst's last --
  // three cycles, and one would have been enough.
  //
  // WHAT IT COST AS AN ARRAY: tag_p[0] selected a 48-bit NP-way read mux AND
  // the p_dout write decode in the same cycle as the final burst word, four
  // logic levels and 9.910 ns of a 10 ns period at -0.148. The write decode
  // stays -- it has to, p_dout really is per port -- but a decode is far
  // cheaper than a data mux. The registers go from NP*64 to 64.
  logic [3:0][15:0] cap;
  // (cinb / cinbe) the slots' write enables as registers, 2 a slot (by chip edge), kept apart (dont_merge) so each can sit
  // by its own capture registers (x15 s6 / x16 s5: one enable LUT a slot, its 16 registers over rows 13-57, two 4-5 ns hops)
  (* dont_merge *) logic [3:0][1:0] cen;   // (cinbe) [slot][edge]: 1 the top edge's bits (1, 2, 5), 0 the rest
  localparam logic [15:0] CEN_TOP = 16'b0000_0000_0010_0110;   // the bits whose capture registers Model3.qsf pins at the top edge
  // (cinb8r) slot k, edge e written by its own enable register (cen[k][e] == tag_v[0] && tag_w[0][1:0] == k), in a
  // block of its own: no reset term on the enable (cap has no reset; a write while reset is held is never read)
  always_ff @(posedge clk)
    for (int k = 0; k < 4; k++) for (int i = 0; i < 16; i++) if (cen[k][CEN_TOP[i]]) cap[k][i] <= dq_r[i];   // (cinbe) by edge
  // p_dout: a register a port, or with SHD one for those ports (pd_sh, loaded with every delivery)
  logic [NP-1:0][63:0] pd_q;
  logic [63:0]         pd_sh;
  // DLSEL: the delivery from the slots. dls_p3: a pair read ending at word 3 (words 2-3); dls_1: a single word;
  // dls_4: four words (a four-word read, or either half of a longer one)
  logic                dls_p3, dls_1, dls_4;
  wire [63:0]          dl_w = {dls_4 ? cap[3] : 16'd0, dls_4 ? cap[2] : 16'd0,
                               dls_1 ? 16'd0 : (dls_p3 ? cap[3] : cap[1]), dls_p3 ? cap[2] : cap[0]};
  wire [63:0]          dl_x = DLSEL ? dl_w : dl_data;
`ifdef VERILATOR
  always_ff @(posedge clk) if (rst_n && dl_v && dl_w != dl_data) $fatal(1, "m2_sdram: DLSEL's delivery is not dl_data");
  // (cinb8r) cap has no reset: a shadow set to a pattern at reset and again at every delivery (each delivery's slots
  // are written after the previous one: a group of four, or a pair), written by the same enables (a same-clock write
  // wins), must deliver the same word, so no slot is read before it is written in its own burst
  logic [3:0][15:0] cap_q;
  always_ff @(posedge clk)
    if (!rst_n) cap_q <= {16'hC3A5, 16'h5A3C, 16'hA55A, 16'h3CC3};
    else begin
      if (dl_v) cap_q <= {16'hC3A5, 16'h5A3C, 16'hA55A, 16'h3CC3};
      for (int k = 0; k < 4; k++) for (int i = 0; i < 16; i++) if (cen[k][CEN_TOP[i]]) cap_q[k][i] <= dq_r[i];
    end
  wire [63:0] dl_wq = {dls_4 ? cap_q[3] : 16'd0, dls_4 ? cap_q[2] : 16'd0,
                       dls_1 ? 16'd0 : (dls_p3 ? cap_q[3] : cap_q[1]), dls_p3 ? cap_q[2] : cap_q[0]};
  always_ff @(posedge clk) if (rst_n && dl_v && dl_wq != dl_w) $fatal(1, "m2_sdram: a capture slot read before it was written since reset (cinb8r)");
`endif
  always_ff @(posedge clk) if (dl_v) pd_sh <= dl_x;
  genvar gd;
  generate
    for (gd = 0; gd < NP; gd = gd + 1) begin : g_pdout
      assign p_dout[gd] = SHD[gd] ? pd_sh : pd_q[gd];
    end
  endgenerate

  // Acks are per port now. A single shared hold counter was fine when only one
  // transfer existed at a time; with two ports in flight it would clear the
  // other port's ack early.
  logic [NP-1:0][1:0]       ack_cnt;
  logic [1:0]               wack_cnt;
  // (dak) the acknowledges' per-port loads as registers: dl_ak[k] is dl_v && !dl_lo && dl_p == k, loaded and
  // cleared with dl_v (pd_q and p_lo keep dl_p's decode); wr1 is S_WRRC's first clock (state == S_WRRC && wait_cnt ==
  // its start value), wa_q[k] is grant == k && !grant_is_wr a clock late (grant changes only in S_IDLE). The delivery
  // ack (dl_lo -> p_ack, cmb3 s6 -0.411) and S_WRRC's (wait_cnt -> wr_ack -> grant's decode -> ack_cnt, cmb3 s7
  // -0.349) were the decodes and compares between registers on opposite edges of the controller
  logic [NP-1:0]            dl_ak, wa_q;
  logic                     wr1;

  // Cycles until this bank's last outstanding read data has landed. A bank may
  // not be precharged while its own read is still returning, but other banks
  // are free — which is the entire point of overlapping.
  logic [3:0]               rd_bank_cnt [NB];

  // R409: THE PRECHARGE GUARD, PRECOMPUTED. S_MISS tested
  //   ras_cnt[dsp_bank] == 0 && rd_bank_cnt[dsp_bank] == 0
  // which is two 4-entry array lookups selected by dsp_bank, two zero
  // comparators and an AND, all gating the command registers. report_timing
  // made it the worst path in the design once the geometry dividers were gone:
  //   m2_sdram|dsp_bank[1] -> m2_sdram|sd_a[12]   -0.799 ns
  // COMBINATIONAL, NOT REGISTERED, AND THAT MATTERS. A registered summary is
  // one cycle behind: S_ACT sets ras_cnt in the same cycle the bit would be
  // computed, so the bit would say "idle" while the bank had just activated and
  // S_MISS could precharge inside tRAS. The bench does not hit that sequence,
  // which is how it would have shipped.
  //
  // Comparing all four banks in parallel and muxing ONE bit is logically
  // identical to muxing the counters and comparing, and it takes the two
  // comparators out from behind the mux.
  // R410: THE COMPARATORS GO TOO. R409 moved them out from behind the mux and
  // clk_mem went -0.799 -> -0.552, but ras_cnt[0][2] -> the command muxes was
  // still the worst path: a 4-bit zero-compare per bank, in series with the
  // mux and the command logic.
  //
  // Both counters are only ever LOADED at one place each and decremented
  // otherwise, so "has expired" is maintained as a flag by the same logic that
  // moves them. No comparator on the path, and no hazard: the flag clears in
  // the very cycle the counter is loaded, which is what made a registered
  // summary of the counters unsafe.
  logic [NB-1:0] rd_ok;  // rd_bank_cnt[b] == 0
  logic          hr_q;   // HRL: a READ went out from S_DISPATCH last clock
  logic [BW-1:0] hr_b;   //      its bank
  wire [NB-1:0] bank_pre_ok;
  // Explicit genvar + generate: Quartus 17.0 rejects the inline
  // `for (genvar ...)` form that Verilator accepts, with "syntax error near
  // text: for; expecting endmodule". lint_top passes it, the fitter does not.
  genvar gb;
  generate
    for (gb = 0; gb < NB; gb = gb + 1) begin : g_bank_pre
      assign bank_pre_ok[gb] = ras_ok[gb] && rd_ok[gb] && !(HRL && hr_q && hr_b == BW'(gb));
    end
  endgenerate

  // (bpt) bank_pre_ok[tbank] once, in fixed cells: pre_d for the dispatch, pre_q for rh5's Q arm
  logic pre_d, pre_q;
  logic [1:0] pre_v;
  genvar bpt_c;
  generate if (NB == 8 && BW == 3) begin : g_bpt
    for (bpt_c = 0; bpt_c < 2; bpt_c = bpt_c + 1) begin : g_c
      logic ra_lo, ra_hi, rd_lo, rd_hi, h01, h, o;
      // (d1f2) DUAL && DCHIP1: chip 0's half, selected away by tbank[2] = 1 in u_o, not built
      if (D1F) begin : g_ralz
        assign ra_lo = 1'b0;
      end else begin : g_ral
        m2_sdram_lut6 #(.M(64'hFF00F0F0CCCCAAAA)) u_ral (.i({tbank[1], tbank[0], ras_ok[3], ras_ok[2], ras_ok[1], ras_ok[0]}), .o(ra_lo));
      end
      m2_sdram_lut6 #(.M(64'hFF00F0F0CCCCAAAA)) u_rah (.i({tbank[1], tbank[0], ras_ok[7], ras_ok[6], ras_ok[5], ras_ok[4]}), .o(ra_hi));
      // (d1f2) DUAL && DCHIP1: chip 0's half, selected away by tbank[2] = 1 in u_o, not built
      if (D1F) begin : g_rdlz
        assign rd_lo = 1'b0;
      end else begin : g_rdl
        m2_sdram_lut6 #(.M(64'hFF00F0F0CCCCAAAA)) u_rdl (.i({tbank[1], tbank[0], rd_ok[3], rd_ok[2], rd_ok[1], rd_ok[0]}), .o(rd_lo));
      end
      m2_sdram_lut6 #(.M(64'hFF00F0F0CCCCAAAA)) u_rdh (.i({tbank[1], tbank[0], rd_ok[7], rd_ok[6], rd_ok[5], rd_ok[4]}), .o(rd_hi));
      if (HRL) begin : g_h
        // (lpk) mask with the repeated / constant pins folded (6 -> 5 live pins), the same function as wired
        m2_sdram_lut6 #(.M(64'h9009000090090000)) u_h01 (.i({hr_q, hr_q, hr_b[1], tbank[1], hr_b[0], tbank[0]}), .o(h01));
`ifdef VERILATOR
        always_ff @(posedge clk) if (1'(h01) != 1'((64'h9009000000000000 >> {hr_q, hr_q, hr_b[1], tbank[1], hr_b[0], tbank[0]}) & 64'd1))
          $fatal(1, "lpk: u_h01 against its old mask");
`endif
        // (d1f2) DUAL && DCHIP1: h = h01 (h01 is 0 unless hr_q, and under hr_q hr_b[2] is tbank[2] = 1)
        if (D1F) begin : g_hz
          assign h = h01;
        end else begin : g_hc
          m2_sdram_lut6 #(.M(64'h9090909090909090)) u_h (.i({h01, h01, h01, h01, hr_b[2], tbank[2]}), .o(h));
        end
`ifdef BPT_FAULT
        if (bpt_c == 0) begin : g_f
          m2_sdram_lut6 #(.M(D1F ? m_pin(64'h00000000A0A0CC00, 4, 1'b1) : 64'h00000000A0A0CC00)) u_o (.i({h, tbank[2], rd_hi, rd_lo, ra_hi, ra_lo}), .o(o));
        end else begin : g_n
          m2_sdram_lut6 #(.M(D1F ? m_pin(64'h00000000CC00A0A0, 4, 1'b1) : 64'h00000000CC00A0A0)) u_o (.i({h, tbank[2], rd_hi, rd_lo, ra_hi, ra_lo}), .o(o));
        end
`else
        m2_sdram_lut6 #(.M(D1F ? m_pin(64'h00000000CC00A0A0, 4, 1'b1) : 64'h00000000CC00A0A0)) u_o (.i({h, tbank[2], rd_hi, rd_lo, ra_hi, ra_lo}), .o(o));
`endif
      end else begin : g_nh
        assign h01 = 1'b0; assign h = 1'b0;
        m2_sdram_lut6 #(.M(D1F ? m_pin(m_pin(64'hCC00A0A0CC00A0A0, 5, 1'b1), 4, 1'b1) : 64'hCC00A0A0CC00A0A0)) u_o (.i({tbank[2], tbank[2], rd_hi, rd_lo, ra_hi, ra_lo}), .o(o));
      end
      assign pre_v[bpt_c] = o;
    end
    assign pre_d = pre_v[0]; assign pre_q = pre_v[1];
  end else begin : g_bptn
    assign pre_d = bank_pre_ok[tbank]; assign pre_q = bank_pre_ok[tbank]; assign pre_v = '0;
  end endgenerate
`ifdef VERILATOR
`ifndef BPT_FAULT
  always_comb if (pre_d != bank_pre_ok[tbank] || pre_q != bank_pre_ok[tbank]) $fatal(1, "m2_sdram: bpt, pre_d / pre_q is not bank_pre_ok[tbank]");
`endif
  always_ff @(posedge clk) if (rst_n && state == S_MISS && dsp_bank != tbank) $fatal(1, "m2_sdram: bpt, dsp_bank is not tbank in S_MISS");
`ifdef VERILATOR
  // (hrb) the old hr_b, loaded only by S_DISPATCH's hit read, against hr_b in every clock it is read (hr_q)
  logic [BW-1:0] hr_b_o;
  always_ff @(posedge clk) begin
    if (rst_n && state == S_DISPATCH && row_hit_i && HITRD && !is_write) hr_b_o <= tbank;
`ifndef HRB_FAULT2   // (the second plant is judged by the bench's own output, without this check)
    if (HRL && rst_n && hr_q && hr_b != hr_b_o) $fatal(1, "m2_sdram: hrb, hr_b against the hit read's bank");
`endif
  end
`endif
`endif

  // Ports with a transfer issued but not yet acknowledged.
  //
  // `pend` alone cannot serve this purpose. It means "wants service" and only
  // clears on the ack, which used to be safe only because each transfer
  // stalled until its own data had drained. Once the pipeline removed that
  // stall, the FSM returned to arbitration while the data was still in flight,
  // saw pend still set, and dispatched the very same transaction again —
  // duplicate CAS commands, duplicate acks, and every port reading one
  // delivery behind. The arbiter must therefore skip a port that is already
  // being served, which is what this is.
  logic [NP-1:0]            inflight;
  logic                     wr_inflight;

  // pipe_busy is |tag_v, kept as a register beside it: formed from the tags' next state (their shift and this
  // cycle's injection), so the six-way OR is not in front of the S_IDLE decisions that drive cmd and sd_a
  // (c7_s1: tag_v -> sd_a / cmd, -1.65 ns)
  logic pipe_busy, pb_r;
  logic [3:0] rq_age;   // (wta) clocks since a READ was issued (saturating at 15)
  logic wb_r;           // (wta v2) rq_age < WTA - 1, as a register
  wire  wblk = (WTA != 0) ? wb_r : pipe_busy;   // (wta) a write may not be taken
  assign pipe_busy = pb_r;
`ifdef VERILATOR
  always_ff @(posedge clk) if (rst_n && pb_r != |tag_v) $fatal(1, "m2_sdram: pipe_busy registered");
`endif

  // The dedicated write port is ready to go: it drives DQ, so it may not be
  // issued while read data is still returning on the same wires.
  wire wr_ready = wr_pend && !wr_inflight && !pipe_busy;
  // (wrr) wr_ready as a register, for S_IDLE (below: wr_ready's value in every S_IDLE clock)
  logic wr_ready_r;
  wire  wr_pend_nx = (wr_req && !wr_req_d) || (wr_pend && !(wr_ack && !wr_ack_d));
  wire  wr_go = (WTA != 0) ? (wr_ready_r && !(wb_r && pb_r)) : wr_ready_r;   // (wrr v3) S_IDLE's test

  // THE WRITE PORT IS NOT ONE WRITER. Model2.sv muxes FIVE onto it -- the ROM
  // loader, the geometry SDRAM writes, the TGP buffer writes and two more --
  // so wr_pend is asserted constantly while the scene is being built, not just
  // during download. R387's first version stopped ALL read prefetching
  // whenever wr_pend was set, which starved the renderer of the very reads it
  // needed: on the board, 3D went missing and the core hung.
  //
  // wr_ready needs !pipe_busy, and reads keep the pipeline busy, so the write
  // cannot simply outrank them either -- that is a livelock the other way.
  // What works is a BOUNDED wait: reads prefetch freely, and only once the
  // write has been held off this long does the front stage stand down so the
  // pipeline can drain and the write go in. The old FSM got this for free from
  // its three idle cycles per transaction; pipelining removed them, so the
  // fairness it was relying on has to be made explicit.
  // THE THRESHOLD IS HIGH ON PURPOSE. Reads are the renderer's critical path
  // and writes are not, so the write may not simply take its turn: MEASURED at
  // one write per 32 cycles against saturated reads, a 31-cycle threshold gave
  // writes 752 grants and cost reads 17% of their bandwidth. The controller
  // that ran correctly on the board let reads dominate -- 94 writes, worst
  // write wait 736 cycles -- so that, not fairness, is the behaviour to match.
  // 511 keeps read priority and still bounds the write, which the old FSM
  // never did at all.
  wire wr_starved = wr_pend && !wr_inflight && (wr_wait == 10'd511);

  // The prefetched transaction may be taken. Refresh outranks it -- a refresh
  // needs every bank precharged and the pipeline empty, and under continuous
  // traffic it would otherwise wait forever (the device model caught that; on
  // hardware it is silent data decay). A prefetched port WRITE waits for the
  // pipeline for the same DQ reason as wr_ready.
  wire pf_take  = nxt_valid && !ref_pend && !(nxt_is_write && wblk);

  // FDSP (R112): port 0's read, taken from its request in the clock it rises, when nothing else is in the
  // controller (pend and the handoff empty; S_IDLE's earlier branches, refresh and the loader's write, idle)
  wire fd_go    = FDSP && (state == S_IDLE) && p_req[0] && !req_d[0] && !p_we[0] && (pend == '0) &&
                  !nxt_valid && !pf_sel && !ref_pend && !wr_pend;

  // THE TEN-WAY MUX, NAMED ONCE. Both readers -- the prefetch register and
  // the S_IDLE bypass -- use these wires and never index the arrays
  // themselves, so the synthesiser cannot build a second copy of the mux that
  // the S_SEL split was added to remove.
  wire [AW:1] pf_addr = addr_p[nxt_grant];
  wire [15:0] pf_din  = din_p[nxt_grant];
  wire [1:0]  pf_be   = be_p[nxt_grant];

  // A port is "granted" for telemetry while its transfer is in flight, not
  // merely on the cycle it was selected. Bandwidth is a question about
  // occupancy, and counting selection edges would report a fraction of it.
  // With the pipeline this is genuinely several ports at once, which is what
  // the telemetry is there to show.
  assign dbg_grant = inflight;
`ifdef M3_R3B
  assign wb_grant = grant;
`endif

  // SYNCHRONOUS RESET, DELIBERATELY, and it is about the pins rather than style.
  //
  // Template.qsf asks for `Fast Output Register=ON` on `SDRAM_*` so the command and
  // address registers sit in the I/O cells, where clock-to-output is short and
  // fixed. With an ASYNC reset the fitter refuses, sixteen times:
  //
  //   Warning (176279): Can't pack register node "sd_a[8]" into I/O pin
  //     "SDRAM_A[8]". The node cannot simultaneously use clear and load signals.
  //
  // A Cyclone V I/O register has one or the other. `sd_a` needs the load, so the
  // asynchronous clear is what has to go — as a synchronous reset it becomes part
  // of the D-side logic and the register itself can live in the pin.
  //
  // Safe here because clk_sys free-runs from the PLL and rst_n is held through
  // lock, so the first clocked edges after lock perform the reset. Nothing in this
  // controller needs to be reset while its clock is stopped.
  // (rh5) sd_a's S_DISPATCH write through the row hit's cell: P the hit's word (col_a: the HITRD block's write, which
  // the SDC chain keeps on a hit), Q the miss's (bank closed: trow, ACTIVATE; bank_pre_ok: 0, PRECHARGE; else col_a), both
  // without the hit; c1 picks by the hit's halves at one cell. The block's own sd_a stays for every other clock.
  logic [12:0] rh5_p, rh5_q, rh5_c1;
  always_comb begin
    rh5_p = col_a(xfer_addr);
    if (!bank_open[tbank]) rh5_q = 13'(trow);
    else if (pre_q) rh5_q = 13'h000;   // (bpt)
    else rh5_q = col_a(xfer_addr);
  end
  genvar rh5_k;
  // (cst) S_DISPATCH's column word: P stepped (a hit read of more than one word), Q as it is; the cell picks by the hit
  logic [COL_BITS:1] cst_p, cst_q, cst_c;
  always_comb begin
    cst_q = xfer_addr[COL_BITS:1];
    cst_p = cst_q;
    if (!is_write && rd_total != 4'd1) begin
      if (rd_wrap) cst_p[4:1] = xfer_addr[4:1] + 1'b1;
      else         cst_p      = xfer_addr[COL_BITS:1] + 1'b1;
    end
  end
  genvar cst_j;
  generate if (CSTE) begin : g_cst for (cst_j = 1; cst_j <= COL_BITS; cst_j = cst_j + 1) begin : g_b
    // (cs9) the hit from the internal tree's halves, picked by tbank[0] (u_h2's last select)
`ifdef CS9_FAULT
    // (lpk) mask with the repeated / constant pins folded (5 -> 3 live pins), the same function as wired
    m2_sdram_lut6 #(.M(64'hFF55AA00FF55AA00)) u_c (.i({cst_q[cst_j], cst_q[cst_j], cst_p[cst_j], tbank[0], cs9_ev, cs9_ev}), .o(cst_c[cst_j]));   // (a planted fault: the odd half never read)
`ifdef VERILATOR
    always_ff @(posedge clk) if (1'(cst_c[cst_j]) != 1'((64'hFF35CA00FF35CA00 >> {cst_q[cst_j], cst_q[cst_j], cst_p[cst_j], tbank[0], cs9_ev, cs9_ev}) & 64'd1))
      $fatal(1, "lpk: u_c against its old mask");
`endif
`else
    m2_sdram_lut6 #(.M(64'hFF35CA00FF35CA00)) u_c (.i({cst_q[cst_j], cst_q[cst_j], cst_p[cst_j], tbank[0], cs9_od, cs9_ev}), .o(cst_c[cst_j]));
`endif
  end end else begin : g_cstn assign cst_c = cst_q; end endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (CSTE && rst_n && state == S_DISPATCH && cst_c != ((row_hit_i && HITRD) ? cst_p : cst_q))
    $fatal(1, "m2_sdram: cst, the column step against the original choice");
`endif
  generate if (RH5E) begin : g_rh5 for (rh5_k = 0; rh5_k < 13; rh5_k = rh5_k + 1) begin : g_b
    m2_sdram_lut6 #(.M(64'hFF35CA00FF35CA00)) u_c (.i({rh5_q[rh5_k], rh5_q[rh5_k], rh5_p[rh5_k], rh2_t2, rh5_hh[rh5_k], rh5_hl[rh5_k]}), .o(rh5_c1[rh5_k]));
  end end else begin : g_rh5n assign rh5_c1 = '0; end endgenerate
`ifdef VERILATOR
  logic [12:0] sd_a_o;   // (rh5) the block's own sd_a, every write as it was
  always_ff @(posedge clk) begin
    if (!rst_n) begin










      ;
      ; ;
      ; ;
      ;
      ; ;
      ;
      for (int b = 0; b < NB; b++) begin ; ; end
      ; ;
      ;
      ; ; ; ; ; ; ;
      ; ; ; ;
      for (int b = 0; b < NB; b++) ;
      ; ; ;
      ; ; ;
      ; ; ;
      ; ;
      ; ; ;
      ;
      ; ; ; ;
      ; ; ; ;
      ;
      ; ; ; ;
      ; ; ; ;
      ;
    end else begin
      ;
      ;

      for (int q = 0; q < NP; q++) begin
        if (ack_cnt[q] != 0) ;
        else ;







        if (p_ack[q] && !ack_d[q]) ;
      end
      if (wr_ack && !wr_ack_d) ;
      if (wack_cnt != 0) ;
      else ;

      if (state == S_INIT) begin
        ;
        ;












        unique case (1'b1)
          ini_pre:   begin ; sd_a_o <= 13'h400; ; end
          ini_pre_d: begin ; sd_a_o <= 13'h400; ; end
          ini_ref:   begin ; ; end
          ini_ref_d: begin ; ; end
          ini_mrs, ini_mrs_d: begin
            ;
            ;
            ;





            sd_a_o <= {3'b000, 1'b0, 2'b00, 3'(CL), 1'b0, 3'b000};
          end
          ini_rdy: begin ; ; end
          default: ;
        endcase
      end else begin
        logic tv_set;
        tv_set = 1'b0;
        ;

        for (int b = 0; b < NB; b++)
          if (ras_cnt[b] != 0) begin
            ;
            if (ras_cnt[b] == 4'd1) ;
          end

        ;
        if (ref_cnt == ($clog2(T_REFI+1))'(T_REFI)) begin
          ;
          ;
        end

        for (int b = 0; b < NB; b++)
          if (rd_bank_cnt[b] != 0) begin
            ;
            if (rd_bank_cnt[b] == 4'd1) ;
          end


        ;
        if (HRL && hr_q) begin
          ;
          ;
        end


        if (!wr_pend || wr_inflight)  ;
        else if (wr_wait != 10'd511)  ;


        ;
        ;
        ;
        ;
        ;
        if (tag_v[0]) begin
          ;
          if (tag_last[0]) begin


























            if (tag_pr[0]) ;
            else case (tag_w[0][1:0])
              2'd0:    ;
              2'd1:    ;
              default: ;
            endcase
            ;
            ;
            ;
            ; ; ;
          end else if (tag_pr[0] ? tag_w[0][0] : (tag_w[0][1:0] == 2'd3)) begin





            ;
            ;
            ;
            ;
            ; ; ;
          end
        end



        ;
        if (dl_v) begin
          ;
          for (int k = 0; k < NP; k++) if (!SHD[k] && dl_p == PW'(k)) ;
          if (dl_lo) ;
          else begin
            ;
            ;
          end
        end




















        if (!nxt_valid && !pf_sel && !ref_pend && !wr_starved && rr_valid) begin



          ;
          ;
          ;

          ;
          ;
          for (int g = 0; g < NP; g++) if (arb_sel[g]) ;



          if (use_pri) begin
            ;
          end else begin
            ;


            ;
          end
          ;
        end else if (pf_sel) begin

          ;
          ;
          ;
          ;
          ;
        end

        case (state)
          S_IDLE: begin
            if (ref_pend && !pipe_busy && !ras_any) begin
              ;
              sd_a_o <= 13'h400;
              ;
              ;
              ;
              ;
            end else if (wr_go) begin   // (wrr v2)





              ;
              ;
              ;
              ;
              ;
              ;
              ;
              ; ;
              ;
              ;
            end else if (pf_take) begin






              ;
              ;
              ;
              ;
              ;
              ;
              ;
              ;
              ;
              ; ;
              ;
              ;



              ;
            end else if (pf_sel && !ref_pend && !(nxt_is_write && wblk)) begin















              ;
              ;
              ;
              ;
              ;
              ;
              ;
              ;
              ;
              ; ;
              ;
              ;
              ;
            end else if (FDSP) begin



              ;
              ;
              ;
              ;
              ;
              ;
              ;
              ; ;
              ;
              if (fd_go) begin
                ;
                ;
                if (!PRI[0]) ;
                ;
              end
            end
          end




























          S_SEL: begin
            ;
            ;
            ;
            ;
          end

          S_DISPATCH: begin



            ;




            ;
            if (HITRD) begin



              ;
              sd_a_o <= col_a(xfer_addr);
              ;
              ;
              ;
              ;
            end





            if (DSPC) ;
            if (row_hit_i && HITRD && !is_write) begin

              if (!SDC) ;
              ; tv_set = 1'b1;
              if (HRL) begin ; ; end
              else begin
                ;
                ;
              end
              ; ;
              if (rd_total == 4'd1) ;
              else begin
                ;
                if (rd_wrap) ;
                else         ;
              end
            end
            else if (row_hit_i)         ;
            else if (!bank_open[tbank]) begin
              if (DSPC) begin

                if (!SDC) begin
                  ;
                  ;
                  sd_a_o <= 13'(trow);
                end
                if (!BLC) begin
                  ;
                  ;
                  ;
                end
                ;
                ;
              end else ;
            end else if (DSPC && bank_pre_ok[tbank]) begin

              if (!SDC) begin
                ;
                ;
                sd_a_o <= 13'h000;
              end
              if (!BLC) ;
              ;
              ;
            end
            else                        ;










            if (SDC) begin
              if (row_hit && HITRD && !is_write) ;
              else if (row_hit) ;
              else if (!bank_open[tbank]) begin
                if (DSPC) begin ; ; sd_a_o <= 13'(trow); end
              end else if (DSPC && bank_pre_ok[tbank]) begin
                ; ; sd_a_o <= 13'h000;
              end
            end
            if (BLC && DSPC)
              for (int b = 0; b < NB; b++)
                if (tbank == BW'(b)) begin
                  if (!bank_open[b]) begin
                    ;
                    ;
                    ;
                  end else if (!bh[b] && bank_pre_ok[b]) ;
                end
          end













          S_MISS: begin


























            if (bank_pre_ok[dsp_bank]) begin
              ;
              ;
              sd_a_o <= 13'h000;
              ;
              ;
              ;
            end
          end

          S_PRE_XFER: begin
            if (wait_cnt == 0) ;
            else ;
          end

          S_ACT: begin
            ;
            ;
            sd_a_o <= 13'(trow);
            ;
            ;
            ;
            ;
            ;
            ;
          end

          S_RCD: begin
            if (wait_cnt == 0) ;
            else ;
          end

          S_WR: begin
            ;
            ;
            sd_a_o <= col_a(xfer_addr);

            if (MASK_ON_A) sd_a_o[12:11] <= ~be_r;




            ;
            ;
            ;
            if (4'(rd_issued + 4'd1) == rd_total) begin



              ;
              ;
            end else begin


              ; ;
              ;
              ;
              ;
            end
          end

          S_WRRC: begin
            if (wait_cnt == 4'(WRRC_N)) begin
              if (grant_is_wr) begin
                ;
                ;
              end else begin
                ;
                ;
              end
            end
            if (wait_cnt == 0) ;
            else ;
          end

          S_RD: begin


            ;
            ;





            sd_a_o <= col_a(xfer_addr);



            ; tv_set = 1'b1;





            ;
            ;
            ;
            ;
            ;
            ;
            ; ;
            if (4'(rd_issued + 4'd1) == rd_total) begin
































              ;

            end else begin








              if (rd_wrap) ;
              else         ;
            end
          end



          S_PRE1: begin
            ;
            sd_a_o <= 13'h400;
            ;
            ;
            ;
          end

          S_PRE_REF: begin
            if (wait_cnt == 0) begin
              ;
              ;
              ;
              ;
              ;
              ;
            end else ;
          end




          S_REF1: begin
            ;
            ;
            ;
            ;
          end

          S_REFW: begin
            if (wait_cnt == 0) ;
            else ;
          end

          default: ;
        endcase
        ;
      end
    end
  end
  /* verilator lint_off PROCASSINIT */
  logic rh5_on = 1'b0;
  /* verilator lint_on PROCASSINIT */
  always_ff @(posedge clk) if (!rst_n) rh5_on <= 1'b1;
  always_ff @(posedge clk) if (rst_n && rh5_on && sd_a != sd_a_o) $fatal(1, "m2_sdram: rh5, sd_a against the original block");
`endif
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      // cmd IS RESET AND THE OTHERS ARE NOT, deliberately.
      //
      // A synchronous reset did not let these pack into the I/O cells either —
      // Quartus counts it as a clear just the same, and the warning stayed at
      // sixteen. The clear has to be gone, not merely synchronous.
      //
      // cmd keeps its reset because a garbage command at power-up would be issued
      // to the device. sd_a, sd_ba and sd_dqm are don't-care whenever cmd is NOP,
      // and the init sequence writes all three before the first real command, so
      // their power-up value is unobservable.
      cmd <= C_NOP;
      sd_dq_o <= '0; sd_dq_oe <= 1'b0;
      state <= S_INIT; ready <= 1'b0;
      init_cnt <= 16'(INIT_NOP);
      ref_cnt <= '0; ref_pend <= 1'b0; ref_owe <= '0;
      bank_open <= '0;
      for (int b = 0; b < NB; b++) begin bank_row[b] <= '0; ras_cnt[b] <= '0; end
      ras_ok <= '1; rd_ok <= '1;       // R410: idle out of reset
      hr_q <= 1'b0;
      tag_v <= '0; tag_p <= '0; tag_w <= '0; tag_last <= '0; tag_pr <= '0; cen <= '0; pb_r <= 1'b0;   // (cinb8r) cap not reset: never read before written in its burst
      ack_cnt <= '0; wack_cnt <= '0; inflight <= '0; wr_inflight <= 1'b0;
      for (int b = 0; b < NB; b++) rd_bank_cnt[b] <= '0;
      p_ack <= '0; wr_ack <= 1'b0; pd_q <= '0;
      dl_v <= 1'b0; dl_p <= '0; dl_data <= '0;   // R557
      dls_p3 <= 1'b0; dls_1 <= 1'b0; dls_4 <= 1'b0;
      dl_lo <= 1'b0; p_lo <= '0;                  // R787
      dl_ak <= '0; wa_q <= '0; wr1 <= 1'b0;       // (dak)
      grant <= '0; grant_is_wr <= 1'b0; rr_mask <= '1;                  // R498
      pri_run <= '0;                                                    // R574
      rd_total <= 4'd1; rd_issued <= '0; wb_col <= 4'd1; wbx0 <= 4'd1; wbx1 <= 4'd1; rd_captured <= '0;
      is_write <= 1'b0; xfer_addr <= '0; din_r <= '0; be_r <= '0; pw_sw <= 1'b0; wr_ready_r <= 1'b0;   // (psw, wrr)
      wait_cnt <= '0;
      nxt_valid <= 1'b0; pf_sel <= 1'b0; nxt_grant <= '0; nxt_addr <= '0;
      nxt_din <= '0; nxt_be <= '0; nxt_total <= 4'd1; nxt_is_write <= 1'b0;
      wr_wait <= '0;
    end else begin
      // (cin) the read capture's slot write, outside the S_INIT test: no tag is live in S_INIT, so cap's enable
      // need not carry the state (x15 s6: state.S_INIT -> the 87-load cap enable -> cap[1], two hops, -1.120 ns)
      // (cinb8r) cap's writes are in their own block below (cen straight on each byte's enable)
      // (tsi) the read tags shift on every clock out of reset, outside the S_INIT test: S_INIT follows only reset,
      // which zeroes all six, and nothing writes them inside it, so shifting zeros there equals holding them; the CAS
      // writes further down still override (rq6 s6: state.S_INIT -> the six's 128-load enable -> cen / tag at X40 Y12, -0.938)
      tag_v    <= {1'b0, tag_v[RD_LAT-1:1]};
      tag_p    <= {PW'(0), tag_p[RD_LAT-1:1]};
      tag_w    <= {3'd0, tag_w[RD_LAT-1:1]};
      for (int k = 0; k < 4; k++) cen[k] <= {2{tag_v[1] && tag_w[1][1:0] == 2'(k)}};   // (cinb) the enable's next value
      tag_last <= {1'b0, tag_last[RD_LAT-1:1]};
`ifdef TSI_FAULT
      tag_pr   <= {state == S_INIT, tag_pr[RD_LAT-1:1]};   // (a planted fault: a 1 shifted in during S_INIT)
`else
      tag_pr   <= {1'b0, tag_pr[RD_LAT-1:1]};
`endif
      cmd      <= C_NOP;
      sd_dq_oe <= 1'b0;
      wr1      <= 1'b0;                           // (dak) set below only where S_WR enters S_WRRC
      for (int k = 0; k < NP; k++) wa_q[k] <= !grant_is_wr && grant == ($clog2(NP+1))'(k);

      for (int q = 0; q < NP; q++) begin
        if (ack_cnt[q] != 0) ack_cnt[q] <= ack_cnt[q] - 1'b1;
        else p_ack[q] <= 1'b0;
        // inflight must clear on the SAME edge as pend, not on the delivery
        // edge one cycle earlier. The mailbox clears pend when it observes the
        // ack rising, so clearing inflight at delivery opens a one-cycle window
        // where pend still holds the finished transaction and inflight no
        // longer blocks it — and the arbiter re-dispatches the completed
        // transaction's stale address. That returned the previous word for
        // every read, which looks like a broken data path and is not one.
        if (p_ack[q] && !ack_d[q]) inflight[q] <= 1'b0;
      end
      if (wr_ack && !wr_ack_d) wr_inflight <= 1'b0;
      if (wack_cnt != 0) wack_cnt <= wack_cnt - 1'b1;
      else wr_ack <= 1'b0;

      if (state == S_INIT) begin
        sd_dqm <= 2'b11;
        init_cnt <= init_cnt - 1'b1;
        // JEDEC bring-up: NOPs, precharge all, eight refreshes, mode register.
        // Spacing is generous rather than minimal; this runs once.
        // R581: the steps are decoded a cycle AHEAD, from init_cnt + 1, into
        // single flags -- init_cnt only ever counts down by one here -- so a
        // 16-bit compare no longer sits in front of cmd and sd_a (s311:
        // init_cnt -> cmd, -0.060 ns; s312: -> sd_a, -0.574 at 100 MHz).
        // The same step lands on the same count as before.
        // R891: each step goes to chip 0 (cs_sel 0) and, on a dual-chip
        // module, a cycle later to chip 1 (the *_d steps) -- the sequence
        // PSX_MiSTer's sdram.sv runs for the same module. Per chip the spacing
        // is unchanged: its refreshes ten cycles apart, its MRS 90 after the
        // last of them and 199 before ready.
        unique case (1'b1)
          ini_pre:   begin cmd <= C_PRE; sd_a <= 13'h400; cs_sel <= 1'b0; end
          ini_pre_d: begin cmd <= C_PRE; sd_a <= 13'h400; cs_sel <= 1'b1; end
          ini_ref:   begin cmd <= C_REF; cs_sel <= 1'b0; end
          ini_ref_d: begin cmd <= C_REF; cs_sel <= 1'b1; end
          ini_mrs, ini_mrs_d: begin
            cmd    <= C_MRS;
            cs_sel <= ini_mrs_d;
            sd_ba  <= 2'b00;
            // CAS LATENCY FROM THE PARAMETER, NOT A LITERAL. This was
            // 13'b000_0_00_010_0_000 -- CL2 hard-coded -- while `CL` was a
            // parameter used for every latency calculation in the file. Two
            // sources of truth for one number, and changing the parameter moved
            // the capture window without telling the device.
            sd_a  <= {3'b000, 1'b0, 2'b00, 3'(CL), 1'b0, 3'b000};
          end
          ini_rdy: begin ready <= 1'b1; state <= S_IDLE; end
          default: ;
        endcase
      end else begin
        logic tv_set;                   // a tag injected this cycle (pb_r)
        tv_set = 1'b0;
        sd_dqm <= 2'b00;

        for (int b = 0; b < NB; b++)
          if (ras_cnt[b] != 0) begin
            ras_cnt[b] <= ras_cnt[b] - 1'b1;
            if (ras_cnt[b] == 4'd1) ras_ok[b] <= 1'b1;   // R410: 0 next cycle
          end

        ref_cnt <= ref_cnt + 1'b1;
        if (ref_cnt == ($clog2(T_REFI+1))'(T_REFI)) begin
          ref_cnt  <= '0;
          if (RFD == 0) ref_pend <= 1'b1;
        end
        // (rfd) owed: + a tick, - a refresh served (S_PRE_REF's REFRESH); raised when quiet or RFD owed
        if (RFD != 0) begin
          ref_owe <= ref_owe + 4'(ref_cnt == ($clog2(T_REFI+1))'(T_REFI)) - 4'(state == S_PRE_REF && wait_cnt == 0);
          if (!ref_pend && ref_owe != 0 && (ref_owe >= 4'(RFD) || (pend == '0 && !wr_pend && !nxt_valid && !pf_sel)))
            ref_pend <= 1'b1;
        end

        for (int b = 0; b < NB; b++)
          if (rd_bank_cnt[b] != 0) begin
            rd_bank_cnt[b] <= rd_bank_cnt[b] - 1'b1;
            if (rd_bank_cnt[b] == 4'd1) rd_ok[b] <= 1'b1;   // R410
          end
        // HRL: the guard of the READ S_DISPATCH issued last clock, one count on (a READ from S_RD this clock, below,
        // loads the full count over it, as it did over the old load's first step)
        hr_q <= 1'b0;
        if (HRL && hr_q) begin
          rd_bank_cnt[hr_b] <= 4'(cap_depth - 1);
          rd_ok[hr_b]       <= 1'b0;
        end
        // (hrb) hr_b takes tbank on every clock, not only on S_DISPATCH's hit read: every reader of hr_b (bpt's
        // u_h01 / u_h, both copies, and the guard's load just above) is gated by hr_q, which is 1 only in the clock after
        // a hit read went out from S_DISPATCH, and then hr_b is that clock's tbank either way. The row hit no longer
        // reaches hr_b (u_h2 -> hr_b: r24Bida s6 -0.366, r24Aa2 s6 -0.162; u_h2 sat beside hr_b, 25 rows from the
        // state registers it also feeds). Zero cycles; hr_b's value differs only in clocks where nothing reads it.
`ifdef HRB_FAULT
        if (state != S_DISPATCH) hr_b <= tbank;   // (a planted fault: the dispatch clock's bank missed)
`elsif HRB_FAULT2
        hr_b <= (state == S_DISPATCH) ? tbank ^ BW'(1) : tbank;   // (a planted fault: the wrong bank read under hr_q)
`else
        hr_b <= tbank;
`endif

        // Saturating: it only has to say "long enough", not how long.
        if (!wr_pend || wr_inflight)  wr_wait <= '0;
        else if (wr_wait != 10'd511)  wr_wait <= wr_wait + 1'b1;

        // Read capture, driven entirely by the tag that travelled with the CAS.
        // (tsi) the tags' shifts are at the top of the out-of-reset branch, outside the S_INIT test
        if (tag_v[0]) begin
          // (cin) cap's write is at the top of the out-of-reset branch
          if (tag_last[0]) begin
            // The final word and its buffer write share an edge, so deliver
            // the staged word directly rather than reading back a stale slot.
            // The LAST word's index identifies the burst length, because a
            // burst of N always ends at index N-1: 0 is a single word, 1 is a
            // pair, 3 is the full four.
            //
            // The pair case exists for the TGP. It reads 32-bit words out of a
            // 16-bit memory, so one logical fetch is two SDRAM words, and
            // before this the `else` composed every non-single transfer from
            // FOUR capture slots -- a 2-word burst would have taken cap[1] and
            // cap[2] from whatever the previous transfer left there. Silent,
            // and wrong only in the upper half, which is the exponent and sign
            // of a float. Unused lanes are zeroed rather than left stale so a
            // consumer reading past what it asked for sees zero, not history.
            // R557: STAGED, NOT DELIVERED STRAIGHT FROM THE PIN REGISTER.
            // dq_r used to fan out to every port's 64-bit p_dout -- eleven
            // ports x four word slots -- and dq_r -> p_dout was the failing
            // clk_mem path on s265, s285 and s289 alike (13 paths each). A late
            // bit there is a wrong bit of read data, and port 10 is the texel
            // fetch: a corrupted texel is cached until its line is evicted,
            // which is a stripe that stays -- the grey and green lines seen on the board. Now
            // dq_r reaches one 64-bit stage; the port gets it a cycle later,
            // data and acknowledge still together.
            // R787: index 7 ends an eight-word read; its low two bits are 3,
            // so it takes the four-word arm with words 4-7 (cap is indexed by
            // the low two bits, and words 4-6 land where 0-2 were).
            if (tag_pr[0]) dl_data <= {32'd0, dq_r, cap[{tag_w[0][1], 1'b0}]};   // R107: a pair read's last pair
            else case (tag_w[0][1:0])
              2'd0:    dl_data <= {48'd0, dq_r};
              2'd1:    dl_data <= {32'd0, dq_r, cap[0]};
              default: dl_data <= {dq_r, cap[2], cap[1], cap[0]};
            endcase
            dl_p  <= tag_p[0];
            dl_v  <= 1'b1;
            dl_lo <= 1'b0;
            for (int k = 0; k < NP; k++) dl_ak[k] <= tag_p[0] == PW'(k);   // (dak)
            dls_p3 <= tag_pr[0] && tag_w[0][1]; dls_1 <= !tag_pr[0] && tag_w[0][1:0] == 2'd0; dls_4 <= !tag_pr[0] && tag_w[0][1];
          end else if (tag_pr[0] ? tag_w[0][0] : (tag_w[0][1:0] == 2'd3)) begin   // R107: every fourth word of a long read (8 or 16), every second of a pair read
            // R787: WORD 3 OF AN EIGHT-WORD READ (a four-word read's word 3 is
            // its last). Words 0-3 go to the stage now, before words 4-6
            // overwrite cap[0..2]; the stage is free -- the previous burst's
            // last word was at least S_IDLE..S_RD ago -- and the second half
            // reaches it four cycles from now.
            dl_data <= tag_pr[0] ? {32'd0, dq_r, cap[{tag_w[0][1], 1'b0}]} : {dq_r, cap[2], cap[1], cap[0]};
            dl_p    <= tag_p[0];
            dl_v    <= 1'b1;
            dl_lo   <= 1'b1;
            dl_ak   <= '0;                        // (dak) the first half: no acknowledge
            dls_p3  <= tag_pr[0] && tag_w[0][1]; dls_1 <= 1'b0; dls_4 <= !tag_pr[0];
          end
        end
        // R557: the stage's delivery. Bursts complete several cycles apart
        // (S_IDLE -> S_SEL -> S_DISPATCH -> S_RD between one's last tag and
        // the next's first), so the stage is never overwritten undelivered.
        p_lo <= '0;                                   // R787: one cycle
        if (dl_v) begin
          dl_v            <= 1'b0;
          dl_ak           <= '0;                      // (dak) cleared with dl_v
          for (int k = 0; k < NP; k++) if (!SHD[k] && dl_p == PW'(k)) pd_q[k] <= dl_x;   // SHD: pd_sh, below
          if (dl_lo) p_lo[dl_p] <= 1'b1;              // R787: the first half, no ack
        end
        // (dak) the delivery's acknowledge from dl_ak (dl_v && !dl_lo && dl_p == k), in the same place
        for (int k = 0; k < NP; k++)
`ifdef M3_DAK_FAULT
          if (dl_ak[k] && k != 1) begin
`else
          if (dl_ak[k]) begin
`endif
            p_ack[k]   <= 1'b1;
            ack_cnt[k] <= 2'(ACK_HOLD - 1);
          end

        // ------------------------------------------------- PREFETCH (R387)
        // THE FRONT OF A TWO-STAGE PIPELINE, AND IT RUNS CONCURRENTLY WITH
        // THE BACK. Arbitration used to sit in front of every transaction as
        // S_IDLE -> S_SEL -> S_DISPATCH: three cycles that issue no command
        // and move no data. On a four-word row hit that is 3 of 7 cycles; on a
        // conflict miss, 3 of 13. Doing them here, while the back stage is
        // still bursting the PREVIOUS transaction, hides all three.
        //
        // THE TEN-WAY MUX IS NOT DUPLICATED, AND THAT IS THE WHOLE
        // CONSTRAINT. addr_p[] is read in exactly one place -- the pf_sel
        // cycle below -- because S_SEL's comment records that every one of the
        // six worst setup paths in the design ran between two muxes inside
        // this module, and that splitting the mux into a cycle of its own is
        // what fixed them. A second reader of addr_p[] puts that path back.
        // The back stage is handed a settled register and never the array.
        //
        // The DEDICATED write port is deliberately not prefetched: wr_addr_p
        // is a plain register, not a mux, so selecting it in S_IDLE costs
        // nothing and the download path is left exactly as it was.
        if (!nxt_valid && !pf_sel && !ref_pend && !wr_starved && rr_valid) begin
          // The grant index alone, as S_IDLE did it. Reserving the port here
          // rather than at issue is what lets the back stage consume without
          // re-arbitrating; inflight[] stops it being selected twice.
          nxt_grant          <= rr_grant;
          nxt_is_write       <= we_gr;                                              // R959
          nxt_total          <= we_gr ? ((|(arb_sel & WB)) ? (long_gr ? 4'd8 : 4'd2) : 4'd1)   // WB: write bursts
                                      : long_gr ? ((|(arb_sel & WB & L16)) ? 4'd0 : 4'd8) : blen_gr;   // R787 (R959: blen_gr); R107: 0 is sixteen
          nxt_wrap           <= !we_gr && long_gr && (|(arb_sel & WB));                    // R104
          nxt_pair           <= !we_gr && long_gr && (|(arb_sel & WB & L16 & PAIR));       // R107
          nxt_pw2            <= PW2E && we_gr && long_gr && (|(arb_sel & WB & PW2 & pw2_p));   // (pw2)
          for (int g = 0; g < NP; g++) if (arb_sel[g]) inflight[g] <= 1'b1;   // R959: inflight[rr_grant]
          // R574: a priority grant leaves the rotation where it was, so the
          // other ports keep their order; it counts toward the cap only while
          // someone else is waiting.
          if (use_pri) begin
            pri_run <= oth_ready ? (pri_capped ? pri_run : pri_run + 1'b1) : '0;
          end else begin
            pri_run <= '0;
            // R498: the round-robin position is the registered mask -- bits at
            // or above the port after this one; all ones on the wrap.
            rr_mask            <= gr_above;   // R959: == ones << (rr_grant + 1), all ones at NP-1
          end
          pf_sel             <= 1'b1;
        end else if (pf_sel) begin
          // The mux, alone in a cycle. This is S_SEL, moved.
          nxt_addr  <= pf_addr;
          nxt_din   <= pf_din;
          nxt_be    <= pf_be;
          nxt_valid <= 1'b1;
          pf_sel    <= 1'b0;
        end

        case (state)
          S_IDLE: begin
            // (tbe) the take's and the bypass's din_r / be_r, without the refresh test (both legs need !ref_pend)
            // (xfa) xfer_addr in every S_IDLE clock (held before in the refresh's and the write port's: not read)
            if (!ref_pend && nxt_valid && !(nxt_is_write && wblk))               xfer_addr <= nxt_addr;
            else if (!ref_pend && pf_sel && !(nxt_is_write && wblk))             xfer_addr <= pf_addr;
            else if (FDSP)                                                       xfer_addr <= bhash(p_addr[0]);
            if (!ref_pend && !wr_go && (nxt_valid || pf_sel) && !(nxt_is_write && wblk)) begin   // (wrr v2)
              din_r <= nxt_valid ? nxt_din : pf_din;
              be_r  <= nxt_valid ? nxt_be : pf_be;
            end
            if (ref_pend && !pipe_busy && !ras_any) begin
              cmd       <= C_PRE;
              sd_a      <= 13'h400;             // A10: precharge all
              cs_sel    <= 1'b0;                // R891: chip 0, then S_PRE1 chip 1
              bank_open <= '0;
              wait_cnt <= 4'(T_RP - 1);
              state    <= DUAL ? S_PRE1 : S_PRE_REF;
            end else if (wr_go) begin   // (wrr v2)
              // THE DEDICATED WRITE PORT, ON ITS ORIGINAL PATH. WIDX is
              // selected here and S_SEL reads wr_addr_p, which is a plain
              // register and not the ten-way mux -- so this leg carries none
              // of the timing that the mux split was there to fix, and the
              // download stream behaves exactly as it did.
              grant       <= ($clog2(NP+1))'(WIDX);
              grant_is_wr <= 1'b1;
              wr_inflight <= 1'b1;
              is_write    <= 1'b1;
              rd_total    <= 4'd1;
              rd_wrap     <= 1'b0;
              rd_pair     <= 1'b0; rd_pw2 <= 1'b0;
              rd_issued   <= '0; wb_col <= 4'd1; wbx0 <= 4'd1; wbx1 <= 4'd1;
              rd_captured <= '0;
              state       <= S_SEL;
            end else if (pf_take) begin
              // THE HANDOFF: already arbitrated, already muxed. S_IDLE's
              // priority encoder and S_SEL's mux were run by the front stage
              // behind the previous burst, so this cycle only moves settled
              // registers. Refresh still outranks it -- pf_take carries the
              // !ref_pend that used to sit in this condition, and without it
              // the refresh waits forever under continuous traffic.
              grant       <= ($clog2(NP+1))'(nxt_grant);
              grant_is_wr <= 1'b0;
              is_write    <= nxt_is_write;
              rd_total    <= nxt_total;
              rd_wrap     <= nxt_wrap;
              rd_pair     <= nxt_pair; rd_pw2 <= nxt_pw2;
              // (tbe / xfa: din_r / be_r / xfer_addr at S_IDLE's head)
              rd_issued   <= '0; wb_col <= 4'd1; wbx0 <= 4'd1; wbx1 <= 4'd1;
              rd_captured <= '0;
              nxt_valid   <= 1'b0;
              // S_DISPATCH still sees a SETTLED xfer_addr for its row
              // comparator. That is the invariant S_SEL existed to protect and
              // it is preserved: the mux ran a cycle ago, in the front stage.
              state       <= S_DISPATCH;
            end else if (pf_sel && !ref_pend && !(nxt_is_write && wblk)) begin
              // THE IDLE BYPASS, AND IT EXISTS TO PAY A MEASURED DEBT.
              // Pipelining costs a cycle when there is nothing to hide it
              // behind: with one master running alone the front stage cannot
              // get ahead, so grant -> mux -> handoff -> dispatch is one cycle
              // longer than the S_IDLE -> S_SEL -> S_DISPATCH it replaced.
              // MEASURED, tb_m2_sdram, p0 alone: 0.301 -> 0.281 words/cyc
              // sequential, 0.212 -> 0.202 random. That is the i960's own port
              // when nothing else is asking, so it is not a corner case.
              //
              // pf_sel means the front stage is doing its mux cycle RIGHT NOW,
              // and pf_addr is therefore already valid combinationally --
              // nxt_grant was registered last cycle. So take it directly and
              // skip the handoff. nxt_valid was set by the front stage a few
              // lines above; clearing it here wins, because this assignment is
              // later in the same block.
              grant       <= ($clog2(NP+1))'(nxt_grant);
              grant_is_wr <= 1'b0;
              is_write    <= nxt_is_write;
              rd_total    <= nxt_total;
              rd_wrap     <= nxt_wrap;
              rd_pair     <= nxt_pair; rd_pw2 <= nxt_pw2;
              // (tbe / xfa: din_r / be_r / xfer_addr at S_IDLE's head)
              rd_issued   <= '0; wb_col <= 4'd1; wbx0 <= 4'd1; wbx1 <= 4'd1;
              rd_captured <= '0;
              nxt_valid   <= 1'b0;
              state       <= S_DISPATCH;
            end else if (FDSP) begin
              // R112 (FDSP): nothing else starts in this clock, so the fields of a port-0 read are loaded from
              // its request whether or not it rises (none of them is read in S_IDLE); only the state and the
              // grant's bookkeeping wait on fd_go, so the request is not in front of the address registers
              grant       <= '0;
              grant_is_wr <= 1'b0;
              is_write    <= 1'b0;
              rd_total    <= p_long[0] ? ((WB[0] && L16[0]) ? 4'd0 : 4'd8) : blen(0);
              rd_wrap     <= p_long[0] && WB[0];
              rd_pair     <= p_long[0] && WB[0] && L16[0] && PAIR[0]; rd_pw2 <= 1'b0;
              // (xfa: xfer_addr at S_IDLE's head)
              rd_issued   <= '0; wb_col <= 4'd1; wbx0 <= 4'd1; wbx1 <= 4'd1;
              rd_captured <= '0;
              if (fd_go) begin
                inflight[0] <= 1'b1;
                pri_run     <= '0;
                if (!PRI[0]) rr_mask <= {{(NP-1){1'b1}}, 1'b0};   // as a round-robin grant of port 0
                state       <= S_DISPATCH;
              end
            end
          end

          // THE ADDRESS SELECT, IN A CYCLE OF ITS OWN.
          //
          // Every one of the six worst setup paths in the design ran between
          // two muxes inside this module -- Mux5~0 to Mux3~0, -1.353 ns -- and
          // they are this: the arbitration cycle computed the round-robin
          // priority encoder AND then read a ten-way 25-bit address mux with
          // its result, into xfer_addr, in one clock. The Model 1 project met
          // the identical failure and wrote down the remedy: "the state machine
          // computing its address mux in the same cycle it drives the pins.
          // Registering the address select one cycle earlier removes most of
          // them", and recorded that the area lever is "a lottery ticket, not a
          // fix" -- which is exactly what five seed sweeps here had been.
          //
          // grant is now a registered index, so this cycle does the mux alone
          // and S_DISPATCH still sees a settled xfer_addr for its row
          // comparator.
          //
          // IT COSTS ONE CYCLE PER TRANSACTION AND THAT IS AFFORDABLE. The
          // 0.0797 transactions/cycle in tb_m2_sdram is the controller's
          // CEILING under a saturated fuzz bench, not the demand: the core runs
          // attract at ~95% speed and what throttles it is the i960's poll
          // loop, not memory. Trading a few percent of a ceiling we do not
          // approach for a timing violation on the clock everything depends on
          // is the right way round; the reverse is not.
          // REACHED ONLY BY THE DEDICATED WRITE PORT NOW. The port array's
          // ten-way mux moved to the prefetch stage; what is left here reads
          // three plain registers, so this path holds no mux at all.
          S_SEL: begin
            xfer_addr <= wr_addr_p;
            din_r     <= wr_din_p;
            be_r      <= wr_be_p;
            state     <= S_DISPATCH;
          end

          S_DISPATCH: begin
            // Writes NO cmd, by construction: that is the whole point. Both
            // fast legs settle only `state`, which is a register boundary, so
            // the row comparator reaches a flop and not the command pins.
            dsp_bank <= tbank;
            // R891: the chip this transaction's commands go to. Nothing of the
            // previous one is still to be issued here (its last READ or WRITE
            // went out before S_IDLE), and a chip keeps driving a read burst
            // already in flight when it is deselected.
            cs_sel   <= tbank[BW-1];
            if (HITRD) begin
              // R112: the READ's address and its tag's fields whatever the row (a NOP ignores them, and the
              // tag is valid only with tag_v: nothing else is at cap_depth - 1 in S_DISPATCH), so only the
              // command, tag_v and the counters wait on the row compare
              sd_ba      <= tba;
              begin if (!RH5E) sd_a       <= col_a(xfer_addr); end
              tag_p[cap_depth-1]    <= PW'(grant);
              tag_w[cap_depth-1]    <= 3'd0;
              tag_last[cap_depth-1] <= (rd_total == 4'd1);
              tag_pr[cap_depth-1]   <= rd_pair;
            end
            // DSPC: the row register takes the transaction's row in every dispatch, whatever is decided: on a hit it is
            // the row it holds; a closed bank is opened on it here; a bank open on another row is closed (here or in
            // S_MISS) and S_ACT writes this row again, and nothing reads bank_row between (row_hit, its one reader,
            // is this state's). So the 104 row registers' enable is the state and the bank's decode alone, not the
            // open flags' select (xfer_addr -> bank_open -> bank_row: 77-104 endpoints at -1.2 ns in DSPC's first fits)
            if (DSPC) bank_row[tbank] <= trow;
            if (row_hit_i && HITRD && !is_write) begin
              // R112: the first READ now (S_RD's first column: rd_issued is 0 here)
              if (!SDC) cmd <= C_READ;
              tag_v[cap_depth-1]    <= 1'b1; tv_set = 1'b1;
              if (HRL) hr_q <= 1'b1;   // (hrb) hr_b is tbank's copy of every clock (below)
              else begin
                rd_bank_cnt[tbank]  <= cap_depth;
                rd_ok[tbank]        <= 1'b0;
              end
              rd_issued  <= 4'd1; wb_col <= 4'd2; wbx0 <= 4'd2;
`ifdef WBX_FAULT
              wbx1 <= 4'd3;
`else
              wbx1 <= 4'd2;
`endif
              if (rd_total == 4'd1) state <= S_IDLE;
              else begin
                state <= S_RD;
                if (!CSTE) begin   // (cst) under CSTE the column takes the step cell's word at the block's end
                  if (rd_wrap) xfer_addr[4:1] <= xfer_addr[4:1] + 1'b1;
                  else         xfer_addr[COL_BITS:1] <= xfer_addr[COL_BITS:1] + 1'b1;
                end
              end
            end
            else if (row_hit_i)         state <= is_write ? S_WR : S_RD;
            else if (!bank_open[tbank]) begin
              if (DSPC) begin
                // (S_ACT's body, a clock sooner; tba, trow and tbank are xfer_addr's, as there)
                if (!SDC) begin
                  cmd       <= C_ACT;
                  sd_ba     <= tba;
                  begin if (!RH5E) sd_a      <= 13'(trow); end
                end
                if (!BLC) begin
                  bank_open[tbank] <= 1'b1;
                  ras_cnt[tbank]   <= 4'(T_RAS - 1);
                  ras_ok[tbank]    <= 1'b0;
                end
                wait_cnt  <= 4'(T_RCD - 1);
                state     <= S_RCD;
              end else state <= S_ACT;
            end else if (DSPC && pre_d) begin   // (bpt)
              // (S_MISS's body, a clock sooner, on tbank: dsp_bank is loaded with it at this edge)
              if (!SDC) begin
                cmd                 <= C_PRE;
                sd_ba               <= tbank[1:0];
                begin if (!RH5E) sd_a                <= 13'h000; end
              end
              if (!BLC) bank_open[tbank] <= 1'b0;
              wait_cnt            <= 4'(T_RP - 1);
              state               <= S_PRE_XFER;
            end
            else                        state <= S_MISS;
            // BLC (Model 3, sdb): the two writes above to bank tbank's registers, each bank from its own row register.
            // row_hit implies bank_open[tbank], so the ACTIVATE branch (after both row_hit branches) is exactly
            // !bank_open[tbank], with no compare; the PRECHARGE branch is bank_open[tbank] && bank_row[tbank] != trow &&
            // bank_pre_ok[tbank]. Per bank b (b == tbank the decode), bank_row[b] against trow: the 8:1 select of
            // bank_row is off these registers' paths (xfer_addr -> the select -> the compare -> row_hit -> bank_open,
            // 7 levels, -0.600 ns in r2b_s6; bank_open 107 of the row compare's failing endpoints over 55 fits).
            // Here, after the chain, as the writes were: they still override the counters' steps above.
            // SDC (sdc): the command registers' writes of the chain above, in a chain of their own on row_hit, after
            // the HITRD block's sd_ba / sd_a as before (different registers from the chain's, so the order between the two
            // chains does not matter)
            if (SDC) begin
              if (row_hit && HITRD && !is_write) cmd <= C_READ;
              else if (row_hit) ;
              else if (!bank_open[tbank]) begin
                if (DSPC) begin cmd <= C_ACT; sd_ba <= tba; begin if (!RH5E) sd_a <= 13'(trow); end end
              end else if (DSPC && pre_d) begin   // (bpt)
                cmd <= C_PRE; sd_ba <= tbank[1:0]; begin if (!RH5E) sd_a <= 13'h000; end
              end
            end
            if (BLC && DSPC)
              for (int b = 0; b < NB; b++)
                if (tbank == BW'(b)) begin
                  if (!bank_open[b]) begin
                    bank_open[b] <= 1'b1;
                    ras_cnt[b]   <= 4'(T_RAS - 1);
                    ras_ok[b]    <= 1'b0;
                  end else if (!bh[b] && pre_d) bank_open[b] <= 1'b0;   // (sdc: bh[b] is open && the compare; open here) (bpt: b is tbank)
                end
          end

          // Only a CONFLICT miss lands here -- bank open on the wrong row, the
          // one case that must issue PRECHARGE. A bank-closed miss goes
          // straight to S_ACT and pays nothing.
          //
          // MEASURED, tb_m2_sdram, transactions per cycle:
          //   0.079689  before the split
          //   0.077029  deferring every miss      -3.34%
          //   0.077531  deferring conflicts only  -2.66%
          // Splitting the bank-closed leg back out buys only half a point,
          // because with ten ports over four banks most misses ARE conflict
          // misses. The honest price of getting the row comparator off the
          // command path is ~2.7% of SDRAM throughput.
          S_MISS: begin
            // Precharge only the bank being reused: A10 low with the bank
            // address, not the precharge-all the first version used. tRAS is
            // owed from the ACTIVATE that opened this bank's row.
            // rd_bank_cnt IS REACHED NOW, AND IT WAS NOT BEFORE R387. This
            // comment used to say "defensive and, at this FSM's spacing, not
            // currently reachable", because the earliest a precharge could
            // follow that bank's last CAS was CAS -> S_IDLE -> S_DISPATCH ->
            // S_MISS. It was kept because "any future shortening of the
            // dispatch path would start truncating read bursts silently".
            //
            // R387 IS THAT SHORTENING: S_RD enters S_DISPATCH directly on the
            // last READ, so a following transaction to the SAME bank on a
            // different row reaches S_MISS while that bank's data is still in
            // flight. MEASURED: 24,542 blocked cycles in tb_m2_sdram, against
            // zero before.
            //
            // WHAT IT BUYS IS MARGIN, NOT JEDEC COMPLIANCE, and the difference
            // is the whole reason to write this down. Delete the rd_bank_cnt
            // term and the bench stays COMPLETELY GREEN -- 0 fails, 0
            // violations, and marginally faster -- because the device model
            // truncates only when a precharge lands INSIDE CL, and without the
            // guard it lands exactly AT CL. The guard holds it off for
            // cap_depth instead: CL plus the board round trip that rd_lat_sel
            // calibrates at boot. So the exposure is hardware-only, the same
            // class as R377 and R381, and no amount of simulation will show
            // it. That is precisely why it stays.
            if (pre_d) begin   // R409/R410: the same test, precomputed (bpt: dsp_bank is tbank in S_MISS)
              cmd                 <= C_PRE;
              sd_ba               <= dsp_bank[1:0];   // R891: the chip is cs_sel's
              sd_a                <= 13'h000;
              bank_open[dsp_bank] <= 1'b0;
              wait_cnt            <= 4'(T_RP - 1);
              state               <= S_PRE_XFER;
            end
          end

          S_PRE_XFER: begin
            if (wait_cnt == 0) state <= S_ACT;
            else wait_cnt <= wait_cnt - 1'b1;
          end

          S_ACT: begin
            cmd       <= C_ACT;
            sd_ba     <= tba;
            sd_a      <= 13'(trow);
            bank_row[tbank]  <= trow;
            bank_open[tbank] <= 1'b1;
            ras_cnt[tbank]   <= 4'(T_RAS - 1);
            ras_ok[tbank]    <= 1'b0;   // R410: cleared as the counter is loaded
            wait_cnt  <= 4'(T_RCD - 1);
            state     <= S_RCD;
          end

          S_RCD: begin
            if (wait_cnt == 0) state <= is_write ? S_WR : S_RD;
            else wait_cnt <= wait_cnt - 1'b1;
          end

          S_WR: begin
            cmd      <= C_WRITE;
            sd_ba    <= tba;
            sd_a     <= col_a(xfer_addr);   // A10 low inside col_a: keep row open
            // R891: the mask on A12:A11, where the module's DQM are wired
            if (MASK_ON_A) sd_a[12:11] <= ~be_r;
            // sd_dq_o's D input stays the plain din_r: a mux in front of it
            // becomes a synchronous load, and a register with a clear and a
            // load cannot pack into the I/O cell (R101: the write data then
            // reached the pins late and the board's ROM image was corrupt)
            sd_dq_o  <= din_r;
            sd_dq_oe <= 1'b1;
            sd_dqm   <= ~be_r;
            din_r    <= wb_din;                   // (dnr) every S_WR clock: the last column's load is never read
            be_r     <= wb_be;
            if (PW2E && pw_sw) begin              // (psw) the register, not rd_issued + 1 == rd_total
              // (pw2) the pair write's second target: S_DISPATCH decides its row as any transaction's; the same
              // columns again, column 0's word from the port now (wb_col 8: its low three bits are 0). rd_issued counts on
              // (8-15, wb_col its + 1 as everywhere) and the burst ends at sixteen (rd_total 0, as R107's reads)
              rd_pw2    <= 1'b0;
              rd_issued <= rd_issued + 1'b1; rd_total <= 4'd0; wb_col <= wb_col + 1'b1; wbx0 <= wbx0 + 1'b1; wbx1 <= wbx1 + 1'b1;
              xfer_addr[AW:COL_BITS+1] <= xfer_addr[AW:COL_BITS+1] ^ PW2_XH[AW:COL_BITS+1];   // (pwx) the second target
              xfer_addr[3:1]           <= 3'b000;   // its burst's first column (bits COL_BITS:4 hold; pwx v2)
              state     <= S_DISPATCH;
            end else
            if (4'(rd_issued + 4'd1) == rd_total) begin   // (rd_total 0: sixteen, R107)
              // Hold past tWR and tRAS before anything can precharge this row.
              // The row is left open on purpose: a download write stream is
              // sequential and the next word usually hits the same row.
              wait_cnt <= 4'(WRRC_N);
              state    <= S_WRRC;
              if (EAK) begin                      // (eak) the acknowledge now, not in S_WRRC's first clock
                if (grant_is_wr) begin
                  wr_ack   <= 1'b1;
                  wack_cnt <= 2'(ACK_HOLD - 1);
                end else begin
                  for (int k = 0; k < NP; k++) if (wa_q[k]) begin p_ack[k] <= 1'b1; ack_cnt[k] <= 2'(ACK_HOLD - 1); end
                end
              end
              wr1      <= 1'b1;                   // (dak) S_WRRC's first clock
            end else begin
              // WB: the next column, in the open row (as S_RD walks it); its
              // word and mask come from the port into din_r / be_r
              rd_issued <= rd_issued + 1'b1; wb_col <= wb_col + 1'b1; wbx0 <= wbx0 + 1'b1; wbx1 <= wbx1 + 1'b1;
              xfer_addr[COL_BITS:1] <= xfer_addr[COL_BITS:1] + 1'b1;
            end
          end

          S_WRRC: begin
            if (wr1 && !EAK) begin                // (dak) wait_cnt at its start value: S_WRRC's first clock (not with EAK)
              if (grant_is_wr) begin
                wr_ack   <= 1'b1;
                wack_cnt <= 2'(ACK_HOLD - 1);
              end else begin
`ifdef M3_DAK_FAULT2
                for (int k = 0; k < NP; k++) if (wa_q[k] && 1'b0) begin
`else
                for (int k = 0; k < NP; k++) if (wa_q[k]) begin   // (dak) grant's decode, a clock early
`endif
                  p_ack[k]    <= 1'b1;
                  ack_cnt[k]  <= 2'(ACK_HOLD - 1);
                end
              end
            end
            if (wait_cnt == 0) state <= S_IDLE;
            else wait_cnt <= wait_cnt - 1'b1;
          end

          S_RD: begin
            // One READ per cycle. The last one carries A10, requesting
            // auto-precharge, so the row closes without a separate command.
            cmd        <= C_READ;
            sd_ba      <= tba;
            // A10 low: the row stays open so the next transfer to it can skip
            // PRECHARGE and ACTIVATE entirely. A10 is the auto-precharge bit
            // and the column is nine bits, so A9 is padded explicitly — a
            // packing of {3'b000, x, col} would land x on A9, which the device
            // ignores.
            sd_a       <= col_a(xfer_addr);
            // Injected at the selected depth, not at the top of the
            // pipeline: the tag reaches slot 0 after cap_depth cycles, which
            // is what decides which bus word is called word 0.
            tag_v[cap_depth-1]    <= 1'b1; tv_set = 1'b1;
            // PW BITS. This took grant[2:0] -- three bits for a ten-port
            // controller -- so ports 8 and 9 were tagged as 0 and 1 and their
            // read data was delivered to, and acknowledged on, the i960's own
            // port. Widening the tag's DECLARATION is not enough; this is the
            // assignment that did the truncating.
            tag_p[cap_depth-1]    <= PW'(grant);
            tag_w[cap_depth-1]    <= rd_issued[2:0];   // R787: three bits
            tag_last[cap_depth-1] <= (4'(rd_issued + 4'd1) == rd_total);
            tag_pr[cap_depth-1]   <= rd_pair;
            rd_bank_cnt[tbank]    <= cap_depth;
            rd_ok[tbank]          <= 1'b0;   // R410
            rd_issued  <= rd_issued + 1'b1; wb_col <= wb_col + 1'b1; wbx0 <= wbx0 + 1'b1; wbx1 <= wbx1 + 1'b1;
            if (4'(rd_issued + 4'd1) == rd_total) begin   // (rd_total 0: sixteen, R107)
              // R387: STRAIGHT INTO THE NEXT TRANSACTION, NOT BACK TO
              // ARBITRATION. The row stays open, the data still in flight is
              // the tag pipeline's problem, and the front stage has already
              // arbitrated and muxed the next transaction -- so S_IDLE and
              // S_SEL have nothing left to do and are skipped entirely. This
              // is where the three hidden cycles are actually cashed in.
              //
              // wr_ready is checked so the dedicated write port keeps the
              // priority it has in S_IDLE; in practice it is false here,
              // because the burst just issued leaves the pipeline busy.
              // R391: BACK TO S_IDLE, NOT STRAIGHT INTO S_DISPATCH.
              //
              // R387 jumped from here into the next transaction on the last
              // READ, saving a third cycle and cutting the gap between two
              // bursts' read tags to ONE -- the documented minimum, with the
              // file's own note saying "one would have been enough". It also
              // put the next transaction's S_MISS one cycle closer to the
              // previous bank's last CAS.
              //
              // IT HUNG THE CORE ON HARDWARE, TWICE (s62, s71), and simulation
              // cannot see why: 4M cycles with a deadlock watchdog shows no
              // stall over 51 cycles, and a 2M-cycle read-only integrity soak
              // under full contention returns the written image exactly. No
              // deadlock, no corruption, a dead board. That is the R377/R381
              // signature.
              //
              // So the fast path goes and the prefetch stays. S_IDLE is back in
              // the dispatch path, the tag gap is two, and the pipeline still
              // hides S_SEL: 0.420 -> 0.476 words/cyc, +13.3% of the +28.6%.
              // If the board is well with this, the fast path is what broke it
              // and comes back under its own test; if it still hangs, the
              // prefetch itself is at fault and this narrows it to that.
              state <= S_IDLE;

            end else begin
              // Bursts wrap inside the open row: incrementing the full address
              // would walk off the end of the row on the last column and read
              // from a row that was never activated.
              //
              // The increment is skipped on the LAST read so it cannot fight
              // the xfer_addr load above -- the incremented value was never
              // read by anything, and leaving both assignments live would make
              // the burst address depend on statement order in this block.
              if (rd_wrap) xfer_addr[4:1] <= xfer_addr[4:1] + 1'b1;          // R104: inside the line
              else         xfer_addr[COL_BITS:1] <= xfer_addr[COL_BITS:1] + 1'b1;
            end
          end

          // R891: THE SECOND CHIP'S PRECHARGE-ALL, the cycle after the first's.
          // tRP is counted from here, which is the later of the two.
          S_PRE1: begin
            cmd      <= C_PRE;
            sd_a     <= 13'h400;
            cs_sel   <= 1'b1;
            wait_cnt <= 4'(T_RP - 1);
            state    <= S_PRE_REF;
          end

          S_PRE_REF: begin
            if (wait_cnt == 0) begin
              cmd       <= C_REF;
              cs_sel    <= 1'b0;               // R891: chip 0, then S_REF1 chip 1
              bank_open <= '0;
              ref_pend  <= 1'b0;
              wait_cnt <= 4'(T_RC - 1);
              state    <= DUAL ? S_REF1 : S_REFW;
            end else wait_cnt <= wait_cnt - 1'b1;
          end

          // R891: THE SECOND CHIP'S REFRESH, the cycle after the first's -- one
          // row of each chip per T_REFI, so every row of both inside 8192 x
          // T_REFI. tRC is counted from here, the later of the two.
          S_REF1: begin
            cmd      <= C_REF;
            cs_sel   <= 1'b1;
            wait_cnt <= 4'(T_RC - 1);
            state    <= S_REFW;
          end

          S_REFW: begin
            if (wait_cnt == 0) state <= S_IDLE;
            else wait_cnt <= wait_cnt - 1'b1;
          end

          default: state <= S_IDLE;
        endcase
        pb_r <= (|tag_v[RD_LAT-1:1]) || tv_set;
        // (wrr v2 / v3) with WTA, this clock's READ is left to wb_r && pb_r (S_IDLE's wr_go)
        wr_ready_r <= wr_pend_nx && !(wr_inflight && !(wr_ack && !wr_ack_d)) && !((|tag_v[RD_LAT-1:1]) || (WTA == 0 && tv_set));
        // (wta v3) rq_age: clocks since the READ, from cmd (1 in the clock after the one where cmd shows it)
        rq_age <= (cmd == C_READ) ? 4'd1 : (rq_age == 4'd15 ? 4'd15 : rq_age + 4'd1);
        // (psw) a pair's first burst: eight S_WR clocks, rd_issued 0-7, rd_total 8; the switch is at 7
        pw_sw  <= PW2E && state == S_WR && rd_pw2 && rd_issued == 4'd6;
        wb_r   <= tv_set || (cmd == C_READ) || (rq_age < 4'(WTA - 2));   // (wta v3)
      end
    end
    // (rh5) in the dispatch clock (out of reset) sd_a takes the hit's cell; the block's own dispatch writes of sd_a
    // (HITRD's col_a, the SDC chain's ACTIVATE and PRECHARGE words) are under !RH5E above
    if (RH5E && rst_n && state == S_DISPATCH) sd_a <= rh5_c1;
    if (CSTE && rst_n && state == S_DISPATCH) xfer_addr[COL_BITS:1] <= cst_c;   // (cst)
  end

`ifdef VERILATOR
  // (dak) the one-hots against what they replace, every clock out of reset
  always_ff @(posedge clk) if (rst_n && dl_ak != ((dl_v && !dl_lo) ? NP'(1) << dl_p : NP'(0)))
    $fatal(1, "m2_sdram: dak, dl_ak is not dl_v && !dl_lo && dl_p's one-hot");
  always_ff @(posedge clk) if (rst_n && wr1 != (state == S_WRRC && wait_cnt == 4'(WRRC_N)))
    $fatal(1, "m2_sdram: dak, wr1 is not S_WRRC's first clock");
  always_ff @(posedge clk) if (rst_n && wr1 && !grant_is_wr && wa_q != NP'(1) << grant)
    $fatal(1, "m2_sdram: dak, wa_q is not grant's one-hot in S_WRRC's first clock");
`endif
`ifdef VERILATOR
  // (pw2) one PW2 port at most; the second target in another bank than the first; a pair only on a write burst
  initial if ($countones(PW2) > 1 || (PW2 & ~WB) != '0) $fatal(1, "m2_sdram: pw2, PW2 must be one WB port");
  always_ff @(posedge clk)
    if (rst_n && PW2E && state == S_WR && rd_pw2 && 4'(rd_issued + 4'd1) == rd_total && xfer_addr[3:1] != 3'd7)
      $fatal(1, "m2_sdram: pwx, the first burst not eight-column aligned");
  initial if (PW2E && (PW2_XH[COL_BITS:1] != '0 || PW2_XH[AW:AW-BW+1] == '0)) $fatal(1, "m2_sdram: pwx, PW2_X must leave the column and change the bank");
  always_ff @(posedge clk)
    for (int k = 0; k < NP; k++)
      if (rst_n && PW2[k] && p_req[k] && !req_d[k] && p_pw2[k] && bhash(p_addr[k] ^ AW'(PW2_X)) != (bhash(p_addr[k]) ^ PW2_XH))
        $fatal(1, "m2_sdram: pwx, the second target is not bhash's image of the first XOR PW2_X (CSW's window?)");
  always_ff @(posedge clk)
    if (rst_n && PW2E && rd_pw2 && (state == S_RD || (state == S_WR && (!is_write || rd_total != 4'd8)))) $fatal(1, "m2_sdram: pw2 outside an eight-column write");
`endif
`ifdef VERILATOR
  // (psw) the register against the test it replaces, every clock out of reset
  always_ff @(posedge clk) if (rst_n && state != S_INIT && PW2E && pw_sw != (state == S_WR && rd_pw2 && 4'(rd_issued + 4'd1) == rd_total))
    $fatal(1, "m2_sdram: psw, pw_sw is not S_WR && rd_pw2 && rd_issued + 1 == rd_total");
`endif
`ifdef VERILATOR
  // (wrr) the register against wr_ready in every S_IDLE clock
  always_ff @(posedge clk) if (rst_n && state == S_IDLE && wr_go != wr_ready) $fatal(1, "m2_sdram: wrr, wr_go is not wr_ready in S_IDLE");
`endif
`ifdef VERILATOR
  // (tbe) the premise: the front stage's two flags never both set
  always_ff @(posedge clk) if (rst_n && nxt_valid && pf_sel) $fatal(1, "m2_sdram: tbe, nxt_valid and pf_sel both set");
`endif
`ifdef VERILATOR
  // (rfd) never more owed than RFD + 1 (a tick may land while the forced one waits for S_IDLE)
  always_ff @(posedge clk) if (rst_n && RFD != 0 && ref_owe > 4'(RFD + 1)) $fatal(1, "m2_sdram: rfd, %0d refreshes owed", ref_owe);
`endif
`ifdef VERILATOR
  logic wb_seen = 1'b0;
  logic [3:0] wb_age = 4'd15;   // (v3) v1's rq_age, for the check: 0 while cmd shows a READ
  always_ff @(posedge clk) begin
    if (rst_n && cmd == C_READ) wb_seen <= 1'b1;   // (from the first READ: rq_age and wb_r are not stepped in S_INIT)
    // (v3) against v1's age, kept here: 0 in the clock after a READ is registered
    if (WTA != 0 && wb_seen && wb_r != (((cmd == C_READ) ? 4'd0 : wb_age) < 4'(WTA - 1))) $fatal(1, "m2_sdram: wta v3, wb_r is not the v1 compare");
    wb_age <= (cmd == C_READ) ? 4'd1 : (wb_age == 4'd15 ? 4'd15 : wb_age + 4'd1);
  end
`endif
`ifdef VERILATOR
  // (wta) a WRITE command never within CL + 1 clocks after a READ command (its word must be off DQ)
  int unsigned wta_rd_at, wta_cyc;
  initial begin wta_rd_at = 0; wta_cyc = 0; end
  always_ff @(posedge clk) begin
    wta_cyc <= wta_cyc + 1;
    if (rst_n && cmd == C_READ) wta_rd_at <= wta_cyc;
    if (rst_n && WTA != 0 && cmd == C_WRITE && wta_rd_at != 0 && wta_cyc - wta_rd_at < CL + 2)
      $fatal(1, "m2_sdram: wta, a WRITE %0d clocks after a READ", wta_cyc - wta_rd_at);
    if (WTA == 1 || WTA == 2) $fatal(1, "m2_sdram: wta, WTA must be 0 or 3 or more");
  end
`endif
`ifdef VERILATOR
  // DCHIP1: in every state that reads the row state's index, the transaction's chip bit is set
  always_ff @(posedge clk)
    if (rst_n && DUAL && DCHIP1 && !xfer_addr[AW] &&
        (state == S_DISPATCH || state == S_MISS || state == S_PRE_XFER || state == S_ACT || state == S_RCD ||
         state == S_RD || state == S_WR || state == S_WRRC))
      $fatal(1, "m2_sdram: DCHIP1, a transaction on chip 0");
`endif

endmodule

// (sdc) one six-input LUT as a cell of its own (the CPU's ppc_lut6c pattern, A1): under Quartus a Cyclone
// V lcell_comb with the mask and dont_touch, so synthesis and physical synthesis neither share its terms with other logic
// nor split it; in simulation the mask read at the inputs. Every input must be a signal.
module m2_sdram_lut6 #(parameter logic [63:0] M = 64'd0) (input logic [5:0] i, output logic o);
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
