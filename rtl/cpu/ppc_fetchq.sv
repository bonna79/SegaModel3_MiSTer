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
// The fetch queue's storage: four entries of instruction, PC, predicted bit
// and predecode, in flip-flops, in order with the head always in entry 0.
// Decode reads entry 0 directly, with no read mux (R23 timing), and the early
// hazard logic reads entry 1, the head after a pop. Entries 0 and 1 are
// registers that shift on a pop; entries 2 and 3 are a two-slot ring (rp:
// the slot holding entry 2) that never moves on a pop, so the pop, decode's
// late decision, drives entries 0 and 1 and one pointer bit instead of all
// four entries (R63: the pop's fanout led the full builds' worst paths).
// Quartus made a RAM block of an earlier indexed form, so RAM recognition is
// switched off for this module alone (the core's MLAB files keep it).
//
// F2 = 1 (two-word fetch, D-30): a second word (we2, w2_*) may be pushed
// behind the first, into the entry after it. The core asks for two words
// only when the queue holds at most two at the answer, so a pair lands at
// counts 0, 1 or 2. The ring keeps its rule that its slots are written by the
// count alone: at count 1 the second word goes to slot rp (entry 2 unless a
// pop moves it to entry 1, which h1 takes), at count 2 the pair fills both
// slots, and a pop there turns the ring (rp) so the second word is entry 2.

// (MLR) RAM recognition is left on for this module: the entity-level OFF reaches ppc_fq_ring below and keeps the
// ring in flip-flops (sa/fq1); rg is not read with MLR = 1 and rpd (2 x 79, 6 bits read) is not taken as a
// memory (sa/fq2: 288 MLAB bits, the ring's alone)
module ppc_fetchq #(
  parameter int PDW = 5,                 // predecode bits per entry
  parameter bit F2  = 1'b0,              // a second word per push (above)
  parameter int NPOP = 4,                // copies of the pop: NPOP / 2 slices of entry 0 and of entry 1 (below)
  // MLR = 1 (one-word fetch only): the ring's two slots in an MLAB read at rp with no output register (ppc_fq_ring,
  // below), so entry 2 comes from the memory's read instead of a 2:1 of 2 x EW flip-flops. The look-ahead's
  // predecode of entries 2 and 3 (r2_pd, r3_pd) stays in flip-flops beside it (only its CR / CTR bits are read).
  // Same registers loaded at the same edges with the same values: the queue is cycle-identical either way
  parameter bit MLR = 1'b1,
  parameter bit PEN = 1'b0,              // (qen) entry 0's enables from the core's cells (pen), below
  parameter bit P1E = 1'b0               // (q1e) entry 1's enable / select from the core's cells (pe1 / ps1), below
)(
  input  logic        clk,
  input  logic        clear,         // a hard redirect: the queue empties
  input  logic        we,            // push, after the live entries
  input  logic [31:0] w_insn,
  input  logic [31:0] w_pc,
  input  logic        w_pred,
  input  logic [PDW-1:0] w_pd,       // predecode, carried with the word (ppc_core.sv)
  input  logic        we2,           // F2: the next word too, behind it
  input  logic [31:0] w2_insn,
  input  logic [31:0] w2_pc,
  input  logic        w2_pred,
  input  logic [PDW-1:0] w2_pd,
  input  logic [NPOP-1:0] pop,       // decode took the head: a copy for each slice of entries 0, 1 (pop[0] also counts)
  input  logic [NPOP/2-1:0] pen,     // (PEN) entry 0's slice enables, pop[j] || o[0] (pop[1 .. NPOP/2-1] unused then)
  output logic        o0,            // (PEN) o[0], the queue empty, for the core's enable cells
  input  logic [NPOP/2-1:0] pe1,     // (P1E) entry 1's slice enables, pop || o[1]
  input  logic [NPOP/2-1:0] ps1,     // (P1E) entry 1's slice selects, pop && !o[2] (entry 2, else the arriving word)
  output logic        o1,            // (P1E) o[1] and o[2], for the core's cells
  output logic        o2,
  output logic [2:0]  count,
  output logic        nz,            // (qnz) count != 0 and count >= 2 as registers, from cnt_n (below)
  output logic        g1,
  output logic [31:0] r_insn,
  output logic [31:0] r_pc,
  output logic        r_pred,
  output logic [PDW-1:0] r_pd,
  output logic [31:0] r1_insn,       // entry 1: the head after a pop
  output logic [PDW-1:0] r1_pd,
  output logic [PDW-1:0] r2_pd,      // entries 2 and 3's predecode (the CR look-ahead's scan)
  output logic [PDW-1:0] r3_pd,
  // a copy of entry 0's register fields and the predecode's low three bits,
  // {insn[25:11], pd[2:0]} (ppc_pkg pd_t: sh), for the GPR file's read
  // addresses: a register of its own, so the array's address is not on the
  // queue head's wide nets
  output logic [17:0]    r_rf
);

  // entries 0 and 1: {insn, pc, pred, predecode}; the ring's two slots
  localparam int EW = 65 + PDW;
  wire  [EW-1:0] h0, h1;                               // (the slices' registers, below)
  logic [EW-1:0] rg [0:1];
  logic          rp;
  logic [2:0]    cnt;
  wire  [EW-1:0] w_e = {w_insn, w_pc, w_pred, w_pd};
  wire  [EW-1:0] w2e = {w2_insn, w2_pc, w2_pred, w2_pd};
  wire           p2  = F2 && we2;
  wire  [EW-1:0] r2;                                   // entry 2
  logic [PDW-1:0] rpd [0:1];                           // (MLR) the ring's predecode in flip-flops, for r2_pd / r3_pd

  // Each entry's next value for both cases, the pop choosing last (R23
  // timing). The push goes to entry cnt - pop: entry 0 or 1 is chosen with
  // the pop; the ring's slots are written by count alone (slot rp when cnt =
  // 2, which is free if the pop sends the word to entry 1 instead; the other
  // slot when cnt = 3, entry 3 without a pop or entry 2 after one, where rp
  // moves), so the pop is not in their enables. A push at cnt = 4 does not
  // happen (the core issues a fetch only into a free slot).
  //
  // The arriving word is written into the entry the push would take whether
  // or not there is a push: that entry is free, and stays unused without
  // one. So the push (from i_valid and the redirect, late) is only in the
  // count, not in the entries' selects. Those come from a one-hot copy of
  // the count, o[k] = (cnt == k), registered.
  logic [3:0]    o;
  // (the count after the push for both values of the pop, the pop choosing
  // last: it is decode's late decision, and the one-hot copy below is behind it)
  wire  [2:0]    cnt_a = cnt + {2'd0, we} + {2'd0, p2};
  wire  [2:0]    cnt_b = cnt_a - 3'd1;
  wire  [2:0]    cnt_n = clear ? 3'd0 : pop[0] ? cnt_b : cnt_a;
  always_ff @(posedge clk) begin
    cnt <= cnt_n;
    o   <= clear ? 4'b0001 : pop[0] ? (4'b0001 << cnt_b[1:0] & {4{!cnt_b[2]}}) : (4'b0001 << cnt_a[1:0] & {4{!cnt_a[2]}});
    if (pop[0] && ((!o[0] && !o[1] && !o[2]) || (o[2] && p2))) rp <= !rp;  // cnt >= 3, or a pair at 2
    if (!MLR) begin
      if (F2 && o[1]) rg[rp] <= w2e;
      if (o[2]) rg[rp]  <= w_e;
      if (F2 && o[2]) rg[!rp] <= w2e;
      if (o[3]) rg[!rp] <= w_e;
    end else begin
      if (o[2]) rpd[rp]  <= w_e[PDW-1:0];
      if (o[3]) rpd[!rp] <= w_e[PDW-1:0];
    end
  end
  // (MLR) the ring as one MLAB: one write a clock (o is one-hot, F2 = 0: slot rp at count 2, slot !rp at count 3,
  // written whether or not there is a push, as above), read at rp. Its one read-during-write case, the write at
  // count 2 into slot rp, is never taken: at count 2 entry 1's next value is the arriving word, not entry 2
  generate if (MLR) begin : g_mlr
    ppc_fq_ring #(.W (EW)) u_rg (.clk (clk), .we (o[2] || o[3]), .wa (o[2] ? rp : !rp), .wd (w_e), .ra (rp), .rd (r2));
`ifdef VERILATOR
    initial if (F2) $fatal(1, "ppc_fetchq: MLR needs F2 = 0");
`endif
  end else begin : g_ffr
    assign r2 = rg[rp];
  end
  endgenerate
  // r_rf: a copy of entry 0's register fields and pd[2:0], loaded as entry 0
  // is (preserve keeps it a register of its own), for the GPR file's read
  // addresses. (A flat six-input form of entries 0 and 1, tried in round 2 of
  // the 100 MHz pass, put the pop through a LUT in front of every entry bit
  // and made the pop's paths worse: reverted.)
  generate if (!F2) begin : g_flat
    localparam int IB = EW - 32;                      // the word's bit 0 in an entry
    (* preserve *) logic [17:0] h0r;
    always_ff @(posedge clk)
      if (PEN) begin
        if (pen[1])     h0r <= (o[0] || o[1]) ? {w_e[IB+25:IB+11], w_e[2:0]} : {h1[IB+25:IB+11], h1[2:0]};
      end else if (pop[1]) h0r <= o[1] ? {w_e[IB+25:IB+11], w_e[2:0]} : {h1[IB+25:IB+11], h1[2:0]};
      else if (o[0])  h0r <= {w_e[IB+25:IB+11], w_e[2:0]};
    assign r_rf = h0r;
`ifdef VERILATOR
    always_ff @(posedge clk) if (cnt != 3'd0 && h0r != {h0[IB+25:IB+11], h0[2:0]}) $fatal(1, "fetch queue r_rf copy");
`endif
  end else begin : g_f2
    assign r_rf = {h0[EW-7:EW-21], h0[2:0]};
  end
  endgenerate
  // Entries 0 and 1 in NPOP / 2 slices each, slice j of entry 0 on pop[j] and of entry 1 on pop[NPOP / 2 + j], so
  // each copy of the pop drives one slice's selects (with four copies, a half of entry 0, 62 bits, was 96
  // loads on one copy, 2.3 ns at 100 MHz, g1_s2)
  localparam int NS = NPOP / 2;
  genvar j;
  generate
    for (j = 0; j < NS; j++) begin : g_sl
      localparam int LO = j * EW / NS;
      localparam int HI = (j + 1) * EW / NS - 1;
      logic [HI-LO:0] e0, e1;
      always_ff @(posedge clk) begin
        if (PEN) begin
          if (pen[j])        e0 <= (o[0] || o[1]) ? w_e[HI:LO] : e1;
        end else if (pop[j]) e0 <= o[1] ? w_e[HI:LO] : e1;
        else if (o[0])       e0 <= w_e[HI:LO];
        if (P1E) begin
          if (pe1[j])        e1 <= ps1[j] ? r2[HI:LO] : w_e[HI:LO];
        end else if (pop[NS + j]) e1 <= o[2] ? w_e[HI:LO] : (F2 && o[1]) ? w2e[HI:LO] : r2[HI:LO];
        else if (o[1])       e1 <= w_e[HI:LO];
        else if (F2 && o[0]) e1 <= w2e[HI:LO];
      end
      assign h0[HI:LO] = e0;
`ifdef VERILATOR
      // (q1e) entry 1 loaded today's way from the count's pop, beside it: equal every cycle from power-up
      logic [HI-LO:0] e1t;
      always_ff @(posedge clk) begin
        if (pop[0])          e1t <= o[2] ? w_e[HI:LO] : r2[HI:LO];
        else if (o[1])       e1t <= w_e[HI:LO];
      end
      always_ff @(posedge clk) if (P1E && e1t != e1) $fatal(1, "q1e: entry 1 against today's load");
`endif
      assign h1[HI:LO] = e1;
    end
  endgenerate
`ifdef VERILATOR
  logic [1:0] cleared;                                 // (the copies agree from the first clear on;
  always @(posedge clk) begin                          //  a simulation flag, starts at 0)
    if (clear) cleared <= 2'b11;
    if (cleared == 2'b11 && !clear && o != (cnt[2] ? 4'd0 : 4'b0001 << cnt[1:0])) $fatal(1, "fetch queue count copy");
    if (!clear && p2 && (cnt > 3'd2 || !we)) $fatal(1, "fetch queue: a second word at count %0d", cnt);
    if (!clear && cnt_n > 3'd4) $fatal(1, "fetch queue overflow");
  end
`endif

  // (qen) with PEN, entry 0's slices (and h0r) load on pen[j] = pop[j] || o[0], one fixed cell in the core
  // of the pop's own terms and o[0], straight onto the registers' enable: before, the enable was a LUT of the pop cell
  // and o[0] after it (t100_s6: u_q e0 -> fp_haz -> load_use -> qt_id -> u_qtb -> u_qp0 -> e0~0 (38 loads) -> e0's
  // enable, -0.702 ns at 100 MHz; 40 endpoints of the PD family through the enable). The data select is then o[0] ||
  // o[1], registers: a pop needs a live head (q_cnt != 0, so o[0] = 0), and an empty queue loads the arriving word, so
  // under the enable "pop && !o[1]" is "!o[0] && !o[1]". The values are the same in every state: o is cnt's one-hot
  // from the first edge on (both are formed from cnt_a / cnt_b each cycle).
  assign o0 = o[0];
  // (q1e) with P1E, entry 1's slices load on pe1[j] = pop || o[1] and take entry 2 on ps1[j] = pop && !o[2], one
  // fixed cell each in the core of the pop's own terms and o[1] / o[2], straight on the registers' enable and select:
  // before, the map put a LUT of the pop cell, o[1] and o[2] after it for the sload (36 loads) and one for the enable
  // (rq33_120_s7: ex_fbed -> u_fw0 -> u_hxp -> u_qhr -> u_qp6 -> e1~0 -> sload, -1.622 ns at 120 MHz; 539 rows on four
  // fits). pop = 1: !o[2] ? r2 : w = o[2] ? w : r2; pop = 0: o[1] ? w : e1. F2 = 0 only (checked below)
  assign o1 = o[1], o2 = o[2];
`ifdef VERILATOR
  initial if (P1E && F2) $fatal(1, "q1e: P1E needs F2 = 0");
  always @(posedge clk)
    if (P1E) for (int k = 0; k < NPOP / 2; k++)
      if (pe1[k] != (pop[0] || o[1]) || ps1[k] != (pop[0] && !o[2])) $fatal(1, "q1e: cell %0d against pop / o[1] / o[2]", k);
`endif
`ifdef VERILATOR
  always @(posedge clk)
    if (PEN && cleared == 2'b11) begin
      if (pop[0] && o[0]) $fatal(1, "qen: a pop with the queue empty");
      for (int k = 0; k < NPOP / 2; k++) if (pen[k] != (pop[0] || o[0])) $fatal(1, "qen: pen[%0d]", k);
    end
`endif
  assign count  = cnt;
  // (qnz) the count's two decodes the core reads most, registered beside cnt from the same next value (clear,
  // push and pop are all in cnt_n), so each equals today's compare of cnt every cycle, from an all-zero power-up
  // (cnt = 0, nz = g1 = 0) on. Before, q_cnt != 0 was a LUT of cnt with 48 loads in front of id_valid, qt_id, qt_ia
  // and ia_x (g00_s4: cnt[1] -> 2.12 ns -> Equal102~0 -> qt_ia -> u_qta -> u_ime -> imm4_q, -1.440 ns; 330 rows on
  // g00's four fits, -182 ns)
  // (each for both values of the pop, the pop choosing last as for cnt and o: from cnt_n the map put a compare after cnt_n's
  // mux, a level deeper than cnt (probe r28B_qnz's first map: nz L7, cnt L6))
  (* keep = 1 *) wire qz_a = cnt_a != 3'd0, qz_b = cnt_b != 3'd0, qg_a = cnt_a >= 3'd2, qg_b = cnt_b >= 3'd2;
  always_ff @(posedge clk) begin
    nz <= (!clear && (pop[0] ? qz_b : qz_a));
    g1 <= (!clear && (pop[0] ? qg_b : qg_a));
  end
`ifdef VERILATOR
  logic qnz_e = 1'b0;                                  // (a simulation flag: from the second edge on)
  always @(posedge clk) begin
    qnz_e <= 1'b1;
    if (qnz_e && (nz != (cnt != 3'd0) || g1 != (cnt >= 3'd2))) $fatal(1, "qnz: nz %0d g1 %0d against cnt %0d", nz, g1, cnt);
  end
`endif
  assign {r_insn, r_pc, r_pred, r_pd} = h0;
  assign r1_insn = h1[EW-1 -: 32];
  assign r1_pd   = h1[PDW-1:0];
  assign r2_pd   = MLR ? rpd[rp]  : r2[PDW-1:0];
  assign r3_pd   = MLR ? rpd[!rp] : rg[!rp][PDW-1:0];

endmodule

// (MLR) the fetch queue's ring: two words of W bits in an MLAB, written at the clock, read with no output register
// (ppc_fpregfile's form: the read address through a LUT of its own). RAM recognition is on here, off in ppc_fetchq
(* altera_attribute = "-name AUTO_RAM_RECOGNITION ON" *)
module ppc_fq_ring #(parameter int W = 8) (
  input  logic         clk,
  input  logic         we,
  input  logic         wa,
  input  logic [W-1:0] wd,
  input  logic         ra,
  output logic [W-1:0] rd
);
  (* ramstyle = "MLAB, no_rw_check" *) logic [W-1:0] mem [0:1];
  always_ff @(posedge clk) if (we) mem[wa] <= wd;
  (* keep = 1 *) wire ra_k = ra;
  assign rd = mem[ra_k];
endmodule
