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
// 603e data cache (manual chapter 3; study D-15): 16 KiB, 4 ways, 128 sets of
// 32-byte lines, write-back, write-allocate, critical word first with early
// restart, a store buffer. Physically tagged, indexed by EA[20-26], which
// translation never changes (4 KiB per way), so the arrays are read from the
// core's request as it leaves EX and compared against a registered tag.
//
// CPU side: ppc_core's pipelined protocol ("Memory ports" there). A request
// may be made in any cycle where d_rdy (a register) is high and is taken on
// that edge; every request is answered by one d_valid pulse, in order. Hits
// go at one a cycle: a load hit answers two cycles after its request, a
// store one (posted) or two. Added: d_wimg (the access's WIMG, with d_req),
// d_op (0 load or store, 1 dcbt/dcbtst, 2 dcbz, 3 dcbst, 4 dcbf, 5 dcbi), the
// HID0 bits, d_idle (for sync) and dcfi_ack. d_be must give a load's lanes
// too: a cache-inhibited load is made with exactly those lanes.
//
// Timing (R32): d_req, d_we and d_addr leave the core straight from EX
// translation. Only d_addr[11:2] reaches a RAM, as a read address. Every
// write enable, write address and tag write comes from a register. The
// request is registered (R) and its tags compared in the next cycle (L); a
// load hit is answered from registers two cycles after its request. The
// data output takes the way the set's MRU field predicts, so the compare
// only decides d_valid; a hit in another way answers two cycles later. Misses
// and cache operations are captured raw (tags, invalid ways, set state) and
// decided one cycle after the compare (DQ), from registers.
//
// Pipelining. R takes a new request every cycle its lookup ends. A request
// whose lookup does not end it (a miss waiting for its word, a single read,
// a blocked set, the other way) moves to X, which retries it as R used to:
// X's fields copy R's every cycle X is free, and only x_v waits on the
// compare. A request taken while X waits stays in R (parked) and is read
// again once X is done; d_rdy is low while R is parked, so there are never
// more than two. The lookup is X's when X was read at the last edge, else
// R's, chosen by registers ahead of the compare.
//
// A store is answered the cycle after its request (posted) whenever the cache
// can take whatever its lookup finds: no fill, copy or zeroing in progress,
// and the single-access and miss holders free. A store that hits is written
// from the store buffer (SB) two edges after it was taken; a load that reads
// that word in between takes SB's bytes. A store that misses waits in the
// miss holder (MQ) and is merged after the line arrives.
//
// Misses: the victim is the first invalid way, else the PLRU one. A dirty
// victim is copied to the cast-out buffer while the fill is in flight (the
// copy reads each word at least two edges before its beat is written) and is
// written back after the fill (manual 8.1.1). Only the set being filled is
// blocked; hits to other sets go on (the 603e blocks the whole cache, 3.2.2;
// R22's CPI model assumes the remainder of a fill is hidden). One memory
// transaction at a time, in order: write-back first, then the miss or the
// single access, which are never pending together.
//
// Cache-inhibited (I = 1), cache disabled (HID0[DCE] = 0, table 2-2) and a
// miss under HID0[DLOCK] (3.2.3.3) are single accesses of the requested lanes,
// in order, never looking at the arrays. Write-through stores (W = 1, 3.5.1)
// update a line that hits, leave its dirty bit alone, and go to memory; one
// that misses does not allocate (table 3-8).
//
// Tag RAM: two M10Ks, each a pair of 20-bit tags per set. There is no valid
// bit: a line is invalid when its tag is RSV_TAG, a page no access is cached
// from (an access to it bypasses the arrays). The dirty bits, MRU and PLRU of
// a set are one MLAB word. Reset and HID0[DCFI] sweep the tags, one set a
// cycle, 128 cycles; nothing is cleared in reset.
//
// Snoop port (SNOOP = 1; study D-41): another master's access to a line, as
// the MPC105 broadcasts a PCI master's cycle on the 60x bus (603e 3.6,
// table 3-6). sn_req is a level held until sn_ack, with sn_addr (the physical
// line) stable; sn_inv = 0 for a read (a modified line is pushed and stays
// valid and clean, the caching-inhibited read row of table 3-6), 1 for a
// write (pushed if modified, then invalidated). sn_ack is a one-cycle pulse:
// the line is not modified in the cache, or its push has been taken whole by
// the memory port (MC_LINE_WR acknowledged, eight beats), and with sn_inv it
// is invalid. With HID0[DCE] = 0 nothing is snooped (3.2.3.2).
//   The snoop waits until the cache has nothing in flight (no miss, fill,
// cast-out, single access, store buffer or decision), as the 603e retries a
// snoop that meets a fill, a cast-out or a tag write (3.6.3, 3.6.8). It then
// takes the read port for two cycles, as the cast-out copy does: the first
// reads its set's tags, the second keeps the lookup stage empty while the
// first's tags are compared, so no CPU lookup sees the set while the snoop
// decides. If the lookup that ran during the first cycle left work, the
// snoop keeps the port (no CPU lookups) until that work is done, and reads
// again. Stores are not posted while it holds the port. A modified line goes
// out through the cast-out buffer and the normal write-back, as dcbst does.
// Every CPU access whose lookup came before the snoop's is in its push; every
// later one sees its result.
//   Reservations (603e 2.3.6.1, 3.6.6): d_rsv marks an lwarx's request. A
// snooped write to the reservation's line clears the reservation (res_kill,
// to ppc_core), until the next lwarx. An lwarx made while that snoop is in
// progress, to its line, is cleared too.
//
// Write-validate (WV = 1; study D-60, R172). A store miss to work RAM (PA[0-8]
// = WVA) allocates its line without reading it: the 603e's RWITM fill (table
// 3-5) reads a line the program is about to overwrite, and VF3's display-list
// writers cast out most such lines without reading a byte of them. Each byte
// of the data arrays carries a ninth bit, U (unwritten: the M10Ks' 1024 x 10
// form has the room), written with the byte. The allocation is an internal
// fill: the fill unit's eight beats, made inside the cache with U = 1 and no
// memory read (a dirty victim's copy still leads each beat), then the store
// merged as after any store miss's fill. A store writes U = 0 on its lanes,
// as do a fill's beats and dcbz's zeros. A load whose predicted way hits but
// one of whose lanes is U = 1 (and not in the store buffer about to write it)
// is a partial miss: the line is filled from memory into the same way, each
// beat written only on the lanes still U = 1 (the line's own words and U bits
// copied to the cast-out buffer ahead of the beats, as a victim's are), so
// the bytes the program wrote stay; the line keeps its dirty bit; the load is
// answered by its retry once the fill is done. A cast-out (eviction, dcbst,
// dcbf, a snoop push) writes only the bytes with U = 0 (m_wbe, each beat's
// lanes). The program sees what the RWITM gives: the bytes it did not write
// read memory as the fill would have, the bytes it wrote are its own, and
// memory gets the same line back. The one difference is the boundedly
// undefined case of 3.6.4.1: a caching-inhibited store to a byte of a
// resident line that the line has not written is kept in memory (the RWITM
// copy would have overwritten it at the cast-out) and is what a later load of
// that byte reads. Outside work RAM, and with WV = 0, a store miss fills.
//
// Translation pending (XLP = 1; study D-60, R174). A load or store whose page the core's data micro-TLB
// could not translate in EX is still made from EX, with d_xlp: its page offset (EA[20-31], the set and the
// word) is the request's, its page and WIMG are not yet known. R takes it as any request; its lookup does
// nothing (no answer, no store buffer, no miss, no state), and it moves to X in the phase that waits for the
// page (x_ph = 3), which reads nothing. The core's MEM translates it from the TLB and gives the page and WIMG
// with d_xgo (from its registers), then X retries it as any other, from the page given: the bypass and
// reserved-page bits are formed again from it. d_xcan instead drops it with no answer (the access faulted:
// the core takes the exception, 603e 5.4.3). Either comes once for each such request, while it is in R or in
// X (a request parked in R behind an older X takes the page there), and no other request is made between it
// and its d_xgo or d_xcan; one may be made in the cycle of d_xgo. Nothing in the cache looks at a pending
// request's own page, so it changes no state until its page is given: a snoop, a fill or a sweep may run while
// it waits, and the access is made after them, as the 603e makes an access only once it is translated.
//   PRX = 1 (study R193, cpu79): while X waits for its page it holds the read port at its own index (the copy and a
// snoop still come first), so the arrays out in the cycle after d_xgo are its set's, read at the edge that gave it
// its page, and that cycle is its lookup: one cycle sooner than a retry that reads again. A request made in the
// cycle of d_xgo is parked in R, as behind any X. Only the port's choice changes: no lookup is made in phase 3,
// and the lookup after d_xgo is an X lookup like any other (its set's blocks, the store buffer, the fill).

module ppc_dcache
  import ppc_cache_pkg::*;
#(
  // a page in Model 3's I/O space (always mapped I = 1): its accesses are single
  parameter logic [19:0] RSV_TAG = 20'hF00FF,
  // the snoop port; 0: sn_ack answers every request a cycle later, nothing is
  // looked up, and res_kill is 0
  parameter bit          SNOOP   = 1'b1,
  // the early word for ppc_core's load-use 2 (LU2): d_eword, the predicted way's word in the lookup cycle,
  // and d_eok; 0: both 0
  parameter bit          EARLY   = 1'b1,
  // write-validate (above): a store miss in work RAM (PA[31:23] == WVA) allocates without a fill; 0: as the 603e
  parameter bit          WV      = 1'b0,
  parameter logic [8:0]  WVA     = 9'd0,
  // PRX: X waiting for its page holds the read port at its index (above)
  parameter bit          PRX     = 1'b1,
  // the translation-pending protocol (above); 0: d_xlp, d_xgo and d_xcan are ignored (tie them low)
  parameter bit          XLP     = 1'b0
)(
  input  logic        clk,
  input  logic        rst,

  input  logic        d_req,
  input  logic        d_we,
  input  logic [31:0] d_addr,
  input  logic [3:0]  d_be,
  input  logic [31:0] d_wdata,
  input  logic [3:0]  d_wimg,       // W I M G
  input  logic [2:0]  d_op,
  output logic        d_rdy,        // a request may be made this cycle (a register)
  output logic        d_valid,
  output logic [31:0] d_rdata,
  output logic [31:0] d_eword,      // EARLY: the predicted way's word at rd_a, in the lookup cycle (dq[pw])
  output logic        d_eok,        // EARLY: d_rdata is the d_eword of the cycle before (a register)
  output logic [3:0][31:0] d_ew4,   // EARLY: each way's word at rd_a (d_eword is d_ew4[d_epw]; ppc_core EWL)
  output logic [1:0]  d_epw,        // EARLY: the predicted way

  input  logic        hid_dce,
  input  logic        hid_dlock,
  input  logic        hid_dcfi,
  input  logic        hid_noopti,
  output logic        dcfi_ack,     // the flash invalidate began: the core clears HID0[DCFI]
  output logic        d_idle,       // nothing posted, buffered or in flight

  input  logic        d_rsv,        // with d_req: the request is an lwarx's
  input  logic        d_xlp,        // XLP, with d_req: the request's page and WIMG are not yet known
  input  logic        d_xgo,        // XLP: the pending request's page (d_xpa) and WIMG (d_xwimg), from registers
  input  logic        d_xcan,       // XLP: the pending request is dropped, never answered (from registers)
  input  logic [19:0] d_xpa,
  input  logic [3:0]  d_xwimg,
  output logic        res_kill,     // the reservation is lost (ppc_core)
  input  logic        sn_req,       // snoop (above): held until sn_ack
  input  logic [31:5] sn_addr,      // the physical line, stable with sn_req (from a register)
  input  logic        sn_inv,       // 0 another master's read, 1 its write
  output logic        sn_ack,

  output logic        m_req,
  output logic [1:0]  m_cmd,
  output logic [31:0] m_addr,
  output logic [3:0]  m_be,
  output logic [31:0] m_wdata,
  output logic [3:0]  m_wbe,        // MC_LINE_WR: the lanes of the beat m_wdata shows (WV: a partial line's bytes)
  input  logic        m_ack,
  input  logic        m_wnext,
  input  logic        m_rvalid,
  input  logic [31:0] m_rdata,

  // verification: a line allocated (fill or dcbz), as it is decided
  output logic        t_alloc,
  output logic [6:0]  t_alloc_set,
  output logic [1:0]  t_alloc_way,
  output logic [19:0] t_alloc_tag
);
  // (R140) the restructurings' own checks; R140_NOCHK turns them off for the planted-fault runs
`ifdef R140_NOCHK
  localparam bit R1C = 1'b0;
`else
  localparam bit R1C = 1'b1;
`endif

  localparam logic [2:0] K_LD = 3'd0, K_ST = 3'd1, K_TCH = 3'd2, K_DCBZ = 3'd3,
                         K_DCBST = 3'd4, K_DCBF = 3'd5, K_DCBI = 3'd6;

  // ================================================================ arrays
  logic [9:0]       rd_a;                       // {set, word}
  logic [9:0]       wr_a;
  logic [31:0]      wr_d;
  logic             wr_u;                       // WV: the U bit written with every lane of this write
  logic [3:0][3:0]  wr_en;                      // [way][lane], lane 0 = bits 31:24
  logic [3:0][31:0] dq;                         // each way's word at rd_a
  logic [3:0][3:0]  du;                         // WV: each way's U bits at rd_a, [way][lane]; 0 without WV
  // WV: the byte and its U bit in one M10K (1024 x 10: the ninth bit is free); the instance keeps its name
  localparam int DW = WV ? 9 : 8;
  genvar gw, gl;
  generate
    for (gw = 0; gw < 4; gw++) begin : g_way
      for (gl = 0; gl < 4; gl++) begin : g_lane
        logic [DW-1:0] lq;
        ppc_cache_ram #(.W(DW), .D(1024)) u_d (
          .clk (clk), .we (wr_en[gw][gl]), .wa (wr_a), .wd (DW'({wr_u, wr_d[31-8*gl -: 8]})),
          .ra (rd_a), .q (lq));
        assign dq[gw][31-8*gl -: 8] = lq[7:0];
        assign du[gw][gl] = WV && lq[DW-1];
      end
    end
  endgenerate

  // tags: pair p holds way 2p in [39:20], way 2p+1 in [19:0]
  logic [1:0]  tw_en_q;                         // a tag write registered, made at the next edge
  logic [6:0]  tw_set_q;
  (* preserve *) logic       twv_q;              // (twc) tw_en_q != 0, blk's own copy
  (* preserve *) logic [6:0] tws_q;              // (twc) tw_set_q, blk's own copy
  logic [79:0] tw_d_q;                          // pair 1 [79:40], pair 0 [39:0]
  logic [39:0] tq0, tq1;
  ppc_cache_ram #(.W(40), .D(128)) u_t0 (.clk (clk), .we (tw_en_q[0]), .wa (tw_set_q), .wd (tw_d_q[39:0]),
                                         .ra (rd_a[9:3]), .q (tq0));
  ppc_cache_ram #(.W(40), .D(128)) u_t1 (.clk (clk), .we (tw_en_q[1]), .wa (tw_set_q), .wd (tw_d_q[79:40]),
                                         .ra (rd_a[9:3]), .q (tq1));
  logic [3:0][19:0] tg;
  assign tg = {tq1[19:0], tq1[39:20], tq0[19:0], tq0[39:20]};

  // set state, {dirty[3:0], mru[1:0], plru[2:0]}: written as presented, read
  // at R's set. (area-cpu) An M10K read at rd_a's set at the edge the arrays are read, as the tags are: a
  // state write on that same edge to that set (the block gives the old word) is kept beside it (st_wb_q,
  // st_wd_q) and chosen in its place, so st_ram is what the MLAB's asynchronous read gave
  (* ramstyle = "M10K, no_rw_check" *) logic [8:0] stm [0:127];
  logic [8:0]  st_q, st_wd_q;
  logic        st_wb_q;
  logic        st_we;
  logic [6:0]  st_wa;
  logic [8:0]  st_wd;
  always_ff @(posedge clk) if (st_we) stm[st_wa] <= st_wd;

  // cast-out buffer: {U bits by lane, word} (WV; the U bits are four more columns of the same two MLABs)
  localparam int CBW = WV ? 36 : 32;
  (* ramstyle = "MLAB, no_rw_check" *) logic [CBW-1:0] cbm [0:7];
  logic        cp_dv;
  logic [2:0]  cp_dw;
  logic [1:0]  cp_way;
  always_ff @(posedge clk) if (cp_dv) cbm[cp_dw] <= WV ? CBW'({du[cp_way], dq[cp_way]}) : CBW'(dq[cp_way]);

  // ================================================================ state
  // R: the request taken last (fresh: its arrays were read at the last edge)
  logic        r_v, r_fresh, r_post, r_dce;
  logic        r_xlp;                           // XLP: R's request waits for its page
  logic [2:0]  r_k;
  logic [31:2] r_a;
  logic [3:0]  r_be;
  wire  [3:0]  r_wimg;                         // (wmg) fixed registers, below
  logic [31:0] r_wd;
  // X: the oldest request, whose lookup did not end it
  logic        x_byp, x_rsv;
  wire         x_v;                             // (xvr) a fixed register (below)
  logic        x_dce;                           // XLP: R's r_dce, for the bypass bit formed again with the page
  logic [1:0]  x_ph;                            // 0 look up, 1 wait for the fill's word, 2 wait for a single read,
                                                // 3 (XLP) wait for the page
  logic [2:0]  x_k;
  logic [31:2] x_a;
  logic [3:0]  x_be, x_wimg;
  logic [31:0] x_wd;
  logic        x_rwv;                           // the hit way is known (a misprediction)
  logic [1:0]  x_rw;
  logic        l_x;                             // the last edge read X's set
  // (preserve, R140: the 110 MHz full build c7_s1 retimed d_rdy_q back into its next-state logic, so rdy_c,
  // with a fanout of 82, led into the core's hold and the FP operand registers: the build's worst path)
  (* preserve *) logic d_rdy_q;

  // MQ: a miss waiting for the memory port
  logic        mq_v, mq_vdirty, mq_mrg;
  logic [2:0]  mq_k;
  logic [31:2] mq_a;
  logic [3:0]  mq_be;
  logic [31:0] mq_wd;
  logic [1:0]  mq_way;
  logic [19:0] mq_vtag, mq_otag;                // the victim's tag, its pair partner's

  // FU: the fill
  logic        f_act, f_wb;
  logic        f_int;                           // WV: a store miss's allocation, its beats made here (U = 1)
  logic        f_mrg;                           // WV: a partial miss's fill, merged into the line's unwritten bytes
  logic [1:0]  f_ph;                            // 0 beats, 1-3 the end (merge a store, then visible)
  logic [2:0]  f_k;
  logic [31:2] f_a;
  logic [3:0]  f_be;
  logic [31:0] f_wd;
  logic [1:0]  f_way;
  logic [2:0]  f_cnt;
  logic        fb_v;                            // a beat registered, written at the next edge
  logic [2:0]  fb_w;
  logic [31:0] fb_d;
  logic        fb_u, fb_mrg;                    // WV: the beat is internal (U = 1); a merge (lanes still U = 1 only)

  // CU: a line copied to the cast-out buffer
  logic        cp_act, cp_wb;
  logic [6:0]  cp_set;
  logic [2:0]  cp_base;
  logic [3:0]  cp_cnt;

  // ZU: dcbz's zero writes
  logic        z_act, z_wcp;
  logic [6:0]  z_set;
  logic [1:0]  z_way;
  logic [3:0]  z_cnt;

  // SB: a store that hit, written at the next edge; sbl: the one written last edge
  logic        sb_v, sbl_v;
  logic [31:2] sb_a, sbl_a;
  logic [1:0]  sb_way;
  logic [3:0]  sb_be, sbl_be;
  logic [31:0] sb_wd, sbl_wd;

  // UQ: a single access
  logic        uq_v, uq_we;
  logic [31:2] uq_a;
  logic [3:0]  uq_be;
  logic [31:0] uq_wd;

  // write-back
  logic        wb_pend, cb_zero;
  logic [31:5] wb_a;
  logic [2:0]  wb_cnt;

  // tag write last edge (its set is not readable yet)
  logic        tw_last;
  logic [6:0]  tw_lset;

  // sweep
  logic        wk_act, wk_req, dcfi_q;
  logic [7:0]  wk_cnt;

  // memory port
  typedef enum logic [2:0] { MP_IDLE, MP_RQ, MP_FILL, MP_WB, MP_SRD } mp_t;
  mp_t         mp;

  // snoop: SN_W waits for the cache to have nothing in flight; SN_A and SN_B
  // hold the read port (SN_A reads the set, SN_B compares its tags and keeps
  // the lookup stage empty; it repeats until the cache is quiet); SN_C
  // decides; SN_WB waits for the push's last beat
  typedef enum logic [2:0] { SN_IDLE, SN_W, SN_A, SN_B, SN_C, SN_WB } sn_t;
  sn_t         sn_st;
  logic        sn_iq;                           // sn_inv, taken as the snoop starts
  logic [3:0]  sn_hv;                           // its tags against the line, from SN_B
  logic        sn_ack_q;
  logic        rsv_q;                           // an lwarx was taken last edge (its line is in r_a)
  logic [31:5] rv_pa;                           // the reservation's line (the latest lwarx)
  logic        rv_kill;
  wire         sn_rd  = SNOOP && (sn_st == SN_A || sn_st == SN_B);       // holds the read port
  wire         sn_np  = SNOOP && (sn_st == SN_A || sn_st == SN_B || sn_st == SN_C);   // no posting, no sweep

  // ================================================================ lookup (L)
  // The cycle after R's read compares the tags. Only three things act on the
  // compare here: a load hit's answer, a store hit going into SB, and the way
  // of a hit the MRU did not predict. Misses and cache operations are taken
  // raw (tags, invalid ways, state) into DQ and decided in the next cycle
  // from registers: the compare follows an M10K's clock-to-out, and a victim
  // choice or a tag-pair write after it did not close at 120 MHz.
  // the request looked up: X's while X is held (it is read every cycle it
  // can be looked up), else a fresh R's; all from registers
  wire         lx    = x_v && l_x;
  wire         lr    = !x_v && r_v && r_fresh;
  wire         l_v   = lx || lr;
  wire         l_post = !x_v && r_post;
  wire         x_ve, x_vw;                      // (xvs / xvr) = x_v: X's capture block, r_wd_l's select
  wire  [2:0]  r_k_l = x_v ? x_k : r_k;
  wire  [31:2] r_a_l = x_v ? x_a : r_a;
  wire  [3:0]  r_be_l = x_v ? x_be : r_be;
  wire  [3:0]  r_wimg_l = x_v ? x_wimg : r_wimg;
  wire  [31:0] r_wd_l = x_vw ? x_wd : r_wd;         // (xvs: x_v's copy)
  // R's bypass and reserved-page bits, formed from R's registers in the
  // lookup cycle: the request's address and WIMG come from the core's EX
  // translation, late in their cycle, and the compare after them did not
  // close in the full build
  wire         r_rsv   = r_a[31:12] == RSV_TAG;
  wire         r_byp   = r_wimg[2] || !r_dce || r_rsv;
  wire         r_byp_l = x_v ? x_byp : r_byp;
  wire         r_rsv_l = x_v ? x_rsv : r_rsv;
  wire  [1:0]  r_ph_l = x_v ? x_ph : 2'd0;
  wire         rw_v_l = x_v && x_rwv;
  wire  [6:0]  r_set = r_a_l[11:5];
  wire  [19:0] r_tag = r_a_l[31:12];

  // a hit's state update is registered (s_*) and written in the next cycle;
  // a lookup of that set in that cycle takes the new value
  logic        s_v, s_dirty;
  logic [6:0]  s_set;
  logic [1:0]  s_way;
  logic [8:0]  s_st;
  function automatic logic [8:0] touch(input logic [8:0] x, input logic [1:0] w);
    touch = {x[8:5], w, plru_touch(x[2:0], w)};
  endfunction
  wire  [8:0]  s_new = touch(s_st, s_way) | ({8'd0, s_dirty} << (5 + s_way));
  // The set state is read at the set the arrays were read at, registered beside them (rd_set_q):
  // wherever there is a lookup (l_v) that is r_set, and with none st is not used. Through r_set
  // the x_v select was in front of the read (the 110 MHz build's worst path: x_v, some 180 loads,
  // into the state's read address, then the MRU way and the hit's choice into x_v)
  logic [6:0]  rd_set_q;
  wire  [8:0]  st_ram = st_wb_q ? st_wd_q : st_q;
  wire  [8:0]  st     = (s_v && s_set == rd_set_q) ? s_new : st_ram;
  // The predicted way for the data output (LU2's early word is dq[pw]): the state write's bypass compare
  // registered beside rd_set_q (sbyp_q: s_set and rd_set_q are r_set and rd_a's set at the last edge), and
  // a written set's MRU is its hit way (s_way), so pw is one LUT after the state MLAB's read (R140; the full
  // build c7_s1 had s_v, its compare, the bypass and pw in line in front of the early word, -1.93 ns into
  // op_a at 110 MHz)
  logic        sbyp_q;
  wire         sb_hit = s_v && sbyp_q;
  wire  [1:0]  st_mru = sb_hit ? s_way : st_ram[4:3];
  // (pwq) pw one cell after the state block's read: pre is the way when it does not come from the block (the
  // known hit way, else the written set's s_way), ust says it does, both from registers, and each bit of pw is one fixed
  // cell of {ust, st_wb_q, st_wd_q, st_q, pre}: pw = ust ? st_ram : pre, the same value as rw_v_l ? x_rw : st_mru in
  // every cycle (512 of 512 per bit). st_q -> pw was two LUTs (st_ram, then pw).
  wire         x_vp;                            // (fos / xvr) = x_v, for pwq's pw_pre / pw_ust
  wire         rw_v_p = x_vp && x_rwv;                  // (fos) rw_v_l from x_v's copy
  wire  [1:0]  pw_pre = rw_v_p ? x_rw : s_way;
  wire         pw_ust = !rw_v_p && !sb_hit;
`ifdef VERILATOR
  always_ff @(posedge clk) if (x_vp != x_v) $fatal(1, "fos: x_vp against x_v");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (R1C && !rst && st_mru != st[4:3]) $fatal(1, "dcache: the MRU way by the registered bypass");
  logic sq_v;                                          // (a cycle after reset or a checkpoint's restore)
  always_ff @(posedge clk) sq_v <= !rst;
  always_ff @(posedge clk) if (!rst && sq_v && st_ram != stm[rd_set_q]) $fatal(1, "dcache: the state block's read against the array");
`endif

  // Each way's tag is compared with both candidates, X's and R's, and a
  // copy of x_v of its own (x_vc: x_v drives some 200 loads) chooses at the
  // compare's last level, laid out by hand (keep): three-bit groups, the
  // first six ANDed, then the select with the seventh. Through r_tag's select
  // x_v was in front of the whole compare (a round-1 cached full build, x_v
  // through the tags into d_rdy_q, x_v and d_valid); this way the tag's own
  // depth is what it was.
  (* preserve *) logic x_vc;
  logic [3:0]  hv, inv;
  (* keep = 1 *) wire [27:0] hg_x, hg_r;           // [7w + g]: way w, bits 3g .. 3g + 2
  (* keep = 1 *) wire [3:0]  ha_x, ha_r;           // groups 0-5 of way w
  genvar hw_w, hw_g;
  generate
  for (hw_w = 0; hw_w < 4; hw_w = hw_w + 1) begin : g_hv
    for (hw_g = 0; hw_g < 7; hw_g = hw_g + 1) begin : g_g
      localparam LO = 3 * hw_g;
      localparam HI = (hw_g == 6) ? 19 : 3 * hw_g + 2;
      assign hg_x[7*hw_w + hw_g] = tg[hw_w][HI:LO] == x_a[12+HI:12+LO];
      assign hg_r[7*hw_w + hw_g] = tg[hw_w][HI:LO] == r_a[12+HI:12+LO];
    end
    assign ha_x[hw_w] = &hg_x[7*hw_w +: 6];
    assign ha_r[hw_w] = &hg_r[7*hw_w +: 6];
  end
  endgenerate
  always_comb
    for (int w = 0; w < 4; w++) begin
      hv[w]  = x_vc ? (ha_x[w] && hg_x[7*w + 6]) : (ha_r[w] && hg_r[7*w + 6]);
      inv[w] = tg[w] == RSV_TAG;
    end
`ifdef VERILATOR
  always_ff @(posedge clk)
    for (int w = 0; w < 4; w++)
      if (!rst && hv[w] != (tg[w] == r_tag)) $fatal(1, "dcache tag compare per candidate, way %0d", w);
`endif
  // (hvp) private hit flags for the x_v / d_rdy / d_idle / x_ph side (u_hpx, u_anyc, u_anyd), one fixed cell a
  // way of hv's own function, i = {0, x_vc, ha_x, hg_x[6], ha_r, hg_r[6]}: hv keeps its other readers
  wire  [3:0]  hvp;
  genvar hvp_w;
  generate
  for (hvp_w = 0; hvp_w < 4; hvp_w = hvp_w + 1) begin : g_hvp
    ppc_lut6d #(.M (64'hF000_8888_F000_8888)) u_hvp (.i ({1'b0, x_vc, ha_x[hvp_w], hg_x[7*hvp_w + 6],
      ha_r[hvp_w], hg_r[7*hvp_w + 6]}), .o (hvp[hvp_w]));
  end
  endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && hvp != hv) $fatal(1, "hvp: hvp against hv");
`endif
  // (dtg2) any as a fixed cell of hv[0..3]: with dtg's two cells on hv, the map re-cut the kept any as a LUT of hv[0],
  // hv[1] and hw[1] (= hv[2] || hv[3], the encoder's), one LUT deeper (p8_dtg / p8c_stk15: 4 -> 5) on its own readers (the
  // tag -> any -> lko.uq -> uq_v, cmb3_s1 -0.643 at slow -40)
  wire any;
  ppc_lut6d #(.M (64'hFFFE_FFFE_FFFE_FFFE)) u_any (.i ({hv[3], hv[3], hv[3], hv[2], hv[1], hv[0]}), .o (any));   // (rnd) mask on pins 0-3 only
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && any != |hv) $fatal(1, "rnd: u_any against |hv");
`endif
  wire  [1:0]  hw     = enc4(hv);
  // (sbw) sb_way's D one cell a bit: (f_act && f_ph == 1) ? f_way[b] : hv[3] | hv[1 + b] (= hw[b])
  function automatic logic [63:0] sbw_mask();          // i = {f_act, f_ph[1], f_ph[0], f_way, hv[1 + b], hv[3]}
    for (int n = 0; n < 64; n++) sbw_mask[n] = (n[5] && !n[4] && n[3]) ? n[2] : (n[0] || n[1]);
  endfunction
  localparam logic [63:0] SBW_M = sbw_mask();
  wire [1:0] sbw_d;
  ppc_lut6d #(.M (SBW_M)) u_sbw0 (.i ({f_act, f_ph[1], f_ph[0], f_way[0], hv[1], hv[3]}), .o (sbw_d[0]));
  ppc_lut6d #(.M (SBW_M)) u_sbw1 (.i ({f_act, f_ph[1], f_ph[0], f_way[1], hv[2], hv[3]}), .o (sbw_d[1]));
  always_ff @(posedge clk) if (!rst) sb_way <= sbw_d;               // (loaded where the SB block loads it: !rst)
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && sbw_d != ((f_act && f_ph == 2'd1) ? f_way : hw)) $fatal(1, "sbw: sb_way's D cells");
`endif
  wire  [1:0]  pw;                               // the way the data output takes (pwq: rw_v_l ? x_rw : st_mru)
  ppc_lut6d #(.M (64'hF7D5_A280_F7D5_A280)) u_pw0 (.i ({pw_pre[0], pw_pre[0], st_q[3], st_wd_q[3], st_wb_q, pw_ust}), .o (pw[0]));
  ppc_lut6d #(.M (64'hF7D5_A280_F7D5_A280)) u_pw1 (.i ({pw_pre[1], pw_pre[1], st_q[4], st_wd_q[4], st_wb_q, pw_ust}), .o (pw[1]));
  // (pwd) the data side's own copy of pw (dq[pw] for ld_word / d_eword, d_epw): the same cells, so pw's 43
  // loads a bit split between the hit / vp side (pw) and the data side (pw_d)
  wire  [1:0]  pw_d;
  ppc_lut6d #(.M (64'hF7D5_A280_F7D5_A280)) u_pw0b (.i ({pw_pre[0], pw_pre[0], st_q[3], st_wd_q[3], st_wb_q, pw_ust}), .o (pw_d[0]));
  ppc_lut6d #(.M (64'hF7D5_A280_F7D5_A280)) u_pw1b (.i ({pw_pre[1], pw_pre[1], st_q[4], st_wd_q[4], st_wb_q, pw_ust}), .o (pw_d[1]));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && pw_d != pw) $fatal(1, "pwd: pw_d against pw");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && pw != (rw_v_l ? x_rw : st_mru)) $fatal(1, "dcache: pwq's pw against rw_v_l ? x_rw : st_mru");
`endif
  (* keep = 1 *) wire hp  = hv[pw];
  // (hpk) hp's copy for x_v's and x_vc's D cells (u_xvf0 / u_xvf1), so hp can sit by its other readers
  function automatic logic [63:0] hpk_mask();           // i = {pw[1], pw[0], hv[3], hv[2], hv[1], hv[0]}: o = hv[pw]
    for (int n = 0; n < 64; n++) hpk_mask[n] = (n[5] ? (n[4] ? n[3] : n[2]) : (n[4] ? n[1] : n[0]));
  endfunction
  localparam logic [63:0] HPK_M = hpk_mask();
  wire hp_x;
  ppc_lut6d #(.M (HPK_M)) u_hpx (.i ({pw[1], pw[0], hvp[3], hvp[2], hvp[1], hvp[0]}), .o (hp_x));   // (hvp)
  // (hpv) hp's copy for the ready / valid group: u_lac (d_valid) and idl_c (d_idle_q)
  function automatic logic [63:0] hpv_mask();           // i = {pw[1], pw[0], hv[3], hv[2], hv[1], hv[0]}: o = hv[pw]
    for (int n = 0; n < 64; n++) hpv_mask[n] = (n[5] ? (n[4] ? n[3] : n[2]) : (n[4] ? n[1] : n[0]));
  endfunction
  localparam logic [63:0] HPV_M = hpv_mask();
  wire hp_v;
  ppc_lut6d #(.M (HPV_M)) u_hpv (.i ({pw[1], pw[0], hv[3], hv[2], hv[1], hv[0]}), .o (hp_v));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && hp_v != hp) $fatal(1, "hpv: hp_v against hp");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && hp_x != hp) $fatal(1, "hpk: hp_x against hp");
`endif
  wire         wt     = r_wimg_l[3];

  // DQ: a miss or a cache operation, decided the cycle after its lookup
  logic        dq_v, dq_any, dq_rsv;
  logic [2:0]  dq_k;
  logic [31:2] dq_a;
  logic [3:0]  dq_be, dq_inv;
  logic [31:0] dq_wd;
  logic [1:0]  dq_hw;
  logic [8:0]  dq_st;
  logic [3:0][19:0] dq_tg;
  wire  [6:0]  dq_set = dq_a[11:5];

  wire mp_idle = (mp == MP_IDLE);
  wire quiet   = !dq_v && !mq_v && !f_act && !cp_act && !z_act && !wb_pend && !uq_v && mp_idle && !sb_v &&
                 tw_en_q == 2'd0;
  // the write port is free for SB: no fill or zeroing, and none about to
  // start (a dcbz in DQ starts ZU at the next edge, when SB would write)
  wire wp_free = !f_act && !z_act && !(dq_v && dq_k == K_DCBZ);
  wire dq_free = !dq_v && !mq_v && !uq_v;       // a miss or a single access can be taken
  // the set's blocks compared for both candidates (X's, R's) and chosen by
  // x_v last: through r_set the x_v select was in front of every compare
  // (a D-36 cached full build, r_a through the set compares into x_ph)
  // (ras-s / twc) blk_r reads rs_a (r_a[11:5]'s private copy), both read twv_q / tws_q (tw_en_q != 0 / tw_set_q)
  wire [11:5] rs_a;
  wire blk_x   = (dq_v && dq_set == x_a[11:5]) ||
                 (mq_v && mq_a[11:5] == x_a[11:5]) || (f_act && f_a[11:5] == x_a[11:5]) ||
                 (cp_act && cp_set == x_a[11:5]) || (z_act && z_set == x_a[11:5]) ||
                 (twv_q && tws_q == x_a[11:5]) || (tw_last && tw_lset == x_a[11:5]);
  wire blk_r   = (dq_v && dq_set == rs_a) ||
                 (mq_v && mq_a[11:5] == rs_a) || (f_act && f_a[11:5] == rs_a) ||
                 (cp_act && cp_set == rs_a) || (z_act && z_set == rs_a) ||
                 (twv_q && tws_q == rs_a) || (tw_last && tw_lset == rs_a);
  wire blk     = wk_act || (x_v ? blk_x : blk_r);
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (blk != (wk_act || (dq_v && dq_set == r_set) ||
                         (mq_v && mq_a[11:5] == r_set) || (f_act && f_a[11:5] == r_set) ||
                         (cp_act && cp_set == r_set) || (z_act && z_set == r_set) ||
                         (tw_en_q != 2'd0 && tw_set_q == r_set) || (tw_last && tw_lset == r_set))))
      $fatal(1, "blk per candidate against the plain form");
`endif
  // XLP: a fresh R whose page is pending is looked up for nothing (it goes to X, x_ph = 3); from registers
  wire lk      = l_v && r_ph_l == 2'd0 && !blk && !(XLP && lr && r_xlp);
  // XLP: the page given (d_xgo) to R's request or X's, or the request dropped (d_xcan); X's in phase 3
  wire xg_x    = XLP && d_xgo && x_v && x_ph == 2'd3;
  wire xg_r    = XLP && d_xgo && r_v && r_xlp;
  // (ras) r_a as fixed registers, the load mux in their controls: [31:12] ena d_rdy_q || xg_r, sload !d_rdy_q
  // (asdata d_xpa), d d_addr; [11:2] ena d_rdy_q, d d_addr. The same update as d_rdy_q ? d_addr : xg_r ? d_xpa : r_a
  wire ras_eh = d_rdy_q || xg_r;
  genvar rab;
  generate
  for (rab = 2; rab < 32; rab = rab + 1) begin : g_ras
    if (rab >= 12) begin : g_h
      ppc_ffrd u_r (.clk (clk), .d (d_addr[rab]), .asdata (d_xpa[rab - 12]), .sclr (1'b0), .sload (!d_rdy_q), .ena (ras_eh),
                    .q (r_a[rab]));
    end else begin : g_l
      ppc_ffrd u_r (.clk (clk), .d (d_addr[rab]), .asdata (1'b0), .sclr (1'b0), .sload (1'b0), .ena (d_rdy_q), .q (r_a[rab]));
    end
  end
  endgenerate
`ifdef VERILATOR
  logic [31:2] r_a_sh; logic r_a_shv = 1'b0;          // today's update, for the check
  always_ff @(posedge clk) begin
    if (d_rdy_q) begin r_a_sh <= d_addr[31:2]; r_a_shv <= 1'b1; end
    else if (xg_r) r_a_sh[31:12] <= d_xpa;
  end
  always_ff @(posedge clk) if (r_a_shv && r_a != r_a_sh) $fatal(1, "ras: r_a against today's update");
`endif
  // (ras-s) r_a[11:5]'s private copy for blk_r: the same fixed registers as g_ras[5..11].g_l
  genvar rsb;
  generate
  for (rsb = 5; rsb < 12; rsb = rsb + 1) begin : g_rss
    ppc_ffrd u_s (.clk (clk), .d (d_addr[rsb]), .asdata (1'b0), .sclr (1'b0), .sload (1'b0), .ena (d_rdy_q),
                  .q (rs_a[rsb]));
  end
  endgenerate
`ifdef VERILATOR
  logic tws_v = 1'b0;                                // tw_set_q has been loaded
  always_ff @(posedge clk) if (!rst && twv_q) tws_v <= 1'b1;
  always_ff @(posedge clk) begin
    if (r_a_shv && rs_a != r_a[11:5]) $fatal(1, "ras-s: rs_a against r_a[11:5]");
    if (twv_q != (tw_en_q != 2'd0)) $fatal(1, "twc: twv_q against tw_en_q != 0");
    if ((tws_v || twv_q) && tws_q != tw_set_q) $fatal(1, "twc: tws_q against tw_set_q");
  end
`endif
  wire xk_x    = XLP && d_xcan && x_v && x_ph == 2'd3;
  wire xk_r    = XLP && d_xcan && r_v && r_xlp;

  // The lookup's outcome as a function of the compare's two late bits, any and hp (the predicted
  // way hits), so that the next state of x_v, d_valid and d_rdy can be formed for each of the three
  // cases (no hit; a hit in another way; the predicted way's) from registers, and the compare
  // chooses last (below). Every other bit of the outcome is lkf of the actual any and hp.
  typedef struct packed {
    logic ans, sb, uq, dq, rw, ph1, ph2, st, dirty;
  } lk_t;
  // (every input an argument: Quartus 17 does not read a module's signals inside a function)
  // a_pm (WV): the predicted way's lanes the load reads include an unwritten byte (a partial miss, to DQ;
  // the load stays in X and retries, blocked by its set until the fill is done)
  function automatic lk_t lkf(input logic a_any, input logic a_hp, input logic a_pm, input logic a_lk, input logic [2:0] a_r_k_l,
                              input logic a_r_byp_l, input logic a_dq_free, input logic a_wp_free, input logic a_wt,
                              input logic a_hid_dlock, input logic a_hid_noopti, input logic a_hid_dce,
                              input logic [3:0] a_r_wimg_l, input logic a_quiet);
    lkf = '0;
    if (a_lk) begin
      case (a_r_k_l)
        K_LD:
          if (a_r_byp_l) begin
            if (a_dq_free) begin lkf.uq = 1'b1; lkf.ph2 = 1'b1; end
          end else if (a_any && a_hp && a_pm) begin
            if (a_dq_free) lkf.dq = 1'b1;
          end else if (a_any) begin
            lkf.st = 1'b1;
            if (a_hp) lkf.ans = 1'b1; else lkf.rw = 1'b1;
          end else if (a_dq_free) begin
            if (a_hid_dlock) begin lkf.uq = 1'b1; lkf.ph2 = 1'b1; end
            else           begin lkf.dq = 1'b1; lkf.ph1 = 1'b1; end
          end
        K_ST:
          if (a_r_byp_l) begin
            if (a_dq_free) begin lkf.uq = 1'b1; lkf.ans = 1'b1; end
          end else if (a_any) begin
            if (a_wp_free && (!a_wt || a_dq_free)) begin
              lkf.sb = 1'b1; lkf.uq = a_wt; lkf.ans = 1'b1; lkf.st = 1'b1; lkf.dirty = !a_wt;
            end
          end else if (a_dq_free) begin
            lkf.ans = 1'b1;
            if (a_wt || a_hid_dlock) lkf.uq = 1'b1; else lkf.dq = 1'b1;
          end
        K_TCH:                                  // 3.2.4, 3.7.2: no-op if locked, disabled, W, I or G
          if (a_hid_noopti || !a_hid_dce || a_hid_dlock || a_r_byp_l || a_r_wimg_l[3] || a_r_wimg_l[0]) lkf.ans = 1'b1;
          else if (a_any) begin lkf.st = 1'b1; lkf.ans = 1'b1; end
          else if (a_dq_free) begin lkf.dq = 1'b1; lkf.ans = 1'b1; end
        K_DCBZ:                                 // 3.7.4; I or W is the core's alignment exception
          if (a_r_wimg_l[2] || a_r_wimg_l[3]) lkf.ans = 1'b1;
          else if (a_quiet) begin lkf.dq = 1'b1; lkf.ans = 1'b1; end
        K_DCBST, K_DCBF, K_DCBI:
          if (a_quiet) begin lkf.dq = 1'b1; lkf.ans = 1'b1; end
        default: lkf.ans = 1'b1;
      endcase
    end
  endfunction


  // ============================================================ store-buffer compares
  // (here, ahead of their readers: the U check below and the output's byte sources)
  // byte sources: the store just written, the store about to be, the word
  // (both candidates compared, x_v choosing last, as for blk)
  // laid out by hand (keep, R108), as the tag compare: three-bit groups against each candidate, five
  // groups ANDed, then x_v's choice with the valid bit. Left to synthesis the 30-bit compare with the
  // select in it was five levels from r_a into d_rdata (a CPU subsystem spike's r_a -> d_rdata)
  (* keep = 1 *) wire [9:0] sbg_x, sbg_r, sblg_x, sblg_r;
  (* keep = 1 *) wire [1:0] sba_x, sba_r, sbla_x, sbla_r;
  genvar sbg;
  generate
  for (sbg = 0; sbg < 10; sbg = sbg + 1) begin : g_sb
    assign sbg_x[sbg]  = sb_a[2 + 3*sbg +: 3]  == x_a[2 + 3*sbg +: 3];
    assign sbg_r[sbg]  = sb_a[2 + 3*sbg +: 3]  == r_a[2 + 3*sbg +: 3];
    assign sblg_x[sbg] = sbl_a[2 + 3*sbg +: 3] == x_a[2 + 3*sbg +: 3];
    assign sblg_r[sbg] = sbl_a[2 + 3*sbg +: 3] == r_a[2 + 3*sbg +: 3];
  end
  for (sbg = 0; sbg < 2; sbg = sbg + 1) begin : g_sba
    assign sba_x[sbg]  = &sbg_x[5*sbg +: 5];
    assign sba_r[sbg]  = &sbg_r[5*sbg +: 5];
    assign sbla_x[sbg] = &sblg_x[5*sbg +: 5];
    assign sbla_r[sbg] = &sblg_r[5*sbg +: 5];
  end
  endgenerate
  wire sb_m  = sb_v  && (x_v ? &sba_x  : &sba_r);
  wire sbl_m = sbl_v && (x_v ? &sbla_x : &sbla_r);
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (sb_m != (sb_v && (x_v ? sb_a == x_a : sb_a == r_a)) || sbl_m != (sbl_v && (x_v ? sbl_a == x_a : sbl_a == r_a))))
      $fatal(1, "dcache store-buffer address compares laid out");
`endif
  // WV: the predicted way's U bits on the lanes the request reads, less the lanes the store buffer's two
  // stores give (they are written, or about to be). From the arrays and registers beside the tag compare;
  // vp (the lanes are written) is one level after each way's term and chooses the hit case's outcome, as
  // hp chooses between the cases (a store or a cache operation ignores it)
  logic [3:0]  ndl;                             // [lane]: the request reads the lane and no store gives it
  logic [3:0]  vw;                              // [way]: no lane the request needs is unwritten
  always_comb begin
    for (int l = 0; l < 4; l++)
      ndl[l] = r_be_l[3-l] && !(sb_m && sb_be[3-l]) && !(sbl_m && sbl_be[3-l]);
    for (int w = 0; w < 4; w++)
      vw[w] = !WV || !(|(du[w] & ndl));
  end
  // (step 2) vp with the two store-buffer matches chosen last: vw[pw] made for each of their four values from
  // registers and the arrays beside them (s1_s2 / s3: r_a -> the store buffer's compare -> sbl_m -> ndl -> vw -> vw[pw]
  // -> the outcome -> dq_v / d_idle_q, -1.54 / -1.57 ns at 100 MHz)
  function automatic logic vp_of(input logic m0, input logic m1, input logic [3:0] rbe, input logic [3:0] sbe,
                                 input logic [3:0] slbe, input logic [3:0] dup);
    logic [3:0] nd;
    for (int l = 0; l < 4; l++) nd[l] = rbe[3-l] && !(m0 && sbe[3-l]) && !(m1 && slbe[3-l]);
    vp_of = !WV || !(|(dup & nd));
  endfunction
  wire  [3:0]  du_p = du[pw];
  // (vpw) the way chosen late: per case c = {m0, m1} and way w, the lane pairs' terms A / B (cells of du[w] and
  // nd_c), then A[pw] / B[pw] (cells), then vp_c = !(A[pw] | B[pw]); pw is two LUTs from u_vpc (three through du_p)
  function automatic logic [3:0] nd_of(input logic m0, input logic m1, input logic [3:0] rbe, input logic [3:0] sbe,
                                       input logic [3:0] slbe);
    for (int l = 0; l < 4; l++) nd_of[l] = rbe[3-l] && !(m0 && sbe[3-l]) && !(m1 && slbe[3-l]);
  endfunction
  function automatic logic [63:0] vpa_mask();          // i = {n1, n1, d1, n0, d0, d0}: (d0 && n0) || (d1 && n1)
    for (int n = 0; n < 64; n++) vpa_mask[n] = (n[0] && n[2]) || (n[3] && n[4]);
  endfunction
  function automatic logic [63:0] vps_mask();          // i = {pw1, pw0, t3, t2, t1, t0}: t[pw]
    for (int n = 0; n < 64; n++) vps_mask[n] = n[5] ? (n[4] ? n[3] : n[2]) : (n[4] ? n[1] : n[0]);
  endfunction
  localparam logic [63:0] VPA_M = vpa_mask(), VPS_M = vps_mask();
  (* keep = 1 *) wire [3:0][3:0] vnd;                 // [c][l]: nd for case c = {m0, m1}
  assign vnd[0] = nd_of(1'b0, 1'b0, r_be_l, sb_be, sbl_be);
  assign vnd[1] = nd_of(1'b0, 1'b1, r_be_l, sb_be, sbl_be);
  assign vnd[2] = nd_of(1'b1, 1'b0, r_be_l, sb_be, sbl_be);
  assign vnd[3] = nd_of(1'b1, 1'b1, r_be_l, sb_be, sbl_be);
  wire [3:0] vpc;                                      // [c]: vp for case c
  wire [3:0] vas, vbs;                                 // (vpx) [c]: asel / bsel for case c (WV), for u_vxa / u_vxb
  genvar vc, vpg;
  generate if (WV) begin : g_vpw
    for (vc = 0; vc < 4; vc = vc + 1) begin : g_c
      wire [3:0] a, b;
      wire asel, bsel;
      for (vpg = 0; vpg < 4; vpg = vpg + 1) begin : g_w
        ppc_lut6d #(.M (VPA_M)) u_a (.i ({vnd[vc][1], vnd[vc][1], du[vpg][1], vnd[vc][0], du[vpg][0], du[vpg][0]}), .o (a[vpg]));
        ppc_lut6d #(.M (VPA_M)) u_b (.i ({vnd[vc][3], vnd[vc][3], du[vpg][3], vnd[vc][2], du[vpg][2], du[vpg][2]}), .o (b[vpg]));
      end
      ppc_lut6d #(.M (VPS_M)) u_as (.i ({pw[1], pw[0], a[3], a[2], a[1], a[0]}), .o (asel));
      ppc_lut6d #(.M (VPS_M)) u_bs (.i ({pw[1], pw[0], b[3], b[2], b[1], b[0]}), .o (bsel));
      assign vpc[vc] = !(asel || bsel);
      assign vas[vc] = asel;
      assign vbs[vc] = bsel;
    end
  end else begin : g_nvpw
    assign vas = 4'd0;
    assign vbs = 4'd0;
    assign vpc[0] = vp_of(1'b0, 1'b0, r_be_l, sb_be, sbl_be, du_p);
    assign vpc[1] = vp_of(1'b0, 1'b1, r_be_l, sb_be, sbl_be, du_p);
    assign vpc[2] = vp_of(1'b1, 1'b0, r_be_l, sb_be, sbl_be, du_p);
    assign vpc[3] = vp_of(1'b1, 1'b1, r_be_l, sb_be, sbl_be, du_p);
  end endgenerate
  (* keep = 1 *) wire vp00 = vpc[0];
  (* keep = 1 *) wire vp01 = vpc[1];
  (* keep = 1 *) wire vp10 = vpc[2];
  (* keep = 1 *) wire vp11 = vpc[3];
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && {vp11, vp10, vp01, vp00} != {vp_of(1'b1, 1'b1, r_be_l, sb_be, sbl_be, du_p), vp_of(1'b1, 1'b0, r_be_l, sb_be, sbl_be, du_p),
                                             vp_of(1'b0, 1'b1, r_be_l, sb_be, sbl_be, du_p), vp_of(1'b0, 1'b0, r_be_l, sb_be, sbl_be, du_p)})
      $fatal(1, "vpw: vp's late way select against vp_of on du[pw]");
`endif
  wire         vp = sb_m ? (sbl_m ? vp11 : vp10) : (sbl_m ? vp01 : vp00);
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && vp != vw[pw]) $fatal(1, "dcache: vp with the store buffer's matches last");
`endif

  lk_t lk00, lk10, lk11, lk1p, lko;
  assign lk00 = lkf(1'b0, 1'b0, 1'b0, lk, r_k_l, r_byp_l, dq_free, wp_free, wt, hid_dlock, hid_noopti, hid_dce, r_wimg_l, quiet);
  assign lk10 = lkf(1'b1, 1'b0, 1'b0, lk, r_k_l, r_byp_l, dq_free, wp_free, wt, hid_dlock, hid_noopti, hid_dce, r_wimg_l, quiet);
  assign lk11 = lkf(1'b1, 1'b1, 1'b0, lk, r_k_l, r_byp_l, dq_free, wp_free, wt, hid_dlock, hid_noopti, hid_dce, r_wimg_l, quiet);
  assign lk1p = lkf(1'b1, 1'b1, 1'b1, lk, r_k_l, r_byp_l, dq_free, wp_free, wt, hid_dlock, hid_noopti, hid_dce, r_wimg_l, quiet);
  assign lko  = hp ? (vp ? lk11 : lk1p) : any ? lk10 : lk00;
  wire l_ans = lko.ans, l_sb = lko.sb, l_uq = lko.uq, l_dq = lko.dq, l_rw = lko.rw, l_ph1 = lko.ph1,
       l_ph2 = lko.ph2, l_st = lko.st, l_dirty = lko.dirty;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && lko != lkf(any, hp, !vp, lk, r_k_l, r_byp_l, dq_free, wp_free, wt, hid_dlock, hid_noopti, hid_dce, r_wimg_l, quiet)) $fatal(1, "dcache lookup outcome by case");
  always_ff @(posedge clk)
    if (!rst && l_v && rd_set_q != r_set) $fatal(1, "dcache: the registered read set against the lookup's");
`endif

  // ================================================================ snoop decision
  // In SN_C, DQ's address and tags are the snoop's (taken in SN_B, when the
  // lookup stage is empty), and DQ is free (the cache was quiet), so a hit
  // goes through DQ's own outputs: the cast-out (do_cp), the tag write
  // (do_tw) and the state write (d_st) of dcbst (sn_inv = 0) or dcbf (1).
  // The set's state is DQ's (taken in SN_B with the read); nothing writes it
  // between SN_B and SN_C.
  // (R172) the set's state as SN_B registered it into DQ (dq_st <= st: the state read at the snoop's set, with a
  // hit's pending write bypassed in). Between that edge and SN_C nothing writes the state: no lookup runs (the
  // snoop held the read port), DQ is free and the sweep is not running. The second read port of stm (an MLAB copy
  // of its own) is gone; under Verilator the two are checked against each other in every SN_C
  wire  [8:0]  st_sn  = dq_st;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && SNOOP && sn_st == SN_C && st_sn != stm[dq_set])
      $fatal(1, "dcache: the snoop's state from DQ %03X against the set's %03X", st_sn, stm[dq_set]);
`endif
  wire         sn_c   = SNOOP && sn_st == SN_C;
  // (sno) the snoop's RSV_TAG check through dq_inv (registered from the same tags as sn_hv): no 20-bit compare
  (* keep = 1 *) wire sn_ok = |(sn_hv & ~dq_inv);   // from registers (R108: HID0[DCE] last)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && SNOOP && sn_st == SN_C && sn_ok != ((|sn_hv) && dq_a[31:12] != RSV_TAG))
    $fatal(1, "sno: sn_ok against (|sn_hv) && dq_a != RSV_TAG in SN_C");
`endif
  wire         sn_hit = sn_ok && hid_dce;
  wire  [1:0]  sn_hw  = enc4(sn_hv);
  wire         sn_dty = st_sn[5 + sn_hw];

  // ================================================================ decision (D)
  wire  [2:0]  d_ff     = first_free(dq_inv);
  wire  [1:0]  d_vic    = d_ff[2] ? d_ff[1:0] : plru_victim(dq_st[2:0]);
  wire         d_vdirty = dq_st[5 + d_vic] && !dq_inv[d_vic];
  wire         d_hdirty = dq_st[5 + dq_hw];
  wire         d_alloc  = dq_v && (dq_k == K_LD || dq_k == K_ST || dq_k == K_TCH);
  // WV: a load in DQ whose line is resident is a partial miss: its fill goes into the hit way, merged, with no
  // victim and no allocation (a load that hits otherwise never reaches DQ)
  wire         d_mrg    = WV && dq_k == K_LD && dq_any;
  wire  [1:0]  d_way    = d_mrg ? dq_hw : d_vic;      // the way the fill writes
  wire         d_wbv    = d_vdirty && !d_mrg;         // a dirty victim to cast out after the fill

  logic        do_cp, do_z, do_tw, do_cbz, cp_from_vic, d_st;
  logic [1:0]  op_way;                          // way for CU / ZU / tag write
  logic [19:0] tw_tag;                          // the tag written to op_way
  logic [8:0]  d_st_new;
  always_comb begin
    do_cp = 1'b0; do_z = 1'b0; do_tw = 1'b0; do_cbz = 1'b0; cp_from_vic = 1'b0; d_st = 1'b0;
    op_way = dq_hw; tw_tag = RSV_TAG; d_st_new = dq_st;
    if (dq_v) begin
      case (dq_k)
        K_LD, K_TCH:
          if (d_mrg) begin                      // the hit way, its dirty bit kept
            d_st = 1'b1; d_st_new = touch(dq_st, dq_hw);
          end else begin
            d_st = 1'b1; d_st_new = touch(dq_st, d_vic); d_st_new[5 + d_vic] = 1'b0;
          end
        K_ST: begin
          d_st = 1'b1; d_st_new = touch(dq_st, d_vic); d_st_new[5 + d_vic] = 1'b1;
        end
        K_DCBZ:
          if (dq_any && !dq_rsv) begin
            do_z = 1'b1;
            d_st = 1'b1; d_st_new = touch(dq_st, dq_hw); d_st_new[5 + dq_hw] = 1'b1;
          end else if (!hid_dlock && !dq_rsv) begin
            op_way = d_vic; do_z = 1'b1; do_tw = 1'b1; tw_tag = dq_a[31:12];
            do_cp = d_vdirty; cp_from_vic = 1'b1;
            d_st = 1'b1; d_st_new = touch(dq_st, d_vic); d_st_new[5 + d_vic] = 1'b1;
          end else
            do_cbz = 1'b1;                      // locked (or the bypass page): zeros to memory, no allocation
        K_DCBST:                                // 3.7.5
          if (dq_any && !dq_rsv && d_hdirty) begin
            do_cp = 1'b1; d_st = 1'b1; d_st_new[5 + dq_hw] = 1'b0;
          end
        K_DCBF:                                 // 3.7.6
          if (dq_any && !dq_rsv) begin
            do_cp = d_hdirty; do_tw = 1'b1;
            d_st = 1'b1; d_st_new[5 + dq_hw] = 1'b0;
          end
        K_DCBI:                                 // 3.7.1
          if (dq_any && !dq_rsv) begin
            do_tw = 1'b1;
            d_st = 1'b1; d_st_new[5 + dq_hw] = 1'b0;
          end
        default: ;
      endcase
    end else if (sn_c && sn_hit) begin
      op_way = sn_hw; d_st_new = st_sn;
      if (sn_dty) begin do_cp = 1'b1; d_st = 1'b1; d_st_new[5 + sn_hw] = 1'b0; end
      if (sn_iq) do_tw = 1'b1;                  // tw_tag: RSV_TAG
    end
  end

  // ============================================================ posting
  // A store is answered at once when whatever its lookup finds can be taken.
  // R may hold the previous posted store, being absorbed now: only when that
  // one goes to SB is the next one safe. Nothing else may be in R or X: its
  // answer could come in the same cycle as the posted one.
  // (dtg2) r_to_sb's register terms as a kept net of their own, read by dtg's pd1 too: pd1's own copy of them put
  // r_byp 5 -> 7 loads (p8c_stk15), and r_byp is on r_a -> x_v (cmb3_s1 -0.681, cmb3_s2 -0.733)
  (* keep = 1 *) wire rts_n = lr && r_post && r_k == K_ST && !r_byp && !wt;
  wire r_to_sb  = rts_n && any;
  // (not while a snoop holds the read port or decides: the posted store's
  // lookup must come the next cycle and find what base_ok saw)
  wire base_ok  = !wk_act && !wk_req && !dq_v && !mq_v && !f_act && !cp_act && !z_act && !uq_v &&
                  tw_en_q == 2'd0 && !sn_np && !rst;
  wire post     = d_req && d_we && d_op == 3'd0 && base_ok && !x_v && (!r_v || r_to_sb) && !(XLP && d_xlp);

  // ============================================================ the fill
  // from MQ (older), or straight from DQ when the port is free
  wire fill_free = mp_idle && !wb_pend && !f_act && !cp_act && !z_act && !uq_v;
  wire fill_go   = fill_free && (mq_v || d_alloc);
  wire fs_mq     = mq_v;                        // the fill's source
  wire [31:2]  fs_a     = fs_mq ? mq_a     : dq_a;
  wire [1:0]   fs_way   = fs_mq ? mq_way   : d_way;
  wire         fs_vd    = fs_mq ? mq_vdirty : d_wbv;
  wire         fs_mrg   = WV && (fs_mq ? mq_mrg : d_mrg);
  wire [19:0]  fs_vtag  = fs_mq ? mq_vtag  : dq_tg[d_vic];
  wire [19:0]  fs_otag  = fs_mq ? mq_otag  : dq_tg[d_way ^ 2'd1];
  wire [2:0]   fs_k     = fs_mq ? mq_k     : dq_k;
  wire [3:0]   fs_be    = fs_mq ? mq_be    : dq_be;
  wire [31:0]  fs_wd    = fs_mq ? mq_wd    : dq_wd;
  // WV: a store miss in work RAM is allocated without a read; the beats are made here
  // (fsi) the compare per source from its registers, mq_v last (was mq_v -> fs_a / fs_k -> the compare)
  (* keep = 1 *) wire fi_m = mq_k == K_ST && mq_a[31:23] == WVA;
  (* keep = 1 *) wire fi_d = dq_k == K_ST && dq_a[31:23] == WVA;
  wire         fs_int;
  generate if (WV) begin : g_fsi
    ppc_lut6d #(.M (64'hD8D8_D8D8_D8D8_D8D8)) u_fsi (.i ({1'b0, 1'b0, 1'b0, fi_d, fi_m, mq_v}), .o (fs_int));
  end else begin : g_nfsi
    assign fs_int = 1'b0;
  end endgenerate
`ifdef VERILATOR
  always @(negedge clk) if (!rst && fs_int != (WV && fs_k == K_ST && fs_a[31:23] == WVA)) $fatal(1, "fsi: fs_int against the selected compare");
`endif
  wire         fs_cp    = fs_vd || fs_mrg;      // the line in the fill's way copied to the cast-out buffer
  wire beat     = (mp == MP_FILL) && m_rvalid;
  // an internal beat: one a cycle from the cycle after fill_go. A dirty victim's copy starts in that same cycle
  // and has the read port first (RD_CP), so it reads word base + k in the cycle beat k is registered, and beat k
  // is written an edge later: every word is read before its beat overwrites it, as for a fill from memory
  wire ibeat    = WV && f_act && f_int && f_ph == 2'd0;
  wire beat_x   = beat || ibeat;
  wire er_ans   = beat && f_cnt == 3'd0 && f_k == K_LD && !f_mrg;   // the critical word, as it arrives
  // A load to the line being filled, held in X by the set's block, is answered from the fill's own
  // copy of the words (fbuf) as soon as its word has arrived, not when the fill ends (study R104).
  // Not for a store miss's fill (its store is merged at the end), nor with a miss, decision or single
  // access waiting, nor in a retry phase; stores to the line, and every other access to the set, still
  // wait for the fill to end. The fill wrote the tags at its start, so the line is resident.
  // (an MLAB, R172: written a beat at a time at the beat's word, read asynchronously at X's word, as the eight
  // registers and their 8:1 select were; an MLAB's word is the registers' in every cycle, before and after a write)
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] fbuf [8];
  logic [7:0]  fav;
  wire fh = x_v && x_k == K_LD && !x_byp && x_ph == 2'd0 && f_act && f_k != K_ST && !f_mrg && x_a[31:5] == f_a[31:5] &&
            fav[x_a[4:2]] && !mq_v && !dq_v && !uq_v;
  wire srd_ans  = (mp == MP_SRD) && m_rvalid;
  wire cp_rd    = cp_act && !cp_cnt[3];
  wire z_wr     = z_act && !z_wcp && !z_cnt[3];

  // ============================================================ read port
  // By registers alone: the cast-out copy, else X while it can be looked up,
  // else a parked R (also while X waits for memory, so R is fresh when X is
  // answered), else the core's new address. A snoop takes the port as the
  // copy does (RD_CP, the copy first): no lookup follows a cycle it reads.
  localparam logic [1:0] RD_NEW = 2'd0, RD_X = 2'd1, RD_R = 2'd2, RD_CP = 2'd3;
  // (PRX: phase 3 too; x_ph is 0 or 3 is one LUT of x_ph's two bits, as x_ph == 0 was)
  wire         x_rdp  = (XLP && PRX) ? (x_ph[1] == x_ph[0]) : (x_ph == 2'd0);
  wire  [1:0]  rd_sel = (cp_rd || sn_rd) ? RD_CP : (x_v && x_rdp) ? RD_X : (r_v && !(r_fresh && !x_v)) ? RD_R : RD_NEW;
  wire  [9:0]  rd_cp  = (!SNOOP || cp_rd) ? {cp_set, cp_base + cp_cnt[2:0]} : {sn_addr[11:5], 3'd0};
  always_comb
    case (rd_sel)
      RD_CP:   rd_a = rd_cp;
      RD_X:    rd_a = x_a[11:2];
      RD_R:    rd_a = r_a[11:2];
      default: rd_a = d_addr[11:2];
    endcase

  // ============================================================ write port
  // WV: a merge fill's beat goes only into the lanes the line has not written (the copy's U bits, read from
  // the cast-out buffer at the beat's word: no write-back uses the buffer during that fill)
  wire  [2:0]     cb_ra = (WV && f_mrg && f_act) ? fb_w : wb_cnt;
  wire  [CBW-1:0] cbq   = cbm[cb_ra];
  wire  [3:0]     cb_u  = WV ? cbq[CBW-1 -: 4] : 4'h0;    // [lane]
  always_comb begin
    wr_a = 10'd0; wr_d = 32'd0; wr_en = '0; wr_u = 1'b0;
    if (fb_v) begin
      wr_a = {f_a[11:5], fb_w}; wr_d = fb_d; wr_en[f_way] = (WV && fb_mrg) ? cb_u : 4'hF; wr_u = WV && fb_u;
    end else if (sb_v) begin
      wr_a = sb_a[11:2]; wr_d = sb_wd;
      wr_en[sb_way] = {sb_be[0], sb_be[1], sb_be[2], sb_be[3]};
    end else if (z_wr) begin
      wr_a = {z_set, z_cnt[2:0]}; wr_en[z_way] = 4'hF;
    end
  end

  // ============================================================ state write
  // one a cycle: the sweep, a hit's (registered), or DQ's decision; DQ's set
  // is blocked to lookups while it is decided, so it needs no forwarding
  always_comb begin
    st_we = 1'b0; st_wa = s_set; st_wd = s_new;
    if (wk_act)    begin st_we = 1'b1; st_wa = wk_cnt[6:0]; st_wd = 9'd0; end
    else if (s_v)  st_we = 1'b1;
    else if (d_st) begin st_we = 1'b1; st_wa = dq_set; st_wd = d_st_new; end
  end

  // ============================================================ output
  // (ldw, drs) the load word as one fixed cell a bit: fh ? the fill buffer's word : er_srd ? m_rdata :
  // the store-buffer / dq select (today's priority); i = {0, fh, er_srd, fbm, m_rdata, oth}. fh reaches d_rdata through one
  // cell, not through the shared (er_ans || srd_ans || fh) and the map's select cells (x_a -> fh -> d_rdata L6 -> L4)
  (* keep = 1 *) wire er_srd = er_ans || srd_ans;
  logic [31:0] ld_oth;
  // (ldw2) the fill buffer's word as rq27 read it, byte slices in a loop, so fbuf is built as rq27's altsyncram
  logic [31:0] ld_fbm;
  always_comb for (int l = 0; l < 4; l++) ld_fbm[31-8*l -: 8] = fbuf[x_a[4:2]][31-8*l -: 8];
  always_comb
    for (int l = 0; l < 4; l++) begin
      if (sb_m && sb_be[3-l])        ld_oth[31-8*l -: 8] = sb_wd[31-8*l -: 8];
      else if (sbl_m && sbl_be[3-l]) ld_oth[31-8*l -: 8] = sbl_wd[31-8*l -: 8];
      else                           ld_oth[31-8*l -: 8] = dq[pw_d][31-8*l -: 8];   // (pwd)
    end
  localparam logic [63:0] LDW_M = 64'hF0F0_CCAA_F0F0_CCAA, LDW_P = 64'hF0F0_CCAA_F0F0_CCAA;
  wire [31:0] ld_word;
  genvar ldb;
  generate
  for (ldb = 0; ldb < 32; ldb = ldb + 1) begin : g_ldw
    ppc_lut6d #(.M (ldb == 5 ? LDW_P : LDW_M)) u_ldw (.i ({1'b0, fh, er_srd, ld_fbm[ldb], m_rdata[ldb], ld_oth[ldb]}), .o (ld_word[ldb]));
  end
  endgenerate
`ifdef VERILATOR
  logic [31:0] ld_word_x;                              // today's form, for the check
  always_comb
    for (int l = 0; l < 4; l++) begin
      if (er_ans || srd_ans || fh)   ld_word_x[31-8*l -: 8] = fh ? fbuf[x_a[4:2]][31-8*l -: 8] : m_rdata[31-8*l -: 8];
      else if (sb_m  && sb_be[3-l])  ld_word_x[31-8*l -: 8] = sb_wd[31-8*l -: 8];
      else if (sbl_m && sbl_be[3-l]) ld_word_x[31-8*l -: 8] = sbl_wd[31-8*l -: 8];
      else                           ld_word_x[31-8*l -: 8] = dq[pw_d][31-8*l -: 8];
    end
  always @(negedge clk) if (!rst && ld_word != ld_word_x) $fatal(1, "ldw: ld_word %08X against today's %08X", ld_word, ld_word_x);
`endif

  // (preserve, R108: the release fits retimed d_valid's register back into the D-cache, so every reader
  // in the core, WB's and MEM's holds and the commit enables behind them, started a LUT after it)
  (* preserve *) logic d_valid_q;
  assign d_valid = d_valid_q;
  always_ff @(posedge clk) begin
    d_valid_q <= !rst && (post_c || la_c || er_ans || srd_ans || fh);   // (dtg)
    d_rdata <= ld_word;
  end
  // The early word (EARLY, ppc_core LU2): ld_word is dq[pw] unless a fill word, a single read's, the fill
  // buffer's or a store-buffer byte goes in, and d_rdata always takes ld_word; so with none of those this
  // cycle, d_rdata next cycle is this cycle's dq[pw]. d_eok says so, from the same selects as ld_word's;
  // the hit is not in it (the core takes d_eok with d_valid). The core takes dq[pw] in the lookup cycle as
  // its operand where a load's consumer has left ID, and confirms it with d_valid and d_eok.
  assign d_eword = EARLY ? dq[pw_d] : 32'd0;   // (pwd)
  assign d_ew4   = EARLY ? dq : '0;
  assign d_epw   = EARLY ? pw_d : 2'd0;   // (pwd)
  always_ff @(posedge clk)
    d_eok <= EARLY && !(er_ans || srd_ans || fh) && !(sb_m && |sb_be) && !(sbl_m && |sbl_be);
`ifdef VERILATOR
`ifndef LU2_NOCHK
  logic [31:0] e_chk;
  always_ff @(posedge clk) e_chk <= dq[pw];
  always_ff @(posedge clk) if (!rst && d_eok && d_rdata != e_chk) $fatal(1, "dcache: d_eok with d_rdata %08X not last cycle's early word %08X", d_rdata, e_chk);
`endif
`endif

  // ============================================================ R, X
  // Only the valid bits (and X's phase and known way) wait on the compare.
  wire l_end  = (lk && l_ans) || l_post;        // the lookup ends its request
  wire x_end  = x_v && ((lx && lk && l_ans) || er_ans || srd_ans || fh);
  wire x_take = lr && !l_end;                   // R's lookup did not end it: to X
  wire r_v_n     = d_req || (r_v && !lr && !xk_r);
  wire r_fresh_n = d_req ? rd_sel == RD_NEW : rd_sel == RD_R;
  wire x_v_n     = x_v ? !x_end && !xk_x : x_take && !xk_r;
  // (dcs) the cells' mask: inputs {s, s, b, b, a, a}, o = s ? a : b
  function automatic logic [63:0] dcs_mask();
    for (int n = 0; n < 64; n++) dcs_mask[n] = n[4] ? n[0] : n[2];
  endfunction
  localparam logic [63:0] DCS_S = dcs_mask();
  // (dcs3) private copies of the compare's any and the store buffer's vp for the case cells: dcs2's cells were
  // three more loads on any (6 -> 9) and two on vp~0 (3 -> 5) in cmb1's map, and any is on the D-cache's sibling
  // endpoints (cmbH_s2: the tag -> any -> uq_v / x_ph / d_valid_q, -0.936 ns). Each copy is a cell of the nets the
  // original is built from (hv[0..3]; vp00..vp11, sbl_m, sb_m), so any and vp keep their own loads.
  function automatic logic [63:0] dcs_mask2(input int k);
    for (int n = 0; n < 64; n++)
      dcs_mask2[n] = (k == 0) ? (n[0] || n[1] || n[2] || n[3])                     // any: inputs {h3, h3, h3, h2, h1, h0}
                              : (n[5] ? (n[4] ? n[3] : n[2]) : (n[4] ? n[1] : n[0]));   // vp: {sb_m, sbl_m, 11, 10, 01, 00}
  endfunction
  localparam logic [63:0] DCS_A = dcs_mask2(0), DCS_V = dcs_mask2(1);
  // x_v's next value, and d_rdy's, for each of the lookup's three cases, from registers and the
  // request (d_req); the compare (any, hp) chooses last, one level after the tags' hit (the
  // 100 MHz builds' tag RAM and r_a into x_v: the compare, any, the outcome and x_v's next value
  // were four levels after the hit)
  function automatic logic xvn_f(input logic a_la, input logic a_x_v, input logic a_lx, input logic a_lk,
                                 input logic a_xa, input logic a_lr, input logic a_l_post);   // a_xa: er_ans || srd_ans || fh
    xvn_f = a_x_v ? !((a_lx && a_lk && a_la) || a_xa) : (a_lr && !((a_lk && a_la) || a_l_post));
  endfunction
  function automatic logic rdy_f(input logic a_xvn, input logic a_r_v_n, input logic a_r_fresh_n);
    rdy_f = !a_r_v_n || (a_r_fresh_n && !a_xvn);
  endfunction
  // (an answer from memory for X, xvxa, ends it whatever the compare says: it is taken in at the last
  // level for x_v and folded into each case's d_rdy, so the port's beat is not in front of the cases;
  // with it inside them, m_rvalid's owner through the beat into d_rdy was seven levels)
  wire xa_any = er_ans || srd_ans || fh;
  (* keep = 1 *) wire xvxa  = x_v && xa_any;
  (* keep = 1 *) wire xvn00 = xvn_f(lk00.ans, x_v, lx, lk, 1'b0, lr, l_post);
  (* keep = 1 *) wire xvn10 = xvn_f(lk10.ans, x_v, lx, lk, 1'b0, lr, l_post);
  (* keep = 1 *) wire xvn11 = xvn_f(lk11.ans, x_v, lx, lk, 1'b0, lr, l_post);
  wire xvn1p   = xvn_f(lk1p.ans, x_v, lx, lk, 1'b0, lr, l_post);   // (WV: a partial miss, never an answer)
  // (dcs) x_v's next value with the compare last: the hit case's select by vp and the other two cases' by any
  // as fixed cells (XV, YV), hp and xr in the last LUT. The map had built the select on lko.uq~0 (= any && !hp) and
  // idl_c's select (stD's map: any -> lko.uq~0 -> idl_c~0 -> comb~62 -> x_vc~0, four LUTs after any; stD_s3 r_a -> ...
  // -> x_v, -0.82 ns at 100 MHz). Each cell's inputs are nets the map already has (vp~0, the xvn cases, any); the case
  // terms stay two LUTs from x_v_c as in stD's map (dcs's first build put vp's cell in front of them: x_a -> fh -> xvxa
  // -> ... -> idl11 one LUT deeper, refused at the map gate). Inputs {s, s, b, b, a, a}: o = s ? a : b.
  wire xr = !xvxa && !xk_x && !(!x_v && xk_r);
  wire any_c, vp_c;
  ppc_lut6d #(.M (DCS_A)) u_anyc (.i ({hvp[3], hvp[3], hvp[3], hvp[2], hvp[1], hvp[0]}), .o (any_c));   // (hvp)
  ppc_lut6d #(.M (DCS_V)) u_vpc (.i ({sb_m, sbl_m, vp11, vp10, vp01, vp00}), .o (vp_c));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && (any_c != any || vp_c != vp)) $fatal(1, "dcs3: any / vp copies");
`endif
  // (dtg) x_ph's and d_valid's next values with the compare last, as dcs did for x_v and d_idle: each made for
  // the compare's cases from registers and the request, chosen by a copy of any of its own (any_d, a cell of hv[0..3],
  // so any keeps its loads) or by hv itself. x_ph reads only any (a phase is set only with no hit, or for a bypass that
  // ignores the compare), so its two bits are one cell after any_d; through hp / any -> lko -> x_ph's own select they
  // were four LUTs after hv (r7stk13_s2: the tag RAM -> hg_r -> ha_r -> hv -> hp -> lko.ph2~0 -> x_ph[1]~5 -> ~7 ->
  // x_ph, -0.793 / -1.253 ns; x_ph fails on all five stk13 seeds). d_valid: post's compare term (r_to_sb's any) as a
  // cell of hv and its two cases (one LUT after hv, two before: any -> post~2 -> post~3, r7stk13_s2's worst, -0.809),
  // and l_ans && !l_post chosen by hp, any_d and the hit case's select by vp_c (any -> lko.uq~0 -> d_valid_q~4 before,
  // s3 -0.331, s5 -0.277). The request's terms stay where they were (d_req, d_xlp: one LUT before d_valid_q).
  wire any_d;
  ppc_lut6d #(.M (DCS_A)) u_anyd (.i ({hvp[3], hvp[3], hvp[3], hvp[2], hvp[1], hvp[0]}), .o (any_d));   // (hvp)
  logic [1:0] xph_n0, xph_n1;
  always_comb begin
    xph_n0 = x_ph; xph_n1 = x_ph;
    if (!x_v) begin
      xph_n0 = (XLP && r_xlp) ? 2'd3 : lk00.ph1 ? 2'd1 : lk00.ph2 ? 2'd2 : 2'd0;
      xph_n1 = (XLP && r_xlp) ? 2'd3 : lk10.ph1 ? 2'd1 : lk10.ph2 ? 2'd2 : 2'd0;
      if (xg_r) begin xph_n0 = 2'd0; xph_n1 = 2'd0; end
    end else if (xg_x) begin
      xph_n0 = 2'd0; xph_n1 = 2'd0;
    end else if (lx) begin
      if (lk00.ph1) xph_n0 = 2'd1;
      if (lk00.ph2) xph_n0 = 2'd2;
      if (lk10.ph1) xph_n1 = 2'd1;
      if (lk10.ph2) xph_n1 = 2'd2;
    end
  end
  wire [1:0] xph_c;
  ppc_lut6d #(.M (DCS_S)) u_xph0 (.i ({any_d, any_d, xph_n0[0], xph_n0[0], xph_n1[0], xph_n1[0]}), .o (xph_c[0]));
  ppc_lut6d #(.M (DCS_S)) u_xph1 (.i ({any_d, any_d, xph_n0[1], xph_n0[1], xph_n1[1], xph_n1[1]}), .o (xph_c[1]));
  function automatic logic [63:0] dtg_mask(input int k);
    for (int n = 0; n < 64; n++)
      dtg_mask[n] = (k == 0) ? ((n[0] || n[1] || n[2] || n[3]) ? n[5] : n[4])        // pd: {pd1, pd0, h3, h2, h1, h0}
                             : (n[0] ? (n[1] ? n[2] : n[3]) : n[4]);                  // (dtg3) la: {0, la_y, la1p, la11, vp_c, hp}
  endfunction
  localparam logic [63:0] DTG_P = dtg_mask(0), DTG_L = dtg_mask(1);
  wire pd1 = base_ok && !x_v && (!r_v || rts_n);
  wire pd0 = base_ok && !x_v && !r_v;
  wire pd_c, la1, la_c;
  ppc_lut6d #(.M (DTG_P)) u_pdc (.i ({pd1, pd0, hv[3], hv[2], hv[1], hv[0]}), .o (pd_c));
  wire post_c = d_req && d_we && d_op == 3'd0 && pd_c && !(XLP && d_xlp);
  wire la00 = lk00.ans && !l_post, la10 = lk10.ans && !l_post, la11 = lk11.ans && !l_post, la1p = lk1p.ans && !l_post;
  // (dtg3) vp_c in the last cell beside hp, the no-hit cases' select by any_d one cell before (la_y): dtg / dtg2
  // chose vp first (u_la1) and put the store buffer's vp one LUT deeper into d_valid_q than cmb3 (8 -> 9; r8stk16_s2: x_rwv
  // -> ... -> vp01 -> u_vpc -> u_la1 -> u_lac -> d_valid_q, -0.375 ns, failing). Now vp as cmb3 (vp -> one cell -> the last
  // LUT), hp as cmb3, any_d one LUT later than dtg2 (any_d -> la_y -> la_c) and as deep as cmb3's any -> lko.uq~0 -> ~4.
  // (dvl) u_lay folded into the last cell: la1p is la10 for every input (lkf reads a_pm only with a_any and
  // a_hp in a load's hit case, where neither answers: lk1p.ans == lk10.ans; the map had merged the two nets already, so
  // u_lac read la10 on la1p's pin), so la_c = hp ? (vp_c ? la11 : la10) : (any_d ? la10 : la00) is six inputs, one cell
  // after any_d as after hp. Through u_lay the compare's any_d was two cells from d_valid_q's last LUT, hp one.
  // i = {hp, vp_c, any_d, la11, la10, la00}
  function automatic logic [63:0] dvl_mask();
    for (int n = 0; n < 64; n++) dvl_mask[n] = n[5] ? (n[4] ? n[2] : n[1]) : (n[3] ? n[1] : n[0]);
  endfunction
  localparam logic [63:0] DVL_M = dvl_mask();
  assign la1 = 1'b0;
  ppc_lut6d #(.M (DVL_M)) u_lac (.i ({hp_v, vp_c, any_d, la11, la10, la00}), .o (la_c));
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && la1p != la10) $fatal(1, "dvl: la1p against la10");
`endif
`ifdef VERILATOR
  logic [1:0] xph_ref;
  always_comb begin
    xph_ref = x_ph;
    if (!x_v) begin
      xph_ref = (XLP && r_xlp) ? 2'd3 : l_ph1 ? 2'd1 : l_ph2 ? 2'd2 : 2'd0;
      if (xg_r) xph_ref = 2'd0;
    end else if (xg_x) xph_ref = 2'd0;
    else if (lx) begin
      if (l_ph1) xph_ref = 2'd1;
      if (l_ph2) xph_ref = 2'd2;
    end
  end
  always_ff @(posedge clk)
    if (!rst && (any_d != any || xph_c != xph_ref || post_c != post || la_c != (l_ans && !l_post)))
      $fatal(1, "dtg: x_ph / d_valid's cells");
`endif
  wire xv_x;
  // (vpx) WV: the case select before the NOR (u_vxa / u_vxb), the NOR in u_xvx: xv_x = (vxa || vxb) ? xvn1p :
  // xvn11, = vp_c ? xvn11 : xvn1p (vp = !(vxa || vxb): both selects take the same case); vp_c / u_vpc stay for u_lac / u_idx.
  // The vp chain into x_v's D and x_vc's D / rdy_c 7 -> 6 levels (rq25 s5 -1.063, rq26 s3 -0.963: u_xvp -> pw_pre -> u_pw ->
  // u_bs -> vp* -> u_vpc -> u_xvx -> u_xvf0).
  generate if (WV) begin : g_vpx
    wire vxa, vxb;
    ppc_lut6d #(.M (64'hFF00_F0F0_CCCC_AAAA)) u_vxa (.i ({sb_m, sbl_m, vas[3], vas[2], vas[1], vas[0]}), .o (vxa));
    ppc_lut6d #(.M (64'hFF00_F0F0_CCCC_AAAA)) u_vxb (.i ({sb_m, sbl_m, vbs[3], vbs[2], vbs[1], vbs[0]}), .o (vxb));
    ppc_lut6d #(.M (64'hF1E0_F1E0_F1E0_F1E0)) u_xvx (.i ({1'b0, 1'b0, xvn11, xvn1p, vxb, vxa}), .o (xv_x));
`ifdef VERILATOR
    always_ff @(posedge clk) if (!rst && !(vxa || vxb) != vp) $fatal(1, "vpx: u_vxa / u_vxb against vp");
`endif
  end else begin : g_nvpx
    ppc_lut6d #(.M (DCS_S)) u_xvx (.i ({vp_c, vp_c, xvn1p, xvn1p, xvn11, xvn11}), .o (xv_x));
  end endgenerate
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && xv_x != (vp_c ? xvn11 : xvn1p)) $fatal(1, "vpx: xv_x against vp_c ? xvn11 : xvn1p");
`endif
  // (xvf) the no-hit cases' select by any_c folded into the last cell: x_v_c = xr && (hp ? xv_x : (any_c ?
  // xvn10 : xvn00)) is six inputs, one LUT after any_c and hp. u_xvy put a cell between any_c and the last LUT, and
  // synthesis's last LUT (x_vc~0) served both x_v and x_vc, so the fitter packed neither and both took it through asdata
  // (c95_s2 at 95.238 MHz: the tag RAM -> hg_r -> ha_r -> hv -> u_anyc -> u_xvy -> x_vc~0 -> x_v's asdata, -0.918 ns at
  // slow -40; c95_s6 / s7 the same last two hops from mq_a / tw_set_q). Now a cell for x_v's D alone and one for x_vc's D,
  // which also gives x_v_c to its other reader (rdy_c, d_rdy's LUT: a combinational load, so x_vc still packs with it).
  // The first build (probe/p15_xvf3) had a third cell for rdy_c: xvn10 4 -> 6 loads and u_xvx 2 -> 3 on c95_s7's x_v row.
  function automatic logic [63:0] xvf_mask();          // i = {xr, hp, xv_x, any_c, xvn10, xvn00}
    for (int n = 0; n < 64; n++) xvf_mask[n] = n[5] && (n[4] ? n[3] : (n[2] ? n[1] : n[0]));
  endfunction
  localparam logic [63:0] XVF_M = xvf_mask();
  wire [1:0] xvf;
  ppc_lut6d #(.M (XVF_M)) u_xvf0 (.i ({xr, hp_x, xv_x, any_c, xvn10, xvn00}), .o (xvf[0]));   // x_v's D
  ppc_lut6d #(.M (XVF_M)) u_xvf1 (.i ({xr, hp_x, xv_x, any_c, xvn10, xvn00}), .o (xvf[1]));   // x_vc's D, rdy_c
  wire x_v_c   = xvf[1];
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && xvf != {2{xr && (hp ? xv_x : (any_c ? xvn10 : xvn00))}}) $fatal(1, "xvf: x_v's cells");
`endif
  // d_rdy from x_v's next value, so EX's request (d_req, in r_v_n and r_fresh_n) is one level from it:
  // formed per case beside the compare, the request was three levels deep (R108, cH's release fit:
  // op_x -> d_rdy_q, -1.55 ns), the compare one level less than this
  (* keep = 1 *) wire r_hold = r_v && !lr && !xk_r;     // R stays (with no request)
  wire rdy_c   = !(d_req || r_hold) || ((d_req ? rd_sel == RD_NEW : rd_sel == RD_R) && !x_v_c);
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (x_v_c != x_v_n || rdy_c != (!r_v_n || (r_fresh_n && !x_v_n)))) $fatal(1, "dcache x_v, d_rdy by case");
`endif
  always_ff @(posedge clk) begin
    l_x <= rd_sel == RD_X;
    rd_set_q <= rd_a[9:3];
    st_q     <= stm[rd_a[9:3]];
    st_wb_q  <= st_we && st_wa == rd_a[9:3];
    st_wd_q  <= st_wd;
    sbyp_q   <= r_set == rd_a[9:3];
    if (rst) begin
      r_v <= 1'b0; r_fresh <= 1'b0; r_post <= 1'b0; x_vc <= 1'b0; d_rdy_q <= 1'b0;
    end else begin
      r_v     <= r_v_n;
      r_fresh <= r_fresh_n;
      x_vc    <= xvf[1];
      // the next cycle's d_rdy: R will be free at its end (empty, or looked up)
      d_rdy_q <= rdy_c;
      // (rpc) post_c, not post: the same value (the dtg check above holds post_c == post every cycle), with
      // the compare's term one cell after hv (u_pdc, any ? pd1 : pd0) as d_valid's is. Through post the map built r_post
      // from u_any -> r_post~0 -> r_post~1, three LUTs after hv (c95_s2 at 95.238 MHz: the tag RAM -> hg_r -> ha_r -> hv ->
      // u_any -> r_post~0 -> r_post~1 -> r_post, -0.833 ns at slow -40)
      if (d_req) r_post <= post_c;
      else if (lr) r_post <= 1'b0;
    end
    // R's fields load whenever a request may be made (d_rdy, a register): R
    // is then free at this edge (empty, or looked up now and copied to X if
    // its lookup does not end it), and d_req, late from EX, enables nothing
    if (d_rdy_q) begin
      r_k    <= (d_op == 3'd0) ? (d_we ? K_ST : K_LD) :
                (d_op == 3'd1) ? K_TCH : (d_op == 3'd2) ? K_DCBZ :
                (d_op == 3'd3) ? K_DCBST : (d_op == 3'd4) ? K_DCBF : K_DCBI;
      // (ras) r_a <= d_addr[31:2]: g_ras's registers (ena d_rdy_q)
      r_be   <= d_be;
      r_wd   <= d_wdata;
      r_dce  <= hid_dce;
      r_xlp  <= XLP && d_xlp;
    end else if (xg_r) begin                    // a parked R takes its page (XLP)
      // (ras) r_a[31:12] <= d_xpa: g_ras's registers (sload when !d_rdy_q)
      r_xlp  <= 1'b0;
    end
    if (!x_ve) begin                            // X copies R while free (xvs: x_v's copy)
      x_k <= r_k; x_a <= r_a; x_be <= r_be; x_wd <= r_wd; x_wimg <= r_wimg; x_rsv <= r_rsv; x_byp <= r_byp;
      x_dce <= r_dce;
      if (xg_r) begin                           // R's pending request, going to X as its page comes
        x_a[31:12] <= d_xpa; x_wimg <= d_xwimg; x_rsv <= d_xpa == RSV_TAG;
        x_byp <= d_xwimg[2] || !r_dce || d_xpa == RSV_TAG;
      end
      x_rwv <= l_rw;
      x_rw  <= hw;
    end else if (xg_x) begin                    // X's pending request takes its page and is looked up
      x_a[31:12] <= d_xpa; x_wimg <= d_xwimg; x_rsv <= d_xpa == RSV_TAG;
      x_byp <= d_xwimg[2] || !x_dce || d_xpa == RSV_TAG;
    end else if (lx) begin
      if (l_rw) x_rwv <= 1'b1;
      if (lk) x_rw <= hw;                       // used only with x_rwv, and the same on a retry
    end
  end
  always_ff @(posedge clk) x_ph <= xph_c;          // (dtg) x_ph's next value, the compare last (above)
  assign d_rdy = d_rdy_q;
  // (xvr) x_v and its three copies as fixed registers, d = xvf[0] (x_v's D cell), the reset on sclr: no shared
  // LUT between u_xvf0 and the registers (the copies as plain registers had one, x_vp~0)
  ppc_ffrd u_xv  (.clk (clk), .d (xvf[0]), .asdata (1'b0), .sclr (rst), .sload (1'b0), .ena (1'b1), .q (x_v));
  ppc_ffrd u_xvp (.clk (clk), .d (xvf[0]), .asdata (1'b0), .sclr (rst), .sload (1'b0), .ena (1'b1), .q (x_vp));
  ppc_ffrd u_xve (.clk (clk), .d (xvf[0]), .asdata (1'b0), .sclr (rst), .sload (1'b0), .ena (1'b1), .q (x_ve));
  ppc_ffrd u_xvw (.clk (clk), .d (xvf[0]), .asdata (1'b0), .sclr (rst), .sload (1'b0), .ena (1'b1), .q (x_vw));
`ifdef VERILATOR
  logic x_v_sh;                                     // today's update, for the check
  always_ff @(posedge clk) x_v_sh <= rst ? 1'b0 : xvf[0];
  always_ff @(posedge clk) if (!rst && x_v != x_v_sh) $fatal(1, "xvr: x_v against today's update");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (x_ve != x_v || x_vw != x_v) $fatal(1, "xvs: x_ve / x_vw against x_v");
`endif

  // ============================================================ the rest
  // the fill's copy of its words (fh), written as the beat is registered: the FU branch below (!rst, f_act, no
  // fill_go: fill_free needs !f_act)
  always_ff @(posedge clk) if (!rst && f_act && beat_x) fbuf[f_a[4:2] + f_cnt] <= m_rdata;
  always_ff @(posedge clk) begin
    t_alloc <= 1'b0;
    dcfi_ack <= 1'b0;
    fb_v    <= 1'b0;
    sbl_v   <= sb_v;
    sbl_a   <= sb_a; sbl_be <= sb_be; sbl_wd <= sb_wd;
    tw_last <= tw_en_q != 2'd0;
    tw_lset <= tw_set_q;
    tw_en_q <= 2'd0;
    twv_q   <= 1'b0;                                 // (twc)
    cp_dv   <= cp_rd;
    cp_dw   <= cp_base + cp_cnt[2:0];
    dcfi_q  <= hid_dcfi;
    // L's registered outcomes
    s_v     <= l_st && !rst;
    s_set   <= r_set; s_st <= st; s_way <= hw; s_dirty <= l_dirty;
    dq_v    <= l_dq && !rst;
    dq_k    <= r_k_l; dq_be <= r_be_l; dq_wd <= r_wd_l; dq_rsv <= r_rsv_l;
    dq_a    <= (SNOOP && sn_st == SN_B) ? {sn_addr, 3'd0} : r_a_l;   // (SN_B: no lookup this cycle)
    dq_any  <= any; dq_hw <= hw; dq_inv <= inv; dq_st <= st; dq_tg <= tg;
    for (int w = 0; w < 4; w++) sn_hv[w] <= tg[w] == sn_addr[31:12];

    if (rst) begin
      mq_v <= 1'b0; f_act <= 1'b0; cp_act <= 1'b0; z_act <= 1'b0; sb_v <= 1'b0; sbl_v <= 1'b0;
      uq_v <= 1'b0; wb_pend <= 1'b0; cb_zero <= 1'b0; mp <= MP_IDLE; m_req <= 1'b0;
      wk_act <= 1'b1; wk_cnt <= 8'd0; wk_req <= 1'b0; tw_last <= 1'b0; cp_dv <= 1'b0;
    end else begin
      // ---- sweep (reset, DCFI with the cache enabled: table 2-2)
      if (hid_dcfi && !dcfi_q && hid_dce) wk_req <= 1'b1;
      if (wk_act) begin
        tw_en_q  <= 2'b11;
        tw_set_q <= wk_cnt[6:0];
        twv_q    <= 1'b1; tws_q <= wk_cnt[6:0];   // (twc)
        tw_d_q   <= {4{RSV_TAG}};
        wk_cnt   <= wk_cnt + 8'd1;
        if (wk_cnt == 8'd127) wk_act <= 1'b0;
      end else if (wk_req && quiet && !r_v && !x_v && !sn_np) begin
        wk_req <= 1'b0; wk_act <= 1'b1; wk_cnt <= 8'd0; dcfi_ack <= 1'b1;
      end

      // ---- SB (its fields load every cycle; only sb_v waits on the compare)
      sb_v <= l_sb || (f_act && f_ph == 2'd1 && f_k == K_ST);
      if (f_act && f_ph == 2'd1) begin
        sb_a <= f_a; sb_be <= f_be; sb_wd <= f_wd;    // (sbw: sb_way below)
      end else begin
        sb_a <= r_a_l; sb_be <= r_be_l; sb_wd <= r_wd_l;
      end

      // ---- UQ (likewise, while it is free)
      if (l_uq) uq_v <= 1'b1;
      if (!uq_v) begin
        uq_we <= (r_k_l == K_ST); uq_a <= r_a_l; uq_be <= r_be_l; uq_wd <= r_wd_l;
      end

      // ---- an allocation, in program order (the fill may start later)
      if ((d_alloc && !d_mrg) || (do_tw && cp_from_vic)) begin
        t_alloc <= 1'b1; t_alloc_set <= dq_set; t_alloc_way <= d_vic; t_alloc_tag <= dq_a[31:12];
      end
      if (d_alloc && !fill_go) begin
        mq_v <= 1'b1; mq_k <= dq_k; mq_a <= dq_a; mq_be <= dq_be; mq_wd <= dq_wd;
        mq_way <= d_way; mq_vtag <= dq_tg[d_vic]; mq_vdirty <= d_wbv; mq_otag <= dq_tg[d_way ^ 2'd1];
        mq_mrg <= d_mrg;
      end

      // ---- tag writes decided by DQ (cache operations)
      if (do_tw) begin
        tw_en_q  <= op_way[1] ? 2'b10 : 2'b01;
        tw_set_q <= dq_set;
        twv_q    <= 1'b1; tws_q <= dq_set;       // (twc)
        tw_d_q   <= {2{op_way[0] ? {dq_tg[op_way ^ 2'd1], tw_tag} : {tw_tag, dq_tg[op_way ^ 2'd1]}}};
      end

      // ---- CU
      if (do_cp) begin
        cp_act <= 1'b1; cp_wb <= 1'b1; cp_set <= dq_set; cp_way <= op_way; cp_base <= 3'd0; cp_cnt <= 4'd0;
        wb_a   <= {cp_from_vic ? dq_tg[op_way] : dq_a[31:12], dq_set};
      end else if (fill_go && fs_cp) begin
        cp_act <= 1'b1; cp_wb <= 1'b0; cp_set <= fs_a[11:5]; cp_way <= fs_way; cp_base <= fs_a[4:2];
        cp_cnt <= 4'd0;
        wb_a   <= {fs_vtag, fs_a[11:5]};
      end else if (cp_act) begin
        if (cp_rd) cp_cnt <= cp_cnt + 4'd1;
        else if (cp_dv) begin                   // the last word written to the buffer this edge
          cp_act <= 1'b0;
          if (cp_wb) wb_pend <= 1'b1;
        end
      end

      // ---- ZU
      if (do_z) begin
        z_act <= 1'b1; z_set <= dq_set; z_way <= op_way; z_cnt <= 4'd0; z_wcp <= do_cp;
      end else if (z_act) begin
        if (z_wcp) z_wcp <= cp_act;
        else if (!z_cnt[3]) z_cnt <= z_cnt + 4'd1;
        else z_act <= 1'b0;                     // the last zero was written an edge ago
      end
      if (do_cbz) begin
        wb_pend <= 1'b1; cb_zero <= 1'b1; wb_a <= dq_a[31:5];
      end

      // ---- FU
      if (fill_go) begin
        if (fs_mq) mq_v <= 1'b0;
        f_act <= 1'b1; f_ph <= 2'd0; f_cnt <= 3'd0; fav <= 8'd0;
        f_k   <= fs_k; f_a <= fs_a; f_be <= fs_be; f_wd <= fs_wd; f_way <= fs_way; f_wb <= fs_vd;
        f_int <= fs_int; f_mrg <= fs_mrg;
        tw_en_q  <= fs_way[1] ? 2'b10 : 2'b01;
        tw_set_q <= fs_a[11:5];
        twv_q    <= 1'b1; tws_q <= fs_a[11:5];   // (twc)
        tw_d_q   <= {2{fs_way[0] ? {fs_otag, fs_a[31:12]} : {fs_a[31:12], fs_otag}}};
      end else if (f_act) begin
        if (beat_x) begin
          fb_v <= 1'b1; fb_w <= f_a[4:2] + f_cnt; fb_d <= m_rdata; fb_u <= f_int; fb_mrg <= f_mrg;
          fav[f_a[4:2] + f_cnt] <= 1'b1;
          f_cnt <= f_cnt + 3'd1;
          if (f_cnt == 3'd7) f_ph <= 2'd1;
        end else if (f_ph != 2'd0) begin
          // 1: last beat writes next edge, a store is merged after it;
          // 2: last write lands; 3: visible to a read from the next edge
          if (f_ph == 2'd3) begin
            f_act <= 1'b0;
            if (f_wb) wb_pend <= 1'b1;
          end else f_ph <= f_ph + 2'd1;
        end
      end

      // ---- memory port
      case (mp)
        MP_IDLE: begin
          if (wb_pend && !cp_act) begin
            mp <= MP_RQ; m_req <= 1'b1; m_cmd <= MC_LINE_WR; m_addr <= {wb_a, 5'd0}; m_be <= 4'hF;
            wb_cnt <= 3'd0;
          end else if (fill_go && !fs_int) begin
            mp <= MP_RQ; m_req <= 1'b1; m_cmd <= MC_LINE_RD; m_addr <= {fs_a, 2'd0}; m_be <= 4'hF;
          end else if (uq_v && !f_act) begin
            mp <= MP_RQ; m_req <= 1'b1; m_cmd <= uq_we ? MC_WR : MC_RD; m_addr <= {uq_a, 2'd0}; m_be <= uq_be;
          end
        end
        MP_RQ: if (m_ack) begin
          m_req <= 1'b0;
          case (m_cmd)
            MC_LINE_WR: mp <= MP_WB;
            MC_LINE_RD: mp <= MP_FILL;
            MC_RD:      mp <= MP_SRD;
            default: begin mp <= MP_IDLE; uq_v <= 1'b0; end
          endcase
        end
        MP_WB: if (m_wnext) begin
          wb_cnt <= wb_cnt + 3'd1;
          if (wb_cnt == 3'd7) begin mp <= MP_IDLE; wb_pend <= 1'b0; cb_zero <= 1'b0; end
        end
        MP_FILL: if (m_rvalid && f_cnt == 3'd7) mp <= MP_IDLE;
        MP_SRD: if (m_rvalid) begin mp <= MP_IDLE; uq_v <= 1'b0; end
        default: mp <= MP_IDLE;
      endcase
    end
  end

  // ============================================================ the snoop
  // SN_W -> SN_A when nothing is in flight; SN_B goes on only when the lookup
  // that ran during SN_A left nothing either, and no tag was written at the
  // edge that read the tags it compares. The read was the snoop's: the cast-
  // out copy, which has the port first, is not active once the cache is
  // quiet. A hit's state write still pending (s_v) lands before SN_C reads
  // the set's state. DQ is then free in SN_C, and every cast-out and write-
  // back resource with it: nothing can start a fill, a copy or a write-back
  // while the push is out, so the next write-back is the snoop's.
  wire sn_ok_w = quiet && !wk_act;
  wire sn_ok_b = quiet && !tw_last && !wk_act;
  wire sn_wbd  = mp == MP_WB && m_wnext && wb_cnt == 3'd7;    // the push's last beat is taken
  // the reservation: lost to a snooped write of its line while the snoop is
  // in progress (from the cycle after sn_req is taken to the cycle before
  // sn_ack), also when the lwarx is made during that time
  wire sn_kw   = SNOOP && sn_st != SN_IDLE && sn_iq;
  wire rv_new  = sn_kw && r_a[31:5] == sn_addr;               // with rsv_q: r_a is the lwarx's line
  always_ff @(posedge clk) begin
    sn_ack_q <= 1'b0;
    rsv_q    <= d_req && d_rsv && !rst;
    if (rsv_q) rv_pa <= r_a[31:5];
    if (rst) begin
      sn_st <= SN_IDLE; rv_kill <= 1'b0;
    end else if (!SNOOP) begin
      sn_ack_q <= sn_req && !sn_ack_q;
    end else begin
      rv_kill <= rsv_q ? rv_new : (rv_kill || (sn_kw && rv_pa == sn_addr));
      case (sn_st)
        SN_IDLE: if (sn_req && !sn_ack_q) begin sn_st <= SN_W; sn_iq <= sn_inv; end
        SN_W:    if (sn_ok_w) sn_st <= SN_A;
        SN_A:    sn_st <= SN_B;
        SN_B:    if (sn_ok_b) sn_st <= SN_C;
        SN_C:    if (sn_hit && sn_dty) sn_st <= SN_WB;
                 else begin sn_st <= SN_IDLE; sn_ack_q <= 1'b1; end
        SN_WB:   if (sn_wbd) begin sn_st <= SN_IDLE; sn_ack_q <= 1'b1; end
        default: sn_st <= SN_IDLE;
      endcase
    end
  end
  assign sn_ack   = sn_ack_q;
  assign res_kill = SNOOP && (rv_kill || (rsv_q && rv_new));

  assign m_wdata = (m_cmd == MC_WR) ? uq_wd : cb_zero ? 32'd0 : cbq[31:0];
  // a cast-out's lanes: the bytes the line has written (WV), every byte for a zeroed line (dcbz locked)
  assign m_wbe   = (!WV || cb_zero) ? 4'hF : ~{cb_u[0], cb_u[1], cb_u[2], cb_u[3]};
  // d_idle from a register (R140): its next value from the next state of each of the seventeen registers it
  // reads. Formed in the cycle, the OR of those registers was two levels in front of the core's sync wait and
  // from there EX's hold into every operand register's enable and the queue's pops (ppc_cpu spike: cp_act ->
  // d_idle -> sync_wait_q -> qh_x -> f_hold -> fa_q's enable, -1.75 ns at 120 MHz, the spike's worst family).
  // Each term below is that register's assignment above, in the same priority (a later assignment wins).
  wire wk_go    = !wk_act && wk_req && quiet && !r_v && !x_v && !sn_np;     // the sweep starts (wk_req clears)
  wire mp_wbend = mp == MP_WB && m_wnext && wb_cnt == 3'd7;
  wire mp_uqend = (mp == MP_RQ && m_ack && m_cmd == MC_WR) || (mp == MP_SRD && m_rvalid);
  wire mpn_idle = (mp == MP_IDLE) ? !((wb_pend && !cp_act) || (fill_go && !fs_int) || (uq_v && !f_act)) :
                  (mp == MP_RQ)   ? (m_ack && m_cmd == MC_WR) :
                  (mp == MP_WB)   ? mp_wbend :
                  (mp == MP_FILL) ? (m_rvalid && f_cnt == 3'd7) :
                  (mp == MP_SRD)  ? m_rvalid : 1'b1;
  wire mq_v_n   = (d_alloc && !fill_go) || (mq_v && !(fill_go && fs_mq));
  wire f_act_n  = fill_go || (f_act && !(!beat_x && f_ph == 2'd3));
  wire cp_act_n = do_cp || (fill_go && fs_cp) || (cp_act && !(!cp_rd && cp_dv));
  wire z_act_n  = do_z || (z_act && !(!z_wcp && z_cnt[3]));
  wire wbp_set  = (!do_cp && !(fill_go && fs_cp) && cp_act && !cp_rd && cp_dv && cp_wb) || do_cbz ||
                  (!fill_go && f_act && !beat_x && f_ph == 2'd3 && f_wb);
  wire wb_pend_n = !mp_wbend && (wbp_set || wb_pend);
  wire uq_v_n   = !mp_uqend && (l_uq || uq_v);
  wire sb_v_n   = l_sb || (f_act && f_ph == 2'd1 && f_k == K_ST);
  wire tw_n     = wk_act || do_tw || fill_go;                                // tw_en_q's next value is nonzero
  wire wk_act_n = wk_act ? wk_cnt != 8'd127 : wk_go;
  wire wk_req_n = !wk_go && (wk_req || (hid_dcfi && !dcfi_q && hid_dce));
  wire fb_v_n   = !fill_go && f_act && beat_x;
  // (d_req, late from EX's translation, joins at the last level: r_v_n is d_req || r_hold)
  (* keep = 1 *) wire idl_n = !rst && !r_hold && !x_v_c && !l_dq && !mq_v_n && !f_act_n && !cp_act_n && !z_act_n &&
                              !wb_pend_n && !uq_v_n && mpn_idle && !sb_v_n && !tw_n && !wk_act_n && !wk_req_n && !fb_v_n;
  // (step 2) the same with the lookup's outcome case (hp, vp, any) chosen last: the terms that read the
  // outcome (x_v_c, l_dq, l_sb in sb_v_n, l_uq in uq_v_n) made for each of the four cases ahead (s1_s3: the tag RAM ->
  // hv -> any -> lko -> uq_v_n -> idl_n -> d_idle_q, -1.428 ns at 100 MHz)
  (* keep = 1 *) wire idl_b = !rst && !r_hold && !mq_v_n && !f_act_n && !cp_act_n && !z_act_n && !wb_pend_n && mpn_idle &&
                              !(f_act && f_ph == 2'd1 && f_k == K_ST) && !tw_n && !wk_act_n && !wk_req_n && !fb_v_n;
  function automatic logic idl_of(input lk_t L, input logic xvn, input logic xa, input logic kx, input logic xv,
                                  input logic kr, input logic ue, input logic uv);
    idl_of = !(!xa && xvn && !kx && !(!xv && kr)) && !L.dq && !L.sb && (ue || (!L.uq && !uv));
  endfunction
  (* keep = 1 *) wire idl00 = idl_b && idl_of(lk00, xvn00, xvxa, xk_x, x_v, xk_r, mp_uqend, uq_v);
  (* keep = 1 *) wire idl10 = idl_b && idl_of(lk10, xvn10, xvxa, xk_x, x_v, xk_r, mp_uqend, uq_v);
  (* keep = 1 *) wire idl11 = idl_b && idl_of(lk11, xvn11, xvxa, xk_x, x_v, xk_r, mp_uqend, uq_v);
  (* keep = 1 *) wire idl1p = idl_b && idl_of(lk1p, xvn1p, xvxa, xk_x, x_v, xk_r, mp_uqend, uq_v);
  // (dcs) the case select with the compare last: the hit case's by vp and the others' by any as fixed cells, hp
  // and d_req in the last LUT (stD's map: any -> lko.uq~0 -> idl_c~0 -> idl_c~1 -> d_idle_q~0, four LUTs after any;
  // stD_s1 / s5 the tag RAM -> ... -> d_idle_q, -0.77 / -1.09 ns at 100 MHz). The cases stay two LUTs from d_idle_q.
  wire idl_x, idl_y;
  ppc_lut6d #(.M (DCS_S)) u_idx (.i ({vp_c, vp_c, idl1p, idl1p, idl11, idl11}), .o (idl_x));
  ppc_lut6d #(.M (DCS_S)) u_idy (.i ({any_c, any_c, idl00, idl00, idl10, idl10}), .o (idl_y));
  wire idl_c = hp_v ? idl_x : idl_y;                // (hpv) hp's valid-group copy
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && idl_c != idl_n) $fatal(1, "dcache: d_idle's next value with the outcome last");
`endif
  (* preserve *) logic d_idle_q;
  always_ff @(posedge clk) d_idle_q <= idl_c && !d_req;
  assign d_idle  = d_idle_q;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (R1C && !rst && d_idle_q != (!r_v && !x_v && quiet && !wk_act && !wk_req && !fb_v))
      $fatal(1, "dcache: d_idle's register %b against its terms %b", d_idle_q, !r_v && !x_v && quiet && !wk_act && !wk_req && !fb_v);
`endif

`ifdef VERILATOR
`ifndef XLP_NOCHK
  // (XLP_NOCHK: off in the planted-fault runs, which the bench's reference must catch)
  // XLP: a pending request is never answered, and the memory answers that end X never meet it; its page and its
  // drop come once, while it waits; no request while one waits, but in the cycle of its page
  logic xl_w;                                   // a request whose page is pending is in R or X
  always_ff @(posedge clk) begin
    if (rst) xl_w <= 1'b0;
    else if (d_req && XLP && d_xlp) xl_w <= 1'b1;
    else if (d_xgo || d_xcan) xl_w <= 1'b0;
    if (!rst && XLP) begin
      if (x_v && x_ph == 2'd3 && (er_ans || srd_ans || fh)) $fatal(1, "dcache: a memory answer for X while its page is pending");
      if ((d_xgo || d_xcan) && !(xg_x || xg_r || xk_x || xk_r)) $fatal(1, "dcache: d_xgo / d_xcan with no request pending");
      if (d_xgo && d_xcan) $fatal(1, "dcache: d_xgo and d_xcan together");
      if (d_req && xl_w && !d_xgo) $fatal(1, "dcache: a request while one waits for its page");
      if (d_req && d_xlp && (d_op != 3'd0 || d_rsv)) $fatal(1, "dcache: a cache operation or lwarx with its page pending");
      if (x_v && x_ph == 2'd3 && r_v && r_xlp) $fatal(1, "dcache: two requests pending");
      if (lr && r_xlp && (l_ans || l_sb || l_uq || l_dq || l_st)) $fatal(1, "dcache: a pending request's lookup acted");
    end
  end
`endif
`endif
`ifdef PPC_CACHE_SIM
  // the protocol and the single write port, as the design relies on them
  logic [31:0] sim_cyc = 0;
  always_ff @(posedge clk) sim_cyc <= sim_cyc + 1;
  always_ff @(posedge clk) if (!rst) begin
    if (d_req && !d_rdy) $error("ppc_dcache: request with d_rdy low (cycle %0d)", sim_cyc);
    if (lr && r_post && !(lk && l_ans))
      $error("ppc_dcache: posted store not absorbed (cycle %0d, blk %b k %0d)", sim_cyc, blk, r_k);
    if (fb_v && (sb_v || z_wr)) $error("ppc_dcache: write port conflict (cycle %0d sb %b z %b)", sim_cyc, sb_v, z_wr);
    if (sb_v && z_wr) $error("ppc_dcache: write port conflict sb/z (cycle %0d)", sim_cyc);
    if (s_v && d_st) $error("ppc_dcache: two state writes (cycle %0d)", sim_cyc);
  end
`endif

  // (wmg) r_wimg as fixed registers: d = d_wimg (ppc_core's last WIMG cell), asdata = d_xwimg, sload =
  // !d_rdy_q, ena = d_rdy_q || xg_r, which is "if (d_rdy_q) r_wimg <= d_wimg; else if (xg_r) r_wimg <= d_xwimg": the
  // WIMG cell reaches the register's D with no LUT of the select between (cstf_s7: du_hp -> r_wimg~0 -> ~1 -> ~3)
  genvar rwb;
  generate for (rwb = 0; rwb < 4; rwb = rwb + 1) begin : g_rw
    ppc_ffsd u_rw (.clk (clk), .d (d_wimg[rwb]), .asdata (d_xwimg[rwb]), .sload (!d_rdy_q), .ena (d_rdy_q || xg_r), .q (r_wimg[rwb]));
  end endgenerate
`ifdef VERILATOR
  logic [3:0] r_wimg_sh;                            // today's update, for the check
  always_ff @(posedge clk) begin
    if (d_rdy_q) r_wimg_sh <= d_wimg; else if (xg_r) r_wimg_sh <= d_xwimg;
  end
  logic rw_ok = 1'b0;                               // (no reset on r_wimg: compared once both have loaded)
  always_ff @(posedge clk) begin
    if (d_rdy_q || xg_r) rw_ok <= 1'b1;
    if (rw_ok && r_wimg != r_wimg_sh) $fatal(1, "wmg: r_wimg %b against today's update %b", r_wimg, r_wimg_sh);
  end
`endif
endmodule

// (wmg) a fixed register with a synchronous load (ppc_core's ppc_ffs, a copy here for the unit bench)
module ppc_ffsd (input logic clk, input logic d, input logic asdata, input logic sload, input logic ena, output logic q);
`ifdef ALTERA_RESERVED_QIS
  dffeas #(.power_up ("low"), .is_wysiwyg ("true"), .dont_touch ("true")) u_f (
    .d (d), .clk (clk), .ena (ena), .clrn (1'b1), .prn (1'b1), .aload (1'b0), .asdata (asdata), .sclr (1'b0),
    .sload (sload), .q (q));
`else
  always_ff @(posedge clk) if (ena) q <= sload ? asdata : d;
`endif
endmodule

// (xvr) a fixed register with a synchronous clear and load (ppc_core's ppc_ffr, a copy for the unit bench)
module ppc_ffrd (input logic clk, input logic d, input logic asdata, input logic sclr, input logic sload, input logic ena,
                 output logic q);
`ifdef ALTERA_RESERVED_QIS
  dffeas #(.power_up ("low"), .is_wysiwyg ("true"), .dont_touch ("true")) u_f (
    .d (d), .clk (clk), .ena (ena), .clrn (1'b1), .prn (1'b1), .aload (1'b0), .asdata (asdata), .sclr (sclr),
    .sload (sload), .q (q));
`else
  always_ff @(posedge clk) if (ena) q <= sclr ? 1'b0 : sload ? asdata : d;
`endif
endmodule

// (dcs) a fixed LUT (ppc_core's ppc_lut6, a copy here: the D-cache's unit bench compiles this file alone)
module ppc_lut6d #(parameter logic [63:0] M = 64'd0) (input logic [5:0] i, output logic o);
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
