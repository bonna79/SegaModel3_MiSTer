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
// 603e instruction cache (manual 3.1; study D-15): 16 KiB, 4 ways, 128 sets
// of 32-byte lines, physically tagged, filled critical word first; the
// waiting word and every later word of the line are forwarded as they arrive
// (3.1.2), and other lines hit while the fill runs.
//
// CPU side: ppc_core's fetch protocol (i_req / i_addr, answered by a one-cycle
// i_valid with i_data, one request outstanding). i_data and i_valid are
// registers (R28: predecode at fetch cannot follow an M10K's clock-to-out).
// Added: i_wimg (the fetch's WIMG; only I is used, 3.5.3), i_seq, the HID0
// bits, icbi, i_idle and icfi_ack.
//
// i_seq: the core asserts it when i_addr is the previous request's + 4 under
// the same translation, so with the same WIMG (it may also be asserted across
// a 4 KiB page boundary; the cache does not trust it there). The core's i_addr[31:12] comes through fetch translation, so it
// is never compared in the request's cycle: a sequential request is answered
// from the predicted next word (nx), whose data and line are already known,
// and every other request is registered and compared a cycle later.
//
//   sequential, line known           i_valid the cycle after the request
//   other request, same line as kl   two cycles
//   other request, new line          three cycles (two when WAYPRED and the
//                                    hit is in the set's MRU way)
//
// The next line's tags are read while the current line streams (the tag
// RAM's port is free then), so a sequential fetch crosses a line without a
// bubble when the next line hits. Without i_seq (tied 0) every fetch is an
// "other request".
//
// After the tag compare (which follows an M10K's clock-to-out) only i_valid
// and registers are decided: the data RAM's next address, i_data's source,
// the set state write and the fill's tag-pair write never wait on it.
//
// Pre-read port (PRE = 1; study D-30, R61 design C): the core's BTB knows,
// with the request for a predicted branch's word B, that the request after it
// is the branch's target T, and the physical line and way T was fetched from
// last time (the entry's payload).
//
//   i_pv, i_pidx, i_pway, i_ppa   with B's request (a sequential one served
//                 by the fast path): the data and tag arrays are read at T's
//                 index at this edge, in place of the next sequential word and
//                 the lookahead.
//   i_pre         with T's request, the cycle after: T is answered at the next
//                 edge when tag[i_pway] = i_ppa (and ICE); otherwise T is an
//                 ordinary request (two or three cycles), so nothing is
//                 trusted that was not compared. kl / nx move to T's line, so
//                 T + 4 is sequential.
//
// i_way and i_arr go with every answer: the way that answered, and whether it
// came from the arrays (the core keeps them in the BTB entry it writes).
// i_ppa is never RSV_TAG for a line that can hit (the core writes RSV_TAG for
// a target answered by a single read).
//
// Two-word fetch (FETCH2 = 1; D-30): the data arrays are two banks per way,
// even and odd words (two 512 x 16 lanes each, the same 16 M10K), read at
// independent indices, so any word and the next one in its line come out
// together. Only the fast path answers two words: i_two says a sequential
// request now would get two (nx and nx + 1 are both in the known line and
// written), and the core asks for them with i_w2; the second word is
// i_data2. Every other answer is one word.
//
// Geometry beyond the 603e's (ISB = 1, study R121, fe119): 32 KiB, 4 ways of 8 KiB, 256 sets. A way is
// larger than a page, so the set's top bit is EA[19] (i_eix, untranslated, from the core's fetch address),
// not PA[19]: virtually indexed, physically tagged. The tag stays PA[0-19], so a hit is always the right
// physical line; a line fetched under two effective addresses whose EA[19] differ can sit in both sets,
// as two copies of the same memory, and icbi invalidates the set of both values of EA[19] (two tag writes)
// so neither survives it. Only the timing differs from the 16 KiB cache (ISB = 0, the 603e's 3.1); FETCH2
// is not built with ISB = 1.
//
// Cache-inhibited fetches (I = 1), HID0[ICE] = 0, and misses under
// HID0[ILOCK] (3.1.3.3) are single reads, never touching the arrays. icbi
// invalidates all four ways of the set its EA indexes (3.7.8); HID0[ICFI]
// and reset sweep every set, 128 cycles. As in ppc_dcache, a line is invalid
// when its tag is RSV_TAG, and fetches from that page are single reads.

module ppc_icache
  import ppc_cache_pkg::*;
#(
  parameter logic [19:0] RSV_TAG = 20'hF00FF,
  parameter bit          WAYPRED = 1'b1,
  parameter bit          PRE     = 1'b1,               // the pre-read port (above)
  parameter bit          FETCH2  = 1'b0,               // two-word answers (above; off by default, D-36)
  parameter bit          ISB     = 1'b0,               // 32 KiB, 256 sets, EA[19] in the index (above)
  parameter bit          PVK     = 1'b0,               // (icv) the read index takes i_pvk (below)
  parameter bit          XMD     = 1'b1                // (xmd2) i_xm: the pending request went untranslated (below)
)(
  input  logic        clk,
  input  logic        rst,

  input  logic        i_req,
  input  logic [31:0] i_addr,
  input  logic        i_seq,
  input  logic [3:0]  i_wimg,
  output logic        i_valid,
  output logic [31:0] i_data,
  output logic [31:0] i_dpd,
  output logic [31:0] i_dpd2,       // (usp) i_data's second copy (dont_merge), for ppc_pdec's uac / usp cells        // (uap) i_data again (dont_merge), for ppc_pdec's cells
  output logic [1:0]  i_way,        // with i_valid: the way that answered
  output logic        i_arr,        // ... from the arrays (not a single read)
  output logic [19:0] i_pa,         // ... and its physical page
  input  logic        i_pv,         // pre-read T at this edge (with B's request)
  input  logic        i_pvk,        // (icv, PVK) i_pv but for i_req (ptx: and the core's pt_q / redir_q): read under sq_a only
  input  logic [12:2] i_pidx,       // (bit 12, EA[19], used with ISB only)
  input  logic [1:0]  i_pway,
  input  logic [19:0] i_ppa,
  input  logic        i_pre,        // this request is T, pre-read at the last edge
  input  logic        i_eix,        // with i_req: EA[19] of the fetch (ISB only)
  input  logic        i_xm,         // (xmd2) from the request's next cycle: it went untranslated (the core's f_xm)
  output logic        i_two,        // a sequential request now gets two words ...
  input  logic        i_w2,         // ... and this one asks for them
  output logic [31:0] i_data2,      // with i_valid after an i_w2 request: the next word

  input  logic        hid_ice,
  input  logic        hid_ilock,
  input  logic        hid_icfi,
  output logic        icfi_ack,
  input  logic        icbi_req,     // held until icbi_ack
  input  logic [6:0]  icbi_set,     // EA[20-26]
  output logic        icbi_ack,
  output logic        i_idle,

  output logic        m_req,
  output logic [1:0]  m_cmd,
  output logic [31:0] m_addr,
  output logic [3:0]  m_be,
  input  logic        m_ack,
  input  logic        m_rvalid,
  input  logic [31:0] m_rdata,

  output logic        t_alloc,
  output logic [6+ISB:0] t_alloc_set,
  output logic [1:0]  t_alloc_way,
  output logic [19:0] t_alloc_tag
);

  localparam int SB = ISB ? 1 : 0;             // the extra set bit
  localparam int IW = 7 + SB, DW = 10 + SB, NS = 128 << SB;
  // a set index from EA[19] (e) and PA[20-26]; a data index from e and PA[20-29]; with ISB = 0, e is dropped
  function automatic logic [IW-1:0] six(input logic e, input logic [6:0] s);
    six = IW'({e, s});
  endfunction
  function automatic logic [DW-1:0] dix(input logic e, input logic [9:0] s);
    dix = DW'({e, s});
  endfunction
`ifdef VERILATOR
  initial if (ISB && FETCH2) $fatal(1, "ppc_icache: ISB with FETCH2 is not built");
`endif

  // ================================================================ arrays
  logic [DW-1:0]    rd_a;                       // data read index
  logic [IW-1:0]    ta_rd;                      // tag read index
  logic             fb_v;                       // a beat registered, written at the next edge
  logic [2:0]       fb_w;
  logic [31:0]      fb_d;
  logic [IW-1:0]    f_set;
  logic [1:0]       f_way;
  logic [3:0][31:0] dq, dq2;                    // the word read and (FETCH2) the next one
  logic [DW-1:0]    da;                         // the data output's index (registered rd_a)
  // (i13) rd_a again, a copy for each way's data RAMs and one for da (below)
  (* keep = 1 *) wire [DW-1:0] rd_w0, rd_w1, rd_w2, rd_w3, rd_ad;
  genvar gw, gl;
  generate
    if (FETCH2) begin : g_two
      // even bank at (w + 1) / 2 within the line, odd bank at w / 2 (for w = 7
      // the even read wraps in the line and is not used)
      // (the fast path's two next words come with their bank indices made from
      // registers, so the late two-word decision only selects)
      wire [8:0] ra_e = pre_take ? {i_pidx[11:5], i_pidx[4:3] + {1'b0, i_pidx[2]}} :
                        fast     ? (pair ? nx2_e : nx1_e) : {rd_a[9:3], rd_a[2:1] + {1'b0, rd_a[0]}};
`ifdef PPC_CACHE_SIM
      always_ff @(posedge clk)
        if (!rst && ra_e != {rd_a[9:3], rd_a[2:1] + {1'b0, rd_a[0]}}) $error("ppc_icache: even-bank index against rd_a");
`endif
      wire [8:0] ra_o = rd_a[9:1];
      logic [3:0][31:0] qe, qo;
      for (gw = 0; gw < 4; gw++) begin : g_way
        for (gl = 0; gl < 2; gl++) begin : g_lane
          ppc_cache_ram #(.W(16), .D(512)) u_e (
            .clk (clk), .we (fb_v && f_way == gw && !fb_w[0]), .wa ({f_set, fb_w[2:1]}), .wd (fb_d[31-16*gl -: 16]),
            .ra (ra_e), .q (qe[gw][31-16*gl -: 16]));
          ppc_cache_ram #(.W(16), .D(512)) u_o (
            .clk (clk), .we (fb_v && f_way == gw && fb_w[0]), .wa ({f_set, fb_w[2:1]}), .wd (fb_d[31-16*gl -: 16]),
            .ra (ra_o), .q (qo[gw][31-16*gl -: 16]));
        end
        assign dq[gw]  = da[0] ? qo[gw] : qe[gw];
        assign dq2[gw] = da[0] ? qe[gw] : qo[gw];
      end
    end else begin : g_one
      for (gw = 0; gw < 4; gw++) begin : g_way
        for (gl = 0; gl < 4; gl++) begin : g_lane
          ppc_cache_ram #(.W(8), .D(1024 << SB)) u_d (
            .clk (clk), .we (fb_v && f_way == gw), .wa ({f_set, fb_w}), .wd (fb_d[31-8*gl -: 8]),
            .ra (gw == 0 ? rd_w0 : gw == 1 ? rd_w1 : gw == 2 ? rd_w2 : rd_w3), .q (dq[gw][31-8*gl -: 8]));
        end
      end
      assign dq2 = '0;
    end
  endgenerate

  logic [1:0]  tw_en_q;
  logic [IW-1:0] tw_set_q;
  logic [79:0] tw_d_q;
  logic [39:0] tq0, tq1;
  ppc_cache_ram #(.W(40), .D(NS)) u_t0 (.clk (clk), .we (tw_en_q[0]), .wa (tw_set_q), .wd (tw_d_q[39:0]),
                                         .ra (ta_rd), .q (tq0));
  ppc_cache_ram #(.W(40), .D(NS)) u_t1 (.clk (clk), .we (tw_en_q[1]), .wa (tw_set_q), .wd (tw_d_q[79:40]),
                                         .ra (ta_rd), .q (tq1));
  logic [3:0][19:0] tg;
  assign tg = {tq1[19:0], tq1[39:20], tq0[19:0], tq0[39:20]};

  // {mru[1:0], plru[2:0]} per set, read at the set whose tags are out: an M10K read at the tags' own read
  // address (ta_rd, whose register is ta_idx), so its word is the set ta_idx names. The MLAB it replaces was
  // read asynchronously at ta_idx and saw a write made on the edge that loaded ta_idx; the M10K gives the old
  // word then, so that write is forwarded from registers (st_fwd below)
  logic        st_we;
  logic [IW-1:0] st_wa;
  logic [4:0]  st_wd;
  logic [4:0]  st_q;
  ppc_cache_ram #(.W(5), .D(NS)) u_st (.clk (clk), .we (st_we), .wa (st_wa), .wd (st_wd), .ra (ta_rd), .q (st_q));
  logic        st_wv;
  logic [IW-1:0] st_wq;
  logic [4:0]  st_fd;
  always_ff @(posedge clk) begin st_wv <= st_we; st_wq <= st_wa; st_fd <= st_wd; end
  // (i13) st_wv and st_wq again (dont_merge: the same next values) for i_data's way select alone (ws, below)
  (* dont_merge *) logic          st_wv_i;
  (* dont_merge *) logic [IW-1:0] st_wq_i;
  always_ff @(posedge clk) begin st_wv_i <= st_we; st_wq_i <= st_wa; end

  // ================================================================ state
  logic        pend, p_unc;
  logic        wi_q;                            // i_wimg[2] of the last cycle's request
  logic [31:2] pa;
  logic        pa_e;                            // ISB: EA[19] of pa's request
  logic [31:2] nx;                              // the next sequential word
  logic        nx_e;                            // ISB: EA[19] of nx's stream
  logic        fs_q;                            // nx can be answered at once
  logic        f2_q;                            // ... with nx + 1 beside it (FETCH2: i_two)
  logic [31:5] kl;                              // the known line: its way is kl_way
  logic        kl_e;                            // ISB: EA[19] of kl's set
  logic        kl_v;
  logic [1:0]  kl_way;
  logic        nl_v;                            // kl + 1 hits in nl_way (same page)
  logic [1:0]  nl_way;
  logic [4:0]  nl_st;                           // kl + 1's set state after that access
  logic        kt_v;                            // kl was entered by a crossing: its set's touch is
  logic [IW-1:0] kt_set;                        // made at the first word served from it
  logic [4:0]  kt_st;
  logic        da_av;                           // ... and it was written before it was read
  logic        ta_v, ta_look;                   // tags out: valid, and a lookahead
  logic [IW-1:0] ta_idx;
  logic [19:0] ta_exp;                          // the tag a lookahead compares
  logic        f_act;
  logic [31:5] f_line;
  logic        f_e;                             // ISB: EA[19] of the fill's set (f_set's top bit)
  logic [2:0]  f_cnt, f_crit;
  logic [7:0]  avail;                           // fill words written
  logic        tw_last;
  logic [IW-1:0] tw_lset;
  logic        wk_act, wk_req, icfi_q;
  logic        ib2_q;                           // ISB: icbi's first set written, the second next
  logic [7:0]  wk_cnt;

  typedef enum logic [1:0] { MP_IDLE, MP_RQ, MP_FILL, MP_SRD } mp_t;
  mp_t         mp;
  wire         mp_idle = (mp == MP_IDLE);

  // ================================================================ compare
  // a check's or a fill's state update is registered (stp_*) and written in
  // the next cycle. No read of that set can fall in that cycle: the request
  // stays pending (no check) or is answered, and the lookahead reads the
  // next set (asserted below).
  logic        stp_v;
  logic [IW-1:0] stp_set;
  logic [1:0]  stp_way;
  logic [4:0]  stp_st;
  logic        fw_pend, fw2;                    // the fill's tag write: partner tag taken, then written
  logic [19:0] fw_otag;
  wire  [4:0]  stp_new = {stp_way, plru_touch(stp_st[2:0], stp_way)};
  wire         st_fwd = st_wv && st_wq == ta_idx;     // the set was written on the edge that read it
  wire  [4:0]  st     = st_fwd ? st_fd : st_q;
  logic [3:0]  hv, inv;
  wire  [19:0] cmp_tag = ta_look ? ta_exp : pa[31:12];
  always_comb
    for (int w = 0; w < 4; w++) begin
      hv[w]  = tg[w] == cmp_tag;
      inv[w] = tg[w] == RSV_TAG;
    end
  wire         any  = |hv;
  wire  [1:0]  hw   = enc4(hv);
  wire  [2:0]  ff   = first_free(inv);
  wire  [1:0]  vic  = ff[2] ? ff[1:0] : plru_victim(st[2:0]);
  // the tags out are stale if their set was written on or after the read edge
  // (K1) t_haz is a register (below, t_haz_n): every input of this expression is a register, so its next
  // value is the same expression of their next values, made per candidate of ta_rd with ta_rd's select last. As a LUT
  // pair of registers it drove 36 loads into the data RAMs' read index (k1e_s1 at 100 MHz: ta_idx -> comb~ -> t_haz ->
  // ia_p0 -> rd_w3 -> the M10K, 90 endpoints, -0.838 ns). t_haz_c is the old expression, for the check alone.
  logic        t_haz;
  wire         t_haz_c = (tw_en_q != 2'd0 && tw_set_q == ta_idx) || (tw_last && tw_lset == ta_idx) ||
                       ((fw_pend || fw2) && f_set == ta_idx);

  function automatic logic [4:0] touch(input logic [4:0] s, input logic [1:0] w);
    touch = {w, plru_touch(s[2:0], w)};
  endfunction

  wire         beat    = (mp == MP_FILL) && m_rvalid;
  wire  [2:0]  bw      = f_crit + f_cnt;        // the word this beat carries

  // ================================================================ cycle
  // A request's first pending cycle always goes to the tag check (the MRU
  // way answers it, which is kl_way when pa is in kl). From the second
  // cycle "pa is in kl" and "pa's word is still being filled" are registers,
  // so the data select is one level from registers.
  logic        pend_new, pl_q, pfw_q;
  wire  [7:0]  avail_nx = avail | (fb_v ? 8'd1 << fb_w : 8'd0);    // avail after this edge
  wire         p_line   = !pend_new && pl_q;                     // pa's line is known
  // single read: HID0[ICE] = 0 or ILOCK (p_unc), or, from the first pending
  // cycle, I = 1 or the reserved page. Fetch translation makes i_wimg and
  // i_addr[31:12] late, so they are taken from registers here (wi_q, pa);
  // the first pending cycle is the tag check anyway, so this costs no cycle
`ifdef VERILATOR
  logic [31:2] pa_chk;                          // pa as loaded before, at a request's start only
  always_ff @(posedge clk) if (!rst && !phit && !fast && i_req && !pend) pa_chk <= i_addr[31:2];
  always_ff @(posedge clk) if (!rst && pend && pa != pa_chk) $fatal(1, "icache pa against its start-only load");
`endif
  wire         p_ui     = p_unc || (pend_new && (wi_q || pa[31:12] == RSV_TAG));
  // (while a request is pending the tags out are always pa's set, valid and not a lookahead: ta_rd reads pa's
  // set in every pending cycle and the request's own set in the cycle it starts, asserted below; so chk does not
  // compare ta_idx with pa, which was on the data RAMs' address and the state write: timing, tclose3)
  wire         chk      = pend && !p_ui && !p_line && !t_haz && !wk_act;
  // p_ui without pa's reserved-page compare, for the data read address only (timing, study R104: pa ->
  // the 16 data RAMs' address was the system's worst I-cache path). The two differ only in a request's
  // first pending cycle for the reserved page, which is a single read: it never uses the data RAMs, and
  // p_unc holds it from the next cycle, so a read of pa + 1 there is never answered.
  wire         p_ui_a   = p_unc || (pend_new && wi_q);
  wire         chk_a    = pend && !p_ui_a && !p_line && !t_haz && !wk_act;
  wire         look     = !pend && ta_v && ta_look && kl_v && ta_idx == six(kl_e, kl[11:5] + 7'd1) && ta_exp == kl[31:12] &&
                          !t_haz && !wk_act;
  wire         fast     = i_req && i_seq && fs_q && !pend;
  wire         pair     = FETCH2 && fast && i_w2;               // two words answered
  assign i_two = FETCH2 && f2_q;
  wire         fill_ok  = !f_act && mp_idle && !wk_act && !wk_req;

  // the pre-read: taken at B's edge, used by T's request in the next cycle.
  // Only the fast path can answer in a pre_q cycle (fs_q is cleared at the
  // pre-read), so i_data's source is chosen by pre_q, a register.
  logic        pre_q;
  logic [1:0]  pw_q;
  logic [19:0] ppa_q;
  wire         pre_take = PRE && i_pv && fast && !wk_act && !f_act && hid_ice;
  // (pre_q: the last edge read the tags at T's set, so they are valid and not a lookahead; asserted below)
  wire         pfast    = PRE && i_req && i_pre && pre_q && !pend && !t_haz && !wk_act && !f_act;
  // each way's tag against the page, the stored way choosing last: the way
  // mux was in front of the compare, from the tag M10K into pend and nx (a
  // D-36 cached full build)
  logic [3:0]  pv;
  always_comb
    for (int w = 0; w < 4; w++) pv[w] = tg[w] == ppa_q;
  wire         phit     = pfast && pv[pw_q] && ppa_q != RSV_TAG;
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && phit != (pfast && tg[pw_q] == ppa_q && ppa_q != RSV_TAG)) $fatal(1, "phit per way");
`endif

  // The read address and the data select depend on registers only; the
  // compare decides i_valid and the bookkeeping.
  logic        serve;                           // answer pa this cycle
  // da_pq: da == dix(pa_e, pa[11:2]), while pending, as a register. While pending the data RAMs read pa, or pa + 1
  // when sel_p (below); a request's first pending cycle follows rd_a = pa, or T + 1 after a pre-read that missed
  // (pfast). So the compare's value is known an edge ahead from the selects (asserted below; timing, tclose3:
  // da into serve_r, the kl touch and the data RAMs' address)
  logic        da_pq;
  logic        serve_r;                         // ... decided from registers (no compare)
  logic [1:0]  src;                             // 0 kl_way, 1 mru, 2 m_rdata, 3 fb_d
  logic        start_fill, to_unc, chk_hit;
  logic        sf_raw;                          // (xmd2) start_fill as it was, for kl_way alone
  // (src with p_ui_a too: where it differs from p_ui nothing is answered, so i_data, which is read
  // only beside i_valid, may take the MRU way's word there; R104)
  always_comb begin
    src = 2'd0;
    if (pend && !wk_act) begin
      if (p_ui_a) src = 2'd2;
      else if (p_line) begin
        if (pfw_q) src = m_rvalid ? 2'd2 : 2'd3;   // the word is still on its way
      end else src = 2'd1;
    end
  end
  // serve_r with p_ui_a: where p_ui and p_ui_a differ (a first pending cycle) p_line is clear and no
  // single read is out, so serve_r is 0 either way (asserted below)
  always_comb begin
    serve_r = 1'b0;
    if (pend && !wk_act) begin
      if (p_ui_a) serve_r = (mp == MP_SRD) && m_rvalid;
      else if (p_line) begin
        if (pfw_q) serve_r = m_rvalid ? (beat && bw == pa[4:2]) : (fb_v && fb_w == pa[4:2]);
        else serve_r = da_pq && da_av;
      end
    end
  end
`ifdef R104_CHECK
  always_ff @(posedge clk)
    if (!rst && pend && !wk_act && p_ui != p_ui_a && (p_line || (mp == MP_SRD && m_rvalid)))
      $fatal(1, "icache p_ui against p_ui_a");
`endif
  always_comb begin
    serve = serve_r; start_fill = 1'b0; to_unc = 1'b0; chk_hit = 1'b0; sf_raw = 1'b0;
    if (chk) begin
      if (any) begin
        chk_hit = 1'b1;
        if (WAYPRED && hv[st[4:3]] && da_pq && da_av) serve = 1'b1;
      end else if (hid_ilock) to_unc = !(XMD && i_xm);
      else if (fill_ok) begin sf_raw = 1'b1; start_fill = !(XMD && i_xm); end
      // (xmd2) an untranslated request (physical page 0, its answer thrown away by the core) is answered at
      // its check with whatever the MRU way holds, and a miss starts no fill and no single read
      if (XMD && i_xm) serve = 1'b1;
    end
  end

  // (i13) i_data's way: the MRU way's (st[4:3]) where src = 1, else the pre-read's (pw_q) or kl_way's.
  // The MRU way as one LUT of its own copy of st_fwd's compare (three parts, on st_wv / st_wq's copies) with st_fd
  // and st_q (ws_s); src = 1 as one LUT from registers (ws_c); so the way into the 32 way muxes is three levels from
  // registers. As st[4:3], st_fwd's compare went through st, the way select and a 32-load net (f2_s2 at 100 MHz:
  // st_wv -> st_fwd -> st -> i_data, 7 levels, -0.899 ns). src = 1 is pending, so never with pre_q (pre_take is
  // fast, which is !pend, and leaves pend clear): the pre-read's way goes in ws_t, checked below.
  // (the compare's parts once for each bit of the way, so the AND of them is not shared and each bit is one LUT)
  (* keep = 1 *) wire [1:0] ws_e0 = {2{st_wv_i && st_wq_i[1:0] == ta_idx[1:0]}};
  (* keep = 1 *) wire [1:0] ws_e1 = {2{st_wq_i[4:2] == ta_idx[4:2]}};
  (* keep = 1 *) wire [1:0] ws_e2 = {2{st_wq_i[IW-1:5] == ta_idx[IW-1:5]}};
  wire           [1:0] ws_m  = ws_e0 & ws_e1 & ws_e2;
  (* keep = 1 *) wire [1:0] ws_s = {ws_m[1] ? st_fd[4] : st_q[4], ws_m[0] ? st_fd[3] : st_q[3]};
  (* keep = 1 *) wire       ws_c = pend && !wk_act && !p_ui_a && !p_line;              // src == 1
  (* keep = 1 *) wire [1:0] ws_t = (PRE && pre_q) ? pw_q : kl_way;
  (* keep = 1 *) wire [1:0] ws   = ws_c ? ws_s : ws_t;
  // (uap) i_dpd: i_data's copy, kept apart from it in synthesis
  (* dont_merge *) logic [31:0] i_dpq;
  assign i_dpd = i_dpq;
  (* dont_merge *) logic [31:0] i_dpq2;                 // (usp)
  assign i_dpd2 = i_dpq2;
  wire       [31:0] id_n = (!(PRE && pre_q) && src == 2'd2) ? m_rdata : (!(PRE && pre_q) && src == 2'd3) ? fb_d : dq[ws];
`ifdef VERILATOR
  logic [31:0] id_c;                            // i_data's next value as the case was
  always_comb begin
    if (PRE && pre_q) id_c = dq[pw_q];
    else
      case (src)
        2'd1:    id_c = dq[st[4:3]];
        2'd2:    id_c = m_rdata;
        2'd3:    id_c = fb_d;
        default: id_c = dq[kl_way];
      endcase
  end
  always_ff @(posedge clk) if (!rst) begin
    if (ws != ((PRE && pre_q) ? pw_q : (src == 2'd1) ? st[4:3] : kl_way)) $fatal(1, "ppc_icache: i_data's way by parts");
    if (ws_c != (src == 2'd1)) $fatal(1, "ppc_icache: ws_c against src");
    if (PRE && pre_q && pend) $fatal(1, "ppc_icache: pre_q while pending");
    if (id_n != id_c) $fatal(1, "ppc_icache: i_data's next value against the case");
    if (i_dpd != i_data) $fatal(1, "uap: i_data's copy");
    if (i_dpd2 != i_data) $fatal(1, "usp: i_data's second copy");
    if (start_fill && f_act) $fatal(1, "ppc_icache: a fill started while one runs");
  end
`endif

  // availability of word w of line ln for a read made at the coming edge
  function automatic logic av(input logic [31:5] ln, input logic [2:0] w, input logic fa,
                              input logic [31:5] fl, input logic [7:0] avl);
    av = !(fa && ln == fl && !avl[w]);
  endfunction
  // (ISB: the same with the sets' EA[19] compared too; e and fe are 0 with ISB = 0)
  function automatic logic ave(input logic [31:5] ln, input logic e, input logic [2:0] w, input logic fa,
                               input logic [31:5] fl, input logic fe, input logic [7:0] avl);
    ave = !(fa && ln == fl && e == fe && !avl[w]);
  endfunction

  // ================================================================ read addresses
  wire [31:2] nx1 = nx + 30'd1;
  wire [31:2] nxn = nx + (pair ? 30'd2 : 30'd1);   // the fast path's next word
  wire        xing = nx[4:2] == 3'd7 || (pair && nx[4:2] == 3'd6);   // the answer ends the line
  wire [31:2] nx2 = nx + 30'd2;
  wire [8:0]  nx1_e = {nx1[11:5], nx1[4:3] + {1'b0, nx1[2]}};   // even-bank indices of nx + 1, nx + 2
  wire [8:0]  nx2_e = {nx2[11:5], nx2[4:3] + {1'b0, nx2[2]}};
  wire [31:2] pa1 = pa + 30'd1;
  // (pend first: pre_take, pfast and fast all need !pend, and a request never comes while one is pending.
  // In pfast i_addr is T, which the last edge read (da = dix(i_eix, i_addr[11:2]), asserted), so T + 1 is taken
  // from da, a register, not from the core's i_addr through an adder: timing, tclose3)
  wire          sel_p = serve_r || (chk_a && WAYPRED);
  // (rd_x: the read address of a request, i_req and !pend taken as given, so the core's i_req is the last select
  // and not inside fast's net (fo 69), which came after the core's fetch issue in tz3_b8_s3's C2 path; tclose3)
  (* keep = 1 *) wire sq_a  = i_seq && fs_q;                                         // fast, given i_req && !pend
  (* keep = 1 *) wire prt_a = PRE && i_pv && sq_a && !wk_act && !f_act && hid_ice;  // pre_take, given the same
  (* keep = 1 *) wire pfs_a = PRE && i_pre && pre_q && !t_haz && !wk_act && !f_act; // pfast, given the same
  logic [DW-1:0] rd_x;
  logic          da_av_x;
  wire [DW-1:0] da1   = dix(da[DW-1], da[9:0] + 10'd1);
  always_comb begin
    if (prt_a)               rd_x = dix(i_pidx[12], i_pidx[11:2]);
    else if (pfs_a)          rd_x = da1;                               // a miss is then served a cycle later
    else if (sq_a)           rd_x = dix(nx_e, nxn[11:2]);
    else                     rd_x = dix(i_eix, i_addr[11:2]);
  end
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && i_req && !pend && (prt_a != pre_take || pfs_a != pfast || sq_a != fast)) $fatal(1, "ppc_icache: rd_x's selects");
`endif
  always_comb begin
    if (pend)                rd_a = sel_p ? dix(pa_e, pa1[11:2]) : dix(pa_e, pa[11:2]);
    else if (!i_req)         rd_a = dix(nx_e, nx[11:2]);
    else                     rd_a = rd_x;
  end
  // (i13) rd_a with its late terms last, on a copy a way. As rd_a, the bus's m_rvalid was three levels
  // in front of the data RAMs' address (serve_r, sel_p, rd_a), the tags' hazard (t_haz) four (pfs_a, rd_x, rd_a),
  // and rd_a's last LUT drove 29 loads (f2_s6 at 100 MHz: f_set -> t_haz -> pfs_a -> rd_x -> rd_a, 2.07 ns into the
  // address, -1.153 ns; f2_s5: m_rvalid -> serve_r -> rd_a, -0.637 ns). Here:
  //   ia_p0 / ia_p1: the pending read (pa or pa + 1) for m_rvalid = 0 and 1, sel_p's parts from registers
  //     (ia_s0 / ia_s1 serve_r's, ia_k the check's) with t_haz in the last LUT;
  //   ia_j: the read when not pending, i_req and t_haz in its LUT, ia_r / ia_g the rest (pre_take's i_pv in ia_r);
  //   rd_w*: pend and m_rvalid choose, one LUT, a copy for each way (8 loads, not 29) and one for da.
  // ia_r takes pfs_a after prt_a out of rd_x's order: the two are never both set (pre_q clears fs_q, which
  // prt_a needs; checked below).
`ifdef VERILATOR
  wire ia_s1 = pend && !wk_act && (p_ui_a ? mp == MP_SRD :   // (ism) today's, for the checks
                                                  p_line && (pfw_q ? (mp == MP_FILL && bw == pa[4:2]) : (da_pq && da_av)));
  wire ia_s0 = pend && !wk_act && !p_ui_a && p_line && (pfw_q ? (fb_v && fb_w == pa[4:2]) : (da_pq && da_av));
`endif
  (* keep = 1 *) wire ia_k  = WAYPRED && pend && !p_ui_a && !p_line && !wk_act;   // chk_a && WAYPRED but for !t_haz
  (* keep = 1 *) wire ia_pf = PRE && i_pre && pre_q && !wk_act && !f_act;          // pfs_a but for !t_haz
  (* keep = 1 *) wire ia_pr = PRE && !wk_act && !f_act && hid_ice;                 // prt_a but for i_pv and sq_a
  wire [DW-1:0] ia_pa = dix(pa_e, pa[11:2]),   ia_pa1 = dix(pa_e, pa1[11:2]);
  // (K2) the fast path's next index from a register: nxi_q = dix(nx_e, (nx + 1)[11:2]), loaded beside nx
  // at each of its loads (FETCH2 = 0: pair is 0, so nxn is nx + 1). As nx + 1 the 30-bit adder's chain was in front of
  // ia_r (k1e_s1: nx -> Add2 -> ia_r -> ia_g -> ia_j -> rd_w3 -> the M10K, -0.636 ns). Checked below.
  logic [DW-1:0] nxi_q;
  wire [DW-1:0] ia_nx = dix(nx_e, nx[11:2]),   ia_nxn = FETCH2 ? dix(nx_e, nxn[11:2]) : nxi_q;
  wire [DW-1:0] ia_pi = dix(i_pidx[12], i_pidx[11:2]), ia_ia = dix(i_eix, i_addr[11:2]);
  // (ia_p0 / ia_p1 = (t_haz ? ia_s* : ia_s* || ia_k) ? pa + 1 : pa, written with the check's choice ahead in ia_c0 /
  // ia_c1, one for each, so that no "t_haz ? pa : ..." is shared between them and t_haz goes straight into each)
  // (ism) the pending select in one net: ia_c0 and ia_c1 were equal, so ia_p0 / ia_p1 differed only in ia_s0 / ia_s1,
  // and the bus's m_rvalid chose between them in rd_w's LUT after ia_p (g00_s5: pfw_q -> serve_r -> comb -> ia_s1 -> ia_p1
  // -> rd_w0 -> the M10K, L5; 238 rows from pfw_q / pend_new on g00's four fits). Now m_rvalid chooses inside the select
  // (ia_sm = m_rvalid ? ia_s1 : ia_s0, pend and wk_act in its last LUT), t_haz and the check's choice are ia_x, and rd_w*
  // = pend ? (ia_sm ? pa + 1 : ia_x) : ia_j: the select one LUT from the address, not two. Today's mux is the check below.
  (* keep = 1 *) wire ia_s1p = p_ui_a ? mp == MP_SRD : p_line && (pfw_q ? (mp == MP_FILL && bw == pa[4:2]) : (da_pq && da_av));
  (* keep = 1 *) wire ia_s0p = !p_ui_a && p_line && (pfw_q ? (fb_v && fb_w == pa[4:2]) : (da_pq && da_av));
  (* keep = 1 *) wire ia_sm  = pend && !wk_act && (m_rvalid ? ia_s1p : ia_s0p);
  wire [DW-1:0] ia_c0 = ia_k ? ia_pa1 : ia_pa;
  (* keep = 1 *) wire [DW-1:0] ia_x = t_haz ? ia_pa : ia_c0;
`ifdef VERILATOR
  wire [DW-1:0] ia_p0 = ia_s0 ? ia_pa1 : t_haz ? ia_pa : ia_c0;                // today's, for the check only
  wire [DW-1:0] ia_p1 = ia_s1 ? ia_pa1 : t_haz ? ia_pa : ia_c0;
  wire [DW-1:0] ia_pt = pend ? (m_rvalid ? ia_p1 : ia_p0) : ia_j;
`endif
  // (icv) ia_r is read (ia_j) only with i_req, where i_pv is i_pvk: with PVK the core's i_req (f_issue) is no
  // longer inside ia_r, so it enters the index only at ia_j's LUT (rak_s1: i_valid -> f_issue~1 -> comb~56 (i_pv &&
  // ia_pr, 18 loads) -> ia_r -> ia_g -> ia_j -> rd_w3 -> the M10K, -0.833 ns at 100 MHz; 36 endpoints on s1, s2)
  wire          ia_pvs = PVK ? i_pvk : i_pv;
  (* keep = 1 *) wire [DW-1:0] ia_r  = sq_a ? ((ia_pvs && ia_pr) ? ia_pi : ia_nxn) : ia_ia;
`ifdef VERILATOR
  // (ptx) i_pvk is b_ok but for i_req, pt_q and redir_q: equal to i_pv given i_req where ia_r reads it (sq_a)
  always_ff @(posedge clk) if (PVK && !rst && i_req && sq_a && i_pv != i_pvk) $fatal(1, "r20 ptx: i_pv against i_pvk under sq_a");
`endif
  // (igm) ia_g folded into ia_j: t_haz ? ia_r : (ia_pf ? da1 : ia_r) is (ia_pf && !t_haz) ? da1 : ia_r, so ia_j is one
  // LUT of i_req, nx, t_haz, ia_pf, da1 and ia_r (six inputs, t_haz and i_req still in the last LUT) and ia_r is two levels
  // from the M10K address, not three (r19s4_s3's 38 IC endpoints all ran ia_r -> ia_g -> ia_j -> rd_w*). Checked below
  // and by rd_a's copies.
  (* keep = 1 *) wire [DW-1:0] ia_j  = !i_req ? ia_nx : (ia_pf && !t_haz) ? da1 : ia_r;
`ifdef VERILATOR
  wire [DW-1:0] ia_g  = ia_pf ? da1 : ia_r;                                     // the old ia_g, for the check only
  always_ff @(posedge clk) if (!rst && ia_j != (!i_req ? ia_nx : t_haz ? ia_r : ia_g)) $fatal(1, "r20 igm: ia_j against ia_g's form");
`endif
  assign rd_w0 = pend ? (ia_sm ? ia_pa1 : ia_x) : ia_j;   // (ism)
  assign rd_w1 = pend ? (ia_sm ? ia_pa1 : ia_x) : ia_j;   // (ism)
  assign rd_w2 = pend ? (ia_sm ? ia_pa1 : ia_x) : ia_j;   // (ism)
  assign rd_w3 = pend ? (ia_sm ? ia_pa1 : ia_x) : ia_j;   // (ism)
  assign rd_ad = pend ? (ia_sm ? ia_pa1 : ia_x) : ia_j;   // (ism)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst) begin
    if ({rd_w0, rd_w1, rd_w2, rd_w3, rd_ad} != {5{rd_a}}) $fatal(1, "ppc_icache: rd_a's copies against rd_a");
    if (sel_p != (pend && ((m_rvalid ? ia_s1 : ia_s0) || (ia_k && !t_haz)))) $fatal(1, "ppc_icache: sel_p by parts");
    if (PRE && pre_q && fs_q) $fatal(1, "ppc_icache: pre_q with fs_q");
    if (ia_sm != (pend && (m_rvalid ? ia_s1 : ia_s0))) $fatal(1, "ism: rd_w against today's pending mux");
  end
  always_ff @(posedge clk) begin                     // (ism) every cycle, in reset too
    if ({rd_w0, rd_w1, rd_w2, rd_w3, rd_ad} != {5{ia_pt}}) $fatal(1, "ism: rd_w against today's pending mux");
  end
`endif
  // da_av's next value for each candidate read address, chosen as rd_a is: through rd_a the
  // select (pfast from ta_idx's hazard compares) was in front of the fill-line compare and the
  // word's availability (the 110 MHz build's ta_idx into da_av, eight levels)
  // (the candidates; av() takes every input as an argument: Quartus 17 does not read a module's
  // signals inside a function)
  wire [9:0] pidx_a = i_pidx[11:2];
  wire [9:0] nxn_a = nxn[11:2], ia_a = i_addr[11:2], pa1_a = pa1[11:2], pa_a = pa[11:2], nx_a = nx[11:2];
  // (ISB: the set's EA[19] beside each; fe_c is f_e, or 0)
  wire       fe_c = ISB && f_e;
  wire       pe_c = ISB && i_pidx[12], ie_c = ISB && i_eix, nxe_c = ISB && nx_e, pae_c = ISB && pa_e;
  (* keep = 1 *) wire av_pidx = ave({f_line[31:12], pidx_a[9:3]}, pe_c,  pidx_a[2:0], f_act, f_line, fe_c, avail);
  wire [9:0] da1_a = da1[9:0];
  wire       de_c  = ISB && da1[DW-1];
  (* keep = 1 *) wire av_ip1  = ave({f_line[31:12], da1_a[9:3]},  de_c,  da1_a[2:0],  f_act, f_line, fe_c, avail);
  (* keep = 1 *) wire av_nxn  = ave({f_line[31:12], nxn_a[9:3]},  nxe_c, nxn_a[2:0],  f_act, f_line, fe_c, avail);
  (* keep = 1 *) wire av_ia   = ave({f_line[31:12], ia_a[9:3]},   ie_c,  ia_a[2:0],   f_act, f_line, fe_c, avail);
  (* keep = 1 *) wire av_pa1  = ave({f_line[31:12], pa1_a[9:3]},  pae_c, pa1_a[2:0],  f_act, f_line, fe_c, avail);
  (* keep = 1 *) wire av_pa   = ave({f_line[31:12], pa_a[9:3]},   pae_c, pa_a[2:0],   f_act, f_line, fe_c, avail);
  (* keep = 1 *) wire av_nx   = ave({f_line[31:12], nx_a[9:3]},   nxe_c, nx_a[2:0],   f_act, f_line, fe_c, avail);
  logic da_av_n;
  always_comb begin
    if (prt_a)               da_av_x = av_pidx;
    else if (pfs_a)          da_av_x = av_ip1;
    else if (sq_a)           da_av_x = av_nxn;
    else                     da_av_x = av_ia;
  end
  always_comb begin
    if (pend)                da_av_n = sel_p ? av_pa1 : av_pa;
    else if (!i_req)         da_av_n = av_nx;
    else                     da_av_n = da_av_x;
  end
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && da_av_n != ave({f_line[31:12], rd_a[9:3]}, ISB && rd_a[DW-1], rd_a[2:0], f_act, f_line, fe_c, avail))
      $fatal(1, "icache da_av by candidate");
`endif

  logic ta_k_look, ta_k_v;
  always_comb begin
    ta_k_look = 1'b0; ta_k_v = 1'b1;
    // (pend first, as rd_a; in pfast T's set is the one out, ta_idx, asserted)
    if (pend)                     ta_rd = six(pa_e, pa[11:5]);
    else if (pre_take)            ta_rd = six(i_pidx[12], i_pidx[11:5]);
    else if (pfast)               ta_rd = ta_idx;                   // (no lookahead this cycle)
    else if (i_req && !fast)      ta_rd = six(i_eix, i_addr[11:5]);
    else begin
      ta_rd = six(kl_e, kl[11:5] + 7'd1); ta_k_look = 1'b1; ta_k_v = kl_v && kl[11:5] != 7'd127;
    end
  end

  // (K1) t_haz's next value. The write registers' next values as the sequential block loads them: tw_last
  // <- tw_en_q != 0 (0 in reset), tw_lset <- tw_set_q, fw2 <- fw_pend, fw_pend <- start_fill, f_set <- pa's set while no
  // fill runs, tw_en / tw_set <- fw2's tag write, then the sweep's or icbi's. start_fill comes only from a pending check
  // with no fill running (chk, fill_ok), where ta_rd is pa's set and f_set's next value too, so its term is start_fill
  // itself, at the last LUT; the rest is made for each candidate of ta_rd and chosen by ta_rd's own select.
  logic [1:0]    twe_n;
  logic [IW-1:0] tws_n;
  always_comb begin
    twe_n = 2'd0; tws_n = tw_set_q;
    if (fw2) begin twe_n = f_way[1] ? 2'b10 : 2'b01; tws_n = f_set; end
    if (!rst) begin
      if (wk_act)                                                   begin twe_n = 2'b11; tws_n = IW'(wk_cnt); end
      else if (wk_req && !f_act && mp_idle)                         ;
      else if (ISB && ib2_q)                                        begin twe_n = 2'b11; tws_n = six(1'b1, icbi_set); end
      else if (icbi_req && !pend && !fw_pend && !fw2 && !icbi_ack)  begin twe_n = 2'b11; tws_n = six(1'b0, icbi_set); end
    end
  end
  wire           hz_w1 = twe_n != 2'd0;                             // tw_en / tw_set after the edge
  wire           hz_w2 = !rst && tw_en_q != 2'd0;                   // tw_last / tw_lset after the edge
  wire           hz_w3 = !rst && fw_pend;                           // fw2 after the edge (f_set's next value)
  wire [IW-1:0]  fs_n  = (!rst && !f_act) ? six(pa_e, pa[11:5]) : f_set;
  function automatic logic hz3(input logic [IW-1:0] c, input logic a1, input logic [IW-1:0] s1, input logic a2,
                               input logic [IW-1:0] s2, input logic a3, input logic [IW-1:0] s3);
    hz3 = (a1 && s1 == c) || (a2 && s2 == c) || (a3 && s3 == c);
  endfunction
  (* keep = 1 *) wire hz_p = hz3(six(pa_e, pa[11:5]),              hz_w1, tws_n, hz_w2, tw_set_q, hz_w3, fs_n);
  (* keep = 1 *) wire hz_i = hz3(six(i_pidx[12], i_pidx[11:5]),     hz_w1, tws_n, hz_w2, tw_set_q, hz_w3, fs_n);
  (* keep = 1 *) wire hz_t = hz3(ta_idx,                            hz_w1, tws_n, hz_w2, tw_set_q, hz_w3, fs_n);
  (* keep = 1 *) wire hz_a = hz3(six(i_eix, i_addr[11:5]),          hz_w1, tws_n, hz_w2, tw_set_q, hz_w3, fs_n);
  (* keep = 1 *) wire hz_k = hz3(six(kl_e, kl[11:5] + 7'd1),        hz_w1, tws_n, hz_w2, tw_set_q, hz_w3, fs_n);
  wire t_haz_n = (start_fill && !rst) ||
                 (pend ? hz_p : pre_take ? hz_i : pfast ? hz_t : (i_req && !fast) ? hz_a : hz_k);
  always_ff @(posedge clk) t_haz <= t_haz_n;
`ifdef VERILATOR
  always_ff @(posedge clk) begin
    if (t_haz != t_haz_c) $fatal(1, "K1: t_haz's register against its expression");
    if (start_fill && (!pend || f_act || ta_rd != six(pa_e, pa[11:5]))) $fatal(1, "K1: start_fill's case");
  end
  logic nx_ld = 1'b0;                                               // nx has been loaded
  always_ff @(posedge clk) begin
    if (!rst && (phit || fast || (pend && !(i_req && !pend)))) nx_ld <= 1'b1;
    if (!FETCH2 && nx_ld && nxi_q != dix(nx_e, nxn[11:2])) $fatal(1, "K2: nxi_q against nx + 1");
  end
`endif

  // ================================================================ state write
  wire kt_use = kt_v && (fast || (serve_r && p_line && !p_ui));
  always_comb begin
    st_we = 1'b0; st_wa = stp_set; st_wd = stp_new;
    if (wk_act)      begin st_we = 1'b1; st_wa = IW'(wk_cnt); st_wd = 5'd0; end
    else if (stp_v)  st_we = 1'b1;
    else if (kt_use) begin st_we = 1'b1; st_wa = kt_set; st_wd = kt_st; end
  end

  // ================================================================ sequential
  always_ff @(posedge clk) begin
    i_valid  <= 1'b0;
    t_alloc  <= 1'b0;
    icfi_ack <= 1'b0;
    icbi_ack <= 1'b0;
    fb_v     <= 1'b0;
    tw_last  <= tw_en_q != 2'd0;
    tw_lset  <= tw_set_q;
    tw_en_q  <= 2'd0;
    icfi_q   <= hid_icfi;
    wi_q     <= i_wimg[2];
    // pa loads whenever no request is pending, not only as one starts: it is
    // read only while pending (and in the bookkeeping registered beside it,
    // which the first pending cycle ignores), so the same value is there. As
    // the load of one branch it waited on phit and fast, and the fetch
    // translation into pa led two round-1 cached full builds (p_tgt -> pa)
    if (!pend) begin pa <= i_addr[31:2]; pa_e <= ISB && i_eix; end
    da       <= rd_ad;                          // (i13) rd_a's copy for da
    da_av    <= da_av_n;
    da_pq    <= pend ? !sel_p : !pfast;
    ta_idx   <= ta_rd;
    ta_look  <= ta_k_look;
    ta_v     <= ta_k_v;
    ta_exp   <= kl[31:12];

    i_data  <= id_n;                            // (i13) the case above with the way from ws
    i_dpq   <= id_n;                            // (uap) the copy, for the predecode's cells
    i_dpq2  <= id_n;                            // (usp) the second copy, for uac's and usp's cells
    i_way   <= (PRE && pre_q) ? pw_q : (src == 2'd1) ? st[4:3] : kl_way;
    i_data2 <= dq2[kl_way];
    i_arr   <= !(pend && p_ui);
    i_pa    <= (PRE && pre_q) ? ppa_q : pend ? pa[31:12] : nx[31:12];
    stp_v   <= (chk_hit || start_fill || phit) && !rst && !wk_act;
    stp_set <= ta_idx; stp_st <= st; stp_way <= pfast ? pw_q : start_fill ? vic : hw;
    pre_q   <= pre_take && !rst;
    pw_q    <= i_pway;
    ppa_q   <= i_ppa;
    fw_pend <= start_fill && !rst;
    fw2     <= fw_pend && !rst;
    fw_otag <= tg[f_way ^ 2'd1];                // pa's set is still on the tag output
    if (fw2) begin
      tw_en_q  <= f_way[1] ? 2'b10 : 2'b01;
      tw_set_q <= f_set;
      tw_d_q   <= {2{f_way[0] ? {fw_otag, f_line[31:12]} : {f_line[31:12], fw_otag}}};
    end
    // the next cycle's view of pa against kl and the fill
    pend_new <= i_req && !fast && !pend && !phit;
    pl_q     <= chk_hit || start_fill || (kl_v && kl == pa[31:5] && kl_e == pa_e);
    pfw_q    <= start_fill || (f_act && f_line == pa[31:5] && f_e == pa_e && !avail_nx[pa[4:2]]);

    if (rst) begin
      pend <= 1'b0; fs_q <= 1'b0; f2_q <= 1'b0; kl_v <= 1'b0; nl_v <= 1'b0; kt_v <= 1'b0; f_act <= 1'b0; mp <= MP_IDLE; m_req <= 1'b0;
      ib2_q <= 1'b0; kl_e <= 1'b0; nx_e <= 1'b0;
      wk_act <= 1'b1; wk_cnt <= 8'd0; wk_req <= 1'b0; tw_last <= 1'b0; ta_v <= 1'b0;
    end else begin
      begin
        // ---- the pre-read target, compared against the page and way the BTB holds
        if (phit) begin
          i_valid <= 1'b1;
          nx      <= {ppa_q, i_addr[11:2]} + 30'd1; nx_e <= ISB && i_eix;
          nxi_q   <= dix(ISB && i_eix, i_addr[11:2] + 10'd2);           // (K2)
          kl      <= {ppa_q, i_addr[11:5]}; kl_e <= ISB && i_eix; kl_way <= pw_q; kl_v <= 1'b1; nl_v <= 1'b0; kt_v <= 1'b0;
          fs_q    <= i_addr[4:2] != 3'd7;
          f2_q    <= i_addr[4:2] < 3'd6;
        end else
        // ---- the fast path
        if (fast) begin
          i_valid <= 1'b1;
          nx      <= nxn;
          nxi_q   <= dix(nx_e, nx[11:2] + 10'd2);                       // (K2: FETCH2 = 0)
          if (kt_v) kt_v <= 1'b0;                      // this word is kl's first since the crossing
          if (xing) begin                               // crossing into kl + 1
            fs_q <= nl_v && !f_act && hid_ice;
            f2_q <= nl_v && !f_act && hid_ice;          // its words 0 and 1
            if (nl_v) begin
              kl <= kl + 27'd1; kl_way <= nl_way;
              kt_v <= 1'b1; kt_set <= six(kl_e, kl[11:5] + 7'd1); kt_st <= touch(nl_st, nl_way);
            end else kl_v <= 1'b0;
            nl_v <= 1'b0;
          end else begin
            fs_q <= ave(kl, ISB && kl_e, nxn[4:2], f_act, f_line, fe_c, avail);
            f2_q <= nxn[4:2] != 3'd7 && av(kl, nxn[4:2], f_act, f_line, avail) &&
                    av(kl, nxn[4:2] + 3'd1, f_act, f_line, avail);
          end
        end else if (i_req && !pend) begin
          pend  <= 1'b1;
          p_unc <= !hid_ice;
          fs_q  <= 1'b0;
          f2_q  <= 1'b0;
        end else if (pend) begin
          fs_q <= 1'b0;
          f2_q <= 1'b0;
          nx   <= pa1; nx_e <= pa_e;                     // what follows pa, once it is answered
          nxi_q <= dix(pa_e, pa[11:2] + 10'd2);          // (K2)
          p_unc <= p_ui;
          if (serve) begin
            if (p_line && !p_ui && serve_r) kt_v <= 1'b0;
            i_valid <= 1'b1;
            pend    <= 1'b0;
            fs_q    <= !p_ui && pa[4:2] != 3'd7 && hid_ice && !(XMD && i_xm && chk) &&
                       ave(pa[31:5], pae_c, pa1[4:2], f_act, f_line, fe_c, avail);
            f2_q    <= !p_ui && pa[4:2] < 3'd6 && hid_ice &&
                       av(pa[31:5], pa1[4:2], f_act, f_line, avail) && av(pa[31:5], pa1[4:2] + 3'd1, f_act, f_line, avail);
          end
          if (chk) begin                                 // kl follows the line checked
            kl <= pa[31:5]; kl_e <= pa_e; kl_way <= sf_raw ? vic : hw;          // (xmd2: kl_v says whether it is used)
            kl_v <= chk_hit || start_fill; nl_v <= 1'b0; kt_v <= 1'b0;
          end
          if (to_unc) p_unc <= 1'b1;
        end else begin
          fs_q <= fs_q && kl_v && hid_ice;
          f2_q <= f2_q && kl_v && hid_ice;
        end

        if (pre_take) begin fs_q <= 1'b0; f2_q <= 1'b0; end   // T was read, not the next word

        // ---- the lookahead result (kept unless kl moves on this edge)
        if (look && !(fast && xing)) begin
          nl_v <= any; nl_way <= hw; nl_st <= st;        // the set's state, touched at the crossing
        end
      end

      // ---- sweep and icbi (the tag write port); they drop all that is known
      // about lines, so they come after the paths above
      if (hid_icfi && !icfi_q && hid_ice) wk_req <= 1'b1;
      if (wk_act) begin
        tw_en_q <= 2'b11; tw_set_q <= IW'(wk_cnt); tw_d_q <= {4{RSV_TAG}};
        wk_cnt  <= wk_cnt + 8'd1;
        if (wk_cnt == 8'(NS - 1)) wk_act <= 1'b0;
        kl_v <= 1'b0; nl_v <= 1'b0; fs_q <= 1'b0; f2_q <= 1'b0; kt_v <= 1'b0; pl_q <= 1'b0;
      end else if (wk_req && !f_act && mp_idle) begin
        wk_req <= 1'b0; wk_act <= 1'b1; wk_cnt <= 8'd0; icfi_ack <= 1'b1;
        kl_v <= 1'b0; nl_v <= 1'b0; fs_q <= 1'b0; f2_q <= 1'b0; kt_v <= 1'b0; pl_q <= 1'b0;
      end else if (ISB && ib2_q) begin                  // icbi's second set: EA[19] = 1
        tw_en_q <= 2'b11; tw_set_q <= six(1'b1, icbi_set); tw_d_q <= {4{RSV_TAG}};
        icbi_ack <= 1'b1; ib2_q <= 1'b0;
        kl_v <= 1'b0; nl_v <= 1'b0; fs_q <= 1'b0; f2_q <= 1'b0; kt_v <= 1'b0; pl_q <= 1'b0;
      end else if (icbi_req && !pend && !fw_pend && !fw2 && !icbi_ack) begin
        tw_en_q <= 2'b11; tw_set_q <= six(1'b0, icbi_set); tw_d_q <= {4{RSV_TAG}};
        if (ISB) ib2_q <= 1'b1; else icbi_ack <= 1'b1;
        kl_v <= 1'b0; nl_v <= 1'b0; fs_q <= 1'b0; f2_q <= 1'b0; kt_v <= 1'b0; pl_q <= 1'b0;
      end

      // ---- the fill
      // (its fields load while it is idle; only f_act waits on the compare)
      if (!f_act) begin
        f_line <= pa[31:5]; f_set <= six(pa_e, pa[11:5]); f_e <= ISB && pa_e; f_crit <= pa[4:2];
        t_alloc_set <= six(pa_e, pa[11:5]); t_alloc_tag <= pa[31:12];
        f_way <= vic; f_cnt <= 3'd0;
        avail  <= 8'd0;
        t_alloc_way <= vic;
      end
      // (i13) the running fill's registers on f_act alone: a fill starts only with none running (fill_ok),
      // so the old "else" put the tag compare (start_fill) into the enables of fb_d, fb_w, fb_v and f_cnt for
      // nothing (f2_s1 at 100 MHz: ta_exp -> cmp_tag -> Equal19 -> WideOr0 -> fb_w -> fb_d's enable, 36 loads,
      // -0.341 ns; g1_s2 the tag RAM -> fb_d, -0.713 ns). Checked above.
      if (start_fill) begin
        f_act <= 1'b1; t_alloc <= 1'b1;
      end
      if (f_act) begin
        if (beat) begin
          fb_v <= 1'b1; fb_w <= bw; fb_d <= m_rdata; f_cnt <= f_cnt + 3'd1;
        end
        if (fb_v) begin
          avail[fb_w] <= 1'b1;
          if (avail == (8'hFF ^ (8'd1 << fb_w))) f_act <= 1'b0;   // the last word lands this edge
        end
      end

      // ---- memory port
      case (mp)
        MP_IDLE: begin                                 // a fill or a single read, both of pa
          m_addr <= {pa, 2'd0}; m_be <= 4'hF; m_cmd <= start_fill ? MC_LINE_RD : MC_RD;
          if (start_fill || (pend && p_ui && !f_act && !wk_act)) begin mp <= MP_RQ; m_req <= 1'b1; end
        end
        MP_RQ: if (m_ack) begin
          m_req <= 1'b0;
          mp    <= (m_cmd == MC_LINE_RD) ? MP_FILL : MP_SRD;
        end
        MP_FILL: if (m_rvalid && f_cnt == 3'd7) mp <= MP_IDLE;
        MP_SRD:  if (m_rvalid) mp <= MP_IDLE;
        default: mp <= MP_IDLE;
      endcase
    end
  end

  assign i_idle = !pend && !f_act && mp_idle && !wk_act && !wk_req && tw_en_q == 2'd0;

`ifdef VERILATOR
  // the invariants the tclose3 forms rest on (chk, pfast, da_pq, rd_a / ta_rd in pfast)
  always_ff @(posedge clk) if (!rst) begin
    if (pend && (!ta_v || ta_look || ta_idx != six(pa_e, pa[11:5]))) $fatal(1, "ppc_icache: pending without pa's tags out");
    if (pre_q && (!ta_v || ta_look)) $fatal(1, "ppc_icache: pre-read without its tags out");
    if (pend && da_pq != (da == dix(pa_e, pa[11:2]))) $fatal(1, "ppc_icache: da_pq");
    if (pfast && (ta_idx != six(i_eix, i_addr[11:5]) || da1 != dix(i_eix, i_addr[11:2] + 10'd1))) $fatal(1, "ppc_icache: pfast's T + 1");
  end
`endif
`ifdef PPC_CACHE_SIM
  always_ff @(posedge clk) if (!rst) begin
    if (i_req && pend) $error("ppc_icache: request while one is outstanding");
    if (fast && i_addr[31:2] != nx) $error("ppc_icache: i_seq with a non-sequential address");
    if (stp_v && kt_use) $error("ppc_icache: two state writes");
    if (stp_v && stp_set == ta_idx && (chk || look)) $error("ppc_icache: state read during its write");
    if (pfast && (ta_idx != six(i_eix, i_addr[11:5]) || da != dix(i_eix, i_addr[11:2]))) $error("ppc_icache: i_pre for an address not pre-read");
    if (fast && ISB && i_eix != nx_e) $error("ppc_icache: i_seq with another EA[19]");
    if (i_pre && i_seq) $error("ppc_icache: i_pre with i_seq");
    if (i_req && i_w2 && !(fast && f2_q)) $error("ppc_icache: i_w2 where two words cannot be answered");
  end
`endif

endmodule
