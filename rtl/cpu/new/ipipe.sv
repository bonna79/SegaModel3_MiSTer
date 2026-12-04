// (v89c, on v89b: EX's mtcrf by field (exm_q) and a copy of the flush for the CR (flq_c) as registers; M2's value for the
// operands made once (om_v) with each port's M2 select in its last LUT; the hash takeover's SPR matches in WB and M2 as
// registers (wsp_q, msp_q). NOTES 199)
// (v89b, on v89: M2's value copy (m2_rx) taken out, its D path paid more than the copy gave; the swap reads the old row
// from a fourth MLAB copy at the swap's row (port s's address a plain buffer again); the swap's start and run in a second
// register for the shadow flops. NOTES 197)
// (v89, on v85: the TGPR shadow off the read. MLAB rows 0-3 hold the bank MSR[TGPR] names; a flush that changes the bit
// exchanges them with the four flip-flop words in its own cycle and the three after it (tgc_q, made with exc_q), before
// the first issue can read them; WB's value into the operands in two LUTs; M2's registers copied for the operand LUTs.
// NOTES 195)
// (v73, on v65: the I-cache at 32 KiB, 256 sets, as main's ISB = 1 (hole H1 of NOTES 168); icbi writes both sets. NOTES 171)
// (v65, on v64: the multiply and the divider on operand registers of their own, op_xm / op_ym. NOTES 146-147)
// (v64, on v62: M2's load word into y's choice a level shorter; the hit into the hold's copies as one designed form;
// keeps the relaxed fits show unneeded taken back. The shadow family has no zero-cycle form here (NOTES 137). NOTES 137-138)
// (v62, on v61: hold copies for the large banks, the BAT writes by registered entry, the BTB compare in groups, the
// I-side MRU read a cycle early, d.imm's kinds with the word, M2's compare in halves, the divider's flush copy, the
// fill word's delay zero a register; NOTES sections 128-132)
// (v61, on v60: the file read back to v59's, flat d.imm and four BTB copies again, the page-valid in the hit register,
// WB's four words with the state's choice joined last, the compare register's write as one LUT; NOTES section 125)
// (v60, on v59: the operand / forward and hold networks from registers, NOTES section 122)
// cpu-rebuild prototype: the integer pipeline of the 140 MHz design, built to the stage rule and working (it runs
// PowerPC code against a reference model in proto/ipipe/tb). Not the core: a subset of the integer ISA, no MMU
// beyond the micro-TLB compare of the load path, no FPU, no interrupts. What it is for: the central claim, that an
// integer pipeline with full forwarding, load-use 3, precise flushes and holds closes with margin when
//   - every hold is one registered bit (run_q) decided the cycle before it acts,
//   - forwarding selects come from registers (program-order distances made at predecode, stage positions tracked),
//   - the special registers are written speculatively in EX and restored from WB's committed copies on a flush,
//   - the load path is three stages (EA into the arrays; arrays out, tag compares; way select into the forward).
//
//   F0  pc -> the instruction RAM's address         F1  word out, slot selects      F2  predecode, distances -> queue
//   RR  queue head: GPR MLAB read, forward select, issue      EX  ALU loop, EA -> D arrays, branch resolve
//   M1  arrays out, micro-TLB and tag compares, per-way alignment     M2  way select, the load's forward
//   WB  GPR write, committed copies
//
// Result classes: fast (add / logical, and rotate-and-mask with ROTF = 1) forwards from EX into the next uop's
// operand registers; mid (rotate-and-mask with ROTF = 0) from M1's register; late (loads, shifts by a register)
// from M2. Branches are predicted not taken and resolved in EX through a registered redirect.
// (v47) group A's rest: rlwnm and cntlzw go with the rotate (fast with ROTF = 1, mid with ROTF = 0); extsb / extsh
// are fast (the logical level); sraw / srawi are late (the shift's two steps, the sign filled in); every one of them
// and slw / srw has its record form, and a late record form's CR0 is made in M1 from the shift's second step, where
// the value exists, so it is written when the fast ones' is.
// (v49) multiply and divide, with their record and OE forms. A multiply holds nothing: the DSPs take EX's operand
// registers, the partial products are registered into M1, summed there and the word chosen into M2's register: a late
// result (class 2, from M2), so a dependent enters EX three cycles after it, as in today's core (three cycles in EX,
// then forwarded from EX's result), and nothing behind it waits that does not read it. A divide starts on
// today's divider (ppc_muldiv.sv's divide, copied below as ipdiv) as it leaves EX and goes on without a hold; as it
// reaches M2 the hold falls, as for a load that missed, until the divider finishes, and the quotient goes into WB's
// register (class 3). A record or OE form serializes: nothing issues behind it until its CR0 / XER is made (M2 for a
// multiply, WB for a divide), which is when today's core lets the next instruction into EX.
// (v50) group C as today's core has it: lwbrx / lhbrx (class 2, as lwz: the byte reverse is in M1's byte selects, which
// already choose any byte, with byte loads' second byte zeroed in M2's gate instead of in M1), stwbrx / sthbrx (the
// lanes reordered as the data goes into WB's register); lwarx / stwcx. (the reservation a flag, speculative from EX and
// committed at WB; stwcx. reads it in EX, writes CR0 there as a compare does and goes on as a store only if it holds);
// dcbt / dcbtst, dcbst, dcbf, dcbi, dcbz on the miss path's machinery in WB (the fill, the cast-out buffers, the line
// thrown out on request); icbi (the I-cache set's four tags, from WB); the alignment exception (0x600) for lwarx /
// stwcx. and lmw / stmw not word-aligned and dcbz to a W or I page, with DSISR and DAR as today's core sets them.
// (v51) the multiply between the DSPs' own registers (operand copies loaded at issue, products into M1's registers), the
// product summed in M1 as v49's: no cycle added.
// (v52) three paths of v51's fit made shorter, same cycles and same values: the product's word joins M2's register on
// the side away from the SPR read; the divider's "still running" made a cycle early as a register (for the divide's
// wait and S_DIV's end); WB's own writers of wb_res chosen first, M2's value last.
// (v53) more of the fitted paths shortened, same cycles and values: the multiply's operand copies in the fabric (a LUT
// into each DSP); the register file's write address through a LUT (hold); M2's word gate a register per bit; the SPR
// bypass compares made a cycle early; icbi's state without the fill's start (S_ICX); EX's extend / cntlzw gates as
// registers; the divider's operands loaded without the flush; a divide's quotient's zero from the divider.
// (v54) the multiply's logic beside EX / M2 made smaller, same cycles and values: the DSPs fed from EX's own operand
// registers through a LUT each (v53's copies gone, the high halves' signs two registers); the product's word joins M2's
// register by the last LUT.
// (v55) the page walk's outcome (fault, cause, page, rights, WIMG) made in S_TB's cycle as registers for S_TC, and
// dcbz's alignment fault made with rl_* in S_RDB: the fault into WB's registers from registers, same cycles and values.
// (v56) MSR[PR]: the segment's key is Kp in user state, Ks in supervisor (fetch, data, the TLB misses' SRR1[KEY], the
// prefill for the retry), the kept I-side entry and the prefill bound to the state they were made in; the ISI's
// SRR1[3] / SRR1[4] and the ISI on a fetch from guarded memory (PEM table 6-10, 603e 4.5.4), as today's core.
// (v58) the closure round (section 117): the operand choice a LUT per group of EX's registers, the head's load from a
// hold copy of its own, the walk's fault enables a cycle ahead, a compare's field joined last, the flush a register,
// wb_dq4's WB writers ahead of M2's (same cycles and values);
// and srawi on the rotator (2026-11-30), a class earlier than v57's (its consumers wait less).
package ipk;
  typedef struct packed {
    logic        we;            // writes GPR rd
    logic [4:0]  rd;
    logic        ua, ub, us;    // the operand slots that read a GPR
    logic [4:0]  ra, rb, rs;
    logic [3:0]  da, db, ds;    // each slot's producer: one-hot, the k-th uop before this one in program order
    logic        uimm;          // y = imm
    logic        ylr, yctr;     // y = LR / CTR (mfspr)
    logic [31:0] imm;           // immediate, rotate mask, or the link value
    logic        g_add, inv_x;
    logic [1:0]  cin;           // 0 zero, 1 one, 2 CA
    logic        ca_we;
    logic [3:0]  tt;            // logical truth table, indexed {x, y}; 0 when not a logical op
    logic        rot, ins;
    logic [4:0]  sh;
    logic        slow, sdir;    // shift by y: sdir 0 left, 1 right
    logic        cmp, cmps, rc;
    logic [2:0]  crf;
    logic        ld, st, sx;    // (v47) sx on a uop that is not a load: extsb / extsh (sz 0 / 1), cntlzw (sz 2), sraw / srawi (slow)
    logic [1:0]  sz;            // 0 byte, 1 half, 2 word
    logic        br, lk, blr;
    logic [4:0]  bo, bi;
    logic [29:0] tgt;
    logic        lr_we, ctr_we;
    logic [1:0]  cls;           // 0 fast, 1 mid, 2 late
    logic [29:0] pc;
    logic        ill;
    logic        pred, sp;      // predicted taken; the static rule's direction
    logic        rfi, msrw;     // (v30) rfi; mtmsr: both end in a refetch as MSR changes
    logic        sprd, spw;     // (v30) reads / writes one of SRR0, SRR1, SPRG0-3 (sprd also MSR: sprn 6)
    logic        sc, il2;       // (v36) sc; an SPR number that is not there (the program exception, like ill)
    logic [5:0]  sprn;          // (v42: 36 XER, read by mfxer; mtxer is mtx, not spw) (v36: 32 DSISR, 33 DAR, 34 DEC) (v33) 0 SRR0, 1 SRR1, 2-5 SPRG0-3, 6 MSR, 8 DMISS, 9 DCMP, 10 HASH1, 11 HASH2, 12 IMISS, 13 ICMP, 14 RPA, 15 SDR1, 16-31 the BATs
    logic [1:0]  mmw;           // (v33) 1 mtsr, 2 tlbld / tlbli, 3 tlbie
    logic        ti;            //       tlbli (the ITLB)
    logic [3:0]  srn;           //       mtsr's segment register; (v50) on other uops group C's marks (srnc below)
    logic        xf, xc;        // (v26) not an instruction: its fetch took an exception (xc 0 the ITLB miss, 1 the ISI)
    logic [1:0]  dv;            // the direction table's entry read with the word
    logic [1:0]  crk;           // (v38) more than one uop from this entry: 1 an update form, 2 lmw, 3 stmw
    logic        more, cont;    //       another step follows; not the first step
    logic        crl, mcf;      // (v41) a CR logical (mcf: mcrf): reads the fields of BA, BB and BT, writes BT's; (v42) cmp with mcf: mcrxr; (v43) reads BA's field and BB's bit, writes BT's bit
    logic        mtc, bcc;      //       mtcrf (v45: the mask is the word's FXM, in bi[3:0] and sh[4:1]); bcctr
    logic [8:0]  dm;            //       stmw: the producers of rS + 1 .. rS + 3, each as its step will see it (three bits a step)
    logic        oe, mtx;       // (v42) an OE form (OV from the sum, SO sticky); mtxer
    logic [1:0]  md;            // (v49) 1 a multiply (sz: 0 the low word, 1 the high word signed, 2 unsigned), 2 a divide (sz: 0 signed, 2 unsigned)
    logic        lrc, loe;      //       its record form (CR0 made late: M2 for a multiply, WB for a divide); its OE form (OV made late)
    // (cpu-func, group D) isync (1: the next instruction fetched again); tw / twi (TO in bo); mfsr 1, mfsrin 2, mtsrin 3
    logic        isy, tr;
    logic [1:0]  srk;
    // (cpu-func, FP) an FP uop (cf_fpx): its kind in fk ([5:4] the unit class, [3:0] its op), single in fsg; an FP load or
    // store of a double (two word steps: fdw; the second step's address EA + 4: p4); Rc = 1 (frc: CR1, not rc's CR0);
    // the alignment exception's DSISR[15-21] for an FP access (fac)
    logic        fp, fsg, fdw, p4, frc;
    logic [5:0]  fk;
    logic [6:0]  fac;
    // (c6) the single unit's route as the decode knows it (fpu_fast_route's op part): [4] always (frsqrte), [3] the op may go
    // when single, [2:0] the operands it tests (frA frB frC). RR's route is then these bits and the operands' single bits
    logic [4:0]  frt;
    // (c7) the FP issue's decode of the uop (cf_fpx's k_* of it), made here so the head's hazard reads registers: the
    // FPRs it reads (A or S, B, C), writes an FPR, an FPSCR reader / writer that waits for an empty queue, a compare, a
    // unit op, the divider's, fctiw / fctiwz, frsp
    logic [9:0]  fzd;
  } uop_t;
  // (v50) group C in srn's four bits, which only mtsr uses (as its segment number): no field added to the uop. On a load or
  // a store: [0] byte-reversed, [1] lwarx / stwcx. (stwcx. is a store with cmp: CR0 is written as a compare's field),
  // [3:2] a cache op: on a load 1 dcbt / dcbtst, 2 dcbst, 3 dcbf (translated as loads), on a store 1 dcbz, 2 dcbi (as
  // stores; table 7-31). icbi: neither a load nor a store, not mtsr, srn[2]. dcbi in user mode: an illegal uop with
  // srn[3] (the program exception's privileged bit, SRR1[13]).
  function automatic logic u_rv(input uop_t u); u_rv = (u.ld || u.st) && u.srn[0]; endfunction           // byte-reversed
  function automatic logic u_lr(input uop_t u); u_lr = u.ld && u.srn[1]; endfunction                     // lwarx
  function automatic logic u_sc(input uop_t u); u_sc = u.cmp && u.srn[1]; endfunction                    // stwcx. (also once its store is dropped)
  function automatic logic [1:0] u_cb(input uop_t u); u_cb = (u.ld || u.st) ? u.srn[3:2] : 2'd0; endfunction   // the cache op's kind
  function automatic logic u_ic(input uop_t u); u_ic = !u.ld && !u.st && u.mmw == 2'd0 && !u.ill && u.srn[2]; endfunction   // icbi
  function automatic logic u_pv(input uop_t u); u_pv = u.ill && u.srn[3]; endfunction                    // dcbi in user mode
  // the alignment exception's DSISR[15-21] (table 4-14; today's m_alg): X form {insn[29:30], insn[25], insn[21:24]} (lwarx 0,
  // stwcx. 1000010, dcbz 1011111), D form {0, 0, insn[5], insn[1:4]} (lmw 0000111, stmw 0010111). Told apart by fields WB
  // has anyway (an alignment exception is only ever one of the five): srn[1] lwarx / stwcx., srn[2] dcbz, else lmw / stmw
  function automatic logic [6:0] algc(input uop_t u);
    algc = u.fp ? u.fac : u.srn[1] ? (u.ld ? 7'b0000000 : 7'b1000010) : u.srn[2] ? 7'b1011111 : u.ld ? 7'b0000111 : 7'b0010111;      // (cpu-func) an FP access's from its word
  endfunction
  // (v45) mtcrf's FXM (the word's bits 19:12) as the decode's default fields carry it: bi = bits 20:16, sh = bits 15:11
  function automatic logic [7:0] fxm(input uop_t u); fxm = {u.bi[3:0], u.sh[4:1]}; endfunction
  // (cpu-func, group D) the read and write classes by the number: every index is read through the SPR path but LR / CTR
  // (not in the index), mttbl / mttbu's numbers (284 / 285); written by mtspr: all but HASH1 / HASH2, XER (mtx), PVR and
  // mftb's numbers (268 / 269)
  function automatic logic sprc_r(input logic [9:0] f);
    logic [5:0] x; x = sprx(f);
    sprc_r = x != 6'd7 && f != 10'h388 && f != 10'h3A8;
  endfunction
  function automatic logic sprc_w(input logic [9:0] f);
    logic [5:0] x; x = sprx(f);
    // (cpu-new test, bonna79 fork) mtspr to 268 / 269 is not illegal: Daytona 2's boot ROM runs mtspr 268, r3 at
    // FFF0306C right after reset (r3 = 0); today's ppc_core takes no exception there (its default case), the board runs it.
    // Here it writes TBL / TBU as 284 / 285 do.
    sprc_w = x != 6'd7 && x != 6'd10 && x != 6'd11 && f != 10'h020 && x != 6'd43;
  endfunction
  // (v33) the SPR field {spr[4:0], spr[9:5]} -> the index above; 7: none of them
  function automatic logic [5:0] sprx(input logic [9:0] f);
    if (f[4:0] == 5'd16 && f[9]) sprx = {2'b01, f[8:5]};        // 528 .. 543: IBAT0U, IBAT0L ... DBAT3L
    else case (f)
      10'h340: sprx = 5'd0;  10'h360: sprx = 5'd1;  10'h208: sprx = 5'd2;  10'h228: sprx = 5'd3;  10'h248: sprx = 5'd4;  10'h268: sprx = 5'd5;
      10'h21E: sprx = 5'd8;  10'h23E: sprx = 5'd9;  10'h25E: sprx = 5'd10; 10'h27E: sprx = 5'd11; 10'h29E: sprx = 5'd12; 10'h2BE: sprx = 5'd13;
      10'h2DE: sprx = 5'd14; 10'h320: sprx = 5'd15; 10'h240: sprx = 6'd32; 10'h260: sprx = 6'd33; 10'h2C0: sprx = 6'd34; 10'h020: sprx = 6'd36;
      // (cpu-func, group D) HID0 1008, HID1 1009, IABR 1010, EAR 282, TBL 268 / 284, TBU 269 / 285 (read / write: one index),
      // PVR 287 (the fields as the word has them: {spr[4:0], spr[9:5]})
      10'h21F: sprx = 6'd37; 10'h23F: sprx = 6'd38; 10'h25F: sprx = 6'd39; 10'h348: sprx = 6'd40;
      10'h188: sprx = 6'd41; 10'h388: sprx = 6'd41; 10'h1A8: sprx = 6'd42; 10'h3A8: sprx = 6'd42; 10'h3E8: sprx = 6'd43;
      default: sprx = 5'd7;
    endcase
  endfunction
endpackage

module ipipe
  import ipk::*, ppc_fpu_pkg::*;
#(parameter bit ROTF = 1'b1,
  parameter bit BTINJ = 1'b0,       // bench only: inj_ipw at a BTB write stores a wrong target
  // (cpu-func) BUS = 1: the fills, cast-outs and single accesses go out on the memory ports below (cf_cpu, cf_biu)
  // in place of the bench's backing memories; 0: v89c exactly. INVT: the tag of a line that is not there (the bench
  // writes FFFFF; the system build takes today's RSV_TAG, a page Model 3 always maps I = 1). RPC / MSR0: the reset's pc
  // (words) and MSR
  parameter bit          BUS  = 1'b0,
  parameter bit          FP   = 1'b0,      // (cpu-func) the FP issue (cf_fpx); 0: the FP instructions are illegal, as v89c has them
  // (cpu-func, NOTES 11) TLBX = 1 (with BUS): the data side translates the real EA in EX (the micro-TLB and the four DBATs
  // by today's carry-free compares, real mode directly), reads the DTLB with every lookup, and answers a micro-TLB miss in
  // WB's one held cycle. 0: the base register's page guess, BAT blocks and real mode through the micro-TLB, the walk's
  // states (f20's form, for the comparison)
  parameter bit          TLBX = 1'b1,
  parameter logic [19:0] INVT = 20'hFFFFF,
  parameter logic [29:0] RPC  = 30'h040,
  parameter logic [31:0] MSR0 = 32'd0,
  parameter logic [31:0] PVRA = 32'h0006_0101,      // (group D) mfpvr: PVRA, or PVRB while pvr_alt is high (ppc_cpu's PVR / PVR2)
  parameter logic [31:0] PVRB = 32'h0006_0101,
  parameter logic [31:0] HID0R = 32'h0000_C000) (      // (group F) HID0 at reset: the bench's caches on; cf_cpu gives 0, as the 603e
  input  logic        clk, rst,
  input  logic        pvr_alt,
  // (cpu-func) the memory ports (BUS = 1), one for each side, each in ppc_cache_pkg's protocol (one transaction at a
  // time, its request and fields held until its acknowledge); cf_biu arbitrates them onto ppc_cpu's one port
  output logic        im_req,
  output logic [1:0]  im_cmd,
  output logic [31:0] im_addr,
  input  logic        im_ack, im_rvalid,
  output logic        dm_req,
  output logic [1:0]  dm_cmd,
  output logic [31:0] dm_addr,
  output logic [3:0]  dm_be,
  output logic [31:0] dm_wdata,
  input  logic        dm_ack, dm_wnext, dm_rvalid,
  input  logic [31:0] m_rdata,
  // (cpu-func, group F) the D-cache's snoop (ppc_cpu's: sn_req held until the sn_ack pulse, the line and sn_inv stable)
  input  logic        sn_req, sn_inv,
  input  logic [31:5] sn_addr,
  output logic        sn_ack,
  // instruction RAM write port (the bench loads the program; virtual pins in the fit)
  input  logic        im_we,
  input  logic [1:0]  im_way,
  input  logic        tg_i,               // tg_*: an instruction-side tag
  input  logic        inj_ipw, inj_imiss, // a fetch with its predicted way turned; a fetch that misses once
  input  logic        ev_req,             // throw a line of the D-cache out (written back first if it is dirty), as dcbf does
  input  logic [1:0]  ev_way,
  input  logic [6:0]  ev_set,
  input  logic [10:0] im_wa,          // (v30) two images: physical page 1 (the TLB misses' vectors in real mode) reads the second
  input  logic [31:0] im_wd,
  // D side set-up: micro-TLB entries and tag writes (the bench maps four pages; virtual pins in the fit)
  input  logic        tg_we,
  input  logic [1:0]  tg_way,
  input  logic [7:0]  tg_set,         // (v73) eight bits for an instruction-side tag (256 sets); the D side takes the low seven
  input  logic [19:0] tg_d,
  // injected events: a lookup that misses once (replayed after inj_n cycles), a fault on a memory uop
  input  logic        ext_int, tb_tick,   // (v36) the external interrupt (level) and the decrementer's tick
  input  logic        inj_miss, inj_exc, inj_pw,
  input  logic [3:0]  inj_n,
  // retirement
  output logic        rt_v, rt_exc, rt_we,
  output logic [3:0]  rt_cause,       // (v50) 11 alignment; (v36) 7 sc, 8 program (illegal), 9 external, 10 decrementer;      // 0 injected; 5 ITLB miss, 6 ISI (v26); 1 DSI (protection, direct-store); 2 DTLB miss on load; 3 on store; 4 store to C = 0
  output logic [29:0] rt_pc,
  output logic [4:0]  rt_rd,
  output logic [31:0] rt_val,
  output logic [31:0] c_cr, c_lr, c_ctr,
  output logic        c_ca,
  output logic [31:0] c_xer,          // (v42) the committed XER: SO, OV, CA, the byte count
  // (cpu-func) for ppc_cpu's trace and the system: the uop is not its instruction's last; MSR, SRR0, SRR1 as committed;
  // an mtdec a clock late and DEC
  output logic        rt_more,
  output logic [31:0] c_msr, c_srr0, c_srr1,
  output logic        dec_wr,
  output logic [31:0] dec_val,
  // (cpu-func) the FP side's trace: an FPR write, the FPSCR, nothing FP in flight
  output logic        fw_en,
  output logic [4:0]  fw_idx,
  output logic [63:0] fw_val,
  output logic [31:0] fpscr,
  output logic        fp_idle,
  output logic        rt_rfi           // (cpu-func) the uop retiring is rfi (the trace)
);
  // (cpu-func) ppc_cache_pkg's commands, here so that the bench's file list needs no package
  localparam logic [1:0] MC_LINE_RD = 2'd0, MC_LINE_WR = 2'd1, MC_RD = 2'd2, MC_WR = 2'd3;
  // (v30) the 603e's vectors (MSR[IP] = 0), as word addresses, by the retirement's cause
  function automatic logic [29:0] vecw(input logic [3:0] c);
    case (c) 4'd1: vecw = 30'h0C0; 4'd2: vecw = 30'h440; 4'd3, 4'd4: vecw = 30'h480; 4'd5: vecw = 30'h400; 4'd6: vecw = 30'h100;
      4'd7: vecw = 30'h300; 4'd8: vecw = 30'h1C0; 4'd9: vecw = 30'h140; 4'd10: vecw = 30'h240; 4'd11: vecw = 30'h180; 4'd12: vecw = 30'h200; default: vecw = 30'h080; endcase      // (cpu-func) 12: FP unavailable
  endfunction
  logic [29:0] exc_tgt_q;
  // (cpu-func, group D) MSR[IP]: the vectors at FFF0_0000 (603e table 4-2); BUS builds only, so the bench's MSR writes leave
  // v89c's vectors as they were
  wire  [29:0] vip;
  logic [1:0]  wb_x;                       // with exc_q: 1 an exception, 2 rfi, 3 mtmsr
  // (v34) fewer clocks a TLB miss, nothing changed that a program sees:
  //  - the fetch entry at an exception's entry is the vector's page as itself (real mode): loaded, not looked up;
  //  - the entry the interrupted code was fetching through is kept aside and put back by rfi, if rfi returns to its
  //    page with translation on and nothing wrote the instruction side's MMU or MSR in between;
  //  - tlbld leaves the page it has just loaded ready for the data micro-TLB (only that page: the page the DTLB miss
  //    was for, no other), and rfi puts it in instead of leaving the micro-TLB empty;
  //  - a write to the MMU's contents in real mode retires without the refetch (nothing behind it was translated).
  logic        sv_v, pf_v, pf_w, wb_sy;
  logic        pf_pr, sv_pr;               // (v56) the state (MSR[PR]) the prefilled entry's rights and the kept I-side entry are for
  logic        iu_t; logic [3:0] du_t;     // (v56) the state each micro-TLB entry was made in: for the check below only (no reader)
  logic [1:0]  pf_at;                      // (v50) the prepared entry's {W | I, W | I | G}
  logic [1:0]  pf_iw;                      // (cpu-func) ... and its {I, W}
  logic [19:0] sv_pg, sv_pa, pf_pg, pf_pa;

  // ------------------------------------------------------------------------------------------------ front end
  logic        run_q;                      // the one hold: every stage from EX on moves when it is high
  logic        redir_q, exc_q;             // registered redirect (EX mispredict) and fault flush (M2)
  localparam int RSW = 3, RSN = 1 << RSW;  // (v74) the return stack: eight entries
  logic [RSW-1:0] e_sp, c_sp;              //       its pointer as of EX (an EX redirect restores fetch's from it) and as committed (an exception's flush)
  logic [29:0] redir_tgt_q;
  // (v58) the flush as a register of its own, set wherever redir_q or exc_q is (flq: their OR, a LUT less in front of
  // every reader: exc_q / redir_q -> exq_b / ex_crf_q / h_v / qn, five families in section 117). Asserted equal.
  logic        flq;
`ifdef FLQ_BREAK
  wire         flush = redir_q;      // (planted: an exception's flush lost)
`else
  wire         flush = flq;
`endif
  wire  [29:0] flush_tgt = exc_q ? exc_tgt_q : redir_tgt_q;

  // The I-cache's lookup, as the D side's: F0 the address into the arrays; F1 the MRU way's word (with the predecode
  // bit stored beside it at fill) and the tag compare's first level into registers; F2 the compare finished, the
  // decode and the direction. A word that is not there is dropped and fetched again: by the way that hit; or after
  // its line's fill has brought it (the fill starts at the missing word and streams the rest; fetch restarts as
  // that word is written, and words of other lines go on hitting meanwhile). A branch predicted taken sends fetch
  // to its target through the same register (fr_*), two bubbles, unless the BTB had it: an entry keyed by the word
  // before a branch, read with that word, turns the pc at the branch's own fetch, and F2 checks the branch against it.
  logic [29:0] pc_q, f1_pc, f2_pc;
  logic        f1_v, f2_v, f3_v;
  logic        issue, issue_d;
  logic [2:0]  qn;
  logic        fr_q, fr_fw, fr_w;
  logic        fr_uc, f1_uc, f2_ucw;       // (cpu-func) the redirect is a single word's refetch; its word in F1, F2          // fetch's own redirect: pending; with a forced way; waiting for a fill's word
  logic [29:0] fr_pc;
  logic [1:0]  fr_way;
  logic [3:0]  fr_cnt;
  // the fill unit: one line, from the backing memory (the bench's stand-in for the bus), critical word first
  logic        fl_act, fl_ph, fl_b;
  logic [6:0]  fl_set;
  logic        fl_e;               // (v73) the fill's set's eighth bit: EA[19] of the fetch (fl_set is the line's place in its page, as the bus needs it)
  logic [1:0]  fl_way, vic_q;
  logic [2:0]  fl_ptr;
  logic [3:0]  fl_n, fl_dly;
  logic [7:0]  fl_v;
  // (v22) room for one more fetch: the queue's count and the three stage valids are six bits, so this is one LUT, written
  // as a table (as an add and a compare it was three levels in front of the pc)
  // (v23) the limit is six, not five: the queue holds eight and its count is three bits, so six in the queue and the
  // stages after this fetch, and one more put back by an undo, still fit
`ifdef FEN_BREAK
  localparam logic [63:0] FEN_T = 64'h0001177FFFFFFFFF;   // (planted: seven)
`else
  localparam logic [63:0] FEN_T = 64'h000001177FFFFFFF;
`endif
  wire         fen_t = FEN_T[{qn, f1_v, f2_v, f3_v}];
  // (v26) nothing is fetched behind a fetch that took an exception, until the flush
  // (v29) ... as one register, set as the carrier's fetch goes (it was two registers and a valid in front of the pc)
  logic        xfs_q;
  // (cpu-func) BUS: nothing is fetched while the I-cache's tags are swept (reset, HID0[ICFI])
  logic        isw_act;
  logic [7:0]  isw_n;
  logic        icfi_go, dcfi_go;           // (cpu-func) HID0[ICFI] / [DCFI] written (group F)
  logic        dsw_act;                    // (cpu-func) the D-cache's sweep runs (issue waits behind a flush for its end)
  logic [6:0]  dsw_n;
  wire         fen = fen_t && !xfs_q && !(BUS && isw_act);
`ifdef VERILATOR
`ifndef FEN_BREAK
  always_ff @(posedge clk) if (!rst && fen_t != (({1'b0, qn} + {3'd0, f1_v} + {3'd0, f2_v} + {3'd0, f3_v}) < 4'd6)) $fatal(1, "the fetch enable's table differs");
`endif
  always_ff @(posedge clk) if (!rst && !flush && qn == 3'd7 && push && !(issue && !h.more)) $fatal(1, "the queue's count overflows");
`endif
  logic        fr_rdy_q;                   // the redirect's word is there (made a cycle ahead, from the fill's next state)
  logic        fr_c0;                      // (v22) fr_cnt == 0, a register
  wire         fr_go = fr_q && fr_c0 && fen && fr_rdy_q && !ix_busy;
  wire  [29:0] im_ra = flush ? flush_tgt : fr_go ? fr_pc : pc_q;
  // (v82, margin item 3) the MRU's early read takes its set from a kept copy of this select, the redirect's go made
  // again from the registers (qn -> the fetch enable -> fr_go -> im_ra -> the MLAB -> imu_q: -0.182 in probeG79 seed 1;
  // exc_q -> imu_q -0.246 in probeG80 seed 3)
  (* keep = 1 *) wire       fr_gm = fr_q && fr_c0 && FEN_T[{qn, f1_v, f2_v, f3_v}] && !xfs_q && fr_rdy_q && !ix_busy;
  wire [7:0] imu_af = flush_tgt[10:3];
  (* keep = 1 *) wire [1:0] imu_vp = (imw_go && f2_pc[10:3] == pc_q[10:3]) ? imw_d : imru[pc_q[10:3]];
  (* keep = 1 *) wire [1:0] imu_vr = (imw_go && f2_pc[10:3] == fr_pc[10:3]) ? imw_d : imru_r[fr_pc[10:3]];
  (* keep = 1 *) wire [1:0] imu_vf = (imw_go && f2_pc[10:3] == imu_af) ? imw_d : imru_f[imu_af];
`ifdef IRM_BREAK
  (* keep = 1 *) wire [7:0] im_rm = flush ? flush_tgt[10:3] : pc_q[10:3];      // (planted: the redirect's set not taken)
`else
  (* keep = 1 *) wire [7:0] im_rm = flush ? flush_tgt[10:3] : fr_gm ? fr_pc[10:3] : pc_q[10:3];
`endif
  (* keep *) wire [29:0] ft_inc = flush_tgt + 30'd1;
  (* keep *) wire [29:0] fr_inc = fr_pc + 30'd1;
  (* keep *) wire [29:0] pc_inc = pc_q + 30'd1;
`ifdef NF_BREAK
  wire nf_ft = fl_act && flush_tgt[10:3] == {fl_e, fl_set} && !fl_v[flush_tgt[2:0]], nf_fr = 1'b0,
`else
  wire nf_ft = fl_act && flush_tgt[10:3] == {fl_e, fl_set} && !fl_v[flush_tgt[2:0]], nf_fr = fl_act && fr_pc[10:3] == {fl_e, fl_set} && !fl_v[fr_pc[2:0]],
`endif
       nf_pc = fl_act && pc_q[10:3] == {fl_e, fl_set} && !fl_v[pc_q[2:0]];
  wire         f_do = flush || (fr_q ? fr_go : fen);
  // (v26) the fetch side's translation: one micro-TLB entry (the page being fetched from and its physical page),
  // checked in F1 into a register; a fetch from another page is an F2 event that runs the instruction MMU's lookup
  logic        iu_v;
  logic        iu_i, sv_i;                 // (cpu-func, group F) the fetch page is cache-inhibited (the kept entry's too)
  logic        ht_a, ht_b, ht_s;           // (v33) the head's read addresses' sixth bit (TGPR)
  wire         tgq;
  logic [19:0] iu_pg, iu_pa;
  wire  [19:0] f_pg_q = iu_pa;
  logic        ix_busy, fr_xf, ix_c, f1_xf, f2_xf, f2_pgok, xf_stall_q;
  logic [1:0]  ix_st;
  logic [19:0] il_pg;                      // the page being translated (EA[0-19])
  logic [31:0] msr_q, srr0_q, srr1_q;      // (v30) committed at WB; IR = MSR[5], DR = MSR[4]
  assign       vip = (BUS && msr_q[6]) ? 30'h3FFC_0000 : 30'd0;
  logic [3:0][31:0] sprg_q;      // (c10: simulation's reference only; the reads come from the MLABs below)
  // (c10) SPRG0-3 in two small MLABs (one a read port: EX's mfspr and M1's), written as sprg_q was: 128 registers and two
  // 4:1 muxes of 32 bits out, two MLABs in
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] sprg_e [0:3];
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] sprg_m [0:3];
  wire         msr_dr = msr_q[4], msr_ir = msr_q[5];
  // (v56) MSR[PR] (bit 14) picks the segment's key: Kp in user state, Ks in supervisor (PEM 7.5.4, table 7-17: key = (Kp & MSR[PR])
  // | (Ks & !MSR[PR])), for fetches, loads, stores and the TLB misses' SRR1[KEY] (603e table 4-17), as today's core
  // (ppc_core.sv i_key, sl_key). MSR changes only at a context sync (rfi, an exception, mtmsr), where the fetch is sent
  // again and the micro-TLBs are emptied, so msr_q is the key's context for every lookup.
  wire         msr_pr = msr_q[14];
  // (v57) a BAT's valid bit for the state (PEM 7.4: "BAT_entry_valid = (Vs & !MSR[PR]) | (Vp & MSR[PR])"; a
  // block is translated when the state's bit is set), as today's core (bat_vs / bat_vp)
  function automatic logic bvld(input logic vs, input logic vp);
`ifdef VPB_BREAK
    bvld = vs;      // (planted: Vs in user state too)
`else
    bvld = msr_pr ? vp : vs;
`endif
  endfunction
  assign       tgq = msr_q[17];
  // (v33) the 603e's table-search registers, SDR1, RPA, the TLBs' replacement order; and what the uop leaving WB
  // writes into the MMU this cycle (mtsr, a BAT, tlbld / tlbli, tlbie), driven from WB further down
  logic [31:0] dmiss_q, dcmp_q, imiss_q, icmp_q, sdr1_q;
  logic [31:0] dsisr_q, dar_q, dec_q;      // (v36)
  logic        int_q, dec_pend, xd_t;
  logic [26:0] rpa_q;                      // RPN, C, WIMG, PP (for tlbld)
  logic [31:0] rpa_w;
  // (cpu-func, group D) HID0 (group F's enables and locks; ICFI and DCFI read 0, table 2-2), HID1, IABR, EAR as stored rows;
  // the time base, counted on tb_tick as DEC is; the BATs as written, for mfspr; the segment registers again, for mfsr
  logic [31:0] hid0_q, hid1_q, iabr_q, ear_q;
  wire         h_ice = hid0_q[15], h_ilock = hid0_q[13];
  logic [63:0] tb_q;
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] batm [0:15];
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] rsr [0:15];                      // (v62) RPA as written, for mfspr (today's core keeps the whole word: ppc_core.sv 5259, 2136-2149;
                                           // 603e table 2-7: bit 23, R, reads back)
  logic        last_i_q;
  logic [31:0] dlru, ilru;
  logic        cw_sr, cw_tld, cw_tli, cw_tie, cw_bat, cw_way;
  logic [3:0]  cw_srn;
  logic [3:0]  cw_bn;
  // (v62) the BAT writes by entry from registers: bw_q, the entry the uop in WB writes (one-hot of its SPR number, made
  // as it enters WB), and cw_gok, WB's go as one kept LUT; each half's enable is cw_gok && its bit (wb_v -> cw_go ->
  // cw_bat -> the entry's decode -> the BAT registers was -0.55 to -0.97 at 157 on about 370 endpoints, probeZ61r)
  logic cw_gok;      // (v64: keep taken back, +0.53)
  logic [15:0] bw_q;
  logic [31:0] cw_y;
  logic [62:0] cw_e;
  logic        ix_key, ix_way;             // the carrier's SRR1 bits and VSID, kept from its lookup
  logic [1:0]  ix_s34;                     // (v56) the ISI's SRR1[3], SRR1[4]
  logic [23:0] ix_vsid;
  // The instruction MMU, 603e chapter 5, as the data side's below: four IBATs, the segment registers' second copy
  // (5.1.8), a 64-entry two-way ITLB. A BAT hit first. The page: a direct-store or no-execute segment is an ISI;
  // no entry is the ITLB miss; key 1 with PP = 00 is an ISI (supervisor only here). MSR[IR] = 0: real mode.
  // Three cycles with the redirect waiting: the arrays and BAT compares, the entries' compares, the outcome.
  (* ramstyle = "M10K, no_rw_check" *) logic [62:0] itlb0 [0:31];
  (* ramstyle = "M10K, no_rw_check" *) logic [62:0] itlb1 [0:31];
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] isr [0:15];
  logic [3:0][14:0] ib_bepi, ib_brpn;
  logic [3:0][10:0] ib_bl;
  logic [3:0]       ib_v, ib_vp;             // (v57) Vs and Vp: the block is valid in supervisor / user state (PEM 7.4.3.1, table 7-8)
  logic [3:0][1:0]  ib_pp;
  logic [3:0]       ib_g;                  // (v56) the IBAT's G: a fetch from guarded memory is an ISI (603e 4.5.4)
  logic [3:0]       ib_i;                  // (cpu-func) the IBAT's I
  initial begin ib_v = '0; ib_vp = '0; end
  logic [62:0] it0_q, it1_q, it0_r, it1_r;
  logic [31:0] i_srq, i_srq_m, i_srq_d;
  logic [3:0]  i_bh;
  logic        i_bany, i_hit;
  logic [1:0]  i_bpp;
  logic        i_bg, i_bi, i_ic;
  logic [19:0] i_bpa;
  logic [26:0] i_e;
  always_ff @(posedge clk) begin
    // (v33) tlbli: the set's way SRR1[WAY] names; tlbie: both ways (V = 0); mtsr: the second copy; an IBAT's half
    if ((cw_tli && !cw_way) || cw_tie) itlb0[cw_y[16:12]] <= cw_e;
    if ((cw_tli &&  cw_way) || cw_tie) itlb1[cw_y[16:12]] <= cw_e;
    if (cw_sr) isr[cw_srn] <= cw_y;
    for (int e = 0; e < 4; e++) begin      // (v62) by entry
      if (cw_gok && bw_q[2 * e]) begin ib_bepi[e] <= cw_y[31:17]; ib_bl[e] <= cw_y[12:2]; ib_v[e] <= cw_y[1]; ib_vp[e] <= cw_y[0]; end
      if (cw_gok && bw_q[2 * e + 1]) begin ib_brpn[e] <= cw_y[31:17]; ib_pp[e] <= cw_y[1:0]; ib_g[e] <= cw_y[3]; ib_i[e] <= cw_y[5]; end
    end
    it0_q <= itlb0[il_pg[4:0]]; it1_q <= itlb1[il_pg[4:0]]; it0_r <= it0_q; it1_r <= it1_q;      // (v35) the output registered: the read starts from F1's pc
`ifdef SRQ_BREAK
    i_srq_m <= isr[il_pg[19:16]]; i_srq_d <= i_srq_m; i_srq <= i_srq_d;      // (planted: a cycle too late)
`else
    i_srq_m <= isr[il_pg[19:16]]; i_srq <= i_srq_m;      // (v37) a flip-flop of its own behind the memory's read register: the compares and the outcome start there
`endif
    for (int b = 0; b < 4; b++)
      i_bh[b] <= bvld(ib_v[b], ib_vp[b]) && (il_pg[19:16] == ib_bepi[b][14:11]) && (((il_pg[15:5] ^ ib_bepi[b][10:0]) & ~ib_bl[b]) == 11'd0);
    begin
      logic h0, h1;
      h0 = it0_r[62] && it0_r[61:38] == i_srq[23:0] && it0_r[37:27] == il_pg[15:5];
      h1 = it1_r[62] && it1_r[61:38] == i_srq[23:0] && it1_r[37:27] == il_pg[15:5];
      i_hit <= h0 || h1; i_e <= h0 ? it0_r[26:0] : it1_r[26:0];
    end
    i_bany <= |i_bh; i_bpp <= '0; i_bpa <= '0; i_bg <= 1'b0; i_bi <= 1'b0;
    for (int b = 3; b >= 0; b--) if (i_bh[b]) begin
      i_bpp <= ib_pp[b]; i_bg <= ib_g[b]; i_bi <= ib_i[b];
      i_bpa <= {(ib_brpn[b] & ~{4'd0, ib_bl[b]}) | (il_pg[19:5] & {4'd0, ib_bl[b]}), il_pg[4:0]};
    end
  end
  logic        i_fault, i_isi, i_s3, i_s4;      // (v56) i_s3 / i_s4: the ISI's SRR1[3] / SRR1[4] (PEM table 6-10)
  logic [19:0] i_pa;
`ifdef PRK_BREAK
  wire         i_key = i_srq[30];      // (planted: the key without MSR[PR], Ks always)
`else
  wire         i_key = msr_pr ? i_srq[29] : i_srq[30];      // (v56) Kp : Ks
`endif
  always_comb begin
    i_fault = 1'b0; i_isi = 1'b0; i_s3 = 1'b0; i_s4 = 1'b0; i_pa = il_pg;
    i_ic = msr_ir && (i_bany ? i_bi : i_e[4]);      // (cpu-func) the page's I (real mode: cacheable)
    if (!msr_ir) ;
    // (v56) SRR1[3]: a direct-store or no-execute segment, or guarded memory (a BAT's G or the PTE's); SRR1[4]: the
    // fetch not permitted by the page's or the IBAT's protection. Only one of them is set (PEM table 6-10).
    else if (i_bany) begin i_pa = i_bpa; if (i_bpp == 2'b00) begin i_fault = 1'b1; i_isi = 1'b1; i_s4 = 1'b1; end
                           else if (i_bg) begin i_fault = 1'b1; i_isi = 1'b1; i_s3 = 1'b1; end end
`ifdef IMMU_BREAK1
    else if (i_srq[31]) begin i_fault = 1'b1; i_isi = 1'b1; i_s3 = 1'b1; end
`else
    else if (i_srq[31] || i_srq[28]) begin i_fault = 1'b1; i_isi = 1'b1; i_s3 = 1'b1; end
`endif
    else if (!i_hit) i_fault = 1'b1;
    else begin i_pa = i_e[26:7]; if (i_key && i_e[1:0] == 2'b00) begin i_fault = 1'b1; i_isi = 1'b1; i_s4 = 1'b1; end
                                 else if (i_e[2]) begin i_fault = 1'b1; i_isi = 1'b1; i_s3 = 1'b1; end end
  end
  function automatic logic psa(input logic [31:0] w);   // the predecode bit kept with the word: the a slot reads rS
    logic [5:0] op; logic [9:0] xo;
    op = w[31:26]; xo = w[10:1];
    psa = op == 6'd20 || op == 6'd21 || op == 6'd23 || (op >= 6'd24 && op <= 6'd29) ||
          (op == 6'd31 && (xo == 10'd28 || xo == 10'd60 || xo == 10'd444 || xo == 10'd412 || xo == 10'd316 || xo == 10'd124 ||
                           xo == 10'd476 || xo == 10'd284 || xo == 10'd24 || xo == 10'd536 ||
                           xo == 10'd792 || xo == 10'd824 || xo == 10'd26 || xo == 10'd954 || xo == 10'd922));      // (v47) sraw srawi cntlzw extsb extsh
  endfunction
  // ... and four for the direction: a b; a bc; a bc that is always taken; the static rule's direction
  function automatic logic [3:0] pbr(input logic [31:0] w);
    // (v74) two codes in the pair that b and bc never use together: 1100 a bclr that is always taken (a return), 1110
    // any other bclr or bcctr (read only with the word's LK bit, for the return stack's push)
    if (w[31:26] == 6'd19 && w[10:1] == 10'd16 && w[25] && w[23]) pbr = 4'b1100;
    else if (w[31:26] == 6'd19 && (w[10:1] == 10'd16 || w[10:1] == 10'd528)) pbr = 4'b1110;
    else pbr = {w[31:26] == 6'd18, w[31:26] == 6'd16, w[31:26] == 6'd16 && w[25] && w[23], w[15] ^ w[21]};
  endfunction
  (* ramstyle = "M10K, no_rw_check" *) logic [31:0] bm [0:2047];   // the backing memory (the bench loads the program here)
  logic [31:0] bm_q, bm_r;                 // (v35) bm_r: the bus's data register (the fill word's predecode starts there, as in the core)
  always_ff @(posedge clk) begin
    if (im_we) bm[im_wa] <= im_wd;
    bm_q <= bm[{fl_b, fl_set, fl_ptr}]; bm_r <= BUS ? m_rdata : bm_q;      // (cpu-func) BUS: the port's word, with xw_we
  end
  logic        f2_fill;                    // F2 starts a fill this cycle
  // the arrays' write ports, one each, from registers: a fill's word a cycle after the backing memory gives it; a tag
  // from the bench or a cycle after a fill starts
  logic        fw_we, fw_last, tw_we;
  logic        tw_all;                     // (v50) the tag write is icbi's: all four ways of the set
  logic        ic_go;                      // (v50) icbi in WB writes its set's tags (made below, with WB's state)
  logic [6:0]  ic_set;
  // (v73) icbi with 256 sets: the line may sit in either set of its place in the page (EA[19] is not known to be the
  // fetch's), so both are written, as today's core does (ppc_icache's ib2_q: the first set, the second next). The first
  // write is v72's (ic_go: the set with the eighth bit 0); the second (the eighth bit 1) follows in the first cycle
  // after it in which no fill takes the tag port, from a register of its own. icbi's states and cycles are unchanged.
  logic        ic2_q;
  logic [6:0]  ic2_s;
  wire         ic2_go = ic2_q && !ic_go;
  wire         ic_any = ic_go || ic2_go;
  wire  [7:0]  ic_ws  = ic_go ? {1'b0, ic_set} : {1'b1, ic2_s};
  always_ff @(posedge clk)
    if (rst) ic2_q <= 1'b0;
`ifdef IC2_BREAK
    else ic2_q <= 1'b0;      // (planted: icbi's second set never written)
`else
    else if (ic_go && !f2_fill) begin ic2_q <= 1'b1; ic2_s <= ic_set; end
    else if (ic2_q && !f2_fill) ic2_q <= 1'b0;
`endif
  logic        xw_we, xw_last; logic [1:0] xw_way; logic [10:0] xw_a;
  logic [1:0]  fw_way, tw_way;
  logic [10:0] fw_a;
  logic [39:0] fw_d;
  logic [7:0]  tw_set;
  logic [19:0] tw_d;
  logic [3:0][39:0] iq_w;
  logic [3:0][19:0] it_w;
  genvar iw;
  generate for (iw = 0; iw < 4; iw++) begin : g_iw
    // (v73) 32 KiB as main builds it (m3_system's ISB = 1, R121): four ways of 8 KiB, 256 sets, EA[19] (the pc's word bit 10)
    // the set's eighth bit. The tag is the physical page, whole, as before. v72 and before: the 603e's own 16 KiB.
    (* ramstyle = "M10K, no_rw_check" *) logic [39:0] idm [0:2047];
    (* ramstyle = "M10K, no_rw_check" *) logic [19:0] itm [0:255];
    always_ff @(posedge clk) begin
      if (fw_we && fw_way == 2'(iw)) idm[fw_a] <= fw_d;
      if (tw_we && (tw_all || tw_way == 2'(iw))) itm[tw_set] <= tw_d;
`ifdef ISB_BREAK
      iq_w[iw] <= idm[{1'b0, im_ra[9:0]}];      // (planted: the words read without the set's eighth bit)
`else
      iq_w[iw] <= idm[im_ra[10:0]];
`endif
      it_w[iw] <= itm[im_ra[10:3]];
    end
  end endgenerate
  (* ramstyle = "M10K, no_rw_check" *) logic [1:0] idir [0:1023];
  (* ramstyle = "MLAB, no_rw_check" *) logic [1:0] imru [0:255];      // (v73) a set's most recent way: 256 sets
  // (v84) two more copies, written alike: the early read is made at each of the three addresses the next fetch can
  // have (the pc, the redirect's, the flush's), each a register, and the choice between the three comes last
  (* ramstyle = "MLAB, no_rw_check" *) logic [1:0] imru_r [0:255];
  (* ramstyle = "MLAB, no_rw_check" *) logic [1:0] imru_f [0:255];
  logic        imw_go;            // (v62) the MRU's write this cycle and its word (as the write below)
  logic [1:0]  imw_d;
  logic [5:0]  f2_k;              // (v62) d.imm's kind for F2's word: {sh, u, mk, ms, br, ze}
  function automatic logic [5:0] kd6(input logic [31:0] w);
    logic [5:0] op; logic [9:0] xo; logic o31;
    op = w[31:26]; xo = w[10:1]; o31 = op == 6'd31;
`ifdef KD_BREAK
    kd6[0] = op == 6'd25 || op == 6'd27 || op == 6'd29;      // (planted: addis's shifted immediate left out)
`else
    kd6[0] = op == 6'd15 || op == 6'd25 || op == 6'd27 || op == 6'd29;
`endif
    kd6[1] = op == 6'd10 || op == 6'd24 || op == 6'd26 || op == 6'd28;
    kd6[2] = op == 6'd20 || op == 6'd21 || op == 6'd23;
`ifdef NO_SRAWI_ROT
    kd6[3] = 1'b0;
`else
    kd6[3] = o31 && xo == 10'd824;
`endif
    kd6[4] = op == 6'd16 || op == 6'd18 || (op == 6'd19 && (xo == 10'd16 || xo == 10'd528));
    kd6[5] = o31 && (xo[8:0] == 9'd202 || xo[8:0] == 9'd234 || xo[8:0] == 9'd200 || xo[8:0] == 9'd232);
  endfunction
  logic [1:0]  idir_q;
  logic        dd_v, dd_dis;
  logic [9:0]  dd_a;
  logic [1:0]  dd_old;
  wire  [1:0]  dd_new = dd_dis ? (dd_old == 2'd3 ? 2'd3 : dd_old + 2'd1) : (dd_old == 2'd0 ? 2'd0 : dd_old - 2'd1);
  always_ff @(posedge clk) begin
    idir_q <= idir[im_ra[9:0]];
    if (dd_v) idir[dd_a] <= dd_new;
  end
  // BTB: 256 entries {valid, the branch's address bits 15:8, target}, keyed by the word before the branch, written a
  // cycle after F2's event
  (* ramstyle = "M10K, no_rw_check" *) logic [38:0] btb [0:255];
  logic [38:0] bt_q;
  logic        bw_v;
  logic [7:0]  bw_a;
  logic [38:0] bw_d, b3_d;
  logic        b3_q;
  logic [7:0]  b3_a;
  logic        seq_q;                      // the fetch going out is the word after the one the BTB was read with
  wire         bt_take = !flush && !fr_q && fen && seq_q && bt_q[38] && bt_q[37:30] == pc_q[15:8];
  // (v59) pc_q's choice with the BTB's take joined last: the take's terms from registers (bt_g) and the tag compare from
  // the array's output in four keep copies, each into its quarter of pc_q (bt_take fanned out to 30 bits after three
  // LUTs: probeZ56 s3 -0.19 ns, 0.9-1.2 ns on the last hop). pc_o is pc_q's next value without the BTB.
  wire bt_g = !flush && !fr_q && fen && seq_q;      // (v64: keep taken back, +1.06 ns at 140 on every relaxed fit)
  // (v62) the tag compare in kept 3-bit groups (the valid with the top two bits), five copies: one for each quarter of
  // pc_q and one for the take that goes to F1 / seq_q, each copy's take the AND of its groups and bt_g at the bit's
  // own LUT (the BTB's M10K -> two compare LUTs -> bt_h -> three LUTs of pc_q was -0.86 at 157, 154 endpoints)
  (* keep = 1 *) logic [4:0] bt_g0, bt_g1, bt_g2;
  always_comb for (int c = 0; c < 5; c++) begin
`ifdef BTK_BREAK
    bt_g0[c] = (c == 0) ? bt_q[32:30] == ~pc_q[10:8] : bt_q[32:30] == pc_q[10:8];      // (planted: one copy's group against the wrong tag)
`else
    bt_g0[c] = bt_q[32:30] == pc_q[10:8];
`endif
    bt_g1[c] = bt_q[35:33] == pc_q[13:11];
    bt_g2[c] = bt_q[38] && bt_q[37:36] == pc_q[15:14];
  end
  wire  [4:0]  bt_t = {5{bt_g}} & bt_g0 & bt_g1 & bt_g2;
  (* keep = 1 *) wire [29:0] pc_ok = pc_o;
  wire  [29:0] pc_o = flush ? ft_inc : fr_go ? fr_inc : (!fr_q && fen) ? pc_inc : pc_q;
  wire  [29:0] pc_n = {bt_t[3] ? bt_q[29:24] : pc_ok[29:24], bt_t[2] ? bt_q[23:16] : pc_ok[23:16],
                       bt_t[1] ? bt_q[15:8] : pc_ok[15:8], bt_t[0] ? bt_q[7:0] : pc_ok[7:0]};
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && pc_n != (flush ? ft_inc : fr_go ? fr_inc : (!fr_q && fen) ? (bt_take ? bt_q[29:0] : pc_inc) : pc_q))
    $fatal(1, "pc_q's choice with the take joined last differs");
  always_ff @(posedge clk) if (!rst && bt_t[4] != bt_take) $fatal(1, "the take from the groups differs");
`endif
  always_ff @(posedge clk) begin
    if (f_do) bt_q <= btb[im_ra[7:0]];
    if (bw_v) btb[bw_a] <= bw_d;
  end
  // F1
  logic        f1_fw, f1_ijw, f1_ijm, f1_nf, f1_bt;
  logic [1:0]  f1_fway;
  logic [29:0] f1_btt;
  // (v62) the predicted way's MRU read a cycle early, at im_ra (F1's pc next), into imu_q, with the MRU's write at that
  // edge taken over; F1's way select is then one LUT of registers (the MLAB's read register -> its output mux -> ipw ->
  // the way's 4:1 -> f2_w was -1.00 at 157, probeZ61r s3). im_ra also addresses the I-RAM in that cycle.
  logic [1:0]  imu_q;
  wire  [1:0]  ipw = f1_fw ? f1_fway : imu_q ^ {2{f1_ijw}};
  logic [3:0][6:0] f1_h7;
  always_comb for (int k = 0; k < 4; k++) begin
    for (int g = 0; g < 6; g++) f1_h7[k][g] = it_w[k][3*g +: 3] == f_pg_q[3*g +: 3];
    f1_h7[k][6] = it_w[k][19:18] == f_pg_q[19:18];
  end
  logic [31:0] f2_w;
  uop_t        pd2;                        // the fill word's decode (only its reads-a-register bits are kept)
  logic [2:0]  f2_pu;                      // the word's reads-a-register bits, kept with it
  logic        f2_sA, f2_dA, f2_ijm, f2_nf, f2_bt;
  logic [3:0]  f2_pb;                      // the stored direction bits
  uop_t        d, d2;                      // F3's uop and F2's decode
  logic        f3_teq;
  logic        f3_bt, f3_bw;               // F3: the BTB turned at this branch; its target was not the branch's
  logic [29:0] f3_btt;
  logic [29:0] f2_btt;
  logic [3:0][6:0] f2_h7;
  logic [6:0]  f2_ph;
  logic [1:0]  f2_dv;
  // F2's events (declared here, made below the decode)
  logic        f2_bad, f2_soft, f2_btw;    // the word is not there; a branch predicted taken, not turned by the BTB; the BTB turned wrongly
  logic [3:0]  f2_hit;
  always_comb for (int k = 0; k < 4; k++) f2_hit[k] = &f2_h7[k];
  wire  [1:0]  f2_hw = {f2_hit[3] | f2_hit[2], f2_hit[3] | f2_hit[1]};
  wire         f2_any = f2_hit != 4'd0;
  logic [29:0] f2_tgt;
  wire   f2_pgm  = f2_v && !f2_xf && !f2_pgok;        // (v26) the word was looked up under another page's translation
  // (cpu-func, group F) a fetch with HID0[ICE] = 0 or from a cache-inhibited page, or a miss under HID0[ILOCK]: one word read
  // alone (MC_RD) into the victim way with the line's tag left invalid, then fetched again from that way with its tag not
  // looked at (f2_ucw); the next word misses again. Started where a fill would be.
  wire         f2_unc = BUS && (!h_ice || iu_i);
  wire         f2_ucn = BUS && (f2_unc || (h_ilock && !f2_any));
  assign f2_fill = f2_bad && !f2_pgm && !f2_nf && (!f2_any || f2_ucn) && !fl_act;   // (if F3's event drops F2's word the same cycle, the line is filled all the same)
  assign imw_go = f2_fill || (f2_bad && !f2_pgm && !f2_nf && f2_any);      // (v62) the MRU's write below, for the read a cycle early
  assign imw_d  = f2_fill ? vic_q : f2_hw;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && imu_q != imru[f1_pc[10:3]]) $fatal(1, "the MRU read a cycle early differs");
  always_ff @(posedge clk) if (!rst && f2_k != kd6(f2_w)) $fatal(1, "d.imm's kinds made with the word differ");
`endif
  always_ff @(posedge clk) begin
    if (rst) sv_v <= 1'b0;
    if (rst) begin iu_v <= 1'b0; ix_busy <= 1'b0; fr_xf <= 1'b0; xf_stall_q <= 1'b0; f1_xf <= 1'b0; xfs_q <= 1'b0; end
    if (rst) begin pc_q <= RPC; f1_v <= 1'b0; f2_v <= 1'b0; f3_v <= 1'b0; fr_q <= 1'b0; fl_act <= 1'b0; vic_q <= '0; seq_q <= 1'b0; bw_v <= 1'b0; end
    else begin
      // (v32) the three next pcs are incremented each on its own, ahead of the choice (one shared incrementer sat
      // behind the choice: fr_q -> pc_q through the carry chain was -0.36 ns in probeZ30 seed 2)
      pc_q <= pc_n;      // (v59) v58's choice with the take last
      if (f_do) seq_q <= !bt_t[4];
`ifdef ILP_BREAK
      if (!ix_busy) il_pg <= f2_pc[29:10];
`else
      if (!ix_busy) il_pg <= f1_pc[29:10];     // (v35) the page under F1 is read from the ITLB as it goes to F2, ahead of F2's event
`endif
      // (v26) the instruction MMU's lookup: a micro-TLB entry, or the exception's carrier fetched at the same pc
      if (ix_busy) unique case (ix_st)
        2'd1: ix_st <= 2'd2;
        2'd2: ix_st <= 2'd3;
        default: begin
          ix_busy <= 1'b0;
          if (i_fault) begin fr_xf <= 1'b1; ix_c <= i_isi; ix_key <= i_key; ix_way <= ilru[il_pg[4:0]]; ix_vsid <= i_srq[23:0]; ix_s34 <= {i_s3, i_s4}; end
          else begin iu_v <= 1'b1; iu_pg <= il_pg; iu_pa <= i_pa; iu_t <= msr_pr; iu_i <= i_ic; end
        end
      endcase
      if (fr_go) fr_xf <= 1'b0;
      if (f1_v && f1_xf) xf_stall_q <= 1'b1;
`ifdef XFS_BREAK
      if (fr_go && fr_xf && 1'b0) xfs_q <= 1'b1;
`else
      if (fr_go && fr_xf) xfs_q <= 1'b1;
`endif
`ifndef IMMU_BREAK2
      ;
`endif
`ifndef CTX_BREAK_I
`ifdef V34_OFF
      if (exc_q) iu_v <= 1'b0;
`else
      if (exc_q) begin
        if (wb_x == 2'd1) begin                 // the entry: the vector's page, real
          if (msr_ir && iu_v) begin sv_v <= 1'b1; sv_pg <= iu_pg; sv_pa <= iu_pa; sv_pr <= msr_pr; sv_i <= iu_i; end
          else if (msr_ir) sv_v <= 1'b0;
`ifdef VE_BREAK
          iu_v <= 1'b1; iu_pg <= exc_tgt_q[29:10]; iu_t <= 1'b0;
`else
          iu_v <= 1'b1; iu_pg <= exc_tgt_q[29:10]; iu_pa <= exc_tgt_q[29:10]; iu_t <= 1'b0; iu_i <= 1'b0;      // (an exception's entry is supervisor state)
`endif
        end else if (wb_x == 2'd2 && sv_v && srr1_q[5] && sv_pg == exc_tgt_q[29:10] && sv_pr == srr1_q[14]) begin      // (v56) for the state returned to
          iu_v <= 1'b1; iu_pg <= sv_pg; iu_pa <= sv_pa; iu_t <= sv_pr; iu_i <= sv_i;
        end else iu_v <= 1'b0;
        if (wb_x == 2'd3) sv_v <= 1'b0;         // mtmsr, or a write to the MMU in translated code
      end
`ifndef SV_BREAK
      if (cw_tli || cw_tie || cw_sr || (cw_bat && !cw_bn[3])) sv_v <= 1'b0;
`endif
`endif                                         //     // the MMU's contents changed: the entry goes, a lookup starts again
`endif
      if (flush) begin ix_busy <= 1'b0; fr_xf <= 1'b0; xf_stall_q <= 1'b0; xfs_q <= 1'b0; end
`ifdef VERILATOR
`ifndef XFS_BREAK
      if (xfs_q != (xf_stall_q || (f1_v && f1_xf))) $fatal(1, "the fetch stall's one register differs");
`endif
`endif
      f1_v <= f_do; f1_pc <= im_ra;
`ifdef IMU_BREAK
      imu_q <= imru[im_ra[10:3]];      // (planted: the MRU's write at this edge not taken over)
`else
      // (v84) qn / fr_c0 / exc_q -> the fetch enable and the go -> the address -> the MLAB -> imu_q was the pipeline's
      // worst path with the FP islands on one seed (-0.636) and fails in six fits of 21 (NOTES 175, 184): the address
      // was chosen first and read after. Now the three reads and the three write compares are from registers, and
      // the flush and the go choose among finished values.
      imu_q <= flush ? imu_vf : fr_gm ? imu_vr : imu_vp;
`endif
      f1_fw <= !flush && fr_go && (fr_fw || fr_uc); f1_fway <= fr_way; f1_uc <= !flush && fr_go && fr_uc; f1_xf <= !flush && fr_go && fr_xf; f1_ijw <= inj_ipw; f1_ijm <= inj_imiss;
      f1_bt <= bt_t[4]; f1_btt <= bt_q[29:0];      // (v62) the take from its own copy of the groups
      // a word of the line being filled that has not been written before this edge
      // (v32) ... made for each of the three addresses ahead of the choice between them (fr_q -> f1_nf was -0.80)
      f1_nf <= flush ? nf_ft : fr_go ? nf_fr : nf_pc;
`ifdef VERILATOR
      if ((flush ? nf_ft : fr_go ? nf_fr : nf_pc) != (fl_act && im_ra[10:3] == {fl_e, fl_set} && !fl_v[im_ra[2:0]])) $fatal(1, "the fill's not-written flag, made three ways, differs");
      if (ft_inc != flush_tgt + 30'd1 || fr_inc != fr_pc + 30'd1 || pc_inc != pc_q + 30'd1) $fatal(1, "an incremented pc differs");
`endif
      f2_v <= f1_v && !flush && !fr_q && !f2_bad && !f2_soft && !f2_btw && !f3_bw;
      f3_v <= f2_v && !flush && !f2_bad && !f3_bw;
      f3_bt <= f2_v && !f2_bad && f2_bt && !f2_btw && !f2_xf; f3_btt <= f2_btt;
      if (flush || fr_go) begin fr_q <= 1'b0; fr_uc <= 1'b0; end
      else if (f3_bw) begin fr_q <= 1'b1; fr_fw <= 1'b0; fr_w <= 1'b0; fr_cnt <= 4'd0; fr_c0 <= 1'b1; end
      else if (f2_bad) begin
        fr_q <= 1'b1; fr_way <= f2_fill ? vic_q : f2_hw;      // (cpu-func) a single word's refetch: from the way it is written in
        fr_w  <= !f2_pgm && (f2_nf || !f2_any || f2_ucn);
        fr_fw <= !f2_pgm && !f2_nf && f2_any && !f2_ijm && !f2_ucn;
        fr_uc <= f2_fill && f2_ucn;
        // (v32) the bench's injected wait is loaded by the injection alone (it was behind the ways' hit: F2's tag groups -> fr_cnt)
        fr_cnt <= f2_ijm ? inj_n : 4'd0; fr_c0 <= !f2_ijm || inj_n == 4'd0;
        if (f2_pgm) begin ix_busy <= 1'b1; ix_st <= 2'd1; il_pg <= f2_pc[29:10]; end      // (il_pg already holds this page: see below)
      end else if (f2_soft || f2_btw) begin fr_q <= 1'b1; fr_fw <= 1'b0; fr_w <= 1'b0; fr_cnt <= 4'd0; fr_c0 <= 1'b1; end
`ifdef C0_BREAK
      else if (fr_q && !fr_c0) begin fr_cnt <= fr_cnt - 4'd1; fr_c0 <= fr_cnt == 4'd2; end
`else
      else if (fr_q && !fr_c0) begin fr_cnt <= fr_cnt - 4'd1; fr_c0 <= fr_cnt == 4'd1; end
`endif
      // (v22) the redirect's pc is loaded without waiting for which event it is: F3's wrong BTB target always; otherwise,
      // while no redirect is pending, F2's own pc if its word is not good, else F2's target. With nothing pending and no
      // event the value is not read. (No F2 event happens while a redirect waits: checked below.)
      if (f3_bw) fr_pc <= d.tgt;
`ifdef FRP_BREAK
      else fr_pc <= f2_bad ? f2_pc : f2_tgt;
`else
      else if (!fr_q) fr_pc <= f2_bad ? f2_pc : f2_tgt;
`endif
      // fr_rdy_q for the next cycle: no wait, or no fill left, or the word written by then
      begin
        logic act_n; logic [29:0] p; logic w;
        act_n = fl_act && !(fw_we && fw_last);
        p = f2_bad ? f2_pc : fr_pc; w = f2_bad ? (!f2_pgm && (f2_nf || !f2_any || f2_ucn)) : fr_w;
        // (v28) the same value with the ways' "any hit" as the last select: F2's own word's and the pending
        // redirect's readiness are each made without it (f2_ph -> fr_rdy_q was 7 levels, the worst of probeZ26 seed 2)
        begin
          logic r_new, r_old, rb, ro, rdy_bad;
          r_new = !act_n || (f2_pc[10:3] == {fl_e, fl_set} && (fl_v[f2_pc[2:0]] || (fw_we && fw_a[2:0] == f2_pc[2:0])));
          r_old = !fr_w || !act_n || (fr_pc[10:3] == {fl_e, fl_set} && (fl_v[fr_pc[2:0]] || (fw_we && fw_a[2:0] == fr_pc[2:0])));
`ifdef RDY_BREAK
          rdy_bad = f2_pgm || (f2_nf ? r_new : (f2_any ? 1'b1 : r_new));
`else
          rdy_bad = f2_pgm || (f2_nf ? r_new : ((f2_any && !f2_ucn) ? 1'b1 : (fl_act && r_new)));
`endif
          rb = !w || (!(f2_bad && f2_fill) && (!act_n || (p[10:3] == {fl_e, fl_set} && (fl_v[p[2:0]] || (fw_we && fw_a[2:0] == p[2:0])))));
          ro = f2_bad ? rdy_bad : r_old;
          if (f3_bw || (!f2_bad && (f2_soft || f2_btw) && !fr_q)) fr_rdy_q <= 1'b1;
          else fr_rdy_q <= ro;
`ifdef VERILATOR
`ifndef RDY_NOCHK
          if (!rst && rb != ro) $fatal(1, "the redirect's readiness, restructured, differs");
`endif
`endif
        end
      end
      // the BTB's write: a branch the BTB did not turn gets an entry; one it turned wrongly loses it
      // (F3's correction through a register of its own: the compare is not in front of the write's fields)
      b3_q <= f3_bw && !flush; b3_a <= d.pc[7:0] - 8'd1; b3_d <= {1'b1, d.pc[15:8], d.tgt};
      if (b3_q) begin bw_v <= 1'b1; bw_a <= b3_a; bw_d <= b3_d; end
      else begin bw_v <= ((f2_soft && !f2_ret) || f2_btw) && !flush;      // (v74) a return gets no entry; one the BTB turned loses it (f2_btw)
        bw_a <= f2_pc[7:0] - 8'd1; bw_d <= {f2_soft, f2_pc[15:8], f2_tgt ^ {27'd0, BTINJ && inj_ipw, 2'd0}}; end
      // the fill
      if (f2_fill) begin
        fl_b <= f_pg_q == 20'd1;
        fl_act <= 1'b1; fl_set <= f2_pc[9:3]; fl_e <= f2_pc[10]; fl_way <= vic_q; fl_ptr <= f2_pc[2:0]; fl_n <= f2_ucn ? 4'd7 : 4'd0; fl_v <= '0; fl_ph <= 1'b0;
        fl_dly <= 4'd6 + {1'b0, inj_n[2:0]}; vic_q <= vic_q + 2'd1;
      end else if (BUS) begin
        // (cpu-func) the words as the memory port gives them, critical word first: each into the write registers as it comes
        if (fl_act && im_rvalid && !fl_n[3]) begin fl_ptr <= fl_ptr + 3'd1; fl_n <= fl_n + 4'd1; end
      end else if (fl_act) begin
        if (fl_dly != 4'd0) fl_dly <= fl_dly - 4'd1;
        else begin
          fl_ph <= !fl_ph;
          if (fl_ph && !fl_n[3]) begin fl_ptr <= fl_ptr + 3'd1; fl_n <= fl_n + 4'd1; end
        end
      end
    end
    // (cpu-func) the fill's line read: asked for as F2 starts the fill, at the critical word's physical address, held until
    // the port's acknowledge
    if (rst || !BUS) im_req <= 1'b0;
    else if (f2_fill) begin im_req <= 1'b1; im_cmd <= f2_ucn ? MC_RD : MC_LINE_RD; im_addr <= {f_pg_q, f2_pc[9:0], 2'b00}; end
    else if (im_ack) im_req <= 1'b0;
    // the write registers
    if (BUS) begin
      xw_we <= !rst && fl_act && im_rvalid && !fl_n[3]; xw_last <= fl_n == 4'd7; xw_way <= fl_way; xw_a <= {fl_e, fl_set, fl_ptr};
    end else begin
      xw_we <= !rst && fl_act && fl_dly == 4'd0 && fl_ph && !fl_n[3]; xw_last <= fl_n == 4'd7; xw_way <= fl_way; xw_a <= {fl_e, fl_set, fl_ptr};
    end
    fw_we <= !rst && xw_we; fw_last <= xw_last; fw_way <= xw_way; fw_a <= xw_a;      // (v35) a stage behind, with the data register

`ifdef PU_BREAK2
    fw_d <= {pd2.ua, pd2.ub ^ (bm_r[31:26] == 6'd31 && bm_r[10:1] == 10'd266), pd2.us, pbr(bm_r), psa(bm_r), bm_r};
`else
    fw_d <= {pd2.ua, pd2.ub, pd2.us, pbr(bm_r), psa(bm_r), bm_r};
`endif

    if (fw_we) begin fl_v[fw_a[2:0]] <= 1'b1; if (fw_last) fl_act <= 1'b0; end
    // (v36) the fill's tag before the bench's: with the bench's write first, a fill that started in the same cycle lost its
    // tag and left its words under the victim's old one (harmless while every page read the same; with two images it
    // gave a handler's line the other image's words)
`ifdef TW_BREAK
    tw_we <= (tg_we && tg_i) || f2_fill || ic_any; tw_all <= !f2_fill && ic_any; tw_way <= (tg_we && tg_i) ? tg_way : vic_q;
    tw_set <= (tg_we && tg_i) ? tg_set : f2_fill ? f2_pc[10:3] : ic_ws; tw_d <= (tg_we && tg_i) ? tg_d : f2_fill ? f_pg_q : INVT;
`else
    // (v50) ... and icbi's write between them: the fill's first, then icbi's (a bench write in that cycle is dropped)
`ifdef ICB_BREAK
    tw_we <= (tg_we && tg_i) || f2_fill || ic_any; tw_all <= 1'b0; tw_way <= f2_fill ? vic_q : tg_way;      // (planted: icbi clears one way)
`else
    tw_we <= (tg_we && tg_i) || f2_fill || ic_any; tw_all <= !f2_fill && ic_any; tw_way <= f2_fill ? vic_q : tg_way;
`endif
    tw_set <= f2_fill ? f2_pc[10:3] : ic_any ? ic_ws : tg_set; tw_d <= f2_fill ? (f2_ucn ? INVT : f_pg_q) : ic_any ? INVT : tg_d;      // (cpu-func) a single word's line stays invalid
`endif
    // (cpu-func) BUS: the tags swept, a set's four a cycle (256 cycles) after reset and at HID0[ICFI]; nothing is fetched
    // meanwhile. A fill's tag write in the sweep's first cycles is lost: its line stays invalid and is fetched again.
    if (!BUS) isw_act <= 1'b0;
    else if (rst || icfi_go) begin isw_act <= 1'b1; isw_n <= 8'd0; end
    else if (isw_act) begin tw_we <= 1'b1; tw_all <= 1'b1; tw_set <= isw_n; tw_d <= INVT; isw_n <= isw_n + 8'd1; if (isw_n == 8'd255) isw_act <= 1'b0; end
    if (f2_fill) imru[f2_pc[10:3]] <= vic_q;
    else if (f2_bad && !f2_pgm && !f2_nf && f2_any) imru[f2_pc[10:3]] <= f2_hw;
    if (f2_fill) imru_r[f2_pc[10:3]] <= vic_q;
    else if (f2_bad && !f2_pgm && !f2_nf && f2_any) imru_r[f2_pc[10:3]] <= f2_hw;
`ifdef IMF_BREAK
    if (f2_fill) imru_f[f2_pc[10:3]] <= vic_q;      // (planted: the flush's copy not written on a way's correction)
`else
    if (f2_fill) imru_f[f2_pc[10:3]] <= vic_q;
    else if (f2_bad && !f2_pgm && !f2_nf && f2_any) imru_f[f2_pc[10:3]] <= f2_hw;
`endif
    f2_k <= kd6(iq_w[ipw][31:0]);      // (v62) d.imm's kind with the word
    f2_w <= iq_w[ipw][31:0]; f2_sA <= iq_w[ipw][32]; f2_dA <= iq_w[ipw][32]; f2_pb <= iq_w[ipw][36:33]; f2_pu <= iq_w[ipw][39:37]; f2_pc <= f1_pc;
    f2_h7 <= f1_h7; f2_ph <= f1_h7[ipw]; f2_dv <= idir_q; f2_ijm <= f1_ijm; f2_nf <= f1_nf; f2_bt <= f1_bt; f2_btt <= f1_btt;
`ifdef IMMU_BREAK3
    f2_xf <= f1_xf; f2_pgok <= iu_v;
`else
    f2_xf <= f1_xf; f2_pgok <= iu_v && iu_pg == f1_pc[29:10]; f2_ucw <= f1_uc;
`endif
  end

  // F2: predecode and the program-order distances
  // (cpu-func, FP) the FP instructions as today's core decodes them (ppc_decode.sv fp_arith, the FP loads and stores), on top
  // of the word's default fields (rd frD / frS, ra frA / rA, rb frB / rB, imm the displacement or frC in [10:6], crf crfD,
  // bo / bi mtfsf's FM, mcrfs's crfS). A double's access is two word steps (fdw; the second at EA + 4, p4); an update form
  // a step more (crk 1: rA = EA). Compares, mcrfs and the Rc = 1 moves and FPSCR instructions write their CR field in EX as
  // a compare does (cmp; crf 1 for Rc); an arithmetic op with Rc = 1 has frc (CR1 as it retires, after its result).
  // (c7) cf_fpx's k_rd, k_fpr, k_fsy, the compare, k_unit, the divider and k_cvt's two parts, for an FP uop
  function automatic logic [9:0] fzd_of(input uop_t u);
    logic [2:0] r; logic [3:0] o; logic un, fpr, fsy, cmp;
    o = u.fk[3:0];
    if (u.ld) r = 3'b000;
    else if (u.st) r = 3'b100;
    else case (u.fk[5:4])
      2'd0: case (fma_op_t'(o))
              FMA_ADD, FMA_SUB: r = 3'b110;
              FMA_MUL:          r = 3'b101;
              FMA_MADD, FMA_MSUB, FMA_NMADD, FMA_NMSUB: r = 3'b111;
              default:          r = 3'b010;
            endcase
      2'd1: r = o[1:0] == 2'(DIV_DIV) ? 3'b110 : 3'b010;
      2'd2: case (misc_op_t'(o[2:0]))
              MSC_FCMPU, MSC_FCMPO: r = 3'b110;
              MSC_FSEL:             r = 3'b111;
              MSC_MFFS:             r = 3'b000;
              default:              r = 3'b010;
            endcase
      default: r = fs_op_t'(o[2:0]) == FS_MTFSF ? 3'b010 : 3'b000;
    endcase
    cmp = !u.ld && !u.st && u.fk[5:4] == 2'd2 && (o[2:0] == 3'(MSC_FCMPU) || o[2:0] == 3'(MSC_FCMPO));
    fpr = !u.st && (u.ld || u.fk[5:4] != 2'd3) && !cmp;
    fsy = !u.ld && !u.st && (u.fk[5:4] == 2'd3 || (u.fk[5:4] == 2'd2 && (o[2:0] == 3'(MSC_MFFS) || u.frc)));
    un  = !u.ld && !u.st && !u.fk[5];
    fzd_of = {r, fpr, fsy, cmp, un, un && u.fk[4], un && !u.fk[4] && (fma_op_t'(o) == FMA_CTIW || fma_op_t'(o) == FMA_CTIWZ),
              un && !u.fk[4] && fma_op_t'(o) == FMA_RSP};
  endfunction
  function automatic uop_t fpdec(input logic [31:0] w, input uop_t u0);
    uop_t u; logic [5:0] op; logic [9:0] xo; logic [4:0] x5; logic ok;
    u = u0; op = w[31:26]; xo = w[10:1]; x5 = w[5:1]; ok = 1'b1;
    u.fp = 1'b1;
    if (op[5:3] == 3'b110) begin                     // 48-55: lfs lfsu lfd lfdu stfs stfsu stfd stfdu
      u.ua = w[20:16] != 5'd0; u.uimm = 1'b1; u.sz = 2'd2; u.ld = !op[2]; u.st = op[2]; u.fsg = !op[1]; u.fdw = op[1];
      u.crk = {1'b0, op[0]}; u.more = op[0] || op[1]; u.cls = 2'd2; u.fac = {2'b00, w[26], w[30:27]};
    end else if (op == 6'd31) begin                  // the X forms
      u.ua = w[20:16] != 5'd0; u.ub = 1'b1; u.sz = 2'd2; u.cls = 2'd2; u.fac = {w[2:1], w[6], w[10:7]};
      u.ld = xo == 10'd535 || xo == 10'd567 || xo == 10'd599 || xo == 10'd631; u.st = !u.ld;
      u.fsg = xo == 10'd535 || xo == 10'd567 || xo == 10'd663 || xo == 10'd695;
      u.fdw = xo == 10'd599 || xo == 10'd631 || xo == 10'd727 || xo == 10'd759;
      u.crk = {1'b0, xo == 10'd567 || xo == 10'd631 || xo == 10'd695 || xo == 10'd759}; u.more = u.crk[0] || u.fdw;
    end else begin                                   // 59, 63: arithmetic and the rest
      u.fsg = op == 6'd59; u.frc = w[0];
      case (x5)
        5'd18: u.fk = {2'd1, 4'(DIV_DIV)};
        5'd20: u.fk = {2'd0, 4'(FMA_SUB)};   5'd21: u.fk = {2'd0, 4'(FMA_ADD)};   5'd25: u.fk = {2'd0, 4'(FMA_MUL)};
        5'd28: u.fk = {2'd0, 4'(FMA_MSUB)};  5'd29: u.fk = {2'd0, 4'(FMA_MADD)};  5'd30: u.fk = {2'd0, 4'(FMA_NMSUB)}; 5'd31: u.fk = {2'd0, 4'(FMA_NMADD)};
        5'd24: if (op == 6'd59) u.fk = {2'd1, 4'(DIV_RES)}; else ok = 1'b0;                          // fres
        5'd26: if (op == 6'd63) u.fk = {2'd0, 4'(FMA_RSQRTE)}; else ok = 1'b0;                       // frsqrte
        5'd23: if (op == 6'd63) begin u.fk = {2'd2, 4'(MSC_FSEL)}; u.cmp = w[0]; if (w[0]) u.crf = 3'd1; end else ok = 1'b0;   // fsel
        default: if (op == 6'd59) ok = 1'b0;
                 else case (xo)
                   10'd12:  u.fk = {2'd0, 4'(FMA_RSP)};
                   10'd14:  u.fk = {2'd0, 4'(FMA_CTIW)};
                   10'd15:  u.fk = {2'd0, 4'(FMA_CTIWZ)};
                   10'd0, 10'd32: begin u.fk = {2'd2, 4'(xo[5] ? MSC_FCMPO : MSC_FCMPU)}; u.cmp = 1'b1; u.frc = 1'b0; end
                   10'd40, 10'd72, 10'd136, 10'd264: begin
                     u.fk = {2'd2, 4'(xo == 10'd40 ? MSC_FNEG : xo == 10'd72 ? MSC_FMR : xo == 10'd136 ? MSC_FNABS : MSC_FABS)};
                     u.cmp = w[0]; if (w[0]) u.crf = 3'd1; end
                   10'd583: begin u.fk = {2'd2, 4'(MSC_MFFS)}; u.cmp = w[0]; if (w[0]) u.crf = 3'd1; end
                   10'd711: begin u.fk = {2'd3, 4'(FS_MTFSF)};  u.cmp = w[0]; if (w[0]) u.crf = 3'd1; end
                   10'd134: begin u.fk = {2'd3, 4'(FS_MTFSFI)}; u.cmp = w[0]; if (w[0]) u.crf = 3'd1; end
                   10'd70:  begin u.fk = {2'd3, 4'(FS_MTFSB0)}; u.cmp = w[0]; if (w[0]) u.crf = 3'd1; end
                   10'd38:  begin u.fk = {2'd3, 4'(FS_MTFSB1)}; u.cmp = w[0]; if (w[0]) u.crf = 3'd1; end
                   10'd64:  begin u.fk = {2'd3, 4'(FS_MCRFS)};  u.cmp = 1'b1; u.frc = 1'b0; end
                   default: ok = 1'b0;
                 endcase
      endcase
    end
    u.frt = 5'd0;
    if (!u.ld && !u.st && u.fk[5:4] == 2'd0)
      case (fma_op_t'(u.fk[3:0]))
        FMA_RSQRTE:                               u.frt = 5'b10000;
        FMA_ADD, FMA_SUB:                         u.frt = 5'b01110;
        FMA_MUL:                                  u.frt = 5'b01101;
        FMA_MADD, FMA_MSUB, FMA_NMADD, FMA_NMSUB: u.frt = 5'b01111;
        default:                                  u.frt = 5'b00000;
      endcase
    u.fzd = fzd_of(u);
    if (!ok) begin u = u0; u.ill = 1'b1; end
    fpdec = u;
  endfunction
  function automatic logic [31:0] maskf(input logic [4:0] mb, input logic [4:0] me);
    logic [31:0] a, b;
    a = 32'hFFFF_FFFF >> mb; b = 32'hFFFF_FFFF << (5'd31 - me);
    maskf = mb <= me ? (a & b) : (a | b);
  endfunction
  // (v83) the SPR number's two classes held in shape: "a register mfspr reads through the SPR path" and "one mtspr
  // writes through it". As written in the decode they are the whole SPR index (sprx: eighteen constants and the BAT
  // range, its default 7) compared with 7 afterwards; with the FP units in the design the synthesis formed that as a
  // chain eleven cells deep (three compares, three levels of "none of the constants", three more compares, the
  // selects) where it is seven without them, and it was the pipeline's worst path in seven island fits of fifteen
  // (NOTES 183). Here each class is the SPR number's two halves against their sets, one LUT a term, kept: two levels
  // from F2's word. The index itself (d.sprn) is still sprx; these two bits no longer wait for it.
  wire  [4:0]  f2_sh = f2_w[20:16], f2_sl = f2_w[15:11];      // {spr[4:0], spr[9:5]} as the word has it: sprx's f[9:5], f[4:0]
  (* keep = 1 *) wire f2_l0 = f2_sl == 5'h00, f2_l8 = f2_sl == 5'h08, f2_lE = f2_sl == 5'h1E, f2_lB = f2_sl == 5'h10;
  (* keep = 1 *) wire f2_h0 = f2_sh == 5'h1A || f2_sh == 5'h1B || f2_sh == 5'h19 || f2_sh == 5'h12 || f2_sh == 5'h13 || f2_sh == 5'h16;      // 340 360 320 240 260 2C0
`ifdef SRD_BREAK
  (* keep = 1 *) wire f2_h1 = 1'b0;      // (planted: XER's number, 020, left out of the class)
`else
  (* keep = 1 *) wire f2_h1 = f2_sh == 5'h01;                                                                                                // 020
`endif
  (* keep = 1 *) wire f2_h8 = f2_sh[4:2] == 3'b100;                                                                                          // 208 228 248 268
  (* keep = 1 *) wire f2_hE = f2_sh == 5'h10 || f2_sh == 5'h11 || f2_sh == 5'h14 || f2_sh == 5'h15 || f2_sh == 5'h16;                        // 21E 23E 29E 2BE 2DE
  (* keep = 1 *) wire f2_hD = f2_sh == 5'h12 || f2_sh == 5'h13;                                                                              // 25E 27E (DMISS, DCMP: read, not written)
  (* keep = 1 *) wire f2_srd = (f2_l0 && (f2_h0 || f2_h1)) || (f2_l8 && f2_h8) || (f2_lE && (f2_hE || f2_hD));
  (* keep = 1 *) wire f2_spw = (f2_l0 && f2_h0) || (f2_l8 && f2_h8) || (f2_lE && f2_hE) || (f2_lB && f2_sh[4]);
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst) begin
    logic [5:0] sx; sx = sprx(f2_w[20:11]);
    if (sx >= 6'd37 && sx <= 6'd43) sx = 6'd7;      // (cpu-func) v89c's index: group D's numbers were not there
    if (!BUS && f2_srd != (sx != 6'd7 && !sx[4])) $fatal(1, "the kept class of a read SPR differs from the index's for %h", f2_w[20:11]);
    if (!BUS && f2_spw != (sx != 6'd7 && sx != 6'd10 && sx != 6'd11 && f2_w[20:11] != 10'h020)) $fatal(1, "the kept class of a written SPR differs from the index's for %h", f2_w[20:11]);
  end
`endif
  wire         f2_pred = (f2_pb[3] && !f2_pb[2]) || (!f2_pb[3] && f2_pb[2] && (f2_pb[1] || (f2_pb[0] ^ f2_dv[1])));
  // (v74) H2: a return (a bclr always taken) is sent to the return stack's top from F2, as a predicted-taken branch is
  // sent to its target; EX checks the address against LR. A branch with LK pushes the address after it.
`ifdef RSOFF
  wire         f2_ret = 1'b0;
`else
  wire         f2_ret = f2_pb[3] && f2_pb[2] && !f2_pb[1];
`endif
  wire         f2_lkb = (f2_pb[3] || f2_pb[2]) && f2_w[0];
  (* ramstyle = "MLAB, no_rw_check" *) logic [29:0] rsm [0:RSN-1];
  logic [RSW-1:0] f_sp;
  wire  [29:0] rs_mm = rsm[f_sp];
  // (v78) a call in F3 has not pushed yet: its return address is taken from F3's own register (a routine that starts
  // with blr, reached through a call the BTB turned: the nested loop of the latency bench read the stack a cycle early)
`ifdef RSF_OFF
  wire  [29:0] rs_rd = rs_mm;
`else
  wire  [29:0] rs_rd = (f3_v && d.lk) ? d.imm[31:2] : rs_mm;
`endif
  // (v49) the classes of multiply (late, from M2) and divide (from WB)
  // (c3) MC3: the multiply a cycle later (the decided cycle, cpu-rebuild PLAN 2026-12-01; v71m's form): EX loads each DSP
  // block's own input registers, M1 is the multiply inside the blocks, M2 the sum and the word into WB's register; the
  // class is 3 (from WB) and a record / OE form's CR0 and OV are made in WB, as a divide's
`ifdef MC2
  localparam bit MC3 = 1'b0;
`else
  localparam bit MC3 = BUS;
`endif
`ifdef MCL_BREAK
  localparam logic [1:0] MCLS = 2'd1;      // (planted: a multiply's product taken from M1)
`else
`ifdef MC3C_BREAK
  localparam logic [1:0] MCLS = 2'd2;      // (planted: the multiply a cycle later in its blocks, its class left at M2's)
`else
  localparam logic [1:0] MCLS = MC3 ? 2'd3 : 2'd2;      // (c3, MC3) from WB
`endif
`endif
`ifdef DCL_BREAK
  localparam logic [1:0] DCLS = 2'd2;      // (planted: a quotient taken from M2)
`else
  localparam logic [1:0] DCLS = 2'd3;
`endif
  // (cpu-func) BUS builds: b / bc with AA = 1 (ba, bla, bca, bcla) go to the displacement itself (the Model 3 games' TLB-miss
  // vectors are ba to their handlers); v89c took every displacement from the branch's address
  wire         f2_aa   = BUS && (f2_pb[3] ^ f2_pb[2]) && f2_w[1];
  wire  [29:0] f2_bas  = f2_aa ? 30'd0 : f2_pc;
  wire  [29:0] f2_btgt = f2_bas + (f2_pb[3] ? {{6{f2_w[25]}}, f2_w[25:2]} : {{16{f2_w[15]}}, f2_w[15:2]});
  // (v59) d.we and d.imm each as a flat function of the word, beside the case (whose values are kept for the check):
  // the case's priority took 7 LUTs to d.we and d.imm (probeZ57 s1 +0.004, probeZ58 s2 f2_w -> d.imm -0.34 on 12
  // endpoints). d.we: the opcode's set (one LUT), op 31's XO set, nothing for the exception's carrier; no opcode that
  // writes rD is ever illegal. d.imm: its kind (shifted, unsigned, the rotate's mask, srawi's mask, the link value,
  // addze's 0 / -1, else signed) one-hot, then an AND-OR of the candidates.
  logic        dwe_f, dwe_c;
  logic [31:0] dimm_f, dimm_c;
  always_comb begin
    logic [5:0] op; logic [9:0] xo; logic o31, k_sh, k_u, k_mk, k_ms, k_br, k_ze, k_s;
    op = f2_w[31:26]; xo = f2_w[10:1]; o31 = op == 6'd31;
    unique case (op)
      6'd7, 6'd8, 6'd12, 6'd13, 6'd14, 6'd15, 6'd20, 6'd21, 6'd23, 6'd24, 6'd25, 6'd26, 6'd27, 6'd28, 6'd29,
`ifdef DWE_BREAK
      6'd32, 6'd33, 6'd34, 6'd35, 6'd40, 6'd41, 6'd42, 6'd43: dwe_f = 1'b1;                    // (planted: lmw left out)
`else
      6'd32, 6'd33, 6'd34, 6'd35, 6'd40, 6'd41, 6'd42, 6'd43, 6'd46: dwe_f = 1'b1;
`endif
      default: dwe_f = 1'b0;
    endcase
    if (o31) unique case (xo)
      10'd266, 10'd778, 10'd40, 10'd552, 10'd10, 10'd522, 10'd8, 10'd520, 10'd138, 10'd650, 10'd136, 10'd648, 10'd104, 10'd616,
      10'd28, 10'd60, 10'd444, 10'd412, 10'd316, 10'd124, 10'd476, 10'd284, 10'd24, 10'd536, 10'd792, 10'd824, 10'd26, 10'd954,
      10'd922, 10'd235, 10'd747, 10'd75, 10'd587, 10'd11, 10'd523, 10'd491, 10'd1003, 10'd459, 10'd971, 10'd23, 10'd534, 10'd790,
      10'd20, 10'd55, 10'd87, 10'd119, 10'd279, 10'd311, 10'd343, 10'd375, 10'd202, 10'd234, 10'd200, 10'd232, 10'd714, 10'd746,
      10'd712, 10'd744, 10'd19, 10'd339, 10'd83, 10'd595, 10'd659, 10'd371: dwe_f = 1'b1;      // (cpu-func) mfsr, mfsrin, mftb
      default: dwe_f = 1'b0;
    endcase
    if (f2_xf) dwe_f = 1'b0;
    {k_ze, k_br, k_ms, k_mk, k_u, k_sh} = f2_k;      // (v62) the kinds from F2's register (made with the word)
    k_s  = !(k_sh || k_u || k_mk || k_ms || k_br || k_ze);
    dimm_f = ({32{k_sh}} & {f2_w[15:0], 16'd0}) | ({32{k_u}} & {16'd0, f2_w[15:0]}) | ({32{k_mk}} & maskf(f2_w[10:6], f2_w[5:1])) |
             ({32{k_ms}} & maskf(f2_w[15:11], 5'd31)) | ({32{k_br}} & {f2_pc + 30'd1, 2'b00}) | ({32{k_s}} & {{16{f2_w[15]}}, f2_w[15:0]}) |
`ifdef ME_BREAK
             32'd0;
`elsif DIM_BREAK
             ({32{k_ze}} & {32{xo[8:0] == 9'd234 || xo[8:0] == 9'd232}}) ^ ({32{k_br}} & 32'd4);        // (planted: the link value a word off)
`else
             ({32{k_ze}} & {32{xo[8:0] == 9'd234 || xo[8:0] == 9'd232}});
`endif
    if (f2_xf) dimm_f = 32'd0;
  end
  always_comb begin
    logic [5:0] op; logic [9:0] xo; logic [4:0] fd, fa, fb; logic [31:0] simm, uimm;
    op = f2_w[31:26]; xo = f2_w[10:1]; fd = f2_w[25:21]; fa = f2_w[20:16]; fb = f2_w[15:11];
    simm = {{16{f2_w[15]}}, f2_w[15:0]}; uimm = {16'd0, f2_w[15:0]};
    d2 = '0; d2.pc = f2_pc; d2.rd = f2_dA ? fa : fd; d2.ra = f2_sA ? fd : fa; d2.rb = fb; d2.rs = f2_sA ? fa : fd;
    d2.imm = simm; d2.bo = fd; d2.bi = fa; d2.crf = fd[4:2]; d2.sh = fb;
    unique case (op)
      6'd14, 6'd15: begin d2.we = 1; d2.ua = fa != 0; d2.uimm = 1; d2.g_add = 1; d2.imm = op == 6'd15 ? {f2_w[15:0], 16'd0} : simm; end
      6'd12: begin d2.we = 1; d2.ua = 1; d2.uimm = 1; d2.g_add = 1; d2.ca_we = 1; end
      6'd7:  begin d2.we = 1; d2.ua = 1; d2.uimm = 1; d2.md = 2'd1; d2.cls = MCLS; end      // (v49) mulli: the low word, late
      6'd8:  begin d2.we = 1; d2.ua = 1; d2.uimm = 1; d2.g_add = 1; d2.ca_we = 1; d2.inv_x = 1; d2.cin = 2'd1; end
      6'd10, 6'd11: begin d2.ua = 1; d2.uimm = 1; d2.cmp = 1; d2.cmps = op == 6'd11; d2.imm = op == 6'd11 ? simm : uimm; end
      6'd24, 6'd25, 6'd26, 6'd27, 6'd28, 6'd29: begin
        d2.we = 1; d2.ua = 1; d2.uimm = 1; d2.imm = op[0] ? {f2_w[15:0], 16'd0} : uimm;
        d2.tt = op[2] ? 4'b1000 : op[1] ? 4'b0110 : 4'b1110; d2.rc = op[2];
      end
      6'd21: begin d2.we = 1; d2.ua = 1; d2.rot = 1; d2.imm = maskf(f2_w[10:6], f2_w[5:1]); d2.rc = f2_w[0]; d2.cls = ROTF ? 2'd0 : 2'd1; end
      6'd20: begin d2.we = 1; d2.ua = 1; d2.us = 1; d2.rot = 1; d2.ins = 1; d2.imm = maskf(f2_w[10:6], f2_w[5:1]); d2.rc = f2_w[0]; d2.cls = ROTF ? 2'd0 : 2'd1; end
      6'd23: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.rot = 1; d2.imm = maskf(f2_w[10:6], f2_w[5:1]); d2.rc = f2_w[0]; d2.cls = ROTF ? 2'd0 : 2'd1; end      // (v47) rlwnm: the amount is rB's low five bits
      6'd32, 6'd34, 6'd40, 6'd42: begin
        d2.we = 1; d2.ua = fa != 0; d2.uimm = 1; d2.ld = 1; d2.cls = 2'd2;
        d2.sz = op == 6'd32 ? 2'd2 : op == 6'd34 ? 2'd0 : 2'd1; d2.sx = op == 6'd42;
        if (op == 6'd42) d2.cls = 2'd3;      // (v31, option 2) a sign-extending load's result a stage later: from WB
      end
      6'd36, 6'd38, 6'd44: begin
        d2.ua = fa != 0; d2.uimm = 1; d2.us = 1; d2.st = 1; d2.sz = op == 6'd36 ? 2'd2 : op == 6'd38 ? 2'd0 : 2'd1;
      end
      6'd33, 6'd35, 6'd41, 6'd43: begin                   // (v38) lwzu, lbzu, lhzu, lhau: the access, then rA = EA as a second uop
        d2.we = 1; d2.ua = fa != 0; d2.uimm = 1; d2.ld = 1; d2.cls = op == 6'd43 ? 2'd3 : 2'd2;
        d2.sz = op == 6'd33 ? 2'd2 : op == 6'd35 ? 2'd0 : 2'd1; d2.sx = op == 6'd43; d2.crk = 2'd1; d2.more = 1;
      end
      6'd37, 6'd39, 6'd45: begin                          // (v38) stwu, stbu, sthu
        d2.ua = fa != 0; d2.uimm = 1; d2.us = 1; d2.st = 1; d2.sz = op == 6'd37 ? 2'd2 : op == 6'd39 ? 2'd0 : 2'd1; d2.crk = 2'd1; d2.more = 1;
      end
      6'd46: begin d2.we = 1; d2.ua = fa != 0; d2.uimm = 1; d2.ld = 1; d2.cls = 2'd2; d2.sz = 2'd2; d2.crk = 2'd2; d2.more = fd != 5'd31; end   // (v38) lmw: a word a uop
      6'd47: begin d2.ua = fa != 0; d2.uimm = 1; d2.us = 1; d2.st = 1; d2.sz = 2'd2; d2.crk = 2'd3; d2.more = fd != 5'd31; end                  // (v38) stmw
`ifdef ADDICR_BREAK
      6'd13: begin d2.we = 1; d2.ua = 1; d2.uimm = 1; d2.g_add = 1; d2.ca_we = 1; end
`else
      6'd13: begin d2.we = 1; d2.ua = 1; d2.uimm = 1; d2.g_add = 1; d2.ca_we = 1; d2.rc = 1; end      // (v39) addic.
`endif
      6'd17: d2.sc = 1;                                   // (v36) sc
      6'd3:  begin d2.ua = 1; d2.uimm = 1; d2.tr = 1; d2.cmps = 1; end      // (cpu-func, group D) twi: TO in bo
      6'd18: begin d2.br = 1; d2.bo = 5'b10100; d2.lk = f2_w[0]; d2.lr_we = f2_w[0]; d2.uimm = 1; d2.imm = {f2_pc + 30'd1, 2'b00};
                   d2.tgt = f2_pc + {{6{f2_w[25]}}, f2_w[25:2]}; end
      6'd16: begin d2.br = 1; d2.lk = f2_w[0]; d2.lr_we = f2_w[0]; d2.uimm = 1; d2.imm = {f2_pc + 30'd1, 2'b00};
                   d2.tgt = f2_pc + {{16{f2_w[15]}}, f2_w[15:2]}; end
      6'd19: begin
        if (xo == 10'd16) begin d2.br = 1; d2.blr = 1; d2.lk = f2_w[0]; d2.lr_we = f2_w[0]; d2.uimm = 1; d2.imm = {f2_pc + 30'd1, 2'b00}; end
        else if (xo == 10'd528) begin d2.br = 1; d2.blr = 1; d2.bcc = 1; d2.lk = f2_w[0]; d2.lr_we = f2_w[0]; d2.uimm = 1; d2.imm = {f2_pc + 30'd1, 2'b00}; end      // (v41) bcctr
        else if (xo == 10'd257 || xo == 10'd449 || xo == 10'd193 || xo == 10'd225 || xo == 10'd33 || xo == 10'd289 || xo == 10'd129 || xo == 10'd417) begin
          d2.crl = 1;      // (v41) the CR logicals: the truth table indexed {a, b}
        end
        else if (xo == 10'd0) begin d2.crl = 1; d2.mcf = 1; end      // (v41) mcrf
        else if (xo == 10'd50) d2.rfi = 1;
        else if (xo == 10'd150) d2.isy = 1;              // (cpu-func, group D) isync: the next instruction fetched again
        else d2.ill = 1;
      end
      6'd48, 6'd49, 6'd50, 6'd51, 6'd52, 6'd53, 6'd54, 6'd55, 6'd59, 6'd63: if (FP) d2 = fpdec(f2_w, d2); else d2.ill = 1;      // (cpu-func) FP
      6'd31: begin
        unique case (xo)
          10'd266, 10'd778: begin d2.oe = xo[9]; d2.we = 1; d2.ua = 1; d2.ub = 1; d2.g_add = 1; d2.rc = f2_w[0]; end                                  // add
          10'd40, 10'd552: begin d2.oe = xo[9]; d2.we = 1; d2.ua = 1; d2.ub = 1; d2.g_add = 1; d2.inv_x = 1; d2.cin = 2'd1; d2.rc = f2_w[0]; end                // subf
          10'd10, 10'd522: begin d2.oe = xo[9]; d2.we = 1; d2.ua = 1; d2.ub = 1; d2.g_add = 1; d2.ca_we = 1; d2.rc = f2_w[0]; end                              // addc
          10'd8, 10'd520: begin d2.oe = xo[9]; d2.we = 1; d2.ua = 1; d2.ub = 1; d2.g_add = 1; d2.inv_x = 1; d2.cin = 2'd1; d2.ca_we = 1; d2.rc = f2_w[0]; end   // subfc
          10'd138, 10'd650: begin d2.oe = xo[9]; d2.we = 1; d2.ua = 1; d2.ub = 1; d2.g_add = 1; d2.cin = 2'd2; d2.ca_we = 1; d2.rc = f2_w[0]; end                // adde
          10'd136, 10'd648: begin d2.oe = xo[9]; d2.we = 1; d2.ua = 1; d2.ub = 1; d2.g_add = 1; d2.inv_x = 1; d2.cin = 2'd2; d2.ca_we = 1; d2.rc = f2_w[0]; end   // subfe
          10'd104, 10'd616: begin d2.oe = xo[9]; d2.we = 1; d2.ua = 1; d2.g_add = 1; d2.inv_x = 1; d2.cin = 2'd1; d2.rc = f2_w[0]; end                          // neg
          10'd0, 10'd32: begin d2.ua = 1; d2.ub = 1; d2.cmp = 1; d2.cmps = xo == 10'd0; end
          10'd28:  begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.tt = 4'b1000; d2.rc = f2_w[0]; end
          10'd60:  begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.tt = 4'b0100; d2.rc = f2_w[0]; end
          10'd444: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.tt = 4'b1110; d2.rc = f2_w[0]; end
          10'd412: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.tt = 4'b1101; d2.rc = f2_w[0]; end
          10'd316: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.tt = 4'b0110; d2.rc = f2_w[0]; end
          10'd124: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.tt = 4'b0001; d2.rc = f2_w[0]; end
          10'd476: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.tt = 4'b0111; d2.rc = f2_w[0]; end
          10'd284: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.tt = 4'b1001; d2.rc = f2_w[0]; end
`ifdef RC_BREAK
          10'd24, 10'd536: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.slow = 1; d2.sdir = xo == 10'd536; d2.cls = 2'd2; end              // (planted: Rc dropped)
`else
          10'd24, 10'd536: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.slow = 1; d2.sdir = xo == 10'd536; d2.cls = 2'd2; d2.rc = f2_w[0]; end   // slw, srw (v47: Rc)
`endif
          // (v47) sraw, srawi: the right shift with the sign filled in and CA; srawi's amount (SH, in sh) is y through the
          // head's immediate term, as the rotates' is
`ifdef NO_SRAWI_ROT
          10'd792, 10'd824: begin d2.we = 1; d2.ua = 1; d2.ub = xo == 10'd792; d2.slow = 1; d2.sdir = 1; d2.sx = 1; d2.ca_we = 1; d2.cls = 2'd2; d2.rc = f2_w[0]; end
`else
          10'd792: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.slow = 1; d2.sdir = 1; d2.sx = 1; d2.ca_we = 1; d2.cls = 2'd2; d2.rc = f2_w[0]; end
          // (v58) srawi on the rotator (2026-11-30, section 97's form): x rotated left by 32 - SH under the mask SH..31, the
          // sign under the rest (sx with rot), CA from the bits the mask leaves (the mask reversed); the rotate's class
          10'd824: begin d2.we = 1; d2.ua = 1; d2.rot = 1; d2.sx = 1; d2.ca_we = 1; d2.sh = 5'd0 - f2_w[15:11]; d2.imm = maskf(f2_w[15:11], 5'd31);
                         d2.cls = ROTF ? 2'd0 : 2'd1; d2.rc = f2_w[0]; end
`endif
`ifdef CLZC_BREAK
          10'd26:  begin d2.we = 1; d2.ua = 1; d2.sx = 1; d2.sz = 2'd2; d2.cls = 2'd0; d2.rc = f2_w[0]; end                                     // (planted: cntlzw fast with ROTF = 0)
`else
          10'd26:  begin d2.we = 1; d2.ua = 1; d2.sx = 1; d2.sz = 2'd2; d2.cls = ROTF ? 2'd0 : 2'd1; d2.rc = f2_w[0]; end                      // (v47) cntlzw: with the rotate
`endif
          10'd954, 10'd922: begin d2.we = 1; d2.ua = 1; d2.tt = 4'b1100; d2.sx = 1; d2.sz = {1'b0, xo == 10'd922}; d2.rc = f2_w[0]; end      // (v47) extsb, extsh: x, the sign over the rest
          // (v49) mullw(o), mulhw, mulhwu (late, class 2), divw(o), divwu(o) (class 3); mulhw / mulhwu take the OE bit as
          // today's core does (as plain mulhw / mulhwu); Rc and OE go to lrc / loe, not rc / oe (made late, not in M1 / EX)
          10'd235, 10'd747, 10'd75, 10'd587, 10'd11, 10'd523: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.md = 2'd1; d2.cls = MCLS;
            d2.sz = xo[8:0] == 9'd235 ? 2'd0 : xo[8:0] == 9'd75 ? 2'd1 : 2'd2; d2.lrc = f2_w[0]; d2.loe = xo == 10'd747; end
          10'd491, 10'd1003, 10'd459, 10'd971: begin d2.we = 1; d2.ua = 1; d2.ub = 1; d2.md = 2'd2; d2.cls = DCLS;
            d2.sz = xo[8:0] == 9'd491 ? 2'd0 : 2'd2; d2.lrc = f2_w[0]; d2.loe = xo[9]; end
          10'd23:  begin d2.we = 1; d2.ua = fa != 0; d2.ub = 1; d2.ld = 1; d2.sz = 2'd2; d2.cls = 2'd2; end                             // lwzx
          // (v50) group C (srnc in the package): lwbrx, lhbrx, lwarx (class 2, as lwz); stwbrx, sthbrx, stwcx. (CR0 as a compare's
          // field 0); dcbt, dcbtst, dcbst, dcbf as loads that write nothing, dcbz, dcbi as stores without data; icbi (its EA)
          10'd534, 10'd790, 10'd20: begin d2.we = 1; d2.ua = fa != 0; d2.ub = 1; d2.ld = 1; d2.sz = xo == 10'd790 ? 2'd1 : 2'd2; d2.cls = 2'd2;
                                      d2.srn = xo == 10'd20 ? 4'b0010 : 4'b0001; end
          10'd662, 10'd918, 10'd150: begin d2.ua = fa != 0; d2.ub = 1; d2.us = 1; d2.st = 1; d2.sz = xo == 10'd918 ? 2'd1 : 2'd2;
                                      d2.srn = xo == 10'd150 ? 4'b0010 : 4'b0001; d2.cmp = xo == 10'd150; d2.crf = 3'd0; end
          10'd278, 10'd246, 10'd54, 10'd86: begin d2.ua = fa != 0; d2.ub = 1; d2.ld = 1; d2.sz = 2'd2;
                                      d2.srn = {xo == 10'd86 || xo == 10'd54, xo != 10'd54, 2'b00}; end
          10'd1014: begin d2.ua = fa != 0; d2.ub = 1; d2.st = 1; d2.sz = 2'd2; d2.srn = 4'b0100; end           // dcbz
`ifdef PRV_BREAK
          10'd470: if (1'b0) begin d2.ill = 1; d2.srn = 4'b1000; end                                              // (planted: dcbi's privilege not checked)
`else
          10'd470: if (msr_q[14]) begin d2.ill = 1; d2.srn = 4'b1000; end
`endif                                       // dcbi in user mode: the privileged program exception
                   else begin d2.ua = fa != 0; d2.ub = 1; d2.st = 1; d2.sz = 2'd2; d2.srn = 4'b1000; end            // dcbi
          10'd982: begin d2.ua = fa != 0; d2.ub = 1; d2.srn = 4'b0100; end                                       // icbi: not translated
          10'd151: begin d2.ua = fa != 0; d2.ub = 1; d2.us = 1; d2.st = 1; d2.sz = 2'd2; end                                           // stwx
          10'd55, 10'd87, 10'd119, 10'd279, 10'd311, 10'd343, 10'd375: begin      // (v38) lwzux, lbzx, lbzux, lhzx, lhzux, lhax, lhaux
            d2.we = 1; d2.ua = fa != 0; d2.ub = 1; d2.ld = 1; d2.sz = xo == 10'd55 ? 2'd2 : (xo == 10'd87 || xo == 10'd119) ? 2'd0 : 2'd1;
            d2.sx = xo == 10'd343 || xo == 10'd375; d2.cls = d2.sx ? 2'd3 : 2'd2;
            d2.crk = {1'b0, xo == 10'd55 || xo == 10'd119 || xo == 10'd311 || xo == 10'd375}; d2.more = d2.crk[0];
          end
          10'd183, 10'd215, 10'd247, 10'd407, 10'd439: begin                      // (v38) stwux, stbx, stbux, sthx, sthux
            d2.ua = fa != 0; d2.ub = 1; d2.us = 1; d2.st = 1; d2.sz = xo == 10'd183 ? 2'd2 : (xo == 10'd215 || xo == 10'd247) ? 2'd0 : 2'd1;
            d2.crk = {1'b0, xo == 10'd183 || xo == 10'd247 || xo == 10'd439}; d2.more = d2.crk[0];
          end
          // (v39) addze, addme, subfze, subfme: y is 0 or -1, the carry in is CA
          10'd202, 10'd234, 10'd200, 10'd232, 10'd714, 10'd746, 10'd712, 10'd744: begin d2.oe = xo[9]; d2.we = 1; d2.ua = 1; d2.g_add = 1; d2.cin = 2'd2; d2.ca_we = 1; d2.rc = f2_w[0];
            d2.inv_x = xo[8:0] == 9'd200 || xo[8:0] == 9'd232; d2.uimm = 1;
`ifdef ME_BREAK
            d2.imm = 32'd0;
`else
            d2.imm = {32{xo[8:0] == 9'd234 || xo[8:0] == 9'd232}};
`endif
          end
          10'd19:  begin d2.we = 1; d2.sprd = 1; d2.sprn = 6'd35; d2.cls = 2'd2; end                                  // (v41) mfcr: read in M1 like an SPR
          10'd512: begin d2.cmp = 1; d2.mcf = 1; end                                                    // (v42) mcrxr: a compare's field write; the field is {SO, OV, CA, 0}
          10'd144: begin d2.rb = fd; d2.ub = 1; d2.mtc = 1; end                           // (v41) mtcrf
          10'd339: begin d2.we = 1; d2.g_add = 1; d2.ylr = f2_w[20:11] == 10'h100; d2.yctr = f2_w[20:11] == 10'h120;                  // mflr, mfctr
                         d2.sprn = sprx(f2_w[20:11]); d2.sprd = BUS ? sprc_r(f2_w[20:11]) : f2_srd; if (d2.sprd) begin d2.g_add = 0; d2.cls = 2'd2; end      // (v83) the class by its kept form
                         d2.il2 = !(d2.ylr || d2.yctr || d2.sprd); end      // (v36: the flag travels; it is not in front of the write flag)
`ifdef SPM_BREAK
          10'd83:  begin d2.we = 1; d2.sprd = 1; d2.sprn = 5'd6; d2.cls = 2'd2; d2.md = 2'd1; end      // (planted: mfmsr marked a multiply too)
`else
          10'd83:  begin d2.we = 1; d2.sprd = 1; d2.sprn = 5'd6; d2.cls = 2'd2; end                                              // mfmsr
`endif
          10'd146: begin d2.rb = fd; d2.ub = 1; d2.msrw = 1; end                                                              // mtmsr
          // (cpu-func, group D) tw; mfsr (the SR's number in sh), mfsrin (rB's), read on the SPR path as index 46; mtsrin (rB in
          // y, so the sum is rB; rS in the s slot); mftb (TBL / TBU by the TBR field); sync, eieio, tlbsync do nothing here (one
          // memory port, in order: what sync waits for in today's core is behind every later access anyway)
          10'd4:   begin d2.ua = 1; d2.ub = 1; d2.tr = 1; d2.cmps = 1; end
          10'd595: begin d2.we = 1; d2.sprd = 1; d2.sprn = 6'd46; d2.srk = 2'd1; d2.sh = {1'b0, f2_w[19:16]}; d2.cls = 2'd2; end
          10'd659: begin d2.we = 1; d2.ub = 1; d2.sprd = 1; d2.sprn = 6'd46; d2.srk = 2'd2; d2.cls = 2'd2; end
          10'd242: begin d2.ub = 1; d2.us = 1; d2.mmw = 2'd1; d2.srk = 2'd3; d2.sz = 2'd2; end      // (sz: rS whole in the s slot, not a byte's copies)
          10'd371: begin d2.we = 1; d2.sprn = sprx(f2_w[20:11]); d2.sprd = d2.sprn == 6'd41 || d2.sprn == 6'd42; d2.cls = 2'd2; d2.il2 = !d2.sprd; end
          10'd598, 10'd854, 10'd566: ;
          10'd210: begin d2.rb = fd; d2.ub = 1; d2.mmw = 2'd1; d2.srn = f2_w[19:16]; end                                       // mtsr
          10'd978, 10'd1010: begin d2.ub = 1; d2.mmw = 2'd2; d2.ti = xo == 10'd1010; end                              // tlbld, tlbli
          10'd306: begin d2.ub = 1; d2.mmw = 2'd3; end                                                              // tlbie
          10'd467: begin d2.rb = fd; d2.ub = 1; d2.lr_we = f2_w[20:11] == 10'h100; d2.ctr_we = f2_w[20:11] == 10'h120;                // mtlr, mtctr
                         d2.sprn = sprx(f2_w[20:11]); d2.mtx = f2_w[20:11] == 10'h020; d2.spw = BUS ? sprc_w(f2_w[20:11]) : f2_spw;      // (v83)
                         d2.il2 = !(d2.lr_we || d2.ctr_we || d2.spw || d2.mtx); end
          10'd535, 10'd567, 10'd599, 10'd631, 10'd663, 10'd695, 10'd727, 10'd759, 10'd983: if (FP) d2 = fpdec(f2_w, d2); else d2.ill = 1;      // (cpu-func) the FP X-form loads and stores
          default: d2.ill = 1;
        endcase
      end
      default: d2.ill = 1;
    endcase
    if (d2.ill) begin d2.we = 0; d2.ua = 0; d2.ub = 0; d2.us = 0; end
`ifndef PU_BREAK
    d2.ua = f2_pu[2]; d2.ub = f2_pu[1]; d2.us = f2_pu[0];
`endif
    // direction: b taken; bc by the static rule (backward taken, the y bit reversing), against it while the table's entry is 2 or 3
    d2.sp = f2_w[15] ^ f2_w[21]; d2.dv = f2_dv;
    d2.pred = f2_pred || f2_ret; d2.tgt = f2_ret ? rs_rd : f2_btgt;
    if (f2_xf) begin d2 = '0; d2.pc = f2_pc; d2.tgt = f2_btgt; d2.xf = 1'b1; d2.xc = ix_c; end      // (v26) the exception's carrier: does nothing, faults in M2
    dwe_c = d2.we; dimm_c = d2.imm; d2.we = dwe_f; d2.imm = dimm_f;      // (v59) the flat forms go into the register (v61: d.imm's again; v60's
                                                                         // area cut put f2_w -> d.imm at -0.74 ns)
  end
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && {dwe_f, dimm_f} != {dwe_c, dimm_c}) $fatal(1, "the flat d.we / d.imm differ from the decode's case: word %08X we %b %b imm %08X %08X", f2_w, dwe_f, dwe_c, dimm_f, dimm_c);
`endif
  // v19: which slots read a register, decoded as the word is written into the cache and kept with it (bits 39:37)
  always_comb begin
    logic [5:0] op; logic [9:0] xo; logic [4:0] fd, fa, fb; logic [31:0] simm, uimm;
    op = bm_r[31:26]; xo = bm_r[10:1]; fd = bm_r[25:21]; fa = bm_r[20:16]; fb = bm_r[15:11];
    simm = {{16{bm_r[15]}}, bm_r[15:0]}; uimm = {16'd0, bm_r[15:0]};
    pd2 = '0; pd2.pc = 30'd0; pd2.rd = psa(bm_r) ? fa : fd; pd2.ra = psa(bm_r) ? fd : fa; pd2.rb = fb; pd2.rs = psa(bm_r) ? fa : fd;
    pd2.imm = simm; pd2.bo = fd; pd2.bi = fa; pd2.crf = fd[4:2]; pd2.sh = fb;
    unique case (op)
      6'd14, 6'd15: begin pd2.we = 1; pd2.ua = fa != 0; pd2.uimm = 1; pd2.g_add = 1; pd2.imm = op == 6'd15 ? {bm_r[15:0], 16'd0} : simm; end
      6'd12: begin pd2.we = 1; pd2.ua = 1; pd2.uimm = 1; pd2.g_add = 1; pd2.ca_we = 1; end
      6'd7:  begin pd2.we = 1; pd2.ua = 1; pd2.uimm = 1; pd2.md = 2'd1; pd2.cls = 2'd2; end      // (v49) mulli: the low word, late
      6'd8:  begin pd2.we = 1; pd2.ua = 1; pd2.uimm = 1; pd2.g_add = 1; pd2.ca_we = 1; pd2.inv_x = 1; pd2.cin = 2'd1; end
      6'd10, 6'd11: begin pd2.ua = 1; pd2.uimm = 1; pd2.cmp = 1; pd2.cmps = op == 6'd11; pd2.imm = op == 6'd11 ? simm : uimm; end
      6'd24, 6'd25, 6'd26, 6'd27, 6'd28, 6'd29: begin
        pd2.we = 1; pd2.ua = 1; pd2.uimm = 1; pd2.imm = op[0] ? {bm_r[15:0], 16'd0} : uimm;
        pd2.tt = op[2] ? 4'b1000 : op[1] ? 4'b0110 : 4'b1110; pd2.rc = op[2];
      end
      6'd21: begin pd2.we = 1; pd2.ua = 1; pd2.rot = 1; pd2.imm = maskf(bm_r[10:6], bm_r[5:1]); pd2.rc = bm_r[0]; pd2.cls = ROTF ? 2'd0 : 2'd1; end
      6'd20: begin pd2.we = 1; pd2.ua = 1; pd2.us = 1; pd2.rot = 1; pd2.ins = 1; pd2.imm = maskf(bm_r[10:6], bm_r[5:1]); pd2.rc = bm_r[0]; pd2.cls = ROTF ? 2'd0 : 2'd1; end
      6'd23: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.rot = 1; pd2.imm = maskf(bm_r[10:6], bm_r[5:1]); pd2.rc = bm_r[0]; pd2.cls = ROTF ? 2'd0 : 2'd1; end      // (v47) rlwnm: the amount is rB's low five bits
      6'd32, 6'd34, 6'd40, 6'd42: begin
        pd2.we = 1; pd2.ua = fa != 0; pd2.uimm = 1; pd2.ld = 1; pd2.cls = 2'd2;
        pd2.sz = op == 6'd32 ? 2'd2 : op == 6'd34 ? 2'd0 : 2'd1; pd2.sx = op == 6'd42;
        if (op == 6'd42) pd2.cls = 2'd3;      // (v31, option 2) a sign-extending load's result a stage later: from WB
      end
      6'd36, 6'd38, 6'd44: begin
        pd2.ua = fa != 0; pd2.uimm = 1; pd2.us = 1; pd2.st = 1; pd2.sz = op == 6'd36 ? 2'd2 : op == 6'd38 ? 2'd0 : 2'd1;
      end
      6'd33, 6'd35, 6'd41, 6'd43: begin                   // (v38) lwzu, lbzu, lhzu, lhau: the access, then rA = EA as a second uop
        pd2.we = 1; pd2.ua = fa != 0; pd2.uimm = 1; pd2.ld = 1; pd2.cls = op == 6'd43 ? 2'd3 : 2'd2;
        pd2.sz = op == 6'd33 ? 2'd2 : op == 6'd35 ? 2'd0 : 2'd1; pd2.sx = op == 6'd43; pd2.crk = 2'd1; pd2.more = 1;
      end
      6'd37, 6'd39, 6'd45: begin                          // (v38) stwu, stbu, sthu
        pd2.ua = fa != 0; pd2.uimm = 1; pd2.us = 1; pd2.st = 1; pd2.sz = op == 6'd37 ? 2'd2 : op == 6'd39 ? 2'd0 : 2'd1; pd2.crk = 2'd1; pd2.more = 1;
      end
      6'd46: begin pd2.we = 1; pd2.ua = fa != 0; pd2.uimm = 1; pd2.ld = 1; pd2.cls = 2'd2; pd2.sz = 2'd2; pd2.crk = 2'd2; pd2.more = fd != 5'd31; end   // (v38) lmw: a word a uop
      6'd47: begin pd2.ua = fa != 0; pd2.uimm = 1; pd2.us = 1; pd2.st = 1; pd2.sz = 2'd2; pd2.crk = 2'd3; pd2.more = fd != 5'd31; end                  // (v38) stmw
`ifdef ADDICR_BREAK
      6'd13: begin pd2.we = 1; pd2.ua = 1; pd2.uimm = 1; pd2.g_add = 1; pd2.ca_we = 1; end
`else
      6'd13: begin pd2.we = 1; pd2.ua = 1; pd2.uimm = 1; pd2.g_add = 1; pd2.ca_we = 1; pd2.rc = 1; end      // (v39) addic.
`endif
      6'd17: pd2.sc = 1;                                   // (v36) sc
      6'd3:  begin pd2.ua = 1; pd2.uimm = 1; end      // (cpu-func) twi
      6'd18: begin pd2.br = 1; pd2.bo = 5'b10100; pd2.lk = bm_r[0]; pd2.lr_we = bm_r[0]; pd2.uimm = 1; pd2.imm = {30'd0 + 30'd1, 2'b00};
                   pd2.tgt = 30'd0 + {{6{bm_r[25]}}, bm_r[25:2]}; end
      6'd16: begin pd2.br = 1; pd2.lk = bm_r[0]; pd2.lr_we = bm_r[0]; pd2.uimm = 1; pd2.imm = {30'd0 + 30'd1, 2'b00};
                   pd2.tgt = 30'd0 + {{16{bm_r[15]}}, bm_r[15:2]}; end
      6'd19: begin
        if (xo == 10'd16) begin pd2.br = 1; pd2.blr = 1; pd2.lk = bm_r[0]; pd2.lr_we = bm_r[0]; pd2.uimm = 1; pd2.imm = {30'd0 + 30'd1, 2'b00}; end
        else if (xo == 10'd528) begin pd2.br = 1; pd2.blr = 1; pd2.bcc = 1; pd2.lk = bm_r[0]; pd2.lr_we = bm_r[0]; pd2.uimm = 1; pd2.imm = {30'd1, 2'b00}; end      // (v41) bcctr
        else if (xo == 10'd257 || xo == 10'd449 || xo == 10'd193 || xo == 10'd225 || xo == 10'd33 || xo == 10'd289 || xo == 10'd129 || xo == 10'd417) begin
          pd2.crl = 1;      // (v41) the CR logicals: the truth table indexed {a, b}
        end
        else if (xo == 10'd0) begin pd2.crl = 1; pd2.mcf = 1; end      // (v41) mcrf
        else if (xo == 10'd50) pd2.rfi = 1;
        else pd2.ill = 1;
      end
      6'd48, 6'd49, 6'd50, 6'd51, 6'd52, 6'd53, 6'd54, 6'd55: if (FP) pd2.ua = fa != 0; else pd2.ill = 1;      // (cpu-func) the FP D-form loads and stores
      6'd31: begin
        unique case (xo)
          10'd266, 10'd778: begin pd2.oe = xo[9]; pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.g_add = 1; pd2.rc = bm_r[0]; end                                  // add
          10'd40, 10'd552: begin pd2.oe = xo[9]; pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.g_add = 1; pd2.inv_x = 1; pd2.cin = 2'd1; pd2.rc = bm_r[0]; end                // subf
          10'd10, 10'd522: begin pd2.oe = xo[9]; pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.g_add = 1; pd2.ca_we = 1; pd2.rc = bm_r[0]; end                              // addc
          10'd8, 10'd520: begin pd2.oe = xo[9]; pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.g_add = 1; pd2.inv_x = 1; pd2.cin = 2'd1; pd2.ca_we = 1; pd2.rc = bm_r[0]; end   // subfc
          10'd138, 10'd650: begin pd2.oe = xo[9]; pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.g_add = 1; pd2.cin = 2'd2; pd2.ca_we = 1; pd2.rc = bm_r[0]; end                // adde
          10'd136, 10'd648: begin pd2.oe = xo[9]; pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.g_add = 1; pd2.inv_x = 1; pd2.cin = 2'd2; pd2.ca_we = 1; pd2.rc = bm_r[0]; end   // subfe
          10'd104, 10'd616: begin pd2.oe = xo[9]; pd2.we = 1; pd2.ua = 1; pd2.g_add = 1; pd2.inv_x = 1; pd2.cin = 2'd1; pd2.rc = bm_r[0]; end                          // neg
          10'd0, 10'd32: begin pd2.ua = 1; pd2.ub = 1; pd2.cmp = 1; pd2.cmps = xo == 10'd0; end
          10'd28:  begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.tt = 4'b1000; pd2.rc = bm_r[0]; end
          10'd60:  begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.tt = 4'b0100; pd2.rc = bm_r[0]; end
          10'd444: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.tt = 4'b1110; pd2.rc = bm_r[0]; end
          10'd412: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.tt = 4'b1101; pd2.rc = bm_r[0]; end
          10'd316: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.tt = 4'b0110; pd2.rc = bm_r[0]; end
          10'd124: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.tt = 4'b0001; pd2.rc = bm_r[0]; end
          10'd476: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.tt = 4'b0111; pd2.rc = bm_r[0]; end
          10'd284: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.tt = 4'b1001; pd2.rc = bm_r[0]; end
`ifdef RC_BREAK
          10'd24, 10'd536: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.slow = 1; pd2.sdir = xo == 10'd536; pd2.cls = 2'd2; end              // (planted: Rc dropped)
`else
          10'd24, 10'd536: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.slow = 1; pd2.sdir = xo == 10'd536; pd2.cls = 2'd2; pd2.rc = bm_r[0]; end   // slw, srw (v47: Rc)
`endif
          // (v47) sraw, srawi: the right shift with the sign filled in and CA; srawi's amount (SH, in sh) is y through the
          // head's immediate term, as the rotates' is
`ifdef NO_SRAWI_ROT
          10'd792, 10'd824: begin pd2.we = 1; pd2.ua = 1; pd2.ub = xo == 10'd792; pd2.slow = 1; pd2.sdir = 1; pd2.sx = 1; pd2.ca_we = 1; pd2.cls = 2'd2; pd2.rc = bm_r[0]; end
`else
          10'd792: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.slow = 1; pd2.sdir = 1; pd2.sx = 1; pd2.ca_we = 1; pd2.cls = 2'd2; pd2.rc = bm_r[0]; end
          // (v58) srawi on the rotator (2026-11-30, section 97's form): x rotated left by 32 - SH under the mask SH..31, the
          // sign under the rest (sx with rot), CA from the bits the mask leaves (the mask reversed); the rotate's class
          10'd824: begin pd2.we = 1; pd2.ua = 1; pd2.rot = 1; pd2.sx = 1; pd2.ca_we = 1; pd2.sh = 5'd0 - bm_r[15:11]; pd2.imm = maskf(bm_r[15:11], 5'd31);
                         pd2.cls = ROTF ? 2'd0 : 2'd1; pd2.rc = bm_r[0]; end
`endif
          10'd26:  begin pd2.we = 1; pd2.ua = 1; pd2.sx = 1; pd2.sz = 2'd2; pd2.cls = ROTF ? 2'd0 : 2'd1; pd2.rc = bm_r[0]; end                      // (v47) cntlzw: with the rotate
          10'd954, 10'd922: begin pd2.we = 1; pd2.ua = 1; pd2.tt = 4'b1100; pd2.sx = 1; pd2.sz = {1'b0, xo == 10'd922}; pd2.rc = bm_r[0]; end      // (v47) extsb, extsh: x, the sign over the rest
          // (v49) mullw(o), mulhw, mulhwu (late, class 2), divw(o), divwu(o) (class 3); mulhw / mulhwu take the OE bit as
          // today's core does (as plain mulhw / mulhwu); Rc and OE go to lrc / loe, not rc / oe (made late, not in M1 / EX)
          10'd235, 10'd747, 10'd75, 10'd587, 10'd11, 10'd523: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.md = 2'd1; pd2.cls = 2'd2;
            pd2.sz = xo[8:0] == 9'd235 ? 2'd0 : xo[8:0] == 9'd75 ? 2'd1 : 2'd2; pd2.lrc = bm_r[0]; pd2.loe = xo == 10'd747; end
          10'd491, 10'd1003, 10'd459, 10'd971: begin pd2.we = 1; pd2.ua = 1; pd2.ub = 1; pd2.md = 2'd2; pd2.cls = 2'd3;
            pd2.sz = xo[8:0] == 9'd491 ? 2'd0 : 2'd2; pd2.lrc = bm_r[0]; pd2.loe = xo[9]; end
          10'd23:  begin pd2.we = 1; pd2.ua = fa != 0; pd2.ub = 1; pd2.ld = 1; pd2.sz = 2'd2; pd2.cls = 2'd2; end                             // lwzx
          // (v50) group C (srnc in the package): lwbrx, lhbrx, lwarx (class 2, as lwz); stwbrx, sthbrx, stwcx. (CR0 as a compare's
          // field 0); dcbt, dcbtst, dcbst, dcbf as loads that write nothing, dcbz, dcbi as stores without data; icbi (its EA)
          10'd534, 10'd790, 10'd20: begin pd2.we = 1; pd2.ua = fa != 0; pd2.ub = 1; pd2.ld = 1; pd2.sz = xo == 10'd790 ? 2'd1 : 2'd2; pd2.cls = 2'd2;
                                      pd2.srn = xo == 10'd20 ? 4'b0010 : 4'b0001; end
          10'd662, 10'd918, 10'd150: begin pd2.ua = fa != 0; pd2.ub = 1; pd2.us = 1; pd2.st = 1; pd2.sz = xo == 10'd918 ? 2'd1 : 2'd2;
                                      pd2.srn = xo == 10'd150 ? 4'b0010 : 4'b0001; pd2.cmp = xo == 10'd150; pd2.crf = 3'd0; end
          10'd278, 10'd246, 10'd54, 10'd86: begin pd2.ua = fa != 0; pd2.ub = 1; pd2.ld = 1; pd2.sz = 2'd2;
                                      pd2.srn = {xo == 10'd86 || xo == 10'd54, xo != 10'd54, 2'b00}; end
          10'd1014: begin pd2.ua = fa != 0; pd2.ub = 1; pd2.st = 1; pd2.sz = 2'd2; pd2.srn = 4'b0100; end           // dcbz
          10'd470: begin pd2.ua = fa != 0; pd2.ub = 1; pd2.st = 1; pd2.sz = 2'd2; pd2.srn = 4'b1000; end   // dcbi (its privilege is the word decode's, d2: MSR[PR] is not known at the fill)
          10'd982: begin pd2.ua = fa != 0; pd2.ub = 1; pd2.srn = 4'b0100; end                                       // icbi: not translated
          10'd151: begin pd2.ua = fa != 0; pd2.ub = 1; pd2.us = 1; pd2.st = 1; pd2.sz = 2'd2; end                                           // stwx
          10'd55, 10'd87, 10'd119, 10'd279, 10'd311, 10'd343, 10'd375: begin      // (v38) lwzux, lbzx, lbzux, lhzx, lhzux, lhax, lhaux
            pd2.we = 1; pd2.ua = fa != 0; pd2.ub = 1; pd2.ld = 1; pd2.sz = xo == 10'd55 ? 2'd2 : (xo == 10'd87 || xo == 10'd119) ? 2'd0 : 2'd1;
            pd2.sx = xo == 10'd343 || xo == 10'd375; pd2.cls = pd2.sx ? 2'd3 : 2'd2;
            pd2.crk = {1'b0, xo == 10'd55 || xo == 10'd119 || xo == 10'd311 || xo == 10'd375}; pd2.more = pd2.crk[0];
          end
          10'd183, 10'd215, 10'd247, 10'd407, 10'd439: begin                      // (v38) stwux, stbx, stbux, sthx, sthux
            pd2.ua = fa != 0; pd2.ub = 1; pd2.us = 1; pd2.st = 1; pd2.sz = xo == 10'd183 ? 2'd2 : (xo == 10'd215 || xo == 10'd247) ? 2'd0 : 2'd1;
            pd2.crk = {1'b0, xo == 10'd183 || xo == 10'd247 || xo == 10'd439}; pd2.more = pd2.crk[0];
          end
          // (v39) addze, addme, subfze, subfme: y is 0 or -1, the carry in is CA
          10'd202, 10'd234, 10'd200, 10'd232, 10'd714, 10'd746, 10'd712, 10'd744: begin pd2.oe = xo[9]; pd2.we = 1; pd2.ua = 1; pd2.g_add = 1; pd2.cin = 2'd2; pd2.ca_we = 1; pd2.rc = f2_w[0];
            pd2.inv_x = xo[8:0] == 9'd200 || xo[8:0] == 9'd232; pd2.uimm = 1;
`ifdef ME_BREAK
            pd2.imm = 32'd0;
`else
            pd2.imm = {32{xo[8:0] == 9'd234 || xo[8:0] == 9'd232}};
`endif
          end
          10'd19:  begin pd2.we = 1; pd2.sprd = 1; pd2.sprn = 6'd35; pd2.cls = 2'd2; end                                  // (v41) mfcr: read in M1 like an SPR
          10'd512: begin pd2.cmp = 1; pd2.mcf = 1; end                                                    // (v42) mcrxr: a compare's field write; the field is {SO, OV, CA, 0}
          10'd144: begin pd2.rb = fd; pd2.ub = 1; pd2.mtc = 1; end                           // (v41) mtcrf
          10'd339: begin pd2.we = 1; pd2.g_add = 1; pd2.ylr = bm_r[20:11] == 10'h100; pd2.yctr = bm_r[20:11] == 10'h120;                  // mflr, mfctr
                         pd2.sprn = sprx(bm_r[20:11]); pd2.sprd = sprx(bm_r[20:11]) != 5'd7 && !pd2.sprn[4]; if (pd2.sprd) begin pd2.g_add = 0; pd2.cls = 2'd2; end
                         pd2.il2 = !(pd2.ylr || pd2.yctr || pd2.sprd); end      // (v36: the flag travels; it is not in front of the write flag)
          10'd83:  begin pd2.we = 1; pd2.sprd = 1; pd2.sprn = 5'd6; pd2.cls = 2'd2; end                                              // mfmsr
          10'd146: begin pd2.rb = fd; pd2.ub = 1; pd2.msrw = 1; end
          10'd4:   begin pd2.ua = 1; pd2.ub = 1; end      // (cpu-func) tw, mfsrin, mtsrin
          10'd659: pd2.ub = 1;
          10'd242: begin pd2.ub = 1; pd2.us = 1; end                                                              // mtmsr
          10'd210: begin pd2.rb = fd; pd2.ub = 1; pd2.mmw = 2'd1; pd2.srn = bm_r[19:16]; end                                       // mtsr
          10'd978, 10'd1010: begin pd2.ub = 1; pd2.mmw = 2'd2; pd2.ti = xo == 10'd1010; end                              // tlbld, tlbli
          10'd306: begin pd2.ub = 1; pd2.mmw = 2'd3; end                                                              // tlbie
          10'd467: begin pd2.rb = fd; pd2.ub = 1; pd2.lr_we = bm_r[20:11] == 10'h100; pd2.ctr_we = bm_r[20:11] == 10'h120;                // mtlr, mtctr
                         pd2.sprn = sprx(bm_r[20:11]); pd2.mtx = bm_r[20:11] == 10'h020; pd2.spw = sprx(bm_r[20:11]) != 5'd7 && pd2.sprn != 5'd10 && pd2.sprn != 5'd11 && !pd2.mtx;
                         pd2.il2 = !(pd2.lr_we || pd2.ctr_we || pd2.spw || pd2.mtx); end
          10'd535, 10'd567, 10'd599, 10'd631, 10'd663, 10'd695, 10'd727, 10'd759, 10'd983: if (FP) begin pd2.ua = fa != 0; pd2.ub = 1; end else pd2.ill = 1;      // (cpu-func) the FP X-form loads and stores
          default: pd2.ill = 1;
        endcase
      end
      default: pd2.ill = 1;
    endcase
    if (pd2.ill) begin pd2.we = 0; pd2.ua = 0; pd2.ub = 0; pd2.us = 0; end
  end
`ifdef VERILATOR
  uop_t cd2;
  always_comb begin
    logic [5:0] op; logic [9:0] xo; logic [4:0] fd, fa, fb; logic [31:0] simm, uimm;
    op = f2_w[31:26]; xo = f2_w[10:1]; fd = f2_w[25:21]; fa = f2_w[20:16]; fb = f2_w[15:11];
    simm = {{16{f2_w[15]}}, f2_w[15:0]}; uimm = {16'd0, f2_w[15:0]};
    cd2 = '0; cd2.pc = 30'd0; cd2.rd = f2_sA ? fa : fd; cd2.ra = f2_sA ? fd : fa; cd2.rb = fb; cd2.rs = f2_sA ? fa : fd;
    cd2.imm = simm; cd2.bo = fd; cd2.bi = fa; cd2.crf = fd[4:2]; cd2.sh = fb;
    unique case (op)
      6'd14, 6'd15: begin cd2.we = 1; cd2.ua = fa != 0; cd2.uimm = 1; cd2.g_add = 1; cd2.imm = op == 6'd15 ? {f2_w[15:0], 16'd0} : simm; end
      6'd12: begin cd2.we = 1; cd2.ua = 1; cd2.uimm = 1; cd2.g_add = 1; cd2.ca_we = 1; end
      6'd7:  begin cd2.we = 1; cd2.ua = 1; cd2.uimm = 1; cd2.md = 2'd1; cd2.cls = 2'd2; end      // (v49) mulli: the low word, late
      6'd8:  begin cd2.we = 1; cd2.ua = 1; cd2.uimm = 1; cd2.g_add = 1; cd2.ca_we = 1; cd2.inv_x = 1; cd2.cin = 2'd1; end
      6'd10, 6'd11: begin cd2.ua = 1; cd2.uimm = 1; cd2.cmp = 1; cd2.cmps = op == 6'd11; cd2.imm = op == 6'd11 ? simm : uimm; end
      6'd24, 6'd25, 6'd26, 6'd27, 6'd28, 6'd29: begin
        cd2.we = 1; cd2.ua = 1; cd2.uimm = 1; cd2.imm = op[0] ? {f2_w[15:0], 16'd0} : uimm;
        cd2.tt = op[2] ? 4'b1000 : op[1] ? 4'b0110 : 4'b1110; cd2.rc = op[2];
      end
      6'd21: begin cd2.we = 1; cd2.ua = 1; cd2.rot = 1; cd2.imm = maskf(f2_w[10:6], f2_w[5:1]); cd2.rc = f2_w[0]; cd2.cls = ROTF ? 2'd0 : 2'd1; end
      6'd20: begin cd2.we = 1; cd2.ua = 1; cd2.us = 1; cd2.rot = 1; cd2.ins = 1; cd2.imm = maskf(f2_w[10:6], f2_w[5:1]); cd2.rc = f2_w[0]; cd2.cls = ROTF ? 2'd0 : 2'd1; end
      6'd23: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.rot = 1; cd2.imm = maskf(f2_w[10:6], f2_w[5:1]); cd2.rc = f2_w[0]; cd2.cls = ROTF ? 2'd0 : 2'd1; end      // (v47) rlwnm: the amount is rB's low five bits
      6'd32, 6'd34, 6'd40, 6'd42: begin
        cd2.we = 1; cd2.ua = fa != 0; cd2.uimm = 1; cd2.ld = 1; cd2.cls = 2'd2;
        cd2.sz = op == 6'd32 ? 2'd2 : op == 6'd34 ? 2'd0 : 2'd1; cd2.sx = op == 6'd42;
        if (op == 6'd42) cd2.cls = 2'd3;      // (v31, option 2) a sign-extending load's result a stage later: from WB
      end
      6'd36, 6'd38, 6'd44: begin
        cd2.ua = fa != 0; cd2.uimm = 1; cd2.us = 1; cd2.st = 1; cd2.sz = op == 6'd36 ? 2'd2 : op == 6'd38 ? 2'd0 : 2'd1;
      end
      6'd33, 6'd35, 6'd41, 6'd43: begin                   // (v38) lwzu, lbzu, lhzu, lhau: the access, then rA = EA as a second uop
        cd2.we = 1; cd2.ua = fa != 0; cd2.uimm = 1; cd2.ld = 1; cd2.cls = op == 6'd43 ? 2'd3 : 2'd2;
        cd2.sz = op == 6'd33 ? 2'd2 : op == 6'd35 ? 2'd0 : 2'd1; cd2.sx = op == 6'd43; cd2.crk = 2'd1; cd2.more = 1;
      end
      6'd37, 6'd39, 6'd45: begin                          // (v38) stwu, stbu, sthu
        cd2.ua = fa != 0; cd2.uimm = 1; cd2.us = 1; cd2.st = 1; cd2.sz = op == 6'd37 ? 2'd2 : op == 6'd39 ? 2'd0 : 2'd1; cd2.crk = 2'd1; cd2.more = 1;
      end
      6'd46: begin cd2.we = 1; cd2.ua = fa != 0; cd2.uimm = 1; cd2.ld = 1; cd2.cls = 2'd2; cd2.sz = 2'd2; cd2.crk = 2'd2; cd2.more = fd != 5'd31; end   // (v38) lmw: a word a uop
      6'd47: begin cd2.ua = fa != 0; cd2.uimm = 1; cd2.us = 1; cd2.st = 1; cd2.sz = 2'd2; cd2.crk = 2'd3; cd2.more = fd != 5'd31; end                  // (v38) stmw
`ifdef ADDICR_BREAK
      6'd13: begin cd2.we = 1; cd2.ua = 1; cd2.uimm = 1; cd2.g_add = 1; cd2.ca_we = 1; end
`else
      6'd13: begin cd2.we = 1; cd2.ua = 1; cd2.uimm = 1; cd2.g_add = 1; cd2.ca_we = 1; cd2.rc = 1; end      // (v39) addic.
`endif
      6'd17: cd2.sc = 1;                                   // (v36) sc
      6'd3:  begin cd2.ua = 1; cd2.uimm = 1; end      // (cpu-func) twi
      6'd18: begin cd2.br = 1; cd2.bo = 5'b10100; cd2.lk = f2_w[0]; cd2.lr_we = f2_w[0]; cd2.uimm = 1; cd2.imm = {30'd0 + 30'd1, 2'b00};
                   cd2.tgt = 30'd0 + {{6{f2_w[25]}}, f2_w[25:2]}; end
      6'd16: begin cd2.br = 1; cd2.lk = f2_w[0]; cd2.lr_we = f2_w[0]; cd2.uimm = 1; cd2.imm = {30'd0 + 30'd1, 2'b00};
                   cd2.tgt = 30'd0 + {{16{f2_w[15]}}, f2_w[15:2]}; end
      6'd19: begin
        if (xo == 10'd16) begin cd2.br = 1; cd2.blr = 1; cd2.lk = f2_w[0]; cd2.lr_we = f2_w[0]; cd2.uimm = 1; cd2.imm = {30'd0 + 30'd1, 2'b00}; end
        else if (xo == 10'd528) begin cd2.br = 1; cd2.blr = 1; cd2.bcc = 1; cd2.lk = f2_w[0]; cd2.lr_we = f2_w[0]; cd2.uimm = 1; cd2.imm = {30'd1, 2'b00}; end      // (v41) bcctr
        else if (xo == 10'd257 || xo == 10'd449 || xo == 10'd193 || xo == 10'd225 || xo == 10'd33 || xo == 10'd289 || xo == 10'd129 || xo == 10'd417) begin
          cd2.crl = 1;      // (v41) the CR logicals: the truth table indexed {a, b}
        end
        else if (xo == 10'd0) begin cd2.crl = 1; cd2.mcf = 1; end      // (v41) mcrf
        else if (xo == 10'd50) cd2.rfi = 1;
        else cd2.ill = 1;
      end
      6'd48, 6'd49, 6'd50, 6'd51, 6'd52, 6'd53, 6'd54, 6'd55: if (FP) cd2.ua = fa != 0; else cd2.ill = 1;      // (cpu-func) the FP D-form loads and stores
      6'd31: begin
        unique case (xo)
          10'd266, 10'd778: begin cd2.oe = xo[9]; cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.g_add = 1; cd2.rc = f2_w[0]; end                                  // add
          10'd40, 10'd552: begin cd2.oe = xo[9]; cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.g_add = 1; cd2.inv_x = 1; cd2.cin = 2'd1; cd2.rc = f2_w[0]; end                // subf
          10'd10, 10'd522: begin cd2.oe = xo[9]; cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.g_add = 1; cd2.ca_we = 1; cd2.rc = f2_w[0]; end                              // addc
          10'd8, 10'd520: begin cd2.oe = xo[9]; cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.g_add = 1; cd2.inv_x = 1; cd2.cin = 2'd1; cd2.ca_we = 1; cd2.rc = f2_w[0]; end   // subfc
          10'd138, 10'd650: begin cd2.oe = xo[9]; cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.g_add = 1; cd2.cin = 2'd2; cd2.ca_we = 1; cd2.rc = f2_w[0]; end                // adde
          10'd136, 10'd648: begin cd2.oe = xo[9]; cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.g_add = 1; cd2.inv_x = 1; cd2.cin = 2'd2; cd2.ca_we = 1; cd2.rc = f2_w[0]; end   // subfe
          10'd104, 10'd616: begin cd2.oe = xo[9]; cd2.we = 1; cd2.ua = 1; cd2.g_add = 1; cd2.inv_x = 1; cd2.cin = 2'd1; cd2.rc = f2_w[0]; end                          // neg
          10'd0, 10'd32: begin cd2.ua = 1; cd2.ub = 1; cd2.cmp = 1; cd2.cmps = xo == 10'd0; end
          10'd28:  begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.tt = 4'b1000; cd2.rc = f2_w[0]; end
          10'd60:  begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.tt = 4'b0100; cd2.rc = f2_w[0]; end
          10'd444: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.tt = 4'b1110; cd2.rc = f2_w[0]; end
          10'd412: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.tt = 4'b1101; cd2.rc = f2_w[0]; end
          10'd316: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.tt = 4'b0110; cd2.rc = f2_w[0]; end
          10'd124: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.tt = 4'b0001; cd2.rc = f2_w[0]; end
          10'd476: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.tt = 4'b0111; cd2.rc = f2_w[0]; end
          10'd284: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.tt = 4'b1001; cd2.rc = f2_w[0]; end
`ifdef RC_BREAK
          10'd24, 10'd536: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.slow = 1; cd2.sdir = xo == 10'd536; cd2.cls = 2'd2; end              // (planted: Rc dropped)
`else
          10'd24, 10'd536: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.slow = 1; cd2.sdir = xo == 10'd536; cd2.cls = 2'd2; cd2.rc = f2_w[0]; end   // slw, srw (v47: Rc)
`endif
          // (v47) sraw, srawi: the right shift with the sign filled in and CA; srawi's amount (SH, in sh) is y through the
          // head's immediate term, as the rotates' is
`ifdef NO_SRAWI_ROT
          10'd792, 10'd824: begin cd2.we = 1; cd2.ua = 1; cd2.ub = xo == 10'd792; cd2.slow = 1; cd2.sdir = 1; cd2.sx = 1; cd2.ca_we = 1; cd2.cls = 2'd2; cd2.rc = f2_w[0]; end
`else
          10'd792: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.slow = 1; cd2.sdir = 1; cd2.sx = 1; cd2.ca_we = 1; cd2.cls = 2'd2; cd2.rc = f2_w[0]; end
          // (v58) srawi on the rotator (2026-11-30, section 97's form): x rotated left by 32 - SH under the mask SH..31, the
          // sign under the rest (sx with rot), CA from the bits the mask leaves (the mask reversed); the rotate's class
          10'd824: begin cd2.we = 1; cd2.ua = 1; cd2.rot = 1; cd2.sx = 1; cd2.ca_we = 1; cd2.sh = 5'd0 - f2_w[15:11]; cd2.imm = maskf(f2_w[15:11], 5'd31);
                         cd2.cls = ROTF ? 2'd0 : 2'd1; cd2.rc = f2_w[0]; end
`endif
          10'd26:  begin cd2.we = 1; cd2.ua = 1; cd2.sx = 1; cd2.sz = 2'd2; cd2.cls = ROTF ? 2'd0 : 2'd1; cd2.rc = f2_w[0]; end                      // (v47) cntlzw: with the rotate
          10'd954, 10'd922: begin cd2.we = 1; cd2.ua = 1; cd2.tt = 4'b1100; cd2.sx = 1; cd2.sz = {1'b0, xo == 10'd922}; cd2.rc = f2_w[0]; end      // (v47) extsb, extsh: x, the sign over the rest
          // (v49) mullw(o), mulhw, mulhwu (late, class 2), divw(o), divwu(o) (class 3); mulhw / mulhwu take the OE bit as
          // today's core does (as plain mulhw / mulhwu); Rc and OE go to lrc / loe, not rc / oe (made late, not in M1 / EX)
          10'd235, 10'd747, 10'd75, 10'd587, 10'd11, 10'd523: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.md = 2'd1; cd2.cls = 2'd2;
            cd2.sz = xo[8:0] == 9'd235 ? 2'd0 : xo[8:0] == 9'd75 ? 2'd1 : 2'd2; cd2.lrc = f2_w[0]; cd2.loe = xo == 10'd747; end
          10'd491, 10'd1003, 10'd459, 10'd971: begin cd2.we = 1; cd2.ua = 1; cd2.ub = 1; cd2.md = 2'd2; cd2.cls = 2'd3;
            cd2.sz = xo[8:0] == 9'd491 ? 2'd0 : 2'd2; cd2.lrc = f2_w[0]; cd2.loe = xo[9]; end
          10'd23:  begin cd2.we = 1; cd2.ua = fa != 0; cd2.ub = 1; cd2.ld = 1; cd2.sz = 2'd2; cd2.cls = 2'd2; end                             // lwzx
          // (v50) group C (srnc in the package): lwbrx, lhbrx, lwarx (class 2, as lwz); stwbrx, sthbrx, stwcx. (CR0 as a compare's
          // field 0); dcbt, dcbtst, dcbst, dcbf as loads that write nothing, dcbz, dcbi as stores without data; icbi (its EA)
          10'd534, 10'd790, 10'd20: begin cd2.we = 1; cd2.ua = fa != 0; cd2.ub = 1; cd2.ld = 1; cd2.sz = xo == 10'd790 ? 2'd1 : 2'd2; cd2.cls = 2'd2;
                                      cd2.srn = xo == 10'd20 ? 4'b0010 : 4'b0001; end
          10'd662, 10'd918, 10'd150: begin cd2.ua = fa != 0; cd2.ub = 1; cd2.us = 1; cd2.st = 1; cd2.sz = xo == 10'd918 ? 2'd1 : 2'd2;
                                      cd2.srn = xo == 10'd150 ? 4'b0010 : 4'b0001; cd2.cmp = xo == 10'd150; cd2.crf = 3'd0; end
          10'd278, 10'd246, 10'd54, 10'd86: begin cd2.ua = fa != 0; cd2.ub = 1; cd2.ld = 1; cd2.sz = 2'd2;
                                      cd2.srn = {xo == 10'd86 || xo == 10'd54, xo != 10'd54, 2'b00}; end
          10'd1014: begin cd2.ua = fa != 0; cd2.ub = 1; cd2.st = 1; cd2.sz = 2'd2; cd2.srn = 4'b0100; end           // dcbz
          10'd470: begin cd2.ua = fa != 0; cd2.ub = 1; cd2.st = 1; cd2.sz = 2'd2; cd2.srn = 4'b1000; end   // dcbi (its privilege is the word decode's, d2: MSR[PR] is not known at the fill)
          10'd982: begin cd2.ua = fa != 0; cd2.ub = 1; cd2.srn = 4'b0100; end                                       // icbi: not translated
          10'd151: begin cd2.ua = fa != 0; cd2.ub = 1; cd2.us = 1; cd2.st = 1; cd2.sz = 2'd2; end                                           // stwx
          10'd55, 10'd87, 10'd119, 10'd279, 10'd311, 10'd343, 10'd375: begin      // (v38) lwzux, lbzx, lbzux, lhzx, lhzux, lhax, lhaux
            cd2.we = 1; cd2.ua = fa != 0; cd2.ub = 1; cd2.ld = 1; cd2.sz = xo == 10'd55 ? 2'd2 : (xo == 10'd87 || xo == 10'd119) ? 2'd0 : 2'd1;
            cd2.sx = xo == 10'd343 || xo == 10'd375; cd2.cls = cd2.sx ? 2'd3 : 2'd2;
            cd2.crk = {1'b0, xo == 10'd55 || xo == 10'd119 || xo == 10'd311 || xo == 10'd375}; cd2.more = cd2.crk[0];
          end
          10'd183, 10'd215, 10'd247, 10'd407, 10'd439: begin                      // (v38) stwux, stbx, stbux, sthx, sthux
            cd2.ua = fa != 0; cd2.ub = 1; cd2.us = 1; cd2.st = 1; cd2.sz = xo == 10'd183 ? 2'd2 : (xo == 10'd215 || xo == 10'd247) ? 2'd0 : 2'd1;
            cd2.crk = {1'b0, xo == 10'd183 || xo == 10'd247 || xo == 10'd439}; cd2.more = cd2.crk[0];
          end
          // (v39) addze, addme, subfze, subfme: y is 0 or -1, the carry in is CA
          10'd202, 10'd234, 10'd200, 10'd232, 10'd714, 10'd746, 10'd712, 10'd744: begin cd2.oe = xo[9]; cd2.we = 1; cd2.ua = 1; cd2.g_add = 1; cd2.cin = 2'd2; cd2.ca_we = 1; cd2.rc = f2_w[0];
            cd2.inv_x = xo[8:0] == 9'd200 || xo[8:0] == 9'd232; cd2.uimm = 1;
`ifdef ME_BREAK
            cd2.imm = 32'd0;
`else
            cd2.imm = {32{xo[8:0] == 9'd234 || xo[8:0] == 9'd232}};
`endif
          end
          10'd19:  begin cd2.we = 1; cd2.sprd = 1; cd2.sprn = 6'd35; cd2.cls = 2'd2; end                                  // (v41) mfcr: read in M1 like an SPR
          10'd512: begin cd2.cmp = 1; cd2.mcf = 1; end                                                    // (v42) mcrxr: a compare's field write; the field is {SO, OV, CA, 0}
          10'd144: begin cd2.rb = fd; cd2.ub = 1; cd2.mtc = 1; end                           // (v41) mtcrf
          10'd339: begin cd2.we = 1; cd2.g_add = 1; cd2.ylr = f2_w[20:11] == 10'h100; cd2.yctr = f2_w[20:11] == 10'h120;                  // mflr, mfctr
                         cd2.sprn = sprx(f2_w[20:11]); cd2.sprd = sprx(f2_w[20:11]) != 5'd7 && !cd2.sprn[4]; if (cd2.sprd) begin cd2.g_add = 0; cd2.cls = 2'd2; end
                         cd2.il2 = !(cd2.ylr || cd2.yctr || cd2.sprd); end      // (v36: the flag travels; it is not in front of the write flag)
          10'd83:  begin cd2.we = 1; cd2.sprd = 1; cd2.sprn = 5'd6; cd2.cls = 2'd2; end                                              // mfmsr
          10'd146: begin cd2.rb = fd; cd2.ub = 1; cd2.msrw = 1; end
          10'd4:   begin cd2.ua = 1; cd2.ub = 1; end      // (cpu-func) tw, mfsrin, mtsrin
          10'd659: cd2.ub = 1;
          10'd242: begin cd2.ub = 1; cd2.us = 1; end                                                              // mtmsr
          10'd210: begin cd2.rb = fd; cd2.ub = 1; cd2.mmw = 2'd1; cd2.srn = f2_w[19:16]; end                                       // mtsr
          10'd978, 10'd1010: begin cd2.ub = 1; cd2.mmw = 2'd2; cd2.ti = xo == 10'd1010; end                              // tlbld, tlbli
          10'd306: begin cd2.ub = 1; cd2.mmw = 2'd3; end                                                              // tlbie
          10'd467: begin cd2.rb = fd; cd2.ub = 1; cd2.lr_we = f2_w[20:11] == 10'h100; cd2.ctr_we = f2_w[20:11] == 10'h120;                // mtlr, mtctr
                         cd2.sprn = sprx(f2_w[20:11]); cd2.mtx = f2_w[20:11] == 10'h020; cd2.spw = sprx(f2_w[20:11]) != 5'd7 && cd2.sprn != 5'd10 && cd2.sprn != 5'd11 && !cd2.mtx;
                         cd2.il2 = !(cd2.lr_we || cd2.ctr_we || cd2.spw || cd2.mtx); end
          10'd535, 10'd567, 10'd599, 10'd631, 10'd663, 10'd695, 10'd727, 10'd759, 10'd983: if (FP) begin cd2.ua = fa != 0; cd2.ub = 1; end else cd2.ill = 1;      // (cpu-func) the FP X-form loads and stores
          default: cd2.ill = 1;
        endcase
      end
      default: cd2.ill = 1;
    endcase
    if (cd2.ill) begin cd2.we = 0; cd2.ua = 0; cd2.ub = 0; cd2.us = 0; end
  end
`ifndef PU_BREAK2
  always_ff @(posedge clk) if (!rst && f2_v && !f2_bad && f2_pu != {cd2.ua, cd2.ub, cd2.us}) $fatal(1, "the stored reads-a-register bits differ from the word's");
`endif
`endif
  // F2's events: the word is not the page's (or an injected miss); a branch predicted taken
  wire f2_okp = &f2_ph;
  assign f2_bad  = f2_v && !f2_xf && (!f2_pgok || (!f2_okp && !f2_ucw) || f2_ijm || f2_nf || (f2_unc && !f2_ucw));
  assign f2_soft = f2_v && !f2_xf && !f2_bad && (f2_pred || f2_ret) && !f2_bt;        // a branch predicted taken that the BTB did not turn
  assign f2_btw  = f2_v && !f2_xf && !f2_bad && f2_bt && !f2_pred;        // the BTB turned at a word that is not a taken branch
  assign f2_tgt  = f2_ret ? rs_rd : f2_pred ? f2_btgt : f2_pc + 30'd1;
  // (v74) the return stack: a branch with LK pushes the address after it, a return pops, bclrl does both in place;
  // a flush restores the pointer (the entries are not repaired: a wrong path's pushes may overwrite one).
  // (v76) worked from F3's registers, not from F2's word: the tag compare -> f2_bad -> the pointer was the one
  // failing path of probeG74 seed 1 (-0.363). A return in F2 right behind a call in F3 (a call the BTB turned, whose
  // routine starts with blr) reads the stack before the push and is caught in EX.
  wire         f3_go  = f3_v && !flush;
  wire         f3_ret = d.blr && d.pred;
  always_ff @(posedge clk) begin
    if (f3_go && d.lk) rsm[f3_ret ? f_sp : f_sp + RSW'(1)] <= d.imm[31:2];
    if (rst) f_sp <= '0;
`ifdef RSS_BREAK
    else if (flush) ;      // (planted: the pointer not restored)
`else
    else if (flush) f_sp <= exc_q ? c_sp : e_sp;
`endif
    else if (f3_go && d.lk && !f3_ret) f_sp <= f_sp + RSW'(1);
    else if (f3_go && f3_ret && !d.lk) f_sp <= f_sp - RSW'(1);
  end
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && f2_v && !f2_xf && f2_lkb != d2.lk) $fatal(1, "the stored bits' LK branch differs from the decode's");
`ifndef RSOFF
  always_ff @(posedge clk) if (!rst && f2_v && !f2_xf && f2_ret != (d2.blr && !d2.bcc && f2_w[25] && f2_w[23])) $fatal(1, "the stored bits' return differs from the decode's");
`endif
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && fr_q && !flush && !fr_go && (f2_bad || f2_soft || f2_btw)) $fatal(1, "an F2 event while a redirect waits");
  always_ff @(posedge clk) if (!rst && fr_c0 != (fr_cnt == 4'd0) && fr_q) $fatal(1, "the redirect count's zero flag differs");
`endif
  // F3: the BTB's target against the branch's own, a stage after the turn was trusted
  // (v20) ... decided in F2 beside the target's add, not after it: pc + disp == K exactly when, bit by bit,
  // pc ^ disp ^ K is the carry that equality so far implies; no carry chain, a register in front of F3's event
`ifdef TEQ_BREAK
  assign f3_bw   = f3_v && f3_bt && (!f3_teq && (d.tgt ^ f3_btt) != 30'd4);
`else
  assign f3_bw   = f3_v && f3_bt && !f3_teq;
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && f2_v && !f2_xf && f2_pred != (d2.br && !d2.blr && (f2_w[31:26] == 6'd18 || (d2.bo[4] && d2.bo[2]) || (d2.sp ^ f2_dv[1])))) $fatal(1, "the stored direction bits differ from the word's");
`endif
  always_ff @(posedge clk) d <= d2;
  wire [29:0] te_b = f2_pb[3] ? {{6{f2_w[25]}}, f2_w[25:2]} : {{16{f2_w[15]}}, f2_w[15:2]};
  wire [29:0] te_z = f2_bas ^ te_b ^ f2_btt;
  wire [29:0] te_g = (f2_bas & te_b) | ((f2_bas | te_b) & ~f2_btt);
  always_ff @(posedge clk) f3_teq <= te_z == {te_g[28:0], 1'b0};
`ifdef VERILATOR
`ifndef TEQ_BREAK
  always_ff @(posedge clk) if (!rst && f3_v && !(d.blr && d.pred) && f3_teq != (d.tgt == f3_btt)) $fatal(1, "the target's equality without the add differs");      // (v74: a return's d.tgt is the stack's address; the BTB never turns one into F3)
  always_ff @(posedge clk) if (!rst && f3_v && f3_bt && d.blr && d.pred) $fatal(1, "a return reached F3 as turned by the BTB");
`endif
`endif
  // the last four uops pushed: their destinations
  logic [3:0]      pd_we;
  logic [3:0][4:0] pd_rd;
  function automatic logic [3:0] pdist(input logic u, input logic [4:0] r);
    logic [3:0] m;
    for (int k = 0; k < 4; k++) m[k] = u && pd_we[k] && pd_rd[k] == r;
    pdist = {m[3] & ~m[2] & ~m[1] & ~m[0], m[2] & ~m[1] & ~m[0], m[1] & ~m[0], m[0]};
  endfunction
  uop_t dq;
  // (v38) stmw's later steps read rS + 1 .. rS + 3 from producers this history still names; from its fifth step on
  // every older producer has left WB. Each is kept as its step will see it: n places further back.
  wire [3:0] pm1 = pdist(1'b1, d.rs + 5'd1), pm2 = pdist(1'b1, d.rs + 5'd2), pm3 = pdist(1'b1, d.rs + 5'd3);
  always_comb begin dq = d; dq.da = pdist(d.ua, d.ra); dq.db = pdist(d.ub, d.rb); dq.ds = pdist(d.us, d.rs);
    dq.dm = d.crk == 2'd3 ? {pm3[0], 2'b00, pm2[1:0], 1'b0, pm1[2:0]} : 9'd0; end
  // (v38) the history after a cracked entry: an update form's two uops (rD's, then rA's); lmw's / stmw's last four
  logic [3:0]      pn_we;
  logic [3:0][4:0] pn_rd;
  wire  [2:0] d_k = d.rd[4:2] == 3'b111 && d.rd[1:0] != 2'd0 ? 3'd4 - {1'b0, d.rd[1:0]} : 3'd4;   // the uops of an lmw / stmw, four at most
  always_comb begin
    for (int j = 0; j < 4; j++) begin
      if (FP && d.fdw) begin      // (cpu-func) an FP double's two steps (and the update form's rA after them)
        if (j < 2 + int'(d.crk[0])) begin pn_we[j] = d.crk[0] && j == 0; pn_rd[j] = d.ra; end
        else begin pn_we[j] = pd_we[j - 2 - int'(d.crk[0])]; pn_rd[j] = pd_rd[j - 2 - int'(d.crk[0])]; end
      end else if (d.crk[1]) begin
        if (3'(j) < d_k) begin pn_we[j] = !d.crk[0]; pn_rd[j] = 5'd31 - 5'(j); end
        else begin pn_we[j] = pd_we[3'(j) - d_k]; pn_rd[j] = pd_rd[3'(j) - d_k]; end
      end else if (d.crk[0]) begin
        if (j == 0) begin pn_we[j] = 1'b1; pn_rd[j] = d.ra; end
        else if (j == 1) begin pn_we[j] = d.we; pn_rd[j] = d.rd; end
        else begin pn_we[j] = pd_we[j - 2]; pn_rd[j] = pd_rd[j - 2]; end
      end else begin
        if (j == 0) begin pn_we[j] = d.we; pn_rd[j] = d.rd; end
        else begin pn_we[j] = pd_we[j - 1]; pn_rd[j] = pd_rd[j - 1]; end
      end
    end
  end
  wire push = f3_v && !flush;
  always_ff @(posedge clk) begin
    if (rst || flush) pd_we <= '0;
`ifdef PN_BREAK
    else if (push) begin pd_we <= {pd_we[2:0], d.we}; pd_rd <= {pd_rd[2:0], d.rd}; end      // (planted: a cracked entry counted as one uop)
`else
    else if (push) begin pd_we <= pn_we; pd_rd <= pn_rd; end
`endif
  end

  // the queue: four entries, the head a register
  localparam int UW = $bits(uop_t);
  // every uop pushed is written to the MLAB; the head is a register beside its entry (hp), so the uop last issued
  // can be put back (undo_q: its entry is still there, and EX's register still holds it)
  (* ramstyle = "MLAB, no_rw_check" *) logic [UW-1:0] qm [0:7];
  logic [2:0] hp, wp;
  logic       h_v, qm_ne, undo_q;
  // (cpu-func c1) a uop's FP numbers as cf_fpx reads them: frA or frS, frB, frC, frD
  function automatic logic [19:0] fnum(input uop_t u); fnum = {u.st ? u.rd : u.ra, u.rb, u.imm[10:6], u.rd}; endfunction
  (* ramstyle = "MLAB, no_rw_check" *) logic [19:0] qf [0:7];
  logic [19:0] xf;
  uop_t       h, x1, ex;
  wire  [7:0] ex_fxm = fxm(ex);                 // (v45) mtcrf's mask in EX
  wire  [7:0] h_fxm = fxm(h);                   // (v89c) ... and in RR, for exm_q
  (* dont_merge *) logic [4:0] hr_a, hr_b, hr_s;   // the head's register fields again, for the GPR file alone
  wire  [2:0] hp1 = hp + 3'd1;
  assign x1 = qm[hp1];
  // (v38) a cracked entry stays at the head while its uops issue: the next step's uop is made from the head's
  // registers. An update form's second uop is "rA = the same sum"; lmw / stmw count the register and the offset.
  // Every producer is one uop further back at each step.
  uop_t hs;
  always_comb begin
    hs = h; hs.cont = 1'b1; hs.da = {h.da[2:0], 1'b0}; hs.db = {h.db[2:0], 1'b0};
`ifdef HS_BREAK
    hs.da = h.da; hs.db = h.db;      // (planted: the producers not moved a uop back)
`endif
    if (FP && h.fdw && !h.p4) begin hs.p4 = 1'b1; hs.more = h.crk[0]; end      // (cpu-func) an FP double's second word (EA + 4)
    else if (!h.crk[1]) begin hs.more = 1'b0; hs.we = 1'b1; hs.rd = h.ra; hs.ld = 1'b0; hs.st = 1'b0; hs.sx = 1'b0; hs.us = 1'b0; hs.ds = 4'd0; hs.cls = 2'd0; hs.g_add = 1'b1;
      hs.fp = 1'b0; hs.fdw = 1'b0; hs.p4 = 1'b0; hs.fsg = 1'b0; end
    else begin hs.rd = h.rd + 5'd1; hs.rs = h.rs + 5'd1; hs.imm = h.imm + 32'd4; hs.more = h.rd != 5'd30; hs.ds = {h.dm[2:0], 1'b0}; hs.dm = {3'd0, h.dm[8:3]}; end
`ifdef DM_BREAK
    if (h.crk[1]) hs.ds = 4'd0;      // (planted: stmw's later registers always from the register file)
`endif
  end
  wire        pop = issue && !h.more;
`ifdef UNPOP_BREAK
  wire        unpop = undo_q;
`else
  wire        unpop = undo_q && !ex.more;
`endif      // the uop taken back was its entry's last: the head goes back an entry
  wire  [2:0] qn_n = qn + {2'd0, push} - {2'd0, pop} + {2'd0, unpop};
  // (v60) the same count from terms without the flush (f3_v, issue_d): equal to qn_n whenever there is no flush, and the
  // flush clears the count at the register (flq -> issue / push -> the count -> h_v / qm_ne was 4-5 levels: -0.57 / -0.67)
`ifdef QNF_BREAK
  wire  [2:0] qn_d = qn + {2'd0, f3_v} - {2'd0, issue_d} + {2'd0, unpop};      // (planted: a step taken as a pop)
`else
  wire  [2:0] qn_d = qn + {2'd0, f3_v} - {2'd0, issue_d && !h.more} + {2'd0, unpop};
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && !flush && qn_d != qn_n) $fatal(1, "the queue's count without the flush differs");
`endif
  // (v44) qn == 0 is !h_v (both are made from qn_n), so the code is five inputs over issue_d
`ifdef HL_BREAK
  logic hl_brk = 1'b0; always_ff @(posedge clk) hl_brk <= !hl_brk;      // (planted: every other cycle the push after the last entry is not loaded)
`endif
`ifdef HL_BREAK
`define HLC (undo_q ? 3'd1 : (issue_d && h.more) ? 3'd2 : (issue_d && qm_ne) ? 3'd3 : (issue_d || !h_v) ? 3'd4 : 3'd0) & {3{!(hl_brk && issue_d && !qm_ne)}}
`else
`define HLC (undo_q ? 3'd1 : (issue_d && h.more) ? 3'd2 : (issue_d && qm_ne) ? 3'd3 : (issue_d || !h_v) ? 3'd4 : 3'd0)
`endif
`define HLE (undo_q ? 3'd1 : (issue_ek && h.more) ? 3'd2 : (issue_ek && qm_ne) ? 3'd3 : (issue_ek || !h_v) ? 3'd4 : 3'd0)
  (* keep = 1 *) wire [2:0] hl0 = `HLE;
  (* keep = 1 *) wire [2:0] hl1 = `HLE;
`undef HLE
  (* keep = 1 *) wire [2:0] hl2 = `HLC;
  (* keep = 1 *) wire [2:0] hl3 = `HLC;
`undef HLC
  function automatic logic [UW-1:0] hpick(input logic [2:0] c, input logic [UW-1:0] k, e, s, x, d);
    case (c) 3'd1: hpick = e; 3'd2: hpick = s; 3'd3: hpick = x; 3'd4: hpick = d; default: hpick = k; endcase
  endfunction
  localparam int Q1 = UW / 4, Q2 = UW / 2, Q3 = (3 * UW) / 4;
  wire [UW-1:0] hk = h, he = ex, hsw = hs, hx = x1, hd = dq;
  wire [UW-1:0] hp0 = hpick(hl0, hk, he, hsw, hx, hd), hp1w = hpick(hl1, hk, he, hsw, hx, hd),
                hp2 = hpick(hl2, hk, he, hsw, hx, hd), hp3 = hpick(hl3, hk, he, hsw, hx, hd);
  wire [UW-1:0] hn_w = {hp3[UW-1:Q3], hp2[Q3-1:Q2], hp1w[Q2-1:Q1], hp0[Q1-1:0]};
  // the register fields' copies for the GPR file follow the same choice (a step changes only rS)
  wire [4:0] hn_ra = hl0 == 3'd1 ? ex.ra : hl0 == 3'd3 ? x1.ra : hl0 == 3'd4 ? dq.ra : hr_a;
  wire [4:0] hn_rb = hl1 == 3'd1 ? ex.rb : hl1 == 3'd3 ? x1.rb : hl1 == 3'd4 ? dq.rb : hr_b;
  wire [4:0] hn_rs = hl2 == 3'd1 ? ex.rs : hl2 == 3'd2 ? hs.rs : hl2 == 3'd3 ? x1.rs : hl2 == 3'd4 ? dq.rs : hr_s;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && h_v != (qn != 3'd0)) $fatal(1, "the head's valid differs from the count");
  always_ff @(posedge clk) if (!rst && hn_w != (undo_q ? he : (issue_d && h.more) ? hsw : issue_d ? (qm_ne ? hx : hd) : (qn == 3'd0) ? hd : hk))
    $fatal(1, "the head's coded load differs from the priority it replaces");
`endif
  always_ff @(posedge clk) begin
    if (push) qm[wp] <= dq;
    // (cpu-func c1) the FP numbers of every entry again (qf), and x1's as a register (xf) for cf_fpx's read a cycle ahead
    if (push) qf[wp] <= fnum(dq);
    if (unpop) xf <= h_v ? fnum(h) : fnum(dq);                                   // the head taken back: the uop at the head is x1 again
                                                                                 // (none there: the push this cycle is)
    else if (pop) xf <= (push && wp == hp + 3'd2) ? fnum(dq) : qf[hp + 3'd2];     // x1 becomes the head: the entry after it
    else if (push && wp == hp1) xf <= fnum(dq);                                  // the queue held the head alone
    if (rst || flush) begin qn <= '0; hp <= '0; wp <= '0; h_v <= 1'b0; qm_ne <= 1'b0; qm_nef <= 1'b0; end
    else begin
      qn <= qn_d; h_v <= qn_d != 3'd0; qm_ne <= qn_d >= 3'd2; qm_nef <= qn_d >= 3'd2;      // (v60)
      if (push) wp <= wp + 3'd1;
`ifdef H_BREAK
      if (issue_d && !h.more) hp <= hp1; else if (unpop) hp <= hp - 3'd1;
`else
      if (pop) hp <= hp1; else if (unpop) hp <= hp - 3'd1;
`endif
    end
`ifdef HL_OLD
    if (undo_q) begin h <= ex; hr_a <= ex.ra; hr_b <= ex.rb; hr_s <= ex.rs; ht_a <= tgq && ex.ra[4:2] == 3'd0; ht_b <= tgq && ex.rb[4:2] == 3'd0; ht_s <= tgq && ex.rs[4:2] == 3'd0; end
    // (v24) the head's contents on a flush are not read (the queue is emptied and the head reloads from the push), so
    // the head's own load does not wait for the flush: exc_q -> the head's read addresses was next to the line
    else if (issue_d && h.more) begin h <= hs; hr_s <= hs.rs; ht_s <= tgq && hs.rs[4:2] == 3'd0; end
    else if (issue_d) begin h <= qm_ne ? x1 : dq; hr_a <= qm_ne ? x1.ra : dq.ra; hr_b <= qm_ne ? x1.rb : dq.rb; hr_s <= qm_ne ? x1.rs : dq.rs;
      ht_a <= tgq && (qm_ne ? x1.ra[4:2] : dq.ra[4:2]) == 3'd0; ht_b <= tgq && (qm_ne ? x1.rb[4:2] : dq.rb[4:2]) == 3'd0; ht_s <= tgq && (qm_ne ? x1.rs[4:2] : dq.rs[4:2]) == 3'd0; end
    else if (qn == 3'd0) begin h <= dq; hr_a <= dq.ra; hr_b <= dq.rb; hr_s <= dq.rs; ht_a <= tgq && dq.ra[4:2] == 3'd0; ht_b <= tgq && dq.rb[4:2] == 3'd0; ht_s <= tgq && dq.rs[4:2] == 3'd0; end
`else
    // (v44) the head's load as a coded choice (as v40's operand select): 0 keep, 1 EX's uop (undo), 2 the next step,
    // 3 the next entry, 4 the push; the code in four copies, each loading a quarter of the head
    h <= uop_t'(hn_w); hr_a <= hn_ra; hr_b <= hn_rb; hr_s <= hn_rs;
    if (hl0 != 3'd0 && hl0 != 3'd2) ht_a <= tgq && hn_ra[4:2] == 3'd0;
    if (hl1 != 3'd0 && hl1 != 3'd2) ht_b <= tgq && hn_rb[4:2] == 3'd0;
    if (hl2 != 3'd0) ht_s <= tgq && hn_rs[4:2] == 3'd0;
`endif
  end

  // ------------------------------------------------------------------------------------------- issue tracking
  // the last four uops issued (slot 0 the latest): where each is and whether its result can be taken
  logic [4:0][2:0] s_st;        // (a fifth slot, for the undo) 0 EX, 1 M1, 2 M2, 3 WB, 4 gone (the register file has it)
  logic [4:0][1:0] s_cl;
  logic [3:0]      s_nr;        // not ready for a uop that issues this cycle
  // a store's data comes later than its address: where the slot's uop stands as the store issues, for the classes
  // that are not ready then: a late result in M1 (taken as the store leaves EX), a late result in EX (as it leaves
  // M1), a mid result in EX (from M1's register as it leaves EX)
  logic [3:0]      s_l1, s_l2, s_l3;
  logic [1:0]      ex_sl;
  logic            m1_sl2, m1_fx, m2_fx;
  logic [3:0]      s_ex, s_m1, s_m2, s_wb, s_gn;
  logic [1:0]      drain_q;     // after a flush: the older uops' register writes
  logic            tgc_q, sw_q, bank_q;      // (v89) the TGPR swap (below, at the register file)
  (* dont_merge *) logic tgc_f, sw_f;       // (v89b) the same, for the shadow flops alone
  logic [1:0]      sw_k;
`ifdef SWB_BREAK
  wire             sw_blk = 1'b0;      // (planted: issue not held for the swap's rows)
`elsif SWL_BREAK
  // (planted with SWL, below: the hold on the designed schedule, c to c + 2, while the swap runs a cycle late)
  logic            swd1_q = 1'b0, swd2_q = 1'b0;
  always_ff @(posedge clk) begin swd1_q <= tgc_q; swd2_q <= swd1_q; end
  wire             sw_blk = tgc_q || swd1_q || swd2_q;
`else
  wire             sw_blk = tgc_q || (sw_q && sw_k != 2'd3);      // rows still to be written after this cycle
`endif
  logic            drain0_q;
  logic            ex_v, ex_dec, ex_live;
  uop_t            m1;                       // (declared here for the divide's hazard below)
  logic            m1_v;
  // (v49) a record or OE form of multiply / divide serializes: slot 0 (the latest issued) is one, and nothing issues
  // behind it while it is not ready (its class: a multiply from M2, a divide from WB), so its late CR0 / XER write
  // meets no younger writer and its readers take it as the first of them issues
  logic            s_ser;
  wire             h_ser = h.lrc || h.loe;
  logic            hz_q;        // the head may not issue this cycle (made the cycle before, from registers)
  // the one hold, a register, in five copies: issue, RR -> EX, EX -> M1, M1 -> M2, M2 -> WB
  (* dont_merge *) logic run_a, run_b, run_c, run_d, run_e;
  // (c12) the FP issue's own copies of the pipe's control registers (dont_merge: each loads only cf_fpx's logic, so no
  // copy reaches across the CPU; rc11: run_e 683, ex_v 143-302, exc_q 103-203, wb_exc 284-523 failing endpoints a
  // source, qm_ne 86 hops of 1.2 ns or more on rc10_s1)
  (* dont_merge *) logic run_ef, ex_vf, exc_qf, wb_excf, qm_nef;
  // (v58) one more copy for the head: run_ah for the head's own load (issue_d, the coded load and the queue's pointer),
  // run_a left to the slots and the hazards, each issue a LUT of its own beside the registers it loads (section 117: the
  // hold's copy into h_v / h.dm / hr_s / ht_s / qm_ne / s_l* / fs_* / hz_q, nine families)
  (* dont_merge *) logic run_ah;
  (* dont_merge *) logic run_q4, run_m4, run_wr;      // (v62) the hold for WB's four words, M2's four words, WB's result
  // (cpu-func) fz: the FP issue's hazard for the head (cf_fpx; combinational from its scoreboard and queue)
  logic fz;
  assign issue = h_v && !hz_q && run_a && !flush && drain0_q && !fz;
  (* keep = 1 *) wire issue_dk = h_v && !hz_q && run_ah && drain0_q && !fz;
  // (v82, margin item 1) a second copy of the head's hold and of the issue made from it, for two of the head's four
  // load codes (hl0, hl1: the low half of the head and the file's read registers hr_a, hr_b): run_ah -> hr_b / hr_a /
  // h.imm was the worst path of probeG78 seed 3 (-0.668) and fails in seven of fourteen fits (section 175)
  (* dont_merge *) logic run_ai;
`ifdef RAI_BREAK
  (* keep = 1 *) wire issue_ek = h_v && !hz_q && drain0_q;      // (planted: the second copy's issue without the hold)
`else
  (* keep = 1 *) wire issue_ek = h_v && !hz_q && run_ai && drain0_q && !fz;
`endif
  assign issue_d = issue_dk;
`ifdef COV38
  int cov38a, cov38b, cov38c, cov38d, cov38e, cov38f; logic cov_li;
  always_ff @(posedge clk) if (!rst) begin
    if (issue && h.cont && h.crk == 2'd3 && |h.ds) begin cov38a <= cov38a + 1; if (cov38a == 0 || cov38a == 99 || cov38a == 9999) $display("COV38 a later stmw step with its data's producer in flight: %0d", cov38a + 1); end
    if (issue && h.more && hz_step) begin cov38b <= cov38b + 1; if (cov38b == 0 || cov38b == 99 || cov38b == 9999) $display("COV38 a step held for a producer: %0d (crk %0d st %b da %b db %b ds %b nr_i %b n3_i %b)", cov38b + 1, h.crk, hs.st, hs.da, hs.db, hs.ds, nr_i, n3_i); end
    if (issue && h.cont && h.crk == 2'd3 && !fs_s[4]) begin cov38d <= cov38d + 1; if (cov38d == 0 || cov38d == 99 || cov38d == 9999) $display("COV38 a later stmw step's data taken from a stage: %0d (select %b)", cov38d + 1, fs_s); end
    cov_li <= issue; if (issue && h.cont && h.crk == 2'd3 && cov_li) begin cov38e <= cov38e + 1; if (cov38e == 0 || cov38e == 99 || cov38e == 9999) $display("COV38 stmw steps in successive cycles: %0d", cov38e + 1); end
    if (h_v && h.cont && h.crk == 2'd3 && !issue) begin cov38f <= cov38f + 1; if (cov38f == 0 || cov38f == 99 || cov38f == 9999) $display("COV38 a later stmw step waiting: %0d hz %b run %b drain %b flush %b", cov38f + 1, hz_q, run_a, drain0_q, flush); end
    if (issue && h.cont && h.crk == 2'd3) begin cov38c <= cov38c + 1; if (cov38c == 0 || cov38c == 99 || cov38c == 9999) $display("COV38 later stmw steps: %0d", cov38c + 1); end
  end
`endif
`ifdef COV41
  int cov41a, cov41b;
  always_ff @(posedge clk) if (!rst) begin
    if (issue && qm_ne && h.rc && x1.crl && (x1.bi[4:2] == 3'd0 || (!x1.mcf && x1.rb[4:2] == 3'd0))) begin cov41a <= cov41a + 1; if (cov41a == 0 || cov41a == 99 || cov41a == 9999) $display("COV41 a CR logical on field 0 behind a record form, next in the queue: %0d", cov41a + 1); end
    if (issue && h.rc && !qm_ne && push && dq.crl) begin cov41b <= cov41b + 1; if (cov41b == 0 || cov41b == 99) $display("COV41 the same, straight from the push: %0d", cov41b + 1); end
  end
`endif
`ifdef COV24
  int cov24;
  always_ff @(posedge clk) if (!rst && flush && issue_d) begin cov24 <= cov24 + 1; if (cov24 == 0 || cov24 == 99 || cov24 == 9999) $display("COV24 flush with the head's load: %0d", cov24 + 1); end
`endif      // (v24) issue without the flush, for loads whose value a flush makes unread
  function automatic logic [2:0] adv(input logic [2:0] s); adv = s == 3'd4 ? 3'd4 : s + 3'd1; endfunction
`ifdef CRRD_BREAK
  function automatic logic crrd(input uop_t u); crrd = u.br && !u.bo[4] && u.bi[4:2] == 3'd0; endfunction
`else
  // (v41) ... and a CR logical that reads field 0 (mcrf: its source field alone). (v43) BT is written as a bit and not
  // read, so a CR logical whose BT alone is in field 0 does not wait
  function automatic logic crrd(input uop_t u);
    crrd = (u.br && !u.bo[4] && u.bi[4:2] == 3'd0) || (u.crl && (u.bi[4:2] == 3'd0 || (!u.mcf && u.rb[4:2] == 3'd0)));
  endfunction
`endif
  // both next states of the slots: with an issue and without
  logic [4:0][2:0] st_i, st_n;
  logic [4:0][1:0] cl_i, cl_n;
  logic [3:0]      nr_i, nr_n, n3_i, n3_n;
  logic [4:0][3:0] fi, fn;                   // [source][slot], for either next state
  always_comb begin
    for (int k = 0; k < 4; k++) begin
      if (k == 0) begin st_i[k] = 3'd0; cl_i[k] = h.cls; end
      else begin st_i[k] = adv(s_st[k - 1]); cl_i[k] = s_cl[k - 1]; end
      st_n[k] = adv(s_st[k]); cl_n[k] = s_cl[k];
      // (v31) class 3 (the sign-extending loads) is ready only from WB
`ifdef LHA_BREAK
      nr_i[k] = (st_i[k] == 3'd0 && cl_i[k] != 2'd0) || (st_i[k] == 3'd1 && cl_i[k][1]);
`else
      nr_i[k] = (st_i[k] == 3'd0 && cl_i[k] != 2'd0) || (st_i[k] == 3'd1 && cl_i[k][1]) || (st_i[k] == 3'd2 && cl_i[k] == 2'd3);
`endif
      n3_i[k] = cl_i[k] == 2'd3 && st_i[k] <= 3'd2; n3_n[k] = cl_n[k] == 2'd3 && st_n[k] <= 3'd2;
`ifdef LHA_BREAK
      nr_n[k] = (st_n[k] == 3'd0 && cl_n[k] != 2'd0) || (st_n[k] == 3'd1 && cl_n[k][1]);
`else
      nr_n[k] = (st_n[k] == 3'd0 && cl_n[k] != 2'd0) || (st_n[k] == 3'd1 && cl_n[k][1]) || (st_n[k] == 3'd2 && cl_n[k] == 2'd3);
`endif
      fi[0][k] = st_i[k] == 3'd0 && cl_i[k] == 2'd0; fn[0][k] = st_n[k] == 3'd0 && cl_n[k] == 2'd0;
      for (int j = 1; j < 5; j++) begin fi[j][k] = st_i[k] == 3'(j); fn[j][k] = st_n[k] == 3'(j); end
    end
    st_i[4] = adv(s_st[3]); cl_i[4] = s_cl[3]; st_n[4] = adv(s_st[4]); cl_n[4] = s_cl[4];
  end
  // an operand's source as its uop will find it next cycle: {register file, WB, M2, M1, EX's result}
  function automatic logic [4:0] fsel(input logic [3:0] dd, input logic u, input logic [4:0][3:0] f);
    fsel = {u && (dd == 4'd0 || |(dd & f[4])), |(dd & f[3]), |(dd & f[2]), |(dd & f[1]), |(dd & f[0])};
  endfunction
  logic [4:0] fs_x, fs_y, fs_s;
  logic       fsg_x, fsg_y, fsg_s;           // EX's result is the source and EX's uop an add: the sum's own gate
  // the head's hazard as it will stand next cycle: the head staying, the next entry moving up behind an issue, or
  // a uop straight from the push (which waits a cycle if it depends on anything in flight)
  // (v31) ... except for a sign-extending load's: its data is not taken late
`ifdef LHS_BREAK
  wire hz_stay0 = |((h.da | h.db | (h.st ? 4'd0 : h.ds)) & nr_n);
`else
  wire hz_stay0 = |((h.da | h.db | (h.st ? 4'd0 : h.ds)) & nr_n) || (h.st && |(h.ds & n3_n));
`endif
  //                  // (a store does not wait for its data)
`ifdef LHS_BREAK
  wire hz_n3 = 1'b0;
`else
  wire hz_n3 = x1.st && |(x1.ds & n3_i);
`endif
  wire hz_new0 = (|((x1.da | x1.db | (x1.st ? 4'd0 : x1.ds)) & nr_i)) || hz_n3 || ((x1.ylr || x1.yctr) && (h.lr_we || h.ctr_we || (h.br && !h.bo[2]))) ||
                 (crrd(x1) && h.rc);
  wire hz_byp  = (|(dq.da | dq.db | dq.ds)) || dq.ylr || dq.yctr || crrd(dq);
  // (v49) behind a serializer (h_ser as it issues; s_ser while it is slot 0 and not ready), and a divide behind a
  // divide: the divider is started as a divide leaves EX, so a second may not leave EX while the first is in M1 or
  // waits in M2: it is not issued while the first is in EX or M1 (one in M2 that waits takes the issue back itself).
  // Next cycle's EX is the uop issuing now, next cycle's M1 EX's uop; in a hold (the push's case alone is made
  // then) the stages stand.
  // (md is never 3: a field's bit is its test)
  wire ex_dv = ex_v && ex.md[1];
  wire m1_dv = m1_v && m1.md[1];
`ifdef SER_BREAK
  wire hz_ser_i = 1'b0, hz_ser_n = 1'b0, hz_ser_h = 1'b0;      // (planted: no serialization)
`else
  wire hz_ser_i = h_ser, hz_ser_n = s_ser && nr_n[0], hz_ser_h = s_ser && (run_a ? nr_n[0] : s_nr[0]);
`endif
`ifdef DVS_BREAK
  wire hz_dv_s = 1'b0, hz_dv_i = 1'b0, hz_dv_p = 1'b0, hz_dv_h = 1'b0;      // (planted: a divide issued behind a divide in flight)
`else
  wire hz_dv_s = h.md[1] && ex_dv;
  wire hz_dv_i = x1.md[1] && (h.md[1] || ex_dv);
  wire hz_dv_p = dq.md[1] && (h.md[1] || ex_dv);
  wire hz_dv_h = dq.md[1] && (ex_dv || (!run_a && m1_dv));
`endif
  wire hz_new  = hz_new0 || hz_ser_i || hz_dv_i;
  wire hz_bpi  = hz_byp || hz_ser_i || hz_dv_p;               // the push behind an issue
  wire hz_bpn  = hz_byp || hz_ser_h || hz_dv_h;               // the push, nothing issued (also in a hold)
  wire hz_stay = hz_stay0 || hz_ser_n || hz_dv_s;
  // (v38) the next step of the head's own entry
`ifdef HZS_BREAK
  wire hz_step = 1'b0;
`else
  wire hz_step = (|((hs.da | hs.db | (hs.st ? 4'd0 : hs.ds)) & nr_i)) || (hs.st && |(hs.ds & n3_i));
`endif
`ifdef VERILATOR
  // (v31) a store never leaves RR with its data owed by a sign-extending load that is not yet at M2 (it takes such
  // data from WB like any consumer, never late)
  always_ff @(posedge clk) if (!rst && issue && h.st) for (int k = 0; k < 4; k++)
    if (h.ds[k] && s_cl[k] == 2'd3 && s_st[k] <= 3'd1) $fatal(1, "a store issued ahead of a sign-extending load's data");
`endif
  // (c11) the slot registers' next value with an issue (sb_i) and without (sb_n), the undo first in both
  localparam int SBW = 5 * 3 + 5 * 2 + 9 * 4;
  logic [SBW-1:0] sb_i, sb_n, sb_u, sb_h;
  function automatic logic [SBW-1:0] sb_of(input logic [4:0][2:0] st, input logic [4:0][1:0] cl, input logic [3:0] nr);
    logic [3:0] l1, l2, l3, xe, m1, m2, wb, gn;
    for (int k = 0; k < 4; k++) begin
      l1[k] = st[k] == 3'd1 && cl[k] == 2'd2; l2[k] = st[k] == 3'd0 && cl[k] == 2'd2; l3[k] = st[k] == 3'd0 && cl[k] == 2'd1;
      xe[k] = st[k] == 3'd0 && cl[k] == 2'd0; m1[k] = st[k] == 3'd1; m2[k] = st[k] == 3'd2; wb[k] = st[k] == 3'd3; gn[k] = st[k] == 3'd4;
    end
    sb_of = {st, cl, nr, l1, l2, l3, xe, m1, m2, wb, gn};
  endfunction
  always_comb begin
    logic [4:0][2:0] ust; logic [4:0][1:0] ucl; logic [3:0] unr;
    // the undo: every slot steps down (the stages are as they stand)
    for (int k = 0; k < 4; k++) begin
      ust[k] = s_st[k + 1]; ucl[k] = s_cl[k + 1];
      unr[k] = (s_st[k + 1] == 3'd0 && s_cl[k + 1] != 2'd0) || (s_st[k + 1] == 3'd1 && s_cl[k + 1][1]) || (s_st[k + 1] == 3'd2 && s_cl[k + 1] == 2'd3);
    end
    ust[4] = 3'd4; ucl[4] = s_cl[4];
    sb_u = sb_of(ust, ucl, unr);
    sb_h = {s_st, s_cl, s_nr, s_l1, s_l2, s_l3, s_ex, s_m1, s_m2, s_wb, s_gn};
    sb_i = undo_q ? sb_u : sb_of(st_i, cl_i, nr_i);
    sb_n = undo_q ? sb_u : run_a ? sb_of(st_n, cl_n, nr_n) : sb_h;
  end
  always_ff @(posedge clk) begin
    if (rst) begin
      for (int k = 0; k < 5; k++) begin s_st[k] <= 3'd4; s_cl[k] <= '0; end
      s_l1 <= '0; s_l2 <= '0; s_l3 <= '0; s_nr <= '0; s_ex <= '0; s_m1 <= '0; s_m2 <= '0; s_wb <= '0; s_gn <= '1; drain_q <= '0; drain0_q <= 1'b1; hz_q <= 1'b0; s_ser <= 1'b0;
    end else begin
      // (v89) ... and not before the TGPR swap's last row is written: an issue reads the rows from the cycle after it
      if (flush) begin drain_q <= 2'd2; drain0_q <= 1'b0; end
      else if (run_a && drain_q != 0) begin drain_q <= drain_q - 2'd1; drain0_q <= drain_q == 2'd1 && !sw_blk && !(BUS && dsw_act); end
      else if (drain_q == 0 && !drain0_q && !sw_blk && !(BUS && dsw_act)) drain0_q <= 1'b1;
      if (undo_q) hz_q <= 1'b1;                 // the uop put back waits a cycle for its selects
      else if (issue) hz_q <= h.more ? hz_step : qm_ne ? hz_new : hz_bpi;
      else if (qn == 0) hz_q <= hz_bpn;
      else if (run_a) hz_q <= hz_stay;
      // (v49) slot 0 a serializer: set as one issues, cleared by the next issue, an undo or a flush
      if (flush || undo_q) s_ser <= 1'b0; else if (issue) s_ser <= h_ser;
      // (a uop straight from the push issues at once only with no producer in flight: the register file)
      if (issue && h.more) begin fs_x <= fsel(hs.da, hs.ua, fi); fs_y <= fsel(hs.db, hs.ub, fi); fs_s <= fsel(hs.ds, hs.us, fi); fsg_x <= 1'b0; fsg_y <= 1'b0; fsg_s <= 1'b0; end
      else if (issue && qm_ne) begin fs_x <= fsel(x1.da, x1.ua, fi); fs_y <= fsel(x1.db, x1.ub, fi); fs_s <= fsel(x1.ds, x1.us, fi);
        fsg_x <= h.g_add && |(x1.da & fi[0]); fsg_y <= h.g_add && |(x1.db & fi[0]); fsg_s <= h.g_add && |(x1.ds & fi[0]); end
      else if (issue || qn == 0) begin fs_x <= {dq.ua, 4'd0}; fs_y <= {dq.ub, 4'd0}; fs_s <= {dq.us, 4'd0}; fsg_x <= 1'b0; fsg_y <= 1'b0; fsg_s <= 1'b0; end
      else if (run_a) begin fs_x <= fsel(h.da, h.ua, fn); fs_y <= fsel(h.db, h.ub, fn); fs_s <= fsel(h.ds, h.us, fn); fsg_x <= 1'b0; fsg_y <= 1'b0; fsg_s <= 1'b0; end
      // (c11) every slot register chosen by the issue last: both next states (sb_i with an issue, sb_n without) are made
      // from registers beside the issue, each with the undo first and the hold in sb_n (rc10: a_p -> fz -> the issue ->
      // st -> s_l1 -> s_l3, five LUTs behind the issue, -2.91)
      {s_st, s_cl, s_nr, s_l1, s_l2, s_l3, s_ex, s_m1, s_m2, s_wb, s_gn} <= issue ? sb_i : sb_n;
    end
  end

  // ------------------------------------------------------------------------------------------------------ RR
  logic [31:0] rf_a, rf_b, rf_s;
  logic        wb_v, wb_we;
  logic [4:0]  wb_rd;
  logic [31:0] wb_res;
  // (v33) MSR[TGPR]: GPR0-3 are the shadows; the bit is made as the head loads (a change of MSR empties the queue)
  // (v53) the write address through a LUT of its own: wb_rd straight into the MLABs' write-address registers failed hold
  // by 0.015 / 0.040 ns at the slow corners (probeZ52 seed 1, into mem_s); the LUT is the delay the hold wants
`ifdef RFW_BREAK
  wire [4:0] wb_rdk = {wb_rd[4:1], 1'b0};      // (planted: the write address's low bit lost)
`else
  (* keep = 1 *) wire [4:0] wb_rdk = wb_rd;
`endif
  // (v57) the rebuild's own copy of the register file (cf_regfile, below): the 32 GPRs in MLABs 32 deep and the four
  // TGPR shadows in flip-flops, read apart (rf_*t). A shadow read is taken through the "others" choice (ot_*), so the
  // MLAB's word goes into the operand choice with no mux in front: hr_a -> the 64-deep file's two halves and their
  // mux -> nx_x -> op_x / op_xb failed on all three probeZ55 seeds (-0.06 to -0.20).
  // (v61) x's and y's ports read at the head's numbers now, as v59 (v60's read a cycle early took its address from the
  // cycle's own issue decision: hz_q / h_v -> issue_d -> the head's load code -> hn_ra -> the MLAB -> rf_qa, 5-7 levels,
  // -26 ns summed over probeZ60). The head's numbers (hr_a / hr_b) are registers loaded by the decision a cycle ahead.
  wire         rf_we = wb_we && wb_v && run_e;
  // (v60) MSR[TGPR] for the file's write as a copy of its own a cycle behind (msr_q -> the shadows' write was -0.51 ns):
  // MSR changes only at a flush's entry, and no uop reaches WB's write within a cycle of it (checked at every write)
  (* dont_merge *) logic tgw_q;
`ifdef TGW_BREAK
  always_ff @(posedge clk) tgw_q <= 1'b0;      // (planted: the shadows never written)
`else
  always_ff @(posedge clk) tgw_q <= msr_q[17];
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && wb_we && wb_v && run_e && tgw_q != msr_q[17]) $fatal(1, "MSR[TGPR]'s copy differs at a write");
`endif
  // (v89) the bank swap. tgc_q: this flush changes MSR[TGPR] (made in exc_q's branch, from the terms MSR's write uses);
  // the swap's cycles are tgc_q's (the flush's own) and sw_q's three after it, rows 0, 1, 2, 3 in turn (sw_k); bank_q is
  // the bank the rows hold. The drain is three for such a flush, so issue cannot come before the fourth cycle after it.
`ifdef SWL_BREAK
  // (planted: the swap started a cycle late, from MSR's change, as the first form of NOTES 137 did)
  logic       swl_q;
  always_ff @(posedge clk) swl_q <= tgc_q;
  wire        sw_a = swl_q;
`else
  wire        sw_a = tgc_q;
`endif
  always_ff @(posedge clk)
    if (rst) begin sw_q <= 1'b0; sw_f <= 1'b0; sw_k <= 2'd0; bank_q <= 1'b0; end
    else if (sw_a) begin sw_q <= 1'b1; sw_f <= 1'b1; sw_k <= 2'd1; end
    else if (sw_q) begin sw_k <= sw_k + 2'd1; if (sw_k == 2'd3) begin sw_q <= 1'b0; sw_f <= 1'b0; bank_q <= !bank_q; end end
  cf_regfile89b u_rf (.clk, .ra(hr_a), .rb(hr_b), .rs(hr_s), .qa(rf_a), .qb(rf_b), .qs(rf_s),
                     .we(wb_we && wb_v && run_e), .wa(wb_rd), .wd(wb_res), .sw_a, .sw_b(sw_q), .sw_fa(tgc_f), .sw_fb(sw_f), .sw_k, .bank(bank_q));
`ifdef VERILATOR
  // the swap against what it serves: MSR's change foretold right; no issue, WB write or flush during a swap; the rows'
  // bank is MSR[TGPR]'s outside one
  logic tgm_p = 1'b0, tgc_d = 1'b0;
  always_ff @(posedge clk) begin
    tgm_p <= msr_q[17]; tgc_d <= tgc_q;
    if (!rst && (msr_q[17] != tgm_p) != tgc_d) $fatal(1, "the TGPR change foretold differs from MSR's");
    if (!rst && issue && (sw_a || sw_q)) $fatal(1, "an issue during the TGPR swap");
    if (!rst && wb_we && wb_v && run_e && (sw_a || sw_q)) $fatal(1, "a register write during the TGPR swap");
    if (!rst && exc_q && sw_q) $fatal(1, "an exception's flush during the TGPR swap");
    if (!rst && {tgc_f, sw_f} != {tgc_q, sw_q}) $fatal(1, "the swap's copy for the flops differs");
    if (!rst && !sw_q && !sw_a && bank_q != msr_q[17]) $fatal(1, "the rows' bank differs from MSR[TGPR] outside a swap");
  end
  int tgs_n = 0, tgb_n = 0; logic [1:0] d85_q = 2'd0; logic d850_q = 1'b1;
  always_ff @(posedge clk) begin
    if (!rst && tgc_q) tgs_n <= tgs_n + 1;
    if (flush) begin d85_q <= 2'd2; d850_q <= 1'b0; end else if (run_a && d85_q != 0) begin d85_q <= d85_q - 2'd1; d850_q <= d85_q == 2'd1; end
    if (!rst && h_v && !hz_q && run_a && !flush && d850_q && !drain0_q) tgb_n <= tgb_n + 1;
  end
  // the swap's kinds (in its first cycle, exc_q's, from what MSR's write uses), the nearest following flush and issue,
  // and r0-r3 read by the first issue after a swap
  int tk_n [0:4] = '{0, 0, 0, 0, 0}; int sx_min = 99, si_min = 99, sx_d = 99, si_d = 99, r03_n = 0;
  always_ff @(posedge clk) if (!rst) begin
    if (tgc_q) begin
      if (wb_x == 2'd1 && x_tm) tk_n[0] <= tk_n[0] + 1;           // a TLB miss's entry: 0 -> 1
      else if (wb_x == 2'd1) tk_n[1] <= tk_n[1] + 1;               // another exception taken with TGPR set: 1 -> 0
      else if (wb_x == 2'd2) tk_n[2] <= tk_n[2] + 1;               // rfi: 1 -> 0
      else if (wb.msrw) tk_n[3] <= tk_n[3] + 1;                    // mtmsr
      else tk_n[4] <= tk_n[4] + 1;
      sx_d <= 1; si_d <= 1;
    end else begin
      if (sx_d < 99) sx_d <= sx_d + 1; if (si_d < 99) si_d <= si_d + 1;
      if (exc_q && sx_d < 99) begin if (sx_d < sx_min) sx_min <= sx_d; sx_d <= 99; end
      if (issue && si_d < 99) begin if (si_d < si_min) si_min <= si_d; si_d <= 99;
        if ((h.ua && h.ra[4:2] == 3'd0) || (h.ub && h.rb[4:2] == 3'd0) || (h.us && h.rs[4:2] == 3'd0)) r03_n <= r03_n + 1; end
    end
  end
  final $display("COV89 TGPR swaps %0d (TLB entry %0d, exception out of TGPR %0d, rfi %0d, mtmsr %0d, other %0d); issues held by the swap alone %0d; nearest flush after a swap's start %0d, nearest issue %0d; first issues reading r0-r3 %0d",
                 tgs_n, tk_n[0], tk_n[1], tk_n[2], tk_n[3], tk_n[4], tgb_n, sx_min, si_min, r03_n);
`endif

  logic [31:0] m2_val, ex_fast, lr_q, ctr_q;
  logic [31:0] m2_res, m2_word;           // (v64) declared here for y's grouped choice
  (* dont_merge *) logic [31:0] m2_wm;
  // (v59, form A) M1's result in two registers, the rotate's class (rotate, srawi, cntlzw: mid at ROTF 0) and
  // the fast class (sum, logical, extends), OR-ed where read: the class OR and cntlzw's last levels leave EX's cycle,
  // and each reader's AND-OR takes one more input (ot_x / ot_y / ot_s stay one LUT a bit). At ROTF 1 m1_rr is zero.
  logic [31:0] m1_rr, m1_rf;
  logic [5:0]  m1_cz;           // (v60) cntlzw's count, a register of its own (v59: it shared rcv_'s last LUTs with the rotate)
`ifdef MRS_BREAK
  wire  [31:0] m1_res = m1_rf;                             // (planted: the rotate's class left out of M1's value)
`else
`ifdef CZ_BREAK
  wire  [31:0] m1_res = m1_rr | m1_rf;                     // (planted: cntlzw's register left out)
`else
  wire  [31:0] m1_res = m1_rr | m1_rf | {26'd0, m1_cz};
`endif
`endif
  // the operand selects come from registers (fs_*); EX's result and M2's value join last
  // (v40) the operand selects as a four-way choice by a two-bit code, so that the register file's word, EX's sum
  // and EX's logic result each pass one LUT into the operand registers (as an AND-OR behind "pre" the file's word
  // passed three: probeZ38 seed 3, hr_b -> op_ya at the line). The sources are one-hot, so the choice is the OR.
  // "ot": every other source (M2's value, M1's and WB's registers, the immediate, LR, CTR).
  // (v89) no shadow here any more (the rows hold the bank MSR[TGPR] names). M2's value for the operand LUTs from copies of
  // M2's registers of their own (m2_rx, m2_wx: read by nothing else, so placed for these LUTs and shared with no M2
  // logic); x's and s's others one LUT: M2's group, M1's value, WB's register (two LUTs from WB to the operand)
  wire  [31:0] m2_rx = m2_res;      // (v89b) M2's register itself: its copy cost its D path more than it gave
`ifdef NOM2X
  wire  [31:0] m2_wx = m2_word;
`else
  (* dont_merge *) logic [31:0] m2_wx;
`endif
`ifdef YGR_BREAK
  wire  [31:0] m2_gx = m2_wx;      // (planted: the load word's gate left out)
`else
  wire  [31:0] m2_gx = m2_wx & m2_wm;
`endif
  // (v89c) M2's value for the operands made once, with no select in it; each port's M2 select joins in its last LUT
  (* keep = 1 *) wire [31:0] om_v = m2_rx | m2_gx;
  wire  [31:0] om_x = {32{fl_x}} & om_v;
`ifdef OMY_BREAK
  wire  [31:0] om_y = {32{fl_x}} & om_v;      // (planted: y's M2 gate from x's select)
`else
  wire  [31:0] om_y = {32{fl_y}} & om_v;
`endif
  wire  [31:0] om_s = {32{fl_s}} & om_v;
`ifdef WBX_BREAK
  (* keep = 1 *) wire [31:0] ot_x = om_x | ({32{fs_x[1]}} & m1_res);      // (planted: WB's term left out of x's others)
`else
  (* keep = 1 *) wire [31:0] ot_x = om_x | ({32{fs_x[1]}} & m1_res) | ({32{fs_x[3]}} & wb_res);
`endif
  // (v47) ... and the rotates' and srawi's amount, the uop's sh, as y's low five bits when y reads no register (rlwinm,
  // rlwimi, srawi; rlwnm and the shifts by a register read rB): the rotator and the shift take their amount from y alone
  // (v64) y's others in two kept groups of six inputs, M2's value taken apart (m2_res, m2_word under its gate m2_wm) into the
  // first: m2_word -> oa_y -> ot_y -> nx_yb, three levels (v62: m2_word -> m2_val -> a shared AND-OR -> ot_y -> nx_yb,
  // four; m2_wm -> op_y +0.07 ns at 140 in probeZ62n). The cycle: RR (the issue cycle), M2's word and its gate registers,
  // the head's immediate, LR and CTR, WB's register and the shadow (ot_yw, as v62); shared with x's and s's choices, which
  // keep m2_val (three levels already).
  // (v89) y: M2's group, M1's value (its own LUT), the immediate / LR / CTR, and WB's register straight into the last LUT
  (* keep = 1 *) wire [31:0] m1o_y = {32{fs_y[1]}} & m1_res;
  (* keep = 1 *) wire [31:0] ob_y = ({32{h.uimm}} & h.imm) | ({32{h.ylr}} & lr_q) | ({32{h.yctr}} & ctr_q);
  (* keep = 1 *) wire [31:0] ot_y = om_y | m1o_y | ob_y | ({32{fs_y[3]}} & wb_res) | {27'd0, {5{!h.ub && (h.rot || h.slow)}} & h.sh};
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && ot_y != (({32{fl_y}} & m2_val) | ({32{fs_y[1]}} & m1_res) | ({32{fs_y[3]}} & wb_res) |
                      ({32{h.uimm}} & h.imm) | ({32{h.ylr}} & lr_q) | ({32{h.yctr}} & ctr_q) | {27'd0, {5{!h.ub && (h.rot || h.slow)}} & h.sh}))
    $fatal(1, "y's others in groups differ from the AND-OR");
`endif
  (* keep = 1 *) wire [31:0] ot_s = om_s | ({32{fs_s[1]}} & m1_res) | ({32{fs_s[3]}} & wb_res);
`ifdef VERILATOR
  // the others against v85's, the shadow's term gone (the rows hold it); the copies against M2's registers
  always_ff @(posedge clk) if (!rst && ({ot_x, ot_s} != {({32{fl_x}} & m2_val) | ({32{fs_x[1]}} & m1_res) | ({32{fs_x[3]}} & wb_res),
                                                       ({32{fl_s}} & m2_val) | ({32{fs_s[1]}} & m1_res) | ({32{fs_s[3]}} & wb_res)}))
    $fatal(1, "x's or s's others differ from the AND-OR");
  always_ff @(posedge clk) if (!rst && {m2_rx, m2_wx} != {m2_res, m2_word}) $fatal(1, "M2's copies for the operands differ from M2's registers");
`endif
  wire        fx_x = fs_x[0], fx_y = fs_y[0], fx_s = fs_s[0];
  wire        fl_x = fs_x[2], fl_y = fs_y[2], fl_s = fs_s[2];
`ifdef VERILATOR
  // against the selects made in the cycle itself from the slots' registered flags
  function automatic logic [4:0] fold(input logic [3:0] dd, input logic u);
    fold = {u && (dd == 4'd0 || |(dd & s_gn)), |(dd & s_wb), |(dd & s_m2), |(dd & s_m1), |(dd & s_ex)};
  endfunction
  always_ff @(posedge clk)
    if (!rst && issue && {fs_x, fs_y, fs_s} != {fold(h.da, h.ua), fold(h.db, h.ub), fold(h.ds, h.us)})
      $fatal(1, "forward selects made ahead differ: %b %b %b", fs_x, fs_y, fs_s);
`endif

  // ------------------------------------------------------------------------------------------------------ EX
  // three copies of the operands: the adder and logical loop; rotate, compare, shift; the arrays' address
  logic [31:0] op_x, op_y, op_s, ex_mask;
  (* dont_merge *) logic [31:0] op_xb, op_yb;
  // (v82, margin item 2) a fifth copy, for the compare (c_eq, c_lt, c_gt -> the CR's registers) and the micro-TLB's
  // page test: op_xb / op_yb -> crl_q in five fits of fourteen, -> lk_pvm / lk_ue / lk_any in four (section 175); the
  // rotator's copy keeps the rotator, the shifts, the count and the special registers
  (* dont_merge *) logic [31:0] op_xc, op_yc;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && {op_xc, op_yc} != {op_xb, op_yb}) $fatal(1, "the compare's operand registers differ from the rotator's copy");
`endif
  (* dont_merge *) logic [11:0] op_xa, op_ya;
  // (v65) a fourth group for the multiply's DSP LUTs and the divider's operand load alone: they came off op_xb / op_yb
  // (the rotator's, the compare's and the lookup's copy). Alone at 6.25 ns v64 reads 132-139 MHz and the same file with
  // the products zeroed and the divider's outputs tied off 146-152 (section 146). Loaded with the other groups at
  // issue from a choice LUT of their own; RR's cycle, shared with the three other choices.
  (* dont_merge *) logic [31:0] op_xm, op_ym;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && {op_xm, op_ym} != {op_xb, op_yb}) $fatal(1, "the multiply / divide operand registers differ from the rotator's copy");
`endif
  logic [3:0]  ex_tt;
  logic        ex_gadd, ex_c1, ex_cfw2;
  logic [3:0]  ex_crf_q, crl_q, crl2_q;
  logic [31:0] cr_q;
  logic        ca_q;
  // (v42) XER: SO, OV and the byte count beside CA, speculative (written as the uop leaves EX) and committed (at WB).
  // Every older writer has left EX by the time a uop is in EX or M1, so a compare in EX, a record form in M1, mcrxr
  // in EX and mfxer in M1 read the speculative copy and nothing waits.
  logic        so_q, ov_q, c_so, c_ov;
  // (v50) the reservation (603e 2.3.6.1, today's res_q): set by lwarx, cleared by stwcx. (whether it stores or not) and by
  // nothing else in today's core but a snooped write to its line. Speculative (res_s, written as the uop leaves EX, where
  // stwcx. reads it) and committed (c_res, at WB; res_s goes back to it on a flush), as XER's bits are.
  // The snoop (group F: the prototype has no snoop port yet) will hook up as today's res_kill / rv_kill: the lwarx's
  // physical line (its page from the micro-TLB entry its lookup hit, carried to WB with it) kept beside c_res, and a
  // snooped write to that line clearing both copies; a stwcx. in EX then fails. Nothing reads the line until then, so it
  // is not built.
  logic        res_s, c_res;
  logic [6:0]  rsv_set;
  logic [6:0]  cnt_q, c_cnt;
  logic        ex_cin_q;                               // the carry in, made as the uop is issued
  // (v47) ... except behind sraw / srawi: their CA is made in EX too deep to go into ex_cin_q in the same cycle (the
  // bits below the amount, OR-ed), so a carry reader issued right behind takes it from ca_q, written as sraw left EX.
  // The choice is of registers, in the LUT that already feeds the adder's carry in (zero cycles)
  logic        ex_sca;
`ifdef SCA_BREAK
  wire         cin = ex_cin_q;                         // (planted: sraw's CA not taken by the reader right behind)
`else
  wire         cin = ex_sca ? ca_q : ex_cin_q;
`endif
  wire  [32:0] sum = {1'b0, op_x ^ {32{ex.inv_x}}} + {1'b0, op_y} + {32'd0, cin};
  // (v42) the sum's signed overflow; XER's SO, OV and CA as the uop leaves EX (the same value is carried to WB and
  // committed there). mcrxr clears the three; mtxer loads them and the count from its operand.
  wire         ex_mtx = ex.mtx, ex_oe = ex.oe;
`ifdef MCRX_BREAK
  wire         ex_mcx = 1'b0;                          // (planted: mcrxr does not clear XER[0-3])
`else
  wire         ex_mcx = ex.cmp && ex.mcf;              // mcrxr
`endif
  wire         x_we = ex.ca_we || ex_oe || ex_mtx || ex_mcx;
  // what does not wait for the sum is made from registers, so that the sum's bits 31 and 32 pass one LUT into the
  // registers: the value without the sum (mtxer's bits, mcrxr's zeros, else the speculative copy), and "an OE form
  // whose operands' signs agree"
  wire         ex_x31 = op_x[31] ^ ex.inv_x;
  (* keep = 1 *) wire [2:0] x_pre = ex_mtx ? op_yb[31:29] : ex_mcx ? 3'd0 : {so_q, ov_q, ca_q};
  wire         x_ovg = ex_oe && ex_x31 == op_y[31];      // (v64: keep taken back, +0.78)
  wire         ex_ov = x_ovg && sum[31] != ex_x31;      // OV of an OE form (0 for every other uop)
  // (v47) CA of sraw / srawi, today's form (ppc_alu.sv): a negative value lost one-bits, the bits below the amount
  // (all of them from 32 on); from the operand registers, beside the sum
  logic [31:0] sr_lo;
`ifdef NO_SRAWI_ROT
  always_comb for (int i = 0; i < 32; i++) sr_lo[i] = op_yb[5] || (op_yb[4:0] > 5'(i));
`else
  // (v58) srawi on the rotator: the bits it loses are the ones below SH, the mask SH..31 left out and reversed (bit i of
  // the mask's complement is bit 31 - i); sraw's from its amount as before
  always_comb for (int i = 0; i < 32; i++) sr_lo[i] = ex.rot ? !ex_mask[31 - i] : (op_yb[5] || (op_yb[4:0] > 5'(i)));
`endif
  wire         sra_ca = op_xb[31] && (op_xb & sr_lo) != 32'd0;
`ifdef SOST_BREAK
  wire  [2:0]  xv_n = {ex_oe ? ex_ov : x_pre[2], ex_oe ? ex_ov : x_pre[1], ex.ca_we ? (ex.slow ? sra_ca : sum[32]) : x_pre[0]};   // (planted: SO = OV)
`else
  wire  [2:0]  xv_n = {x_pre[2] || ex_ov, ex_oe ? ex_ov : x_pre[1], ex.ca_we ? ((ex.slow || ex.rot) ? sra_ca : sum[32]) : x_pre[0]};      // (v47) sraw's CA (v58: srawi's from the rotator)
`endif
  // the carry in of the uop issued behind: EX's sum, or (made from registers alone, so that the sum's carry passes
  // one LUT into ex_cin_q) mtxer's bit, mcrxr's zero or the speculative CA. (During a flush nothing issues.)
`ifdef MTXCA_BREAK
  wire ca_alt = (ex_v && ex_mcx) ? 1'b0 : ca_q;                                   // (planted: mtxer's CA not forwarded)
`elsif MCXFW_BREAK
  wire ca_alt = (ex_v && ex_mtx) ? op_yb[29] : ca_q;                              // (planted: mcrxr's clear not forwarded)
`else
  wire ca_alt = (ex_v && ex_mtx) ? op_yb[29] : (ex_v && ex_mcx) ? 1'b0 : ca_q;      // (v64: keep taken back, +1.99)
`endif
  wire ca_fw = ex_live && ex.ca_we;      // (v64: keep taken back, +1.00)
  logic [31:0] lgc, rotv;
  wire         ex_srf = ex.rot && ex.sx && op_xb[31];      // (v58) srawi on the rotator: a negative value's sign over the top
  always_comb begin
    logic [63:0] dbl;
    for (int i = 0; i < 32; i++) lgc[i] = ex_tt[{op_x[i], op_y[i]}];
    dbl = {op_xb, op_xb} << op_yb[4:0];      // (v47) the amount from y: rB for rlwnm, sh for rlwinm / rlwimi (ot_y)
`ifdef SRR_BREAK
    rotv = (dbl[63:32] & ex_mask) | ({32{ex.ins}} & op_s & ~ex_mask);      // (planted: srawi's sign not filled in)
`else
    rotv = (dbl[63:32] & ex_mask) | ({32{ex.ins}} & op_s & ~ex_mask) | ({32{ex_srf}} & ~ex_mask);      // (v58) srawi: the sign above
`endif
  end
`ifdef VERILATOR
  // (v58) srawi on the rotator against the arithmetic shift it stands for (value and CA)
  always_ff @(posedge clk) if (!rst && ex_v && ex.rot && ex.sx) begin logic [4:0] sh; sh = 5'd0 - op_yb[4:0];
    if (rotv != 32'($signed(op_xb) >>> sh) || sra_ca != (op_xb[31] && (op_xb & ((32'd1 << sh) - 32'd1)) != 32'd0))
      $fatal(1, "srawi on the rotator differs from the arithmetic shift"); end
`endif
  // (v47) extsb / extsh in the logical level: x passes (tt "x"), and above the byte or the half its sign replaces it.
  // The replacing mask comes from the uop's register beside the logical LUT, so the result is still one LUT after it
  wire        ex_ext = ex.sx && !ex.ld && !ex.slow && !ex.rot && !ex.sz[1];      // (v58) !rot: srawi on the rotator is sx too
  // (v53) the extend's mask and cntlzw's gate from registers loaded with EX's uop (ex_kq, ex_clzq: the same function of
  // the queue head's fields, a register per bit): ex.slow / ex.sx -> ex_k -> EX's forward -> the operands was -0.98 ns
  // in probeZ52 seed 2 (and -0.20 seed 3)
  (* dont_merge *) logic [23:0] ex_kq;
  logic [5:0]  ex_clzq;      // (v64: dont_merge taken back, +1.32 ns at 140 on every relaxed fit)
  wire        ex_xs  = ex.sz[0] ? op_x[15] : op_x[7];
  wire [31:0] ex_k   = {ex_kq, 8'd0};
  wire [31:0] lge    = (lgc & ~ex_k) | (ex_k & {32{ex_xs}});
  // (v47) cntlzw: today's tree (ppc_alu.sv: each nibble's zero flag and count, then pairs, quads and the word, four
  // levels from x), on the rotate's operand copy; it goes where the rotate goes (ROTF)
  wire        ex_clz = ex.sx && !ex.ld && !ex.slow && !ex.rot && ex.sz[1];
  logic [5:0] clz;
  always_comb begin
    logic [7:0] nz; logic [1:0] nc [0:7]; logic [3:0] pz; logic [2:0] pc [0:3]; logic [1:0] qz; logic [3:0] qc [0:1];
    for (int k = 0; k < 8; k++) begin
      nz[k] = op_xb[4*k +: 4] == 4'd0;
      nc[k] = op_xb[4*k + 3] ? 2'd0 : op_xb[4*k + 2] ? 2'd1 : op_xb[4*k + 1] ? 2'd2 : 2'd3;
    end
    for (int k = 0; k < 4; k++) begin pz[k] = nz[2*k + 1] && nz[2*k]; pc[k] = nz[2*k + 1] ? {1'b1, nc[2*k]} : {1'b0, nc[2*k + 1]}; end
    for (int k = 0; k < 2; k++) begin qz[k] = pz[2*k + 1] && pz[2*k]; qc[k] = pz[2*k + 1] ? {1'b1, pc[2*k]} : {1'b0, pc[2*k + 1]}; end
    clz = !qz[1] ? {2'b00, qc[1]} : !qz[0] ? {2'b01, qc[0]} : 6'd32;
  end
  wire [31:0] clzv = {26'd0, ex_clzq & clz};
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && ({ex_kq, ex_clzq} != {{16{ex_ext}}, {8{ex_ext && !ex.sz[0]}}, {6{ex_clz}}})) $fatal(1, "EX's extend / cntlzw gates made ahead differ");
`endif
  wire [31:0] rcv_ = rotv | clzv;            // the rotate's class
  assign ex_fast = ({32{ex_gadd}} & sum[31:0]) | lge | (ROTF ? rcv_ : 32'd0);
  wire [31:0] ex_res = ex_fast | (ROTF ? 32'd0 : rcv_);
  // (v49) multiply: 33 x 33 signed on the DSPs, as today's (ppc_muldiv.sv). (v51) Between the DSPs' own registers: the
  // operands are copies of their own, loaded at issue from the operand choice as EX's operand registers are, with nothing
  // after them, so that they are the DSPs' input registers; the products go straight into M1's registers, the DSPs'
  // output registers. v49 fed EX's operand registers through a gate (today's note, for a core whose EX operands feed the
  // ALU too), so the whole multiply sat in EX's cycle with the input registers empty: -3.3 to -3.9 ns (section 102).
  // The 33 x 33 product as four 18 x 18 ones of the halves (x = xh * 2^16 + xl, xh signed 17 bits: the sign bit made at
  // issue, so that it is a register too): xl * yl, xh * yl + xl * yh (a DSP's sum of two), xh * yh; summed in M1 and the
  // word chosen into M2's register, as v49's. A multiply's EX result is zero (no adder gate, no truth table), so the word
  // is OR-ed into M2's value. Each register a DSP's alone (dont_merge: the copies of xl / yl are not shared)
  logic signed [35:0] m1_pll, m1_phh;
  logic signed [36:0] m1_pmd;
  // (v54) no copies: the DSPs fed from EX's own operand registers (op_xb / op_yb, the rotate / compare / divide copies),
  // each operand bit through one LUT of its own (keep) shared by the DSPs that take it, so the fitter cannot pack the
  // operand registers into the DSPs' inputs (today's reason for its gate, ppc_muldiv.sv: when it did, the forwarding
  // mux in front ended in the DSP column, which is v52's failure). The high halves' sign bits are two registers made at
  // issue (sx_q, sy_q: the kind's sign, 0 for mulhwu). v53's 136 copy registers and their 144 LUTs go: probeZ53n showed
  // the multiply's own logic beside EX / M2 is where the 140 MHz cost is (section 108).
  logic        sx_q, sy_q;
`ifdef KXB_BREAK
  wire  [15:0] k_xl = op_xm[15:0], k_yl = op_ym[15:0];
  wire  [17:0] k_xh = {sx_q, sx_q, op_xm[31:16]}, k_yh = {sy_q, sy_q, op_ym[31:17], 1'b0};      // (planted: y's bit 16 lost on the way)
`else
  (* keep = 1 *) wire [15:0] k_xl = op_xm[15:0];
  (* keep = 1 *) wire [15:0] k_yl = op_ym[15:0];
  (* keep = 1 *) wire [17:0] k_xh = {sx_q, sx_q, op_xm[31:16]};
  (* keep = 1 *) wire [17:0] k_yh = {sy_q, sy_q, op_ym[31:16]};      // (v65: from the fourth group)
`endif
  // (c3) MC3: each block's own input registers, loaded as the multiply leaves EX (no LUT between; they pack into the blocks)
  (* dont_merge *) logic [15:0] mi_xl0, mi_yl0, mi_xl2, mi_yl1;
  (* dont_merge *) logic [16:0] mi_xh1, mi_yh2, mi_xh3, mi_yh3;
  wire signed [17:0] mk_a0 = MC3 ? {2'b00, mi_xl0} : {2'b00, k_xl}, mk_b0 = MC3 ? {2'b00, mi_yl0} : {2'b00, k_yl},
                     mk_a1 = MC3 ? {mi_xh1[16], mi_xh1} : k_xh, mk_b1 = MC3 ? {2'b00, mi_yl1} : {2'b00, k_yl},
                     mk_a2 = MC3 ? {2'b00, mi_xl2} : {2'b00, k_xl}, mk_b2 = MC3 ? {mi_yh2[16], mi_yh2} : k_yh,
                     mk_a3 = MC3 ? {mi_xh3[16], mi_xh3} : k_xh, mk_b3 = MC3 ? {mi_yh3[16], mi_yh3} : k_yh;
`ifdef VERILATOR
  // the whole 33 x 33 product against EX's operands of the cycle before, when the multiply is in M1
  logic [31:0] vm_x, vm_y; logic vm_s;
  always_ff @(posedge clk) if (run_c) begin vm_x <= op_xb; vm_y <= op_yb; vm_s <= ex.sz != 2'd2; end
  always_ff @(posedge clk) if (!rst && ex.md[0] && {sx_q, sy_q} != {ex.sz != 2'd2 && op_xb[31], ex.sz != 2'd2 && op_yb[31]})
    $fatal(1, "a multiply's sign registers differ from its operands' signs");
`endif
  // (v49) divide: today's divider (ipdiv, below: ppc_muldiv.sv's divide as it is), started as the divide leaves EX
  // (v62) the divider's start from a flush copy of its own (flq -> d_q / d_div was -0.76 at 157, 118 endpoints: the flush
  // register's fan-out); flq_d is set and cleared where flq is
  (* dont_merge *) logic flq_d;
  wire        dv_go = run_c && ex_v && !flq_d && ex.md[1];
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && flq_d != flq) $fatal(1, "the divider's flush copy differs");
`endif
  wire        dv_busy, dv_now, dv_spec, dv_fin, dv_run, dv_rz;
  wire [31:0] dv_q, dv_rq;
`ifdef KDV_BREAK
  wire        dv_st = dv_go && !dv_busy;      // (planted: today's rule, no start while the divider runs: a killed divide's result is taken)
`else
  wire        dv_st = dv_go;
`endif
  // (v53) the operands go into the divider's registers on a divide in EX that is valid, without the flush (dv_ld):
  // they are read only in the run's first cycle, and a divide in EX is never behind one in its first cycle (the divide's
  // hazard; asserted), so a killed divide's operands change nothing. ex_v / exc_q -> flush -> the start -> d_x / d_y's
  // enable was -0.34 / -0.15 ns (probeZ52 seeds 1, 3).
`ifdef DLD_BREAK
  wire        dv_ld = run_c && ex.md[1];      // (planted: loaded from an EX uop that is not valid too)
`else
  wire        dv_ld = run_c && ex_v && ex.md[1];
`endif
  ipdiv u_dv (.clk, .rst, .start(dv_st), .load(dv_ld), .sgn(ex.sz != 2'd2), .x(op_xm), .y(op_ym), .busy(dv_busy), .fin_now(dv_now), .special(dv_spec),
              .done(dv_fin), .res_now(dv_q), .res_q(dv_rq), .going(dv_run), .rz_q(dv_rz));
  wire        c_eq = op_xc == op_yc;
  wire        c_lt = {ex.cmps ^ op_xc[31], op_xc[30:0]} < {ex.cmps ^ op_yc[31], op_yc[30:0]};
  // (v60) GT from its own chain (y < x), not !LT && !EQ: LT, GT and EQ each join the field at its last LUT (op_xb ->
  // EQ -> GT -> crl_q was five levels, probeZ59 s2 -0.60 ns)
`ifdef CGT_BREAK
  wire        c_gt = op_yb < op_xb;                                                             // (planted: GT unsigned always)
`else
  wire        c_gt = {ex.cmps ^ op_yc[31], op_yc[30:0]} < {ex.cmps ^ op_xc[31], op_xc[30:0]};
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && ex_v && c_gt != (!c_lt && !c_eq)) $fatal(1, "GT's own chain differs from !LT && !EQ");
`endif
  // (v42) a compare's SO bit is XER[SO]; mcrxr (cmp with mcf) writes {SO, OV, CA, 0} the same way
  // (v50) stwcx. (a store with cmp): CR0 = {0, 0, the reservation, SO}, made in EX as today's core does
  wire        ex_sc = u_sc(ex);
`ifdef RSV_BREAK
  wire        ex_rsv = c_res;                          // (planted: the committed reservation, an lwarx just ahead not seen)
`else
  wire        ex_rsv = res_s;
`endif
  wire        ex_sok = !(ex_sc && !ex_rsv);            // a stwcx. without the reservation goes on as a uop that stores nothing
`ifdef CMPSO_BREAK
  wire [3:0]  cmpv = ex.mcf ? {so_q, ov_q, ca_q, 1'b0} : {c_lt, !c_lt && !c_eq, c_eq, c_so};      // (planted: the committed SO)
`else
  wire [3:0]  cmpv = ex.mcf ? {so_q, ov_q, ca_q, 1'b0} : ex_sc ? {2'b00, ex_rsv, so_q} : {c_lt, c_gt, c_eq, so_q};
`endif
  wire [1:0]  bix = 2'd3 - ex.bi[1:0];
  // (v43) two ports, as today's core: BA's field (the branch's port, and mcrf's source) and BB's bit, each read as
  // the uop is issued from the CR as it will stand (crn, below). A writer one ahead (in M1 by now) is taken from
  // crl_q: a compare's, mcrxr's or mcrf's field, or a CR logical's bit (crl_q holds it four times), chosen bit by bit
  // in BA's field (cfa: a CR logical ahead overrides its one bit) and for BB's bit (cfb); a record form two ahead from
  // crl2_q. BT is not read: a CR logical writes its bit alone, under a mask (ex_cbm)
  logic [3:0]  cfa, fv_a;
  logic        exq_b, cfb, cfw2_b;
  always_comb for (int j = 0; j < 4; j++) fv_a[j] = cfa[j] ? crl_q[j] : ex_cfw2 ? crl2_q[j] : ex_crf_q[j];
  wire        crbit = fv_a[bix];
  wire [1:0]  bbx = 2'd3 - ex.rb[1:0];
  wire        fv_b = cfb ? crl_q[bbx] : cfw2_b ? crl2_q[bbx] : exq_b;
  wire        crl_r = ex.imm[4'd6 + {2'd0, crbit, fv_b}];      // (v45) the truth table is the word's bits 9:6 (in simm)
`ifdef CMPSO_BREAK
  wire  [3:0] ex_crv = ex.crl ? (ex.mcf ? fv_a : {4{crl_r}}) : cmpv;
`else
  // (v58) a plain compare's field joins last: the other sources (a CR logical's bit, mcrf's field, mcrxr's, stwcx.'s)
  // chosen first from registers and kept, then the compare's LT / GT / EQ by one LUT (op_xb -> crl_q, the compare's
  // carry chain into the field, failed in five of the twelve fits, section 117). The same field as before (asserted).
`ifdef CRJ_BREAK
  wire        c_pl  = !ex.crl && !ex.mcf;      // (planted: stwcx. taken as a plain compare)
`else
  wire        c_pl  = !ex.crl && !ex.mcf && !ex_sc;
`endif
  (* keep = 1 *) wire [3:0] crv_o = ex.crl ? (ex.mcf ? fv_a : {4{crl_r}}) : ex.mcf ? {so_q, ov_q, ca_q, 1'b0} : {2'b00, ex_rsv, so_q};
  logic        fps_slot;      // (c2) the store slot: the store issuing now goes slotted; M2's slotted store's word
  logic [31:0] fps_wd;
  logic [3:0] fp_crv;      // (cpu-func) an FP compare's, mcrfs's, or an Rc = 1 move's / FPSCR instruction's field (cf_fpx)
  wire  [3:0] ex_crv = (FP && ex.fp) ? fp_crv : c_pl ? {c_lt, c_gt, c_eq, so_q} : crv_o;
  // (v61) crl_q written by an enable made from registers only (run_c, ex_v, flq, ex.cmp / ex.crl), so the field's last
  // LUT is its D and the enable can sit on the register's own enable (op_xb -> the chains -> ex_crv's join -> the nested
  // enable -> crl_q was +0.04 ns, probeZ60 s1). EX's cycle: the operands are registers, the chains and the EQ tree, the
  // join; the enable's terms are all registers.
`ifdef CRW_BREAK
  wire crl_we = !rst && run_c && ex_v && (ex.cmp || ex.crl);      // (planted: the flush not in the enable)
`else
  wire crl_we = !rst && run_c && ex_v && !flush && (ex.cmp || ex.crl);      // (v64: keep taken back, +1.51)
`endif
  always_ff @(posedge clk) if (crl_we) crl_q <= ex_crv;
`ifdef VERILATOR
  logic [3:0] crl_ref;      // v60's nested write, for the check
  always_ff @(posedge clk) if (!rst && run_c && ex_live && (ex.cmp || ex.crl)) crl_ref <= ex_crv;
  always_ff @(posedge clk) if (!rst && crl_q != crl_ref) $fatal(1, "the compare register's own-enable write differs");
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && ex_v && !ex.fp && (ex.cmp || ex.crl) && ex_crv != (ex.crl ? (ex.mcf ? fv_a : {4{crl_r}}) : cmpv)) $fatal(1, "the CR field with the compare joined last differs");
`endif
`endif
  wire  [3:0] ex_cbm = (ex.crl && !ex.mcf) ? 4'b1000 >> ex.bo[1:0] : 4'hF;
  function automatic logic [3:0] crfld(input logic [31:0] c, input logic [2:0] fl); crfld = c[31 - {fl, 2'b00} -: 4]; endfunction
  wire        ctr_ok = ex.bo[2] || (!ex_c1 ^ ex.bo[1]);
  wire        cond_ok = ex.bo[4] || (crbit == ex.bo[3]);
  wire        taken = ex.br && ctr_ok && cond_ok;
  // (v74) a return sent to the stack's top: always taken, so the miss is the address alone
  wire        ex_rp = ex.blr && ex.pred;
`ifdef RST_BREAK
  wire        ex_pn = ex.pred;      // (planted: a return's miss goes to the word after it, not to LR)
`else
  wire        ex_pn = ex.pred && !ex_rp;
`endif
`ifdef RSC_BREAK
  wire        ex_miss = ex_rp ? 1'b0 : taken != ex.pred;      // (planted: the stack's address not checked against LR)
`else
  wire        ex_miss = ex_rp ? lr_q[31:2] != ex.tgt : taken != ex.pred;
`endif
`ifdef VERILATOR
  int rs_ok = 0, rs_bad = 0, rs_un = 0;
  always_ff @(posedge clk) if (!rst && run_q && ex_live) begin
    if (ex_rp && (!taken || ex.bcc)) $fatal(1, "a return sent to the stack is not an always-taken bclr");
    if (ex_rp && !ex_miss) rs_ok <= rs_ok + 1;
    if (ex_rp && ex_miss) rs_bad <= rs_bad + 1;
    if (ex.blr && !ex.pred && taken) rs_un <= rs_un + 1;
  end
  final $display("COV74 returns to the stack's address right %0d, wrong %0d; bclr / bcctr taken and not predicted %0d", rs_ok, rs_bad, rs_un);
`endif
  assign      ex_live = ex_v && !flush;
  assign      ex_dec = ex.br && !ex.bo[2];
  logic [31:0] sh_p;
  // (v47) sraw / srawi: the sign shifted in (a fill bit in place of the zeros: no level added)
  wire        ex_sf = ex.slow && ex.sx && op_xb[31];
  always_comb begin
    logic [47:0] sr;
    sr = {{16{ex_sf}}, op_xb} >> op_yb[3:0];
    sh_p = ex.sdir ? sr[31:0] : op_xb << op_yb[3:0];
  end
  wire [3:0] h_crf = cr_q[31 - {h.bi[4:2], 2'b00} -: 4];
  wire       ctr1_now = ctr_q == 32'd1, ctr2_now = ctr_q == 32'd2, y1_now = op_yb == 32'd1;
  // the sum joins at the last LUT by a gate of its own; the logical result beside it; everything else is ahead
`ifdef EXF_BREAK
  wire [31:0] ex_mid = lgc | (ROTF ? rcv_ : 32'd0);      // (planted: the extend's sign left out of EX's forward)
`else
  wire [31:0] ex_mid = lge | (ROTF ? rcv_ : 32'd0);
`endif
  // 0 the others, 1 the register file, 2 EX's sum, 3 EX's logic (or rotate) result
  // (v57) the file's MLAB word (1) only when the register is not a TGPR shadow; a shadow joins the others (0)
  // (v89) the file's word whenever the file is the source: the rows hold the bank MSR[TGPR] names
  (* keep = 1 *) wire [1:0] en_x = fsg_x ? 2'd2 : fx_x ? 2'd3 : fs_x[4] ? 2'd1 : 2'd0;
  (* keep = 1 *) wire [1:0] en_y = fsg_y ? 2'd2 : fx_y ? 2'd3 : fs_y[4] ? 2'd1 : 2'd0;
  (* keep = 1 *) wire [1:0] en_s = fsg_s ? 2'd2 : fx_s ? 2'd3 : fs_s[4] ? 2'd1 : 2'd0;
`ifdef NX_BREAK
  wire [31:0] nx_x = en_x == 2'd1 ? rf_a : en_x == 2'd2 ? sum[31:0] : ot_x;      // (planted: EX's logic result left out)
`else
  wire [31:0] nx_x = en_x == 2'd1 ? rf_a : en_x == 2'd2 ? sum[31:0] : en_x == 2'd3 ? ex_mid : ot_x;
`endif
  wire [31:0] nx_y = en_y == 2'd1 ? rf_b : en_y == 2'd2 ? sum[31:0] : en_y == 2'd3 ? ex_mid : ot_y;
  wire [31:0] nx_s = en_s == 2'd1 ? rf_s : en_s == 2'd2 ? sum[31:0] : en_s == 2'd3 ? ex_mid : ot_s;
  // (v58) the same choice again, a LUT of its own for each group of EX's operand registers: op_x / op_y (the ALU), op_xb /
  // op_yb (the rotator, the compare, the divider, the DSPs' LUTs) and op_xa / op_ya (the address), so that the last LUT
  // sits by the registers it loads. The register file's read, the forwards from M2 / WB and the "others" then fan out
  // to three LUTs where one LUT fanned out to every copy (section 117: hr_a / hr_b / m2_res / wb_res / m2_word / fs_x
  // into op_x* / op_y*, eleven families failing in two or more fits)
`ifdef NXD_BREAK
  wire [31:0] nx_xb = nx_x, nx_yb = {nx_y[31:1], ~nx_y[0]};      // (planted: y's low bit inverted on the rotator's copy)
  wire [31:0] nx_xc = nx_x, nx_yc = nx_y;
  wire [11:0] nx_xa = nx_x[11:0], nx_ya = nx_y[11:0];
  wire [31:0] nx_xm = nx_x, nx_ym = nx_y;
`else
  (* keep = 1 *) wire [31:0] nx_xb = en_x == 2'd1 ? rf_a : en_x == 2'd2 ? sum[31:0] : en_x == 2'd3 ? ex_mid : ot_x;
  (* keep = 1 *) wire [31:0] nx_yb = en_y == 2'd1 ? rf_b : en_y == 2'd2 ? sum[31:0] : en_y == 2'd3 ? ex_mid : ot_y;
  (* keep = 1 *) wire [31:0] nx_xc = en_x == 2'd1 ? rf_a : en_x == 2'd2 ? sum[31:0] : en_x == 2'd3 ? ex_mid : ot_x;      // (v82)
`ifdef NXC_BREAK
  (* keep = 1 *) wire [31:0] nx_yc = en_y == 2'd1 ? rf_b : en_y == 2'd2 ? sum[31:0] : en_y == 2'd3 ? ex_mid : {ot_y[31:1], ~ot_y[0]};      // (planted: the others' low bit inverted on the compare's copy)
`else
  (* keep = 1 *) wire [31:0] nx_yc = en_y == 2'd1 ? rf_b : en_y == 2'd2 ? sum[31:0] : en_y == 2'd3 ? ex_mid : ot_y;
`endif
  (* keep = 1 *) wire [11:0] nx_xa = en_x == 2'd1 ? rf_a[11:0] : en_x == 2'd2 ? sum[11:0] : en_x == 2'd3 ? ex_mid[11:0] : ot_x[11:0];
  (* keep = 1 *) wire [11:0] nx_ya = en_y == 2'd1 ? rf_b[11:0] : en_y == 2'd2 ? sum[11:0] : en_y == 2'd3 ? ex_mid[11:0] : ot_y[11:0];
  (* keep = 1 *) wire [31:0] nx_xm = en_x == 2'd1 ? rf_a : en_x == 2'd2 ? sum[31:0] : en_x == 2'd3 ? ex_mid : ot_x;      // (v65)
`ifdef MDC_BREAK
  (* keep = 1 *) wire [31:0] nx_ym = {nx_y[31:1], ~nx_y[0]};      // (planted: y's low bit inverted on the multiply / divide copy)
`else
  (* keep = 1 *) wire [31:0] nx_ym = en_y == 2'd1 ? rf_b : en_y == 2'd2 ? sum[31:0] : en_y == 2'd3 ? ex_mid : ot_y;
`endif
`endif
`ifdef VERILATOR
`ifndef NX_BREAK
  // the choice against the AND-OR it replaces
  always_ff @(posedge clk) if (!rst && issue) begin
    if (nx_x != (({32{fsg_x}} & sum[31:0]) | ({32{fx_x}} & ex_mid) | ({32{fs_x[4]}} & rf_a) | ot_x)) $fatal(1, "the x operand's choice differs from the AND-OR");
    if ({nx_xb, nx_yb, nx_xa, nx_ya} != {nx_x, nx_y, nx_x[11:0], nx_y[11:0]}) $fatal(1, "an operand choice's copy differs");
    if (nx_y != (({32{fsg_y}} & sum[31:0]) | ({32{fx_y}} & ex_mid) | ({32{fs_y[4]}} & rf_b) | ot_y)) $fatal(1, "the y operand's choice differs from the AND-OR");
    if (nx_s != (({32{fsg_s}} & sum[31:0]) | ({32{fx_s}} & ex_mid) | ({32{fs_s[4]}} & rf_s) | ot_s)) $fatal(1, "the s operand's choice differs from the AND-OR");
  end
`endif
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && issue && ({fsg_x, fsg_y, fsg_s} != {fx_x && ex_gadd, fx_y && ex_gadd, fx_s && ex_gadd})) $fatal(1, "the sum's gate made ahead differs");
`endif

`ifdef COV42
  // (v42) the cases the speculative XER is for: a carry reader issued behind mtxer / mcrxr in EX; SO read (a record
  // form in M1, a compare in EX, mfxer in M1) while the speculative SO differs from the committed one
  int cov42a, cov42b, cov42c, cov42d, cov42e;
  always_ff @(posedge clk) if (!rst) begin
    if (issue && h.cin == 2'd2 && ex_v && ex_mtx) begin cov42a <= cov42a + 1; if (cov42a == 0 || cov42a == 99 || cov42a == 9999) $display("COV42 a carry reader issued behind mtxer in EX: %0d", cov42a + 1); end
    if (issue && h.cin == 2'd2 && ex_v && ex_mcx) begin cov42b <= cov42b + 1; if (cov42b == 0 || cov42b == 99 || cov42b == 9999) $display("COV42 a carry reader issued behind mcrxr in EX: %0d", cov42b + 1); end
    if (run_c && m1_v && m1.rc && so_q != c_so) begin cov42c <= cov42c + 1; if (cov42c == 0 || cov42c == 99 || cov42c == 9999) $display("COV42 a record form in M1 with SO not yet committed: %0d", cov42c + 1); end
    if (run_c && ex_live && ex.cmp && !ex.mcf && so_q != c_so) begin cov42d <= cov42d + 1; if (cov42d == 0 || cov42d == 99 || cov42d == 9999) $display("COV42 a compare in EX with SO not yet committed: %0d", cov42d + 1); end
    if (run_d && m1_v && m1.sprd && m1.sprn == 6'd36 && {so_q, ov_q, ca_q, cnt_q} != {c_so, c_ov, c_ca, c_cnt}) begin cov42e <= cov42e + 1; if (cov42e == 0 || cov42e == 99 || cov42e == 9999) $display("COV42 mfxer in M1 with XER not yet committed: %0d", cov42e + 1); end
  end
`endif
  // ---------------------------------------------------------------------------------------------- D side arrays
  // Load-use 3 with every decision from a register: M1 takes the predicted (MRU) way's word, aligned, and the tag
  // compare's group bits into registers; M2 forwards that word with nothing in front of it and finishes the
  // compare. A wrong way or a miss is known as the load leaves M2: the hold falls for the next cycle, the one uop
  // issued in this cycle is taken back (undo_q), and the load, now in WB, gets its word there (from the four words
  // kept with it for a wrong way; by a replayed lookup for a miss). A store writes from WB, by the compared way.
  // (cpu-func) an FP double's second step: EA + 4 (its own add beside the sum, chosen by the uop's p4)
`ifdef FP4_BREAK
  wire [31:0] ea = sum[31:0];      // (planted: a double's second word at EA, the arrays' index still + 4)
`else
  wire [31:0] ea = (FP && ex.p4) ? sum[31:0] + 32'd4 : sum[31:0];
`endif
  logic [1:0]  rp_q;                        // replay: 0 the EA from EX, 1 WB's, 2 M1's
  logic        rp_on_q;
  logic [31:0] rpl_ea_q;
  logic [31:0] m1_ea, m2_ea, wb_ea, pw_ea, lk_ea;
  logic        lk_v, lk_ld;
  logic [1:0]  lk_rp;
  wire [11:0] ra_x = rp_on_q ? 12'd0 : (op_xa ^ {12{ex.inv_x}});
  wire [11:0] ra_y = rp_on_q ? rpl_ea_q[11:0] : op_ya;
  wire [13:0] ram_s = {2'b0, ra_x} + {2'b0, ra_y} + {13'd0, !rp_on_q && ex_cin_q} + {11'd0, FP && !rp_on_q && ex.p4, 2'd0};      // (TLBX: 14 bits; [13] is a double's second word carrying 2 into the page)      // (v47: the issue-time carry; a memory uop's is zero)
  wire [11:0] ram_a = ram_s[11:0];
  logic [19:0] lk_pa;
  logic        lk_pv;
  logic [3:0]  uhb, uhr, lk_uh;
  logic [3:0]  uhy;      // (cpu-func, UPY) the other operand's page: rB's, or the displacement's with rA = 0
  function automatic logic [19:0] pasel(input logic [3:0] h, input logic [3:0][19:0] pa);
    pasel = '0; for (int e = 0; e < 4; e++) pasel |= {20{h[e]}} & pa[e];
  endfunction
  // (v60, B3) the lookup's registers keep the entry the micro-TLB hit as a number (lk_ue) and whether one hit (lk_any);
  // the page and the entry's W / WI / WG are chosen in M1 from them (op_xb -> the compare -> lk_pvm / lk_wok's terms ->
  // B2's page AND-OR -> lk_paq was five levels, probeZ59 s2 -0.51 ns). The micro-TLB holds a page once (checked)
  function automatic logic [1:0] enc4(input logic [3:0] h); enc4 = {h[3] | h[2], h[3] | h[1]}; endfunction
  logic [1:0]  lk_ue;
  logic        lk_any, lk_wokr;
  logic [3:0][19:0] du_pg, du_pa;
  logic [3:0]  du_v, du_w;                 // (v25) the entry is valid; a store may use it (protection allows, C = 1)
  logic [3:0]  du_wi, du_wg;               // (v50) the page is W or I (dcbz: the alignment exception); W, I or G (a touch: nothing)
  // (cpu-func, group F) the page is I (single accesses); W (a store goes to memory too); and HID0's D side bits
  logic [3:0]  du_i, du_wt;
  wire         h_dce = hid0_q[14], h_dlock = hid0_q[12], h_noopti = hid0_q[0];
  logic        rl_unc, rl_ic, uc_rq, uc_wt;
  logic [1:0]  du_rr;
  // (cpu-func) UKEEP: the data micro-TLB kept over exceptions and rfi. Each entry carries the state it was made in
  // ({MSR[DR], MSR[PR]}, du_m) and is used only in that state, so a handler's real-mode entries and the program's
  // translated ones live side by side. What can change a translation still empties it: tlbld / tlbie take out every entry
  // of the DTLB set they write (EA[16:12], either way: the micro-TLB stays a subset of the DTLB, as D-88 requires: no hit
  // where the 603e would take a miss), mtsr / mtsrin and a BAT write empty it, mtmsr and the MMU syncs as before. v89c
  // emptied it at every exception and rfi: about 26,000 refills a frame on Daytona 2, each a dozen clocks (R-entry).
  localparam bit UKEEP = BUS;
  logic [3:0][1:0] du_m;
  // (cpu-func) ULRU: the walk's new entry replaces the least recently used one (an empty one first), as today's core
  // (ppc_core DRP = 1); v89c took them in turn. Ages 0 (newest) to 3, made from M1's lookup as the uop leaves M1.
  localparam bit ULRU = BUS;
  logic [3:0][1:0] du_age;
  logic [1:0]  du_vic;
  always_comb begin
    du_vic = du_rr;
    if (ULRU) begin
      du_vic = 2'd0;
      for (int e = 3; e >= 0; e--) if (du_age[e] == 2'd3) du_vic = 2'(e);
      for (int e = 3; e >= 0; e--) if (!du_v[e]) du_vic = 2'(e);
    end
  end
  wire  [1:0]  du_cur = {msr_dr, msr_pr};
  // (the DBATs: declared here for the lookup, written with the MMU's other state below)
  logic [3:0][14:0] db_bepi, db_brpn;
  logic [3:0][10:0] db_bl;
  logic [3:0]       db_v, db_vp;             // (v57) Vs and Vp
  logic [3:0][1:0]  db_pp;
  logic [3:0][1:0]  db_at;                 // (v50) {W | I, W | I | G} of the lower BAT's WIMG
  logic [3:0][1:0]  db_iw;                 // (cpu-func) {I, W}
  function automatic logic bat_match(input logic [14:0] ea_hi, input logic [14:0] bepi, input logic [10:0] bl, input logic valid);
    bat_match = valid && (ea_hi[14:11] == bepi[14:11]) && (((ea_hi[10:0] ^ bepi[10:0]) & ~bl) == 11'd0);
  endfunction
  // ------------------------------------------------------------------------------------ (TLBX) the real EA in EX
  // Today's core's compares (ppc_core "data translation"), NOTES 11: an access's page is x + y's, tested without the
  // adder. x + y = K exactly when every bit i has x ^ y ^ K equal to the carry the sum K needs from bit i - 1,
  // (x & y) | ((x ^ y) & ~K) there; the carry into bit 12 is ram_s's own. A BAT's block: the same test for each
  // compared bit above the lowest of its run, and the run's lowest against the address add's upper part (eah, behind
  // ram_s's carry). ram_s[13] (a double's second word, EA + 4, carrying 2 out of the low twelve bits) is the one case the
  // carry-free tests do not take: that lookup has no page (lk_c2) and its replay, from the registered EA, is exact.
  localparam bit TX = BUS && TLBX;
  function automatic logic sum_is(input logic [19:0] x, input logic [19:0] y, input logic [19:0] k, input logic cin);
    logic [19:0] c;
    c = {(x[18:0] & y[18:0]) | ((x[18:0] ^ y[18:0]) & ~k[18:0]), cin};
    sum_is = (x ^ y ^ k) == c;
  endfunction
  function automatic logic dbat_hit(input logic [31:17] x, input logic [31:17] y, input logic [31:17] sm,
                                    input logic [14:0] bepi, input logic [10:0] bl, input logic valid);
    logic [14:0] um, rs, ok, gx;                       // unmasked; a run's lowest; the bit's test
    um = {4'b1111, ~bl};
    for (int j = 0; j < 15; j++) begin
      rs[j] = um[j] && (j == 0 || !um[(j + 14) % 15]);
      gx[j] = (x[17 + j] & y[17 + j]) | ((x[17 + j] ^ y[17 + j]) & ~bepi[j]);
    end
    for (int j = 0; j < 15; j++)
      if (!um[j])     ok[j] = 1'b1;
      else if (rs[j]) ok[j] = sm[17 + j] == bepi[j];
      else            ok[j] = (x[17 + j] ^ y[17 + j] ^ bepi[j]) == gx[(j + 14) % 15];
    dbat_hit = valid && &ok;
  endfunction
  wire  [19:0] eah = op_xc[31:12] + op_yc[31:12] + {18'd0, ram_s[13:12]};      // EA[31:12] of a load or store
  // (c9) the DBATs' compare as two whole compares, chosen by the carry last (NOTES 14, form (a)): EA[31:17] made from EX's
  // registers twice, x + y and x + y + 1 (one chain each, 15 bits; the + 1 by a 1 on both operands' ends), each compared
  // under BL against every BEPI as bat_match does, and the carry into bit 17 (the low add's top bits through bits 12-16)
  // choosing in the last LUT. A carry of 2 into bit 17 comes only with ram_s[13] (a double's second word carrying 2 into
  // the page), whose lookup has no page and is replayed (lk_c2). c7's form kept dbat_hit's carry-free tests and took the
  // run's lowest bit from three 20-bit sums, which Quartus chained (rc8_s1: op_yc -> Add53 -> Add56 -> the lowest bit ->
  // bh_n -> lk_bat, -3.19; rc8_s2 -3.42); today's core gets one chain by folding the + 4 into op_c at its register.
  wire  [14:0] bs0 = op_xc[31:17] + op_yc[31:17];
  wire  [15:0] bs1x = {op_xc[31:17], 1'b1} + {op_yc[31:17], 1'b1};
  wire  [14:0] bs1 = bs1x[15:1];
  wire  [6:0]  c17s = {2'b00, op_xc[16:12]} + {2'b00, op_yc[16:12]} + {5'd0, ram_s[13:12]};
`ifdef BCS_BREAK
  wire         c17 = 1'b0;      // (planted: the low add's carry not taken)
`else
  wire         c17 = |c17s[6:5];
`endif
  logic [3:0]  uhs, bhs, bhr, bh0, bh1;      // (c10) bh0 / bh1: the DBATs' compares on x + y and on x + y + 1      // the entries / the DBATs that hold the real EA (EX); the DBATs for the replay's EA
  always_comb for (int e = 0; e < 4; e++) begin
`ifdef UHS_BREAK
    uhs[e] = TX && du_v[e] && du_m[e] == du_cur && sum_is(op_xc[31:12], op_yc[31:12], du_pg[e], 1'b0);      // (planted: the carry into the page left out)
`else
    uhs[e] = TX && du_v[e] && du_m[e] == du_cur && sum_is(op_xc[31:12], op_yc[31:12], du_pg[e], ram_s[12]);
`endif
`ifdef BHS_BREAK
    bhs[e] = TX && msr_dr && bat_match(op_xc[31:17], db_bepi[e], db_bl[e], bvld(db_v[e], db_vp[e]));      // (planted: the base register's block)
`else
    bh0[e] = TX && msr_dr && bat_match(bs0, db_bepi[e], db_bl[e], bvld(db_v[e], db_vp[e]));
    bh1[e] = TX && msr_dr && bat_match(bs1, db_bepi[e], db_bl[e], bvld(db_v[e], db_vp[e]));
    bhs[e] = c17 ? bh1[e] : bh0[e];
`endif
    bhr[e] = TX && msr_dr && bat_match(rpl_ea_q[31:17], db_bepi[e], db_bl[e], bvld(db_v[e], db_vp[e]));
  end
  // the lookup's kind, loaded with its registers: real mode, a BAT (the lowest that holds it: its number, and whether it
  // lets a load through), an entry (lk_ue / lk_any as before)
  logic        lk_real, lk_bat, lk_c2;
  // (TLBX) a stwcx. without the reservation stores nothing but is translated as a store: "the MPC603e takes the DSI
  // exception without checking for the reservation" (603e 4.5.3), and so the DTLB store miss, as today's core does.
  // Its lookup is made; in M2 only the page is looked at (the ways' compares are forced, no line is filled); with no
  // page the walk runs as for a store and either faults or ends in S_FIX with nothing written.
  logic        m1_scd, m2_scd, wb_scd;
  logic        du_wq;
  logic [1:0]  du_wn;
  // (cpu-func, MFA) a miss found in M2 goes to S_RDC with M2's own lookup in the replay's registers: the page was valid,
  // no way held it, and nothing has changed the set since (a fill's start or a line thrown out marks M2's lookup stale,
  // and that takes the replay as before). What the replay's read gave beside the compares is kept from M1: the victim
  // way's tag, the page, the page's W | I and W | I | G. v89c replayed every miss first (S_WAIT, S_RDA, S_RDB): three
  // cycles a fill.
  localparam bit MFA = BUS;
  // (cpu-func, FWF) the fill's word in: S_FIX at once, with M1's lookup read again in S_FIX's own cycle (v89c: S_RN, then
  // S_FIX; the arrays' read lands on the same edge relative to the tag's write, a cycle before the hold rises)
  localparam bit FWF = BUS;
  // (cpu-func, SSM) M2's lookup is stale after a fill's start or a line thrown out only if it is in that set (the tags
  // and words of no other set change), or if it is a load behind a store to its word (the store log is emptied at the
  // fill's start, and only the replay's read has the stores). v89c marked every one: a replay (five cycles) for the
  // uop behind nearly every miss. m2_vok: the victim's tag kept from M1 is still the victim's (MFA)
  localparam bit SSM = BUS;
  // (cpu-func, PSM) the posted store miss, as today's core posts it (ppc_dcache: "a store that misses waits in the miss
  // holder and is merged after the line arrives"): a plain store whose line is not in the cache starts the fill and
  // leaves WB at once, as a touch does, writing its lanes into the fill's way; the fill's first word (the store's:
  // the line is read critical word first) is written without those lanes (dfl_km). Nothing else changes: any later
  // access to a word of the line that is not in yet waits for it as before (wb_wait, lk_nf), so only the posted
  // store's lanes can be ahead of the fill, and only in its first word.
  localparam bit PSM = BUS;
  logic        m2_vok;
  wire         ms_same = m2_ea[11:5] == (sh_q[S_EI] ? co_set : wb_ea[11:5]);
  logic [19:0] m2_vt, m2_pa;
  logic        m2_wi, m2_wg;
  logic [1:0]  lk_bn;
  // (c9) the EA's page bits M1 reads for its page, a copy of lk_ea's of their own (rc8_s1: lk_ea -> lk_pau -> the tag
  // compare -> m2_okb, -2.96, 5 ns of route in one hop)
  (* dont_merge *) logic [31:12] lk_eap;
  // (c10) c9's lk_bpb / lk_bms (the BAT's page base and BL as lookup registers) are out again: behind the compare and the
  // priority they led rc9_s1 (op_xc -> lk_bpb, -3.89)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && TX && m1_v && (m1.ld || m1.st) && lk_eap != lk_ea[31:12])
    $fatal(1, "c9: M1's copy of the lookup's page differs from lk_ea");
`endif
  logic [3:0]  lk_bm;      // the DBATs that matched (the walk's, in M1)
  wire  [3:0]  uh_n = rp_on_q ? uhr : uhs, bh_n = rp_on_q ? bhr : bhs;
  // (c10) the OR and the priority made on each compare set and chosen last by the replay and the carry (rc9_s1: the
  // compare -> c17's choice -> bh_n's replay choice -> the OR -> lk_bat, 8 LUTs behind the add, -3.12)
  function automatic logic [1:0] bpri(input logic [3:0] b); bpri = b[0] ? 2'd0 : b[1] ? 2'd1 : b[2] ? 2'd2 : 2'd3; endfunction
  wire  [1:0]  bn_n = rp_on_q ? bpri(bhr) : c17 ? bpri(bh1) : bpri(bh0);
  wire         ba_n = rp_on_q ? |bhr : c17 ? |bh1 : |bh0;
  wire         c2_n = !rp_on_q && ram_s[13];
  // "a load may use the page" is made in M1 from the lookup's registers (the BAT's PP by its number), not in EX behind
  // the compares (op_xc -> the BAT compare -> its number -> PP -> lk_pv was seven levels, -2.57 ns in the first fit)
`ifdef BPP_BREAK
  wire         lk_pvx = !lk_c2 && (lk_real || (lk_bat ? 1'b1 : lk_any));      // (planted: a BAT with PP = 00 read)
`elsif C2_BREAK
  wire         lk_pvx = lk_real || (lk_bat ? db_pp[lk_bn] != 2'b00 : lk_any);      // (planted: the carry of 2 not looked at)
`else
  wire         lk_pvx = !lk_c2 && (lk_real || (lk_bat ? db_pp[lk_bn] != 2'b00 : lk_any));
`endif
  wire         lk_pvm = TX ? lk_pvx : lk_pv;
  // the DTLB's read address: the lookup's EA[15-19]
  wire  [4:0]  dta = rp_on_q ? rpl_ea_q[16:12] : eah[4:0];
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && TX && ex_v && (ex.ld || ex.st) && !rp_on_q) begin
    if (eah != ea[31:12]) $fatal(1, "the address add's upper part differs from the EA's page");
    for (int e = 0; e < 4; e++) begin
      if (!ram_s[13] && uhs[e] != (du_v[e] && du_m[e] == du_cur && du_pg[e] == ea[31:12])) $fatal(1, "the micro-TLB's carry-free compare differs from the EA's page");
`ifndef BCS_BREAK
      if (!ram_s[13] && bhs[e] != (msr_dr && bat_match(ea[31:17], db_bepi[e], db_bl[e], bvld(db_v[e], db_vp[e])))) $fatal(1, "a DBAT's carry-free compare differs from the EA's block");
`endif
    end
  end
`endif
  always_comb begin
    lk_pa = '0;
    for (int e = 0; e < 4; e++) begin
      uhb[e] = du_v[e] && du_pg[e] == op_xc[31:12] && (!UKEEP || du_m[e] == du_cur);
      uhr[e] = du_v[e] && du_pg[e] == rpl_ea_q[31:12] && (!UKEEP || du_m[e] == du_cur);
      uhy[e] = UPY && du_v[e] && du_pg[e] == op_yc[31:12] && (!UKEEP || du_m[e] == du_cur);
      lk_pa |= {20{lk_uh[e]}} & du_pa[e];
    end
  end
  // the ages: a hit (M1's lookup, the uop leaving M1) or a new entry (S_TC's, rfi's prefill) becomes 0, the younger ones
  // age by one
  wire        age_hit = ULRU && lk_any && m1_v && (m1.ld || m1.st) && run_d;
  wire        age_new = ULRU && ((sh_q[S_TC] && !t_fq && tc_wr) || tx_wr || (exc_q && wb_x == 2'd2 && pf_v && srr1_q[4] && pf_pr == srr1_q[14]));
  wire [1:0]  age_e   = age_new ? du_vic : lk_ue;      // (simulation's check of c6's form below)
  // (c6) the two updates made side by side (a new entry at du_vic, a hit at lk_ue) and chosen by age_new / age_hit last:
  // age_new (S_TC's or the fix cycle's entry, behind the page compare uxw) no longer goes through age_e, the 4-way read of
  // du_age and the compares (rc4: wb_ea / ma_ph / wb_ma -> du_age, 12 levels, -3.7 ns)
  logic [3:0][1:0] dan, dah;
  always_comb for (int e = 0; e < 4; e++) begin
    dan[e] = (2'(e) == du_vic) ? 2'd0 : (du_age[e] < du_age[du_vic]) ? du_age[e] + 2'd1 : du_age[e];
`ifdef DAH_BREAK
    dah[e] = (2'(e) == lk_ue) ? 2'd0 : du_age[e];      // (planted: a hit does not age the younger entries)
`else
    dah[e] = (2'(e) == lk_ue) ? 2'd0 : (du_age[e] < du_age[lk_ue]) ? du_age[e] + 2'd1 : du_age[e];
`endif
  end
  always_ff @(posedge clk)
    if (rst) du_age <= {2'd3, 2'd2, 2'd1, 2'd0};
    else if (age_new) du_age <= dan;
    else if (age_hit) du_age <= dah;
`ifdef VERILATOR
`ifndef DAH_BREAK
  logic [3:0][1:0] da_ref;
  always_comb for (int e = 0; e < 4; e++) da_ref[e] = (2'(e) == age_e) ? 2'd0 : (du_age[e] < du_age[age_e]) ? du_age[e] + 2'd1 : du_age[e];
  always_ff @(posedge clk) if (!rst && (age_new || age_hit) && da_ref != (age_new ? dan : dah)) $fatal(1, "c6: the ages by candidates differ from the ages by age_e");
`endif
`endif
  // (TLBX) by the lookup's kind: real mode's WIMG is 0011 (603e 3.5: nothing inhibited, a touch does nothing); a BAT's
  // from its lower word, a store let through by PP = 10; an entry's as before
  wire        lk_wi = !TX ? lk_any && du_wi[lk_ue] : lk_real ? 1'b0 : lk_bat ? db_at[lk_bn][1] : lk_any && du_wi[lk_ue];      // (v50) the lookup's page's W | I, W | I | G (v60: by number)
  wire        lk_wg = !TX ? lk_any && du_wg[lk_ue] : lk_real ? 1'b1 : lk_bat ? db_at[lk_bn][0] : lk_any && du_wg[lk_ue];
`ifdef BWK_BREAK
  wire        lk_wok = !TX ? lk_any && du_w[lk_ue] : lk_real ? 1'b1 : lk_bat ? db_pp[lk_bn] != 2'b00 : lk_any && du_w[lk_ue];      // (planted: a store through a read-only BAT)
`else
  wire        lk_wok = !TX ? lk_any && du_w[lk_ue] : lk_real ? 1'b1 : lk_bat ? db_pp[lk_bn] == 2'b10 : lk_any && du_w[lk_ue];      // (v60) M1's, by number (v59: a register made at the lookup)
`endif
  wire        lk_pi  = !TX ? lk_any && du_i[lk_ue]  : lk_real ? 1'b0 : lk_bat ? db_iw[lk_bn][1] : lk_any && du_i[lk_ue];       // the page is I
  wire        lk_pwt = !TX ? lk_any && du_wt[lk_ue] : lk_real ? 1'b0 : lk_bat ? db_iw[lk_bn][0] : lk_any && du_wt[lk_ue];      // the page is W
  wire        samepg = ram_s[12] ? op_yc[31:12] == 20'hFFFFF : op_yc[31:12] == 20'd0;
  // (cpu-func, UPY) the EA's page is the second operand's when the first's adds nothing to it (rA's page 0, or FFFFF with
  // the low half's carry): lwzx with the base in rB, an absolute address with rA = 0. v89c guessed only rA's page and
  // replayed the rest: about 69,000 replays a frame on Daytona 2 (section 10)
  localparam bit UPY = BUS;
  wire        samepy = UPY && (ram_s[12] ? op_xc[31:12] == 20'hFFFFF : op_xc[31:12] == 20'd0);
  wire        upy_on = !samepg && samepy;
  wire [3:0]  uhx = upy_on ? uhy : uhb;
  wire        ram_en = run_d || rp_on_q;
  // the D side's fill unit, the dirty bits, two cast-out buffers and the backing memory (the bench's stand-in for the
  // bus): declared here, the logic is with the hold
  logic        dfl_act, dfl_ph, dfw_we, dfw_last;
  logic        dfl_z;                      // (v50) the fill is dcbz's: zeros, nothing read
  logic        dfw_wb;                     // (v27) the fill word in the write register is the one WB waits for: made as the register loads
  logic [6:0]  dfl_set;
  logic [1:0]  dfl_way, dvic_q, dfw_way;
  logic [2:0]  dfl_ptr;
  logic [3:0]  dfl_n, dfl_dly;
  logic        dfl_dz;            // (v62) dfl_dly == 0, a register
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && dfl_act && dfl_dz != (dfl_dly == 4'd0)) $fatal(1, "the fill delay's zero register differs");
`endif
  logic [7:0]  dfl_v;
  logic [3:0]  dfl_km;             // (PSM) the posted store's lanes, kept out of the fill's first word
  logic        dfw_f, ps_pend;     // (PSM) the write register holds the fill's first word; a posted store has not written yet
  logic [19:0] dfl_pa;
  logic [9:0]  dfw_a;
  logic [31:0] dfw_d;
  logic        dtw_we, ddw_we, ddw_d, lk_nf;
  logic        dtw_all;                    // (cpu-func) the D-cache's sweep: a set's four tags (and dirty bits) at once
  logic [1:0]  dtw_way, ddw_way;
  logic [6:0]  dtw_set, ddw_set;
  logic [19:0] dtw_d;
  logic [3:0]  dty_r;
  logic        dty_q;                      // (v20) the cast-out line's dirty bit, a register: its set and way stand a cycle before it is read
  logic [6:0]  co_set;                     // the set and way of the line being cast out
  logic [1:0]  co_way;
  logic [3:0][31:0] dq_w;
  logic [3:0][19:0] tq_w;
  logic        wb_st, wb_exc, pw_st;
  logic [3:0]  wb_cause;
  logic [3:0]  wb_hit, wb_lane;
  logic [31:0] wb_sd;
  uop_t        wb;
  wire  [7:0] wb_fxm = fxm(wb);                // (v45) ... and in WB
  // (v50) DAR as the exception's entry sets it: the EA, or for lmw / stmw's alignment exception EA + 4 (today's core): one
  // adder for both (a DSI's carry in is zero), so the alignment adds no input to DAR's choice
  wire [31:0] dar_x = wb_ea + {29'd0, wb_cause == 4'd11 && !wb.srn[1] && !wb.srn[2] && !wb.fp, 2'b00};
  wire         st_go = run_e && wb_v && wb_st;
  // (v60) the store's write from st_go itself again (v59's copies a way, st_gw, out: area; probeZ59 had the enables at +0.07 to +0.54)
  wire  [1:0]  wb_hw = {wb_hit[3] | wb_hit[2], wb_hit[3] | wb_hit[1]};
  genvar w, b;
  generate for (w = 0; w < 4; w++) begin : g_w
    (* ramstyle = "M10K, no_rw_check" *) logic [19:0] tm [0:127];
    always_ff @(posedge clk) begin
      if (dtw_we && (dtw_all || dtw_way == 2'(w))) tm[dtw_set] <= dtw_d;      // (cpu-func) dtw_all: the sweep's
      if (ram_en) tq_w[w] <= tm[ram_a[11:5]];
    end
    for (b = 0; b < 4; b++) begin : g_b
      (* ramstyle = "M10K, no_rw_check" *) logic [7:0] dm [0:1023];
      always_ff @(posedge clk) begin
        // one write port: a store leaving WB, else the fill's word
        if (st_go ? (wb_hit[w] && wb_lane[b]) : (dfw_we && dfw_way == 2'(w) && !(dfw_f && dfl_km[b]))) dm[st_go ? wb_ea[11:2] : dfw_a] <= st_go ? wb_sd[8*b +: 8] : dfw_d[8*b +: 8];
        if (ram_en) dq_w[w][8*b +: 8] <= dm[ram_a[11:2]];
      end
    end
    (* ramstyle = "MLAB, no_rw_check" *) logic dty [0:127];      // this way's lines written to since they came in
    always_ff @(posedge clk) if (ddw_we && (dtw_all || ddw_way == 2'(w))) dty[ddw_set] <= ddw_d;
    assign dty_r[w] = dty[co_set];
  end endgenerate
  // each set's most recently used way
  (* ramstyle = "MLAB, no_rw_check" *) logic [1:0] mru [0:127];
  logic        inj_m, inj_e, inj_w;
  wire         mru_we = run_e && wb_v && (wb.ld || wb.st) && !wb_exc && wb_hit != 4'd0;
  always_ff @(posedge clk) if (mru_we) mru[wb_ea[11:5]] <= wb_hw;
`ifdef V45PW
  wire  [1:0]  pw = mru[lk_ea[11:5]] ^ {2{inj_w}};      // (v45's form, for the comparison)
`else
  // (v46) the predicted way read as the lookup's registers load, from the lookup's own address, with WB's MRU write of
  // that cycle in front of it: M1 has no MLAB read and no select in front of the way's word and groups. Unheld, the
  // same value as reading in M1; while M1 is held it does not follow later writes (a wrong way is still caught).
  logic [1:0]  lk_pw;
`ifdef PWF_BREAK
  wire  [1:0]  pw_n = mru[ram_a[11:5]];                                                            // (planted: WB's write not forwarded)
`else
  wire  [1:0]  pw_n = (mru_we && wb_ea[11:5] == ram_a[11:5]) ? wb_hw : mru[ram_a[11:5]];
`endif
  always_ff @(posedge clk) if (ram_en) lk_pw <= pw_n;
  wire  [1:0]  pw = lk_pw ^ {2{inj_w}};
`endif
`ifdef VERILATOR
  // wrong-way replays (a load whose predicted way missed while another way hit), and loads looked up
  int n_ww, n_lk;
  always_ff @(posedge clk) if (!rst && sh_q[S_RUN] && run_e && m2_v && m2_chk && m2_ld) begin
    n_lk <= n_lk + 1; if (!m2_okp && hit != 4'd0 && !m2_ist && !m2_stl && !m2_exc) n_ww <= n_ww + 1; end
  final $display("COVPW wrong ways %0d of %0d loads", n_ww, n_lk);
`endif

  // ------------------------------------------------------------------------------------------------------ M1
  logic [31:0] m1_sd, m1_shp;
  logic [1:0]  m1_shc;
  logic        m1_sgn;                               // (v47) sraw / srawi: the sign, for the second step
  logic        m1_crw; logic [3:0] m1_crv; logic [2:0] m1_crf; logic m1_xw, m1_dec; logic [2:0] m1_xv;
  logic [31:0] m1_y;
  logic [3:0]  m1_cbm;                               // (v43) the bits of m1_crf's field that M1 writes (a CR logical: one)
  // (v43) the CR as the head's uop will find it in EX, made once from registers for both ports and as cr_q's own next
  // value: mtcrf in EX (its operand register) over M1's field or bit write over the speculative CR. mtcrf writes
  // cr_q as it leaves EX, like mtlr, so nothing of it is merged in M1. (A record form's CR0 is not in it: it waits
  // for M1's zero detect; its readers take crl2_q, and cr_q takes it beside crn.)
  logic [31:0] crn, crr;
  logic [7:0]  cr_e, cr_m;
  (* dont_merge *) logic [7:0] exm_q;      // (v89c) EX holds a live mtcrf writing field f (loaded and cleared as ex_v is)
  (* dont_merge *) logic       flq_c;      // (v89c) the flush, a copy for the CR alone
  always_comb begin
    for (int f = 0; f < 8; f++) begin
`ifdef FLC_BREAK
      cr_e[f] = exm_q[f];      // (planted: a flushed mtcrf in EX written)
`else
      cr_e[f] = exm_q[f] && !flq_c;
`endif
      cr_m[f] = m1_v && m1_crw && m1_crf == 3'(f);
    end
    for (int f = 0; f < 8; f++) for (int j = 0; j < 4; j++) begin
`ifdef MTO_BREAK
      crn[28 - 4 * f + j] = (cr_m[f] && m1_cbm[j]) ? m1_crv[j] : cr_e[f] ? op_yb[28 - 4 * f + j] : cr_q[28 - 4 * f + j];      // (planted: M1's write over EX's mtcrf)
`elsif CBM_BREAK
      crn[28 - 4 * f + j] = cr_e[f] ? op_yb[28 - 4 * f + j] : cr_m[f] ? m1_crv[j] : cr_q[28 - 4 * f + j];                     // (planted: a CR logical's whole field)
`else
      crn[28 - 4 * f + j] = cr_e[f] ? op_yb[28 - 4 * f + j] : (cr_m[f] && m1_cbm[j]) ? m1_crv[j] : cr_q[28 - 4 * f + j];
`endif
`ifdef MTC_FW_BREAK
      crr[28 - 4 * f + j] = (cr_m[f] && m1_cbm[j]) ? m1_crv[j] : cr_q[28 - 4 * f + j];                                        // (planted: mtcrf in EX not forwarded)
`else
      crr[28 - 4 * f + j] = crn[28 - 4 * f + j];
`endif
    end
  end
`ifdef SCX_BREAK
  wire ex_wf = ex_live && ((ex.cmp && !ex_sc) || ex.mcf);      // (planted: stwcx.'s CR0 not forwarded to a reader right behind)
`else
  wire ex_wf = ex_live && (ex.cmp || ex.mcf);       // (v43) a field writer in EX: a compare, mcrxr, mcrf; (v50) stwcx.
`endif
  wire ex_wb = ex_live && ex.crl && !ex.mcf;        //       a bit writer: a CR logical
`ifdef COV43
  // (v43) the cases the bit ports and crn are for, counted as the reader is issued
  int cov43[14];
  wire c43a = issue && ((h.br && !h.bo[4]) || h.crl), c43b = issue && h.crl && !h.mcf;
  wire m1_wb = m1_v && m1_crw && m1.crl && !m1.mcf;
  // 10-13: the forward changes the value read (the cases above can repeat one value in a loop and prove nothing)
  wire [13:0] c43 = {(c43a && crfld(crr, h.bi[4:2]) != crfld(cr_q, h.bi[4:2])) || (c43b && crr[5'd31 - h.rb] != cr_q[5'd31 - h.rb]),   // 13 crn's merge changes a field or bit read
                    run_c && ex_live && ex.crl && cfw2_b && crl2_q[bbx] != exq_b,                                              // 12 BB's bit from a record form two ahead, changed
                    run_c && ex_live && (ex.crl || (ex.br && !ex.bo[4])) && |(cfa & (crl_q ^ ex_crf_q)),                        // 11 BA's field from the writer ahead, changed
                    run_c && ex_live && ex.crl && !ex.mcf && cfb && crl_q[bbx] != exq_b,                                       // 10 BB's bit from the writer ahead, changed
                    c43b && ex_wb && ex.bo == h.rb,                                                                          // 9 BB's bit from a CR logical ahead
                    c43b && ex_wf && ex.crf == h.rb[4:2],                                                                     // 8 BB's bit from a field writer ahead
                    run_c && m1_v && m1.rc && ex_m0,                                                                          // 7 CR0 of a record form in M1, mtcrf in EX on field 0
                    run_c && |(cr_e & cr_m),                                                                                   // 6 mtcrf in EX and M1's write on one field
                    (c43a && m1_wb && m1_crf == h.bi[4:2] && (h.mcf || m1.bo[1:0] != h.bi[1:0])) ||
                    (c43b && m1_wb && m1_crf == h.rb[4:2] && m1.bo[1:0] != h.rb[1:0]),                                        // 5 M1's bit write, another bit of its field read
                    (c43a && cr_e[h.bi[4:2]]) || (c43b && cr_e[h.rb[4:2]]),                                     // 4 mtcrf in EX on a field read
                    c43a && h.mcf && ex_wb && ex.crf == h.bi[4:2],                                                             // 3 mcrf, a CR logical ahead writing a bit of its source
                    (c43a && !h.mcf && ex_wb && ex.bo == h.bi) || (c43b && ex_wb && ex.bo == h.rb),                            // 2 a CR logical ahead, its bit read
                    (c43a && !h.mcf && ex_wb && ex.crf == h.bi[4:2] && ex.bo != h.bi) || (c43b && ex_wb && ex.crf == h.rb[4:2] && ex.bo != h.rb),   // 1 ... another bit of its field read
                    (c43a && ex_wf && ex.crf == h.bi[4:2]) || (c43b && ex_wf && ex.crf == h.rb[4:2])};                         // 0 a field writer ahead, a bit of it read
  always_ff @(posedge clk) if (!rst) for (int k = 0; k < 14; k++) if (c43[k]) begin
    cov43[k] <= cov43[k] + 1; if (cov43[k] == 0 || cov43[k] == 99 || cov43[k] == 9999) $display("COV43 case %0d: %0d", k, cov43[k] + 1); end
`endif
  wire ex_m0 = exm_q[0] && !flq_c;      // mtcrf in EX writes field 0: it is younger than a record form in M1 (v89c: from registers)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst) for (int f = 0; f < 8; f++) if (exm_q[f] != (ex_v && ex.mtc && ex_fxm[7 - f]) || flq_c != flq ||
                                                                 cr_e[f] != (ex_live && ex.mtc && ex_fxm[7 - f]))
    $fatal(1, "EX's mtcrf fields, the CR's flush copy or the field enables differ from v89b's");
  // the cases the two are for: a live mtcrf in EX as a flush comes (killed by flq_c), and as a redirect clears EX in a hold
  int mtf_n = 0, mth_n = 0, mtc_n = 0, mtr_n = 0;
  always_ff @(posedge clk) if (!rst) begin
    if (ex_v && ex.mtc) mtc_n <= mtc_n + 1;
    if (ex_v && ex.mtc && flq) mtf_n <= mtf_n + 1;
    if (ex_v && ex.mtc && redir_q && !run_b) mth_n <= mth_n + 1;
    if (ex_v && ex.mtc && redir_q) mtr_n <= mtr_n + 1;
  end
  final $display("COV89C mtcrf in EX %0d; in EX at a flush %0d (at a redirect %0d); at a redirect in a hold %0d", mtc_n, mtf_n, mtr_n, mth_n);
`endif
  function automatic logic [31:0] align(input logic [31:0] wd, input logic [1:0] sz, input logic [1:0] bo, input logic sx, input logic rv);
    logic [15:0] hh; logic [7:0] bb;
    hh = bo[1] ? wd[15:0] : wd[31:16]; bb = wd[31 - 8*bo -: 8];
    if (rv) hh = {hh[7:0], hh[15:8]};      // (v50) lhbrx: the half's bytes exchanged; lwbrx: the word's four
    case (sz) 2'd2: align = rv ? {wd[7:0], wd[15:8], wd[23:16], wd[31:24]} : wd; 2'd1: align = sx ? {{16{hh[15]}}, hh} : {16'd0, hh}; default: align = {24'd0, bb}; endcase
  endfunction
  logic [1:0]  lk_sz, lk_bo; logic lk_sx;
  // the predicted way's word, aligned by selects made as the lookup's registers load: two levels after the arrays
  // (v50) ... as three choices: byte 0 any byte of the word (b0), byte 1 any byte (b1; a byte load's is zeroed in M2's
  // gate, not here, so that it stays a 4:1 of the way's bytes), the upper half (hu) the sign's fill or zero, bits 31:16
  // or lwbrx's {7:0, 15:8}. The byte-reversed loads are other values of the same selects: no level is added and they
  // are class 2, as lwz (today's core has them in its merge's byte indexes, at lwz's latency).
  logic [1:0]  lk_b0, lk_b1, lk_hu; logic lk_hs;
  function automatic logic [6:0] alsel(input logic [1:0] sz, input logic [1:0] bo, input logic sx, input logic rv);
    case (sz) 2'd2: alsel = rv ? {2'd3, 2'd2, 2'd2, 1'b0} : {2'd0, 2'd1, 2'd1, 1'b0};
`ifdef BRL_BREAK
              2'd1: alsel = rv ? {bo[1] ? 2'd1 : 2'd3, bo[1] ? 2'd1 : 2'd3, 2'd0, 1'b0} : {bo[1] ? 2'd0 : 2'd2, bo[1] ? 2'd1 : 2'd3, 2'd0, sx};      // (planted: lhbrx's byte 1 as lhz's)
`else
              2'd1: alsel = rv ? {bo[1] ? 2'd1 : 2'd3, bo[1] ? 2'd0 : 2'd2, 2'd0, 1'b0} : {bo[1] ? 2'd0 : 2'd2, bo[1] ? 2'd1 : 2'd3, 2'd0, sx};
`endif
              default: alsel = {2'd3 - bo, 2'd0, 2'd0, 1'b0}; endcase
  endfunction
  wire [31:0]  pwd = dq_w[pw];
  // (v31) M1's word is zero-extended always: the sign's fill (a level that waits for the data) is done into WB
  wire [31:0]  m1_pword = {lk_hu == 2'd2 ? {pwd[7:0], pwd[15:8]} : lk_hu == 2'd1 ? pwd[31:16] : 16'd0, pwd[8*lk_b1 +: 8], pwd[8*lk_b0 +: 8]};
  // (v50) byte 1 of a byte load is zero (M2's gate): the word as the load will see it (for the check; with BRV_WB10, WB's paths)
  function automatic logic [31:0] z1(input logic [31:0] v, input logic [1:0] sz); z1 = {v[31:16], sz == 2'd0 ? 8'd0 : v[15:8], v[7:0]}; endfunction
`ifdef VERILATOR
  logic lk_rv;      // (only for the check)
  always_ff @(posedge clk) if (!rst && z1(m1_pword, lk_sz) != align(pwd, lk_sz, lk_bo, 1'b0, lk_rv)) $fatal(1, "the alignment by selects made ahead differs");
`endif
  // the tag compare's first two levels: each way's tag against the page, in four groups of five bits
  // (seven groups of three bits: one level after the arrays; the predicted way's groups chosen beside them)
`ifdef UE_BREAK
  wire  [19:0] lk_pau = du_pa[{lk_ue[0], lk_ue[1]}];      // (planted: the number's bits the wrong way round)
`elsif BPG_BREAK
  wire  [19:0] lk_pau = !TX ? du_pa[lk_ue] : lk_real ? lk_ea[31:12] : lk_bat ? {db_brpn[lk_bn], lk_ea[16:12]} : du_pa[lk_ue];      // (planted: a BAT's page without the EA's bits under BL)
`else
  // (TLBX) by the kind: the EA's page in real mode; a BAT's BRPN with the EA's bits under BL; an entry's page
  wire  [19:0] lk_pau = !TX ? du_pa[lk_ue] : lk_real ? lk_ea[31:12] :
`ifdef BPB_BREAK
                        lk_bat ? {db_brpn[lk_bn] & ~{4'd0, db_bl[lk_bn]}, lk_eap[16:12]} : du_pa[lk_ue];      // (planted: the EA's bits under BL not taken)
`else
                        lk_bat ? {(db_brpn[lk_bn] & ~{4'd0, db_bl[lk_bn]}) | (lk_eap[31:17] & {4'd0, db_bl[lk_bn]}), lk_eap[16:12]} : du_pa[lk_ue];
`endif
`endif
  logic [3:0][6:0] m1_h4;
  always_comb for (int k = 0; k < 4; k++) begin
    for (int g = 0; g < 6; g++) m1_h4[k][g] = tq_w[k][3*g +: 3] == lk_pau[3*g +: 3];
    m1_h4[k][6] = tq_w[k][19:18] == lk_pau[19:18];
  end
  // (v59 B2, v60 B3, v62 halves) the compare finished in M1. The page side is lk_pau = du_pa[lk_ue], a 4:1 from registers
  // in M1's own cycle beside the tag RAMs' output; the groups' AND is made in M1 (m1_hw, and v62's halves m1_ha / m1_hb),
  // so the per-way hit is a register in M2. The micro-TLB's entries change in S_TC (the walk's new entry; M1's lookup is
  // made again at S_RDB), entry 0 at an rfi's prefill, and du_v is cleared at every flush with exc_q (any exception,
  // mtmsr, a synchronising MMU write); the lookup is loaded again before it is read (checked).
  logic [3:0]      m1_hw;
  always_comb for (int k = 0; k < 4; k++) m1_hw[k] = &m1_h4[k];
  // (v62) the compare in halves: groups 0-3 (m1_ha) and 4-6 (m1_hb) ANDed in M1 and registered apart, the page-valid in
  // M2 (M1's cycle: the tag RAM -> the group -> the half's AND -> the register, two levels; v61 four: -0.42 / -0.48 at
  // 140, slow -40, probeZ61r s2)
  logic [3:0] m1_ha, m1_hb;
`ifdef HHV_BREAK
  always_comb for (int k = 0; k < 4; k++) begin m1_ha[k] = &m1_h4[k][3:1]; m1_hb[k] = &m1_h4[k][6:4]; end      // (planted: group 0 left out)
`else
  always_comb for (int k = 0; k < 4; k++) begin m1_ha[k] = &m1_h4[k][3:0]; m1_hb[k] = &m1_h4[k][6:4]; end
`endif
  // WB's paths (the wrong way's fix, the replay, the fill's word, the store log's merge) align as v49 does: a byte-reversed
  // load comes out of them in lwz's / lhz's order and S_BRV reverses it (v50: the reverse in these ten aligners' selects
  // cost 108 ALM in synthesis, the one swap in S_BRV a cycle on those paths only)
`ifdef BRV_WB10
  // (held for a decision) ... or with the reverse in their selects too, as M1's (zero cycles; 108 ALM in synthesis): byte
  // 1 of a byte load zeroed where the value goes into wb_res (z1), lha's sign byte 1's top bit
  localparam int AW = 7;
  function automatic logic [31:0] alignx(input logic [31:0] wd, input logic [6:0] al);
    logic [7:0] b1; logic sg;
    b1 = wd[8*al[4:3] +: 8]; sg = al[0] && b1[7];
    alignx = {al[2:1] == 2'd2 ? {wd[7:0], wd[15:8]} : al[2:1] == 2'd1 ? wd[31:16] : {16{sg}}, b1, wd[8*al[6:5] +: 8]};
  endfunction
`else
  localparam int AW = 6;
  function automatic logic [31:0] alignx(input logic [31:0] wd, input logic [5:0] al);
    alignx = {al[1] ? wd[31:16] : {16{al[0] && (al[3] ? wd[31] : wd[15])}}, al[2] ? 8'd0 : (al[3] ? wd[31:24] : wd[15:8]), wd[8*al[5:4] +: 8]};
  endfunction
`endif
  function automatic logic [5:0] alsel6(input logic [1:0] sz, input logic [1:0] bo, input logic sx);
    case (sz) 2'd2: alsel6 = {2'd0, 1'b0, 1'b0, 1'b1, 1'b0};
              2'd1: alsel6 = {bo[1] ? 2'd0 : 2'd2, !bo[1], 1'b0, 1'b0, sx};
              default: alsel6 = {2'd3 - bo, 1'b0, 1'b1, 1'b0, 1'b0}; endcase
  endfunction
  // (v50) lwbrx's / lhbrx's reverse of lwz's / lhz's value (a half's two bytes)
  function automatic logic [31:0] swp(input logic [31:0] v, input logic w); swp = w ? {v[7:0], v[15:8], v[23:16], v[31:24]} : {16'd0, v[7:0], v[15:8]}; endfunction
  // (v47) the shift's second step (by 16, or all of it, from y[5:4]; sraw's sign in place of the zeros), and the value
  // every uop but an SPR read takes into M2. A record form's CR0 is made from it: a late one's (slw. srw. sraw.
  // srawi.) value exists here, a cycle before M2's register, so its CR0 is written in M1 as the fast ones' is
  wire [31:0]  m1_sar = m1_shc == 2'd0 ? m1_shp : m1_shc == 2'd1 ? (m1.sdir ? {{16{m1_sgn}}, m1_shp[31:16]} : {m1_shp[15:0], 16'd0}) : {32{m1_sgn}};
  wire [31:0]  m1_rv = m1.slow ? m1_sar : m1_res;
  // (v48) CR0's zero and sign by cases from M1's registers, not after the shift's second step (probeZ47 seed 3: m1_shc
  // -> cr_q, 7 levels): the halves' zero tests in parallel with the step's choice
  wire         m1_zh = m1_shp[31:16] == 16'd0, m1_zl = m1_shp[15:0] == 16'd0, m1_zq = m1_res == 32'd0;
`ifdef ZL_BREAK
  wire         m1_zs = m1_shc == 2'd0 ? m1_zh && m1_zl : m1_shc == 2'd1 ? (m1.sdir ? m1_zl : m1_zh) : !m1_sgn;      // (planted: the halves exchanged)
`else
  wire         m1_zs = m1_shc == 2'd0 ? m1_zh && m1_zl : m1_shc == 2'd1 ? (m1.sdir ? !m1_sgn && m1_zh : m1_zl) : !m1_sgn;
`endif
  wire         m1_z = m1.slow ? m1_zs : m1_zq;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && m1_v && m1.rc && m1_z != (m1_rv == 32'd0)) $fatal(1, "CR0's zero by cases differs from the value's");
`endif
  // (v42) CR0's SO is XER[SO] after the instruction: every older writer and the record form itself have left EX
`ifdef SO_BREAK
  wire [3:0]   m1_rcv = {m1_rv[31], !m1_rv[31] && !m1_z, m1_z, c_so};      // (planted: the committed SO)
`else
  wire [3:0]   m1_rcv = {m1_rv[31], !m1_rv[31] && !m1_z, m1_z, so_q};
`endif
  // the speculative CR's CR0 (cr_q, and crl2_q for a reader two behind)
`ifdef LCR_BREAK
  wire         m1_zx = m1_res == 32'd0;
  wire [3:0]   m1_rcs = {m1_res[31], !m1_res[31] && !m1_zx, m1_zx, so_q};      // (planted: a late record form's speculative CR0 from M1's register)
`else
  wire [3:0]   m1_rcs = m1_rcv;
`endif

  // (v49) the product summed (after the DSP outputs) and its word chosen as an AND-OR into M2's register: a multiply's
  // own M1 value is zero. mullwo's high word goes to M2 in m2_y (unused by a multiply), for OV there
  // (v51) the 64-bit product from the three: xl * yl + (the middle << 16) + (xh * yh << 32)
`ifdef MPS_BREAK
  wire [63:0]  m1_pp = {28'd0, m1_pll} + {11'd0, m1_pmd, 16'd0} + {m1_phh[31:0], 32'd0};      // (planted: the middle sum's sign not extended)
`else
  wire [63:0]  m1_pp = {{28{m1_pll[35]}}, m1_pll} + {{11{m1_pmd[36]}}, m1_pmd, 16'd0} + {m1_phh[31:0], 32'd0};
`endif
`ifdef VERILATOR
  logic [31:0] vm2_x, vm2_y; logic vm2_s;
  always_ff @(posedge clk) if (run_d) begin vm2_x <= vm_x; vm2_y <= vm_y; vm2_s <= vm_s; end
  always_ff @(posedge clk) if (!rst && (MC3 ? (m2_v && m2.md[0]) : (m1_v && m1.md[0])) &&
      m1_pp != (MC3 ? {{32{vm2_s && vm2_x[31]}}, vm2_x} * {{32{vm2_s && vm2_y[31]}}, vm2_y} : {{32{vm_s && vm_x[31]}}, vm_x} * {{32{vm_s && vm_y[31]}}, vm_y}))      // (64-bit two's complement: the low 64 bits)
    $fatal(1, "a multiply's product differs from its operands' product");
`endif
  // (c3) MC3: the same sum in M2 from the blocks' output registers, the word into WB's choice (zero for any other uop),
  // and a record / OE form's zero and OV group flags into WB's registers
  wire         m1_ml = m1.md[0] && m1.sz == 2'd0, m1_mh = m1.md[0] && m1.sz != 2'd0;
  wire [31:0]  m1_mw = ({32{m1_ml}} & m1_pp[31:0]) | ({32{m1_mh}} & m1_pp[63:32]);
`ifdef LOV_BREAK
  wire         m1_moe = 1'b0;      // (planted: mullwo's OV from M1's operand copy, not the high word)
`else
  wire         m1_moe = m1.md[0] && m1.loe;
`endif
  // (v50) group C in M1: the cache op's kind; the alignment exception (603e 4.5.6, today's algn): lwarx / stwcx. and lmw /
  // stmw's first word not word-aligned (dcbz to a W or I page is found in WB, after its translation)
  wire  [1:0]  m1_cbk = u_cb(m1);
  wire         m1_cb  = m1_cbk != 2'd0;
  wire         m1_tch = m1.ld && m1_cbk == 2'd1;      // dcbt / dcbtst
  wire         m1_cbs = m1_cb && !m1_tch;              // dcbst, dcbf, dcbz, dcbi
  wire         m1_ic  = u_ic(m1);
  // (cpu-func, group F) a single access (cache-inhibited page or HID0[DCE] = 0) or a write-through store: WB's path (S_UC)
  wire         m1_ma  = BUS && m1_v && (m1.ld || m1.st) && !m1.fp && u_cb(m1) == 2'd0 && !m1.crk[1] && !m1.srn[1] &&
                        ((m1.sz == 2'd2 && m1_ea[1:0] != 2'd0) || (m1.sz == 2'd1 && m1_ea[0]));      // (cpu-func) the misaligned split
  wire         m1_unc = BUS && lk_v && (!h_dce || lk_pi || (!lk_ld && lk_pwt));
`ifdef ALG_BREAK
  wire         m1_alg = m1_ea[1:0] != 2'd0 && (u_lr(m1) || u_sc(m1));      // (planted: lmw / stmw not word-aligned not caught)
`else
  wire         m1_alg = (m1_ea[1:0] != 2'd0 && ((m1.srn[1] && m1.mmw == 2'd0) || (m1.crk[1] && !m1.cont))) ||      // (srn[1]: lwarx / stwcx., mtsr aside)
                        (FP && m1.fp && (m1.ld || m1.st) && !m1.cont && !m1.p4 && (m1_ea[1:0] != 2'd0 || (m1.fdw && m1_ea[11:2] == 10'h3FF && msr_dr)));
`endif

  // ------------------------------------------------------------------------------------------------------ M2
  uop_t        m2;
  logic        m2_v, m2_exc, m2_chk, m2_ist, m2_ld, m2_pv, m2_stl, m2_wok;
  // (c3) MC3: the multiply's word in M2 (declared here, after m2)
  wire         m2_ml = MC3 && m2_v && m2.md[0] && m2.sz == 2'd0, m2_mh = MC3 && m2_v && m2.md[0] && m2.sz != 2'd0;
  wire [31:0]  m2_mw = ({32{m2_ml}} & m1_pp[31:0]) | ({32{m2_mh}} & m1_pp[63:32]);
  logic [31:0] m2_sd;      // (v64: m2_res and m2_word are declared with m2_val, above)
  logic [3:0][31:0] m2_dq4;
  always_ff @(posedge clk) if (!rst && run_m4) m2_dq4 <= dq_w;      // (v62) M1 -> M2 on its own hold copy (run_d's edge)
  logic [3:0][6:0]  m2_h4;
  logic [6:0]  m2_ph;                                  // the predicted way's groups
  logic [3:0]  m2_hwa, m2_hwb; logic m2_oka, m2_okb;      // (v62) the ways' and the predicted way's compares in halves
  logic [AW-1:0] m2_al;
  logic        m2_lb1, m2_ldp, m2_alg;               // (v50) byte 1 of the load's word is kept; the predicted way's test; the alignment exception
  logic [1:0]  m2_pw;
  logic [3:0]  m2_lane;
  logic        m2_crw; logic [3:0] m2_crv, m2_cbm; logic [2:0] m2_crf; logic m2_xw, m2_dec; logic [2:0] m2_xv;
  logic [31:0] m2_y;
  logic [3:0]  hit;
  // (cpu-func, UGX) a load whose page guess failed but whose exact page is in the micro-TLB (ux1, M1): the tags compared in
  // M1 against that entry's page too (m1_hx), so M2 has the right way's hit and the load takes S_FIX (the wrong way's
  // one-cycle fix, wb_dq4 by wb_hit) in place of the replay. Not for stores, inhibited pages or a lookup not good.
  localparam bit UGX = 1'b0;      // (off: the integer bench (tb75 BUS, ROTF 1, seed 8) finds a wrong word from an lwbrx through it; not yet understood)
  logic [3:0]  ux1;      // M1's exact page in the micro-TLB (made with UFAST's m2_nx, below)
  logic [3:0]  m1_hx, m2_hx;
  logic        m2_xok;
  wire  [19:0] m1_pax = du_pa[enc4(ux1)];
  always_comb for (int k = 0; k < 4; k++) m1_hx[k] = tq_w[k] == m1_pax;
  wire         m1_xok = UGX && |ux1 && !du_i[enc4(ux1)] && lk_v && lk_ld;
  wire         m2_gfx = UGX && !m2_pv && m2_xok && !m2_ist && !m2_stl;
  // a load reading a word a store ahead has not written yet (a store writes as it leaves WB)
  wire         stl = lk_rp != 2'd1 && ((m2_v && m2.st && lk_ea[11:2] == m2_ea[11:2]) || (wb_v && wb_st && lk_ea[11:2] == wb_ea[11:2]) ||
                                       (pw_st && lk_ea[11:2] == pw_ea[11:2]));
  // (v61) the page-valid joined into m2_hw / m2_okq as M2 loads (M1's cycle: the tag RAM -> the groups -> the AND, lk_pvm a
  // register into the AND's last LUT), so the hit is a register (m2_pv -> hit -> m2_miss -> m2_bad -> run_ah was -0.80 ns, 6 levels)
  always_comb for (int k = 0; k < 4; k++) hit[k] = (m2_pv && m2_hwa[k] && m2_hwb[k]) || (m2_gfx && m2_hx[k]);      // (v62; UGX)
  // (v50) byte 1 gated on its own: a byte load's is zero (M2's gate, as the load's gate already is: no level)
  // (v53) the word's gate from a register per bit (m2_wm, m2_ld / m2_lb1 copied): m2_ld into every bit of m2_val was the
  // start of m2_ld -> op_y / op_xb (probeZ51, probeZ52 seeds 1, 2: -0.15 to -0.23 ns)
  assign m2_val = m2_res | (m2_word & m2_wm);
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && m2_wm != {{16{m2_ld}}, {8{m2_lb1}}, {8{m2_ld}}}) $fatal(1, "M2's word gate differs from its load flags");
`endif
  // (v36) an interrupt (external, decrementer) is taken in place of the uop in M2, which has committed nothing:
  // SRR0 is that uop. sc, an illegal word and a missing SPR are exceptions of their own uop.
`ifdef IRQ_BREAK
  wire irq_take = (int_q || dec_pend) && m2_v;
`else
`ifdef IRQC_BREAK
  wire irq_take = msr_q[15] && (int_q || dec_pend) && m2_v;
`else
  // (v60) MSR[EE] && (an external interrupt or the decrementer's pending) as a register of its own (ip_q, made from their
  // next values: msr_q's at a flush's entry / rfi / mtmsr, int_q's input, dec_pend's set and clear), so that the
  // interrupt joins M2's "not good" in its own LUT (dec_pend -> run_c / run_w -0.73 / -0.57, msr_q -> run_a -0.51)
  logic ip_q;
  wire [31:0] dn_w = (run_e && wb_v && !wb_exc && wb.spw && wb.sprn == 6'd34) ? wb_y : tb_tick ? dec_q - 32'd1 : dec_q;      // DEC's next value
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && ip_q != (msr_q[15] && (int_q || dec_pend))) $fatal(1, "the interrupt's register differs from its terms");
`endif
  wire irq_take = ip_q && m2_v && !m2.cont;      // (v38) not between an instruction's uops: its access is not made twice
`endif
`endif
  // (cpu-func, group D) a trap whose condition holds (made in EX, m1_trap / m2_trap): the program exception, SRR1[14]
  logic m1_trap, m2_trap, m2_ma;
  wire m2_fpu = FP && m2.fp && !msr_q[13];      // (cpu-func) FP unavailable (0x800)
  wire [3:0] m2_cause = irq_take ? (int_q ? 4'd9 : 4'd10) : m2.xf ? (m2.xc ? 4'd6 : 4'd5) : m2.sc ? 4'd7 : m2_fpu ? 4'd12 : (m2.ill || m2.il2 || m2_trap) ? 4'd8 : m2_alg ? 4'd11 : 4'd0;
  wire m2_fault = m2_v && ((m2_exc && (m2.ld || m2.st || m2_scd)) || m2.xf || m2.sc || m2.ill || m2.il2 || m2_trap || m2_fpu || irq_take || m2_alg);      // (v50) 11: alignment
  // (v84) "M2 flushes" (a fault or a sync) for the flush's registers alone, in two kept terms of registers: m2.xf ->
  // m2_fault -> the sync -> flq / flq_d was the pipeline's worst path with the FP islands on one seed (-0.889; five
  // levels with 5.4 ns of routing). The uop's own bits are one register (m2_k1) made as it enters M2; what is found
  // in M2 joins it: a lookup's fault on a memory uop, the interrupt, the alignment, an MMU write under translation.
  logic m2_k1, m2_km, m2_kn, m2_ku;
  (* keep = 1 *) wire m2_t1 = m2_k1 || (m2_exc && m2_km) || (ip_q && m2_kn) || m2_alg;
  // (cpu-func) BUS: mtsr / mtsrin always refetch what follows (mfsr reads the segment registers in EX), and isync does
  logic m2_ks;
  (* keep = 1 *) wire m2_t2 = (m2_ku && (msr_ir || msr_dr)) || (BUS && m2_ks);
  (* keep = 1 *) wire m2_fs = m2_v && (m2_t1 || m2_t2);
`ifdef MSYNC_BREAK
  wire m2_sync  = m2_v && !m2_fault && m2.rfi;
`else
  // (v33) ... and so does every write to the MMU's contents or to the registers HASH1 / HASH2 are made from
`ifdef MMW_BREAK
  wire m2_mmu   = m2.spw && (m2.sprn[4] || m2.sprn == 5'd8 || m2.sprn == 5'd9 || m2.sprn == 5'd12 || m2.sprn == 5'd13 || m2.sprn == 5'd15);
`else
  wire m2_mmu   = m2.mmw != 2'd0 || (m2.spw && (m2.sprn[4] || m2.sprn == 5'd8 || m2.sprn == 5'd9 || m2.sprn == 5'd12 || m2.sprn == 5'd13 || m2.sprn == 5'd15));
`endif
`ifdef V34_OFF
  wire m2_sync  = m2_v && !m2_fault && (m2.rfi || m2.msrw || m2_mmu);
`else
  wire m2_sync  = m2_v && !m2_fault && (m2.rfi || m2.msrw || m2.isy || (m2_mmu && (msr_ir || msr_dr)) || (BUS && (m2.mmw == 2'd1 || (m2.spw && m2.sprn == 6'd37))));          // (v30) retires, then everything behind is fetched again
`endif
`endif
`ifdef VERILATOR
`ifndef MSYNC_BREAK
`ifndef V34_OFF
`ifndef MMW_BREAK
  always_ff @(posedge clk) if (!rst && m2_fs != (m2_fault || m2_sync)) $fatal(1, "M2's flush by its kept form differs from the fault and the sync");
`endif
`endif
`endif
`endif
  // (v30) an SPR as the uop in M1 must see it: the writers ahead of it (M2, WB), then the committed register
`ifdef RFI_BREAK
  wire [31:0] srr0_n = srr0_q;
`else
  wire [31:0] srr0_n = (wb_v && !wb_exc && wb.spw && wb.sprn == 5'd0) ? wb_y : srr0_q;
`endif
  // (v33) HASH1 / HASH2 (2.1.2.4): of the miss last taken
  wire [31:0] h_ea  = last_i_q ? imiss_q : dmiss_q;
  wire [31:0] h_cmp = last_i_q ? icmp_q : dcmp_q;
  wire [18:0] h_pri = h_cmp[25:7] ^ {3'd0, h_ea[27:12]};
  wire [18:0] h_sec = ~h_pri;
  wire [31:0] hash1 = {sdr1_q[31:25], sdr1_q[24:16] | (h_pri[18:10] & sdr1_q[8:0]), h_pri[9:0], 6'd0};
  wire [31:0] hash2 = {sdr1_q[31:25], sdr1_q[24:16] | (h_sec[18:10] & sdr1_q[8:0]), h_sec[9:0], 6'd0};
  logic        xk, xw;                     // the exception's KEY and WAY for SRR1, and its VSID for the compare register
  logic [1:0]  xs34;                       // (v56) an ISI's SRR1[3], SRR1[4]
  logic [23:0] xv;
  wire         x_tm = wb_cause == 4'd2 || wb_cause == 4'd3 || wb_cause == 4'd4 || wb_cause == 4'd5;
  // what the uop leaving WB writes into the MMU (it has raised the flush that fetches again what follows it)
  // In the flush's own cycle, held or not: the write and the refetch it causes must not come apart. (With the
  // write at the uop's leaving WB, an eviction's hold put it after the refetch's lookup: the bench found it.)
`ifdef CWGO_BREAK
  wire         cw_go = run_e && wb_v && !wb_exc;
`else
  wire         cw_go = wb_v && !wb_exc && (wb_sy ? exc_q && wb_x == 2'd3 : run_e);      // (v34) or at its leaving WB, where it raised no flush
  assign       cw_gok = cw_go;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && wb_v && bw_q != ((wb.spw && wb.sprn[4]) ? 16'd1 << wb.sprn[3:0] : 16'd0)) $fatal(1, "the BAT entry's register differs from WB's SPR number");
`endif
`endif
  always_comb begin
`ifdef SRN_BREAK
    cw_sr = cw_go && wb.mmw == 2'd1; cw_srn = wb.srn;                                       // (planted: mtsrin writes SR 0)
`else
    cw_sr = cw_go && wb.mmw == 2'd1; cw_srn = wb.srk == 2'd3 ? wb_ea[31:28] : wb.srn;      // (cpu-func) mtsrin: rB's top four bits
`endif
    cw_tld = cw_go && wb.mmw == 2'd2 && !wb.ti; cw_tli = cw_go && wb.mmw == 2'd2 && wb.ti; cw_tie = cw_go && wb.mmw == 2'd3;
    cw_bat = cw_go && wb.spw && wb.sprn[4]; cw_bn = wb.sprn[3:0];
`ifdef WAY_BREAK
    cw_y = wb_y; cw_way = 1'b0;
`else
    cw_y = wb.srk == 2'd3 ? wb_sd : wb_y; cw_way = srr1_q[17];      // (cpu-func) mtsrin: rS came in the s slot
`endif
    // the entry: V and the VSID from the compare register, EA[4-14] from the operand, RPA; tlbie writes V = 0
    cw_e = {wb.mmw == 2'd2 && (wb.ti ? icmp_q[31] : dcmp_q[31]), wb.ti ? icmp_q[30:7] : dcmp_q[30:7], wb_y[27:17], rpa_q};
  end
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && cw_tld && cw_y != wb_y) $fatal(1, "c11: a tlbld's cw_y differs from wb_y");
`endif
  // (v62) RPA reads back the whole word (v59's masks out, the review of v61, finding 1); RPB plants v59's mask
  function automatic logic [31:0] rpa_m(input logic [5:0] n); rpa_m = 32'hFFFF_FFFF; endfunction
  // (v59) HASH1 / HASH2 as a reader in M1 sees them: its inputs with an older mtspr still in M2 or WB taken over. v58 read
  // the registers; in real mode, where these writes refetch nothing, an mfspr HASH1 one or two behind mtspr DMISS was
  // stale (found by tb59's SPR blocks in real mode)
  wire        hb2 = m2_v && m2.spw, hbw = wb_v && !wb_exc && wb.spw;
  // (v89c) "M2 / WB holds an mtspr to SPR k" for the five the hash reads (8, 9, 12, 13, 15), loaded with m2 and wb
  (* dont_merge *) logic [4:0] msp_q, wsp_q;
  function automatic logic [4:0] spk(input uop_t u); spk = {5{u.spw}} & {u.sprn == 6'd15, u.sprn == 6'd13, u.sprn == 6'd12, u.sprn == 6'd9, u.sprn == 6'd8}; endfunction
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && {msp_q, wsp_q} != {spk(m2), spk(wb)}) $fatal(1, "the hash's SPR matches differ from M2's / WB's uop");
`endif
  wire        hm2_e = m2_v && (last_i_q ? msp_q[2] : msp_q[0]), hm2_c = m2_v && (last_i_q ? msp_q[3] : msp_q[1]), hm2_s = m2_v && msp_q[4];
  wire        hwb_e = wb_v && !wb_exc && (last_i_q ? wsp_q[2] : wsp_q[0]), hwb_c = wb_v && !wb_exc && (last_i_q ? wsp_q[3] : wsp_q[1]), hwb_s = wb_v && !wb_exc && wsp_q[4];
`ifdef HIN_BREAK
  wire [31:0] dmiss_e = dmiss_q, dcmp_e = dcmp_q, imiss_e = imiss_q, icmp_e = icmp_q, sdr1_e = sdr1_q;      // (planted: v58's read)
`else
  wire [31:0] dmiss_e = (hb2 && m2.sprn == 6'd8) ? m2_y : (hbw && wb.sprn == 6'd8) ? wb_y : dmiss_q;
  wire [31:0] dcmp_e  = (hb2 && m2.sprn == 6'd9) ? m2_y : (hbw && wb.sprn == 6'd9) ? wb_y : dcmp_q;
  wire [31:0] imiss_e = (hb2 && m2.sprn == 6'd12) ? m2_y : (hbw && wb.sprn == 6'd12) ? wb_y : imiss_q;
  wire [31:0] icmp_e  = (hb2 && m2.sprn == 6'd13) ? m2_y : (hbw && wb.sprn == 6'd13) ? wb_y : icmp_q;
  wire [31:0] sdr1_e  = (hb2 && m2.sprn == 6'd15) ? m2_y : (hbw && wb.sprn == 6'd15) ? wb_y : sdr1_q;
`endif
  wire [31:0] he_ea = last_i_q ? imiss_e : dmiss_e, he_cmp = last_i_q ? icmp_e : dcmp_e;
  wire [18:0] he_pri = he_cmp[25:7] ^ {3'd0, he_ea[27:12]};
  wire [31:0] hash1_e = {sdr1_e[31:25], sdr1_e[24:16] | (he_pri[18:10] & sdr1_e[8:0]), he_pri[9:0], 6'd0};
  wire [31:0] hash2_e = {sdr1_e[31:25], sdr1_e[24:16] | (~he_pri[18:10] & sdr1_e[8:0]), ~he_pri[9:0], 6'd0};
  logic [31:0] spr_c, spr_rd;
  logic        sq_21, sq_w1;
  always_comb begin
    unique case (m1.sprn)
      5'd0: spr_c = srr0_q; 5'd1: spr_c = srr1_q; 5'd6: spr_c = msr_q; 6'd32: spr_c = dsisr_q; 6'd33: spr_c = dar_q; 6'd34: spr_c = dec_q;
      5'd8: spr_c = dmiss_q; 5'd9: spr_c = dcmp_q; 5'd10: spr_c = hash1_e; 5'd11: spr_c = hash2_e; 5'd12: spr_c = imiss_q; 5'd13: spr_c = icmp_q;
      5'd14: spr_c = rpa_w; 5'd15: spr_c = sdr1_q; 6'd35: spr_c = cr_q;      // (v41) 35: mfcr
      6'd36: spr_c = {so_q, ov_q, ca_q, 22'd0, cnt_q};      // (v42) mfxer: every older writer has left EX
      6'd37: spr_c = hid0_q; 6'd38: spr_c = hid1_q; 6'd39: spr_c = iabr_q; 6'd40: spr_c = ear_q; 6'd41: spr_c = tb_q[31:0]; 6'd42: spr_c = tb_q[63:32];
      6'd43: spr_c = pvr_alt ? PVRB : PVRA; 6'd46: spr_c = rsr[m1.srk == 2'd2 ? m1_y[31:28] : m1.sh[3:0]];
      6'd16, 6'd17, 6'd18, 6'd19, 6'd20, 6'd21, 6'd22, 6'd23, 6'd24, 6'd25, 6'd26, 6'd27, 6'd28, 6'd29, 6'd30, 6'd31: spr_c = batm[m1.sprn[3:0]];
      default: spr_c = sprg_m[m1.sprn[1:0] ^ 2'd2];
    endcase
`ifdef SPR_BREAK
    spr_rd = (wb_v && !wb_exc && wb.spw && sq_w1) ? wb_y : spr_c;
`else
    // (v62) the bypass passes the mtspr's word as it is: RPA reads back as written (v59 had masked it to the 27-bit
    // register's form; the review of v61, finding 1). v58's bypass was right
`ifdef RPB_BREAK
    spr_rd = (m2_v && m2.spw && sq_21) ? m2_y : (wb_v && !wb_exc && wb.spw && sq_w1) ? wb_y : spr_c;
`else
    spr_rd = (m2_v && m2.spw && sq_21) ? m2_y & rpa_m(m1.sprn) : (wb_v && !wb_exc && wb.spw && sq_w1) ? wb_y & rpa_m(m1.sprn) : spr_c;
`endif
`endif
  end
  // (v53) the two SPR-number compares of the bypass (M2's and WB's writer against M1's reader) made a cycle early as
  // registers: the stages move together on the one hold, so M2 / M1 next are M1 / EX now and WB / M1 next are M2 / EX;
  // held with the hold. wb.sprn -> spr_rd -> m2_res was the worst family left in probeZ52 seed 2 (-0.26 ns) after v52.
  always_ff @(posedge clk)
    if (rst) begin sq_21 <= m2.sprn == m1.sprn; sq_w1 <= wb.sprn == m1.sprn; end
    else if (run_d) begin
`ifdef SPQ_BREAK
      sq_21 <= m1.sprn == ex.sprn; sq_w1 <= m1.sprn == ex.sprn;      // (planted: WB's compare made from the wrong pair)
`else
      sq_21 <= m1.sprn == ex.sprn; sq_w1 <= m2.sprn == ex.sprn;
`endif
    end
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && {sq_21, sq_w1} != {m2.sprn == m1.sprn, wb.sprn == m1.sprn}) $fatal(1, "the SPR bypass compares made ahead differ");
`endif
  // (v59, form C) the SPR read chosen as the reader leaves EX. The SPRs that change only by an mtspr leaving WB
  // (or with a flush, which drops the reader) are read from EX's number into m1_spc, with WB's writer leaving at that
  // edge taken over the register (the third bypass); CR, XER and DEC, which change under a reader in M1, and HASH1 /
  // HASH2 (registers of their own, made from the next values of their inputs) are read in M1 as now. Every source and
  // every select of the M1 read is a register: the class one-hot (m1_kg) and the two bypasses (byp2_q, bypw_q) are made
  // a cycle early, as sq_21 / sq_w1 are, with M2's priority over WB's and theirs over the register folded in. A writer
  // ahead that faults drops the reader, so the early selects need not see the fault (checked: equal to v58's read
  // whenever the read is taken into M2).
  logic [31:0] spx_c, m1_spc, hn1, hn2;
  logic [7:0]  m1_kg;                       // M1's read: 0 m1_spc, 1 CR, 2 XER, 3 DEC, 4 HASH1, 5 HASH2, (cpu-func) 6 TBL, 7 TBU (none while bypassed)
  logic        byp2_q, bypw_q;
  always_comb begin
    unique case (ex.sprn)
      5'd0: spx_c = srr0_q; 5'd1: spx_c = srr1_q; 5'd6: spx_c = msr_q; 6'd32: spx_c = dsisr_q; 6'd33: spx_c = dar_q;
      5'd8: spx_c = dmiss_q; 5'd9: spx_c = dcmp_q; 5'd12: spx_c = imiss_q; 5'd13: spx_c = icmp_q;
      5'd14: spx_c = rpa_w; 5'd15: spx_c = sdr1_q;
      // (cpu-func, group D) the stored rows, PVR, the segment registers (mfsr's number in sh, mfsrin's from rB), the BATs
      6'd37: spx_c = hid0_q; 6'd38: spx_c = hid1_q; 6'd39: spx_c = iabr_q; 6'd40: spx_c = ear_q;
      6'd43: spx_c = pvr_alt ? PVRB : PVRA; 6'd46: spx_c = rsr[ex.srk == 2'd2 ? op_yb[31:28] : ex.sh[3:0]];
      6'd16, 6'd17, 6'd18, 6'd19, 6'd20, 6'd21, 6'd22, 6'd23, 6'd24, 6'd25, 6'd26, 6'd27, 6'd28, 6'd29, 6'd30, 6'd31: spx_c = batm[ex.sprn[3:0]];
      default: spx_c = sprg_e[ex.sprn[1:0] ^ 2'd2];
    endcase
  end
  // WB's writer of EX's SPR leaving at this edge (the commit case's own set: no MSR, DEC, CR or XER through spw)
  wire         wb_cm = wb_v && !wb_exc && wb.spw;
  wire         wcm_x = wb_cm && wb.sprn == ex.sprn && (ex.sprn[5:4] == 2'd0 ? ex.sprn[3:0] != 4'd6 && ex.sprn[3:0] != 4'd7 && ex.sprn[3:0] != 4'd10 && ex.sprn[3:0] != 4'd11 :
                                                    ex.sprn == 6'd32 || ex.sprn == 6'd33 || (BUS && (ex.sprn[5:4] == 2'd1 || (ex.sprn >= 6'd37 && ex.sprn <= 6'd40))));
  wire [31:0]  wcm_v = wb_y;      // (v62) RPA as written
  // HASH1 / HASH2 of their inputs' next values (an mtspr leaving WB; a fault's writes are taken a cycle later, long
  // before a reader behind the flush reaches M1: checked)
  // (the inputs as the reader in M1 will see them next cycle: an older mtspr in M1 (moving) or M2 is still pending then, and
  // WB's leaves into the register or is still pending; so WB's, M2's, then M1's when the stages move, over the register)
  // (v60) the takeover on the bits the hash reads only (EA 27-12, the compare value's 25-7, SDR1's 31-16 and 8-0), after the
  // miss's kind is chosen (one EA, one compare value), and the registers the hash's parts (h_pq, h_sq), HASH1 / HASH2
  // made from them in M1's read (v59: five whole words taken over, two 26-bit hash registers; +60 ALM with the RPA fix)
  wire         hm1 = run_d && m1_v && m1.spw;
  wire  [5:0]  hk_ea = last_i_q ? 6'd12 : 6'd8, hk_cm = last_i_q ? 6'd13 : 6'd9;
  wire [15:0]  hq_ea = last_i_q ? imiss_q[27:12] : dmiss_q[27:12];
  wire [18:0]  hq_cm = last_i_q ? icmp_q[25:7] : dcmp_q[25:7];
  wire [24:0]  hq_sd = {sdr1_q[31:16], sdr1_q[8:0]};
`ifdef HIN_BREAK
  wire [15:0]  hn_e = (hm1 && m1.sprn == hk_ea) ? m1_y[27:12] : hq_ea;      // (planted: M2's and WB's writers not taken over)
  wire [18:0]  hn_c = (hm1 && m1.sprn == hk_cm) ? m1_y[25:7] : hq_cm;
  wire [24:0]  hn_s = (hm1 && m1.sprn == 6'd15) ? {m1_y[31:16], m1_y[8:0]} : hq_sd;
`else
  wire [15:0]  hn_e = (hm1 && m1.sprn == hk_ea) ? m1_y[27:12] : hm2_e ? m2_y[27:12] : hwb_e ? wb_y[27:12] : hq_ea;
  wire [18:0]  hn_c = (hm1 && m1.sprn == hk_cm) ? m1_y[25:7] : hm2_c ? m2_y[25:7] : hwb_c ? wb_y[25:7] : hq_cm;
  wire [24:0]  hn_s = (hm1 && m1.sprn == 6'd15) ? {m1_y[31:16], m1_y[8:0]} : hm2_s ? {m2_y[31:16], m2_y[8:0]} :
                      hwb_s ? {wb_y[31:16], wb_y[8:0]} : hq_sd;
`endif
  logic [18:0] h_pq;
  logic [24:0] h_sq;
  always_ff @(posedge clk) begin h_pq <= hn_c ^ {3'd0, hn_e}; h_sq <= hn_s; end
  assign hn1 = {h_sq[24:18], h_sq[17:9] | (h_pq[18:10] & h_sq[8:0]), h_pq[9:0], 6'd0};
  assign hn2 = {h_sq[24:18], h_sq[17:9] | (~h_pq[18:10] & h_sq[8:0]), ~h_pq[9:0], 6'd0};
  // the selects, made as M1 / M2 load: M2's writer next is M1's now, WB's next is M2's now
  wire         b2n = m1_v && m1.spw && m1.sprn == ex.sprn;
  wire         bwn = m2_v && m2.spw && m2.sprn == ex.sprn && !b2n;
  logic [7:0]  kx;
  always_comb begin
    kx = 8'd1;
    if (ex.sprn == 6'd41) kx = 8'd64; else if (ex.sprn == 6'd42) kx = 8'd128; else
    if (ex.sprn == 6'd35) kx = 6'd2; else if (ex.sprn == 6'd36) kx = 6'd4; else if (ex.sprn == 6'd34) kx = 6'd8;
    else if (ex.sprn == 6'd10) kx = 6'd16; else if (ex.sprn == 6'd11) kx = 6'd32;
  end
  always_ff @(posedge clk)
    if (rst) begin byp2_q <= 1'b0; bypw_q <= 1'b0; m1_kg <= '0; end
    else if (run_c) begin
`ifdef SPB_BREAK
      m1_spc <= spx_c;                                                          // (planted: WB's writer leaving not taken)
`else
      m1_spc <= wcm_x ? wcm_v : spx_c;
`endif
      byp2_q <= b2n; bypw_q <= bwn; m1_kg <= (b2n || bwn) ? 8'd0 : kx;
    end
  logic        rpk_q;                       // (v59) the reader is RPA: a bypassed value in RPA's format
`ifdef RPB_BREAK
  wire  [31:0] rpk_m = rpk_q ? 32'hFFFF_F0FB : 32'hFFFF_FFFF;      // (planted: v59's RPA mask on the bypass and the register)
  wire  [31:0] rpw_m = 32'hFFFF_F0FB;
`else
  wire  [31:0] rpk_m = 32'hFFFF_FFFF;      // (v62) no mask: RPA reads back as written
  wire  [31:0] rpw_m = 32'hFFFF_FFFF;
`endif
  always_ff @(posedge clk) if (run_c) rpk_q <= ex.sprn == 6'd14;
  wire [31:0]  spr_rx = ({32{byp2_q}} & m2_y & rpk_m) | ({32{bypw_q}} & wb_y & rpk_m) | ({32{m1_kg[0]}} & m1_spc) | ({32{m1_kg[1]}} & cr_q) |
                        ({32{m1_kg[2]}} & {so_q, ov_q, ca_q, 22'd0, cnt_q}) | ({32{m1_kg[3]}} & dec_q) | ({32{m1_kg[4]}} & hn1) | ({32{m1_kg[5]}} & hn2) |
                        ({32{m1_kg[6]}} & tb_q[31:0]) | ({32{m1_kg[7]}} & tb_q[63:32]);
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && run_d && m1_v && m1.sprd && !flush && spr_rx != spr_rd) $fatal(1, "the SPR read made in EX differs from M1's");
  // coverage: an SPR reader leaving EX as WB's writer of its SPR leaves (the bypass into m1_spc), and the two in M1
  int covsp_w, covsp_2, covsp_b;
  always_ff @(posedge clk) if (!rst) begin
    if (run_c && ex_live && ex.sprd && wcm_x) begin covsp_w <= covsp_w + 1; if (covsp_w == 0 || covsp_w == 99) $display("COV59C reader in EX as WB's writer leaves: %0d", covsp_w + 1); end
    if (run_d && m1_v && m1.sprd && !flush && byp2_q) begin covsp_2 <= covsp_2 + 1; if (covsp_2 == 0 || covsp_2 == 99) $display("COV59C M2 bypass: %0d", covsp_2 + 1); end
    if (run_d && m1_v && m1.sprd && !flush && bypw_q) begin covsp_b <= covsp_b + 1; if (covsp_b == 0 || covsp_b == 99) $display("COV59C WB bypass: %0d", covsp_b + 1); end
  end
`endif
  (* keep = 1 *) wire [31:0] m2_oth = m1.sprd ? spr_rx : m1_rv;
`ifdef VERILATOR
  // (v52) M2's register takes the product's word only on the side that is not an SPR read: no uop is both
  always_ff @(posedge clk) if (!rst && m1.sprd && m1.md[0]) $fatal(1, "a multiply that reads an SPR");
`endif
`ifdef MMU_BREAK1
  wire m2_nw    = 1'b0;
`else
  wire m2_nw    = !m2_ld && !m2_wok;                    // (v25) a store whose micro-TLB entry does not allow it: as no entry
`endif
  wire m2_miss  = hit == 4'd0 || m2_ist || m2_nw;
  wire m2_okp   = m2_pv && m2_oka && m2_okb;          // the predicted way hits (v62: halves)
  // (v62) M2's "not good" as two kept LUT groups from registers: the lookup's part (bl) and the uop's qualifiers (qu); the
  // hold copies' rn_* take m2_hb from them (m2_hw -> m2_miss -> shared LUTs -> m2_bad -> rn_e was 7 cells, -0.24, s1)
  // (v64) the lookup's part as one designed form, two levels from M2's registers (v62: m2_hw -> hit == 0 -> m2_miss ->
  // m2_bl -> m2_bad -> a shared LUT of the state's next value -> rn_* -> run_*'s D, seven cells; m2_chk -> run_ah +0.05 ns and
  // m2_pv -> run_e +0.16 at 140 in probeZ62n). hit == 0 is !pv or no way with both halves (hn01, hn23); the uop's own
  // terms (ux, lx) are one LUT each from registers beside them. M2's cycle; shared with the state's next value (sh_n),
  // which still takes m2_bad and m2_miss.
  (* keep = 1 *) wire hn01 = !((m2_hwa[0] && m2_hwb[0]) || (m2_hwa[1] && m2_hwb[1]));
  (* keep = 1 *) wire hn23 = !((m2_hwa[2] && m2_hwb[2]) || (m2_hwa[3] && m2_hwb[3]));
  (* keep = 1 *) wire m2_ux = m2_ist || m2_stl || (!m2_ldp && m2_nw);
  (* keep = 1 *) wire m2_lx = m2_ldp && !(m2_oka && m2_okb);
`ifdef HTB_BREAK
  (* keep = 1 *) wire m2_bl = m2_ux || m2_lx || (!m2_ldp && hn01 && hn23);      // (planted: the page-valid left out)
`else
  (* keep = 1 *) wire m2_bl = m2_ux || !m2_pv || m2_lx || (!m2_ldp && hn01 && hn23);
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && m2_bl != (m2_ist || m2_stl || !m2_pv || (m2_ldp ? !m2_okp : (hit == 4'd0 || m2_nw)))) $fatal(1, "M2's lookup part differs from its terms");
`endif
  (* keep = 1 *) wire m2_qu = m2_v && m2_chk && !m2_exc && !irq_take;
  wire m2_bad   = m2_qu && m2_bl;
  // (v49) a divide in M2: its quotient is there if the divider has finished (res_q) or finishes in this cycle (d_res);
  // otherwise the hold falls as for a lookup that is not good, the uop issued now is taken back, and the divide waits
  // in WB (S_DIV) until the divider's last cycle, whose quotient goes into WB's register as the hold rises. All from
  // the divider's registers. (An interrupt taken in its place leaves the divider to finish unread: the next divide
  // starts it again.)
  wire m2_dv = m2.md[1];
  wire m2_fw = FP && m2_v && m2.fp && m2.frc && !m2.ld && !m2.st && !m2.fk[5] && !m2_fault;      // (not one that faults: FP unavailable, ISI, illegal)      // (cpu-func) an Rc = 1 FP arithmetic op waits in WB for its result (S_DIV)
  wire m2_dw = (m2_v && m2_dv && !irq_take && dv_run) || m2_fw;      // (v52) dv_run is dv_busy && !dv_now, from a register
  wire m2_hb = m2_bad || m2_dw;                         // the hold falls for the next cycle
  // (cpu-func, UDM) the uop issued in the cycle the hold falls is taken back only if it reads a GPR that M2's uop writes
  // (the word it took from M2 is the one that was not good, or the quotient that is not there yet). Any other uop stays
  // in EX through the hold, as one issued beside an eviction's start always has: nothing of it depends on M2's uop, and
  // a store's data is taken late from WB as before. v89c took every one back: the put-back costs the issue and a cycle
  // for the head's selects, two cycles on every lookup that was not good.
  localparam bit UDM = BUS;
`ifdef UDM0_BREAK
  (* keep = 1 *) wire h_dm2 = 1'b0;      // (planted: never taken back)
`elsif UDM_BREAK
  (* keep = 1 *) wire h_dm2 = |((h.da | h.db) & s_m2);      // (planted: the store-data slot not looked at)
`else
  (* keep = 1 *) wire h_dm2 = !UDM || |((h.da | h.db | h.ds) & s_m2);
`endif
  wire m2_ud = m2_hb && h_dm2;
`ifdef DSP_BREAK
  wire [31:0] dv_qm = dv_rq;                            // (planted: a quotient made in M2's own cycle taken from the register)
`else
  wire [31:0] dv_qm = dv_q;
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && m2_v && m2_dv && dv_busy && u_dv.d_first) $fatal(1, "a divide in M2 with its divider in its first cycle");
  always_ff @(posedge clk) if (!rst && (h.md == 2'd3 || ex.md == 2'd3 || m1.md == 2'd3 || m2.md == 2'd3 || wb.md == 2'd3)) $fatal(1, "a uop's md is 3");
`endif
  // (v49) the late CR0 and XER of a multiply's record / OE form, made in M2 from M2's register (the product's word and,
  // for mullwo, the high word in m2_y): it serializes, so so_q is SO after every older uop and nothing younger has
  // left EX. A divide's, in WB from WB's register (the quotient) and the divider's special flag (OV), the same way.
  wire        m2_lm  = m2.md[0];
  // (v57) mullwo's OV from six group flags made in M1 beside the product (each of six groups of product bits 63..31 all
  // ones / all zeros): OV is "not all ones and not all zeros" (the high word is not the low word's sign). The flags are
  // one LUT after M1's sum; M2's 32-bit compare was four LUTs before CR0 / OV / SO (m2_y -> crl2_q / ov_q, -0.56 ns,
  // probeZ55 seed 3). Read only for a multiply with OE (asserted equal to the compare there).
  logic [5:0] m2_o1, m2_z1;
`ifdef OVG_BREAK
  wire        m2_ovm = !(&m2_o1 || &m2_z1[5:1]);      // (planted: the lowest group's all-zeros flag left out)
`else
  wire        m2_ovm = !(&m2_o1 || &m2_z1);
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && !MC3 && m2_v && m2.md[0] && m2.loe && m2_ovm != (m2_y != {32{m2_res[31]}})) $fatal(1, "mullwo's OV from the group flags differs from M2's compare");
`endif
  wire        m2_so  = so_q || (m2.loe && m2_ovm);
  wire        m2_z   = m2_res == 32'd0;
  wire [3:0]  m2_lcr = {m2_res[31], !m2_res[31] && !m2_z, m2_z, m2_so};
  // (c3) MC3: a multiply's late CR0 / OV in WB too, from its zero and OV group flags made as it moved into WB
  logic [5:0] wb_o1, wb_z1;
  logic       wb_mz;
  wire        wb_ld  = wb.md[1] || (MC3 && wb.md[0]);
  wire        wb_ov  = wb.md[1] ? dv_spec : !(&wb_o1 || &wb_z1);
  wire        wb_so  = so_q || (wb.loe && wb_ov);
  // (v53) a divide's quotient's zero from the divider's register made beside res_q (wb_res holds res_q whenever a divide's
  // late CR0 is made: asserted): wb_res's 32-bit zero into the committed CR was -0.40 / -0.16 ns (probeZ52 seeds 3, 2)
  wire        wb_z   = wb.md[1] ? dv_rz : wb_mz;
  wire [3:0]  wb_lcr = {wb_res[31], !wb_res[31] && !wb_z, wb_z, wb_so};
`ifdef LKV_BREAK
  wire        lcr_m = m2_lm && m2.lrc, lcr_w = wb_ld && wb.lrc && !wb_exc;      // (planted: a killed uop's late CR0 written)
`else
  wire        lcr_m = !MC3 && m2_v && m2_lm && m2.lrc, lcr_w = wb_v && !wb_exc && wb_ld && wb.lrc;
`endif
  wire        lcr_v = lcr_m || lcr_w;                   // a late CR0 is written as this cycle ends (with the hold up)
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && run_e && lcr_w && wb_z != (wb_res == 32'd0)) $fatal(1, "the late CR0's zero differs from WB's value as it is taken");
  always_ff @(posedge clk) if (!rst && dv_ld && !dv_st && dv_busy && u_dv.d_first) $fatal(1, "a divide's operands loaded over a run's first cycle");
`endif
  wire [3:0]  lcr   = lcr_m ? m2_lcr : wb_lcr;
  wire        lxo_m = !MC3 && m2_v && m2_lm && m2.loe, lxo_w = wb_v && !wb_exc && wb_ld && wb.loe;
  wire [1:0]  lxo   = lxo_m ? {m2_so, m2_ovm} : {wb_so, wb_ov};      // SO, OV
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && !m2_scd && m2_okp != (m2_pv && m2_hwa[m2_pw] && m2_hwb[m2_pw])) $fatal(1, "the predicted way's own compare differs");
  // (v19) no miss, wrong way or fix is ever started for a uop behind a faulting one: it would be a bus access the program never makes
  always_ff @(posedge clk) if (!rst && exc_q && m2_bad && sh_q[S_RUN]) $fatal(1, "M2's lookup acted on behind a fault");
  always_ff @(posedge clk) if (!rst && exc_q && m2_dw && sh_q[S_RUN]) $fatal(1, "a divide waited for behind a fault");
`endif

  // ------------------------------------------------------------------------------------- the hold and the replay
  // A load or store whose lookup was not good sits in WB with the hold down. A wrong way: one cycle (S_FIX). Anything
  // else: its lookup again (S_WAIT, RDA, RDB, RDC). If no way has the page it is a miss: a victim (in turn); if
  // the victim is dirty its line is copied to one of two cast-out buffers (S_CO, through the arrays' read port
  // while the hold is down), which are written back to memory when no fill is on the bus; the fill starts at the
  // missing word (S_FS), which is written to the arrays and to WB's own copy as it arrives (S_FW); the lookup of the
  // uop in M1 is read again (S_RN), the one in M2 is made to replay, and the hold rises (S_FIX) while the rest of the
  // line streams in. A lookup of a word of that line not yet written is not good and waits for it.

  // (cpu-func, group F) the misaligned split: an integer load or store not aligned to its size (a half at an odd address, a
  // word not on a word) is not good in M2 and done in WB (S_UC): its line, and the next if it reaches a second word, written
  // back and thrown out as dcbf does (phases 0 and 1: a lookup each, by the replay; phase 2 the lookup again, so M1's is
  // current), then each word read or written alone on its lanes, the value put together from them. ma_ea is the phase's
  // word; the page walk takes it (wt_ea) so that the second word is translated on its own page.
  logic        wb_ma, ma_2, uc_k;
  logic [1:0]  ma_ph;
  logic [19:0] ma_pa0, ma_pa1;
  logic [31:0] ma_w0;
  // (c11) the next word's address (wb_ea + 4) a register, loaded with wb_ea from M2's address: the walk's address wt_ea
  // and the "page has an entry already" compare (uxw) no longer sit behind an adder in the split's phase 1 (rc10: wb_ea ->
  // the add -> uxw -> du_age, -2.66)
  logic [31:2] ma4_q;
  wire  [31:0] ma_ea4 = {ma4_q, 2'b00};
  wire  [31:0] ma_ea = ma_ph == 2'd1 ? ma_ea4 : wb_ea;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && wb_v && ma4_q != wb_ea[31:2] + 30'd1) $fatal(1, "c11: the next word's address register differs from wb_ea + 4");
`endif
  // (cpu-func, UFAST) the slow lookup's address is M2's EA while WB runs, so the DTLB read and the compares are a cycle
  // ahead when M2's uop enters WB without a page: the walk starts without the replay first (section 10)
  localparam bit UFAST = BUS;
  wire  [31:0] wt_ea = (UFAST && sh_q[S_RUN]) ? m2_ea : (BUS && wb_ma) ? ma_ea : wb_ea;
  // (c12) two kept copies of wt_ea's choice for its farthest load groups (rc10_s1: wt_ea drives 71 hops of 1.2 ns or more):
  // the arrays' read address (the DTLB's M10Ks, the segment registers' MLAB) and the micro-TLB's page compare and write
  (* keep = 1 *) wire [31:0] wt_eaa = (UFAST && sh_q[S_RUN]) ? m2_ea : (BUS && wb_ma) ? ma_ea : wb_ea;
  (* keep = 1 *) wire [31:12] wt_eau = (UFAST && sh_q[S_RUN]) ? m2_ea[31:12] : (BUS && wb_ma) ? ma_ea[31:12] : wb_ea[31:12];
  // M1's exact page in the micro-TLB (the EA, not the operands' guess): none means a walk is certain
  logic        m2_nx, ta_go, du_chg;      // du_chg: a walk filled an entry since M2's uop was looked up (m2_nx is stale)
  always_comb for (int e = 0; e < 4; e++) ux1[e] = du_v[e] && du_pg[e] == m1_ea[31:12] && (!UKEEP || du_m[e] == du_cur);
  wire         ta_fast = UFAST && !TX && sh_q[S_RUN] && m2_bad && !u_ic(m2) && !m2_ist && !m2_stl && !m2_pv && m2_nx && !du_chg;
  wire         ma_on = BUS && wb_ma;

  // ------------------------------------------------------------------------- (v25) the data MMU, 603e chapter 5
  // As the manual has it (D-58, D-88): four DBATs, sixteen segment registers, a 64-entry two-way DTLB (set EA[15-19]).
  // A BAT hit takes precedence over the page (5.1.3, 5.3). The page: the segment register EA[0-3] selects; a
  // direct-store segment is a DSI; then V, the VSID and EA[4-14] against both entries of the set. Protection (PEM
  // table 7-10; supervisor only here, so the key is Ks): key 0 reads all and writes all but PP = 11, key 1 reads all
  // but PP = 00 and writes only PP = 10: a DSI. No entry: the DTLB miss on load or on store. A store to an entry
  // with C = 0: the DTLB miss on store, behind protection (table 5-7). MSR[DR] = 0: real mode.
  // TLB entry: [62] V, [61:38] VSID, [37:27] EA[4-14], [26:7] RPN, [6] C, [5:2] WIMG, [1:0] PP (today's core's).
  // The fast path is the four-entry micro-TLB above; this is the slow one, three held cycles for the uop in WB:
  // S_TA the arrays and the BAT compares into registers, S_TB the entries' compares into registers, S_TC the
  // outcome: a micro-TLB entry and the lookups again, or the exception.
  (* ramstyle = "M10K, no_rw_check" *) logic [62:0] dtlb0 [0:31];
  (* ramstyle = "M10K, no_rw_check" *) logic [62:0] dtlb1 [0:31];
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] dsr [0:15];
  // (v34) the key of the segment tlbld's operand is in; (v56) the key of the state the retry runs in, SRR1[PR] (the
  // handler runs in supervisor state; the rfi returns to SRR1's), kept with the entry and checked again at the rfi
`ifdef PRK_BREAK
  wire         pf_key = dsr[cw_y[31:28]][30];      // (planted: Ks always)
`else
  wire         pf_key = srr1_q[14] ? dsr[cw_y[31:28]][29] : dsr[cw_y[31:28]][30];
`endif
  logic [1:0]       t_biw, t_iw, t_iwq;
  logic [62:0] dt0_q, dt1_q, dt0_r, dt1_r;
  initial begin db_v = '0; db_vp = '0; end      // (the bench sets them up under reset; the core's reset will)
  always_ff @(posedge clk) begin
    if ((cw_tld && !cw_way) || cw_tie) dtlb0[cw_y[16:12]] <= cw_e;
    if ((cw_tld &&  cw_way) || cw_tie) dtlb1[cw_y[16:12]] <= cw_e;
    if (cw_sr) dsr[cw_srn] <= cw_y;
    for (int e = 0; e < 4; e++) begin      // (v62) by entry
      if (cw_gok && bw_q[8 + 2 * e]) begin db_bepi[e] <= cw_y[31:17]; db_bl[e] <= cw_y[12:2]; db_v[e] <= cw_y[1]; db_vp[e] <= cw_y[0]; end
      if (cw_gok && bw_q[9 + 2 * e]) begin db_brpn[e] <= cw_y[31:17]; db_pp[e] <= cw_y[1:0]; db_at[e] <= {cw_y[6] | cw_y[5], cw_y[6] | cw_y[5] | cw_y[3]}; db_iw[e] <= {cw_y[5], cw_y[6]}; end
    end
    if (!TX) begin
    dt0_q <= dtlb0[wt_eaa[16:12]]; dt1_q <= dtlb1[wt_eaa[16:12]]; dt0_r <= dt0_q; dt1_r <= dt1_q;      // (v35) the output registered: WB's address stands for cycles before S_TB
    end
    else if (ram_en) begin dt0_q <= dtlb0[dta]; dt1_q <= dtlb1[dta]; end      // (TLBX) read with the arrays, at the lookup's EA[15-19]
  end
  // (TLBX) the lookup's own DTLB result, made in M1 beside the tag compare and kept with M2's registers (and again from a
  // replay's lookup in S_RDB): each entry against the segment's VSID (the MLAB read at the lookup's EA) and EA[4-14] in
  // three partial compares, each entry's RPN against the four tags in halves (RAM against RAM, two levels), the
  // entries' low parts, the segment register, the DBATs that matched. x_m2: they are M2's uop's (a replay's read takes
  // them for WB's uop); x_c2: the lookup's carry of 2 (not exact: the replay's is)
  // (c9) each way's three compares ANDed into the register (was three bits and the AND behind it: rc6-rc8 x_c0 / x_c1 ->
  // u_h* -> t_hit4 -> wb_hit / sh_q, -2.8 to -3.2, 8-9 levels)
  logic        x_c0, x_c1;
  logic [26:0] x_d0, x_d1;
  logic [31:0] x_sr;
  logic [3:0]  x_bh, x_t0a, x_t0b, x_t1a, x_t1b;
  logic        x_m2, x_c2;
  wire  [31:0] sr_m1 = dsr[lk_ea[31:28]];
  always_ff @(posedge clk) if (TX && (run_d || sh_q[S_RDB])) begin
`ifdef XCV_BREAK
    x_c0 <= &{dt0_q[61:50] == sr_m1[23:12], dt0_q[49:38] == sr_m1[11:0], dt0_q[37:27] == lk_ea[27:17]};      // (planted: way 0's V not looked at)
`else
    x_c0 <= &{dt0_q[62] && dt0_q[61:50] == sr_m1[23:12], dt0_q[49:38] == sr_m1[11:0], dt0_q[37:27] == lk_ea[27:17]};
`endif
`ifdef XCA_BREAK
    x_c1 <= &{dt1_q[62] && dt1_q[61:50] == sr_m1[23:12], dt1_q[49:38] == sr_m1[11:0], 1'b1};      // (planted: way 1's EA[4-14] not compared)
`else
    x_c1 <= &{dt1_q[62] && dt1_q[61:50] == sr_m1[23:12], dt1_q[49:38] == sr_m1[11:0], dt1_q[37:27] == lk_ea[27:17]};
`endif
    x_d0 <= dt0_q[26:0]; x_d1 <= dt1_q[26:0]; x_sr <= sr_m1; x_bh <= lk_bm; x_m2 <= run_d; x_c2 <= lk_c2;
    for (int k = 0; k < 4; k++) begin
      x_t0a[k] <= tq_w[k][9:0] == dt0_q[16:7]; x_t0b[k] <= tq_w[k][19:10] == dt0_q[26:17];
`ifdef XTB_BREAK
      x_t1a[k] <= tq_w[k][9:0] == dt1_q[16:7]; x_t1b[k] <= 1'b1;      // (planted: way 1's RPN compared on its low half only)
`else
      x_t1a[k] <= tq_w[k][9:0] == dt1_q[16:7]; x_t1b[k] <= tq_w[k][19:10] == dt1_q[26:17];
`endif
    end
  end
  wire         u_h0 = x_c0, u_h1 = x_c1;
  logic [31:0] t_srq, t_srq_m;
  logic [3:0]  t_bh;
  logic        t_bany, t_hit, t_hw;
  logic [1:0]  t_bpp, t_bat;
  logic [19:0] t_bpa;
  logic [26:0] t_e, t_d0, t_d1;
  logic [1:0]  t_c0, t_c1;
  always_ff @(posedge clk) begin
    // S_TA's edge: the segment register and the BATs' compares
    t_srq_m <= dsr[wt_eaa[31:28]]; t_srq <= t_srq_m;      // (v37) as the fetch side's: probeZ35 seed 3 had this memory as a block RAM and its output register in front of the fault's logic
    for (int b = 0; b < 4; b++) t_bh[b] <= bat_match(wt_ea[31:17], db_bepi[b], db_bl[b], bvld(db_v[b], db_vp[b]));
    // S_TB's edge: the entries against the VSID and EA[4-14]; the BAT that hit (the lowest, if the program set up two)
    // (v57) in two registers: the compares first (t_c0 / t_c1, with the entries' low parts beside them), the hit and the
    // entry a cycle later. Every input is held from WB's first cycle (S_WAIT) on, and S_TA comes at least four cycles
    // after it, so t_hit / t_e are final in S_TB's cycle as before (asserted in S_TC). t_srq (the MLAB's output
    // register) -> the 24-bit compare -> the entry's choice was -0.34 ns over 25 endpoints (probeZ55 seed 2).
`ifdef TEP_BREAK
    if (sh_q[S_TB]) begin      // (planted: the compares made only in S_TB, so the hit is a cycle late)
`else
    begin
`endif
    t_c0 <= {dt0_r[62] && dt0_r[61:38] == t_srq[23:0], dt0_r[37:27] == wt_ea[27:17]}; t_d0 <= dt0_r[26:0];
    t_c1 <= {dt1_r[62] && dt1_r[61:38] == t_srq[23:0], dt1_r[37:27] == wt_ea[27:17]}; t_d1 <= dt1_r[26:0];
    end
    begin
      logic h0, h1;
      h0 = &t_c0; h1 = &t_c1;
      t_hit <= h0 || h1; t_e <= h0 ? t_d0 : t_d1; t_hw <= !h0;
    end
    t_bany <= |t_bh; t_bpp <= '0; t_bpa <= '0; t_bat <= '0; t_biw <= '0;
    for (int b = 3; b >= 0; b--) if (t_bh[b]) begin
      t_bpp <= db_pp[b]; t_bat <= db_at[b]; t_biw <= db_iw[b];
      t_bpa <= {(db_brpn[b] & ~{4'd0, db_bl[b]}) | (wt_ea[31:17] & {4'd0, db_bl[b]}), wt_ea[16:12]};
    end
  end
  // (TLBX) the walk's inputs: the lookup's registers (x_*), or the old form's walk registers
  logic        xb_any;
  logic [1:0]  xb_pp, xb_at, xb_iw;
  logic [19:0] xb_pa;
  always_comb begin
    xb_any = |x_bh; xb_pp = '0; xb_pa = '0; xb_at = '0; xb_iw = '0;
    for (int b = 3; b >= 0; b--) if (x_bh[b]) begin
      xb_pp = db_pp[b]; xb_at = db_at[b]; xb_iw = db_iw[b];
      xb_pa = {(db_brpn[b] & ~{4'd0, db_bl[b]}) | (wt_ea[31:17] & {4'd0, db_bl[b]}), wt_ea[16:12]};
    end
  end
  wire         u_hit  = TX ? u_h0 || u_h1 : t_hit;
`ifdef XHW_BREAK
  wire         u_hw   = TX ? 1'b0 : t_hw;      // (planted: the way that hit always way 0)
`else
  wire         u_hw   = TX ? !u_h0 : t_hw;
`endif
  wire  [26:0] u_e    = TX ? (u_h0 ? x_d0 : x_d1) : t_e;
  wire  [31:0] u_srq  = TX ? x_sr : t_srq;
  wire         u_bany = TX ? xb_any : t_bany;
  wire  [1:0]  u_bpp  = TX ? xb_pp : t_bpp, u_bat = TX ? xb_at : t_bat, u_biw = TX ? xb_iw : t_biw;
  wire  [19:0] u_bpa  = TX ? xb_pa : t_bpa;
  // the access the walk is for: M2's uop as it leaves M2 (S_RUN), else WB's
  wire         t_st   = (TX && sh_q[S_RUN]) ? m2.st || m2_scd : wb.st || wb_scd;
  // S_TC: the outcome, from registers
  logic        t_fault_c, t_wok;
  wire         t_dkey = msr_pr ? u_srq[29] : u_srq[30];      // (v56) the data access's key (PEM 7.5.4)
  logic [2:0]  t_cause;
  logic [19:0] t_pa;
  logic [1:0]  t_at;                        // (v50) {W | I, W | I | G}; real mode's WIMG is 0011, as today's (a touch there is nothing)
  always_comb begin
    logic key, rd_ok, wr_ok;
`ifdef MMU_BREAK3
    key = 1'b0; rd_ok = 1'b1; wr_ok = 1'b1;
`elsif PRK_BREAK
    key = u_srq[30]; rd_ok = 1'b1; wr_ok = 1'b1;      // (planted: the key without MSR[PR], Ks always)
`else
    key = t_dkey; rd_ok = 1'b1; wr_ok = 1'b1;      // (v56) Kp : Ks by MSR[PR]
`endif
    t_fault_c = 1'b0; t_cause = 3'd0; t_wok = 1'b1; t_pa = wt_ea[31:12]; t_at = 2'b01; t_iw = 2'b00;
    if (!msr_dr) ;
    else if (u_bany) begin
      rd_ok = u_bpp != 2'b00; wr_ok = u_bpp == 2'b10; t_pa = u_bpa; t_wok = wr_ok; t_at = u_bat; t_iw = u_biw;
      if (t_st ? !wr_ok : !rd_ok) begin t_fault_c = 1'b1; t_cause = 3'd1; end
    end else if (u_srq[31]) begin t_fault_c = 1'b1; t_cause = 3'd1; end
    else if (!u_hit) begin t_fault_c = 1'b1; t_cause = t_st ? 3'd3 : 3'd2; end
    else begin
      rd_ok = !(key && u_e[1:0] == 2'b00); wr_ok = key ? u_e[1:0] == 2'b10 : u_e[1:0] != 2'b11;
      t_pa = u_e[26:7]; t_wok = wr_ok && u_e[6]; t_at = {u_e[5] | u_e[4], u_e[5] | u_e[4] | u_e[2]}; t_iw = {u_e[4], u_e[5]};
      if (t_st ? !wr_ok : !rd_ok) begin t_fault_c = 1'b1; t_cause = 3'd1; end
`ifdef C0_MMU_BREAK
      else if (1'b0) begin t_fault_c = 1'b1; t_cause = 3'd4; end
`else
      else if (t_st && !u_e[6]) begin t_fault_c = 1'b1; t_cause = 3'd4; end
`endif
    end
  end
  typedef enum logic [4:0] { S_RUN, S_FIX, S_WAIT, S_RDA, S_RDB, S_RDC, S_FB, S_CO, S_FS, S_FW, S_RN, S_EA, S_EB, S_EC, S_EI, S_EW, S_FM1, S_FM2, S_TA, S_TB, S_TC, S_DIV, S_IC, S_BRV, S_ICX,
                             S_UC, S_SN, S_SW } st_t;      // ... S_SW the snoop's push going out (the hold down)      // (cpu-func, group F) S_UC a single access, S_SN the snoop's way found
  st_t        st_q;
  // (v59) the state as one-hot registers of its own, each with only its own entries (sh_n below): with the state machine
  // extracted, S_EI's register had the whole machine's inputs in its fan-in (m2_h4, int_q, msr_q, m2_*: probeZ56 s1,
  // m2_v -> st_q.S_EI -0.35 ns) though it is entered only from S_EC and S_CO. st_q is kept for the check (unread in
  // synthesis); every read of the state is sh_q.
  localparam int NST = 28;
  logic [NST-1:0] sh_q, sh_n;
  // (v50) WB's uop's group C kind
  wire  [1:0] wb_cbk = u_cb(wb);
  wire        wb_tch = wb.ld && wb_cbk == 2'd1;        // dcbt / dcbtst
  wire        wb_dz  = wb.st && wb_cbk == 2'd1;        // dcbz
  wire        wb_ev  = (wb.ld && wb_cbk[1]) || (wb.st && wb_cbk == 2'd2);      // dcbst, dcbf, dcbi: the line thrown out (or kept: dcbst)
  wire  [1:0] wb_evk = wb.st ? 2'd2 : wb_cbk == 2'd2 ? 2'd1 : 2'd0;            // 0 copied if dirty and invalidated, 1 copied, kept, 2 invalidated
  // (v50) a touch whose translation would fault is a no-op (603e 3.7.2, today's tnop)
  // (v55) S_TC's outcome from registers made in S_TB's cycle: every input of t_fault_c is a register loaded each cycle
  // from WB's address (held since WB took the uop, at least six cycles before S_TB), the arrays and the BATs (written by
  // older uops only), so the outcome in S_TB's cycle is S_TC's (asserted). t_srq (an MLAB's output register) ->
  // t_fault_c -> the fault's enable -> exc_tgt_q's 30 bits was -0.11 / -0.40 ns (probeZ54 seeds 1, 3).
  logic        t_fq, t_wokq;
  logic        tq_bany, tq_hit, tq_hw, tq_key, tq_sr31;
  logic [23:0] tq_vsid;
  logic [2:0]  t_cq;
  logic [19:0] t_paq;
  logic [1:0]  t_atq;
  always_ff @(posedge clk) begin
`ifdef TFQ_BREAK
    t_fq <= t_fault_c; t_cq <= {t_cause[2:1], 1'b0}; t_paq <= t_pa; t_wokq <= t_wok; t_atq <= t_at;      // (planted: the cause's low bit lost)
`else
    t_fq <= t_fault_c; t_cq <= t_cause; t_paq <= t_pa; t_wokq <= t_wok; t_atq <= t_at;
`endif
    t_iwq <= t_iw;
    tq_bany <= u_bany; tq_hit <= u_hit; tq_hw <= u_hw; tq_key <= t_dkey; tq_sr31 <= u_srq[31]; tq_vsid <= u_srq[23:0];
  end
  // (TLBX) S_TC's cycle reads the walk's inputs from these (the lookup's own registers have moved on to the next uop's)
  wire         v_bany = TX ? tq_bany : t_bany, v_hit = TX ? tq_hit : t_hit, v_hw = TX ? tq_hw : t_hw, v_key = TX ? tq_key : t_dkey, v_sr31 = TX ? tq_sr31 : t_srq[31];
  wire  [23:0] v_vsid = TX ? tq_vsid : t_srq[23:0];
  // (TLBX) the decision. A uop leaving M2 with no page (no entry and no BAT that lets it through, or a store its entry
  // does not allow), its lookup otherwise good and the DTLB's read its own (x_m2, not the carry of 2): the outcome is
  // made in M2's cycle from the lookup's registers. tx_f: the page is there, cacheable, its line is in the cache
  // (t_hit4: the DTLB entry's RPN against the four tags) and the uop is a plain load or store: S_FIX, WB's hit from
  // t_hit4, the entry written. tx_c: anything else, S_TC (the exception; or the entry written and the lookup again).
  // tb_f: the same for a replay that found no page (S_RDC -> S_TB), from the replay's own read.
  wire         m2_np  = !m2_pv || (!m2_ld && !m2_wok);
  wire         tx_t   = TX && sh_q[S_RUN] && m2_bad && !u_ic(m2) && m2_np && !m2_ist && x_m2 && !x_c2;
  logic [3:0]  t_hit4, uxw;
  always_comb for (int k = 0; k < 4; k++) begin
`ifdef TH4_BREAK
    t_hit4[k] = x_t0a[k] && x_t0b[k];      // (planted: way 0's compare whichever entry hit)
`else
    t_hit4[k] = u_h0 ? x_t0a[k] && x_t0b[k] : u_h1 && x_t1a[k] && x_t1b[k];
`endif
    uxw[k] = du_v[k] && du_pg[k] == wt_eau && du_m[k] == du_cur;      // the page has an entry already (made since the lookup)
  end
`ifdef TCI_BREAK
  wire         t_cok  = !t_fault_c && msr_dr && !u_bany && h_dce && t_hit4 != 4'd0;      // (planted: an inhibited or write-through page answered from the cache)
`else
  wire         t_cok  = !t_fault_c && msr_dr && !u_bany && h_dce && !t_iw[1] && !(t_st && t_iw[0]) && t_hit4 != 4'd0;
`endif
`ifdef TXS_BREAK
  wire         tx_f   = tx_t && t_cok && u_cb(m2) == 2'd0 && !u_lr(m2) && !u_sc(m2);      // (planted: a load behind a store to its word answered from the arrays)
`else
  wire         tx_f   = tx_t && t_cok && !m2_stl && u_cb(m2) == 2'd0 && !u_lr(m2) && !u_sc(m2);
`endif
  wire         tx_fs  = tx_t && !t_fault_c && m2_scd;                      // a stwcx. without the reservation, translated: nothing more
  wire         tx_c   = tx_t && !tx_f && !tx_fs;
  wire         tb_f   = TX && sh_q[S_TB] && t_cok && !ma_on && u_cb(wb) == 2'd0 && !u_lr(wb) && !u_sc(wb);
  wire         tb_fs  = TX && sh_q[S_TB] && !t_fault_c && wb_scd;
  // the entry is written in S_FIX's cycle, from the outcome's registers and WB's address (written as the hold fell it
  // put WB's / M2's address and MSR through the page compare into every field of the entry: 6-8 levels, -2.75 ns)
  logic        tx_wq;
  always_ff @(posedge clk) tx_wq <= !rst && (tx_f || tb_f);
`ifdef UXW_BREAK
  wire         tx_wr  = tx_wq;      // (planted: a second entry for a page that has one)
`else
  wire         tx_wr  = tx_wq && uxw == 4'd0;
`endif
  wire         tc_wr  = !TX || (!tq_bany && uxw == 4'd0);      // S_TC's entry
`ifdef MFI_BREAK
  wire         mf_go  = MFA && sh_q[S_RUN] && m2_bad && !u_ic(m2) && m2_miss && !m2_np && !tx_t;      // (planted: a stale lookup's miss taken as it stands)
`else
  wire         mf_go  = MFA && sh_q[S_RUN] && m2_bad && !u_ic(m2) && m2_miss && !m2_ist && !m2_np && !tx_t && (!SSM || m2_vok);
`endif
  wire         tch_n  = (TX && sh_q[S_RUN]) ? m2.ld && u_cb(m2) == 2'd1 : wb_tch;
`ifdef VERILATOR
  // (v56) a micro-TLB entry is used only in the state it was made in: MSR[PR] changes only at a context sync, which
  // empties both micro-TLBs or puts back an entry made for the state returned to
  always_ff @(posedge clk) if (!rst && ((iu_v && iu_t != msr_pr) || (!UKEEP && |(du_v & (du_t ^ {4{msr_pr}})))))
    $fatal(1, "a micro-TLB entry made in the other state (MSR[PR])");
  always_ff @(posedge clk) begin logic h0, h1;
    h0 = dt0_r[62] && dt0_r[61:38] == t_srq[23:0] && dt0_r[37:27] == wb_ea[27:17]; h1 = dt1_r[62] && dt1_r[61:38] == t_srq[23:0] && dt1_r[37:27] == wb_ea[27:17];
    if (!rst && !TX && (sh_q[S_TB] || sh_q[S_TC]) && {t_hit, t_hw, (h0 || h1) ? t_e : 27'd0} != {h0 || h1, !h0, h0 ? dt0_r[26:0] : h1 ? dt1_r[26:0] : 27'd0})
      $fatal(1, "the walk's entry compare made two registers ahead differs from its inputs'"); end
  always_ff @(posedge clk) if (!rst && !TX && sh_q[S_TC] && {t_fq, t_cq, t_paq, t_wokq, t_atq} != {t_fault_c, t_cause, t_pa, t_wok, t_at})
    $fatal(1, "the walk's outcome made in S_TB differs from S_TC's");
`endif
`ifdef TCH_BREAK
  wire        t_fault = sh_q[S_TC] && t_fq;      // (planted: a touch's translation fault taken)
`else
  wire        t_fault = sh_q[S_TC] && t_fq && !wb_tch;
`endif
  // (v53) icbi leaves S_IC without looking at the fill: S_IC is always followed by S_ICX, which is S_IC again if the
  // fill took the tag port in S_IC's cycle (ic_blk, a register: a fill cannot start two cycles running, fl_act) and S_FIX
  // otherwise, so the states and the tag write are v52's cycle for cycle. f2_fill into WB's state register was 6-7
  // levels (f2_h7 -> st_q, probeZ51 -0.29, probeZ52 seed 2 -0.17).
  logic       ic_blk;
  wire        ic_fx = sh_q[S_ICX] && !ic_blk;      // S_ICX standing for S_FIX
`ifdef ICX_BREAK
  assign      ic_go = sh_q[S_IC];      // (planted: the second icbi cycle writes nothing)
`else
  assign      ic_go = sh_q[S_IC] || (sh_q[S_ICX] && ic_blk);
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && sh_q[S_ICX] && ic_blk && f2_fill) $fatal(1, "a fill in icbi's second cycle");
  always_ff @(posedge clk) if (!rst && sh_q[S_ICX] && !u_ic(wb)) $fatal(1, "S_ICX with no icbi in WB");
`endif
  assign      ic_set = wb_ea[11:5];
  logic [3:0] wcnt_q;
  logic [3:0][6:0] rl_h4;
  logic [3:0]      rl_ha, rl_hb;
  logic       rl_pv, rl_ist, rl_wok, ralg_q;      // (v55) ralg_q: dcbz's alignment, made with them
  logic       rl_wi, rl_wg;                // (v50) the page's W | I, W | I | G
  logic [1:0] ev_k;                        // (v50) the line thrown out: as wb_evk (the bench's request: 0, as dcbf)
  logic       zh_q;                        // (v50) dcbz of a line that is there: zeroed in its own way, nothing cast out
  // (v50) dcbz to a W or I page with MSR[DR] (603e 3.7.4, table 3-8; today's m_algc): the alignment exception, found once its
  // lookup is good and its page translated, as a translation's fault is (DSI and the TLB misses come first, as in today's)
`ifdef DZW_BREAK
  wire        r_alg = 1'b0;                              // (planted: dcbz to W / I zeroes the line)
`else
  // (v55) the same conditions registered with rl_* in S_RDB (ralg_q): msr_q -> r_alg -> the fault's enable -> xv
  // was -0.24 ns (probeZ54 seed 3)
  wire        r_alg = sh_q[S_RDC] && ralg_q;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && sh_q[S_RDC] && ralg_q != (!rl_ist && rl_pv && rl_wok && wb_dz && rl_wi && msr_dr))
    $fatal(1, "dcbz's alignment made in S_RDB differs from S_RDC's");
`endif
`endif
  // (v58) the fault into WB's registers from two registers made the cycle before: S_TC always follows S_TB, and r_alg is
  // taken in S_RDC's first cycle, which always follows S_RDB (a stay in S_RDC only happens without it). t_fq / t_srq ->
  // the enable -> exc_tgt_q's 30 bits was in two of the twelve fits and -0.38 in probeZ56 seed 1 (46 endpoints).
  logic ft_q, fa_q;
  always_ff @(posedge clk) begin
`ifdef TCH_BREAK
    ft_q <= !rst && sh_q[S_TB] && t_fault_c;
`elsif FTQ_BREAK
    ft_q <= !rst && sh_q[S_TA] && t_fault_c && !wb_tch;      // (planted: made a cycle too early)
`else
    ft_q <= !rst && (sh_q[S_TB] || tx_c) && t_fault_c && !tch_n;
`endif
`ifdef DZW_BREAK
    fa_q <= 1'b0;
`elsif RAQ_BREAK
    fa_q <= !rst && sh_q[S_RDB] && lk_pvm && lk_wok && wb_dz && lk_wi && msr_dr;
`else
    fa_q <= !rst && sh_q[S_RDB] && !(inj_m || lk_nf) && lk_pvm && lk_wok && wb_dz && lk_wi && msr_dr;
`endif
  end
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && {ft_q, fa_q} != {t_fault, r_alg}) $fatal(1, "the fault's enables made a cycle ahead differ");
`endif
  logic [3:0][31:0] wb_dq4;
  logic [3:0] rl_hit;
  always_comb for (int k = 0; k < 4; k++) rl_hit[k] = rl_pv && rl_ha[k] && rl_hb[k];      // (v62) halves
`ifdef VERILATOR
  // (v59) against v58's group compares, kept for the check (unread in synthesis)
  always_ff @(posedge clk) if (!rst) begin
    if (!$onehot0(lk_uh)) $fatal(1, "a page in two micro-TLB entries");
    if (lk_pvm && !(TX && (lk_real || lk_bat)) && (lk_pau != lk_pa || lk_wok != lk_wokr) && ((run_d && m1_v) || sh_q[S_RDB])) $fatal(1, "the entry chosen in M1 differs from the micro-TLB's");
    if (!(TX && (lk_real || lk_bat)) && {lk_wi, lk_wg} != {|(lk_uh & du_wi), |(lk_uh & du_wg)}) $fatal(1, "the entry's W / I / G by number differ");
    if (!m2_scd && ((m2_gfx ? 4'd0 : hit) != ({4{m2_pv}} & {&m2_h4[3], &m2_h4[2], &m2_h4[1], &m2_h4[0]}) || m2_okp != (m2_pv && &m2_ph))) $fatal(1, "M2's compares in halves differ from the groups");      // (UGX: the guess fix's hit is its own)
    if (sh_q[S_RDC] && rl_hit != ({4{rl_pv}} & {&rl_h4[3], &rl_h4[2], &rl_h4[1], &rl_h4[0]})) $fatal(1, "the replay's compares in halves differ from the groups");
  end
`endif
  wire        rl_bad = rl_hit == 4'd0 || rl_ist;
  // a line thrown out on request: when no fill runs and the uop about to stand in WB is not a store (its write would
  // come after the copy); the hold falls as for a miss, the line is copied out if dirty, its tag cleared, the lookups
  // behind made again
  logic        evp_q, ev_m;
  logic [6:0]  evp_set;
  logic [1:0]  evp_way;
  // (cpu-func) the snoop: 0 none, 1 asked for (evp_q), 2 its line being thrown out (S_EA ...), 3 waiting for its push to go
  // out, 4 acknowledged (until sn_req falls). Another line thrown out (dcbst, dcbf, dcbi) may run while 1 waits.
  logic [2:0]  sn_st;
  wire         sn_ev = BUS && sn_st == 3'd2;      // the line thrown out is the snoop's
  wire         ev_go = evp_q && !dfl_act && !(m2_v && m2.st) && !(BUS && (cb_v != 2'b00 || wbk_act));
  logic       fpw_rdy;
  logic [3:0] fpw_cr1;
  wire        wb_fw  = FP && wb.fp && wb.frc && !wb.ld && !wb.st && !wb.fk[5];
  wire        dv_end = sh_q[S_DIV] && (wb_fw ? fpw_rdy : !dv_run);
  // (cpu-func, group F) the single access's end: its word in (a load) or its write taken (a store)
  // (cpu-func) a word of S_UC done; the access done (the split's last word)
  wire        uc_wd_done = sh_q[S_UC] && uc_rq && (wb.ld ? dm_rvalid : dm_ack);
  wire        uc_end = uc_wd_done && !(ma_on && ma_2 && !uc_k);
  // the split's lanes and words: the access's bytes o .. o + s - 1 across the two words {w0, w1}
  wire [7:0]  ma_lm  = (wb.sz == 2'd2 ? 8'hF0 : 8'hC0) >> wb_ea[1:0];      // the access's lanes over the two words
  wire [3:0]  ma_l0  = ma_lm[7:4], ma_l1 = ma_lm[3:0];
  wire [31:0] ma_sv  = wb.sz == 2'd2 ? wb_sd : {16'd0, wb_sd[15:0]};      // the store's value (wb_sd as sdal made it)
  wire [63:0] ma_sd  = (wb.sz == 2'd2 ? {ma_sv, 32'd0} : {ma_sv[15:0], 48'd0}) >> (8 * wb_ea[1:0]);
  wire [63:0] ma_ld  = {uc_k ? ma_w0 : m_rdata, uc_k ? m_rdata : 32'd0} << (8 * wb_ea[1:0]);
  wire [31:0] ma_lv  = wb.sz == 2'd2 ? ma_ld[63:32] : {{16{wb.sx && ma_ld[63]}}, ma_ld[63:48]};
  wire        uc_go  = BUS && !ma_on && sh_q[S_RDC] && !rl_ist && rl_pv && (!wb.st || rl_wok) && !r_alg && !wb_ev && !wb_tch && !wb_dz && !wb_scd && (rl_unc || (h_dlock && rl_hit == 4'd0));      // (v49) the divider's last cycle (or done): the hold rises (v52: from a register)
  // (v50) a byte-reversed load leaving WB's paths takes one more cycle there, S_BRV (the hold rises with it)
`ifdef BRX_BREAK
  wire        wb_brv = 1'b0;                              // (planted: WB's paths without the reverse)
`elsif BRV_WB10
  wire        wb_brv = 1'b0;
`else
  wire        wb_brv = wb.ld && u_rv(wb);
`endif
`ifdef WBP_BREAK
  wire        run_n = sh_q[S_RUN] ? !(m2_hb || ev_go) : (((sh_q[S_FIX] || sh_q[S_FM2] || ic_fx) && !wb_brv) || sh_q[S_BRV] || dv_end || sh_q[S_DIV]);      // (planted: the hold up through S_DIV)
`else
  wire        run_n = sh_q[S_RUN] ? !(m2_hb || ev_go) : (((sh_q[S_FIX] || sh_q[S_FM2] || ic_fx || (sh_q[S_UC] && uc_end)) && !wb_brv) || sh_q[S_BRV] || dv_end);
`endif
  // (v60) the hold's next value made again in each copy's own LUT from the shared slow part (rn_s) and M2's term, so no
  // copy's D is a long hop from one shared LUT (m2_hw -> run_e's D was 1.8 ns of routing, m2_pv -> run_ah -0.53 ns)
  wire        rn_s = ((sh_q[S_FIX] || sh_q[S_FM2] || ic_fx || (sh_q[S_UC] && uc_end)) && !wb_brv) || sh_q[S_BRV] || dv_end;
  // (v64) each copy's D as one kept LUT with the reset: rst, the stage's own may-run term (rn_p: S_RUN, no eviction, no
  // divide wait; registers, off the lookup's path), M2's qualifiers (m2_qu), the lookup's part (m2_bl) and the slow part
  // (rn_q). m2_hw -> hn01 -> m2_bl -> the copy's D: three levels (v62: seven cells).
  (* keep = 1 *) wire rn_p  = sh_q[S_RUN] && !ev_go && !m2_dw;
  (* keep = 1 *) wire rn_p0 = sh_q[S_RUN] && !m2_dw;      // (the planted copies' term without the eviction)
  // (v85) the replay's start from S_RUN (an eviction going ahead: rp_q to WB's address, rp_on_q up) as kept terms, as the
  // hold's copies: the stage's own term from registers (rp_p, as rn_p with the eviction taken, not refused), then M2's
  // qualifiers and the lookup's part in one LUT. m2_v / m2_oka / m2_exc -> m2_bad -> the case's priority -> rp_on_q /
  // rp_q was five to seven levels and fails in three island and plain fits of v84 (-0.12 to -0.21); now three.
  (* keep = 1 *) wire rp_p  = sh_q[S_RUN] && ev_go && !m2_dw;
`ifdef RPG_BREAK
  (* keep = 1 *) wire rp_go = rp_p && !m2_bl;      // (planted: M2's qualifiers left out)
`else
  (* keep = 1 *) wire rp_go = rp_p && !(m2_qu && m2_bl);
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && rp_go != (sh_q[S_RUN] && !m2_bad && !m2_dw && ev_go)) $fatal(1, "the replay's start by its kept form differs");
  always_ff @(posedge clk) if (!rst && sh_q[S_RUN] && (rp_on_q || rp_q != 2'd0)) $fatal(1, "the replay is on in S_RUN");
`endif
  (* keep = 1 *) wire rn_q  = !sh_q[S_RUN] && rn_s;
`ifdef RNC_BREAK
  (* keep = 1 *) wire rn_a = rst || (rn_p0 && !(m2_qu && m2_bl)) || rn_q;      // (planted: one copy without the eviction)
`else
  (* keep = 1 *) wire rn_a = rst || (rn_p && !(m2_qu && m2_bl)) || rn_q;
`endif
  (* keep = 1 *) wire rn_b = rst || (rn_p && !(m2_qu && m2_bl)) || rn_q;
  (* keep = 1 *) wire rn_c = rst || (rn_p && !(m2_qu && m2_bl)) || rn_q;
  (* keep = 1 *) wire rn_d = rst || (rn_p && !(m2_qu && m2_bl)) || rn_q;
  (* keep = 1 *) wire rn_e = rst || (rn_p && !(m2_qu && m2_bl)) || rn_q;
  (* keep = 1 *) wire rn_h = rst || (rn_p && !(m2_qu && m2_bl)) || rn_q;
  (* keep = 1 *) wire rn_i = rst || (rn_p && !(m2_qu && m2_bl)) || rn_q;      // (v82) run_ai's own LUT
  // (v62) a hold copy for each large bank: WB's four words (128 bits), M2's four words (128), WB's result (run_e ->
  // wb_dq4 and run_d -> m2_dq4 were 132 / 105 endpoints at 157 in probeZ61r, 5.4-5.8 ns of routing)
  (* keep = 1 *) wire rn_q4 = rst || (rn_p && !(m2_qu && m2_bl)) || rn_q;
  (* keep = 1 *) wire rn_m4 = rst || (rn_p && !(m2_qu && m2_bl)) || rn_q;
`ifdef HBK_BREAK
  (* keep = 1 *) wire rn_wr = rst || (rn_p0 && !(m2_qu && m2_bl)) || rn_q;      // (planted: WB's result copy without the eviction)
`else
  (* keep = 1 *) wire rn_wr = rst || (rn_p && !(m2_qu && m2_bl)) || rn_q;
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (rn_e != (rst || run_n)) $fatal(1, "the hold copies' D differs from the hold's next value");
`endif
  logic [19:0] vt_q, lpa_q;                 // the victim's tag; the missing line's page
  logic [3:0]  ck_q;
  logic        cob_q;
  // two cast-out buffers (eight words each, MLAB) and their write-back
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] cbm [0:15];
  logic [1:0]  cb_v;
  logic [1:0][19:0] cb_pa;
  logic [1:0][6:0]  cb_set;
  logic        wbk_act, wbk_b, wbk_we;
  logic [3:0]  wbk_k;
  logic [11:0] wbk_a;
  logic [31:0] wbk_d;
  (* ramstyle = "M10K, no_rw_check" *) logic [31:0] dbm [0:4095];   // the backing memory: four pages
  logic [31:0] dbm_q;
  // (cpu-func) BUS: the fill's words as the port gives them (dm_rvalid), kept until the arrays' write register takes each
  // (a store leaving WB has the write port first, so a word may wait); dfa_n counts the words in
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] dfb [0:7];
  logic [3:0]  dfa_n;
  always_ff @(posedge clk) if (BUS && dfl_act && dm_rvalid && !dfa_n[3]) dfb[dfa_n[2:0]] <= m_rdata;
  always_ff @(posedge clk) begin
    dbm_q <= dbm[{dfl_pa[1:0], dfl_set, dfl_ptr}];
    if (wbk_we) dbm[wbk_a] <= wbk_d;
    if (sh_q[S_CO] && ck_q != 4'd0) cbm[{cob_q, ck_q[2:0] - 3'd1}] <= dq_w[co_way];
  end
  wire        wb_wait = dfl_act && wb_ea[11:5] == dfl_set && !dfl_v[wb_ea[4:2]];
  wire        cb_pend = (cb_v[0] && cb_pa[0] == lpa_q && cb_set[0] == wb_ea[11:5]) || (cb_v[1] && cb_pa[1] == lpa_q && cb_set[1] == wb_ea[11:5]);
`ifdef BRV_WB10
  wire [6:0]  wb_al = alsel(wb.sz, wb_ea[1:0], wb.sx, u_rv(wb));
`else
  wire [5:0]  wb_al = alsel6(wb.sz, wb_ea[1:0], wb.sx);
`endif
  // (v58) wb_dq4's next value: WB's own writers (the replay's four ways in S_RDB, a fill's word in S_FW) chosen first and
  // kept, M2's four ways (dq4_mn) last on the hold, as v52 did for wb_res (run_e -> wb_dq4 failed in four fits of twelve)
  (* keep = 1 *) logic [3:0][31:0] dq4_sl;
  logic [3:0][31:0] dq4_mn;
  logic             dq4_slw;
  always_comb begin
    dq4_sl = wb_dq4; dq4_slw = 1'b0;
    if (sh_q[S_RDB]) begin dq4_slw = 1'b1; for (int k = 0; k < 4; k++) dq4_sl[k] = alignx(dq_w[k],
`ifdef BRV_WB10
                                                                     {lk_b0, lk_b1, lk_hu, lk_hs});
`elsif RAL_BREAK
                                                                     alsel6(2'd2, wb_ea[1:0], wb.sx));      // (planted: the replay's words aligned as a word)
`else
                                                                     wb_al);      // (v57) WB's own select: the replay is WB's uop's lookup (asserted equal)
`endif
    end
    if (sh_q[S_FW] && dfw_we && dfw_wb) begin dq4_slw = 1'b1; dq4_sl[dfl_way] = alignx(dfw_d, wb_al); end
    for (int k = 0; k < 4; k++) dq4_mn[k] = alignx(m2_dq4[k], m2_al);
  end
  // (v61) the same writers with the state's choice joined last, as wb_res's: the values aligned from registers (or the
  // RAM's read in S_RDB) as keep wires, the per-way select from registers (sh_q, dfw_we, dfw_wb, dfl_way: one LUT), and
  // the choice {M2's words on the hold, the replay's read, the fill's word, the old value} at the register (sh_q[S_FW] ->
  // the select -> the fill word's decode -> dq4_sl -> wb_dq4 was 6 levels, -0.80 ns, probeZ60 s2). WB's slow-path cycle:
  // S_RDB has the D RAM's read (dq_w) through the aligner; S_FW the fill word's register through the aligner; the hold
  // (run_e) is a register; M2's four words are aligned from M2's registers in the same cycle.
  (* keep = 1 *) logic [3:0][31:0] dq4_rd;
  (* keep = 1 *) logic [31:0]      dq4_fw;
  (* keep = 1 *) logic [3:0]       dq4_sf;
  always_comb begin
    for (int k = 0; k < 4; k++) dq4_rd[k] = alignx(dq_w[k],
`ifdef BRV_WB10
                                                   {lk_b0, lk_b1, lk_hu, lk_hs});
`elsif RAL_BREAK
                                                   alsel6(2'd2, wb_ea[1:0], wb.sx));
`else
                                                   wb_al);
`endif
    dq4_fw = alignx(dfw_d, wb_al);
`ifdef DQJ_BREAK
    for (int k = 0; k < 4; k++) dq4_sf[k] = sh_q[S_FW] && dfw_we && dfw_wb && dfl_way == 2'(k ^ 1);      // (planted: the fill's way the wrong one)
`else
    for (int k = 0; k < 4; k++) dq4_sf[k] = sh_q[S_FW] && dfw_we && dfw_wb && dfl_way == 2'(k);
`endif
  end
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && run_e && dq4_slw) $fatal(1, "a WB writer of wb_dq4 with the hold moving");
  logic [3:0][31:0] dq4_ref;
  always_ff @(posedge clk) dq4_ref <= (!rst && run_e) ? dq4_mn : dq4_sl;
  always_ff @(posedge clk) if (!rst && wb_dq4 != dq4_ref) $fatal(1, "WB's four words with the choice last differ from v60's");
`endif
  // the store log: the last three stores to leave WB (0 the latest): word address, way, lanes, data; emptied when a
  // line changes hands. A load found behind one of them takes their bytes over the word its own lookup read.
  logic [2:0]       sl_v, fm_m;
  logic [2:0][9:0]  sl_a;
  logic [2:0][3:0]  sl_w, sl_l;
  logic [2:0][31:0] sl_d;
  logic [31:0]      wb_raw, fm_w;
  logic [3:0][31:0] wb_rw4;
  // (v59) each byte's source chosen in S_FM1 (fb_sel: 0 the word read, 1 + k the logged store k, the latest first), so
  // S_FM2's merge is one 4:1 select a bit (fm_m -> fm_w -> the aligner -> wb_res was 7 LUTs: probeZ56 s3 -0.03, probeZ58
  // s1 -0.28 at -40 C). The log does not change between S_FM1 and S_FM2 (a store leaves WB only with the hold up: checked).
  logic [3:0][1:0] fb_sel;
  logic [31:0]     fm_wo;
  always_comb begin
    fm_wo = wb_raw;
`ifdef FM2C
    for (int k = 2; k >= 0; k--) for (int b = 0; b < 4; b++) if (fm_m[k] && sl_l[k][b]) fm_wo[8*b +: 8] = sl_d[k][8*b +: 8];
`else
    for (int k = 2; k >= 0; k--) for (int b = 0; b < 4; b++) if (sl_v[k] && sl_a[k] == wb_ea[11:2] && sl_w[k] == wb_hit && sl_l[k][b]) fm_wo[8*b +: 8] = sl_d[k][8*b +: 8];      // (v75) the reference: the log against WB's copies, in S_FM2 itself
`endif
    for (int b = 0; b < 4; b++) fm_w[8*b +: 8] = fb_sel[b] == 2'd0 ? wb_raw[8*b +: 8] : sl_d[fb_sel[b] - 2'd1][8*b +: 8];
  end
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && sh_q[S_FM2] && fm_w != fm_wo) $fatal(1, "the store log's merge chosen ahead differs");
`ifndef FM2C
`ifndef RAW_BREAK
  always_ff @(posedge clk) if (!rst && sh_q[S_FM2] && wb_raw != (({32{wb_hit[0]}} & wb_rw4[0]) | ({32{wb_hit[1]}} & wb_rw4[1]) | ({32{wb_hit[2]}} & wb_rw4[2]) | ({32{wb_hit[3]}} & wb_rw4[3]))) $fatal(1, "the word read, chosen as the load left M2, differs from WB's copies");
`endif
  int fm_n = 0; always_ff @(posedge clk) if (!rst && sh_q[S_FM2]) fm_n <= fm_n + 1;
  final $display("COV75 store-log merges %0d", fm_n);
`endif
`endif
  // (v52) wb_res's next value: WB's own writers (in v51's order: the fill's word, the reverse, the quotient, the fix
  // path's way), chosen from registers into wb_sl (kept as its own LUTs), then M2's value (wb_mn) when the hold moves,
  // as the last choice; v51's register exactly
  (* keep = 1 *) logic [31:0] wb_sl;
  logic [31:0] wb_mn;
  logic        wb_slw;
  always_comb begin
    wb_sl = wb_res; wb_slw = 1'b0;
`ifdef BRV_WB10
    if (sh_q[S_FM2] && wb.ld) begin wb_sl = z1(alignx(fm_w, wb_al), wb.sz); wb_slw = 1'b1; end
`else
    if (sh_q[S_FM2] && wb.ld) begin wb_sl = alignx(fm_w, wb_al); wb_slw = 1'b1; end
`endif
    if (sh_q[S_BRV]) begin wb_sl = swp(wb_res, wb.sz[1]); wb_slw = 1'b1; end      // (v50)
    if (dv_end) begin wb_sl = dv_q; wb_slw = 1'b1; end
    if (BUS && uc_end && wb.ld) begin wb_sl = ma_on ? ma_lv : alignx(m_rdata, wb_al); wb_slw = 1'b1; end      // (cpu-func) a single read's word                               // (v49) the quotient, in the divider's last cycle
    if (sh_q[S_FIX] && wb.ld) begin wb_slw = 1'b1; wb_sl =
`ifdef BRV_WB10
      z1(({32{wb_hit[0]}} & wb_dq4[0]) | ({32{wb_hit[1]}} & wb_dq4[1]) | ({32{wb_hit[2]}} & wb_dq4[2]) | ({32{wb_hit[3]}} & wb_dq4[3]), wb.sz);
`else
      ({32{wb_hit[0]}} & wb_dq4[0]) | ({32{wb_hit[1]}} & wb_dq4[1]) | ({32{wb_hit[2]}} & wb_dq4[2]) | ({32{wb_hit[3]}} & wb_dq4[3]);
`endif
    end
    wb_mn = m2_dv ? dv_qm : (m2_ld && m2.sx) ? {{16{m2_val[15]}}, m2_val[15:0]} : (m2_val | m2_mw);      // (c3) the product's word joins here
  end
`ifdef VERILATOR
  // WB's own writers act only while the hold is down, so the order of the two choices is v51's either way: checked
  always_ff @(posedge clk) if (!rst && run_e && wb_slw) $fatal(1, "a WB writer of wb_res with the hold moving");
`endif
`ifdef VERILATOR
  // A fill never starts with its own line still in a cast-out buffer: a pending buffer's write-back starts in the
  // first cycle no fill is on the bus, which is before any miss reaches S_FS (S_FB waits for the fill unit, and S_FS
  // for the write-back in progress), and at most one buffer is pending when it does. Checked, not assumed.
  always_ff @(posedge clk) if (!rst && sh_q[S_FS] && !wbk_act && cb_pend) $fatal(1, "a fill starts with its line in a cast-out buffer");
`endif
  // (v59) each state's entries, as the case below takes them
  always_comb begin
    logic pvok, rdc_go, fixc, vdz, cbf, eic, fwc, ucg, mrd, mrh;
    pvok = rl_pv && (!(wb.st || wb_scd) || rl_wok); rdc_go = !rl_ist && pvok && !r_alg;
    ucg = BUS && !ma_on && !wb_ev && !wb_tch && !wb_dz && !wb_scd && (rl_unc || (h_dlock && rl_hit == 4'd0));      // (cpu-func) S_UC: also a miss under DLOCK
    mrd = sh_q[S_RDC] && rdc_go && ma_on; mrh = mrd && ma_ph != 2'd2 && rl_hit != 4'd0;      // (cpu-func) the split's phases
`ifdef TWG_BREAK
    fixc = rl_hit != 4'd0 && !wb_dz;
`else
    fixc = (rl_hit != 4'd0 && !wb_dz) || (wb_tch && rl_wg) || wb_scd;
`endif
    vdz = vt_q != INVT && dty_q && !zh_q; cbf = cb_v != 2'b11 && !wbk_act;
`ifdef CBI_BREAK
    eic = !dty_q;
`else
    eic = !dty_q || ev_k == 2'd2;
`endif
    fwc = (dfw_we && dfw_wb) || wb_tch || wb_dz || (PSM && wb_st);
    sh_n = '0;
    sh_n[S_RUN] = (sh_q[S_RUN] && !(m2_bad || m2_dw || ev_go)) || (sh_q[S_FIX] && !wb_brv) || sh_q[S_BRV] || (sh_q[S_DIV] && dv_end) || (sh_q[S_UC] && uc_end && !wb_brv) ||
                  (sh_q[S_ICX] && !ic_blk && !wb_brv) || (sh_q[S_FM2] && !wb_brv);
    sh_n[S_FIX] = (sh_q[S_RUN] && m2_bad && !u_ic(m2) && !m2_miss && !m2_stl) || (sh_q[S_ICX] && ic_blk) || (sh_q[S_TC] && t_fq) || sh_q[S_RN] || tx_f || tb_f || tx_fs || tb_fs || (FWF && sh_q[S_FW] && fwc) ||
                  (sh_q[S_RDC] && !rl_ist && pvok && (r_alg || (!ma_on && !ucg && (wb_ev ? rl_hit == 4'd0 : fixc))));
    sh_n[S_UC]  = (sh_q[S_RDC] && rdc_go && ucg) || (mrd && ma_ph == 2'd2) || (sh_q[S_UC] && !uc_end);
    sh_n[S_BRV] = (sh_q[S_FIX] || sh_q[S_FM2] || (sh_q[S_ICX] && !ic_blk) || (sh_q[S_UC] && uc_end)) && wb_brv;
    sh_n[S_DIV] = (sh_q[S_RUN] && !m2_bad && m2_dw) || (sh_q[S_DIV] && !dv_end);
    sh_n[S_IC]  = sh_q[S_RUN] && m2_bad && u_ic(m2);
    sh_n[S_ICX] = sh_q[S_IC];
`ifdef FM2C
    sh_n[S_FM1] = sh_q[S_RUN] && m2_bad && !u_ic(m2) && !m2_miss && m2_stl;
    sh_n[S_FM2] = sh_q[S_FM1];
`else
    sh_n[S_FM1] = 1'b0;      // (v75) H3: the merge in one cycle; S_FM1's work is done as the load leaves M2
    sh_n[S_FM2] = sh_q[S_RUN] && m2_bad && !u_ic(m2) && !m2_miss && m2_stl;
`endif
    sh_n[S_WAIT] = (sh_q[S_RUN] && m2_bad && !u_ic(m2) && m2_miss && !tx_t && !mf_go) || (sh_q[S_WAIT] && (ta_go ? wcnt_q != 4'd0 : !(wcnt_q == 0 && !wb_wait))) || (sh_q[S_RDC] && rl_ist) ||
                   (sh_q[S_TC] && !t_fq && !(UFAST && !wb_wait)) || (mrd && ma_ph != 2'd2 && rl_hit == 4'd0) || (sh_q[S_EC] && vt_q == INVT && ma_on) || (sh_q[S_EW] && ma_on);
    sh_n[S_RDA] = (sh_q[S_WAIT] && !ta_go && wcnt_q == 0 && !wb_wait) || (UFAST && sh_q[S_TC] && !t_fq && !wb_wait);
    sh_n[S_RDB] = sh_q[S_RDA];
`ifdef EVF_BREAK
    sh_n[S_RDC] = sh_q[S_RDB] || (mrh && dfl_act);
    sh_n[S_EA]  = (sh_q[S_RUN] && !m2_bad && !m2_dw && ev_go) || (sh_q[S_RDC] && rdc_go && wb_ev && rl_hit != 4'd0) || (mrh && !dfl_act);
`else
    sh_n[S_RDC] = sh_q[S_RDB] || (sh_q[S_RDC] && rdc_go && wb_ev && rl_hit != 4'd0 && dfl_act) || (mrh && dfl_act) || mf_go;
    sh_n[S_EA]  = (sh_q[S_RUN] && !m2_bad && !m2_dw && ev_go) || (sh_q[S_RDC] && rdc_go && wb_ev && rl_hit != 4'd0 && !dfl_act) || (mrh && !dfl_act);
`endif
    sh_n[S_TA]  = (!TX && sh_q[S_RDC] && !rl_ist && !pvok) || (sh_q[S_WAIT] && ta_go && wcnt_q == 4'd0);
    sh_n[S_TB]  = sh_q[S_TA] || (TX && sh_q[S_RDC] && !rl_ist && !pvok);
    sh_n[S_TC]  = (sh_q[S_TB] && !tb_f && !tb_fs) || tx_c;
    sh_n[S_FB]  = (sh_q[S_RDC] && rdc_go && !ma_on && !wb_ev && !fixc && !ucg) || (sh_q[S_FB] && (dfl_act || (vdz && !cbf)));
    sh_n[S_CO]  = (sh_q[S_FB] && !dfl_act && vdz && cbf) || (sh_q[S_CO] && ck_q != 4'd8) || (sh_q[S_EC] && vt_q != INVT && !eic && cbf);
    sh_n[S_FS]  = (sh_q[S_FB] && !dfl_act && !vdz) || (sh_q[S_CO] && ck_q == 4'd8 && !ev_m) || (sh_q[S_FS] && wbk_act);
    sh_n[S_FW]  = (sh_q[S_FS] && !wbk_act) || (sh_q[S_FW] && !fwc);
    sh_n[S_RN]  = (!FWF && sh_q[S_FW] && fwc) || (sh_q[S_EC] && vt_q == INVT && !ma_on) || (sh_q[S_EW] && !ma_on);
    sh_n[S_EB]  = sh_q[S_EA];
    sh_n[S_SN]  = sh_q[S_EB] && sn_ev;
    sh_n[S_EC]  = (sh_q[S_EB] && !sn_ev) || sh_q[S_SN] || (sh_q[S_EC] && vt_q != INVT && !eic && !cbf);
    sh_n[S_EW]  = (sh_q[S_EI] && !sn_ev) || (sh_q[S_SW] && cb_v == 2'b00 && !wbk_act);
    sh_n[S_SW]  = (sh_q[S_EI] && sn_ev) || (sh_q[S_SW] && !(cb_v == 2'b00 && !wbk_act));
`ifdef SHQ_BREAK
    sh_n[S_EI]  = sh_q[S_EC] && vt_q != INVT && eic;                                   // (planted: S_CO's way into S_EI left out)
`else
    sh_n[S_EI]  = (sh_q[S_CO] && ck_q == 4'd8 && ev_m) || (sh_q[S_EC] && vt_q != INVT && eic);
`endif
  end
  always_ff @(posedge clk) sh_q <= rst ? NST'(1) << S_RUN : sh_n;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && sh_q != NST'(1) << st_q) $fatal(1, "the one-hot state differs from the state machine's");
`endif
  always_ff @(posedge clk) begin
    dtw_we <= tg_we && !tg_i; dtw_way <= tg_way; dtw_set <= tg_set[6:0]; dtw_d <= tg_d;
    ddw_we <= st_go && wb_hit != 4'd0 && !(BUS && uc_wt); ddw_way <= wb_hw; ddw_set <= wb_ea[11:5]; ddw_d <= 1'b1;
    wbk_we <= 1'b0;
    if (st_go) ps_pend <= 1'b0;      // (PSM; set as the fill starts, below)
`ifdef DTY_BREAK
    dty_q <= dty_r[co_way] && !sh_q[S_FB];
`elsif DTF_BREAK
    dty_q <= dty_r[co_way];      // (planted: the dirty bit's write of this cycle not seen; v89c's line, which the replay's cycles covered)
`else
    // (MFA) a store that left WB as the miss came in writes its line's dirty bit in this cycle: if that line is the
    // victim the registered bit takes the value being written (the replay's three cycles used to cover it)
    dty_q <= (MFA && ddw_we && ddw_set == co_set && (dtw_all || ddw_way == co_way)) ? ddw_d : dty_r[co_way];
`endif
`ifndef DTY_BREAK
    if (!rst && (sh_q[S_FB] || sh_q[S_EC]) && dty_q != dty_r[co_way]) $fatal(1, "the registered dirty bit is stale");
`endif
`ifndef MMU_BREAK2
    ;
`endif
`ifndef CTX_BREAK_D
`ifdef V34_OFF
    if (exc_q) du_v <= '0;
`else
    if (exc_q && UKEEP) begin
      // (cpu-func, UKEEP) an exception or rfi keeps the entries; rfi's prefill goes in by the round robin
      if (wb_x == 2'd2 && pf_v && srr1_q[4] && pf_pr == srr1_q[14]) begin
        du_v[du_vic] <= 1'b1; du_pg[du_vic] <= pf_pg; du_pa[du_vic] <= pf_pa; du_w[du_vic] <= pf_w; du_wi[du_vic] <= pf_at[1]; du_wg[du_vic] <= pf_at[0];
        du_i[du_vic] <= pf_iw[1]; du_wt[du_vic] <= pf_iw[0]; du_rr <= du_rr + 2'd1; du_t[du_vic] <= pf_pr; du_m[du_vic] <= {1'b1, pf_pr};
      end
      else if (wb_x == 2'd3) du_v <= '0;
      pf_v <= 1'b0;
    end
    else if (exc_q) begin
      if (wb_x == 2'd2 && pf_v && srr1_q[4] && pf_pr == srr1_q[14]) begin du_v <= 4'b0001; du_pg[0] <= pf_pg; du_pa[0] <= pf_pa; du_w[0] <= pf_w; du_wi[0] <= pf_at[1]; du_wg[0] <= pf_at[0]; du_i[0] <= pf_iw[1]; du_wt[0] <= pf_iw[0]; du_rr <= 2'd1; du_t[0] <= pf_pr; end
      else du_v <= '0;
      pf_v <= 1'b0;
    end
    if (UKEEP) begin
      for (int e = 0; e < 4; e++) if ((cw_tld || cw_tie) && du_pg[e][4:0] == cw_y[16:12]) du_v[e] <= 1'b0;
      if (cw_sr || cw_bat) du_v <= '0;
    end
    // tlbld for the page of the DTLB miss last taken, readable under its segment's key: ready for the retry
    // (c11) wb_y, tlbld's rB, for cw_y: cw_y's other choice (mtsrin's rS, wb_sd) is never a tlbld's (rc10: wb_sd -> cw_y
    // -> the page compare -> pf_*'s enable, -2.44 to -2.81)
    if (cw_tld && !last_i_q && wb_y[31:12] == dmiss_q[31:12] && !(pf_key && rpa_q[1:0] == 2'b00)) begin
      pf_v <= 1'b1; pf_pr <= srr1_q[14]; pf_pg <= wb_y[31:12]; pf_pa <= rpa_q[26:7]; pf_at <= {rpa_q[5] | rpa_q[4], rpa_q[5] | rpa_q[4] | rpa_q[2]}; pf_iw <= {rpa_q[4], rpa_q[5]};
`ifdef PF_BREAK
      pf_w <= pf_key ? rpa_q[1:0] == 2'b10 : rpa_q[1:0] != 2'b11;
`else
      pf_w <= (pf_key ? rpa_q[1:0] == 2'b10 : rpa_q[1:0] != 2'b11) && rpa_q[6];
`endif
    end
    else if (cw_tld || cw_tie || cw_sr || (cw_bat && cw_bn[3])) pf_v <= 1'b0;
    if (rst) pf_v <= 1'b0;
`endif
`endif
    if (rst) begin du_v <= '0; du_rr <= '0; end
    if (rst || !BUS) dm_req <= 1'b0; else if (dm_ack) dm_req <= 1'b0;      // (cpu-func) the D side's request, set where each starts
    sn_ack <= 1'b0;
    if (rst) begin sn_st <= 3'd0; sn_ack <= 1'b0; uc_rq <= 1'b0; end
    if (rst) begin st_q <= S_RUN; run_q <= 1'b1; rp_q <= 2'd0; rp_on_q <= 1'b0; dfl_act <= 1'b0; dfw_we <= 1'b0; dvic_q <= '0; cb_v <= '0; wbk_act <= 1'b0; evp_q <= 1'b0; ev_m <= 1'b0; ps_pend <= 1'b0; dfl_km <= 4'd0; dfw_f <= 1'b0; end
    else begin
      run_q <= run_n;
      if (run_d) du_chg <= 1'b0;
      if (tx_wr) begin      // (TLBX) the entry of a miss answered in the fix cycle
        du_v[du_vic] <= 1'b1; du_pg[du_vic] <= wb_ea[31:12]; du_pa[du_vic] <= t_paq; du_w[du_vic] <= t_wokq; du_t[du_vic] <= msr_pr; du_m[du_vic] <= du_cur;
        du_wi[du_vic] <= t_atq[1]; du_wg[du_vic] <= t_atq[0]; du_i[du_vic] <= t_iwq[1]; du_wt[du_vic] <= t_iwq[0];
      end
      unique case (1'b1)      // (v59) the one-hot state registers
        sh_q[S_RUN]:  begin wcnt_q <= ta_fast ? 4'd1 : inj_n; ta_go <= ta_fast; ma_ph <= 2'd0; if (m2_bad) st_q <= u_ic(m2) ? S_IC : m2_miss ? S_WAIT : m2_stl ?
`ifdef FM2C
                          S_FM1
`else
                          S_FM2
`endif
                          : S_FIX;
      // (v50) icbi: S_IC
                      else if (m2_dw) st_q <= S_DIV;                                // (v49) the divide waits in WB
                      else if (ev_go) begin st_q <= S_EA; ev_m <= 1'b1; ev_k <= (sn_st == 3'd1 && !sn_inv) ? 2'd1 : 2'd0; if (sn_st == 3'd1) sn_st <= 3'd2; end      // (cpu-func) a snooped read: as dcbst      // (v85) rp_q / rp_on_q by rp_go, below the case
`ifndef FM2C
                      // (v75) the word read and each byte's source, as S_FM1 made them a cycle later from WB's copies: here from
                      // M2's own (the four ways' words, the hit, the address) and from the log as it will stand after this edge
                      // (the store in WB, if it leaves, is its entry 0)
`ifdef RAW_BREAK
                      wb_raw <= m2_dq4[0];
`else
                      wb_raw <= ({32{hit[0]}} & m2_dq4[0]) | ({32{hit[1]}} & m2_dq4[1]) | ({32{hit[2]}} & m2_dq4[2]) | ({32{hit[3]}} & m2_dq4[3]);
`endif
                      // (v80) each compare from registers (the three logged stores and the store in WB against M2's address
                      // and way), the store's leaving chosen last: wb_v -> st_go -> the log's next state -> the compare ->
                      // fb_sel was -0.088 in probeG79 seed 1
                      for (int b = 0; b < 4; b++) begin
                        logic [2:0] mo, mh; logic mw;
                        for (int k = 0; k < 3; k++) mo[k] = sl_v[k] && sl_a[k] == m2_ea[11:2] && sl_w[k] == hit
`ifndef FBS_BREAK
                                                            && sl_l[k][b]      // (FBS_BREAK planted: the store's lanes not looked at)
`endif
                                                            ;
                        mw = wb_ea[11:2] == m2_ea[11:2] && wb_hit == hit
`ifndef FBS_BREAK
                             && wb_lane[b]
`endif
                             ;
`ifdef FMS_BREAK
                        mh = mo;      // (planted: the store leaving WB at this edge not seen)
`else
                        mh = st_go ? {mo[1:0], mw} : mo;
`endif
                        fb_sel[b] <= mh[0] ? 2'd1 : mh[1] ? 2'd2 : mh[2] ? 2'd3 : 2'd0;
                      end
`endif
                      // (v20) the thrown-out line's set, way and read address whenever one waits, not behind M2's "not good":
                      // every other path loads them again before it reads them
                      if (evp_q) begin rpl_ea_q <= {20'd0, evp_set, 5'd0}; co_set <= evp_set; co_way <= evp_way; end
                      if (tx_f || tx_fs) st_q <= S_FIX; else if (tx_c) st_q <= S_TC;
                      if (mf_go) begin      // (MFA) the miss: S_RDC from M2's lookup
                        st_q <= S_RDC; rl_h4 <= m2_h4; rl_ha <= m2_hwa; rl_hb <= m2_hwb; rl_pv <= 1'b1; rl_wok <= m2_wok; rl_ist <= 1'b0; ralg_q <= 1'b0;
                        rl_wi <= m2_wi; rl_wg <= m2_wg; rl_unc <= 1'b0; rl_ic <= 1'b0; vt_q <= m2_vt; lpa_q <= m2_pa; co_set <= m2_ea[11:5]; co_way <= dvic_q;
                      end end      // (TLBX) no page: the walk's outcome is here
        sh_q[S_FIX]:  begin st_q <= wb_brv ? S_BRV : S_RUN; if (FWF) begin rp_q <= 2'd0; rp_on_q <= 1'b0; end end      // (FWF: M1's lookup was read again in this cycle)
        sh_q[S_BRV]:  st_q <= S_RUN;
        sh_q[S_DIV]:  if (dv_end) st_q <= S_RUN;
        // (v50) icbi (603e 3.7.8, not translated): the four tags of its set made invalid through the I-cache's tag port, in a
        // cycle the fill does not start (its tag write goes first); the hold rises after it
        sh_q[S_IC]:   begin st_q <= S_ICX; ic_blk <= f2_fill; end      // (v53)
        sh_q[S_ICX]:  st_q <= ic_blk ? S_FIX : wb_brv ? S_BRV : S_RUN;      // (v53) S_IC again (its write), or S_FIX
        // a load behind a store to its word: the last three stores' bytes over the word its lookup read
        sh_q[S_FM1]:  begin st_q <= S_FM2;
`ifdef RAW_BREAK
                      wb_raw <= wb_rw4[0];
`else
                      wb_raw <= ({32{wb_hit[0]}} & wb_rw4[0]) | ({32{wb_hit[1]}} & wb_rw4[1]) | ({32{wb_hit[2]}} & wb_rw4[2]) | ({32{wb_hit[3]}} & wb_rw4[3]);
`endif
                      for (int k = 0; k < 3; k++) fm_m[k] <= sl_v[k] && sl_a[k] == wb_ea[11:2] && sl_w[k] == wb_hit;
                      for (int b = 0; b < 4; b++) begin
                        logic [2:0] mh;
`ifdef FBS_BREAK
                        for (int k = 0; k < 3; k++) mh[k] = sl_v[k] && sl_a[k] == wb_ea[11:2] && sl_w[k] == wb_hit;      // (planted: the store's lanes not looked at)
`else
                        for (int k = 0; k < 3; k++) mh[k] = sl_v[k] && sl_a[k] == wb_ea[11:2] && sl_w[k] == wb_hit && sl_l[k][b];
`endif
                        fb_sel[b] <= mh[0] ? 2'd1 : mh[1] ? 2'd2 : mh[2] ? 2'd3 : 2'd0;
                      end end
        sh_q[S_FM2]:  st_q <= wb_brv ? S_BRV : S_RUN;
        sh_q[S_WAIT]: if (ta_go) begin if (wcnt_q == 0) begin st_q <= S_TA; ta_go <= 1'b0; end else wcnt_q <= wcnt_q - 4'd1; end
                else if (wcnt_q == 0 && !wb_wait) begin st_q <= S_RDA; rp_q <= 2'd1; rp_on_q <= 1'b1; rpl_ea_q <= ma_on ? ma_ea : wb_ea; end
                else if (wcnt_q != 0) wcnt_q <= wcnt_q - 4'd1;
        sh_q[S_RDA]:  begin st_q <= S_RDB; rp_q <= 2'd2; rpl_ea_q <= m1_ea; co_set <= wb_ea[11:5]; co_way <= dvic_q; end
        sh_q[S_RDB]:  begin st_q <= S_RDC; rp_q <= 2'd0; rp_on_q <= 1'b0; rl_h4 <= m1_h4; rl_ha <= m1_ha; rl_hb <= m1_hb; rl_pv <= lk_pvm; rl_wok <= lk_wok; rl_ist <= inj_m || lk_nf;
`ifdef RAQ_BREAK
                      ralg_q <= lk_pvm && lk_wok && wb_dz && lk_wi && msr_dr;      // (planted: an injected miss not looked at)
`else
                      ralg_q <= !(inj_m || lk_nf) && lk_pvm && lk_wok && wb_dz && lk_wi && msr_dr;      // (v55)
`endif
                      rl_wi <= lk_wi; rl_wg <= lk_wg;
                      rl_unc <= BUS && (!h_dce || lk_pi || (wb.st && lk_pwt));      // (cpu-func) single or write-through
                      rl_ic <= !h_dce || lk_pi;
                      vt_q <= tq_w[dvic_q]; lpa_q <= TX ? lk_pau : {20{lk_any}} & lk_pau; end      // (v60) = lk_pa (one entry at most)
        // (v25) no micro-TLB entry for the page (or none a store may use): the page translation, then the lookups again
        // (v50) ... and group C's decisions once the lookup is good and its page translated: dcbz to W / I the alignment
        // exception; dcbst / dcbf / dcbi of a line that is there v16's line thrown out (by kind: copied if dirty, the tag
        // cleared or kept), of one that is not nothing; a touch of a W / I / G page or of a line that is there nothing,
        // else the fill (WB does not wait for its word); dcbz the fill's path with zeros, a line that is there in its own way
        sh_q[S_RDC]:  begin wcnt_q <= inj_n;
                  if (rl_ist) st_q <= S_WAIT;
                  else if (!(rl_pv && (!(wb.st || wb_scd) || rl_wok))) st_q <= TX ? S_TB : S_TA;
                  else if (r_alg) st_q <= S_FIX;
                  else if (ma_on) begin
                    if (ma_ph == 2'd0) ma_pa0 <= lpa_q; else if (ma_ph == 2'd1) ma_pa1 <= lpa_q;
                    if (ma_ph == 2'd2) begin st_q <= S_UC; uc_rq <= 1'b0; uc_k <= 1'b0; end
                    else if (rl_hit != 4'd0 && dfl_act) st_q <= S_RDC;
                    else if (rl_hit != 4'd0) begin st_q <= S_EA;
                      ev_m <= 1'b1; ev_k <= 2'd0; rp_q <= 2'd1; rp_on_q <= 1'b1; rpl_ea_q <= {20'd0, ma_ea[11:5], 5'd0};
                      co_set <= ma_ea[11:5]; co_way <= {rl_hit[3] | rl_hit[2], rl_hit[3] | rl_hit[1]}; end
                    else begin st_q <= S_WAIT; wcnt_q <= 4'd0; ma_ph <= (ma_ph == 2'd0 && ma_2) ? 2'd1 : 2'd2; end
                  end
                  else if (wb_scd) st_q <= S_FIX;      // (TLBX) a stwcx. without the reservation: its page is there, nothing more
                  else if (BUS && !wb_ev && !wb_tch && !wb_dz && (rl_unc || (h_dlock && rl_hit == 4'd0))) begin st_q <= S_UC; uc_rq <= 1'b0; end
                  else if (wb_ev) begin
                    // (the line is thrown out only with the fill unit free, as a bench request is: a line still being filled,
                    // dcbz's zeros or a miss's words, is not copied out before its last word is in; the bench found it)
`ifdef EVF_BREAK
                    if (rl_hit != 4'd0) begin st_q <= S_EA;                                                   // (planted: not waiting for the fill)
`else
                    if (rl_hit != 4'd0 && dfl_act) st_q <= S_RDC;
                    else if (rl_hit != 4'd0) begin st_q <= S_EA;
`endif
                                              ev_m <= 1'b1; ev_k <= wb_evk; rp_q <= 2'd1; rp_on_q <= 1'b1; rpl_ea_q <= {20'd0, wb_ea[11:5], 5'd0};
                                              co_set <= wb_ea[11:5]; co_way <= {rl_hit[3] | rl_hit[2], rl_hit[3] | rl_hit[1]}; end
                    else st_q <= S_FIX;
                  end
`ifdef TWG_BREAK
                  else if (rl_hit != 4'd0 && !wb_dz) st_q <= S_FIX;                // (planted: a touch of W / I / G fills its line)
`else
                  else if ((rl_hit != 4'd0 && !wb_dz) || (wb_tch && rl_wg)) st_q <= S_FIX;
`endif
                  else st_q <= S_FB;
                  zh_q <= wb_dz && rl_hit != 4'd0;
`ifndef DZH_BREAK
                  if (wb_dz && rl_hit != 4'd0) dvic_q <= {rl_hit[3] | rl_hit[2], rl_hit[3] | rl_hit[1]};
`endif
                end
        // (cpu-func, group F) the single access: once nothing older is on the D port (a fill streaming in, a cast-out buffer
        // not yet written back: in order, write-back first), its word read or its lanes written; a write-through store
        // also writes the line it hit as it leaves WB (not dirty)
        sh_q[S_UC]:   begin
                  if (!uc_rq && !dfl_act && !wbk_act && cb_v == 2'b00) begin
                    uc_rq <= 1'b1; dm_req <= 1'b1; dm_cmd <= wb.ld ? MC_RD : MC_WR;
                    if (ma_on) begin dm_addr <= uc_k ? {ma_pa1, ma_ea4[11:2], 2'b00} : {ma_pa0, wb_ea[11:2], 2'b00}; dm_be <= uc_k ? ma_l1 : ma_l0; end
                    else begin
                      dm_addr <= {lpa_q, wb_ea[11:2], 2'b00};
                      dm_be <= wb.ld ? (wb.sz == 2'd2 ? 4'hF : wb.sz == 2'd1 ? (wb_ea[1] ? 4'b0011 : 4'b1100) : (4'b1000 >> wb_ea[1:0])) : wb_lane;
                    end
                  end
                  if (uc_wd_done && !uc_end) begin uc_k <= 1'b1; uc_rq <= 1'b0; ma_w0 <= m_rdata; end      // the split's first word done
                  if (uc_end) st_q <= wb_brv ? S_BRV : S_RUN;
                end
        sh_q[S_TA]:   st_q <= S_TB;
        sh_q[S_TB]:   st_q <= (tb_f || tb_fs) ? S_FIX : S_TC;
        sh_q[S_TC]:   if (t_fq) st_q <= S_FIX;      // (v50) the fault, or a touch's no-op (v55: from S_TB's registers)
                else begin
                  if (UFAST && !wb_wait) begin st_q <= S_RDA; rp_q <= 2'd1; rp_on_q <= 1'b1; rpl_ea_q <= ma_on ? ma_ea : wb_ea; end
                  else begin st_q <= S_WAIT; wcnt_q <= 4'd0; end
                  du_chg <= 1'b1;
                  if (tc_wr) begin      // (TLBX: pages only, and a page once)
                  du_v[du_vic] <= 1'b1; du_pg[du_vic] <= wt_eau; du_pa[du_vic] <= t_paq; du_w[du_vic] <= t_wokq; du_rr <= du_rr + 2'd1; du_t[du_vic] <= msr_pr; du_m[du_vic] <= du_cur;
                  du_wi[du_vic] <= t_atq[1]; du_wg[du_vic] <= t_atq[0]; du_i[du_vic] <= t_iwq[1]; du_wt[du_vic] <= t_iwq[0];
                  end
                end
        // the miss: the fill unit free; then the victim's copy if it is dirty and a buffer is free
        sh_q[S_FB]:   if (!dfl_act) begin
                  if (vt_q != INVT && dty_q && !zh_q) begin
                    if (cb_v != 2'b11 && !wbk_act) begin st_q <= S_CO; ck_q <= 4'd0; cob_q <= cb_v[0]; rp_q <= 2'd1; rp_on_q <= 1'b1; rpl_ea_q <= {20'd0, co_set, 5'd0}; end
                  end else st_q <= S_FS;
                end
        sh_q[S_CO]:   begin
                  ck_q <= ck_q + 4'd1; rpl_ea_q <= {20'd0, co_set, ck_q[2:0] + 3'd1, 2'd0};
                  if (ck_q == 4'd8) begin st_q <= ev_m ? S_EI : S_FS; rp_q <= 2'd0; rp_on_q <= 1'b0; cb_v[cob_q] <= 1'b1; cb_pa[cob_q] <= vt_q; cb_set[cob_q] <= co_set; end
                end
        sh_q[S_FS]:   if (!wbk_act) begin
                  st_q <= S_FW;
                  dfl_act <= 1'b1; dfl_set <= wb_ea[11:5]; dfl_way <= dvic_q; dfl_ptr <= wb_ea[4:2]; dfl_n <= 4'd0; dfl_v <= '0; dfl_ph <= 1'b0;
                  dfl_dly <= wb_dz ? 4'd0 : 4'd6 + {1'b0, inj_n[2:0]}; dfl_pa <= lpa_q; dvic_q <= dvic_q + 2'd1;
                  dfa_n <= 4'd0;
`ifdef PSM_BREAK
                  dfl_km <= 4'd0; ps_pend <= PSM && wb_st;                    // (planted: the fill's first word written over the posted store)
`elsif PSM2_BREAK
                  dfl_km <= (PSM && wb_st) ? 4'hF : 4'd0; ps_pend <= PSM && wb_st;      // (planted: the whole first word kept out, not the store's lanes)
`else
                  dfl_km <= (PSM && wb_st) ? wb_lane : 4'd0; ps_pend <= PSM && wb_st;
`endif
                  if (BUS && !wb_dz) begin dm_req <= 1'b1; dm_cmd <= MC_LINE_RD; dm_addr <= {lpa_q, wb_ea[11:2], 2'b00}; dm_be <= 4'hF; end
                  dtw_we <= 1'b1; dtw_way <= dvic_q; dtw_set <= wb_ea[11:5]; dtw_d <= lpa_q;
`ifdef DZD_BREAK
                  ddw_we <= 1'b1; ddw_way <= dvic_q; ddw_set <= wb_ea[11:5]; ddw_d <= 1'b0;      // (planted: dcbz's line clean)
`else
                  ddw_we <= 1'b1; ddw_way <= dvic_q; ddw_set <= wb_ea[11:5]; ddw_d <= wb_dz;     // (v50) dcbz's line is dirty from the start
`endif
`ifdef DZ_BREAK
                  dfl_z <= 1'b0;                                                                 // (planted: dcbz fills from memory)
`else
                  dfl_z <= wb_dz;                                                                // (v50) dcbz: the fill's words are zeros, no first-word wait
`endif
                end
        // (v50) a touch or dcbz does not wait for a word: the rest streams in with the pipeline running, as after a miss's word
        sh_q[S_FW]:   if ((dfw_we && dfw_wb) || wb_tch || wb_dz || (PSM && wb_st)) begin st_q <= FWF ? S_FIX : S_RN; rp_q <= 2'd2; rp_on_q <= 1'b1; rpl_ea_q <= m1_ea; end
        sh_q[S_RN]:   begin st_q <= S_FIX; rp_q <= 2'd0; rp_on_q <= 1'b0; ev_m <= 1'b0; end
        // the line thrown out: its set read, its tag caught, the copy if dirty, the tag cleared
        sh_q[S_EA]:   st_q <= S_EB;
        sh_q[S_EB]:   begin st_q <= sn_ev ? S_SN : S_EC; rp_on_q <= 1'b0; rp_q <= 2'd0;
                  if (!sn_ev) vt_q <= tq_w[co_way];
                  else begin      // (cpu-func, group F) the snoop: the way whose tag is the line's page, if any
                    vt_q <= INVT;
                    for (int k = 3; k >= 0; k--) if (tq_w[k] == sn_addr[31:12]) begin vt_q <= tq_w[k]; co_way <= 2'(k); end
                  end end
        sh_q[S_SN]:   st_q <= S_EC;      // (cpu-func) the way's dirty bit read (dty_q)
        // (cpu-func) the snoop's push out whole before its acknowledge, the hold down meanwhile: no access of this CPU may
        // come between the push and the other master's access, which m3_bus grants at the acknowledge
        sh_q[S_SW]:   if (cb_v == 2'b00 && !wbk_act) begin st_q <= S_EW; sn_ack <= 1'b1; sn_st <= 3'd4; end
        sh_q[S_EC]:   if (vt_q == INVT && ma_on) begin st_q <= S_WAIT; ev_m <= 1'b0; rp_q <= 2'd0; rp_on_q <= 1'b0; wcnt_q <= 4'd0; ma_ph <= (ma_ph == 2'd0 && ma_2) ? 2'd1 : 2'd2; end
                else if (vt_q == INVT) begin st_q <= S_RN; rp_q <= 2'd2; rp_on_q <= 1'b1; rpl_ea_q <= m1_ea; if (!BUS || sn_ev) evp_q <= 1'b0; if (sn_ev) begin sn_ack <= 1'b1; sn_st <= 3'd4; end end
`ifdef CBI_BREAK
                else if (!dty_q) st_q <= S_EI;                                  // (planted: dcbi copies its line out, as dcbf)
`else
                else if (!dty_q || ev_k == 2'd2) st_q <= S_EI;                  // (v50) dcbi: invalidated, not copied (3.7.1)
`endif
                else if (cb_v != 2'b11 && !wbk_act) begin st_q <= S_CO; ck_q <= 4'd0; cob_q <= cb_v[0]; rp_q <= 2'd1; rp_on_q <= 1'b1; rpl_ea_q <= {20'd0, co_set, 5'd0}; end
        // (the tag is written an edge after S_EI; M1's lookup is read again an edge after that)
        sh_q[S_EW]:   if (ma_on) begin st_q <= S_WAIT; ev_m <= 1'b0; wcnt_q <= 4'd0; ma_ph <= (ma_ph == 2'd0 && ma_2) ? 2'd1 : 2'd2; end
                else begin st_q <= S_RN; rp_q <= 2'd2; rp_on_q <= 1'b1; rpl_ea_q <= m1_ea; end
        sh_q[S_EI]:   begin st_q <= sn_ev ? S_SW : S_EW; if (!BUS || sn_ev) evp_q <= 1'b0;
                      dtw_we <= ev_k != 2'd1; dtw_way <= co_way; dtw_set <= co_set; dtw_d <= INVT;      // (v50) dcbst: the line stays, clean
                      ddw_we <= 1'b1; ddw_way <= co_way; ddw_set <= co_set; ddw_d <= 1'b0; end
        default: st_q <= S_RUN;
      endcase
      if (rp_go) begin rp_q <= 2'd1; rp_on_q <= 1'b1; end      // (v85) S_RUN's replay start, by its kept form (above)
      if (ev_req && !evp_q && !BUS) begin evp_q <= 1'b1; evp_set <= ev_set; evp_way <= ev_way; end
      // (cpu-func, group F) the snoop (the 603e's, 3.6): taken as a line thrown out on request, by its page (S_EB, S_SN), once
      // no fill streams and every cast-out buffer is written back; acknowledged once its own push (if the line was modified)
      // has gone out whole. Nothing is snooped with HID0[DCE] = 0.
      if (BUS) begin
        if (sn_st == 3'd0 && sn_req) begin
          if (h_dce) begin evp_q <= 1'b1; evp_set <= sn_addr[11:5]; sn_st <= 3'd1; end else sn_st <= 3'd3;
        end
        else if (sn_st == 3'd3) begin sn_ack <= 1'b1; sn_st <= 3'd4; end      // (HID0[DCE] = 0: nothing to look up)
        else if (sn_st == 3'd4 && !sn_req) sn_st <= 3'd0;
      end
      // the fill's words: one every two clocks after the first-word delay, each through a register into the arrays
      if (dfl_act && dfl_dly != 4'd0) dfl_dly <= dfl_dly - 4'd1;
      // (v62) dfl_dz: the counter is zero, as a register made from the counter's next value (dfl_dly -> the word's enable
      // -> dfw_d was -0.74 at 157, 48 endpoints); the word's enable is then one LUT of registers
      begin logic [3:0] dn4; dn4 = (dfl_act && dfl_dly != 4'd0) ? dfl_dly - 4'd1 : (sh_q[S_FS] && !wbk_act) ? (wb_dz ? 4'd0 : 4'd6 + {1'b0, inj_n[2:0]}) : dfl_dly;
`ifdef DZQ_BREAK
        dfl_dz <= dn4 == 4'd1;      // (planted: a count too early)
`else
        dfl_dz <= dn4 == 4'd0;
`endif
      end
      if (BUS && dfl_act && dm_rvalid && !dfa_n[3]) dfa_n <= dfa_n + 4'd1;
      // (cpu-func) BUS: a word goes to the write register once it is in (dcbz's zeros at once), every other cycle at most
      if (BUS && dfl_act && !dfw_we && !dfl_n[3] && (dfl_z || dfl_n < dfa_n)) begin
        dfw_we <= 1'b1; dfw_way <= dfl_way; dfw_a <= {dfl_set, dfl_ptr}; dfw_d <= dfl_z ? 32'd0 : dfb[dfl_n[2:0]]; dfw_last <= dfl_n == 4'd7;
        dfw_wb <= dfl_ptr == wb_ea[4:2]; dfw_f <= dfl_n == 4'd0;
        dfl_ptr <= dfl_ptr + 3'd1; dfl_n <= dfl_n + 4'd1;
      end
      if (!BUS && dfl_act && dfl_dz && !dfw_we) begin      // (v62: the else of the count above, from dfl_dz)
        dfl_ph <= !dfl_ph;
        if (dfl_ph && !dfl_n[3]) begin
          dfw_we <= 1'b1; dfw_way <= dfl_way; dfw_a <= {dfl_set, dfl_ptr}; dfw_d <= dfl_z ? 32'd0 : dbm_q; dfw_last <= dfl_n == 4'd7;
`ifdef FWB_BREAK
          dfw_wb <= dfl_ptr == wb_ea[4:2] + 3'd1;
`else
          dfw_wb <= dfl_ptr == wb_ea[4:2];
`endif
          dfl_ptr <= dfl_ptr + 3'd1; dfl_n <= dfl_n + 4'd1;
        end
      end
      if (dfw_we && !st_go) begin dfw_we <= 1'b0; dfl_v[dfw_a[2:0]] <= 1'b1; if (dfw_last) dfl_act <= 1'b0; end
      // the write-back of a cast-out buffer, when no fill is on the bus
      if (!wbk_act) begin
        // (not in the cycle a fill starts; while a copy runs it takes the other buffer)
        if (cb_v != 2'b00 && !dfl_act && !sh_q[S_FS] && !(sh_q[S_CO] && cb_v[cob_q])) begin wbk_act <= 1'b1; wbk_b <= !cb_v[0]; wbk_k <= 4'd0;
          // (cpu-func) BUS: the buffer's line as one cast-out on the port, word 0 first, a word each m_wnext
          if (BUS) begin dm_req <= 1'b1; dm_cmd <= MC_LINE_WR; dm_addr <= {cb_pa[!cb_v[0]], cb_set[!cb_v[0]], 5'd0}; dm_be <= 4'hF; end
        end
      end else if (BUS) begin
        if (dm_wnext && !wbk_k[3]) wbk_k <= wbk_k + 4'd1;
        if (wbk_k[3]) begin wbk_act <= 1'b0; cb_v[wbk_b] <= 1'b0; end
      end else begin
        if (!wbk_k[3]) begin wbk_we <= 1'b1; wbk_a <= {cb_pa[wbk_b][1:0], cb_set[wbk_b], wbk_k[2:0]}; wbk_d <= cbm[{wbk_b, wbk_k[2:0]}]; wbk_k <= wbk_k + 4'd1; end
        else begin wbk_act <= 1'b0; cb_v[wbk_b] <= 1'b0; end
      end
    end
    // (cpu-func) BUS: the D-cache's tags and dirty bits swept, a set a cycle (128 cycles) after reset (the fetch side's
    // sweep is longer, so nothing reaches the D side before it ends) and at HID0[DCFI] (WB waits for it: S_SWP)
    dtw_all <= 1'b0;
    if (!BUS) dsw_act <= 1'b0;
    else if (rst || dcfi_go) begin dsw_act <= 1'b1; dsw_n <= 7'd0; end
    else if (dsw_act) begin
      dtw_we <= 1'b1; dtw_all <= 1'b1; dtw_set <= dsw_n; dtw_d <= INVT; ddw_we <= 1'b1; ddw_set <= dsw_n; ddw_d <= 1'b0;
      dsw_n <= dsw_n + 7'd1; if (dsw_n == 7'd127) dsw_act <= 1'b0;
    end
    run_a <= rn_a; run_b <= rn_b; run_c <= rn_c; run_d <= rn_d; run_e <= rn_e; run_ef <= rn_e;      // (v60) each its own LUT (v64: the reset inside it)
`ifdef RAH_BREAK
    run_ah <= rst || run_n || sh_q[S_FIX];      // (planted: the head's copy up a cycle early after a fix)
`else
    run_ah <= rn_h;      // (v58; v60 its own LUT; v64 the reset inside)
    run_ai <= rn_i;
    run_q4 <= rn_q4; run_m4 <= rn_m4; run_wr <= rn_wr;      // (v62; v64 the reset inside)
`endif
`ifdef VERILATOR
    if (!rst && {run_a, run_b, run_c, run_d, run_e, run_ah, run_ai, run_q4, run_m4, run_wr} != {10{run_q}}) $fatal(1, "a copy of the hold differs");
    if (flq != (redir_q | exc_q)) $fatal(1, "the flush's register differs from its two sources");
`endif
  end

  // ------------------------------------------------------------------------------------------------ the train
  logic        wb_crw; logic [3:0] wb_crv, wb_cbm; logic [2:0] wb_crf; logic wb_xw, wb_dec; logic [2:0] wb_xv;
  logic [31:0] wb_y;
  wire         sg_wx = run_e && wb_v && !wb_exc && wb.spw && (wb.sprn == 6'd2 || wb.sprn == 6'd3 || wb.sprn == 6'd4 || wb.sprn == 6'd5);
`ifdef SGW_BREAK
  always_ff @(posedge clk) if (!rst && sg_wx) begin sprg_e[wb.sprn[1:0]] <= wb_y; sprg_m[wb.sprn[1:0]] <= wb_y; end      // (planted: the index not turned)
`else
  always_ff @(posedge clk) if (!rst && sg_wx) begin sprg_e[wb.sprn[1:0] ^ 2'd2] <= wb_y; sprg_m[wb.sprn[1:0] ^ 2'd2] <= wb_y; end
`endif
`ifdef VERILATOR
`ifndef SGW_BREAK
  always_ff @(posedge clk) if (!rst) for (int k = 0; k < 4; k++) if (sprg_e[k] != sprg_q[k] || sprg_m[k] != sprg_q[k])
    $fatal(1, "c10: SPRG%0d in the MLABs differs from the registers", k ^ 2);
`endif
`endif
  function automatic logic [3:0] lanes(input logic [1:0] sz, input logic [1:0] bo);
    case (sz) 2'd2: lanes = 4'b1111; 2'd1: lanes = bo[1] ? 4'b0011 : 4'b1100; default: lanes = 4'b1000 >> bo; endcase
  endfunction
  // (v50) ... and stwbrx / sthbrx: the bytes in the other order on the same lanes. Lane 3 has no new choice (the reverse's
  // byte is the byte store's), lanes 2 and 1 one, lane 0 two: one LUT a bit, as lane 3's three choices already are
  function automatic logic [31:0] sdal(input logic [31:0] v, input logic [1:0] sz, input logic rv);
`ifdef BRS_BREAK
    case (sz) 2'd2: sdal = rv ? {v[7:0], v[15:8], v[23:16], v[31:24]} : v; 2'd1: sdal = {v[15:0], v[15:0]}; default: sdal = {4{v[7:0]}}; endcase      // (planted: sthbrx not reversed)
`else
    case (sz) 2'd2: sdal = rv ? {v[7:0], v[15:8], v[23:16], v[31:24]} : v; 2'd1: sdal = rv ? {2{v[7:0], v[15:8]}} : {v[15:0], v[15:0]}; default: sdal = {4{v[7:0]}}; endcase
`endif
  endfunction
  always_ff @(posedge clk) begin
    // the lookup's own registers follow the arrays' address
    if (ram_en) begin
      lk_ea <= rp_on_q ? rpl_ea_q : ea; lk_eap <= rp_on_q ? rpl_ea_q[31:12] : ea[31:12]; lk_rp <= rp_q;
      if (TX) begin lk_uh <= uh_n; lk_ue <= enc4(uh_n); lk_any <= |uh_n; lk_wokr <= |(uh_n & du_w);
                    lk_real <= !msr_dr; lk_bat <= ba_n; lk_bn <= bn_n; lk_bm <= bh_n; lk_c2 <= c2_n;end
      else begin
      lk_uh <= rp_on_q ? uhr : uhx; lk_ue <= enc4(rp_on_q ? uhr : uhx); lk_any <= |(rp_on_q ? uhr : uhx); lk_pv <= rp_on_q ? |uhr : (|uhb && samepg) || (|uhy && upy_on); lk_wokr <= |((rp_on_q ? uhr : uhx) & du_w);
      end
      if (rp_q == 2'd1) begin lk_v <= wb_v && (wb.ld || wb.st || wb_scd); lk_ld <= wb.ld; lk_sz <= wb.sz; lk_bo <= wb_ea[1:0]; lk_sx <= wb.sx; {lk_b0, lk_b1, lk_hu, lk_hs} <= alsel(wb.sz, wb_ea[1:0], wb.sx, u_rv(wb));
`ifdef VERILATOR
                  lk_rv <= u_rv(wb);
`endif
      end
      else if (rp_q == 2'd2) begin lk_v <= m1_v && (m1.ld || m1.st || m1_scd); lk_ld <= m1.ld; lk_sz <= m1.sz; lk_bo <= m1_ea[1:0]; lk_sx <= m1.sx; {lk_b0, lk_b1, lk_hu, lk_hs} <= alsel(m1.sz, m1_ea[1:0], m1.sx, u_rv(m1));
`ifdef VERILATOR
                  lk_rv <= u_rv(m1);
`endif
      end
      else begin lk_v <= ex_live && (ex.ld || (ex.st && (ex_sok || TX))); lk_ld <= ex.ld; lk_sz <= ex.sz; lk_bo <= ea[1:0]; lk_sx <= ex.sx; {lk_b0, lk_b1, lk_hu, lk_hs} <= alsel(ex.sz, ea[1:0], ex.sx, u_rv(ex));
`ifdef VERILATOR
                  lk_rv <= u_rv(ex);
`endif
      end
      inj_m <= inj_miss; inj_e <= inj_exc; inj_w <= inj_pw;
      // a word of the line being filled that has not been written before this edge (by its set: any way)
      lk_nf <= dfl_act && ram_a[11:5] == dfl_set && !dfl_v[ram_a[4:2]];
    end
    // (TLBX) the fix path writes a micro-TLB entry at this edge (S_FIX's cycle, the hold down): the lookup of the uop
    // in M1 was made against the entry that is there now. If it names that entry it has no page from here on; it
    // leaves M2 as any uop with no page (its own DTLB read answers it). S_TC's writes are followed by the replay, which
    // reads M1's lookup again.
`ifndef DWK_BREAK
    if (TX && tx_wr && lk_any && lk_ue == du_vic) begin lk_any <= 1'b0; lk_uh <= '0; end      // (DWK_BREAK plants: not looked at)
`endif
    // the replay: WB's lookup again, its four words into WB's own copy; then the way; then the word
    // (v58) wb_dq4: WB's own writers chosen first (dq4_sl, below), M2's words last on the hold
`ifdef VERILATOR
`ifndef BRV_WB10
    if (!rst && sh_q[S_RDB] && alsel6(lk_sz, lk_bo, lk_sx) != wb_al) $fatal(1, "the replay's alignment differs from WB's uop's");
`endif
`endif
    if (sh_q[S_RDC] && !rl_bad) wb_hit <= rl_hit;
    if (tb_f) wb_hit <= t_hit4;      // (TLBX) a replay with no page, answered from its own DTLB read
    // (cpu-func, group F) into S_UC: a single access hits nothing; a write-through store keeps the way it hit (its line is
    // written as it leaves WB, not marked dirty: uc_wt)
    if (uc_go) wb_hit <= rl_ic ? 4'd0 : rl_hit;
    if (BUS && sh_q[S_RDC] && ma_on && ma_ph == 2'd2) wb_hit <= 4'd0;      // (the split writes no line: both were thrown out)
    if (rst) uc_wt <= 1'b0; else if (uc_go) uc_wt <= wb.st; else if (st_go) uc_wt <= 1'b0;
`ifdef VERILATOR
    // (PSM) checked, not assumed: the posted store writes the fill's way at the fill's first word, before or after that
    // word; no other store writes a word of the line being filled that is not in yet; nothing but a store is posted
    if (!rst && st_go && ps_pend && !(dfl_act ? (wb_ea[11:5] == dfl_set && wb_hit == (4'b0001 << dfl_way)) : 1'b1)) $fatal(1, "PSM: the posted store writes another line than the fill's");
    if (!rst && st_go && !ps_pend && dfl_act && wb_ea[11:5] == dfl_set && wb_hit[dfl_way] && !dfl_v[wb_ea[4:2]]) $fatal(1, "PSM: a store ahead of the fill's word that is not the posted one");
    if (!rst && ps_pend && !st_go && !(sh_q[S_FW] || sh_q[S_FIX] || sh_q[S_RUN] || sh_q[S_BRV])) $fatal(1, "PSM: the posted store left behind (state %0d)", st_q);
`endif
    // (v52) wb_res: its WB-side writers are chosen first into wb_sl (below); M2's value or wb_sl goes in last
    if (rst || (sh_q[S_FS] && !wbk_act) || sh_q[S_EI]) sl_v <= '0;
    else if (st_go) begin sl_v <= {sl_v[1:0], 1'b1}; sl_a <= {sl_a[1:0], wb_ea[11:2]}; sl_w <= {sl_w[1:0], wb_hit}; sl_l <= {sl_l[1:0], wb_lane}; sl_d <= {sl_d[1:0], wb_sd}; end
`ifdef VERILATOR
`ifndef FWB_BREAK
    if (!rst && sh_q[S_FW] && dfw_we && dfw_wb != (dfw_a[2:0] == wb_ea[4:2])) $fatal(1, "the fill word's flag differs from its address");
`endif
`endif
    if (sh_q[S_FW] && ((dfw_we && dfw_wb) || (PSM && wb_st))) begin wb_hit <= 4'b0001 << dfl_way; end      // (PSM: the posted store's way is the fill's)
`ifdef DQS_BREAK
    wb_dq4 <= dq4_sl; if (!rst && run_e) wb_dq4 <= dq4_mn; if (!rst && run_e && sh_q[S_RUN] && m2_v) wb_dq4[0] <= dq4_sl[0];      // (planted: way 0 kept on a move)
`else
    for (int k = 0; k < 4; k++)
      wb_dq4[k] <= (!rst && run_q4) ? dq4_mn[k] : sh_q[S_RDB] ? dq4_rd[k] : dq4_sf[k] ? dq4_fw : wb_dq4[k];      // (v61; v58's dq4_sl kept for the check)
`endif
`ifdef SSM_BREAK
    if (((sh_q[S_FS] && !wbk_act) || sh_q[S_EI]) && (!SSM || ms_same)) m2_ist <= 1'b1;      // (planted: a load behind a store kept though the log is emptied)
`else
    if (((sh_q[S_FS] && !wbk_act) || sh_q[S_EI]) && (!SSM || ms_same || m2_stl)) m2_ist <= 1'b1;   // (its lookup was made before the line changed)
`endif
    if (SSM && sh_q[S_FS] && !wbk_act) m2_vok <= 1'b0;      // (the victim's turn moves on: the tag kept from M1 is another way's)
    wb_res <= (!rst && run_wr) ? wb_mn : wb_sl;      // (v62) its own hold copy
    undo_q <= 1'b0;
    // the direction table: a conditional bc's outcome against the static rule, written a cycle later
    dd_v <= !rst && run_c && ex_live && ex.br && !ex.blr && !(ex.bo[4] && ex.bo[2]); dd_a <= ex.pc[9:0]; dd_old <= ex.dv; dd_dis <= taken != ex.sp;
    if (rst) begin msr_q <= MSR0; dlru <= '0; ilru <= '0; hid0_q <= HID0R; hid1_q <= '0; iabr_q <= '0; ear_q <= '0; end
    // (v36) DEC counts the ticks; passing zero is remembered until the decrementer's exception is taken (4.5.9)
    begin
      logic [31:0] dn;
      dn = dn_w;
      dec_q <= dn; int_q <= ext_int;
      if (!dec_q[31] && dn[31]) dec_pend <= 1'b1;
      if (rst) begin dec_q <= 32'hFFFF_FFFF; dec_pend <= 1'b0; int_q <= 1'b0; end
    end
    // (v60) ip_q: the next values of MSR[EE], int_q and dec_pend as the code below and above sets them
    begin
      logic ee_n, dp_n, in_n;
      in_n = !rst && ext_int;
      dp_n = rst ? 1'b0 : (!dec_q[31] && dn_w[31]) ? 1'b1 : dec_pend;
      if (!rst && run_e && !exc_q && irq_take && !int_q) dp_n = 1'b0;      // taken: the fault's entry clears it (the M2 -> WB block)
`ifdef IPQ_BREAK
      ee_n = rst ? 1'b0 : (exc_q && wb_x == 2'd1) ? 1'b0 : (exc_q && wb_x == 2'd3 && wb.msrw) ? wb_y[15] : msr_q[15];      // (planted: rfi's MSR[EE] not taken)
`elsif MEE_BREAK
      ee_n = rst ? 1'b0 : (exc_q && wb_x == 2'd1) ? 1'b0 : (exc_q && wb_x == 2'd2) ? srr1_q[15] : msr_q[15];      // (planted: mtmsr's MSR[EE] not taken)
`else
      ee_n = rst ? 1'b0 : (exc_q && wb_x == 2'd1) ? 1'b0 : (exc_q && wb_x == 2'd2) ? srr1_q[15] : (exc_q && wb_x == 2'd3 && wb.msrw) ? wb_y[15] : msr_q[15];
`endif
      ip_q <= ee_n && (in_n || dp_n);
    end
`ifndef LRU_BREAK
    if (cw_tld) dlru[cw_y[16:12]] <= !cw_way;
`endif
    if (cw_tli) ilru[cw_y[16:12]] <= !cw_way;
    if (rst) begin ex_v <= 1'b0; ex_vf <= 1'b0; m1_v <= 1'b0; m2_v <= 1'b0; wb_v <= 1'b0; redir_q <= 1'b0; exc_q <= 1'b0; exc_qf <= 1'b0; tgc_q <= 1'b0; tgc_f <= 1'b0; flq <= 1'b0; flq_c <= 1'b0; exm_q <= '0; flq_d <= 1'b0; pw_st <= 1'b0;
                   cr_q <= '0; ca_q <= 1'b0; lr_q <= '0; ctr_q <= '0; c_cr <= '0; c_ca <= 1'b0; c_lr <= '0; c_ctr <= '0;
                   so_q <= 1'b0; ov_q <= 1'b0; cnt_q <= '0; c_so <= 1'b0; c_ov <= 1'b0; c_cnt <= '0; res_s <= 1'b0; c_res <= 1'b0; e_sp <= '0; c_sp <= '0; end
    else begin
      redir_q <= 1'b0; exc_q <= 1'b0; exc_qf <= 1'b0; flq <= 1'b0; flq_c <= 1'b0; tgc_q <= 1'b0; tgc_f <= 1'b0;
`ifdef FLD_BREAK
      flq_d <= flq_d;      // (planted: the divider's flush copy not cleared)
`else
      flq_d <= 1'b0;
`endif
      if (run_b) begin
        // RR -> EX (not the uop issued in the cycle the load in M2 turns out wrong: it goes back to the queue)
        ex_v <= issue && !m2_ud; ex_vf <= issue && !m2_ud; undo_q <= issue && m2_ud;
        for (int f = 0; f < 8; f++) exm_q[f] <= issue && !m2_ud && h.mtc && h_fxm[7 - f];
        begin logic ext_h, clz_h; ext_h = h.sx && !h.ld && !h.slow && !h.rot && !h.sz[1]; clz_h = h.sx && !h.ld && !h.slow && !h.rot && h.sz[1];
`ifdef EXK_BREAK
          ex_kq <= {{16{ext_h}}, {8{ext_h}}}; ex_clzq <= {6{clz_h}};      // (planted: extsh's byte-1 gate as extsb's)
`else
          ex_kq <= {{16{ext_h}}, {8{ext_h && !h.sz[0]}}}; ex_clzq <= {6{clz_h}};
`endif
        end
        ex <= h; if (FP && h.fp && h.st) ex.frc <= fps_slot; op_x <= nx_x; op_y <= nx_y; op_s <= nx_s; op_xb <= nx_xb; op_yb <= nx_yb; op_xc <= nx_xc; op_yc <= nx_yc; op_xa <= nx_xa; op_ya <= nx_ya; op_xm <= nx_xm; op_ym <= nx_ym;      // (v58; v65 the fourth group)
  `ifdef MSX_BREAK
        sx_q <= nx_x[31]; sy_q <= nx_y[31];      // (planted: the halves' sign made for mulhwu too)
`else
        sx_q <= h.sz != 2'd2 && nx_xb[31]; sy_q <= h.sz != 2'd2 && nx_yb[31];      // (v54) the high halves' signs (v58: the rotator's copy)
`endif
        ex_mask <= h.rot ? h.imm : 32'd0; ex_tt <= h.tt; ex_gadd <= h.g_add;
        ex_sl <= !h.st ? 2'd0 : |(h.ds & s_l1) ? 2'd1 : |(h.ds & s_l2) ? 2'd2 : |(h.ds & s_l3) ? 2'd3 : 2'd0;
        ex_cin_q <= h.cin == 2'd1 || (h.cin == 2'd2 && (ca_fw ? sum[32] : ca_alt));
        ex_sca <= h.cin == 2'd2 && ex_live && (ex.slow || ex.rot) && ex.ca_we;      // (v47) sraw / srawi ahead: its CA from ca_q, in EX
        // (v43) BA's field and BB's bit from crn; the writer one ahead by kind: a field (all four bits) or a CR
        // logical's bit (that bit alone)
        ex_crf_q <= crfld(crr, h.bi[4:2]); exq_b <= crr[5'd31 - h.rb];
`ifdef CRLB_BREAK
        for (int j = 0; j < 4; j++) cfa[j] <= (ex_wf || ex_wb) && ex.crf == h.bi[4:2];      // (planted: a CR logical's bit as its field)
        cfb <= (ex_wf || ex_wb) && ex.crf == h.rb[4:2];
`else
        for (int j = 0; j < 4; j++) cfa[j] <= (ex_wf && ex.crf == h.bi[4:2]) || (ex_wb && ex.bo == {h.bi[4:2], 2'(3 - j)});
`ifdef CRL_FW_BREAK
        cfb <= 1'b0;                                                                        // (planted: BB's bit without the forward)
`else
        cfb <= (ex_wf && ex.crf == h.rb[4:2]) || (ex_wb && ex.bo == h.rb);
`endif
`endif
        // (v49) ... or a late CR0 written as this cycle ends (a multiply's record form in M2, a divide's in WB): the
        // reader issued now is the first behind it (it serializes)
`ifdef LCF_BREAK
        ex_cfw2 <= m1_v && m1.rc && h.bi[4:2] == 3'd0 && !ex_m0;                          // (planted: the late CR0 not forwarded)
        cfw2_b <= m1_v && m1.rc && h.rb[4:2] == 3'd0 && !ex_m0;
`else
        ex_cfw2 <= ((m1_v && m1.rc) || lcr_v) && h.bi[4:2] == 3'd0 && !ex_m0;
        cfw2_b <= ((m1_v && m1.rc) || lcr_v) && h.rb[4:2] == 3'd0 && !ex_m0;
`endif
        ex_c1 <= ex_live && ex.ctr_we ? y1_now : ex_live && ex_dec ? ctr2_now : ctr1_now;
      end
      if (run_c) begin
        // M1: a compare's field or a CR logical's bit (a stage after its result) and mtcrf in EX, as crn has them; a
        // record form's CR0 beside it (not over mtcrf in EX writing field 0: that is younger)
        cr_q <= crn;
        if (lcr_v && !exc_q) cr_q[31:28] <= lcr;           // (v49) the late CR0 (nothing younger writes CR: it serializes)
`ifdef M0_BREAK
        if (m1_v && m1.rc && !exc_q) cr_q[31:28] <= m1_rcs;                                 // (planted: CR0 over mtcrf in EX)
`else
        if (m1_v && m1.rc && !exc_q && !ex_m0) cr_q[31:28] <= m1_rcs;
`endif
        if (m1_v && m1.rc && !exc_q) crl2_q <= m1_rcs;
        else if (lcr_v && !exc_q) crl2_q <= lcr;           // (v49)
        // EX -> M1: the speculative special registers
        m1_v <= ex_live; m1 <= ex;
        // (cpu-func, group D) tw / twi: TO's five conditions on EX's compare copies (LT, GT signed; EQ; LT, GT unsigned)
`ifdef TWU_BREAK
        m1_trap <= ex.tr && ((ex.bo[4] && c_lt) || (ex.bo[3] && c_gt) || (ex.bo[2] && c_eq));      // (planted: tw's unsigned conditions left out)
`else
        m1_trap <= ex.tr && ((ex.bo[4] && c_lt) || (ex.bo[3] && c_gt) || (ex.bo[2] && c_eq) || (ex.bo[1] && op_xc < op_yc) || (ex.bo[0] && op_yc < op_xc));
`endif
`ifndef STF_BREAK
        m1.st <= ex.st && ex_sok;                  // (v50) a stwcx. without the reservation: no lookup, no store
`ifdef SCD_BREAK
        m1_scd <= 1'b0;      // (planted: a stwcx. without the reservation not translated)
`else
        m1_scd <= TX && ex.st && !ex_sok;         // (TLBX) ... its lookup is made, for the translation
`endif
`endif
        m1_rf <= ex_fast; m1_rr <= ROTF ? 32'd0 : rotv; m1_cz <= ROTF ? 6'd0 : clzv[5:0]; m1_ea <= ea; m1_sd <= (FP && ex.fp && ex.st) ? fp_sd : ex_sl == 2'd1 ? m2_val : ex_sl == 2'd3 ? m1_res : op_s; m1_sl2 <= ex_sl == 2'd2;
        m1_fx <= ex_sl == 2'd1 && m2_bad;          // the value taken is of a load whose lookup turns out not good: taken again from WB
        m1_shp <= sh_p; m1_shc <= op_yb[5:4]; m1_sgn <= ex_sf; m1_y <= op_yb;
        if (!MC3) begin m1_pll <= mk_a0 * mk_b0; m1_pmd <= mk_a1 * mk_b1 + mk_a2 * mk_b2; m1_phh <= mk_a3 * mk_b3; end      // (v51) the DSPs' output registers (v53: from the fabric copies)
        else begin      // (c3) the blocks' input registers
          mi_xl0 <= op_xm[15:0]; mi_xl2 <= op_xm[15:0]; mi_yl0 <= op_ym[15:0]; mi_yl1 <= op_ym[15:0];
          mi_xh1 <= {sx_q, op_xm[31:16]}; mi_xh3 <= {sx_q, op_xm[31:16]}; mi_yh2 <= {sy_q, op_ym[31:16]}; mi_yh3 <= {sy_q, op_ym[31:16]};
        end
        m1_crw <= ex.cmp || ex.crl; m1_crv <= ex_crv; m1_crf <= ex.crf; m1_cbm <= ex_cbm; m1_xw <= x_we; m1_xv <= xv_n; m1_dec <= ex_dec;
`ifndef XSO_BREAK
        if ((lxo_m || lxo_w) && !exc_q) begin so_q <= lxo[1]; ov_q <= lxo[0]; end      // (v49) the late OV (EX is empty: it serializes)
`endif
        if (ex_live) begin
          // (v61) crl_q's write below, its enable from registers
          if (u_lr(ex)) res_s <= 1'b1;               // (v50)
          if (ex_sc) res_s <= 1'b0;
          if (x_we) begin so_q <= xv_n[2]; ov_q <= xv_n[1]; ca_q <= xv_n[0]; end
          if (ex_mtx) cnt_q <= op_yb[6:0];
          if (ex.lr_we) lr_q <= op_yb;
          if (ex.ctr_we) ctr_q <= op_yb; else if (ex_dec) ctr_q <= ctr_q - 32'd1;
          e_sp <= e_sp + RSW'(ex.lk && !ex_rp) - RSW'(ex_rp && !ex.lk);      // (v74)
          // (v81) the redirect's address is loaded whenever EX is live, not behind the miss: it is read only in the cycle
          // after a miss, and EX is not live in that cycle (lr_q -> the compare with the stack's address -> the
          // address register's enable was -0.362 on eleven bits in probeG80 seed 4)
          if (ex_miss) begin redir_q <= 1'b1; flq <= 1'b1; flq_c <= 1'b1; flq_d <= 1'b1; end
`ifdef RTG_BREAK
          if (ex_miss && !ex_rp) begin      // (planted: a wrong return's address not loaded)
`else
          begin
`endif
                                 redir_tgt_q <= ex_pn ? ex.imm[31:2] : ex.blr ? (
`ifdef BCC_BREAK
              lr_q[31:2]
`else
              ex.bcc ? ctr_q[31:2] : lr_q[31:2]
`endif
              ) : ex.tgt; end   // (a mispredict goes where the prediction did not)
        end
      end
      if (run_d) begin
        // M1 -> M2
        // (v19) the uop behind a faulting one is dropped as it enters M2, so M2's "not good" needs no look at exc_q
`ifdef EXQ_BREAK
        m2_v <= m1_v && !exc_q; m2 <= m1; m2_ea <= m1_ea; msp_q <= spk(m1); m2_nx <= ~|ux1;
`else
        m2_v <= m1_v && !exc_q && !m2_fault && !m2_sync; m2 <= m1; m2_ea <= m1_ea; msp_q <= spk(m1); m2_nx <= ~|ux1;
        // (v84) the uop's own part of "M2 flushes", joined as it enters M2
        m2_k1 <= m1.xf || m1.sc || m1.ill || m1.il2 || m1.rfi || m1.msrw || m1.isy || m1_trap || (FP && m1.fp && !msr_q[13]);
        m2_ks <= m1.mmw == 2'd1 || (m1.spw && m1.sprn == 6'd37); m2_trap <= m1_trap;
        m2_km <= m1.ld || m1.st || m1_scd; m2_kn <= !m1.cont;      // (m1_scd: the bench's injected fault falls on a translated stwcx. too)
`ifdef MKU_BREAK
        m2_ku <= m1.mmw != 2'd0;      // (planted: an SPR write to the MMU not a sync)
`else
        m2_ku <= m1.mmw != 2'd0 || (m1.spw && (m1.sprn[4] || m1.sprn == 5'd8 || m1.sprn == 5'd9 || m1.sprn == 5'd12 || m1.sprn == 5'd13 || m1.sprn == 5'd15));
`endif
`endif
`ifdef PJL_BREAK
        m2_res <= m1.sprd ? spr_rx : m1_rv;      // (planted: the product's word left out of M2's register)
`else
        m2_res <= MC3 ? m2_oth : (m2_oth | m1_mw);
        if (MC3) begin m1_pll <= mk_a0 * mk_b0; m1_pmd <= mk_a1 * mk_b1 + mk_a2 * mk_b2; m1_phh <= mk_a3 * mk_b3; end      // (c3) the blocks' output registers, M1 -> M2      // (v54) the product's word joins last; a multiply reads no SPR (asserted), so v52's value

`endif
        m2_sd <= sdal(m1_fx ? wb_res : m1_sl2 ? m2_val : m1_sd, m1.sz, u_rv(m1)); m2_fx <= m1_sl2 && m2_bad; m2_lane <= lanes(m1.sz, m1_ea[1:0]);
        m2_crw <= m1_crw || m1.rc || m1.lrc; m2_crv <= m1.rc ? m1_rcv : m1_crv; m2_crf <= (m1.rc || m1.lrc) ? 3'd0 : m1_crf; m2_cbm <= (m1.rc || m1.lrc) ? 4'hF : m1_cbm;
        m2_xw <= m1_xw || m1.loe; m2_xv <= m1_xv; m2_dec <= m1_dec; m2_y <= (m1_moe && !MC3) ? m1_pp[63:32] : m1_y;
        if (!MC3) m2_o1 <= {&m1_pp[63:58], &m1_pp[57:52], &m1_pp[51:46], &m1_pp[45:40], &m1_pp[39:34], &m1_pp[33:31]};      // (v57)
        if (!MC3) m2_z1 <= {~|m1_pp[63:58], ~|m1_pp[57:52], ~|m1_pp[51:46], ~|m1_pp[45:40], ~|m1_pp[39:34], ~|m1_pp[33:31]};      // (v49) mullwo: the high word, for OV
        m2_word <= m1_pword; m2_h4 <= m1_h4;
`ifndef NOM2X
`ifdef M2X_BREAK
        m2_wx <= {m1_pword[31:8], m1_pword[7:0] & 8'h7F};      // (planted: the copy's bit 7 lost)
`else
        m2_wx <= m1_pword;      // (v89) the operand LUTs' copy
`endif
`endif m2_ph <= m1_h4[pw]; 
        m2_hwa <= m1_ha | {4{m1_scd}}; m2_hwb <= m1_hb | {4{m1_scd}}; m2_oka <= m1_ha[pw]; m2_okb <= m1_hb[pw];      // (v62) halves, the page-valid in M2
        m2_hx <= m1_hx; m2_xok <= m1_xok;
         m2_al <=
`ifdef BRV_WB10
                {lk_b0, lk_b1, lk_hu, lk_hs};
`else
                alsel6(lk_sz, lk_bo, lk_sx);
`endif m2_pv <= lk_pvm; m2_wok <= lk_wok; m2_pw <= pw;
        if (MFA) begin m2_vt <= tq_w[dvic_q]; m2_pa <= lk_pau; m2_wi <= lk_wi; m2_wg <= lk_wg; m2_vok <= 1'b1; end      // (v62) m2_dq4 below, on its own hold copy
        // (v50) group C into M2: the alignment exception in place of the lookup; dcbst, dcbf, dcbz, dcbi and icbi always to
        // WB's paths (the hold falls as for a replay); a touch tested as a store is (a way hits: nothing to do), and one of a
        // W / I / G page is nothing at all; byte 1's gate
`ifdef TWG_BREAK
        m2_alg <= m1_alg; m2_chk <= (lk_v && !m1_alg) || m1_ic;                                   // (planted: the touch rule off here too)
`else
        // (cpu-func) an FP access with MSR[FP] = 0 is FP unavailable whatever its lookup finds (603e table 4-3: priority 3,
        // ahead of the data access exceptions and the DTLB miss): its lookup is not acted on (FPU_BREAK plants the old form)
`ifdef FPU_BREAK
        m2_alg <= m1_alg; m2_chk <= (lk_v && !m1_alg && !(m1_tch && lk_pvm && lk_wg) && !(BUS && m1_tch && (h_noopti || !h_dce))) || m1_ic;
`else
        m2_alg <= m1_alg; m2_chk <= (lk_v && !m1_alg && !(FP && m1.fp && !msr_q[13]) && !(m1_tch && lk_pvm && lk_wg) && !(BUS && m1_tch && (h_noopti || !h_dce))) || m1_ic;
`endif
`endif
        m2_ld <= lk_ld; m2_ldp <= lk_ld && !m1_cb; m2_scd <= m1_scd;
        m2_ist <= (inj_m || lk_nf || m1_cbs || m1_ic || m1_unc || m1_ma) && !m1_scd; m2_ma <= m1_ma; m2_stl <= stl && lk_ld && !m1_cb; m2_exc <= inj_e && !m1_ic; 
`ifdef B1Z_BREAK
        m2_lb1 <= lk_ld;      // (planted: a byte load's byte 1 not zeroed)
        m2_wm <= {{24{lk_ld}}, {8{lk_ld}}};
`elsif WMK_BREAK
        m2_lb1 <= lk_ld && lk_sz != 2'd0;
        m2_wm <= {{16{lk_ld}}, {8{lk_ld && lk_sz != 2'd0}}, {8{lk_ld && lk_sz != 2'd0}}};      // (planted: byte 0's gate from byte 1's)
`else
        m2_lb1 <= lk_ld && lk_sz != 2'd0;
        m2_wm <= {{16{lk_ld}}, {8{lk_ld && lk_sz != 2'd0}}, {8{lk_ld}}};      // (v53) m2_val's gate, a register per bit
`endif
      end
      if (run_e) begin
        // M2 -> WB
`ifdef HSP_BREAK
        wb_v <= m2_v && !exc_q; wb <= m2; wsp_q <= spk(m2) ^ {1'b0, m2.spw && (m2.sprn == 6'd12 || m2.sprn == 6'd13), 3'd0};      // (planted: WB's SPR 13 bit from SPR 12)
`else
        wb_v <= m2_v && !exc_q; wb <= m2; wsp_q <= spk(m2);
`endif
`ifdef BWQ_BREAK
        bw_q <= (m2.spw && m2.sprn[4]) ? 16'd1 << {m2.sprn[3:1], 1'b0} : 16'd0;      // (planted: a BAT's upper half written as its lower)
`else
        bw_q <= (m2.spw && m2.sprn[4]) ? 16'd1 << m2.sprn[3:0] : 16'd0;
`endif
        wb_we <= m2.we && !m2_fault; wb_rd <= m2.rd; wb_ea <= m2_ea; ma4_q <= m2_ea[31:2] + 30'd1; wb_ma <= m2_ma && !m2_fault; wb_scd <= m2_scd;
`ifdef MA2_BREAK
        ma_2 <= 1'b0;                                                       // (planted: the split's second word never taken)
`else
        ma_2 <= (m2.sz == 2'd2 && m2_ea[1:0] != 2'd0) || (m2.sz == 2'd1 && m2_ea[1:0] == 2'd3);
`endif      // (v52) wb_res above
        wb_st <= m2.st && !m2_fault && m2_v && !exc_q && u_cb(m2) == 2'd0; wb_exc <= m2_fault; wb_excf <= m2_fault; wb_cause <= m2_cause;      // (v50) dcbz / dcbi write no data
`ifdef BRF_BREAK
        wb_hit <= hit; wb_sd <= m2_fx ? sdal(wb_res, m2.sz, 1'b0) : m2_sd;      // (planted: the retaken data of stwbrx / sthbrx not reversed)
`else
        wb_hit <= tx_f ? t_hit4 : hit; wb_sd <= (FP && m2.fp && m2.st && m2.frc) ? fps_wd : m2_fx ? sdal(wb_res, m2.sz, u_rv(m2)) : m2_sd;      // (c2) a slotted FP store's word
`endif
        wb_rw4 <= m2_dq4;   // (v21) the four ways' words as read; the hitting one is chosen in S_FM1, from registers
        wb_lane <= m2_lane;      // (v58) wb_dq4 above
        wb_crw <= m2_crw; wb_crv <= (!MC3 && m2_lm && m2.lrc) ? m2_lcr : m2_crv; wb_crf <= m2_crf; wb_cbm <= m2_cbm; wb_xw <= m2_xw;
        wb_xv <= (!MC3 && m2_lm && m2.loe) ? {m2_so, m2_ovm, m2_xv[0]} : m2_xv;
        // (c3) a multiply's flags for WB: the word's zero, mullwo's OV groups (bits 63..31 all ones / all zeros)
        wb_mz <= m2_mw == 32'd0;
        wb_o1 <= {&m1_pp[63:58], &m1_pp[57:52], &m1_pp[51:46], &m1_pp[45:40], &m1_pp[39:34], &m1_pp[33:31]};
        wb_z1 <= {~|m1_pp[63:58], ~|m1_pp[57:52], ~|m1_pp[51:46], ~|m1_pp[45:40], ~|m1_pp[39:34], ~|m1_pp[33:31]}; wb_dec <= m2_dec; wb_y <= m2_y;      // (v49) a multiply's late CR0 / OV into WB
        wb_sy <= m2_sync;
        if (m2_v && m2.xf) begin xk <= ix_key; xw <= ix_way; xv <= ix_vsid; xs34 <= ix_s34; end
        if (m2_fs && !exc_q) begin      // (v84) m2_fault || m2_sync, by its kept form
          exc_q <= 1'b1; exc_qf <= 1'b1; flq <= 1'b1; flq_c <= 1'b1; flq_d <= 1'b1; wb_x <= m2_fault ? 2'd1 : m2.rfi ? 2'd2 : 2'd3;
          // (v89) MSR[TGPR] after this flush, by the terms of MSR's write below: a TLB miss sets it, any other fault and
          // rfi clear it, mtmsr takes its register's bit, another sync keeps it
`ifdef TGR_BREAK
          tgc_q <= (m2_fault ? (m2_cause >= 4'd2 && m2_cause <= 4'd5) : m2.msrw ? m2_y[17] : msr_q[17]) != msr_q[17];      // (planted: rfi taken as keeping it)
          tgc_f <= (m2_fault ? (m2_cause >= 4'd2 && m2_cause <= 4'd5) : m2.msrw ? m2_y[17] : msr_q[17]) != msr_q[17];
`else
          tgc_q <= (m2_fault ? (m2_cause >= 4'd2 && m2_cause <= 4'd5) : m2.rfi ? 1'b0 : m2.msrw ? m2_y[17] : msr_q[17]) != msr_q[17];
          tgc_f <= (m2_fault ? (m2_cause >= 4'd2 && m2_cause <= 4'd5) : m2.rfi ? 1'b0 : m2.msrw ? m2_y[17] : msr_q[17]) != msr_q[17];
`endif
          exc_tgt_q <= m2_fault ? (vecw(m2_cause) | vip) : m2.rfi ? srr0_n[31:2] : m2.pc + 30'd1;
          if (m2_fault && irq_take && !int_q) dec_pend <= 1'b0;
        end
        // past WB: a store's address for one more cycle
        pw_st <= st_go; pw_ea <= wb_ea;
        // WB: the committed copies
        if (wb_v && !wb_exc) begin
          for (int f = 0; f < 8; f++) for (int j = 0; j < 4; j++) if (wb_crw && wb_crf == 3'(f) && wb_cbm[j]) c_cr[28 - 4 * f + j] <= (wb_ld && wb.lrc) ? wb_lcr[j] : wb_crv[j];      // (v43) a field, or a CR logical's bit
          if (wb.mtc) for (int k = 0; k < 8; k++) if (wb_fxm[7 - k]) c_cr[31 - 4 * k -: 4] <= wb_y[31 - 4 * k -: 4];
          if (wb_fw) c_cr[27:24] <= fpw_cr1;      // (cpu-func) an Rc = 1 FP arithmetic op's CR1, after its result
          if (wb_xw) begin c_so <= wb_xv[2]; c_ov <= wb_xv[1]; c_ca <= wb_xv[0]; end
          if (wb_ld && wb.loe) begin c_so <= c_so || wb_ov; c_ov <= wb_ov; end      // (v49) a divide's late OV (c3: a multiply's too)
          if (wb.mtx) c_cnt <= wb_y[6:0];
          if (u_lr(wb)) begin c_res <= 1'b1; rsv_set <= wb_ea[11:5]; end      // (v50) the reservation, committed (cpu-func: its set)
          if (u_sc(wb)) c_res <= 1'b0;
          if (wb.lr_we) c_lr <= wb_y;
          c_sp <= c_sp + RSW'(wb.lk && !(wb.blr && wb.pred)) - RSW'(wb.blr && wb.pred && !wb.lk);      // (v74)
          if (wb.ctr_we) c_ctr <= wb_y; else if (wb_dec) c_ctr <= c_ctr - 32'd1;
`ifdef MSYNC_BREAK
          if (wb.msrw) msr_q <= wb_y;
`endif
          if (wb.spw) begin
            unique case (wb.sprn)
              5'd0: srr0_q <= wb_y; 5'd1: srr1_q <= wb_y; 6'd32: dsisr_q <= wb_y; 6'd33: dar_q <= wb_y;
              5'd2, 5'd3, 5'd4, 5'd5: sprg_q[wb.sprn[1:0] ^ 2'd2] <= wb_y;
              5'd8: dmiss_q <= wb_y; 5'd9: dcmp_q <= wb_y; 5'd12: imiss_q <= wb_y; 5'd13: icmp_q <= wb_y;
              5'd14: begin rpa_q <= {wb_y[31:12], wb_y[7:3], wb_y[1:0]}; rpa_w <= wb_y & rpw_m; end 5'd15: sdr1_q <= wb_y;
              6'd37: hid0_q <= wb_y & ~32'h0000_0C00; 6'd38: hid1_q <= wb_y; 6'd39: iabr_q <= wb_y; 6'd40: ear_q <= wb_y;      // (cpu-func)
              default: ;
            endcase
          end
        end
      end
      // (v25) the page translation ends in an exception: the uop in WB (held) becomes it, and the flush follows as for
      // a fault found in M2
      // (v50) ... or dcbz to a W or I page found there: the alignment exception, the same way
      if (ft_q || fa_q) begin exc_q <= 1'b1; exc_qf <= 1'b1; flq <= 1'b1; flq_c <= 1'b1; flq_d <= 1'b1; wb_exc <= 1'b1; wb_excf <= 1'b1; wb_we <= 1'b0; wb_st <= 1'b0;
        tgc_q <= (!fa_q && {1'b0, t_cq} >= 4'd2 && {1'b0, t_cq} <= 4'd5) != msr_q[17];      // (v89) as MSR's write: x_tm
        tgc_f <= (!fa_q && {1'b0, t_cq} >= 4'd2 && {1'b0, t_cq} <= 4'd5) != msr_q[17];
                                    wb_cause <= fa_q ? 4'd11 : {1'b0, t_cq}; wb_x <= 2'd1;      // (v58) from ft_q / fa_q
        exc_tgt_q <= vecw(fa_q ? 4'd11 : {1'b0, t_cq}) | vip; xd_t <= msr_dr && !v_bany && v_sr31;
        // (v33) SRR1's KEY and WAY (the replacement order's, or for a store to C = 0 the way that hit) and DCMP's VSID
`ifdef S1_BREAK
        xk <= v_key; xw <= dlru[wb_ea[16:12]];
`else
        xk <= v_key; xw <= (v_hit && (wb.st || wb_scd)) ? v_hw : dlru[wb_ea[16:12]];      // (v56) SRR1[KEY]: Ks or Kp by MSR[PR] (603e table 4-17)
`endif
        xv <= v_vsid; end
      // a fault: everything younger is dropped and the speculative registers go back to the committed ones
      if (exc_q) begin
        // (v30) the entry: SRR0, SRR1, MSR's IR / DR / EE / PR / RI cleared; rfi: MSR from SRR1; mtmsr: from the register
        unique case (wb_x)
          // (v33) as the part: SRR1[16-31] MSR's kept bits; a TLB miss adds CR0, KEY, I, WAY, store (table 4-17), sets
          // TGPR and loads the miss registers (tables 5-9, 5-11); the bits an exception clears (table 4-8)
          2'd1: begin
            srr0_q <= {wb.pc + 30'(wb_cause == 4'd7), 2'b00};                       // (v36) sc: the next instruction
            srr1_q <= (msr_q & 32'h0000_FF73) | (x_tm ? {c_cr[31:28], 8'd0, xk, wb_cause == 4'd5, xw, wb_cause == 4'd3 || wb_cause == 4'd4, 16'd0} : 32'd0)
                      | (wb_cause == 4'd8 ? (wb.tr ? 32'h0002_0000 : u_pv(wb) ? 32'h0004_0000 : 32'h0008_0000) : 32'd0)
`ifdef ISB_BREAK
                      | (wb_cause == 4'd6 ? {3'd0, xs34[1], 28'd0} : 32'd0);      // (planted: the ISI's SRR1[4] left out)
`else
                      | (wb_cause == 4'd6 ? {3'd0, xs34, 27'd0} : 32'd0);      // (v56) the ISI's SRR1[3] / SRR1[4] (PEM table 6-10)
`endif      //       the program exception's "illegal" bit; (v50) dcbi's "privileged" 
            if (wb_cause == 4'd1) begin dsisr_q <= {4'd0, !xd_t, xd_t, wb.st || wb_scd, 25'd0}; dar_q <= dar_x; end      //       DSI (table 4-11): protection / direct-store, store
            // (v50) alignment (4.5.6, table 4-14; today's m_alg): DSISR[15-21] from the form's bits, [22-26] rD / rS, [27-31] rA;
            // DAR the EA, for lmw / stmw EA + 4 (today's core, citing 4.5.6.2)
`ifdef DSR_BREAK
            if (wb_cause == 4'd11) begin dsisr_q <= {15'd0, algc(wb), wb_rd, wb.bi}; dar_q <= wb_ea; end      // (planted: lmw / stmw's DAR without the + 4)
`else
            // (rD / rS is wb_rd, rA the decode's bi, which is the word's bits 20:16 on these uops: no field carried for it)
            if (wb_cause == 4'd11) begin dsisr_q <= {15'd0, algc(wb), wb_rd, wb.bi}; dar_q <= dar_x; end
`endif
            msr_q  <= (msr_q & ~32'h0006_EF33) | (x_tm ? 32'h0002_0000 : 32'd0);
            if (x_tm && wb_cause == 4'd5) begin imiss_q <= {wb.pc, 2'b00}; icmp_q <= {1'b1, xv, 1'b0, wb.pc[25:20]}; last_i_q <= 1'b1; end
            else if (x_tm) begin dmiss_q <= wb_ea; dcmp_q <= {1'b1, xv, 1'b0, wb_ea[27:22]}; last_i_q <= 1'b0; end
          end
          2'd2: msr_q <= (srr1_q & 32'h0000_FF73) | (msr_q & 32'h0001_0000);
          2'd3: if (wb.msrw) msr_q <= wb_y;
          default: ;
        endcase
        ex_v <= 1'b0; ex_vf <= 1'b0; m1_v <= 1'b0; m2_v <= 1'b0; exm_q <= '0;
        cr_q <= c_cr; ca_q <= c_ca; lr_q <= c_lr; ctr_q <= c_ctr; so_q <= c_so; ov_q <= c_ov; cnt_q <= c_cnt; e_sp <= c_sp;
`ifndef RSF_BREAK
        res_s <= c_res;                                  // (v50)
`endif
`ifdef EXM_BREAK
      end else if (redir_q) begin ex_v <= 1'b0; ex_vf <= 1'b0; end      // (planted: EX's mtcrf fields not cleared on the redirect)
`else
      end else if (redir_q) begin ex_v <= 1'b0; ex_vf <= 1'b0; exm_q <= '0; end
`endif
      // (cpu-func, group F) a snooped write to the reservation's line clears it (603e 2.3.6.1; today's res_kill). The line is
      // known here by its set only (the page is not carried to WB): a write to another page's line in that set clears it
      // too, which the architecture allows (a reservation may be lost for other reasons) and today's core does not do
      if (BUS && sn_st == 3'd0 && sn_req && sn_inv && h_dce && sn_addr[11:5] == rsv_set) begin c_res <= 1'b0; res_s <= 1'b0; end
      // (cpu-func) the same CR1 into the speculative CR (nothing younger was issued: it serializes)
      if (run_e && wb_v && !wb_exc && wb_fw) cr_q[27:24] <= fpw_cr1;
    end
  end
`ifdef VERILATOR
  // (v47) the cases the new pieces are for, counted; totals at the end (COV47). The ones marked "changed" count only
  // where the piece changes the value read (a loop repeating one value proves nothing)
  int cov47[12];
  wire        m1_clz = m1_v && m1.sx && !m1.ld && !m1.slow && m1.sz[1];
  wire        m1_zr = m1_res == 32'd0;
  wire [3:0]  m1_rcx = {m1_res[31], !m1_res[31] && !m1_zr, m1_zr, so_q};
  wire [11:0] c47 = {issue && qm_ne && h.rc && h.slow && crrd(x1),                                                      // 11 a CR0 reader held behind a late record form
                     issue && h.slow && !h.ub,                                                                          // 10 srawi, its amount from the head's term
                     run_c && m1_v && m1.rc && m1.slow,                                                                 // 9 a late record form in M1
                     issue && h.rot && h.ub && h.db != 4'd0 && fs_y[4] == 1'b0,                                         // 8 rlwnm, its amount from a producer in flight
                     issue && ((ROTF && ex_live && ex_clz && (fx_x || fx_y || fx_s)) || (m1_clz && (fs_x[1] || fs_y[1] || fs_s[1]))),   // 7 cntlzw's result taken by the uop behind
                     issue && ex_live && ex_ext && lge != lgc && (fx_x || fx_y || fx_s),                                // 6 an extend's result from EX, the sign changing it
                     run_c && ex_live && ex.slow && ex.sx && op_yb[5] && op_xb[31],                                     // 5 sraw by 32 or more of a negative value
                     run_c && ex_live && ex.slow && ex.ca_we && sra_ca,                                                 // 4 sraw / srawi setting CA
                     run_c && ex_live && ex_sca && ca_q != ex_cin_q,                                                    // 3 a carry reader behind sraw / srawi, the carry changed
                     run_d && m1_v && m1.sprd && m1.sprn == 6'd35 && m2_v && m2.rc && m2.slow && m2_res != 32'd0,       // 2 mfcr right behind a late record form (its CR0 not EQ)
                     issue && m1_v && m1.rc && m1.slow && crrd(h) && m1_rcv != m1_rcx,                                  // 1 a CR0 reader issued behind a late record form in M1, changed
                     run_c && m1_v && m1.rc && m1.slow && m1_rcv != m1_rcx};                                            // 0 a late record form's CR0 not what M1's register gives
  always_ff @(posedge clk) if (!rst) for (int k = 0; k < 12; k++) if (c47[k]) cov47[k] <= cov47[k] + 1;
  final $display("COV47 %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d", cov47[0], cov47[1], cov47[2], cov47[3], cov47[4], cov47[5], cov47[6], cov47[7], cov47[8], cov47[9], cov47[10], cov47[11]);
`endif
`ifdef VERILATOR
  // (v49) the cases multiply and divide's pieces are for, counted (COV49); "changed" where the piece changes the value
  int cov49[18];
  wire [17:0] c49 = {issue && wb_v && wb_ld && dv_spec && lxo_w,                                                         // 17 an SO reader issued as a divide's OV is written
                     issue && wb_v && wb_ld && (fs_x[3] || fs_y[3] || fs_s[3]),                                        // 16 a quotient taken from WB as the divide leaves
                     issue && h_v && s_ser,                                                                            // 15 a uop issued right as a serializer becomes ready
                     run_c && ex_v && flush && ex.md == 2'd2,                                                          // 14 a divide in EX in a flush's cycle (not started)
                     dv_st && dv_busy,                                                                                 // 13 a divide started over a killed one's divider
                     sh_q[S_RUN] && m2_dw && m1_v,                                                                   // 12 a divide waits with a younger uop in M1 (issued ahead)
                     (lxo_m || lxo_w) && run_c && lxo[0],                                                              // 11 a late OV set
                     issue && lcr_v && crrd(h) && lcr != cr_q[31:28],                                                  // 10 a CR0 reader issued as a late CR0 is written, changed
                     issue && lcr_w && crrd(h),                                                                        // 9 ... a divide's (from WB)
                     undo_q && ex.md == 2'd2,                                                                          // 8 a divide issued and taken back by one that waits
                     h_v && h.md == 2'd2 && !issue && run_a && (ex_dv || m1_dv),                                       // 7 a divide held behind a divide in EX / M1
                     exc_q && ((m1_v && m1.md == 2'd1) || (m2_v && m2_lm)),                                           // 6 a multiply killed in flight
                     (exc_q && ((m1_v && m1.md == 2'd2) || (m2_v && m2_dv))) || (run_e && m2_v && m2_dv && irq_take), // 5 a divide killed in flight
                     sh_q[S_RUN] && run_e && m2_v && m2_dv && !irq_take && !dv_busy,                                  // 4 a divide in M2 with its quotient made already
                     sh_q[S_RUN] && run_e && m2_v && m2_dv && !irq_take && dv_busy && dv_now,                         // 3 a divide's quotient made in its M2 cycle (special)
                     sh_q[S_RUN] && m2_dw,                                                                           // 2 a divide waits (S_DIV)
                     (run_c && ex_live && ex.st && ex_sl == 2'd1 && m2_v && m2_lm) || (run_d && m1_v && m1.st && m1_sl2 && m2_v && m2_lm),   // 1 a store's data from a multiply in M2, late
                     issue && m2_v && m2_lm && (fl_x || fl_y || fl_s)};                                                // 0 a multiply's product taken from M2
  always_ff @(posedge clk) if (!rst) for (int k = 0; k < 18; k++) if (c49[k]) cov49[k] <= cov49[k] + 1;
  final $display("COV49 %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d", cov49[0], cov49[1], cov49[2], cov49[3], cov49[4], cov49[5], cov49[6], cov49[7],
                 cov49[8], cov49[9], cov49[10], cov49[11], cov49[12], cov49[13], cov49[14], cov49[15], cov49[16], cov49[17]);
`endif
`ifdef VERILATOR
  // (v50) the cases group C's pieces are for, counted (COV50); "changed" where the piece changes the value
  int cov50[24];
  wire        ex_ldr = ex_live && u_lr(ex);
  wire [23:0] c50 = {run_e && wb_v && u_pv(wb),                                                                       // 23 dcbi in user mode leaving WB (the privileged program exception)
                     exc_q && res_s != c_res,                                                                         // 22 the reservation restored by a flush, changed
                     sh_q[S_IC] && f2_fill,                                                                         // 21 icbi's write waiting for a fill's
                     (sh_q[S_IC] && !f2_fill) || (sh_q[S_ICX] && ic_blk),                                         // 20 icbi's write
                     sh_q[S_TC] && t_fq && wb_tch,                                                             // 19 a touch whose translation faults: nothing
                     (run_d && m1_v && m1_tch && lk_v && lk_pvm && lk_wg) || (sh_q[S_RDC] && !rl_ist && rl_pv && wb_tch && rl_wg && rl_hit == 4'd0),   // 18 a touch of W / I / G (a miss): nothing
                     sh_q[S_FS] && !wbk_act && wb_tch,                                                               // 17 a touch's fill
                     sh_q[S_EC] && ev_k == 2'd2 && vt_q != INVT && dty_q,                                      // 16 dcbi of a modified line: discarded
                     sh_q[S_EC] && ev_k == 2'd1 && vt_q != INVT && dty_q,                                      // 15 dcbst of a modified line
                     sh_q[S_EC] && ev_k == 2'd0 && ev_m && wb_ev && vt_q != INVT && dty_q,                     // 14 dcbf of a modified line
                     sh_q[S_FB] && !dfl_act && wb_dz && !zh_q && vt_q != INVT && dty_q,                         // 13 dcbz casting a modified victim out
                     sh_q[S_FS] && !wbk_act && wb_dz && !zh_q,                                                       // 12 dcbz allocating its line
                     sh_q[S_FS] && !wbk_act && wb_dz && zh_q,                                                        // 11 dcbz of a resident line
                     exc_q && wb_x == 2'd1 && wb_cause == 4'd11 && wb_dz,                                             // 10 alignment: dcbz to W / I
                     exc_q && wb_x == 2'd1 && wb_cause == 4'd11 && wb.crk[1],                                         // 9 alignment: lmw / stmw
                     exc_q && wb_x == 2'd1 && wb_cause == 4'd11 && (u_lr(wb) || u_sc(wb)),                            // 8 alignment: lwarx / stwcx.
                     issue && ex_live && ex_sc && crrd(h),                                                            // 7 a CR0 reader issued right behind stwcx.
                     run_c && ex_live && ex_sc && !res_s,                                                             // 6 stwcx. without the reservation
                     run_c && ex_live && ex_sc && res_s && !c_res,                                                    // 5 stwcx. with the reservation of an lwarx still in flight
                     issue && ex_ldr && h.cmp && u_sc(h),                                                             // 4 stwcx. issued right behind lwarx
                     (run_e && m2_v && m2_fx && u_rv(m2)) || (run_d && m1_v && m1_sl2 && u_rv(m1)) || (run_c && ex_live && ex.st && ex_sl != 2'd0 && u_rv(ex)),   // 3 a byte-reversed store's data taken late
                     (sh_q[S_FM2] || sh_q[S_FIX]) && wb.ld && u_rv(wb),                                           // 2 a byte-reversed load through WB's paths
                     issue && m2_v && m2.ld && u_rv(m2) && (fl_x || fl_y || fl_s),                                    // 1 a byte-reversed load's value taken from M2
                     run_d && m1_v && m1.ld && m1.sz == 2'd0 && m1_pword[15:8] != 8'd0};                              // 0 a byte load's byte 1 not zero in M1 (zeroed by M2's gate)
  always_ff @(posedge clk) if (!rst) for (int k = 0; k < 24; k++) if (c50[k]) cov50[k] <= cov50[k] + 1;
  final begin $write("COV50"); for (int k = 0; k < 24; k++) $write(" %0d", cov50[k]); $write("\n"); end
  // (v50) icbi: two edges after its write is taken, the four tags of its set are invalid (read from the arrays)
  // (v73) ... of both its sets: the first write's (eighth bit 0) and the second's (eighth bit 1), each two edges after it is taken
  logic       icc1, icc2, icd1, icd2, icd3; logic [6:0] icc_s1, icc_s2; logic [7:0] icd_s; int icw2 = 0; logic [2:0] icow = 0; logic [6:0] ico_s;
  final $display("COV73 icbi second-set writes %0d", icw2);
  always_ff @(posedge clk) begin
    icc1 <= !rst && ((sh_q[S_IC] && !f2_fill) || (sh_q[S_ICX] && ic_blk)); icc_s1 <= wb_ea[11:5]; icc2 <= icc1; icc_s2 <= icc_s1;
    if (icc2 && (g_iw[0].itm[{1'b0, icc_s2}] != INVT || g_iw[1].itm[{1'b0, icc_s2}] != INVT || g_iw[2].itm[{1'b0, icc_s2}] != INVT || g_iw[3].itm[{1'b0, icc_s2}] != INVT))
      $fatal(1, "icbi left a valid tag in its set %0d", icc_s2);
    // the second set, and every icbi write: the edge after a write of all four ways (tw_all) the four tags of that set
    // are invalid, read from the arrays; and the second write is never more than two cycles behind the first (a fill
    // may take the port for one cycle and none can start in the next)
    icd1 <= !rst && tw_we && tw_all; icd_s <= tw_set; icd2 <= !rst && icc1; icd3 <= icd2;
    if (!rst && icd1 && (g_iw[0].itm[icd_s] != INVT || g_iw[1].itm[icd_s] != INVT || g_iw[2].itm[icd_s] != INVT || g_iw[3].itm[icd_s] != INVT))
      $fatal(1, "icbi's write left a valid tag in set %0d", icd_s);
    if (!rst && icd1 && icd_s[7]) icw2 <= icw2 + 1;
    // owed: a first-set write (icc1, the cycle after it) owes a write of all four ways of the same set with the top
    // bit set; it must arrive within three cycles (a fill may hold the port for one), whatever ic2_q says
    if (rst) icow <= 0;
    else if (tw_we && tw_all && tw_set[7] && (icc1 || icow != 0) && tw_set[6:0] == (icc1 ? icc_s1 : ico_s)) icow <= 0;
    else if (icc1) begin icow <= 1; ico_s <= icc_s1; end
    else if (icow != 0) icow <= icow + 1;
    if (!rst && icow == 3) $fatal(1, "icbi's second set %0d still unwritten three cycles after its first", ico_s);
  end
  // (v50) a touch of a W / I / G page never fills (today's touch rule; it is not visible to the program)
  always_ff @(posedge clk) if (!rst && sh_q[S_FS] && !wbk_act && wb_tch && rl_wg) $fatal(1, "a touch of a W / I / G page started a fill");
  // (v50) for the bench: as a dcbi decides on its line, the line as memory has it (the backing memory, or a cast-out buffer
  // holding it): what the program reads after a dcbi, the cache's copy discarded
  logic [31:0] dbg_ci_w [0:7] /*verilator public_flat_rd*/;
  logic        dbg_ci /*verilator public_flat_rd*/;
  logic [31:0] dbg_ci_pa /*verilator public_flat_rd*/;
  logic        dbg_ci_cb /*verilator public_flat_rd*/;
  always_ff @(posedge clk) begin
    dbg_ci <= 1'b0;
    if (!rst && sh_q[S_RDC] && wb.st && wb_cbk == 2'd2 && !rl_ist && rl_pv && rl_wok) begin
      dbg_ci <= 1'b1;
      for (int k = 0; k < 8; k++) begin
        dbg_ci_w[k] <= dbm[{lpa_q[1:0], wb_ea[11:5], 3'(k)}];
        for (int c = 0; c < 2; c++) if (cb_v[c] && cb_pa[c] == lpa_q && cb_set[c] == wb_ea[11:5]) dbg_ci_w[k] <= cbm[{1'(c), 3'(k)}];
        // (cpu-func) BUS: memory is the bench's; it reads the line there unless a buffer holds it
        dbg_ci_pa <= {lpa_q, wb_ea[11:5], 5'd0};
        dbg_ci_cb <= (cb_v[0] && cb_pa[0] == lpa_q && cb_set[0] == wb_ea[11:5]) || (cb_v[1] && cb_pa[1] == lpa_q && cb_set[1] == wb_ea[11:5]);
      end
    end
  end
`endif
`ifdef DBG50
  int dcyc; always_ff @(posedge clk) dcyc <= rst ? 0 : dcyc + 1;
  always_ff @(posedge clk) if (dcyc > 235000 && dcyc < 237200) begin
    if (!sh_q[S_RUN] || (wb_v && wb_ea[11:5] == 7'h12)) $display("D %0d st %0d wb pc %08X ea %08X v %b st %b hit %b run %b", dcyc, st_q, {wb.pc, 2'b00}, wb_ea, wb_v, wb_st, wb_hit, run_e);
    if (dfw_we && dfw_a[9:3] == 7'h12) $display("D %0d fillword way %0d a %03X d %08X stgo %b", dcyc, dfw_way, dfw_a, dfw_d, st_go);
    if (dtw_we && dtw_set == 7'h12) $display("D %0d tag way %0d <= %05X", dcyc, dtw_way, dtw_d);
    if (st_go && wb_ea[11:5] == 7'h12) $display("D %0d store way %b a %03X d %08X lanes %b", dcyc, wb_hit, wb_ea[11:2], wb_sd, wb_lane);
    if (wbk_we && wbk_a[9:3] == 7'h12) $display("D %0d writeback a %03X d %08X", dcyc, wbk_a, wbk_d);
    if (ddw_we && ddw_set == 7'h12) $display("D %0d dirty way %0d <= %b", dcyc, ddw_way, ddw_d);
  end
`endif
  // (cpu-func, group D / F) HID0's flash invalidates: pulses as the mtspr commits (the bits read 0); the time base; the
  // BATs' and segment registers' copies for the reads
  wire hid_w = run_e && wb_v && !wb_exc && wb.spw && wb.sprn == 6'd37;
  assign icfi_go = BUS && hid_w && wb_y[11];
  assign dcfi_go = BUS && hid_w && wb_y[10];
  always_ff @(posedge clk) begin
    if (rst) tb_q <= 64'd0;
    else if (run_e && wb_v && !wb_exc && wb.spw && wb.sprn == 6'd41) tb_q[31:0] <= wb_y;
    else if (run_e && wb_v && !wb_exc && wb.spw && wb.sprn == 6'd42) tb_q[63:32] <= wb_y;
    else if (tb_tick) tb_q <= tb_q + 64'd1;
    if (cw_bat) batm[cw_bn] <= cw_y;
    if (cw_sr) rsr[cw_srn] <= cw_y;
  end
  assign dm_wdata = (BUS && sh_q[S_UC] && uc_rq) ? (ma_on ? (uc_k ? ma_sd[31:0] : ma_sd[63:32]) : wb_sd) : cbm[{wbk_b, wbk_k[2:0]}];      // (S_UC waits for a write-back to end before its own request)      // (cpu-func) the cast-out's next beat (the MLAB read as it stands)
`ifdef SNDBG
  always_ff @(posedge clk) if (!rst && (sn_st != 0 || sn_req)) begin
    if (sh_q[S_EB] && sn_ev) $display("SN %0t EB set %0d tags %05X %05X %05X %05X page %05X", $time, co_set, tq_w[0], tq_w[1], tq_w[2], tq_w[3], sn_addr[31:12]);
    if (sh_q[S_EC] && sn_ev) $display("SN %0t EC vt %05X way %0d dty %b evk %0d", $time, vt_q, co_way, dty_q, ev_k);
    if (sn_ack) $display("SN %0t ACK", $time);
  end
`endif
`ifdef VERILATOR
  // (cpu-func) integer accesses not aligned to their size (group F's misaligned split, not built): counted, the first few shown
  int ma_n = 0;
  always_ff @(posedge clk) if (!rst && run_d && m1_v && (m1.ld || m1.st) && !m1.fp && u_cb(m1) == 2'd0 &&
                               !m1.crk[1] && !m1.srn[1] && ((m1.sz == 2'd2 && m1_ea[1:0] != 2'd0) || (m1.sz == 2'd1 && m1_ea[0]))) begin
    ma_n <= ma_n + 1; if (ma_n < 8) $display("MISALIGNED %0s pc %08X ea %08X size %0d", m1.ld ? "load" : "store", {m1.pc, 2'b00}, m1_ea, m1.sz);
  end
  final $display("COVMA integer accesses not aligned %0d", ma_n);
`endif
`ifdef SCDBG
  int sc_c = 0;
  always_ff @(posedge clk) begin sc_c <= rst ? 0 : sc_c + 1;
    if (m2_v && m2_scd && {m2.pc, 2'b00} == `SCDBG) $display("SC %0d st %0s run %b pv %b wok %b chk %b exc %b bad %b ist %b np %b txt %b xm2 %b xc2 %b fault %b bany %b ea %08X dr %b", sc_c, st_q.name(), run_d, m2_pv, m2_wok, m2_chk, m2_exc, m2_bad, m2_ist, m2_np, tx_t, x_m2, x_c2, t_fault_c, u_bany, m2_ea, msr_dr);
    if (wb_v && wb_scd && {wb.pc, 2'b00} == `SCDBG) $display("SCW %0d st %0s rl_pv %b rl_wok %b rl_ist %b fault %b tfq %b ftq %b", sc_c, st_q.name(), rl_pv, rl_wok, rl_ist, t_fault_c, t_fq, ft_q);
  end
`endif
`ifdef STDBG
  // (cpu-func) cycle by cycle from cycle STDBG for 60 cycles: the state, the hold, the head, each stage's pc
  int sd_c = 0;
  always_ff @(posedge clk) begin sd_c <= rst ? 0 : sd_c + 1;
    if (sd_c >= `STDBG && sd_c < `STDBG + 60)
      $display("SD %0d %-5s run %b iss %b hv %b hz %b fz %b fl %b | h %08X ex %b%08X m1 %b%08X m2 %b%08X wb %b%08X msr %04X",
               sd_c, st_q.name(), run_a, issue, h_v, hz_q, fz, flush, {h.pc, 2'b00}, ex_v, {ex.pc, 2'b00}, m1_v, {m1.pc, 2'b00},
               m2_v, {m2.pc, 2'b00}, wb_v, {wb.pc, 2'b00}, msr_q[15:0]);
  end
`endif
`ifdef PROF
  // (cpu-func) where the cycles go, for the replay against today's core. Each cycle one bucket:
  //   0 issue; 1-31 the WB slow paths, by what started them (pf_sc below); 32 the hold in S_RUN; 33-35 RR's head empty
  //   (33 an I fill streaming, 34 within four cycles of a flush or redirect, 35 other); 36-47 the head's hazard by its
  //   cause (pf_hz below); 48-60 the FP issue's hazard (cf_fpx fzr + 48); 61 a flush; 62 the drain; 63 other.
  // Printed every 2^22 cycles, cumulative.
  longint pf_c [0:63];
  longint pf_n = 0;
  logic [5:0] pf_b /*verilator public_flat_rd*/;      // the last cycle's bucket, for the replay driver (a cycle late)
  // events (not cycles): 0 walks in real mode, 1 walks translated, 2 walks that fault, 3 page-guess replays, 4 wrong ways
  // (a hit in another way), 5 D misses, 6 exceptions taken (wb_x 1), 7 rfi, 8 walks answered by a BAT, 9 walks for a store,
  // 10 walks whose page a micro-TLB entry already has (a store the entry does not allow), 11 (TLBX) micro-TLB misses
  // answered in the fix cycle. With TLBX 0 is nothing, 1 every outcome made (leaving M2 or after a replay), 3 the uops
  // with no page whose lookup was not their own (a replay first)
  longint pf_ev [0:11];
  initial for (int k = 0; k < 12; k++) pf_ev[k] = 0;
  initial for (int k = 0; k < 64; k++) pf_c[k] = 0;
  // the slow path's cause, taken as it starts: 1 a micro-TLB refill (the walk, no fault), 2 a DTLB miss (the walk, the
  // exception), 3 no page in M1 but the replay finds it (the base register's page guess), 4 a D miss, 5 a wrong
  // predicted way, 6 the store log's merge, 7 the line being filled, 8 a cast-out buffer's line, 9 a cache op (icbi /
  // dcb*), 10 an inhibited / write-through access, 11 the misaligned split, 12 M2's lookup made stale (another ist), 13 a
  // divide, 14 an FP Rc = 1 op, 15 the snoop, 16 a fault / sync to S_FIX (exception, rfi, mtmsr, ...), 17 an icache op
  // (S_IC), 18 other
  logic [4:0] pf_cs, pf_cn;
  logic [5:0] pf_im, pf_imq;      // M1's ist causes registered into M2: {lk_nf, m1_cbs, m1_ic, m1_unc, m1_ma, late}
  logic       pf_walk, pf_fl;
  int         pf_rd;              // cycles since the last flush or redirect
  always_ff @(posedge clk) begin
    if (run_d) pf_im <= {inj_m || lk_nf, m1_cbs, m1_ic, m1_unc, m1_ma, 1'b0};
    if (((sh_q[S_FS] && !wbk_act) || sh_q[S_EI]) && (!SSM || ms_same || m2_stl)) pf_im[0] <= 1'b1;
  end
  always_comb begin
    pf_cn = 5'd18;
    if (ev_go && !m2_bad && !m2_dw) pf_cn = 5'd15;
    else if (m2_dw) pf_cn = m2_fw ? 5'd14 : 5'd13;
    else if (u_ic(m2)) pf_cn = 5'd17;
    else if (m2_ist) pf_cn = pf_im[5] ? 5'd7 : pf_im[4] ? 5'd8 : pf_im[3] ? 5'd9 : pf_im[1] ? 5'd11 : pf_im[2] ? 5'd10 : 5'd12;
    else if (m2_stl) pf_cn = 5'd6;
    else if (!m2_miss) pf_cn = 5'd16;
    else if (!m2_pv) pf_cn = 5'd3;
    else if (!m2_ldp && m2_nw) pf_cn = 5'd3;
    else if (hit == 4'd0) pf_cn = 5'd4;
    else if (m2_lx) pf_cn = 5'd5;
  end
  // the head's hazard: 36 a load's result (load-use), 37 lha / lhax (from WB), 38 an SPR / mfcr / mfmsr read, 39 a
  // multiply, 40 a shift / rotate of the slow class, 41 another late producer, 42 LR / CTR, 43 CR0 read by a branch
  // behind a record form, 44 the serializer (lrc / loe), 45 a divide behind a divide, 46 a store's data from lha, 47 none
  // found (the registered hazard's own lag)
  function automatic logic [5:0] kindof(input uop_t u, input logic [1:0] cl);
    kindof = (u.ld && cl == 2'd3) ? 6'd37 : u.ld ? 6'd36 : u.sprd ? 6'd38 : u.md != 2'd0 ? 6'd39 : u.slow ? 6'd40 : 6'd41;
  endfunction
  logic [5:0] pf_hz;
  always_comb begin
    logic [3:0] dep; logic found;
    dep = h.da | h.db | (h.st ? 4'd0 : h.ds); found = 1'b0; pf_hz = 6'd47;
    for (int k = 3; k >= 0; k--)
      if (dep[k] && ((s_st[k] == 3'd0 && s_cl[k] != 2'd0) || (s_st[k] == 3'd1 && s_cl[k][1]) || (s_st[k] == 3'd2 && s_cl[k] == 2'd3))) begin
        found = 1'b1;
        pf_hz = s_st[k] == 3'd0 ? kindof(ex, s_cl[k]) : s_st[k] == 3'd1 ? kindof(m1, s_cl[k]) : kindof(m2, s_cl[k]);
      end
    if (!found) begin
      if (h.st && |(h.ds & {s_st[3] <= 3'd2 && s_cl[3] == 2'd3, s_st[2] <= 3'd2 && s_cl[2] == 2'd3, s_st[1] <= 3'd2 && s_cl[1] == 2'd3, s_st[0] <= 3'd2 && s_cl[0] == 2'd3})) pf_hz = 6'd46;
      else if (s_ser) pf_hz = 6'd44;
      else if (h.md[1] && ex_dv) pf_hz = 6'd45;
      else if ((h.ylr || h.yctr) && ((ex_v && (ex.lr_we || ex.ctr_we)) || (m1_v && (m1.lr_we || m1.ctr_we)))) pf_hz = 6'd42;
      else if (crrd(h) && ((ex_v && ex.rc) || (m1_v && m1.rc))) pf_hz = 6'd43;
    end
  end
  always_ff @(posedge clk) if (!rst) begin
    int b;
    pf_rd <= (redir_q || exc_q) ? 0 : (pf_rd < 100 ? pf_rd + 1 : pf_rd);
    if (sh_q[S_RUN]) begin pf_cs <= tx_t ? (t_fault_c ? 5'd2 : 5'd1) : pf_cn; pf_walk <= 1'b0; pf_fl <= 1'b0; end
    if (sh_q[S_TA] || (TX && (tx_t || sh_q[S_TB]))) begin pf_walk <= 1'b1; if (msr_dr) pf_ev[1] <= pf_ev[1] + 1; else pf_ev[0] <= pf_ev[0] + 1; end
    if (tx_f || tb_f) pf_ev[11] <= pf_ev[11] + 1;
    if (sh_q[S_TC] && t_fq) pf_ev[2] <= pf_ev[2] + 1;
    if (sh_q[S_TC] && msr_dr && v_bany) pf_ev[8] <= pf_ev[8] + 1;
    if (sh_q[S_TC] && wb.st) pf_ev[9] <= pf_ev[9] + 1;
    if (sh_q[S_TC] && |(du_v & {du_pg[3] == wt_ea[31:12], du_pg[2] == wt_ea[31:12], du_pg[1] == wt_ea[31:12], du_pg[0] == wt_ea[31:12]})) pf_ev[10] <= pf_ev[10] + 1;
    if (sh_q[S_RUN] && m2_bad && pf_cn == 5'd3) pf_ev[3] <= pf_ev[3] + 1;
    if (sh_q[S_RUN] && m2_bad && pf_cn == 5'd5) pf_ev[4] <= pf_ev[4] + 1;
    if (sh_q[S_RUN] && m2_bad && pf_cn == 5'd4) pf_ev[5] <= pf_ev[5] + 1;
    if (exc_q && wb_x == 2'd1) pf_ev[6] <= pf_ev[6] + 1;
    if (exc_q && wb_x == 2'd2) pf_ev[7] <= pf_ev[7] + 1;
    if (sh_q[S_TC] && t_fq) pf_fl <= 1'b1;
    if (issue) b = 0;
    else if (!sh_q[S_RUN]) b = (pf_cs == 5'd3 && pf_walk) ? (pf_fl || (sh_q[S_TC] && t_fq) ? 2 : 1) : int'(pf_cs);
    else if (!run_a) b = 32;
    else if (!h_v) b = (fl_act || im_req) ? 33 : (pf_rd < 4) ? 34 : 35;
    else if (hz_q) b = int'(pf_hz);
    else if (fz) b = 48
`ifdef CF_FP
                     + int'(g_fp.u_fpx.fzr)
`endif
                     ;
    else if (flush) b = 61;
    else if (!drain0_q) b = 62;
    else b = 63;
    pf_b <= 6'(b);
    pf_c[b] <= pf_c[b] + 1; pf_n <= pf_n + 1;
    if (pf_n[21:0] == 22'h3FFFFF) begin
      $write("PROF %0d:", pf_n + 1);
      for (int k = 0; k < 64; k++) $write(" %0d", pf_c[k]);
      $write(" | ev"); for (int k = 0; k < 12; k++) $write(" %0d", pf_ev[k]);
      $write("\n");
    end
  end
  final begin
    $write("PROF end %0d:", pf_n);
    for (int k = 0; k < 64; k++) $write(" %0d", pf_c[k]);
    $write(" | ev"); for (int k = 0; k < 12; k++) $write(" %0d", pf_ev[k]);
    $write("\n");
  end
`endif
`ifdef DWDBG
  int dw_c = 0;
  always_ff @(posedge clk) begin dw_c <= dw_c + 1;
    if (st_go && wb_ea[11:2] == `DWA) $display("DW %0d store way %b lanes %b data %08X ea %08X pc %08X st %0d", dw_c, wb_hit, wb_lane, wb_sd, wb_ea, {wb.pc, 2'b00}, st_q);
    if (!st_go && dfw_we && dfw_a == `DWA) $display("DW %0d fill way %0d data %08X", dw_c, dfw_way, dfw_d);
    if (dtw_we && dtw_set == `DWA >> 3) $display("DW %0d tag way %0d all %b <= %05X", dw_c, dtw_way, dtw_all, dtw_d);
    if (dm_req && dm_ack) $display("DW %0d port cmd %0d addr %08X", dw_c, dm_cmd, dm_addr);
    if (ddw_we && ddw_set == `DWA >> 3) $display("DW %0d dirty way %0d all %b <= %b", dw_c, ddw_way, dtw_all, ddw_d);
    if (st_go && wb_ea[11:2] == `DWA) $display("DW %0d   uc_wt %b", dw_c, uc_wt);
    if (sh_q[S_CO] && co_set == `DWA >> 3) $display("DW %0d copy way %0d k %0d dty %b vt %05X", dw_c, co_way, ck_q, dty_q, vt_q);
    if (sh_q[S_FB] && wb_ea[11:5] == `DWA >> 3) $display("DW %0d FB victim %0d vt %05X dty %b zh %b", dw_c, dvic_q, vt_q, dty_q, zh_q);
  end
`endif
`ifdef FPDBG
  int dbg_c = 0;
  always_ff @(posedge clk) begin dbg_c <= dbg_c + 1;
    if (dbg_c > 1150 && dbg_c < 1400) $display("C %0d h_v %b pc %08X hz %b fz %b iss %b run %b drain %b flush %b | ex_v %b %08X m1 %b m2 %b wb %b %08X st %0d", dbg_c, h_v, {h.pc,2'b00}, hz_q, fz, issue, run_q, drain0_q, flush,
      ex_v, {ex.pc,2'b00}, m1_v, m2_v, wb_v, {wb.pc,2'b00}, st_q);
  end
`endif
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && {run_ef, ex_vf, exc_qf, wb_excf, qm_nef} != {run_e, ex_v, exc_q, wb_exc, qm_ne}) $fatal(1, "c12: an FP issue copy of a control register differs");
`endif
  // (cpu-func) the FP issue
  logic [31:0] fp_sd;
  generate if (FP) begin : g_fp
`ifdef CF_FP
    // (c1) the uop that becomes the head if the head changes, its FP numbers: one LUT from registers
    // (c11) qm_ne chosen last (rc10: qm_ne -> n_f, two LUTs, -> the FPR file's MLAB read -> ob, -2.70)
    wire [19:0] n_f0 = undo_q ? fnum(ex) : !h_v ? fnum(d) : h.more ? fnum(h) : fnum(d);
    wire [19:0] n_f1 = undo_q ? fnum(ex) : !h_v ? fnum(d) : h.more ? fnum(h) : xf;
    wire [19:0] n_f = qm_nef ? n_f1 : n_f0;
`ifdef VERILATOR
    always_ff @(posedge clk) if (!rst && h_v && qm_ne && !undo_q && xf != fnum(x1)) $fatal(1, "x1's FP numbers (xf) differ from the entry's");
`endif
    cf_fpx u_fpx (.clk, .rst, .h, .fz, .iss(issue && run_b && !m2_ud), .ex, .ex_v(ex_vf), .ex_go(run_c && ex_live), .ex_sd(fp_sd), .ex_crv(fp_crv),
                  .h_ld(undo_q || issue_d || !h_v), .h_v, .n_fa(n_f[19:15]), .n_fb(n_f[14:10]), .n_fc(n_f[9:5]), .n_rd(n_f[4:0]),
                  .m1, .m2, .m1_v, .m2_v, .wb_v, .fps_slot, .fps_wd, .m2_go(run_ef),
                  .kill_ex(redir_q), .kill_all(exc_qf), .wb_go(run_ef && wb_v && !wb_excf), .wb, .wb_w(wb_res), .fpw_rdy, .fpw_cr1,
                  .fw_en, .fw_idx, .fw_val, .fpscr_o(fpscr), .fp_idle);
`endif
  end else begin : g_nofp
    assign fps_slot = 1'b0; assign fps_wd = 32'd0;
    assign fz = 1'b0; assign fp_sd = 32'd0; assign fp_crv = 4'd0; assign fpw_rdy = 1'b0; assign fpw_cr1 = 4'd0;
    assign fw_en = 1'b0; assign fw_idx = 5'd0; assign fw_val = 64'd0; assign fpscr = 32'd0; assign fp_idle = 1'b1;
  end endgenerate
  assign rt_cause = wb_cause;
  assign rt_more = wb.more; assign rt_rfi = wb.rfi; assign c_msr = msr_q; assign c_srr0 = srr0_q; assign c_srr1 = srr1_q; assign dec_val = dec_q;
  always_ff @(posedge clk) dec_wr <= !rst && run_e && wb_v && !wb_exc && wb.spw && wb.sprn == 6'd34;
  assign c_xer = {c_so, c_ov, c_ca, 22'd0, c_cnt};
  assign rt_v = wb_v && run_e; assign rt_exc = wb_exc; assign rt_we = wb_we; assign rt_pc = wb.pc; assign rt_rd = wb_rd; assign rt_val = wb_res;
endmodule

// (v49) today's divider: the divide half of maind/rtl/cpu/ppc_muldiv.sv (61d5786), copied with its logic unchanged.
// What differs is the ports: the start is the caller's (a divide leaving EX), the sign comes as sgn (op == OP_DIV), and
// the divider's state is given out so that the pipeline can take the quotient in the cycle it is made: busy, fin_now (the
// last cycle, in which d_res is the quotient), res_now (the quotient as it stands: d_res while finishing, d_res_q after),
// special (OV of divwo / divwuo). done / res_q are ppc_muldiv's d_fin / d_res_q.
// Radix-2 restoring on magnitudes, one quotient bit a cycle, 35 cycles to the result (ppc_muldiv.sv's notes). The manual
// leaves divide by zero and 0x80000000 / -1 undefined (study D-17); as today: divw by zero gives 0 for a non-negative
// dividend and -1 for a negative one, 0x80000000 / -1 gives -1, divwu by zero gives 0, and each sets OV.
module ipdiv (
  input  logic        clk, rst,
  input  logic        start, load, sgn,      // (v53) load: the operands only (start implies load)
  input  logic [31:0] x, y,
  output logic        busy, fin_now, special, done,
  output logic        going,      // (v52) busy && !fin_now, as a register: made from the next state
  output logic        rz_q,       // (v53) res_q == 0, made beside it
  output logic [31:0] res_now, res_q
);
  logic        d_busy, d_fin, d_neg, d_special, d_first, d_sgn;
  logic [31:0] d_x, d_y;
  logic [5:0]  d_cnt;
  logic [31:0] d_q, d_div, d_spec, d_res_q;
  logic [32:0] d_r;

  wire        d_start  = start;
  // operands are registered raw on start; magnitudes, signs and the special
  // cases come from the registers one cycle later (R23 timing)
  wire        x_neg    = d_sgn && d_x[31];
  wire        y_neg    = d_sgn && d_y[31];
  wire [31:0] x_mag    = x_neg ? -d_x : d_x;
  wire [31:0] y_mag    = y_neg ? -d_y : d_y;
  wire        d_zero   = (d_y == 32'd0);
  wire        d_ovf    = d_sgn && (d_x == 32'h8000_0000) && (d_y == 32'hFFFF_FFFF);
  // the special cases are checked on the second cycle, from registered compares,
  // not on the forwarded operands of the start cycle (R23 timing)
  wire [32:0] d_r2     = {d_r[31:0], d_q[31]};
  // the trial subtract's borrow is the compare (area pass 4: a separate >= was a second 33-bit carry chain)
  wire [33:0] d_sub    = {1'b0, d_r2} - {2'b00, d_div};
  wire        d_ge     = !d_sub[33];
  wire [31:0] d_res    = d_special ? d_spec : (d_neg ? -d_q : d_q);

  // (v52) busy && !fin_now for the next cycle: started (first cycle next: running); the first cycle (a special case
  // finishes next); a step (finishing next when this is step 31); finishing or idle (not busy next)
  logic d_run, d_rz;
  always_ff @(posedge clk) if (load) begin d_sgn <= sgn; d_x <= x; d_y <= y; end      // (v53)
  always_ff @(posedge clk) begin
    d_fin <= 1'b0;
    if (rst) d_run <= 1'b0;
    else if (d_start) d_run <= 1'b1;
    else if (d_busy && d_first) d_run <= !(d_zero || d_ovf);
`ifdef DWQ_BREAK
    else if (d_busy && !(d_special || d_cnt == 6'd32)) d_run <= d_cnt != 6'd30;      // (planted: finishing a step early)
`else
    else if (d_busy && !(d_special || d_cnt == 6'd32)) d_run <= d_cnt != 6'd31;
`endif
    else d_run <= 1'b0;
    if (rst) begin
      d_busy <= 1'b0;
    end else if (d_start) begin
      d_first   <= 1'b1;
      d_special <= 1'b0;
      d_r       <= 33'd0;
      d_cnt     <= 6'd0;
      d_busy    <= 1'b1;
    end else if (d_busy && d_first) begin
      d_first   <= 1'b0;
      d_special <= d_zero || d_ovf;
      d_spec    <= (d_zero && !x_neg) ? 32'd0 : 32'hFFFF_FFFF;
      d_neg     <= x_neg ^ y_neg;
      d_q       <= x_mag;
      d_div     <= y_mag;
    end else if (d_busy) begin
      if (d_special || d_cnt == 6'd32) begin
        d_busy  <= 1'b0;
        d_fin   <= 1'b1;
        d_res_q <= d_res;                              // the quotient is final here
`ifdef RZ_BREAK
        d_rz    <= d_q == 32'd0;      // (planted: the special result's zero not taken)
`else
        d_rz    <= d_special ? d_spec == 32'd0 : d_q == 32'd0;      // (v53) -q is zero when q is
`endif
      end else begin
        d_r   <= d_ge ? d_sub[32:0] : d_r2;
        d_q   <= {d_q[30:0], d_ge};
        d_cnt <= d_cnt + 6'd1;
      end
    end
  end

  assign busy    = d_busy;
  assign fin_now = d_busy && !d_first && (d_special || d_cnt == 6'd32);
  assign special = d_special;
  assign done    = d_fin;
  assign res_now = d_busy ? d_res : d_res_q;
  assign res_q   = d_res_q;
  assign going   = d_run;
  assign rz_q    = d_rz;
`ifdef VERILATOR
  always_ff @(posedge clk) if (!rst && d_run != (d_busy && !fin_now)) $fatal(1, "the divider's running flag differs from busy and not finishing");
`endif
endmodule

// (v57) cf_regfile: the rebuild's copy of tree/rtl/cpu/ppc_regfile.sv (main's file, left as it is). The 32 GPRs in
// three MLAB copies 32 deep (one per read port, written alike, read asynchronously through a LUT of its own as there),
// and the 603e's TGPR0-3 shadows (603e 5.5.2.1, MSR[TGPR]) in flip-flops beside them, written when the write
// address's sixth bit is set and read apart by the low two bits (qa_t ...). The core picks the shadow word for a read
// address with the sixth bit set; the MLABs' words for GPR0-3 are then not used. Same values as the 64-deep file
// (checked against a 64-entry copy in the bench).
module cf_regfile89b (
  input  logic        clk,
  input  logic [4:0]  ra, rb, rs,
  output logic [31:0] qa, qb, qs,
  input  logic        we,
  input  logic [4:0]  wa,
  input  logic [31:0] wd,
  input  logic        sw_a, sw_b,         // the swap's first cycle (the flush's), and its other three
  input  logic        sw_fa, sw_fb,       // (v89b) the same two, copies for the flops
  input  logic [1:0]  sw_k,               // the row it exchanges
  input  logic        bank                // the bank the rows 0-3 hold (for the check)
);
  // (v89) the 32 GPRs in MLABs 32 deep; rows 0-3 hold the active bank of r0-r3 (TGPR0-3 while MSR[TGPR] = 1), the four
  // flip-flop words the other. A swap cycle writes row sw_k from sh[0] while port s reads its old word into sh[3], the
  // flops shifting down: after rows 0-3 the rows hold the new bank and the flops the old one, both in order.
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] mem_a [0:31];
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] mem_b [0:31];
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] mem_s [0:31];
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] mem_w [0:31];      // (v89b) the swap's read of the old row, at sw_k alone
  logic [31:0] sh [0:3];
  wire         sw = sw_a || sw_b;
  // the write's address through a LUT of its own (the delay the hold wants, v53), the swap's row joined there
`ifdef RFW_BREAK
  (* keep = 1 *) wire [4:0] wa_k = sw ? {3'd0, sw_k} : {wa[4:1], 1'b0};      // (planted: the write address's low bit lost)
`else
  (* keep = 1 *) wire [4:0] wa_k = sw ? {3'd0, sw_k} : wa;
`endif
`ifdef SWD_BREAK
  wire  [31:0] wd_k = (sw && sw_k != 2'd3) ? sh[0] : wd;      // (planted: row 3's swap written with WB's register)
`else
  wire  [31:0] wd_k = sw ? sh[0] : wd;
`endif
  always_ff @(posedge clk) if (we || sw) begin mem_a[wa_k] <= wd_k; mem_b[wa_k] <= wd_k; mem_s[wa_k] <= wd_k; mem_w[wa_k] <= wd_k; end
  wire  [31:0] qw = mem_w[{3'd0, sw_k}];
  (* keep = 1 *) wire [4:0] ra_k = ra;
  (* keep = 1 *) wire [4:0] rb_k = rb;
  (* keep = 1 *) wire [4:0] rs_k = rs;
  assign qa = mem_a[ra_k];
  assign qb = mem_b[rb_k];
  assign qs = mem_s[rs_k];
`ifdef SWO_BREAK
  always_ff @(posedge clk) if (sw_fa || sw_fb) begin sh[0] <= sh[1]; sh[1] <= sh[3]; sh[2] <= sh[2]; sh[3] <= qw; end      // (planted: the shift out of order)
`else
  always_ff @(posedge clk) if (sw_fa || sw_fb) begin sh[0] <= sh[1]; sh[1] <= sh[2]; sh[2] <= sh[3]; sh[3] <= qw; end
`endif
`ifdef VERILATOR
  // against a 64-entry file of both banks: every port's word outside a swap at {bank, row} for rows 0-3, and the flops
  // as the other bank's four
  logic [31:0] ref64 [0:63];
  logic [63:0] ref_w = '0;
  always_ff @(posedge clk) if (we && !sw) begin ref64[{bank && wa[4:2] == 3'd0, wa}] <= wd; ref_w[{bank && wa[4:2] == 3'd0, wa}] <= 1'b1; end
  function automatic logic [5:0] lg(input logic [4:0] r); lg = {bank && r[4:2] == 3'd0, r}; endfunction
  always_ff @(posedge clk) if (!sw) begin
    if ((ref_w[lg(ra)] && qa != ref64[lg(ra)]) || (ref_w[lg(rb)] && qb != ref64[lg(rb)]) || (ref_w[lg(rs)] && qs != ref64[lg(rs)]))
      $fatal(1, "the register file's word differs from the 64-entry file's");
    for (int k = 0; k < 4; k++) if (ref_w[{!bank, 3'd0, 2'(k)}] && sh[k] != ref64[{!bank, 3'd0, 2'(k)}])
      $fatal(1, "the other bank's word %0d differs from the 64-entry file's", k);
  end
`endif
endmodule
