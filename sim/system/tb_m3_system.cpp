// SPDX-License-Identifier: GPL-3.0-or-later
//
// Sega Model 3 core for MiSTer FPGA
// Copyright (C) 2026 alphanu1
//
// The stage-A system (rtl/sys/m3_system.sv) whole: the 603e, the bus, the
// 53C810, the 315-5649 and EEPROM, the JTAG chain, the tile generator and the
// video, the loader, m2_sdram and the SDRAM at its pins (sdram_dev.h).
//
//   Vm3_system --image IMG [--frames N] [--trace FILE] [--dump DIR] [--dump-at F,F..]
//              [--ppm DIR] [--ppm-at F,F..] [--window BYTES] [--quiet] [--tb-fast]
//              [--save FILE] [--restore FILE] [--r3d DIR --r3d-at F,F..]
//              [--ddr-busy PCT] [--ddr-lat LO HI]
//              [--cfg FILE] [--xmem FILE] [--fix8 FILE] [--nvram FILE] [--prof-vrom FILE]   (study R100)
//              [--sw FILE]   (the MRA's <switches> as index 254, after the rest as Main sends it: IMG.i254.bin; R133)
//              [--inp F:name=value,...]...   (the cabinet's controls from frame F on, as hps_io gives them:
//              j0 j1 the joysticks (3:0 right, left, down, up; 15:4 the J1 buttons), l0 l1 r0 the sticks
//              {Y, X} signed, lt rt the triggers, pad the paddle, st the driving OSD bits {wheel[1:0],
//              rsteer, ssm[1:0], ssens[1:0], pedswap}; each named one keeps its value until changed)
//
// --sdr-bxor: the model was built with SDR_BXOR (study R107); sdram_dev applies the same bank hash.
// --prof2 FILE: the CPU's cycles by cause, its memory port and the SDRAM ports, a line a frame (prof2.h).
// --prof-vrom appends a line a frame: frame, cycles the geometry was busy, VROM
// requests, VROM words, cycles a VROM request was waiting (raised to its last word), and (s15)
// the rasteriser's busy cycles, the texture upload's, the CPU's cycles in the M3_IDLE wait loops.
//
// VROM placement (R100, m3_system VROM_LOC): a VF3-size image's VROM (bytes
// 0x4000000-0x5FFFFFF) is also put into the DDR3 model's extra memory, and a
// --window of it goes through ioctl and is found in SDRAM or DDR3, as the build
// places it. --vrom-x N sets the game configuration's flag bit 0 after loading or
// restoring: with a VROM_LOC 0 build, the readers then use SDRAM (0) or DDR3 (1),
// so one checkpoint measures both.
//
// The other MRA indexes (m3_loader.sv; m3_mra.py pack writes them as
// IMG.iN.bin): --cfg the game configuration (index 4, all through ioctl),
// --xmem the extra memory's image (index 1: a --window through ioctl into the
// DDR3 model at beat 0x1000000, the rest straight in), --fix8 a Step 2 set's
// fixed CROM (index 3, likewise, SDRAM 0x7300000), --nvram the NVRAM file
// (index 2, all through ioctl, after index 0 as Main sends it).
//
// --save writes a checkpoint when the run ends (the model, built --savable,
// and the bench's own state: the SDRAM, the tile state, the cycle count);
// --restore starts from one, so a long boot is run once, in segments of
// minutes, and the screens are reached from the last segment.
//
// IMG is the SDRAM image the MRA describes (sim/system/m3_mra.py pack). The
// first --window bytes of it (default 64 KiB) go through ioctl and the loader
// and are checked in the SDRAM; the rest is put straight into the model (a
// 98 MiB ioctl stream is hours of simulation), and the end of the download
// releases the game, as on the board.
//
// --tgw prints, each frame, the clocks the CPU was held in m3_bus's B_DEC by the tile generator's bus timing
// (TGT, study R152) and how many accesses were held.
//
// --trace writes every bus access outside RAM and CROM reads in Supermodel's
// trace format (sim/system/bustrace.py). --dump writes the tile generator's
// state at the start of the active display of each --dump-at frame as
// tg_tool reads it (fNNNNNN.vram: VRAM from the SDRAM and the palette as
// written, CPU byte order; fNNNNNN.regs). --ppm saves the video output of each
// --ppm-at frame (496 x 384, the overlay off).
//
// Stage B: the DDR3 port is a model (DDR_BASE on, BUSY a random PCT of
// cycles, read bursts after LO..HI cycles), in the checkpoints with the
// SDRAM. --r3d writes, for the first draw at or after each --r3d-at frame,
// the Real3D memories that draw reads, in Supermodel's dump form
// (rNNNNNN.bin: 8C 4 MiB, 8E 1 MiB and polygon RAM 4 MiB from bank R at the
// swap, texture RAM 8 MiB at the frame's end), and the layer it draws
// (lNNNNNN.bin: 512 x 384 words {painted, RGB}), for sim/system/sb_ref.
#include "Vm3_system.h"
#include "Vm3_system___024root.h"
#include "verilated.h"
#include "verilated_save.h"
#include "sdram_dev.h"
#include "prof2.h"
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <deque>
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>

#pragma pack(push, 1)
struct Rec { uint32_t frame, pc, addr; uint8_t kind, size, master, pad; uint64_t data; };
#pragma pack(pop)

static Vm3_system *t;
static sdram_dev sd;
// D-66 / D-68 (--w2, a W2 build): the second SDRAM at the sd2_* pins, the CPU's work RAM (0x6400000-0x6BFFFFF, the
// same byte addresses); unwritten words read FFFF (--sd2-zero: zero, as the first SDRAM's work RAM starts here, the
// image ending below it). --sd2-missing: no module (every read FFFF), --sd2-en0: SDRAM2_EN low. --max-cycles N ends
// a run after N clocks (a dual model with no module holds the game in reset, so no frame ever ends)
static sdram_dev sd2;
static bool w2 = false, sd2_zero = false;
static int sd2_nomod = 0;
static uint64_t max_cycles = 0;
static sdram_dev &mem_of(uint32_t sa) { return (w2 && sa >= 0x6400000 && sa < 0x6C00000) ? sd2 : sd; }
static uint64_t cyc;

// DDR3 at the framework's DDRAM pins (64-bit words from the core's base)
struct ddr_dev {
  static constexpr uint64_t BASE = 0x06000000, SIZE = 0x2000000;   // the whole 256 MiB window: the store's run lists sit at 0x1800000 (study R136)
  std::vector<uint64_t> m = std::vector<uint64_t>(SIZE);
  int busy_pct = 10, lat_lo = 12, lat_hi = 40;
  uint32_t wr_left = 0; uint64_t wr_addr = 0;
  struct burst { uint64_t at, addr; uint32_t n; };
  std::deque<burst> rq;
  uint64_t bad = 0, rd_beats = 0, wr_beats = 0;
  std::mt19937 rng{7};
  uint64_t &at(uint64_t a) { static uint64_t s; if (a < BASE || a >= BASE + SIZE) { bad++; return s; } return m[a - BASE]; }
};
static ddr_dev dd;
// R127 VROM_LIN: the MRA layout's region beat {blk, g} (g 21 bits for 64 MiB, 20 for 32 MiB) is at {g, blk}
static bool xlin = false;
static bool nvup = false;
static size_t xl(size_t b, bool v64) { if (!xlin) return b; unsigned const gb = v64 ? 21 : 20; return ((b & ((size_t(1) << gb) - 1)) << 2) | (b >> gb); }
// the DDR3 beat of index 1's image beat b: VROM (above) from 0x1000000, and from 64 MiB banked CROM in the extra
// memory (R170, m3_xcrom) from 0x1C00000 in the image's order, 16 MiB, wrapping as m3_system's loader path does
static size_t xbeat(size_t b, bool v64) { return b >= 0x800000 ? 0x1C00000 + (b & 0x1FFFFF) : 0x1000000 + xl(b, v64); }
static Prof2 p2;
// --check-lw (study R107): every work-RAM line write (cast-out, a push, a 53C810 line write) is
// recorded beat by beat as its master hands each beat over on m_wnext, by line, and checked against
// the SDRAM when m3_sdr_port takes its next write: the port takes the beats as shown
struct LwCheck {
  bool on = false; uint64_t n = 0, bad = 0, lost = 0;
  uint32_t a[2] = {}; int k[2] = {}; bool act[2] = {}, req_d[2] = {}; uint32_t bt[2][8] = {}, bm[2][8] = {};
  std::map<uint32_t, std::vector<uint32_t>> got;   // line (CPU address) -> its beats, as handed over
  std::map<uint32_t, std::vector<uint32_t>> gotm;  // and their lanes (m_wbe, the D-cache's write-validate)
  uint64_t part = 0, beats0 = 0;
  uint8_t st_d = 0; uint32_t sa = 0; bool sw = false;
};
static LwCheck lwc;

static std::set<long> parse_list(const char *s) {
  std::set<long> r;
  while (s && *s) { r.insert(std::strtol(s, (char **)&s, 0)); if (*s == ',') s++; }
  return r;
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  bool prof = false, pf_req = false;
  uint32_t pf_last = 0;
  uint64_t pf_cyc = 0, pf_ins = 0, pf_w[256] = {}, pf_n[256][4] = {}, pf_inf[6] = {}, pf_infw[6] = {}, pf_pndw[6] = {};
  std::string img_fn, trace_fn, dump_dir, ppm_dir, save_fn, restore_fn, cfg_fn, xmem_fn, fix8_fn, nvram_fn, pv_fn, sw_fn;
  long nframes = 10, window = 0x10000;
  std::set<long> dump_at, ppm_at, r3d_at;
  std::string r3d_dir;
  bool quiet = false, tb_fast = false, fatal_stop = true;
  bool tgw = false;                     // --tgw: per frame, the CPU's clocks held by m3_bus's TGT (R152)
  uint64_t tgw_clk = 0, tgw_acc = 0, tgw_c0 = 0; bool tgw_prev = false;
  uint32_t tb_pc = 0xFFF00198;          // where --tb-fast ends (0: the first instruction in RAM)
  int vrom_x = -1;
  bool save_idle = false; std::string vt_fn;
  std::vector<std::pair<long, std::string>> inp;   // --inp: (frame, "name=value,...")
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    auto nx = [&]() { return i + 1 < argc ? std::string(argv[++i]) : std::string(); };
    if (a == "--image") img_fn = nx();
    else if (a == "--cfg") cfg_fn = nx();
    else if (a == "--inp") { std::string v = nx(); size_t c = v.find(':'); inp.push_back({std::strtol(v.c_str(), nullptr, 0), v.substr(c + 1)}); }
    else if (a == "--sw") sw_fn = nx();
    else if (a == "--xmem") xmem_fn = nx();
    else if (a == "--fix8") fix8_fn = nx();
    else if (a == "--nvram") nvram_fn = nx();
    else if (a == "--nvup") nvup = true;
    else if (a == "--prof-vrom") pv_fn = nx();
    else if (a == "--xlin") xlin = true;
    else if (a == "--save-idle") save_idle = true;
    else if (a == "--vtrace") vt_fn = nx();
    else if (a == "--vrom-x") vrom_x = std::atoi(nx().c_str());
    else if (a == "--frames") nframes = std::atol(nx().c_str());
    else if (a == "--trace") trace_fn = nx();
    else if (a == "--dump") dump_dir = nx();
    else if (a == "--dump-at") dump_at = parse_list(nx().c_str());
    else if (a == "--ppm") ppm_dir = nx();
    else if (a == "--ppm-at") ppm_at = parse_list(nx().c_str());
    else if (a == "--window") window = std::strtol(nx().c_str(), nullptr, 0);
    else if (a == "--quiet") quiet = true;
    else if (a == "--tgw") tgw = true;
    else if (a == "--prof") prof = true;
    else if (a == "--check-lw") lwc.on = true;
    else if (a == "--w2") w2 = true;
    else if (a == "--sd2-missing") sd2_nomod = 1;
    else if (a == "--sd2-en0") sd2_nomod = 2;
    else if (a == "--sd2-zero") sd2_zero = true;
    else if (a == "--max-cycles") max_cycles = std::strtoull(nx().c_str(), nullptr, 0);
    else if (a == "--sdr-bxor") sd.bxor = sd2.bxor = true;   // the build's SDR_BXOR (R107): the device array takes the bank hash back
    else if (a == "--prof2") { p2.f = std::fopen(nx().c_str(), "w"); p2.header(); }
    else if (a == "--tb-fast") tb_fast = true;
    else if (a == "--tb-fast-pc") tb_pc = uint32_t(std::strtoul(nx().c_str(), nullptr, 16));
    else if (a == "--no-fatal-stop") fatal_stop = false;
    else if (a == "--save") save_fn = nx();
    else if (a == "--restore") restore_fn = nx();
    else if (a == "--r3d") r3d_dir = nx();
    else if (a == "--r3d-at") r3d_at = parse_list(nx().c_str());
    else if (a == "--ddr-busy") dd.busy_pct = std::atoi(nx().c_str());
    else if (a == "--ddr-lat") { dd.lat_lo = std::atoi(nx().c_str()); dd.lat_hi = std::atoi(nx().c_str()); }
  }
  std::fill(sd2.m.begin(), sd2.m.end(), uint16_t(sd2_zero ? 0 : 0xFFFF));   // the second SDRAM's array before the run
  if (w2 && lwc.on) { std::fprintf(stderr, "--check-lw reads the first SDRAM's port: not with --w2\n"); return 2; }
  if (w2) std::printf("W2: the CPU's work RAM on the second SDRAM%s%s\n", sd2_nomod == 1 ? " (no module)" : sd2_nomod == 2 ? " (SDRAM2_EN low)" : "",
                      sd2_zero ? ", starting at zero" : ", starting at FFFF");
  std::vector<uint8_t> img;
  {
    std::FILE *f = std::fopen(img_fn.c_str(), "rb");
    if (!f) { std::fprintf(stderr, "need --image\n"); return 2; }
    std::fseek(f, 0, SEEK_END); img.resize(size_t(std::ftell(f))); std::fseek(f, 0, SEEK_SET);
    if (std::fread(img.data(), 1, img.size(), f) != img.size()) return 2;
    std::fclose(f);
  }
  auto slurp = [](const std::string &fn) {
    std::vector<uint8_t> v;
    if (fn.empty()) return v;
    std::FILE *f = std::fopen(fn.c_str(), "rb");
    if (!f) { std::fprintf(stderr, "cannot read %s\n", fn.c_str()); std::exit(2); }
    std::fseek(f, 0, SEEK_END); v.resize(size_t(std::ftell(f))); std::fseek(f, 0, SEEK_SET);
    if (std::fread(v.data(), 1, v.size(), f) != v.size()) std::exit(2);
    std::fclose(f);
    return v;
  };
  std::vector<uint8_t> cfg_img = slurp(cfg_fn), xmem_img = slurp(xmem_fn), fix8_img = slurp(fix8_fn), nvram_img = slurp(nvram_fn), sw_img = slurp(sw_fn);
  std::FILE *trf = trace_fn.empty() ? nullptr : std::fopen(trace_fn.c_str(), restore_fn.empty() ? "wb" : "ab");

  t = new Vm3_system;
  auto tick = [&]() {
    t->sd_dq_i = sd.dq(cyc);
    t->sd2_dq_i = sd2_nomod ? 0xFFFF : sd2.dq(cyc);
    t->sd2_en = sd2_nomod != 2;
    // DDR3: this cycle's BUSY and read beat
    t->DDRAM_BUSY = int(dd.rng() % 100) < dd.busy_pct;
    t->DDRAM_DOUT_READY = 0;
    if (!dd.rq.empty() && dd.rq.front().at <= cyc) {
      auto &b = dd.rq.front();
      t->DDRAM_DOUT_READY = 1; t->DDRAM_DOUT = dd.at(b.addr); b.addr++; dd.rd_beats++;
      if (--b.n == 0) dd.rq.pop_front();
    }
    t->clk = 0; t->clk_cap1 = 0; t->clk_cap2 = 0; t->cap1_settled = 1; t->cap2_settled = 1; t->eval();   // (sys140: the DQ capture clocks with clk; the phase stepper always there)
    sd.cmd(cyc, t->sd_cke, t->sd_cs_n, t->sd_ras_n, t->sd_cas_n, t->sd_we_n, t->sd_ba, t->sd_a, t->sd_dq_o);
    if (!sd2_nomod) sd2.cmd(cyc, 1, t->sd2_cs_n, t->sd2_ras_n, t->sd2_cas_n, t->sd2_we_n, t->sd2_ba, t->sd2_a, t->sd2_dq_o);
    if (!t->DDRAM_BUSY && t->mem_rst_n) {
      if (t->DDRAM_WE) {
        if (dd.wr_left == 0) { dd.wr_addr = t->DDRAM_ADDR; dd.wr_left = t->DDRAM_BURSTCNT ? t->DDRAM_BURSTCNT : 256; }
        uint64_t &w = dd.at(dd.wr_addr);
        uint64_t const din = t->DDRAM_DIN;
        for (int b = 0; b < 8; b++) if ((t->DDRAM_BE >> b) & 1) w = (w & ~(0xffull << (8 * b))) | (din & (0xffull << (8 * b)));
        dd.wr_addr++; dd.wr_left--; dd.wr_beats++;
      } else if (t->DDRAM_RD) {
        uint64_t a = cyc + uint64_t(dd.lat_lo + int(dd.rng() % unsigned(dd.lat_hi - dd.lat_lo + 1)));
        if (!dd.rq.empty()) a = std::max(a, dd.rq.back().at);
        dd.rq.push_back({a, t->DDRAM_ADDR, t->DDRAM_BURSTCNT ? uint32_t(t->DDRAM_BURSTCNT) : 256u});
      }
    }
    t->clk = 1; t->clk_cap1 = 1; t->clk_cap2 = 1; t->eval();
    cyc++;
    if (p2.f) p2.tick(t->rootp, cyc, t->rt_valid_o, t->rt_pc_o, t->frame);
    if (lwc.on) {
      auto *q = t->rootp;
      for (int m = 0; m < 2; m++) {
        bool const rq = (q->m3_system__DOT__m_req >> m) & 1;
          lwc.bm[m][lwc.k[m] & 7] = (q->m3_system__DOT__m_wbe >> (4 * m)) & 15;
        if (rq && !lwc.req_d[m] && ((q->m3_system__DOT__m_cmd >> (2 * m)) & 3) == 1) {
          lwc.act[m] = true; lwc.k[m] = 0; lwc.a[m] = uint32_t(q->m3_system__DOT__m_addr >> (32 * m)) & ~31u;
        }
        lwc.req_d[m] = rq;
        if (lwc.act[m] && ((q->m3_system__DOT__m_wnext >> m) & 1)) {
          lwc.bt[m][lwc.k[m]++ & 7] = uint32_t(q->m3_system__DOT__m_wdata >> (32 * m));
          if (lwc.k[m] == 8) {
            lwc.act[m] = false;
            bool pt = false; for (int b = 0; b < 8; b++) { pt |= lwc.bm[m][b] != 15; lwc.beats0 += lwc.bm[m][b] == 0; }
            lwc.part += pt;
            if (lwc.a[m] < 0x00800000) {
              // a line in part over one written whole and not yet checked: the bytes it leaves are the earlier's
              auto it = lwc.got.find(lwc.a[m]);
              std::vector<uint32_t> w(lwc.bt[m], lwc.bt[m] + 8), mk(lwc.bm[m], lwc.bm[m] + 8);
              if (it != lwc.got.end())
                for (int b = 0; b < 8; b++) {
                  uint32_t lm = 0; for (int l = 0; l < 4; l++) if (mk[b] & (8 >> l)) lm |= 0xFFu << (24 - 8 * l);
                  w[b] = (it->second[b] & ~lm) | (w[b] & lm); mk[b] |= lwc.gotm[lwc.a[m]][b];
                }
              lwc.got[lwc.a[m]] = w; lwc.gotm[lwc.a[m]] = mk;
            }
          }
        }
      }
      // The check is made as the port takes its next write (a single write or a line write): by then
      // every line write before it is in SDRAM, a posted one included (m3_sdr_port PW holds writes
      // behind it), and nothing newer has reached those lines.
      uint8_t const st = q->m3_system__DOT__u_sport__DOT__st;
      if ((st == 3 || st == 4) && st != lwc.st_d) {
        for (auto &e : lwc.got) {
          lwc.n++;
          for (int b = 0; b < 8; b++) {
            uint32_t const sa = 0x6400000 + e.first + 4 * b;
            uint32_t const v = uint32_t(sd.m[sa >> 1]) | (uint32_t(sd.m[(sa >> 1) + 1]) << 16);   // (the array is by address)
            uint32_t lm = 0; for (int l = 0; l < 4; l++) if (lwc.gotm[e.first][b] & (8 >> l)) lm |= 0xFFu << (24 - 8 * l);
            if ((v & lm) != (e.second[b] & lm)) { if (lwc.bad++ < 10) std::printf("check-lw: line %08X beat %d: SDRAM %08X, handed over %08X lanes %X\n", e.first, b, v, e.second[b], lwc.gotm[e.first][b]); }
          }
        }
        lwc.got.clear(); lwc.gotm.clear();
      }
      lwc.st_d = st;
    }
    // --prof: the CPU's data-memory wait cycles by the region of the data
    // cache's last memory request (m3_cpu_mon's ev_q[5], a clock late)
    if (prof) {
      auto *q = t->rootp;
      if (q->m3_system__DOT__u_cpu__DOT__dm_req && !pf_req) { pf_last = q->m3_system__DOT__u_cpu__DOT__dm_addr; pf_n[pf_last >> 24][q->m3_system__DOT__u_cpu__DOT__dm_cmd & 3]++; }
      pf_req = q->m3_system__DOT__u_cpu__DOT__dm_req;
      uint8_t const e = q->m3_system__DOT__g_mon__DOT__u_mon__DOT__ev_q;
      pf_cyc++; if (e & 1) pf_ins++;
      if (e & 0x20) pf_w[pf_last >> 24]++;
      // SDRAM ports (0 CPU bus, 1 tiles, 2 m3v_sdr_rd, 3 VROM geometry, 4 r3d_mem, 5 r3d_texup):
      // transfers in flight, and in flight or waiting while the CPU waits on data
      uint8_t const inf = q->m3_system__DOT__u_sdram__DOT__inflight, pnd = q->m3_system__DOT__u_sdram__DOT__pend;
      for (int k = 0; k < 6; k++) {
        if ((inf >> k) & 1) pf_inf[k]++;
        if ((e & 0x20) && ((inf >> k) & 1)) pf_infw[k]++;
        if ((e & 0x20) && ((pnd >> k) & 1)) pf_pndw[k]++;
      }
    }
  };

  // power-on
  t->mem_rst_n = 0; t->reset = 0; t->ioctl_download = 0; t->ioctl_wr = 0; t->ioctl_index = 0; t->ioctl_upload = 0;
  t->rd_lat_sel = 2; t->sd2_rd_lat_sel = 2; t->overlay_en = 0; t->fps_en = 0; t->tb_fast = 0; t->ddr_ok = 1;
  for (int i = 0; i < 8; i++) tick();
  t->mem_rst_n = 1;

  std::vector<uint8_t> pal(0x20000, 0), regs(256, 0);
  uint32_t gpr[32] = {};
  if (!restore_fn.empty()) {
    VerilatedRestore is;
    is.open(restore_fn.c_str());
    is >> *t;
    uint64_t n = 0;
    is.read(&cyc, sizeof cyc);
    is.read(sd.m.data(), sd.m.size() * 2);
    is.read(sd.row, sizeof sd.row);
    if (w2) { is.read(sd2.m.data(), sd2.m.size() * 2); is.read(sd2.row, sizeof sd2.row); }
    is.read(&n, sizeof n);
    sd.rq.clear();
    for (uint64_t i = 0; i < n; i++) { std::pair<uint64_t, uint16_t> e; is.read(&e.first, 8); is.read(&e.second, 2); sd.rq.push_back(e); }
    is.read(pal.data(), pal.size()); is.read(regs.data(), regs.size()); is.read(gpr, sizeof gpr);
    is.read(dd.m.data(), dd.m.size() * 8);
    is.read(&dd.wr_left, sizeof dd.wr_left); is.read(&dd.wr_addr, sizeof dd.wr_addr);
    is.read(&n, sizeof n);
    dd.rq.clear();
    for (uint64_t i = 0; i < n; i++) { ddr_dev::burst b; is.read(&b, sizeof b); dd.rq.push_back(b); }
    is.close();
    std::printf("restored %s: frame %u, cycle %" PRIu64 "\n", restore_fn.c_str(), t->frame, cyc);
    // --tb-set V (study D-46, Scud Race's crash after about 5 minutes on the board): the CPU's timebase set to V
    // after the restore, to run the TBL wrap (2^32 counts at 16.5 MHz, 260 s) from a checkpoint
    if (const char *e = std::getenv("M3_TB_SET")) {
      uint64_t const v = std::strtoull(e, nullptr, 0);
      t->rootp->m3_system__DOT__u_cpu__DOT__u_core__DOT__tb_q = v;
      t->rootp->__Vdly__m3_system__DOT__u_cpu__DOT__u_core__DOT__tb_q = v;
      std::printf("timebase set to %016" PRIx64 "\n", v);
    }
  } else {
  // 0. the other indexes, in the MRA's order (R100): the configuration, the
  // extra memory, the fixed CROM; each a window through ioctl, checked, and the
  // rest put straight into the model
  auto download = [&](int index, const std::vector<uint8_t> &d, size_t n) {
    t->ioctl_index = uint16_t(index); t->ioctl_download = 1;
    for (size_t a = 0; a < n; a += 2) {
      while (t->ioctl_wait) tick();
      t->ioctl_wr = 1; t->ioctl_addr = uint32_t(a); t->ioctl_dout = uint16_t(d[a] | (a + 1 < d.size() ? d[a + 1] << 8 : 0));
      tick();
      t->ioctl_wr = 0;
      for (int k = 0; k < 3; k++) tick();
    }
    t->ioctl_download = 0;
    for (int k = 0; k < 4; k++) tick();
    long g = 0;
    while (t->rootp->m3_system__DOT__loader_busy && g++ < 4000000) tick();
    t->ioctl_index = 0;
  };
  if (!cfg_img.empty()) {
    download(4, cfg_img, cfg_img.size());
    std::printf("loader: configuration, step %02X flags %02X, idle inputs %02X %02X, banks", t->rootp->m3_system__DOT__cfg_step,
                t->rootp->m3_system__DOT__cfg_flags, t->rootp->m3_system__DOT__cfg_in2, t->rootp->m3_system__DOT__cfg_in3);
    for (int b = 0; b < 16; b++) {
      auto const &cb = t->rootp->m3_system__DOT__cfg_bank;
      uint64_t const v = (uint64_t(cb[(6 * b) / 32 + 1 < 3 ? (6 * b) / 32 + 1 : 2]) << 32) | cb[(6 * b) / 32];
      std::printf(" %02X", unsigned((v >> ((6 * b) % 32)) & 63));
    }
    std::printf(", 315-5881 key %08X\n", unsigned(t->rootp->m3_system__DOT__cfg_key));
  }
  if (!xmem_img.empty()) {
    size_t const n = std::min(size_t(window), xmem_img.size());
    bool const x64 = (t->rootp->m3_system__DOT__cfg_flags >> 2) & 1;
    // windows at the start, the middle and the end of the region (R100: the second 32 MiB too)
    std::vector<size_t> at = {0};
    if (xmem_img.size() >= 2 * n) { at.push_back(xmem_img.size() / 2); at.push_back(xmem_img.size() - n); }
    if (xmem_img.size() > 0x4000000) at.push_back(0x4000000);   // R170: the first window of banked CROM in the extra memory
    for (size_t o : at) for (size_t b = 0; b < n / 8; b++) dd.m[xbeat(o / 8 + b, x64)] = 0xA55AA55AA55AA55Aull;
    t->ioctl_index = 1; t->ioctl_download = 1;
    for (size_t o : at)
      for (size_t a = o; a < o + n; a += 2) {
        while (t->ioctl_wait) tick();
        t->ioctl_wr = 1; t->ioctl_addr = uint32_t(a); t->ioctl_dout = uint16_t(xmem_img[a] | (xmem_img[a + 1] << 8));
        tick(); t->ioctl_wr = 0;
        for (int k = 0; k < 3; k++) tick();
      }
    t->ioctl_download = 0;
    for (int k = 0; k < 4; k++) tick();
    { long g = 0; while (t->rootp->m3_system__DOT__loader_busy && g++ < 4000000) tick(); }
    t->ioctl_index = 0;
    long bad = 0;
    for (size_t o : at)
      for (size_t b = 0; b < n / 8; b++) { uint64_t v; std::memcpy(&v, &xmem_img[o + 8 * b], 8); if (dd.m[xbeat(o / 8 + b, x64)] != v) bad++; }
    std::printf("loader: extra memory, %zu windows of %zu bytes through ioctl, %ld beats wrong\n", at.size(), n, bad);
    if (bad) { std::printf("FAIL\n"); return 1; }
    for (size_t b = 0; b < xmem_img.size() / 8; b++) std::memcpy(&dd.m[xbeat(b, x64)], &xmem_img[8 * b], 8);
  }
  if (!fix8_img.empty()) {
    size_t const n = std::min(size_t(window), fix8_img.size());
    for (size_t a = 0; a < n; a += 2) sd.m[(0x7300000 + a) >> 1] = 0xA55A;
    download(3, fix8_img, n);
    long bad = 0;
    for (size_t a = 0; a < n; a += 2) if (sd.m[(0x7300000 + a) >> 1] != uint16_t(fix8_img[a] | (fix8_img[a + 1] << 8))) bad++;
    std::printf("loader: fixed CROM, %zu bytes through ioctl, %ld words wrong\n", n, bad);
    if (bad) { std::printf("FAIL\n"); return 1; }
    for (size_t a = 0; a + 1 < fix8_img.size(); a += 2) sd.m[(0x7300000 + a) >> 1] = uint16_t(fix8_img[a] | (fix8_img[a + 1] << 8));
  }
  // 1. the loader: a window of the image through ioctl
  for (size_t a = 0; a < img.size(); a += 2) sd.m[a >> 1] = uint16_t(0xA55A);   // not the image: the window must be written
  t->ioctl_download = 1;
  for (long a = 0; a < window; a += 2) {
    while (t->ioctl_wait) tick();
    t->ioctl_wr = 1; t->ioctl_addr = uint32_t(a); t->ioctl_dout = uint16_t(img[a] | (img[a + 1] << 8));
    tick();
    t->ioctl_wr = 0;
    for (int k = 0; k < 3; k++) tick();        // the HPS's pace, roughly
  }
  bool const vf3_vrom = img.size() >= 0x6000000 && xmem_img.empty();
  bool const vr_win = img.size() >= 0x4000000 + size_t(window);   // the window at 0x4000000: VROM (Step 1.x) or CROM (Step 2)
  if (vr_win) {
    if (xmem_img.empty()) for (long b = 0; b < window / 8; b++) dd.m[0x1000000 + xl(b, false)] = 0xA55AA55AA55AA55Aull;
    for (long a = 0x4000000; a < 0x4000000 + window; a += 2) {
      while (t->ioctl_wait) tick();
      t->ioctl_wr = 1; t->ioctl_addr = uint32_t(a); t->ioctl_dout = uint16_t(img[a] | (img[a + 1] << 8));
      tick();
      t->ioctl_wr = 0;
      for (int k = 0; k < 3; k++) tick();
    }
  }
  t->ioctl_download = 0;
  long guard = 0;
  while (!t->rom_loaded && guard++ < 2000000) tick();
  if (vr_win) {
    long in_sdr = 0, in_ddr = 0;
    for (long a = 0; a < window; a += 8) {
      uint64_t v; std::memcpy(&v, &img[0x4000000 + a], 8);
      if (dd.m[0x1000000 + xl(a / 8, false)] == v) in_ddr++;
      bool ok = true;
      for (int k = 0; k < 4; k++) if (sd.m[(0x4000000 + a) / 2 + k] != uint16_t(img[0x4000000 + a + 2 * k] | (img[0x4000000 + a + 2 * k + 1] << 8))) ok = false;
      if (ok) in_sdr++;
    }
    std::printf("loader: the window of %ld bytes at 0x4000000 (%s): %ld beats in DDR3, %ld in SDRAM\n", window,
                xmem_img.empty() ? "VROM" : "banked CROM", in_ddr, in_sdr);
    // a Step 2 set's banked CROM there must be in SDRAM, and its VROM in DDR3 untouched (R100: the merged
    // builds sent CROM slots 8-11 over VROM)
    long clob = 0;
    if (!xmem_img.empty())
      for (long b = 0; b < window / 8; b++) { uint64_t v; std::memcpy(&v, &xmem_img[8 * b], 8); if (dd.m[0x1000000 + xl(b, (t->rootp->m3_system__DOT__cfg_flags >> 2) & 1)] != v) clob++; }
    if (!xmem_img.empty()) std::printf("loader: VROM beats overwritten in DDR3: %ld\n", clob);
    if ((!xmem_img.empty() && (in_sdr != window / 8 || clob)) || (in_ddr != window / 8 && in_sdr != window / 8)) { std::printf("FAIL\n"); return 1; }
  }
  long ld_bad = 0;
  for (long a = 0; a < window; a += 2)
    if (sd.m[a >> 1] != uint16_t(img[a] | (img[a + 1] << 8))) ld_bad++;
  std::printf("loader: %ld bytes through ioctl, %ld words wrong, rom_loaded %d after %" PRIu64 " cycles\n",
              window, ld_bad, int(t->rom_loaded), cyc);
  if (ld_bad || !t->rom_loaded) { std::printf("FAIL\n"); return 1; }
  // The boot ROM's first act is to wait for timebase bit 24 (about one second,
  // 58 frames, at FFF0018C). With --tb-fast the timebase counts every clock
  // until that loop is left: the bench's only departure from the board, and
  // it shifts frame numbers by about 48 against Supermodel's.
  t->tb_fast = tb_fast;
  if (const char *e = std::getenv("M3_LOGW")) sd.log_writes = std::atol(e);
  // 2. the rest straight into the model (the game is still in reset this cycle); a VF3-size
  // image's VROM into both memories (the build or --vrom-x picks the one read)
  for (size_t a = 0; a + 1 < img.size(); a += 2) sd.m[a >> 1] = uint16_t(img[a] | (img[a + 1] << 8));
  if (vf3_vrom) for (size_t b = 0; b < 0x2000000 / 8; b++) std::memcpy(&dd.m[0x1000000 + xl(b, false)], &img[0x4000000 + 8 * b], 8);
  // 3. the NVRAM file (index 2), all through ioctl: the game is held in reset again meanwhile
  if (!nvram_img.empty()) {
    download(2, nvram_img, nvram_img.size());
    long bad = 0;
    for (size_t a = 0; a < 0x20000 && a + 1 < nvram_img.size(); a += 2)
      if (sd.m[(0x6200000 + a) >> 1] != uint16_t(nvram_img[a] | (nvram_img[a + 1] << 8))) bad++;
    std::printf("loader: NVRAM, %zu bytes through ioctl, %ld backup RAM words wrong, rom_loaded %d\n", nvram_img.size(), bad, int(t->rom_loaded));
    if (bad) { std::printf("FAIL\n"); return 1; }
    // the NVRAM save (M3_NVSAVE): Main's upload of index 2 read back, one word every 40 clocks
    if (nvup) {
      for (int k = 0; k < 20000; k++) tick();
      t->ioctl_index = 2; t->ioctl_upload = 1; t->ioctl_addr = 0;
      for (int k = 0; k < 120; k++) tick();
      long ub = 0;
      for (size_t a = 0; a + 1 < nvram_img.size(); a += 2) {
        t->ioctl_addr = uint32_t(a);
        for (int k = 0; k < 40; k++) tick();
        uint16_t want = uint16_t(nvram_img[a] | (nvram_img[a + 1] << 8));
        if (t->ioctl_din != want && ub++ < 8) std::printf("upload: byte %05zx got %04x want %04x\n", a, unsigned(t->ioctl_din), unsigned(want));
      }
      t->ioctl_upload = 0; t->ioctl_index = 0;
      for (int k = 0; k < 8; k++) tick();
      std::printf("upload: NVRAM, %zu bytes read back, %ld words wrong\n", nvram_img.size(), ub);
      if (ub) { std::printf("FAIL\n"); return 1; }
    }
  }
  // 4. the MRA's <switches> (index 254), last, as Main sends them: byte 0 the DIP bank
  if (!sw_img.empty()) {
    download(254, sw_img, sw_img.size());
    std::printf("loader: switches, DIP bank %02X\n", unsigned(t->rootp->m3_system__DOT__cfg_dsw));
  }
  }

  // the tile generator's state as written (CPU byte order), for --dump: pal, regs
  long nrec = 0, nunm = 0;
  // stage B dumps
  bool r3_armed = false; long r3_frame = 0; int r3_bank = 0, r3_stage = 0, r3_buf = 0;
  uint64_t r3_ends = 0, r3_dones = 0, r3_target = 0;
  std::vector<uint8_t> r3_mem;
  // the last HN retirements, printed at the fatal handler (M3_HIST=n: a ring of 2^n, default 2^10)
  struct H { uint32_t pc, insn, val; int8_t rd; };
  unsigned const hist_lg = std::getenv("M3_HIST") ? unsigned(std::atoi(std::getenv("M3_HIST"))) : 10u;
  uint64_t const HN = uint64_t(1) << hist_lg;
  std::vector<H> hist(HN, H{0, 0, 0, -1});
  uint64_t hist_n = 0;
  // M3_WATCH=pc,pc,...: print every retirement at those PCs (hex). M3_TRIG=pc:value[:after]: when a
  // retirement at pc writes value, print the history ring, then the next `after` retirements
  // (default 4096), then stop.
  std::set<uint32_t> watch;
  if (const char *e = std::getenv("M3_WATCH")) for (char *q = const_cast<char *>(e); *q;) { watch.insert(uint32_t(std::strtoul(q, &q, 16))); if (*q) q++; }
  bool trig_on = false; uint32_t trig_pc = 0, trig_val = 0; long trig_after = 4096, trig_left = -1;
  if (const char *e = std::getenv("M3_TRIG")) {
    char *q = const_cast<char *>(e);
    trig_pc = uint32_t(std::strtoul(q, &q, 16)); if (*q) q++;
    trig_val = uint32_t(std::strtoul(q, &q, 16)); if (*q) { q++; trig_after = std::atol(q); }
    trig_on = true;
  }
  bool fatal_seen = false;
  uint32_t mis_pc = 0, mis_in = 0;
  long mis_n = 0;
  std::map<std::string, long> mis_kind;
  uint32_t last_pc = 0, frame_seen = 0;
  // video capture
  std::vector<uint32_t> cap(496 * 384, 0);
  bool cap_on = false; int cx = 0, cy = 0; bool phb = true, pvb = true;
  long cap_frame = -1;
  auto t0 = std::chrono::steady_clock::now();
  uint64_t c0 = cyc;

  if (vrom_x >= 0) {
    t->rootp->m3_system__DOT__cfg_flags = uint8_t((t->rootp->m3_system__DOT__cfg_flags & ~1u) | unsigned(vrom_x & 1));
    std::printf("VROM readers: flag bit 0 set to %d\n", vrom_x & 1);
  }
  p2.dt2 = t->rootp->m3_system__DOT__cfg_step >= 0x20;
  std::FILE *pvf = pv_fn.empty() ? nullptr : std::fopen(pv_fn.c_str(), "a");
  uint64_t pv_busy = 0, pv_req = 0, pv_words = 0, pv_wait = 0;
  // s15 (study D-46): also the rasteriser's busy cycles (a frame replayed), the texture upload's, and the CPU's
  // cycles inside the wait loops listed in M3_IDLE ("lo-hi,lo-hi", hex PCs, the last retired PC)
  uint64_t pv_rbusy = 0, pv_tbusy = 0, pv_idle = 0;
  uint64_t pv_vm = 0, pv_pm = 0, pv_s0 = 0, pv_s1 = 0, pv_sd = 0; bool pv_act = false;
  std::FILE *vtf = vt_fn.empty() ? nullptr : std::fopen(vt_fn.c_str(), "ab");
  int idle_n = 0;
  std::vector<std::pair<uint32_t, uint32_t>> idle_w;
  if (const char *e = std::getenv("M3_IDLE")) {
    std::string w(e); size_t p0 = 0;
    while (p0 < w.size()) {
      size_t c = w.find(',', p0); if (c == std::string::npos) c = w.size();
      std::string it = w.substr(p0, c - p0); size_t d = it.find('-');
      if (d != std::string::npos) idle_w.push_back({uint32_t(std::stoul(it.substr(0, d), nullptr, 16)), uint32_t(std::stoul(it.substr(d + 1), nullptr, 16))});
      p0 = c + 1;
    }
  }
  uint32_t pv_lpc = 0;
  int pv_left = 0; bool pv_on = false; uint32_t pv_frame = t->frame;
  // --inp: the controls, applied at the start of their frame (and any already due when the run starts)
  std::stable_sort(inp.begin(), inp.end(), [](auto &x, auto &y) { return x.first < y.first; });
  size_t inp_i = 0;
  auto inp_apply = [&]() {
    while (inp_i < inp.size() && inp[inp_i].first <= long(t->frame)) {
      std::string const &w = inp[inp_i].second;
      size_t p0 = 0;
      while (p0 < w.size()) {
        size_t c = w.find(',', p0); if (c == std::string::npos) c = w.size();
        std::string it = w.substr(p0, c - p0); size_t e = it.find('=');
        std::string k = it.substr(0, e); unsigned v = unsigned(std::strtoul(it.substr(e + 1).c_str(), nullptr, 0));
        if (k == "j0") t->joystick_0 = v; else if (k == "j1") t->joystick_1 = v;
        else if (k == "l0") t->joy_l0 = v; else if (k == "l1") t->joy_l1 = v; else if (k == "r0") t->joy_r0 = v;
        else if (k == "lt") t->joy_lt0 = v; else if (k == "rt") t->joy_rt0 = v; else if (k == "pad") t->paddle0 = v;
        else if (k == "st") { t->st_pedswap = v & 1; t->st_ssens = (v >> 1) & 3; t->st_ssm = (v >> 3) & 3; t->st_rsteer = (v >> 5) & 1; t->st_wheel = (v >> 6) & 3; }
        else { std::fprintf(stderr, "--inp: unknown %s\n", k.c_str()); std::exit(2); }
        p0 = c + 1;
      }
      std::printf("frame %u: inputs %s\n", t->frame, w.c_str());
      inp_i++;
    }
  };
  uint32_t inp_frame = ~0u;
  // the CPU's port (m3_bus master 0), as csplit2's M3_CDC_STATS counted it: a read's clocks from its request to its
  // first beat, a line fill's to its last beat too, and the clocks a read is outstanding
  struct { bool in = false, rd = false, line = false; uint64_t t0 = 0, n = 0, sum = 0, nl = 0, suml = 0, sumll = 0, rdclk = 0; int beats = 0; } cp;
  while (t->frame < uint32_t(nframes) || (save_idle && idle_n < 8)) {
    if (t->frame != inp_frame) { inp_frame = t->frame; inp_apply(); }
    tick();
    if (max_cycles && cyc >= max_cycles) { std::printf("--max-cycles: stopped at cycle %" PRIu64 ", frame %u\n", cyc, t->frame); break; }
    // (bench only, as tc/cpu/d2's round 3) the frame pacing's event log: M3_EVLOG=FILE, M3_PCLOG=pc,pc,.. (hex):
    // P cycle pc (each retire at a listed PC), V cycle frame
    {
      static std::FILE *evf = nullptr; static bool ev_init = false; static std::vector<uint32_t> ev_pcs; static uint32_t ev_fr = 0;
      if (!ev_init) {
        ev_init = true; ev_fr = t->frame;
        if (const char *e = std::getenv("M3_EVLOG")) evf = std::fopen(e, "a");
        if (const char *e = std::getenv("M3_PCLOG")) { std::string w(e); size_t p0 = 0;
          while (p0 < w.size()) { size_t c = w.find(',', p0); if (c == std::string::npos) c = w.size();
            ev_pcs.push_back(uint32_t(std::stoul(w.substr(p0, c - p0), nullptr, 16))); p0 = c + 1; } }
      }
      if (evf) {
        if (t->rt_valid_o) for (uint32_t pc : ev_pcs) if (t->rt_pc_o == pc) { std::fprintf(evf, "P %llu %X\n", (unsigned long long)cyc, pc); break; }
        // M3_WLOG=lo-hi,lo-hi (hex): W cycle pc for a retirement inside a range whose previous retirement was outside it
        // (a wait loop entered; its spins are not logged), X cycle pc for the first retirement outside after one inside
        {
          static std::vector<std::pair<uint32_t, uint32_t>> wr; static bool w_init = false; static int w_in = -1;
          if (!w_init) { w_init = true; if (const char *e = std::getenv("M3_WLOG")) { std::string w(e); size_t p0 = 0;
            while (p0 < w.size()) { size_t c = w.find(',', p0); if (c == std::string::npos) c = w.size(); std::string it = w.substr(p0, c - p0);
              size_t d = it.find('-'); wr.emplace_back(uint32_t(std::stoul(it.substr(0, d), nullptr, 16)), uint32_t(std::stoul(it.substr(d + 1), nullptr, 16))); p0 = c + 1; } } }
          if (t->rt_valid_o && !wr.empty()) {
            int k = -1; for (size_t i = 0; i < wr.size(); i++) if (t->rt_pc_o >= wr[i].first && t->rt_pc_o <= wr[i].second) { k = int(i); break; }
            if (k >= 0 && k != w_in) std::fprintf(evf, "W %llu %X\n", (unsigned long long)cyc, unsigned(t->rt_pc_o));
            else if (k < 0 && w_in >= 0) std::fprintf(evf, "X %llu %X\n", (unsigned long long)cyc, unsigned(t->rt_pc_o));   // left it
            w_in = k;
          }
        }
        if (t->frame != ev_fr) { ev_fr = t->frame; std::fprintf(evf, "V %llu %u\n", (unsigned long long)cyc, ev_fr); }
      }
    }
    {
      auto *q = t->rootp;
      bool const mreq = q->m3_system__DOT__m_req & 1, mack = q->m3_system__DOT__m_ack & 1, mrv = q->m3_system__DOT__m_rvalid & 1;
      uint32_t const mcmd = q->m3_system__DOT__m_cmd & 3;
      if (!q->m3_system__DOT__rst_cpu) {
        if (cp.in && cp.rd) cp.rdclk++;
        if (mreq && !mack && !cp.in) { cp.in = true; cp.t0 = cyc; cp.rd = !(mcmd & 1); cp.line = mcmd == 0; cp.beats = 0; }   // ppc_cache_pkg: MC_LINE_RD 0, MC_LINE_WR 1, MC_RD 2, MC_WR 3
        if (cp.in && cp.rd && mrv) {
          if (cp.beats == 0) { cp.sum += cyc - cp.t0; cp.n++; if (cp.line) { cp.suml += cyc - cp.t0; cp.nl++; } }
          cp.beats++;
          if (!cp.line || cp.beats == 8) { if (cp.line) cp.sumll += cyc - cp.t0; cp.in = false; }
        }
        if (cp.in && !cp.rd && mack) cp.in = false;
      }
    }
    if (tgw) {
      bool const h = t->rootp->m3_system__DOT__u_bus__DOT__bs == 1 && t->rootp->m3_system__DOT__u_bus__DOT__tg_hold;
      if (h) { tgw_clk++; if (!tgw_prev) tgw_acc++; }
      tgw_prev = h;
    }
    {
      auto *q = t->rootp;
      bool const msa = q->m3_system__DOT__u_geo__DOT__u_ms__DOT__active, msv = q->m3_system__DOT__u_geo__DOT__u_ms__DOT__in_vrom;
      if (save_idle && t->frame >= uint32_t(nframes)) {
        bool const idle = !q->m3_system__DOT__geo_busy && !q->m3_system__DOT__t3_busy && !q->m3_system__DOT__vr_req && !msa &&
                          !q->m3_system__DOT__u_geo__DOT__u_ms__DOT__draining && q->m3_system__DOT__u_geo__DOT__u_ms__DOT__outst == 0;
        idle_n = idle ? idle_n + 1 : 0;
      }
      if (vtf && q->m3_system__DOT__vr_req && q->m3_system__DOT__vr_ack) {
        uint32_t const r[3] = {t->frame, uint32_t(q->m3_system__DOT__vr_addr), uint32_t(q->m3_system__DOT__vr_len)};
        std::fwrite(r, 4, 3, vtf);
      }
      if (pvf) {
        if (msa && !pv_act) { if (msv) pv_vm++; else pv_pm++; }
        pv_act = msa;
        uint8_t const ds = q->m3_system__DOT__u_geo__DOT__dst;
        if ((ds == 1 || ds == 4) && msa && msv && !q->m3_system__DOT__u_geo__DOT__ms_wv) {
          if (ds == 1 && q->m3_system__DOT__u_geo__DOT__hk == 0 && q->m3_system__DOT__u_geo__DOT__md_first) pv_s0++; else pv_s1++;
        }
        if (ds == 0 && q->m3_system__DOT__u_geo__DOT__d_req != q->m3_system__DOT__u_geo__DOT__d_ack && !q->m3_system__DOT__u_geo__DOT__ms_ready) pv_sd++;
      }
    }
    if (pvf) {
      auto *q = t->rootp;
      if (q->m3_system__DOT__geo_busy) pv_busy++;
      if (q->m3_system__DOT__u_rast__DOT__q != 0) pv_rbusy++;
      if (q->m3_system__DOT__t3_busy) pv_tbusy++;
      if (t->rt_valid_o) pv_lpc = t->rt_pc_o;
      for (auto &w : idle_w) if (pv_lpc >= w.first && pv_lpc <= w.second) { pv_idle++; break; }
      if (q->m3_system__DOT__vr_req && !pv_on) { pv_on = true; pv_left = -1; }
      if (pv_on) pv_wait++;
      if (q->m3_system__DOT__vr_ack && pv_left < 0) { pv_left = q->m3_system__DOT__vr_len + 1; pv_req++; }
      if (q->m3_system__DOT__vr_rv && pv_on) { pv_words++; if (pv_left > 0 && --pv_left == 0) pv_on = false; }
      if (t->frame != pv_frame) {
        std::fprintf(pvf, "%u %llu %llu %llu %llu %llu %llu %llu %llu %llu %llu %llu %llu %u\n", pv_frame, (unsigned long long)pv_busy, (unsigned long long)pv_req,
                     (unsigned long long)pv_words, (unsigned long long)pv_wait, (unsigned long long)pv_rbusy,
                     (unsigned long long)pv_tbusy, (unsigned long long)pv_idle, (unsigned long long)pv_vm, (unsigned long long)pv_pm,
                     (unsigned long long)pv_s0, (unsigned long long)pv_s1, (unsigned long long)pv_sd, unsigned(q->m3_system__DOT__n_draw));
        pv_busy = pv_req = pv_words = pv_wait = pv_rbusy = pv_tbusy = pv_idle = 0; pv_frame = t->frame;
        pv_vm = pv_pm = pv_s0 = pv_s1 = pv_sd = 0;
      }
    }
    if (t->rt_valid_o) {
      last_pc = t->rt_pc_o;
      // VF3's wait loop left (FFF00198), or with --tb-fast-pc 0 (R100: Daytona 2's boot ROM also runs FFF00198)
      // the boot ROM's first instruction in RAM
      if (t->tb_fast && (tb_pc ? last_pc == tb_pc : (last_pc >= 0x100 && last_pc < 0x00800000))) { t->tb_fast = 0; std::printf("frame %u: boot wait left at cycle %" PRIu64 ", pc %08X\n", t->frame, cyc, last_pc); }
      uint32_t const in = t->rt_insn_o;
      // mtspr to the BATs, SDR1 or HID0: the value from the shadow GPRs
      if ((in >> 26) == 31 && ((in >> 1) & 0x3FF) == 467) {
        uint32_t const spr = ((in >> 16) & 31) | (((in >> 11) & 31) << 5), rs = (in >> 21) & 31;
        if ((spr >= 528 && spr <= 543) || spr == 25 || spr == 1008 || spr == 1009)
          std::printf("frame %u pc %08X: mtspr %u <- %08X\n", t->frame, last_pc, spr, gpr[rs]);
      }
      // misaligned loads and stores (the core forces them aligned, ppc_core's
      // header): the effective address from the shadow GPRs before this one
      if (!(last_pc == mis_pc && in == mis_in)) {
        uint32_t const op = in >> 26, xo = (in >> 1) & 0x3FF, ra = (in >> 16) & 31, rb = (in >> 11) & 31;
        int sz = 0; bool x = false;
        switch (op) {
          case 32: case 33: case 36: case 37: case 46: case 47: case 48: case 49: case 52: case 53: sz = 4; break;
          case 40: case 41: case 42: case 43: case 44: case 45: sz = 2; break;
          case 50: case 51: case 54: case 55: sz = 8; break;
          case 31: x = true;
            switch (xo) {
              case 23: case 55: case 151: case 183: case 534: case 662: case 535: case 663: case 567: case 695: case 20: case 150: case 983: sz = 4; break;
              case 279: case 311: case 343: case 375: case 407: case 439: case 790: case 918: sz = 2; break;
              case 599: case 727: case 631: case 759: sz = 8; break;
              default: break;
            }
            break;
          default: break;
        }
        if (sz) {
          uint32_t const base = ra ? gpr[ra] : 0;
          uint32_t const ea = x ? base + gpr[rb] : base + uint32_t(int32_t(int16_t(in & 0xFFFF)));
          if (ea & uint32_t(sz == 8 ? 3 : sz - 1)) {
            if (mis_n++ < 20) std::printf("frame %u pc %08X insn %08X: misaligned %d-byte access at %08X\n", t->frame, last_pc, in, sz, ea);
            {
              // the value against memory (word form: RAM and fixed CROM), CPU byte order
              auto mem_byte = [&](uint32_t a, bool &ok) -> uint8_t {
                uint32_t sa;
                if (a < 0x800000) sa = 0x6400000 + a; else if (a >= 0xFFE00000) sa = 0x6000000 + (a - 0xFFE00000); else { ok = false; return 0; }
                uint32_t const w = sa & ~3u, k = sa & 3;
                sdram_dev &md = mem_of(w);
                uint32_t const v = uint32_t(md.m[w >> 1]) | (uint32_t(md.m[(w >> 1) + 1]) << 16);
                return uint8_t(v >> (8 * (3 - k)));
              };
              bool ok = true;
              uint32_t mv = 0;
              for (int b = 0; b < (sz > 4 ? 4 : sz); b++) mv = (mv << 8) | mem_byte(ea + uint32_t(b), ok);
              uint32_t const rs = (in >> 21) & 31;
              bool const is_load = x ? !(xo == 151 || xo == 183 || xo == 662 || xo == 407 || xo == 439 || xo == 918 || xo == 663 || xo == 695 || xo == 727 || xo == 759 || xo == 150 || xo == 983)
                                     : !(op == 36 || op == 37 || op == 38 || op == 39 || op == 44 || op == 45 || op == 47 || (op >= 52 && op <= 55));
              if (ok && sz <= 4 && op != 43 && op != 42)   // (algebraic halfwords sign-extend; not used misaligned)
                std::printf("  %s: register %08X, memory now %08X%s\n", is_load ? "load " : "store", is_load ? t->rt_gpr_val_o : gpr[rs], mv,
                            is_load ? (t->rt_gpr_val_o == mv ? "  (equal)" : "  (DIFFERENT)") : "");
            }
            bool const st = x ? (xo == 151 || xo == 183 || xo == 662 || xo == 663 || xo == 695 || xo == 150 || xo == 983 || xo == 407 || xo == 439 || xo == 918 || xo == 727 || xo == 759)
                              : (op == 36 || op == 37 || op == 44 || op == 45 || op == 47 || (op >= 52 && op <= 55));
            bool const cross = ((ea & 3) + uint32_t(sz > 4 ? 4 : sz)) > 4;
            char key[96];
            std::snprintf(key, sizeof key, "pc %08X op %2u/%3u %s %d-byte, ea mod 4 = %u%s, region %02X", last_pc, op, x ? xo : 0,
                          st ? "store" : "load ", sz, ea & 3, cross ? " (crosses a word)" : "", ea >> 24);
            mis_kind[key]++;
          }
        }
      }
      mis_pc = last_pc; mis_in = in;
      if (t->rt_gpr_we_o && !t->rt_gpr_sh_o) gpr[t->rt_gpr_o] = t->rt_gpr_val_o;
      hist[hist_n++ % HN] = {last_pc, in, t->rt_gpr_we_o ? t->rt_gpr_val_o : 0u,
                             int8_t(t->rt_gpr_we_o ? (t->rt_gpr_sh_o ? 32 + t->rt_gpr_o : t->rt_gpr_o) : -1)};
      if (!watch.empty() && watch.count(last_pc))
        std::printf("watch frame %u cycle %" PRIu64 " pc %08X insn %08X val %08X%s\n", t->frame, cyc, last_pc, in,
                    t->rt_gpr_val_o, t->rt_gpr_we_o ? "" : " (no write)");
      if (trig_left > 0) {
        std::printf("  + %08X %08X %08X%s\n", last_pc, in, t->rt_gpr_we_o ? t->rt_gpr_val_o : 0u,
                    t->rt_gpr_we_o ? (t->rt_gpr_sh_o ? " t" : " r") : "");
        if (--trig_left == 0) { std::printf("trigger window done at cycle %" PRIu64 "\n", cyc); break; }
      } else if (trig_on && trig_left < 0 && last_pc == trig_pc && t->rt_gpr_we_o && t->rt_gpr_val_o == trig_val) {
        std::printf("trigger: frame %u cycle %" PRIu64 " pc %08X wrote %08X; GPRs:", t->frame, cyc, last_pc, trig_val);
        for (int k = 0; k < 32; k++) std::printf(" r%d=%08X", k, gpr[k]);
        std::printf("\n  the history (oldest first), then the next %ld:\n", trig_after);
        for (uint64_t k = std::min<uint64_t>(HN, hist_n); k-- > 0;) {
          auto &h = hist[(hist_n - 1 - k) % HN];
          std::printf("  - %08X %08X %08X", h.pc, h.insn, h.val);
          if (h.rd >= 32) std::printf(" t%d", h.rd - 32); else if (h.rd >= 0) std::printf(" r%d", h.rd);
          std::printf("\n");
        }
        trig_left = trig_after;
      }
      // the boot ROM's fatal-exception handler (every vector branches to FFF00000)
      if (last_pc == 0xFFF00000 && !fatal_seen) {
        fatal_seen = true;
        std::printf("frame %u: the fatal-exception handler at cycle %" PRIu64 "; the last retirements:\n", t->frame, cyc);
        std::printf("  GPRs:"); for (int k = 0; k < 32; k++) std::printf(" r%d=%08X", k, gpr[k]); std::printf("\n");
        for (uint64_t k = std::min<uint64_t>(HN, hist_n); k-- > 0;) {
          auto &h = hist[(hist_n - 1 - k) % HN];
          if (h.rd < 0)       std::printf("  %08X %08X %08X\n", h.pc, h.insn, h.val);
          else if (h.rd < 32) std::printf("  %08X %08X %08X r%d\n", h.pc, h.insn, h.val, h.rd);
          else                std::printf("  %08X %08X %08X t%d\n", h.pc, h.insn, h.val, h.rd - 32);   // a TGPR shadow
        }
        for (uint32_t a = 0xF0; a < 0x120; a += 4) {
          uint32_t const sa = 0x6400000 + a;
          std::printf("  RAM %06X in SDRAM: %08X\n", a, uint32_t(mem_of(sa).m[sa >> 1]) | (uint32_t(mem_of(sa).m[(sa >> 1) + 1]) << 16));
        }
        {
          int shown = 0;
          for (uint32_t w = 0x3000000; w < 0x4000000 && shown < 8; w++)   // the upper chip
            if (sd.m[w] == 0xFAA6 && sd.m[w + 1] == 0x7C70) { std::printf("  7C70FAA6 found at SDRAM byte %07X\n", w * 2); shown++; }
        }
        if (fatal_stop) break;
      }
    }
    if (t->tr_v) {
      uint32_t be = t->tr_be, d = t->tr_data;
      int lo = 0; while (lo < 4 && !((be >> lo) & 1)) lo++;
      int hi = 3; while (hi >= 0 && !((be >> hi) & 1)) hi--;
      int size = hi >= lo ? hi - lo + 1 : 0;
      uint32_t addr = t->tr_addr + uint32_t(3 - hi);
      uint64_t v = size == 4 ? d : (d >> (8 * lo)) & ((1u << (8 * size)) - 1);
      // the tile generator's state, CPU byte order
      if (t->tr_we && (t->tr_addr >> 17) == (0xF1100000u >> 17)) {
        for (int k = 0; k < 4; k++) if ((be >> (3 - k)) & 1) pal[(t->tr_addr & 0x1FFFC) + k] = uint8_t(d >> (24 - 8 * k));
      }
      if (t->tr_we && (t->tr_addr & 0xFFFFFF00) == 0xF1180000) {
        for (int k = 0; k < 4; k++) if ((be >> (3 - k)) & 1) regs[(t->tr_addr & 0xFC) + k] = uint8_t(d >> (24 - 8 * k));
      }
      if (trf) {
        Rec r{t->frame, last_pc, addr, uint8_t(t->tr_we), uint8_t(size), uint8_t(t->tr_master), 0, v};
        std::fwrite(&r, sizeof r, 1, trf);
      }
      nrec++;
    }
    // DMA_DIR (D-85): a Step 2 move's word into the host port goes from m3_scripts to r3d_cmd in no bus transaction,
    // so tr_* does not carry it: it is recorded here as the bus recorded a line write's beat into the host port
    // (master 1, a write, four bytes, the word as m3_scripts gives it). Never with DMA_DIR = 0.
    if (t->rootp->m3_system__DOT__dh_take) {
      if (trf) {
        Rec r{t->frame, last_pc, uint32_t(t->rootp->m3_system__DOT__dh_addr), 1, 4, 1, 0, uint64_t(t->rootp->m3_system__DOT__dh_data)};
        std::fwrite(&r, sizeof r, 1, trf);
      }
      nrec++;
    }
    // stage B: a draw's memories and its layer (--r3d)
    if (!r3d_dir.empty()) {
      auto *rp = t->rootp;
      if (rp->m3_system__DOT__m3_swap && !r3_armed && !r3d_at.empty() && long(t->frame) >= *r3d_at.begin()) {
        // the swap takes effect at this edge's end: bank R is the one m3_bank becomes
        r3_armed = true; r3_frame = long(t->frame); r3_bank = !rp->m3_system__DOT__m3_bank; r3_stage = 0;
        r3_mem.assign(0x1100000, 0);
        for (uint32_t a = 0; a < 0x100000; a++) {                     // 8C
          uint32_t const sb = 0x6D00000u + 4 * a;
          uint32_t const v = uint32_t(sd.m[sb >> 1]) | (uint32_t(sd.m[(sb >> 1) + 1]) << 16);
          std::memcpy(&r3_mem[4 * a], &v, 4);
        }
        for (uint32_t a = 0; a < 0x40000; a++) {                      // 8E, bank R
          uint32_t const sb = (r3_bank ? 0x7200000u : 0x7100000u) + 4 * a;
          uint32_t const v = uint32_t(sd.m[sb >> 1]) | (uint32_t(sd.m[(sb >> 1) + 1]) << 16);
          std::memcpy(&r3_mem[0x400000 + 4 * a], &v, 4);
        }
        for (uint32_t a = 0; a < 0x80000; a++) {                      // polygon RAM, bank R
          uint64_t const q = dd.at(ddr_dev::BASE + (r3_bank ? 0x180000u : 0x100000u) + a);
          std::memcpy(&r3_mem[0x500000 + 8 * a], &q, 8);
        }
        r3_target = r3_ends + 1;   // frames end, and finish, in order
        std::printf("frame %u: r3d dump armed (bank %d)\n", t->frame, r3_bank);
      }
      if (rp->m3_system__DOT__f_end) {
        r3_ends++;
        if (r3_armed && r3_stage == 0 && r3_ends == r3_target) {
          r3_stage = 1; r3_buf = rp->m3_system__DOT__f_buf;
          for (uint32_t y = 0; y < 2048; y++)                          // the sheets, at the frame's end
            for (uint32_t x = 0; x < 2048; x++) {
              uint64_t const q = dd.at(ddr_dev::BASE + 0xC00000 + ((uint64_t(y >> 2) << 11) | (uint64_t(x >> 2) << 2) | (y & 3)));
              uint16_t const v = uint16_t(q >> (16 * (x & 3)));
              std::memcpy(&r3_mem[0x900000 + 2 * (size_t(y) * 2048 + x)], &v, 2);
            }
        }
      }
      if (rp->m3_system__DOT__r_done) {
        r3_dones++;
        if (r3_armed && r3_stage == 1 && r3_dones == r3_target) {
          char fn[512];
          std::snprintf(fn, sizeof fn, "%s/r%06ld.bin", r3d_dir.c_str(), r3_frame);
          if (std::FILE *f = std::fopen(fn, "wb")) { std::fwrite(r3_mem.data(), 1, r3_mem.size(), f); std::fclose(f); }
          std::vector<uint32_t> lay(512 * 384);
          for (uint32_t y = 0; y < 384; y++)
            for (uint32_t x = 0; x < 512; x++) {
              uint64_t const q = dd.at(ddr_dev::BASE + uint64_t(r3_buf) * 0x20000 + uint64_t(y) * 256 + (x >> 1));
              lay[size_t(y) * 512 + x] = uint32_t(x & 1 ? q >> 32 : q);
            }
          std::snprintf(fn, sizeof fn, "%s/l%06ld.bin", r3d_dir.c_str(), r3_frame);
          if (std::FILE *f = std::fopen(fn, "wb")) { std::fwrite(lay.data(), 4, lay.size(), f); std::fclose(f); }
          std::printf("frame %u: r3d dump of frame %ld written (layer buffer %d)\n", t->frame, r3_frame, r3_buf);
          r3d_at.erase(r3d_at.begin());
          while (!r3d_at.empty() && *r3d_at.begin() <= long(t->frame)) r3d_at.erase(r3d_at.begin());
          r3_armed = false;
        }
      }
    }
    // a new frame: the bench's frame count steps at the start of vertical blanking
    if (t->frame != frame_seen) {
      frame_seen = t->frame;
      if (p2.f) { p2.dt2 = t->rootp->m3_system__DOT__cfg_step >= 0x20; p2.frame(frame_seen); }
      if (trf) { Rec r{t->frame, last_pc, 0, 2, 3, 0, 0, 0}; std::fwrite(&r, sizeof r, 1, trf); std::fflush(trf); }
      if (prof && frame_seen % 10 == 0 && pf_cyc) {
        std::printf("prof frame %u: cycles %" PRIu64 " CPI %.2f data wait %.1f%%;", frame_seen, pf_cyc,
                    pf_ins ? double(pf_cyc) / double(pf_ins) : 0.0, 100.0 * double([&] { uint64_t a = 0; for (auto w : pf_w) a += w; return a; }()) / double(pf_cyc));
        for (int r = 0; r < 256; r++) if (pf_w[r] * 200 >= pf_cyc || pf_n[r][0] + pf_n[r][1] + pf_n[r][2] + pf_n[r][3] >= 1000)
          std::printf(" %02X: %.1f%% (cmd0 %" PRIu64 " cmd1 %" PRIu64 " cmd2 %" PRIu64 " cmd3 %" PRIu64 ")", r, 100.0 * double(pf_w[r]) / double(pf_cyc),
                      pf_n[r][0], pf_n[r][1], pf_n[r][2], pf_n[r][3]);
        std::printf("\n  sdram in flight / in flight in CPU wait / waiting in CPU wait (%% of cycles):");
        for (int k = 0; k < 6; k++)
          std::printf(" p%d %.1f/%.1f/%.1f", k, 100.0 * double(pf_inf[k]) / double(pf_cyc), 100.0 * double(pf_infw[k]) / double(pf_cyc),
                      100.0 * double(pf_pndw[k]) / double(pf_cyc));
        std::printf("\n"); std::fflush(stdout);
        for (int k = 0; k < 6; k++) pf_inf[k] = pf_infw[k] = pf_pndw[k] = 0;
        pf_cyc = pf_ins = 0; for (auto &w : pf_w) w = 0; for (auto &n : pf_n) for (auto &c : n) c = 0;
      }
      if (tgw) {
        std::printf("tgw frame %u: %" PRIu64 " clocks held of %" PRIu64 " (%.2f%%), %" PRIu64 " accesses held\n", frame_seen, tgw_clk,
                    cyc - tgw_c0, 100.0 * double(tgw_clk) / double(cyc - tgw_c0 ? cyc - tgw_c0 : 1), tgw_acc);
        tgw_clk = tgw_acc = 0; tgw_c0 = cyc;
      }
      if (!quiet && (frame_seen % 10 == 0 || frame_seen < 5)) {
        double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("frame %5u  cycle %11" PRIu64 "  pc %08X  %6.0f kHz  records %ld\n", frame_seen, cyc, last_pc,
                    double(cyc - c0) / s / 1000.0, nrec);
        std::fflush(stdout);
      }
      if (ppm_at.count(long(frame_seen))) { cap_on = true; cap_frame = long(frame_seen); cx = cy = 0; }
    }
    // the state at the start of the active display (line 0)
    if (!dump_dir.empty() && dump_at.count(long(t->frame)) && t->v_vblank == 0 && pvb == 1) {
      char base[512];
      std::snprintf(base, sizeof base, "%s/f%06u", dump_dir.c_str(), t->frame);
      std::vector<uint8_t> v(0x120000, 0);
      for (uint32_t a = 0; a < 0x100000; a += 2) { uint16_t w = sd.m[(0x6C00000 + a) >> 1]; v[a] = uint8_t(w); v[a + 1] = uint8_t(w >> 8); }
      std::memcpy(&v[0x100000], pal.data(), 0x20000);
      if (std::FILE *f = std::fopen((std::string(base) + ".vram").c_str(), "wb")) { std::fwrite(v.data(), 1, v.size(), f); std::fclose(f); }
      // registers: tg_tool's .regs hold each little-endian value (the bus word
      // byte-reversed) as little-endian bytes, which is the CPU's byte order
      std::vector<uint8_t> rr(regs);
      if (std::FILE *f = std::fopen((std::string(base) + ".regs").c_str(), "wb")) { std::fwrite(rr.data(), 1, 256, f); std::fclose(f); }
      dump_at.erase(long(t->frame));
    }
    // video capture: the first full frame after the request
    if (t->ce_pix) {
      bool hb = t->v_hblank, vb = t->v_vblank;
      if (cap_on) {
        if (!vb && !hb) { if (cx < 496 && cy < 384) cap[size_t(cy) * 496 + size_t(cx)] = (uint32_t(t->v_r) << 16) | (uint32_t(t->v_g) << 8) | t->v_b; cx++; }
        if (hb && !phb && !vb) { cx = 0; cy++; }
        if (vb && !pvb && cy > 0) {
          cap_on = false;
          char fn[512];
          std::snprintf(fn, sizeof fn, "%s/f%06ld.ppm", ppm_dir.c_str(), cap_frame);
          if (std::FILE *f = std::fopen(fn, "wb")) {
            std::fprintf(f, "P6\n496 384\n255\n");
            for (uint32_t p : cap) { uint8_t c[3] = {uint8_t(p >> 16), uint8_t(p >> 8), uint8_t(p)}; std::fwrite(c, 1, 3, f); }
            std::fclose(f);
          }
        }
        if (vb && !pvb && cy == 0) { cx = 0; cy = 0; }
      }
      phb = hb; pvb = vb;
    }
  }
  double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::printf("misaligned accesses (word-aligned doubles not counted): %ld\n", mis_n);
  for (auto &k : mis_kind) std::printf("  misaligned: %s: %ld\n", k.first.c_str(), k.second);
  std::printf("done: %u frames, %" PRIu64 " cycles in %.0f s (%.0f kHz), %ld bus records, last pc %08X, SDRAM %" PRIu64 " reads %" PRIu64 " writes\n",
              t->frame, cyc, s, double(cyc - c0) / s / 1000.0, nrec, last_pc, sd.reads, sd.writes);
  (void)nunm;
  if (trf) std::fclose(trf);
  if (p2.f) { p2.report(); std::fclose(p2.f); }
  if (lwc.on) std::printf("check-lw: %llu work-RAM line writes checked, %llu words wrong, %llu not seen handed over; %llu line writes in part, %llu beats of no lanes\n", (unsigned long long)lwc.n, (unsigned long long)lwc.bad, (unsigned long long)lwc.lost, (unsigned long long)lwc.part, (unsigned long long)lwc.beats0);
  if (vtf) std::fclose(vtf);
  if (!save_fn.empty()) {
    VerilatedSave os;
    os.open(save_fn.c_str());
    os << *t;
    uint64_t n = sd.rq.size();
    os.write(&cyc, sizeof cyc);
    os.write(sd.m.data(), sd.m.size() * 2);
    os.write(sd.row, sizeof sd.row);
    if (w2) { os.write(sd2.m.data(), sd2.m.size() * 2); os.write(sd2.row, sizeof sd2.row); }
    os.write(&n, sizeof n);
    for (auto &e : sd.rq) { os.write(&e.first, 8); os.write(&e.second, 2); }
    os.write(pal.data(), pal.size()); os.write(regs.data(), regs.size()); os.write(gpr, sizeof gpr);
    os.write(dd.m.data(), dd.m.size() * 8);
    os.write(&dd.wr_left, sizeof dd.wr_left); os.write(&dd.wr_addr, sizeof dd.wr_addr);
    n = dd.rq.size();
    os.write(&n, sizeof n);
    for (auto &b : dd.rq) os.write(&b, sizeof b);
    os.close();
    std::printf("saved %s at frame %u, cycle %" PRIu64 "\n", save_fn.c_str(), t->frame, cyc);
  }
  std::printf("cpu port: reads %" PRIu64 ", request to first beat %.3f clocks mean; line fills %" PRIu64 ", first beat %.3f, last beat %.3f; "
              "clocks with a read outstanding %" PRIu64 " of %" PRIu64 " (%.2f%%)\n", cp.n, double(cp.sum) / double(cp.n ? cp.n : 1), cp.nl,
              double(cp.suml) / double(cp.nl ? cp.nl : 1), double(cp.sumll) / double(cp.nl ? cp.nl : 1), cp.rdclk, cyc, 100.0 * double(cp.rdclk) / double(cyc ? cyc : 1));
  if (w2) std::printf("second SDRAM: %" PRIu64 " reads, %" PRIu64 " writes at the pins; missing %d\n", sd2.reads, sd2.writes, int(t->sd2_missing));
  delete t;
  return 0;
}
