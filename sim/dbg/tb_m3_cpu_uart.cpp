// bench for m3_cpu_uart (format DC): random stimulus, reference model, UART decoded end to end
#include "Vm3_cpu_uart.h"
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <vector>
#include <string>
#include <deque>
#include <algorithm>
static uint64_t rs;
static uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)rs; }
struct LRU { int n; std::deque<uint32_t> l; bool access(uint32_t p) { auto it = std::find(l.begin(), l.end(), p);
  bool hit = it != l.end(); if (hit) l.erase(it); l.push_front(p); if ((int)l.size() > n) l.pop_back(); return hit; } };
int main(int argc, char **argv) {
  int seed = argc > 1 ? atoi(argv[1]) : 1; int game = argc > 2 ? atoi(argv[2]) : 1; long N = argc > 3 ? atol(argv[3]) : 400000;
  rs = 0x9E3779B97F4A7C15ull * (seed + 1);
  Vm3_cpu_uart t; t.clk = 0; t.rst_n = 0; t.game = game;
  // reference
  uint64_t ret = 0, idle = 0, win = 0, dtlb = 0, itlb = 0, utlb = 0, acc = 0, m4 = 0, m8 = 0, dmw = 0, fend = 0, vbl = 0;
  bool r_idle = false, r_win = false;
  LRU l4{4}, l8{8};
  // windows (byte PCs) per game
  std::vector<std::pair<uint32_t,uint32_t>> wi, ww;
  if (game == 1) { wi = {{0x4C6CC,0x4C6D4},{0x4C73C,0x4C744},{0x4C754,0x4C760}}; ww = {{0x2B64,0x2B7C},{0x52A4,0x52C4}}; }
  if (game == 2) { wi = {{0x7887C,0x78894},{0x78928,0x78930}}; ww = {{0x6F468,0x6F4DC},{0x6F50C,0x6F558}}; }
  auto inw = [](const std::vector<std::pair<uint32_t,uint32_t>> &w, uint32_t pc) { uint32_t p = (pc >> 2) & 0x3FFFF;
    for (auto &x : w) if (p >= ((x.first >> 2) & 0x3FFFF) && p <= ((x.second >> 2) & 0x3FFFF)) return true; return false; };
  std::vector<uint32_t> pool(12); for (auto &p : pool) p = rnd() & 0xFFFFF;
  bool pend = false; int pwait = 0;
  // UART decode (DIVISOR 4)
  const int D = 4; int st = 0, cnt = 0, bit = 0; uint8_t sh = 0; std::string line; std::vector<std::string> lines;
  auto tick = [&]() { t.clk = 1; t.eval(); t.clk = 0; t.eval();
    // decode tx at clock rate
    int tx = t.uart_tx;
    if (st == 0) { if (!tx) { st = 1; cnt = D + D / 2; bit = 0; sh = 0; } }
    else if (--cnt == 0) { if (bit < 8) { sh |= (tx & 1) << bit; bit++; cnt = D; } else { st = 0;
        if (sh == '\n') { lines.push_back(line); line.clear(); } else if (sh != '\r') line += (char)sh; } } };
  for (int i = 0; i < 10; i++) tick();
  t.rst_n = 1;
  for (long c = 0; c < N + 60000; c++) {
    bool live = c < N;
    // inputs this clock
    t.rt_valid = 0; t.f_end = 0; t.vblank_start = 0; t.ev = 0; t.ev_mmu = 0; t.t_dreq = 0; t.t_dxlp = 0; t.t_dxgo = 0;
    if (live) {
      if (rnd() % 3 == 0) { t.rt_valid = 1; uint32_t pc;
        int k = rnd() % 8;
        auto &w = (k < 3) ? wi : ww;
        if (k < 6 && !w.empty()) { auto &x = w[rnd() % w.size()]; pc = x.first + 4 * (rnd() % ((x.second - x.first) / 4 + 2)) - (rnd() % 2) * 4; }
        else pc = rnd() & 0xFFFFC;
        if (rnd() % 4 == 0) pc |= (rnd() & 0xFFF) << 20;     // high bits must not matter
        t.rt_pc = pc; }
      if (rnd() % 97 == 0) t.f_end = 1;
      if (rnd() % 89 == 0) t.vblank_start = 1;
      t.ev = rnd() & 0xFF; t.ev_mmu = rnd() & 0x3F;
      // the request trace, by the D-cache's XLP protocol
      if (pend) { if (pwait-- <= 0) { pend = false; if (rnd() % 5) { t.t_dxgo = 1; uint32_t p = pool[rnd() % pool.size()]; t.t_dxpa = p; l4.access(p) ? 0 : m4++; l8.access(p) ? 0 : m8++; acc++; }
          // else a drop (d_xcan, not watched): no event
          if (rnd() % 2) { t.t_dreq = 1; uint32_t p = pool[rnd() % pool.size()]; t.t_daddr_pg = p; acc++; l4.access(p) ? 0 : m4++; l8.access(p) ? 0 : m8++; } } }
      else if (rnd() % 10 < 7) { t.t_dreq = 1; uint32_t p = (rnd() % 3) ? pool[rnd() % 6] : pool[rnd() % pool.size()];
        t.t_daddr_pg = p;
        if (rnd() % 6 == 0) { t.t_dxlp = 1; pend = true; pwait = rnd() % 6; t.t_daddr_pg = rnd() & 0xFFFFF; }   // page unknown: d_addr's page is garbage
        else { acc++; l4.access(p) ? 0 : m4++; l8.access(p) ? 0 : m8++; } }
      if (rnd() % 50 == 0) pool[rnd() % pool.size()] = rnd() & 0xFFFFF;
    } else if (c == N) { t.rt_valid = 1; t.rt_pc = 0x100; }   // a last retirement outside every window
    // reference counters (state before this clock's edge, as the registers count)
    if (r_idle) idle++; if (r_win) win++;
    if (t.rt_valid) { ret++; r_idle = inw(wi, t.rt_pc); r_win = inw(ww, t.rt_pc); }
    fend += t.f_end; vbl += t.vblank_start; dtlb += t.ev_mmu & 1; itlb += (t.ev_mmu >> 1) & 1; utlb += (t.ev_mmu >> 4) & 1; dmw += (t.ev >> 5) & 1;
    tick();
  }
  // the last full report
  std::vector<uint32_t> w(12, 0); int got = 0, nrep = 0; uint32_t prev_seq = 0xFFFFFFFF; bool seqok = true;
  for (size_t i = 0; i < lines.size(); i++) { auto &s = lines[i];
    if (s.size() != 11 || s[0] != 'B' || s[2] != ' ') { printf("bad line '%s'\n", s.c_str()); return 1; }
    int k = s[1] <= '9' ? s[1] - '0' : s[1] - 'A' + 10; uint32_t v = strtoul(s.c_str() + 3, 0, 16);
    if (k == 0) { got = 0; std::fill(w.begin(), w.end(), 0); uint32_t sq = v & 0xFFFF; if (prev_seq != 0xFFFFFFFF && sq != ((prev_seq + 1) & 0xFFFF)) seqok = false; prev_seq = sq; }
    w[k] = v; got |= 1 << k; if (got == 0xFFF) nrep++; }
  if (got != 0xFFF) { printf("no full last report\n"); return 1; }
  if (getenv("DUMP")) { FILE *f = fopen(getenv("DUMP"), "w"); for (auto &s : lines) fprintf(f, "%s\r\n", s.c_str()); fclose(f); }
  uint32_t exp[12] = { 0xDC000000u | (uint32_t)(game << 16), (uint32_t)(((fend & 0xFFFF) << 16) | (vbl & 0xFFFF)), (uint32_t)ret, (uint32_t)idle, (uint32_t)win,
    (uint32_t)dtlb, (uint32_t)itlb, (uint32_t)utlb, (uint32_t)acc, (uint32_t)m4, (uint32_t)(getenv("LRU8") ? m8 : 0), (uint32_t)dmw };
  const char *nm[12] = {"B0 hdr","B1 fend|vbl","B2 ret","B3 idle","B4 dmawait","B5 dtlb","B6 itlb","B7 utlb","B8 acc","B9 m4","BA m8","BB dmw"};
  int bad = 0;
  for (int k = 0; k < 12; k++) { uint32_t got_v = k == 0 ? (w[0] & 0xFFFF0000u) : w[k];
    if (got_v != exp[k]) { printf("MISMATCH %s: core %08X ref %08X\n", nm[k], got_v, exp[k]); bad++; } }
  printf("seed %d game %d: %d reports, seq %s, acc %lu m4 %lu m8 %lu idle %lu win %lu -> %s\n", seed, game, nrep, seqok ? "ok" : "BAD",
    (unsigned long)acc, (unsigned long)m4, (unsigned long)m8, (unsigned long)idle, (unsigned long)win, (bad || !seqok) ? "FAIL" : "PASS");
  return (bad || !seqok) ? 1 : 0;
}
