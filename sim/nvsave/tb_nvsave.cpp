// tb_nvsave: m3_nvsave against a model SDRAM port (4-word bursts, random latency) and a 93C46 dump port.
// Main's upload: address 0, then +2 a word after a random gap; the word is taken (hps_io's fp_dout) just before
// the address moves, as hps_io does at each strobe. Every word of the 131,200-byte file is checked.
#include "Vm3_nvsave.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <deque>
static uint16_t bk(uint32_t w) { uint32_t x = w * 2654435761u ^ 0x5a5a1234u; x ^= x >> 13; return (uint16_t)(x ^ (x >> 7)); }
static uint16_t ee(uint32_t a) { return (uint16_t)(0xE000 | (a * 37 + 5)); }
static uint64_t rng = 88172645463325252ull;
static uint32_t rnd(uint32_t n) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng % n); }
int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  int gmin = argc > 1 ? atoi(argv[1]) : 20, gmax = argc > 2 ? atoi(argv[2]) : 60, lmax = argc > 3 ? atoi(argv[3]) : 120;
  rng ^= (uint64_t)(argc > 4 ? atoi(argv[4]) : 1) * 0x9E3779B97F4A7C15ull;
  int idle = argc > 5 ? atoi(argv[5]) : 40000, first = argc > 6 ? atoi(argv[6]) : 40;
  Vm3_nvsave *t = new Vm3_nvsave;
  const uint32_t BASEW = 0x6200000 / 2;
  int lat = -1; uint32_t req_a = 0; uint16_t eeq = 0xffff; uint8_t ee_a_d = 0;
  long cyc = 0, errs = 0, reqs = 0;
  auto tick = [&]() {
    // SDRAM port: one request at a time, ack after a random latency, p_dout at ack
    t->p_ack = 0;
    if (t->p_req) {
      if (lat < 0) { lat = 1 + rnd(lmax); req_a = t->p_addr; reqs++; if (req_a & 3) { printf("unaligned %x\n", req_a); errs++; } }
      else if (lat-- == 0) {
        uint32_t w0 = req_a - BASEW; uint64_t d = 0;
        for (int k = 0; k < 4; k++) d |= (uint64_t)bk(w0 + k) << (16 * k);
        t->p_dout = d; t->p_ack = 1; lat = -1;
      }
    }
    t->ee_q = eeq;
    t->clk = 0; t->eval(); t->clk = 1; t->eval();
    eeq = ee(ee_a_d & 63); ee_a_d = t->ee_a;   // registered dump: q of the address a clock earlier
    cyc++;
  };
  t->rst = 1; t->up = 0; t->addr = 0; t->bk_wr = 0; t->ee_wr = 0;
  for (int i = 0; i < 5; i++) tick();
  t->rst = 0; tick();
  // request: a backup write raises req
  if (t->req) { printf("req before any write\n"); errs++; }
  t->bk_wr = 1; tick(); t->bk_wr = 0; for (int i = 0; i < 3; i++) tick();
  if (!t->req) { printf("no req after a backup write\n"); errs++; }
  for (int pass = 0; pass < 2; pass++) {
    for (int i = 0; i < idle; i++) tick();   // between saves: the refresh holds lines 0-3
    t->addr = 0; t->up = 1;
    for (int i = 0; i < first; i++) tick();   // Main's first read: two HPS commands after the upload starts
    if (t->up && t->req) { printf("req during upload\n"); errs++; }
    const uint32_t N = 131200 / 2;
    for (uint32_t w = 0; w < N; w++) {
      t->addr = w * 2;
      int g = gmin + (int)rnd(gmax - gmin + 1);
      for (int i = 0; i < g; i++) tick();
      uint16_t exp = w < 0x10000 ? bk(w) : ee(w - 0x10000);
      if (t->din != exp) { if (errs < 10) printf("pass %d word %x: %04x expected %04x\n", pass, w, t->din, exp); errs++; }
    }
    t->up = 0; t->addr = 0; for (int i = 0; i < 10; i++) tick();
    if (t->req) { printf("req after upload without a write\n"); errs++; }
    t->ee_wr = 1; tick(); t->ee_wr = 0; for (int i = 0; i < 3; i++) tick();
    if (!t->req) { printf("no req after an EEPROM write\n"); errs++; }
  }
  printf("gap %d-%d lat 1-%d: %ld clocks, %ld bursts, %ld errors -> %s\n", gmin, gmax, lmax, cyc, reqs, errs, errs ? "FAIL" : "PASS");
  delete t; return errs ? 1 : 0;
}
