// build: m3_93c46 verilated twice (-GLOAD=1 -GDUMP=1 -GT_WP=0), --prefix VeeA without and VeeB with +define+M3_NVSAVE=1
// lockstep: m3_93c46 as built (A) vs with M3_NVSAVE (B, port A shared): do_o must match every clock,
// and B's dump port must give what A's array holds (read back through READ at the end)
#include "VeeA.h"
#include "VeeB.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>
static int lop[4], lad[4], half = 3;
static VeeA *a; static VeeB *b; static uint64_t rng = 12345; static long errs = 0, clk = 0, ones = 0;
static uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return uint32_t(rng); }
static void set(int cs, int sk, int di) { a->cs = b->cs = cs; a->sk = b->sk = sk; a->di = b->di = di; }
static void tick() {
  a->clk = b->clk = 0; a->eval(); b->eval(); a->clk = b->clk = 1; a->eval(); b->eval(); clk++;
  if (a->do_o != b->do_o) { if (errs++ < 1) std::printf("clk %ld: do A %d B %d; cmds %d/%02x %d/%02x %d/%02x %d/%02x half %d\n", clk, a->do_o, b->do_o, lop[0], lad[0], lop[1], lad[1], lop[2], lad[2], lop[3], lad[3], half); }
  ones += a->do_o;
}

static void bit(int d) { set(1, 0, d); for (int i = 0; i < half; i++) tick(); set(1, 1, d); for (int i = 0; i < half; i++) tick(); }

static void cmd(int op, int ad, int nd, uint16_t data) {
  for (int i = 3; i > 0; i--) { lop[i] = lop[i-1]; lad[i] = lad[i-1]; } lop[0] = op; lad[0] = ad;
  set(0, 0, 0); for (int i = 0; i < 4; i++) tick();
  bit(1); bit(op >> 1); bit(op & 1); for (int i = 5; i >= 0; i--) bit((ad >> i) & 1);
  for (int i = 15; i >= 0 && nd; i--) bit((data >> i) & 1);
  if (op == 2) for (int i = 0; i < 17; i++) bit(0);        // READ: clock the word out
  set(0, 0, 0); for (int i = 0; i < 4; i++) tick();
  set(1, 0, 0); for (int i = 0; i < 40; i++) tick();     // CS high: ready/busy
  set(0, 0, 0); for (int i = 0; i < 4; i++) tick();
}
int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  if (argc > 1) rng ^= uint64_t(atoi(argv[1])) * 0x9E3779B97F4A7C15ull;
  a = new VeeA; b = new VeeB;
  a->rst_n = b->rst_n = 0; set(0, 0, 0); a->ld_we = b->ld_we = 0; a->dump_a = b->dump_a = 0;
  for (int i = 0; i < 4; i++) tick(); a->rst_n = b->rst_n = 1;
  // the loader's image
  for (int w = 0; w < 64; w++) { a->ld_we = b->ld_we = 1; a->ld_a = b->ld_a = w; a->ld_d = b->ld_d = uint16_t(rnd()); tick(); }
  a->ld_we = b->ld_we = 0; tick();
  for (int n = 0; n < 4000; n++) {
    half = 1 + rnd() % 4;
    int k = rnd() % 10;
    if (k < 4) cmd(2, rnd() & 63, 0, 0);                         // READ
    else if (k < 6) cmd(1, rnd() & 63, 1, uint16_t(rnd()));      // WRITE
    else if (k == 6) cmd(3, rnd() & 63, 0, 0);                   // ERASE
    else if (k == 7) cmd(0, rnd() % 10 < 7 ? 0x30 : 0x00, 0, 0); // EWEN mostly, EWDS sometimes
    else if (k == 8 && rnd() % 8 == 0) cmd(0, rnd() & 1 ? 0x10 : 0x20, 1, uint16_t(rnd())), [](){ for (int i = 0; i < 300; i++) tick(); }(); // WRAL / ERAL, then the busy time (the game polls it; the sweep is 192 clocks)
    // the dump port read now and then, as the save would
    b->dump_a = rnd() & 63;
  }
  cmd(0, 0x30, 0, 0);
  // the end: B's dump port against READs of A
  long derr = 0;
  for (int w = 0; w < 64; w++) {
    b->dump_a = w; tick(); tick(); uint16_t dq = b->dump_q;
    // READ word w on A, collecting its 16 bits after the dummy 0
    set(0, 0, 0); tick(); half = 2;
    bit(1); bit(1); bit(0); for (int i = 5; i >= 0; i--) bit((w >> i) & 1);
    uint16_t v = 0;
    for (int i = 0; i < 16; i++) { bit(0); v = uint16_t((v << 1) | a->do_o); }
    set(0, 0, 0); for (int i = 0; i < 4; i++) tick();
    if (v != dq && derr++ < 5) std::printf("word %d: A READ %04x B dump %04x\n", w, v, dq);
  }
  std::printf("%ld clocks, do_o ones %ld, do mismatches %ld, dump mismatches %ld -> %s\n", clk, ones, errs, derr, (errs || derr) ? "FAIL" : "PASS");
  return (errs || derr) ? 1 : 0;
}
