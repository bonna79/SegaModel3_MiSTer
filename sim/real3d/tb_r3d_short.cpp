// SPDX-License-Identifier: GPL-3.0-or-later
//
// Sega Model 3 core for MiSTer FPGA
//
// ---------------------------------------------------------------------------
//
// The short kernels (r3d_geo MDL_SHORT / CULLT_SHORT) against the long ones on r3d_vpu with the set-up output ROM
// (SU_ROM, XK) and the guard flags (GRD), operands chosen to break them: signed zeros, subnormals, values at the
// guard's exponent limits, Inf, NaN, products that overflow or flush, and a stack top whose column 3 is not
// (+0 +0 +0 1).
//   MODELS / MODEL: the stack top goes in through stack slot 0 and K_COPYB (so the flags see a kernel's writes), CO and
//   PR as r3d_geo loads them (CO = diag(d0 d1 d2 1), PR with Supermodel's projection's zeros and constants). The guard
//   is the hardware's g_top flags and the d test (exponent below 191), checked against the words read back. Every TR /
//   BC_TR / BC_VP word must match whenever the guard holds; the cases where it does not are counted, with how many
//   differ (what the guard is for).
//   CULLTS / CULLT: u0-u2 into BC_CU through the external port, PA / PB / PC with M_VPK's zero lanes; with the guard
//   (g_cu: u1, u2 finite) t must match but for a zero's sign, and the verdict rlt(r, t) for every r tried.
//   Vr3d_vpu N  (N cases of each)

#include "Vr3d_vpu.h"
#include "Vr3d_vpu___024root.h"
#include "verilated.h"
#include "r3d_ucode.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>

using namespace r3d_uc;
static Vr3d_vpu *t;
static void tick() { t->clk = 0; t->eval(); t->clk = 1; t->eval(); }
static void wr(unsigned l, unsigned a, uint32_t v) {
  for (int k = 0; k < 4; k++) t->ext_wdata[k] = 0;
  t->ext_we = 1u << l; t->ext_waddr = a; t->ext_wdata[l] = v; tick(); t->ext_we = 0;
}
static void wbc(unsigned bank, unsigned a, uint32_t v) {
  t->ext_bwe = 1; t->ext_bbank = bank; t->ext_baddr = a; t->ext_bdata = v; tick(); t->ext_bwe = 0;
}
static void run(unsigned entry, unsigned spa) {
  t->start = 1; t->entry = entry; t->sp_a = spa; t->sp_d = 0; tick(); t->start = 0;
  while (t->busy) tick();
  for (int k = 0; k < 4; k++) tick();
}
#define RF(L) rp->r3d_vpu__DOT__g_lane__BRA__##L##__KET____DOT__u_rfa__DOT__g_m10k__DOT__m
#define BC(B) rp->r3d_vpu__DOT__g_bank__BRA__##B##__KET____DOT__u_m0__DOT__g_m10k__DOT__m
static uint32_t rf(int l, int r) {
  auto *rp = t->rootp;
  switch (l) { case 0: return RF(0)[r]; case 1: return RF(1)[r]; case 2: return RF(2)[r]; default: return RF(3)[r]; }
}
static uint32_t bcr(int b, int e) {
  auto *rp = t->rootp;
  switch (b) { case 0: return BC(0)[e]; case 1: return BC(1)[e]; case 2: return BC(2)[e]; default: return BC(3)[e]; }
}
static unsigned ex(uint32_t x) { return (x >> 23) & 0xff; }
static bool fin(uint32_t x) { return ex(x) != 0xff; }
static bool isz(uint32_t x) { return (x & 0x7fffffffu) == 0; }
static bool rlt(uint32_t r, uint32_t b) {   // r3d_geo rlt: r >= 0
  bool nan = ex(b) == 0xff && (b & 0x7fffff);
  return !(b >> 31) && !nan && (r & 0x7fffffffu) < (b & 0x7fffffffu);
}

static std::mt19937 rng(20261231);
static bool g_safe = false;   // "safe": guarded operands drawn only inside the guard (the region MODELS / CULLTS run in)
static uint32_t pick1(unsigned lim);
static uint32_t pick(unsigned lim) {
  uint32_t v;
  do v = pick1(lim); while (g_safe && lim && ((v >> 23) & 0xff) >= lim);
  return v;
}
static uint32_t pick1(unsigned lim) {
  // lim: the guard's exponent limit for this operand (0: no guard, any value)
  unsigned c = rng() % 32;
  uint32_t s = (rng() & 1u) << 31, m = rng() & 0x7fffffu;
  if (c == 0) return s;                                         // +-0
  if (c == 1) return s | 0x7f800000u;                           // +-Inf
  if (c == 2) return 0x7f800000u | (m | 1u) | s;                // NaN, any payload
  if (c == 3) return s | (m | 1u);                              // subnormal
  if (c == 4) return s | (254u << 23) | m;                      // the largest exponent
  if (c == 5 && lim) return s | ((lim - 2 + rng() % 4) << 23) | m;   // at the guard's limit, either side
  if (c == 6) return s | ((1 + rng() % 8) << 23) | m;           // tiny: products and sums flush
  if (c == 7) return s | (0x3f800000u) ;                        // +-1
  if (c < 20) return s | ((127 - 40 + rng() % 81) << 23) | m;   // ordinary
  return s | ((1 + rng() % 254) << 23) | m;                     // any normal
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  long const n = argc > 1 ? std::atol(argv[1]) : 20000;
  g_safe = argc > 2 && std::strcmp(argv[2], "safe") == 0;
  if (g_safe) rng.seed(19961224);
  t = new Vr3d_vpu;
  t->rst = 1; t->start = 0; t->ext_we = 0; t->ext_bwe = 0; t->ext_raddr = 0; t->own_in = 0;
  for (int l = 0; l < 4; l++) t->sa_data[l] = 0;
  tick(); tick(); t->rst = 0; tick();
  static uint32_t const K[8] = {0x00000000u, 0x3f800000u, 0x3f000000u, 0x437f0000u, 0x47c34f80u, 0xbf800000u, 0x40000000u, 0x358637bdu};
  for (int k = 0; k < 8; k++) wbc(1, R_BC_K + k, K[k]);

  // ---- MODELS against MODEL
  uint64_t safe = 0, unsafe = 0, unsafe_diff = 0, bad = 0, flag_bad = 0, words = 0;
  for (long it = 0; it < n; it++) {
    uint32_t S[4][4], d[3], P[4];
    for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) S[i][j] = pick(190);
    bool c3x = g_safe || rng() % 8 != 0;           // column 3 exact in most cases (always under "safe")
    for (int i = 0; i < 4; i++) S[i][3] = (i == 3) ? 0x3f800000u : 0u;
    if (!c3x) { int i = rng() % 4; uint32_t alt[5] = {0x80000000u, 0x7fc00000u, 0x40000000u, 0x00000001u, 0x3f800001u}; S[i][3] = alt[rng() % 5]; if (i == 3 && S[i][3] == 0x40000000u) S[i][3] = 0xbf800000u; }
    for (int k = 0; k < 3; k++) d[k] = pick(191);
    for (int k = 0; k < 4; k++) P[k] = pick(0);      // P00 P20 P11 P21: no guard
    uint32_t CO[4][4] = {}, PR[4][4] = {};
    for (int k = 0; k < 3; k++) CO[k][k] = d[k];
    CO[3][3] = 0x3f800000u;
    PR[0][0] = P[0]; PR[2][0] = P[1]; PR[1][1] = P[2]; PR[2][1] = P[3];
    PR[2][3] = 0xbf800000u; PR[3][2] = 0x3a83126fu;
    for (int i = 0; i < 4; i++) for (int l = 0; l < 4; l++) {
      wr(l, 128 + i, S[i][l]);                     // stack slot 0, row i, lane = column
      wr(l, R_CO + i, CO[i][l]);
      wr(l, R_PR + i, PR[i][l]);
    }
    run(K_COPYB, 0);                               // the stack top into BC_TOP, as r3d_geo's M_MODEL0
    // the guard from the words (BC_TOP after the copy, which flushes subnormals and makes NaNs canonical)
    bool gt = true;
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) {
      uint32_t w = bcr(j, R_BC_TOP + i);
      gt &= (j < 3) ? (ex(w) < 190) : (w == ((i == 3) ? 0x3f800000u : 0u));
    }
    bool gflags = t->g_top == 0xffff;
    if (gflags != gt) { if (flag_bad < 5) std::printf("case %ld: g_top %04X against the words %d\n", it, t->g_top, gt); flag_bad++; }
    bool gd = ex(d[0]) < 191 && ex(d[1]) < 191 && ex(d[2]) < 191;
    bool g = gflags && gd;
    uint32_t out[2][3][4][4];
    for (int pass = 0; pass < 2; pass++) {
      for (int i = 0; i < 4; i++) for (int l = 0; l < 4; l++) {
        wr(l, R_TR + i, 0x7fc00011u);
        wbc(l, R_BC_TR + i, 0x7fc00012u);
        wbc(l, R_BC_VP + i, 0x7fc00013u);
      }
      run(pass ? K_MODELS : K_MODEL, 0);
      for (int i = 0; i < 4; i++) for (int l = 0; l < 4; l++) {
        out[pass][0][i][l] = rf(l, R_TR + i); out[pass][1][i][l] = bcr(l, R_BC_TR + i); out[pass][2][i][l] = bcr(l, R_BC_VP + i);
      }
    }
    int diff = 0;
    for (int q = 0; q < 3; q++) for (int i = 0; i < 4; i++) for (int l = 0; l < 4; l++) { words++; diff += out[0][q][i][l] != out[1][q][i][l]; }
    if (g) {
      safe++;
      if (diff) {
        if (bad < 6) {
          std::printf("case %ld (guard holds): %d words differ\n", it, diff);
          for (int q = 0; q < 3; q++) for (int i = 0; i < 4; i++) for (int l = 0; l < 4; l++)
            if (out[0][q][i][l] != out[1][q][i][l])
              std::printf("  %s row %d lane %d: MODEL %08X MODELS %08X\n", q == 0 ? "TR" : q == 1 ? "BC_TR" : "BC_VP", i, l, out[0][q][i][l], out[1][q][i][l]);
          std::printf("  S %08X %08X %08X %08X / %08X %08X %08X %08X / %08X %08X %08X %08X / %08X %08X %08X %08X d %08X %08X %08X P %08X %08X %08X %08X\n",
                      S[0][0], S[0][1], S[0][2], S[0][3], S[1][0], S[1][1], S[1][2], S[1][3], S[2][0], S[2][1], S[2][2], S[2][3],
                      S[3][0], S[3][1], S[3][2], S[3][3], d[0], d[1], d[2], P[0], P[1], P[2], P[3]);
        }
        bad++;
      }
    } else { unsafe++; unsafe_diff += diff != 0; }
  }
  std::printf("MODELS against MODEL: %ld cases, %llu words; guard holds in %llu, words different there %llu cases; "
              "guard off in %llu (%llu of them differ: MODEL is taken); flags against the words: %llu wrong\n",
              n, (unsigned long long)words, (unsigned long long)safe, (unsigned long long)bad, (unsigned long long)unsafe,
              (unsigned long long)unsafe_diff, (unsigned long long)flag_bad);

  // ---- CULLTS against CULLT
  uint64_t csafe = 0, cunsafe = 0, cunsafe_diff = 0, cbad = 0, cflag_bad = 0;
  for (long it = 0; it < n; it++) {
    uint32_t u[3], A[4], B[4], C[4];
    for (int k = 0; k < 3; k++) u[k] = pick(k ? 255 : 0);   // u1, u2 finite under "safe"
    for (int l = 0; l < 4; l++) { A[l] = pick(0); B[l] = (l & 1) ? 0u : pick(0); C[l] = (l & 1) ? pick(0) : 0u; }
    for (int k = 0; k < 3; k++) wbc(k, R_BC_CU, u[k]);
    for (int l = 0; l < 4; l++) { wr(l, R_PA, A[l]); wr(l, R_PB, B[l]); wr(l, R_PC, C[l]); }
    bool g = (t->g_cu == 3);
    bool gw = fin(u[1]) && fin(u[2]);
    if (g != gw) { if (cflag_bad < 5) std::printf("cull case %ld: g_cu %d against the words %d\n", it, t->g_cu, gw); cflag_bad++; }
    uint32_t ct[2][4];
    for (int pass = 0; pass < 2; pass++) {
      for (int l = 0; l < 4; l++) wr(l, R_CT, 0x7fc00021u);
      run(pass ? K_CULLTS : K_CULLT, 0);
      for (int l = 0; l < 4; l++) ct[pass][l] = rf(l, R_CT);
    }
    bool same = true;
    for (int l = 0; l < 4; l++) {
      bool eq = ct[0][l] == ct[1][l] || (isz(ct[0][l]) && isz(ct[1][l]));
      for (int k = 0; k < 6 && eq; k++) {
        uint32_t r = (k == 0) ? 0u : (k == 1) ? (ct[0][l] & 0x7fffffffu) : (k == 2) ? ((ct[0][l] & 0x7fffffffu) - 1) : pick(0) & 0x7fffffffu;
        eq &= rlt(r, ct[0][l]) == rlt(r, ct[1][l]);
      }
      same &= eq;
    }
    if (g) {
      csafe++;
      if (!same) {
        if (cbad < 6) std::printf("cull case %ld (guard holds): t %08X %08X %08X %08X against %08X %08X %08X %08X (u %08X %08X %08X)\n", it,
                                  ct[0][0], ct[0][1], ct[0][2], ct[0][3], ct[1][0], ct[1][1], ct[1][2], ct[1][3], u[0], u[1], u[2]);
        cbad++;
      }
    } else { cunsafe++; cunsafe_diff += !same; }
  }
  std::printf("CULLTS against CULLT: %ld cases; guard holds in %llu, a t or verdict different there in %llu; guard off in %llu "
              "(%llu of them differ: CULLT is taken); flags against the words: %llu wrong\n",
              n, (unsigned long long)csafe, (unsigned long long)cbad, (unsigned long long)cunsafe,
              (unsigned long long)cunsafe_diff, (unsigned long long)cflag_bad);
  delete t;
  return (bad || cbad || flag_bad || cflag_bad) ? 1 : 0;
}
