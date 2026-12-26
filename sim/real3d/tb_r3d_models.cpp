// SPDX-License-Identifier: GPL-3.0-or-later
//
// Sega Model 3 core for MiSTer FPGA
//
// ---------------------------------------------------------------------------
//
// fps4 geo2 D: MODELS (the model set-up without its structural zero terms, r3d_geo MDL_SHORT) against MODEL on
// r3d_vpu with the set-up output ROM, word for word: TR (lane registers), BC_TR and BC_VP (broadcast entries), on
// random stacks, coordinate matrices and Supermodel projections laid out as r3d_geo loads them (CO and PR's zero
// entries +0, PR's constant lanes as M_FRI1 writes them, column 3 of the stack (+0 +0 +0 1)). Operands: signed zeros,
// small integers, and random magnitudes over 2^-60..2^60 (some products of three overflow: counted apart); --wide also over the whole
// exponent range (overflow to infinity, then MODEL's NaN where MODELS keeps the infinity: counted apart).
//   Vr3d_vpu N [--wide]

#include "Vr3d_vpu.h"
#include "Vr3d_vpu___024root.h"
#include "verilated.h"
#include "r3d_ucode.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>

using namespace r3d_uc;
static uint32_t fb(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static float bf(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }
static Vr3d_vpu *t;
static void tick() { t->clk = 0; t->eval(); t->clk = 1; t->eval(); }
static void wr(unsigned l, unsigned a, uint32_t v) {
  for (int k = 0; k < 4; k++) t->ext_wdata[k] = 0;
  t->ext_we = 1u << l; t->ext_waddr = a; t->ext_wdata[l] = v; tick(); t->ext_we = 0;
}
static void wbc(unsigned bank, unsigned a, uint32_t v) {
  t->ext_bwe = 1; t->ext_bbank = bank; t->ext_baddr = a; t->ext_bdata = v; tick(); t->ext_bwe = 0;
}
static void run(unsigned entry) {
  t->start = 1; t->entry = entry; t->sp_a = 0; t->sp_d = 0; tick(); t->start = 0;
  while (t->busy) tick();
  for (int k = 0; k < 4; k++) tick();
}
static uint32_t rf(int l, int r) {
  auto *rp = t->rootp;
  switch (l) {
    case 0: return rp->r3d_vpu__DOT__g_lane__BRA__0__KET____DOT__u_rfa__DOT__g_m10k__DOT__m[r];
    case 1: return rp->r3d_vpu__DOT__g_lane__BRA__1__KET____DOT__u_rfa__DOT__g_m10k__DOT__m[r];
    case 2: return rp->r3d_vpu__DOT__g_lane__BRA__2__KET____DOT__u_rfa__DOT__g_m10k__DOT__m[r];
    default: return rp->r3d_vpu__DOT__g_lane__BRA__3__KET____DOT__u_rfa__DOT__g_m10k__DOT__m[r];
  }
}
static uint32_t bcr(int b, int e) {
  auto *rp = t->rootp;
  switch (b) {
    case 0: return rp->r3d_vpu__DOT__g_bank__BRA__0__KET____DOT__u_m0__DOT__g_m10k__DOT__m[e];
    case 1: return rp->r3d_vpu__DOT__g_bank__BRA__1__KET____DOT__u_m0__DOT__g_m10k__DOT__m[e];
    case 2: return rp->r3d_vpu__DOT__g_bank__BRA__2__KET____DOT__u_m0__DOT__g_m10k__DOT__m[e];
    default: return rp->r3d_vpu__DOT__g_bank__BRA__3__KET____DOT__u_m0__DOT__g_m10k__DOT__m[e];
  }
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  long const n = argc > 1 ? std::atol(argv[1]) : 10000;
  bool const wide = argc > 2 && std::string(argv[2]) == "--wide";
  t = new Vr3d_vpu;
  t->rst = 1; t->start = 0; t->ext_we = 0; t->ext_bwe = 0; t->ext_raddr = 0; tick(); tick(); t->rst = 0; tick();
  for (int l = 0; l < 4; l++) t->sa_data[l] = 0;
  std::mt19937 rng(12345);
  auto val = [&](bool w) -> uint32_t {
    unsigned const c = rng() % 16;
    if (c == 0) return 0x00000000u;
    if (c == 1) return 0x80000000u;
    if (c == 2) return fb(float(int(rng() % 9) - 4));
    uint32_t const s = (rng() & 1) << 31, m = rng() & 0x7fffff;
    uint32_t const e = w ? 1 + rng() % 254 : 127 - 60 + rng() % 121;
    return s | (e << 23) | m;
  };
  // the constant registers MODEL's set-up never reads but the kernels' broadcast constants: K at bank 1
  for (int k = 0; k < 8; k++) {
    static uint32_t const K[8] = {0x00000000u, 0x3f800000u, 0x3f000000u, 0x437f0000u, 0x47c34f80u, 0xbf800000u, 0x40000000u, 0x358637bdu};
    wbc(1, R_BC_K + k, K[k]);
  }
  uint64_t bad = 0, bad_nf = 0, cases_nf = 0, words = 0;
  for (long it = 0; it < n; it++) {
    bool const w = wide && (it & 1);
    uint32_t S[4][4], CO[4][4], PR[4][4];
    for (int i = 0; i < 3; i++) { for (int j = 0; j < 3; j++) S[i][j] = val(w); S[i][3] = 0; }
    for (int j = 0; j < 3; j++) S[3][j] = val(w);
    S[3][3] = 0x3f800000u;
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) CO[i][j] = 0;
    for (int j = 0; j < 3; j++) CO[j][j] = val(w);
    CO[3][3] = 0x3f800000u;
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) PR[i][j] = 0;
    PR[0][0] = val(w); PR[2][0] = val(w); PR[1][1] = val(w); PR[2][1] = val(w);
    PR[2][3] = 0xbf800000u; PR[3][2] = 0x3a83126fu;
    uint32_t out[2][3][4][4];
    for (int pass = 0; pass < 2; pass++) {
      for (int i = 0; i < 4; i++) for (int l = 0; l < 4; l++) {
        wr(l, 128 + i, S[i][l]);                 // stack slot 0 (sp_a 0): row i, lane = column
        wr(l, R_CO + i, CO[i][l]);
        wr(l, R_PR + i, PR[i][l]);
        wr(l, R_TR + i, 0x7fc00001u);           // stale words, overwritten by both kernels
        wbc(l, R_BC_TOP + i, S[i][l]);
        wbc(l, R_BC_TR + i, 0x7fc00002u);
        wbc(l, R_BC_VP + i, 0x7fc00003u);
      }
      run(pass ? K_MODELS : K_MODEL);
      for (int i = 0; i < 4; i++) for (int l = 0; l < 4; l++) {
        out[pass][0][i][l] = rf(l, R_TR + i); out[pass][1][i][l] = bcr(l, R_BC_TR + i); out[pass][2][i][l] = bcr(l, R_BC_VP + i);
      }
    }
    bool nf = false;
    for (int q = 0; q < 3; q++) for (int i = 0; i < 4; i++) for (int l = 0; l < 4; l++)
      if (!std::isfinite(bf(out[0][q][i][l])) || !std::isfinite(bf(out[1][q][i][l]))) nf = true;
    cases_nf += nf;
    for (int q = 0; q < 3; q++) for (int i = 0; i < 4; i++) for (int l = 0; l < 4; l++) {
      words++;
      if (out[0][q][i][l] != out[1][q][i][l]) {
        if (nf) bad_nf++;
        else {
          if (bad < 10) std::printf("case %ld %s row %d lane %d: MODEL %08X MODELS %08X\n", it, q == 0 ? "TR" : q == 1 ? "BC_TR" : "BC_VP", i, l,
                                    out[0][q][i][l], out[1][q][i][l]);
          if (bad < 3) {
            for (int r = 0; r < 4; r++) std::printf("  tr row %d: %08X %08X %08X %08X   PR row %d: %08X %08X %08X %08X\n", r, out[0][0][r][0], out[0][0][r][1],
                                                    out[0][0][r][2], out[0][0][r][3], r, PR[r][0], PR[r][1], PR[r][2], PR[r][3]);
          }
          bad++;
        }
      }
    }
  }
  std::printf("MODELS against MODEL: %ld cases, %llu words, %llu different with every result finite; "
              "%llu cases with a non-finite result, %llu words different in them\n", n, (unsigned long long)words,
              (unsigned long long)bad, (unsigned long long)cases_nf, (unsigned long long)bad_nf);
  delete t;
  return bad ? 1 : 0;
}
