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
// The fetch predecode's fields that came from a second ppc_decode instance
// (FPA = 0, step 0), as flat tables of the raw word: opcode alone, or the
// extended opcode for opcodes 19 and 31, and two fields that also read rA = 0
// (a_used) and Rc (rc). The decoder's case structure was five or six LUT
// levels from i_data into the fetch queue (the R63 full builds' predecode
// path); a table of the opcode or the extended opcode, chosen by the opcode,
// is fewer. Generated from that decoder by an exhaustive sweep (every opcode,
// every extended opcode, both values of rA = 0 and Rc), and checked against
// it on every fetched word in simulation (ppc_core.sv). Regenerate it if
// ppc_decode changes. ROM recognition is off: the tables are logic.
//
// Each table word: [0] a_used, [1] b_used, [2] s_used, [3] x_from_s,
// [4] a_zero, [5] bsel = rB, [6] rc, [7] set_ca or oe, [8] fpw, [9] fhi,
// [10] fuc, [11] fdbl, [12] op = illegal, [15:13] y's immediate form,
// [20:16] result kind, [26:21] op, [27] a_used when rA != 0, [28] rc when
// Rc = 1 (ppc_core.sv's predecode, pd_t).

(* altera_attribute = "-name AUTO_ROM_RECOGNITION OFF" *)
module ppc_pdec (
  input  logic [31:0] w,
  input  logic [31:0] wp,             // (uap) w's register copy (ppc_icache i_dpd) for ubc's cells
  input  logic [31:0] wp2,            // (usp) the second copy (i_dpd2) for uac's and usp's cells
  output logic        ua, ub, us, xs, az, yreg, rc, xer, fpw, fhi, fuc, fdbl, ill,
  output logic [2:0]  immk,
  output logic [4:0]  rk,
  output logic [5:0]  op
);

  wire  [5:0]  opc = w[31:26];
  wire  [9:0]  x   = w[10:1];
  logic [28:0] vo, v19, v31, v;

  always_comb begin
      case (opc)
        6'd3: vo = 29'h04C00001;
        6'd7: vo = 29'h02680001;
        6'd8: vo = 29'h00200081;
        6'd10: vo = 29'h02402001;
        6'd11: vo = 29'h02200001;
        6'd12: vo = 29'h00000081;
        6'd13: vo = 29'h000000C1;
        6'd14: vo = 29'h08000010;
        6'd15: vo = 29'h08004010;
        6'd16, 6'd18: vo = 29'h04200020;
        6'd17: vo = 29'h04800020;
        6'd20: vo = 29'h11A4600D;
        6'd21: vo = 29'h11A4600C;
        6'd23: vo = 29'h11A4002E;
        6'd24: vo = 29'h0071200C;
        6'd25: vo = 29'h0071400C;
        6'd26: vo = 29'h0092200C;
        6'd27: vo = 29'h0092400C;
        6'd28: vo = 29'h0050204C;
        6'd29: vo = 29'h0050404C;
        6'd32, 6'd34, 6'd40, 6'd42: vo = 29'h0C400010;
        6'd33, 6'd35, 6'd41, 6'd43: vo = 29'h0C400000;
        6'd36, 6'd38, 6'd44: vo = 29'h0C600014;
        6'd37, 6'd39, 6'd45: vo = 29'h04600005;
        6'd46: vo = 29'h0C408010;
        6'd47: vo = 29'h0C608014;
        6'd48: vo = 29'h0C400110;
        6'd49: vo = 29'h04400101;
        6'd50: vo = 29'h0C400A10;
        6'd51: vo = 29'h04400A01;
        6'd52: vo = 29'h0C600410;
        6'd53: vo = 29'h04600401;
        6'd54: vo = 29'h0C600C10;
        6'd55: vo = 29'h04600C01;
        default: vo = 29'h05C01020;
      endcase
      case (x)
        10'd0, 10'd33, 10'd129, 10'd193, 10'd225, 10'd257, 10'd289, 10'd417, 10'd449: v19 = 29'h03E00020;
        10'd16, 10'd528: v19 = 29'h04200020;
        10'd50: v19 = 29'h04A00020;
        10'd150: v19 = 29'h05600020;
        default: v19 = 29'h05C01020;
      endcase
      case (x)
        10'd0: v31 = 29'h02200023;
        10'd4: v31 = 29'h04C00023;
        10'd8, 10'd136, 10'd520, 10'd552, 10'd648: v31 = 29'h102000A3;
        10'd10, 10'd138, 10'd522, 10'd650, 10'd778: v31 = 29'h100000A3;
        10'd11, 10'd523: v31 = 29'h12A80023;
        10'd19: v31 = 29'h03690020;
        10'd20, 10'd23, 10'd54, 10'd86, 10'd87, 10'd246, 10'd278, 10'd279, 10'd343, 10'd534, 10'd790: v31 = 29'h0C400032;
        10'd24: v31 = 29'h1141002E;
        10'd26: v31 = 29'h11C5002C;
        10'd28: v31 = 29'h1050002E;
        10'd32: v31 = 29'h02400023;
        10'd40: v31 = 29'h10200023;
        10'd55, 10'd119, 10'd311, 10'd375: v31 = 29'h0C400022;
        10'd60: v31 = 29'h1116002E;
        10'd75, 10'd587: v31 = 29'h12880023;
        10'd83: v31 = 29'h03A90020;
        10'd104: v31 = 29'h1020A001;
        10'd124: v31 = 29'h10D4002E;
        10'd144: v31 = 29'h03800024;
        10'd146: v31 = 29'h03C00024;
        10'd150, 10'd151, 10'd215, 10'd407, 10'd662, 10'd918: v31 = 29'h0C600036;
        10'd183, 10'd247, 10'd439: v31 = 29'h04600027;
        10'd200, 10'd616, 10'd712: v31 = 29'h1020A081;
        10'd202, 10'd714: v31 = 29'h1000A081;
        10'd210: v31 = 29'h04EAE004;
        10'd232, 10'd744: v31 = 29'h1020C081;
        10'd234, 10'd746: v31 = 29'h1000C081;
        10'd235: v31 = 29'h12680023;
        10'd242: v31 = 29'h04EA0026;
        10'd266: v31 = 29'h10000023;
        10'd284: v31 = 29'h10F5002E;
        10'd306: v31 = 29'h052A0022;
        10'd316: v31 = 29'h1092002E;
        10'd339, 10'd371: v31 = 29'h03290020;
        10'd412: v31 = 29'h1137002E;
        10'd444: v31 = 29'h1071002E;
        10'd459: v31 = 29'h12E80023;
        10'd467: v31 = 29'h03400024;
        10'd470, 10'd1014: v31 = 29'h0C600032;
        10'd476: v31 = 29'h10B3002E;
        10'd491: v31 = 29'h12C80023;
        10'd512: v31 = 29'h04000020;
        10'd535: v31 = 29'h0C400132;
        10'd536: v31 = 29'h1162002E;
        10'd566, 10'd598, 10'd854: v31 = 29'h05A00020;
        10'd567: v31 = 29'h04400123;
        10'd595: v31 = 29'h050AE000;
        10'd599: v31 = 29'h0C400A32;
        10'd631: v31 = 29'h04400A23;
        10'd659: v31 = 29'h050A0022;
        10'd663, 10'd983: v31 = 29'h0C600432;
        10'd695: v31 = 29'h04600423;
        10'd727: v31 = 29'h0C600C32;
        10'd747: v31 = 29'h126800A3;
        10'd759: v31 = 29'h04600C23;
        10'd792: v31 = 29'h118300AE;
        10'd824: v31 = 29'h1183608C;
        10'd922: v31 = 29'h1207002C;
        10'd954: v31 = 29'h11E6002C;
        10'd971: v31 = 29'h12E800A3;
        10'd978, 10'd1010: v31 = 29'h054A0022;
        10'd982: v31 = 29'h0DA00032;
        10'd1003: v31 = 29'h12C800A3;
        default: v31 = 29'h05C01020;
      endcase

  end
  assign v = opc == 6'd31 ? v31 : opc == 6'd19 ? v19 : vo;

  // (uac) ua as fixed cells below (tools/uac24b.py); the table form for the check
  wire   ua_t = v[0] || (v[27] && w[20:16] != 5'd0);
  assign rc   = v[6] || (v[28] && w[0]);
  // (ubc) ub as fixed cells, four LUTs from w: in the map ub was five from the extended opcode (w[10:1]) and
  // four from the opcode (the PD family's deep cone: i_data[1..10] -> ub -> nh_k / nh_f -> lu_q -> lq_*, 9 levels in fhx's
  // map, the 11-level rows of fx6 s3 / fhx s14). ub is v[1]: opcode 19 never sets it, opcode 31 by the extended opcode
  // x = w[10:1] (77 of 1,024 values), another opcode by its own table (vo). Level 1: x's sixteen 64-entry slices g[j]
  // (x[9:6] = j, read on x[5:0]), the opcode's own term and opc == 31; level 2: four 4:1 selects by x[7:6]; level 3: a
  // 4:1 select by x[9:8]; level 4: ub. The masks are v31 / vo's bit 1 (generated from the tables above, checked below).
  localparam logic [63:0] UBC_G [16] = '{
    64'h10C0010111900D11,
    64'h1080000000C00800,
    64'h0080000000C00500,
    64'h00C4080000800000,
    64'h1084000010C00400,
    64'h0080000000800000,
    64'h1080000010800000,
    64'h0000080010400800,
    64'h0080010001C00D00,
    64'h0080000000800800,
    64'h0080000000C80500,
    64'h0080080000800000,
    64'h0000000001400400,
    64'h0000000000000000,
    64'h0000000000400000,
    64'h0044080000C40800
  };
  localparam logic [63:0] UBC_O = 64'h0000000000800000;                       // vo[1] by the opcode (0 for 19 and 31)
  localparam logic [63:0] UBC_31 = 64'h0000_0000_8000_0000;             // opc == 31
  function automatic logic [63:0] ubc_m4();                            // i = {s1, s0, d3, d2, d1, d0}: d[s]
    for (int n = 0; n < 64; n++) ubc_m4[n] = n[2 * n[5] + n[4]];
  endfunction
  function automatic logic [63:0] ubc_or();                             // i = {o31, o31, t, t, uo, uo}: (o31 && t) || uo
    for (int n = 0; n < 64; n++) ubc_or[n] = (n[5] && n[3]) || n[1];
  endfunction
  localparam logic [63:0] UBC_M4 = ubc_m4(), UBC_OR = ubc_or();
  // (dup) g_ubm's DUP: a zero slice of UBC_G is the constant 0 (g_z), so its pin is folded out of the mask
  function automatic logic [17:0] ubm_dup(input int j);
    logic [17:0] r;
    r = 18'o543210;
    for (int k = 0; k < 4; k++)
      if (UBC_G[4 * j + k] == 64'd0) r = (r & ~(18'o7 << (3 * k))) | (18'o6 << (3 * k));
    return r;
  endfunction
  wire [15:0] ubc_g;
  wire [3:0]  ubc_m;
  wire        ubc_t, ubc_uo, ubc_o31;
  genvar ubj;
  generate
    for (ubj = 0; ubj < 16; ubj = ubj + 1) begin : g_ubg
      if (UBC_G[ubj] == 64'd0) begin : g_z                       // (uap) the zero slice a constant, not a cell
        assign ubc_g[ubj] = 1'b0;
      end else begin : g_c
        ppc_lut6 #(.M (UBC_G[ubj])) u_g (.i (wp[6:1]), .o (ubc_g[ubj]));
      end
    end
    for (ubj = 0; ubj < 4; ubj = ubj + 1) begin : g_ubm
      ppc_lut6 #(.M (UBC_M4), .DUP (ubm_dup(ubj))) u_m (.i ({wp[8:7], ubc_g[4*ubj + 3], ubc_g[4*ubj + 2], ubc_g[4*ubj + 1], ubc_g[4*ubj]}), .o (ubc_m[ubj]));
    end
  endgenerate
  ppc_lut6 #(.M (UBC_M4)) u_ubt (.i ({wp[10:9], ubc_m[3], ubc_m[2], ubc_m[1], ubc_m[0]}), .o (ubc_t));
  ppc_lut6 #(.M (UBC_O))  u_ubo (.i (wp[31:26]), .o (ubc_uo));
  ppc_lut6 #(.M (UBC_31)) u_u31 (.i (wp[31:26]), .o (ubc_o31));
  ppc_lut6 #(.M (UBC_OR)) u_ub  (.i ({ubc_o31, ubc_o31, ubc_t, ubc_t, ubc_uo, ubc_uo}), .o (ub));
`ifdef VERILATOR
  always_comb if (ub !== v[1]) $fatal(1, "ubc: ub's cells against the table");
`endif
  // (uac) ua as ubc's cells, four LUTs from w: the extended opcode's A (v31[0]) and B (v31[27], read with
  // rA != 0) tables as sixteen slices, four 4:1 by x[7:6] and one by x[9:8]; the opcode's own Ao / Bo (vo; 0 for 19 and
  // 31: v19 has neither bit); rA != 0; ua = o31 ? (A || (B && rnz)) : (Ao || (Bo && rnz)). Masks from the tables above.
  wire [15:0] uac_ga, uac_gb;
  wire [3:0]  uac_ma, uac_mb;
  wire        uac_ta, uac_tb, uac_ao, uac_bo, uac_rnz;
  ppc_lut6 #(.M (64'h0000_0101_0000_0D11)) u_uga0 (.i (wp2[6:1]), .o (uac_ga[0]));
  ppc_lut6 #(.M (64'h0000_0100_0000_0800)) u_uga1 (.i (wp2[6:1]), .o (uac_ga[1]));
  ppc_lut6 #(.M (64'h0080_0000_0000_0500)) u_uga2 (.i (wp2[6:1]), .o (uac_ga[2]));
  ppc_lut6 #(.M (64'h0080_0D00_0000_0500)) u_uga3 (.i (wp2[6:1]), .o (uac_ga[3]));
  ppc_lut6 #(.M (64'h0000_0000_0000_0400)) u_uga4 (.i (wp2[6:1]), .o (uac_ga[4]));
  assign uac_ga[5] = 1'b0;
  ppc_lut6 #(.M (64'h0080_0000_0000_0000)) u_uga6 (.i (wp2[6:1]), .o (uac_ga[6]));
  ppc_lut6 #(.M (64'h0000_0800_0000_0800)) u_uga7 (.i (wp2[6:1]), .o (uac_ga[7]));
  ppc_lut6 #(.M (64'h0080_0100_0000_0D00)) u_uga8 (.i (wp2[6:1]), .o (uac_ga[8]));
  ppc_lut6 #(.M (64'h0080_0100_0000_0800)) u_uga9 (.i (wp2[6:1]), .o (uac_ga[9]));
  assign uac_ga[10] = uac_ga[2];                     // (uap) the same mask
  assign uac_ga[11] = uac_ga[3];                     // (uap) the same mask
  assign uac_ga[12] = uac_ga[4];                     // (uap) the same mask
  assign uac_ga[13] = 1'b0;
  assign uac_ga[14] = 1'b0;
  assign uac_ga[15] = uac_ga[7];                     // (uap) the same mask
  ppc_lut6 #(.M (UBC_M4)) u_uma0 (.i ({wp2[8:7], uac_ga[3], uac_ga[2], uac_ga[1], uac_ga[0]}), .o (uac_ma[0]));
  ppc_lut6 #(.M (UBC_M4), .DUP (18'o543260)) u_uma1 (.i ({wp2[8:7], uac_ga[7], uac_ga[6], uac_ga[5], uac_ga[4]}), .o (uac_ma[1]));
  ppc_lut6 #(.M (UBC_M4)) u_uma2 (.i ({wp2[8:7], uac_ga[11], uac_ga[10], uac_ga[9], uac_ga[8]}), .o (uac_ma[2]));
  ppc_lut6 #(.M (UBC_M4), .DUP (18'o543660)) u_uma3 (.i ({wp2[8:7], uac_ga[15], uac_ga[14], uac_ga[13], uac_ga[12]}), .o (uac_ma[3]));
  ppc_lut6 #(.M (UBC_M4)) u_uta (.i ({wp2[10:9], uac_ma[3], uac_ma[2], uac_ma[1], uac_ma[0]}), .o (uac_ta));
  ppc_lut6 #(.M (64'h00C0_0000_0090_0000)) u_ugb0 (.i (wp2[6:1]), .o (uac_gb[0]));
  ppc_lut6 #(.M (64'h0080_0000_00C0_0000)) u_ugb1 (.i (wp2[6:1]), .o (uac_gb[1]));
  ppc_lut6 #(.M (64'h0000_0000_00C0_0000)) u_ugb2 (.i (wp2[6:1]), .o (uac_gb[2]));
  ppc_lut6 #(.M (64'h0040_0000_0080_0000)) u_ugb3 (.i (wp2[6:1]), .o (uac_gb[3]));
  assign uac_gb[4] = uac_gb[1];                     // (uap) the same mask
  assign uac_gb[5] = ubc_g[5];                     // (uap) the same mask
  ppc_lut6 #(.M (64'h0000_0000_0080_0000)) u_ugb6 (.i (wp2[6:1]), .o (uac_gb[6]));
  assign uac_gb[7] = ubc_g[14];                     // (uap) the same mask
  assign uac_gb[8] = uac_gb[2];                     // (uap) the same mask
  assign uac_gb[9] = uac_gb[6];                     // (uap) the same mask
  assign uac_gb[10] = uac_gb[2];                     // (uap) the same mask
  assign uac_gb[11] = uac_gb[6];                     // (uap) the same mask
  assign uac_gb[12] = ubc_g[14];                     // (uap) the same mask
  assign uac_gb[13] = 1'b0;
  assign uac_gb[14] = ubc_g[14];                     // (uap) the same mask
  ppc_lut6 #(.M (64'h0040_0000_00C0_0000)) u_ugb15 (.i (wp2[6:1]), .o (uac_gb[15]));
  ppc_lut6 #(.M (UBC_M4)) u_umb0 (.i ({wp2[8:7], uac_gb[3], uac_gb[2], uac_gb[1], uac_gb[0]}), .o (uac_mb[0]));
  ppc_lut6 #(.M (UBC_M4)) u_umb1 (.i ({wp2[8:7], uac_gb[7], uac_gb[6], uac_gb[5], uac_gb[4]}), .o (uac_mb[1]));
  ppc_lut6 #(.M (UBC_M4), .DUP (18'o541010)) u_umb2 (.i ({wp2[8:7], uac_gb[11], uac_gb[10], uac_gb[9], uac_gb[8]}), .o (uac_mb[2]));
  ppc_lut6 #(.M (UBC_M4), .DUP (18'o543060)) u_umb3 (.i ({wp2[8:7], uac_gb[15], uac_gb[14], uac_gb[13], uac_gb[12]}), .o (uac_mb[3]));
  ppc_lut6 #(.M (UBC_M4)) u_utb (.i ({wp2[10:9], uac_mb[3], uac_mb[2], uac_mb[1], uac_mb[0]}), .o (uac_tb));
  ppc_lut6 #(.M (64'h00AA_20A0_0010_3D88)) u_uao (.i (wp2[31:26]), .o (uac_ao));
  ppc_lut6 #(.M (64'h0055_DF5F_0000_C000)) u_ubo2 (.i (wp2[31:26]), .o (uac_bo));
  ppc_lut6 #(.M (64'hFFFF_FFFF_FFFF_FFFE), .DUP (18'o043210)) u_urn (.i ({wp2[20], wp2[19:16], wp2[20]}), .o (uac_rnz));   // rA != 0
  function automatic logic [63:0] uac_mask();          // i = {o31, A, B, Bo, Ao, rnz}
    for (int n = 0; n < 64; n++) uac_mask[n] = n[5] ? (n[4] || (n[3] && n[0])) : (n[1] || (n[2] && n[0]));
  endfunction
  localparam logic [63:0] UAC_M = uac_mask();
  ppc_lut6 #(.M (UAC_M)) u_ua (.i ({ubc_o31, uac_ta, uac_tb, uac_bo, uac_ao, uac_rnz}), .o (ua));
`ifdef VERILATOR
  always_comb if (ua !== ua_t) $fatal(1, "uac: ua's cells against the table");
`endif
  // (usp) us as ubc's / uac's cells on the second copy wp2: S = v31[2] as sixteen slices (shared with ubc's /
  // uac's where the mask is the same), four 4:1 by x[7:6], one by x[9:8]; So = vo[2] (0 for 19 and 31; v19 has none);
  // us = (o31 && S) || So. Masks from the tables above (tools/usp24b.py).
  wire [15:0] usp_g;
  wire [3:0]  usp_m;
  wire        usp_t, usp_o;
  ppc_lut6 #(.M (64'h1000_0000_1500_0000)) u_usg0 (.i (wp2[6:1]), .o (usp_g[0]));
  ppc_lut6 #(.M (64'h1000_0000_0000_0000)) u_usg1 (.i (wp2[6:1]), .o (usp_g[1]));
  ppc_lut6 #(.M (64'h0080_0000_00C5_0000)) u_usg2 (.i (wp2[6:1]), .o (usp_g[2]));
  ppc_lut6 #(.M (64'h0084_0000_0084_0000)) u_usg3 (.i (wp2[6:1]), .o (usp_g[3]));
  ppc_lut6 #(.M (64'h1000_0000_1000_0000)) u_usg4 (.i (wp2[6:1]), .o (usp_g[4]));
  ppc_lut6 #(.M (64'h0000_0000_1008_0000)) u_usg7 (.i (wp2[6:1]), .o (usp_g[7]));
  ppc_lut6 #(.M (64'h0000_0000_0100_0000)) u_usg8 (.i (wp2[6:1]), .o (usp_g[8]));
  ppc_lut6 #(.M (64'h0100_0000_0100_0000)) u_usg12 (.i (wp2[6:1]), .o (usp_g[12]));
  ppc_lut6 #(.M (64'h0400_0000_0440_0000)) u_usg14 (.i (wp2[6:1]), .o (usp_g[14]));
  assign usp_g[5] = 1'b0;
  assign usp_g[6] = ubc_g[6];
  assign usp_g[9] = 1'b0;
  assign usp_g[10] = ubc_g[14];
  assign usp_g[11] = 1'b0;
  assign usp_g[13] = 1'b0;
  assign usp_g[15] = 1'b0;
  ppc_lut6 #(.M (UBC_M4)) u_usm0 (.i ({wp2[8:7], usp_g[3], usp_g[2], usp_g[1], usp_g[0]}), .o (usp_m[0]));
  ppc_lut6 #(.M (UBC_M4), .DUP (18'o543260)) u_usm1 (.i ({wp2[8:7], usp_g[7], ubc_g[6], 1'b0, usp_g[4]}), .o (usp_m[1]));
  ppc_lut6 #(.M (UBC_M4), .DUP (18'o546260)) u_usm2 (.i ({wp2[8:7], 1'b0, ubc_g[14], 1'b0, usp_g[8]}), .o (usp_m[2]));
  ppc_lut6 #(.M (UBC_M4), .DUP (18'o546260)) u_usm3 (.i ({wp2[8:7], 1'b0, usp_g[14], 1'b0, usp_g[12]}), .o (usp_m[3]));
  ppc_lut6 #(.M (UBC_M4)) u_ust (.i ({wp2[10:9], usp_m[3], usp_m[2], usp_m[1], usp_m[0]}), .o (usp_t));
  ppc_lut6 #(.M (64'h0000_B0F0_3FB0_0000)) u_uso (.i (wp2[31:26]), .o (usp_o));
  ppc_lut6 #(.M (UBC_OR)) u_us  (.i ({ubc_o31, ubc_o31, usp_t, usp_t, usp_o, usp_o}), .o (us));
`ifdef VERILATOR
  always_comb if (us !== v[2]) $fatal(1, "usp: us's cells against the table");
`endif
  assign xs   = v[3];
  assign az   = v[4];
  assign yreg = v[5];
  assign xer  = v[7];
  assign fpw  = v[8];
  assign fhi  = v[9];
  assign fuc  = v[10];
  assign fdbl = v[11];
  assign ill  = v[12];
  assign immk = v[15:13];
  assign rk   = v[20:16];
  assign op   = v[26:21];

endmodule
