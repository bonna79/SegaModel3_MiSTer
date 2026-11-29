// SPDX-License-Identifier: GPL-3.0-or-later
// Experimental Cyclone V PLL reconfiguration for a 60..150 MHz / 5 MHz sweep.
// This changes the FPGA FABRIC clock driving a test load and the DDRAM client
// port; it does NOT reprogram the HPS/LPDDR controller's physical DDR clock.
// Compile with the existing rtl/probe/pll_var.qip and sys/pll_cfg.qip.
//
// Frequency: Fout = 50 MHz * (M_integer + K/2^32) / C0.
// C0=10 for 60..70 MHz, then C0=8 for 75..150 MHz, maintaining an
// approximately 600..1200 MHz VCO (Cyclone V fractional PLL range).
// The integer M and C0 encode their high/low halves in bits [15:8]/[7:0]
// and bit 17 denotes an odd divider, as in the repository's DDR3 probe.
//
// REQUIREMENTS ON THE CALLER:
//  - Stop and DRAIN all DDRAM clients before toggling request_toggle.
//  - Hold test logic in reset while the PLL is reconfigured/unlocked.
//  - Wait for acknowledge_toggle AND a stable locked indication before use.
//  - Treat the reported MHz as requested, not independently measured.
//  - TimeQuest must be run for the *highest* requested clock (150 MHz).
module ms2_sweep_pll (
    input  logic       clk_50,
    input  logic       reset,
    input  logic [4:0] request_index,
    input  logic       request_toggle,
    output logic       acknowledge_toggle = 1'b0,
    output logic       invalid_index = 1'b0,
    output logic       test_clk,
    output logic       locked
);
    logic [63:0] to_pll, from_pll;
    logic waitrequest, cfg_write = 1'b0;
    logic [5:0] cfg_address = '0;
    logic [31:0] cfg_data = '0;

    pll_var pll_var (
        .refclk(clk_50), .rst(reset), .outclk_0(test_clk),
        .reconfig_to_pll(to_pll), .reconfig_from_pll(from_pll),
        .locked(locked)
    );
    pll_cfg pll_cfg (
        .mgmt_clk(clk_50), .mgmt_reset(reset),
        .mgmt_waitrequest(waitrequest),
        .mgmt_read(1'b0), .mgmt_readdata(),
        .mgmt_write(cfg_write), .mgmt_address(cfg_address),
        .mgmt_writedata(cfg_data),
        .reconfig_to_pll(to_pll), .reconfig_from_pll(from_pll)
    );

    // The request toggle is a CDC; index stays constant until acknowledgement.
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [2:0] request_sync = 3'b000;
    logic [4:0] index_stage = '0, index_sync = '0;
    logic [4:0] selected = '0;
    logic [3:0] phase = 4'd0;

    function automatic logic [31:0] m_setting(input logic [4:0] i);
        case (i)
             0,  3: m_setting = 32'h00000606;
             1,  5: m_setting = 32'h00020706;
             2,  6: m_setting = 32'h00000707;
             4:     m_setting = 32'h00000606;
             7:     m_setting = 32'h00020807;
             8,  9: m_setting = 32'h00000808;
            10:     m_setting = 32'h00020908;
            11:     m_setting = 32'h00000909;
            12:     m_setting = 32'h00020a09;
            13, 14: m_setting = 32'h00000a0a;
            15:     m_setting = 32'h00020b0a;
            16:     m_setting = 32'h00000b0b;
            17:     m_setting = 32'h00020c0b;
            18:     m_setting = 32'h00000c0c;
            default:m_setting = 32'h00000606;
        endcase
    endfunction

    function automatic logic [31:0] k_setting(input logic [4:0] i);
        case (i)
            4, 9, 14: k_setting = 32'hcccccccd; // 0.8
            5,10, 15: k_setting = 32'h9999999a; // 0.6
            6,11, 16: k_setting = 32'h66666666; // 0.4
            7,12, 17: k_setting = 32'h33333333; // 0.2
            default: k_setting = 32'h00000001; // near zero, as in dp probe
        endcase
    endfunction

    always_ff @(posedge clk_50) begin
        request_sync <= {request_sync[1:0], request_toggle};
        index_stage <= request_index;
        index_sync <= index_stage;
        cfg_write <= 1'b0;
        if (reset) begin
            phase <= 4'd0;
            acknowledge_toggle <= request_sync[2];
            invalid_index <= 1'b0;
        end else if (phase == 4'd0) begin
            if (request_sync[2] != acknowledge_toggle) begin
                selected <= index_sync;
                invalid_index <= index_sync > 5'd18;
                phase <= (index_sync > 5'd18) ? 4'd11 : 4'd1;
            end
        end else if (phase == 4'd11) begin
            acknowledge_toggle <= request_sync[2];
            phase <= 4'd0;
        end else if (!waitrequest) begin
            phase <= phase + 4'd1;
            case (phase)
                4'd1: begin cfg_address <= 6'd0; cfg_data <= 32'd0; cfg_write <= 1'b1; end
                4'd3: begin cfg_address <= 6'd4; cfg_data <= m_setting(selected); cfg_write <= 1'b1; end
                4'd5: begin cfg_address <= 6'd5; cfg_data <= (selected <= 5'd2) ? 32'h00000505 : 32'h00000404; cfg_write <= 1'b1; end
                4'd7: begin cfg_address <= 6'd7; cfg_data <= k_setting(selected); cfg_write <= 1'b1; end
                4'd9: begin cfg_address <= 6'd2; cfg_data <= 32'd0; cfg_write <= 1'b1; end
                4'd10: begin acknowledge_toggle <= request_sync[2]; phase <= 4'd0; end
                default: ;
            endcase
        end
    end
endmodule
