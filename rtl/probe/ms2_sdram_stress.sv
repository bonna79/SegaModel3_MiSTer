// SPDX-License-Identifier: GPL-3.0-or-later
// Single MiSTer 128-MB SDR-SDRAM module, one physical header (two 64-MB chips).
// Writes 64K 16-bit words into EACH chip and reads them back in four-word
// bursts, changing the pattern each pass. At each PLL step trains the read
// capture over four latency choices before scanning the whole test region.
// All memory in this core is disposable; this does not touch HPS DDRAM.
// The SDRAM clock is 180 degrees from the fabric clock, via MiSTer's DDIO.
// This is an experimental board characterization tool, not a JEDEC guarantee.
module ms2_sdram_stress (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        pause_issue,
    output logic        idle,
    output logic        trained = 1'b0,
    output logic [2:0]  capture_choice = 3'd1,
    output logic [31:0] errors = 32'd0,
    output logic [31:0] passes = 32'd0,
    output logic        SDRAM_CLK,
    output logic        SDRAM_CKE,
    output logic        SDRAM_nCS,
    output logic        SDRAM_nRAS,
    output logic        SDRAM_nCAS,
    output logic        SDRAM_nWE,
    output logic [1:0]  SDRAM_BA,
    output logic [12:0] SDRAM_A,
    output logic        SDRAM_DQML,
    output logic        SDRAM_DQMH,
    inout  wire  [15:0] SDRAM_DQ
);
    localparam int NWORDS = 131_072;  // 65,536 per chip
    logic        sd_ready;
    logic [15:0] dq_out;
    logic        dq_oe;
    logic [1:0]  sd_dqm;
    logic        cs_from_mem;
    logic        wr_req = 1'b0, wr_ack;
    logic [25:0] wr_addr;
    logic [15:0] wr_data;
    logic        rd_req = 1'b0, rd_ack;
    logic [25:0] rd_addr;
    logic [63:0] rd_data;
    wire [1:0][63:0] rd_data_all;
    wire [1:0] rd_ack_all;
    logic [1:0]  pause_sync;

    // Physical 128-MB module: chip select is the upper word-address bit;
    // A11/A12 carry byte masks, and COL_BITS=10 avoids auto-precharge A10.
    m2_sdram #(
        .COL_BITS(10), .NP(2), .DUAL(1'b1), .MASK_ON_A(1'b1),
        .ACK_HOLD(1), .CL(3), .T_RCD(3), .T_RP(3), .T_RC(10),
        .T_RAS(7), .T_WR(3), .T_REFI(420), .INIT_NOP(15000)
    ) mem (
        .clk, .clk_cap(clk), .rst_n, .ready(sd_ready), .rd_lat_sel(capture_choice),
        .sd_cke(SDRAM_CKE), .sd_cs_n(cs_from_mem), .sd_ras_n(SDRAM_nRAS),
        .sd_cas_n(SDRAM_nCAS), .sd_we_n(SDRAM_nWE),
        .sd_ba(SDRAM_BA), .sd_a(SDRAM_A), .sd_dqm(sd_dqm),
        .sd_dq_o(dq_out), .sd_dq_oe(dq_oe), .sd_dq_i(SDRAM_DQ),
        .wr_req, .wr_addr, .wr_din(wr_data), .wr_be(2'b11), .wr_ack,
        .p_req({1'b0, rd_req}), .p_we(2'b00),
        .p_addr({26'd0, rd_addr}), .p_din(32'd0),
        .p_be({2'b00, 2'b11}), .p_dout(rd_data_all), .p_ack(rd_ack_all),
        .p_long(2'b00), .p_lo(), .wb_col(), .wb_din(16'd0), .wb_be(2'b11),
        .dbg_req(), .dbg_grant()
    );
    assign rd_data = rd_data_all[0];
    assign rd_ack = rd_ack_all[0];
    // Keep the external data bus high-impedance throughout every PLL reset.
    assign SDRAM_DQ = (rst_n && dq_oe) ? dq_out : 16'bZ;
    assign SDRAM_nCS = rst_n ? cs_from_mem : 1'b1;
    assign {SDRAM_DQMH, SDRAM_DQML} = SDRAM_A[12:11];
    m3_sdr_clk #(.INV(1'b1)) out_clk (.clk, .pin(SDRAM_CLK));

    function automatic logic [25:0] address_of(input logic [16:0] index);
        // Bit 25 selects one of the two chips. The remaining 16 bits spread
        // addresses across all banks and several rows without aliasing.
        address_of = {index[16], 9'd0, index[15:0]};
    endfunction

    function automatic logic [15:0] pattern(input logic [16:0] index, input logic [31:0] pass_no);
        logic [31:0] x;
        x = 32'(index) ^ {pass_no[15:0], pass_no[31:16]} ^ 32'h6d38_c27b;
        x = (x ^ (x >> 7)) * 32'h0001_0201;
        pattern = 16'(x ^ (x >> 16));
    endfunction

    function automatic logic four_match(input logic [63:0] value,
                                        input logic [16:0] start_index,
                                        input logic [31:0] pass_no);
        four_match = 1'b1;
        for (int k = 0; k < 4; k++)
            if (value[k*16 +: 16] != pattern(start_index + 17'(k), pass_no)) four_match = 1'b0;
    endfunction

    typedef enum logic [3:0] {
        S_WAIT_READY, S_W_REQ, S_W_ACK, S_W_GAP,
        S_CAL_SETTLE, S_CAL_REQ, S_CAL_ACK, S_CAL_GAP,
        S_R_REQ, S_R_ACK, S_R_GAP, S_HOLD
    } state_t;
    state_t state = S_WAIT_READY;
    logic [16:0] word_index = '0;
    logic [9:0] settle = '0;
    logic [1:0] choice_idx = '0;
    logic cal_good = 1'b0, read_good = 1'b0;
    wire pause = pause_sync[1];
    assign idle = !rst_n || state == S_HOLD || (state == S_WAIT_READY && !sd_ready);
    assign wr_addr = address_of(word_index);
    assign wr_data = pattern(word_index, passes);
    assign rd_addr = address_of(word_index);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_WAIT_READY;
            word_index <= '0;
            choice_idx <= '0;
            capture_choice <= 3'd1;
            settle <= '0;
            pause_sync <= 2'b11;
            wr_req <= 1'b0; rd_req <= 1'b0;
            errors <= 32'd0; passes <= 32'd0; trained <= 1'b0;
            cal_good <= 1'b0; read_good <= 1'b0;
        end else begin
            pause_sync <= {pause_sync[0], pause_issue};
            case (state)
                S_WAIT_READY: if (sd_ready) state <= pause ? S_HOLD : S_W_REQ;
                S_W_REQ: if (pause) state <= S_HOLD;
                         else begin wr_req <= 1'b1; state <= S_W_ACK; end
                S_W_ACK: if (wr_ack) begin wr_req <= 1'b0; state <= S_W_GAP; end
                S_W_GAP: if (!wr_ack) begin
                    if (pause) state <= S_HOLD;
                    else if (word_index == 17'(NWORDS-1)) begin
                        word_index <= '0;
                        choice_idx <= '0;
                        capture_choice <= 3'd1;
                        settle <= 10'd0;
                        state <= trained ? S_R_REQ : S_CAL_SETTLE;
                    end else begin word_index <= word_index + 17'd1; state <= S_W_REQ; end
                end
                S_CAL_SETTLE: if (pause) state <= S_HOLD;
                    else if (settle == 10'd511) state <= S_CAL_REQ;
                    else settle <= settle + 10'd1;
                S_CAL_REQ: if (pause) state <= S_HOLD;
                    else begin rd_req <= 1'b1; state <= S_CAL_ACK; end
                S_CAL_ACK: if (rd_ack) begin
                    rd_req <= 1'b0;
                    cal_good <= four_match(rd_data, 17'd0, passes);
                    state <= S_CAL_GAP;
                end
                S_CAL_GAP: if (!rd_ack) begin
                    if (pause) state <= S_HOLD;
                    else if (cal_good) begin
                        trained <= 1'b1;
                        word_index <= '0;
                        state <= S_R_REQ;
                    end else if (choice_idx == 2'd3) begin
                        if (errors != 32'hffff_ffff) errors <= errors + 32'd1;
                        state <= S_HOLD;
                    end else begin
                        choice_idx <= choice_idx + 2'd1;
                        case (choice_idx)
                            2'd0: capture_choice <= 3'd0;
                            2'd1: capture_choice <= 3'd2;
                            default: capture_choice <= 3'd3;
                        endcase
                        settle <= '0;
                        state <= S_CAL_SETTLE;
                    end
                end
                S_R_REQ: if (pause) state <= S_HOLD;
                    else begin rd_req <= 1'b1; state <= S_R_ACK; end
                S_R_ACK: if (rd_ack) begin
                    rd_req <= 1'b0;
                    read_good <= four_match(rd_data, word_index, passes);
                    state <= S_R_GAP;
                end
                S_R_GAP: if (!rd_ack) begin
                    if (pause) state <= S_HOLD;
                    else if (!read_good) begin
                        if (errors != 32'hffff_ffff) errors <= errors + 32'd1;
                        state <= S_HOLD;
                    end else if (word_index == 17'(NWORDS-4)) begin
                        passes <= passes + 32'd1;
                        word_index <= '0;
                        state <= S_W_REQ;
                    end else begin word_index <= word_index + 17'd4; state <= S_R_REQ; end
                end
                S_HOLD: ;  // reset by manager before the next PLL frequency
                default: state <= S_HOLD;
            endcase
        end
    end
endmodule
