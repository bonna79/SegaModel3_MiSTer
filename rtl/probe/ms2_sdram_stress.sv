// SPDX-License-Identifier: GPL-3.0-or-later
// One physical MiSTer SDR-SDRAM header (32, 64 or 128 MiB; up to two chips).
// At every test clock, train read capture against four known words, test the
// upper column and chip-select alias, then write/read 64K words in each
// confirmed chip. The 128 MiB module has two 64 MiB chips selected by nCS.
// It cannot distinguish an absent upper chip from a present but broken one;
// a result of 64 MiB must be interpreted with this limitation.
// All memory in this core is disposable; this does not touch HPS DDRAM.
// The SDRAM clock is 180 degrees from the fabric clock, via MiSTer's DDIO.
// This is an experimental board characterization tool, not a JEDEC guarantee.
module ms2_sdram_stress (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        enable,
    input  logic        pause_issue,
    input  logic [1:0]  attempt_index, // stable for the whole PLL/test attempt
    output logic        idle,
    output logic        trained = 1'b0,
    output logic [1:0]  capacity_code = 2'd0, // 0 unknown, 1 32, 2 64, 3 128 MiB
    output logic [2:0]  capture_choice = 3'd1,
    output logic [31:0] errors = 32'd0,
    output logic [31:0] passes = 32'd0,
    // First terminal read failure, stable until this engine is reset for
    // the next PLL step. Transfer to the fixed-clock screen via valid CDC.
    output logic        first_fail_valid = 1'b0,
    output logic [2:0]  first_fail_kind = 3'd0, // 1 train, 2 probe, 3 alias, 4 data, 5 DQ bit
    output logic [25:0] first_fail_addr = '0, // controller word address
    output logic [63:0] first_fail_expected = '0,
    output logic [63:0] first_fail_actual = '0,
    output logic [2:0]  first_fail_capture = 3'd0,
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
    output logic [15:0] SDRAM_DQ_OUT,
    output logic        SDRAM_DQ_OE,
    input  wire  [15:0] SDRAM_DQ_IN
);
    logic        sd_ready;
    wire         mem_rst_n = rst_n && enable;
    logic [15:0] dq_out, dq_out_pipe;
    logic        dq_oe, dq_oe_pipe;
    logic [1:0]  sd_dqm;
    logic        cs_from_mem;
    logic        sd_cke_i, sd_ras_i, sd_cas_i, sd_we_i;
    logic [1:0]  sd_ba_i;
    logic [12:0] sd_a_i;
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
        .T_RAS(7), .T_WR(3), .T_REFI(420), .INIT_NOP(15000),
        .DLSEL(1'b1), // deliver from registered capture slots, bypass dq_r -> dl_data mux
        .CAPPIPE(1'b1), // pin input register -> fabric register -> capture slots
        .CAPX(1), // extra input register to relieve 150-MHz dq_c -> dq_r route
        .XLAT(1) // account for m3_sdr_opipe's one-cycle command delay
    ) mem (
        .clk, .clk_cap(clk), .rst_n(mem_rst_n), .ready(sd_ready), .rd_lat_sel(capture_choice),
        .sd_cke(sd_cke_i), .sd_cs_n(cs_from_mem), .sd_ras_n(sd_ras_i),
        .sd_cas_n(sd_cas_i), .sd_we_n(sd_we_i),
        .sd_ba(sd_ba_i), .sd_a(sd_a_i), .sd_dqm(sd_dqm),
        .sd_dq_o(dq_out), .sd_dq_oe(dq_oe), .sd_dq_i(SDRAM_DQ_IN),
        .wr_req, .wr_addr, .wr_din(wr_data), .wr_be(2'b11), .wr_ack,
        .p_req({1'b0, rd_req}), .p_we(2'b00),
        .p_addr({26'd0, rd_addr}), .p_din(32'd0),
        .p_be({2'b00, 2'b11}), .p_dout(rd_data_all), .p_ack(rd_ack_all),
        .p_long(2'b00), .p_lo(), .wb_col(), .wb_din(16'd0), .wb_be(2'b11),
        .dbg_req(), .dbg_grant()
    );
    assign rd_data = rd_data_all[0];
    assign rd_ack = rd_ack_all[0];
    // Same one-cycle command/data stage as the original Model 3 140-MHz
    // design. Commands, addresses, byte masks and write data stay aligned;
    // XLAT(1) moves the controller's read-capture window with the pins.
    wire [1:0] sd_dqm_pipe;
    wire cs_pipe;
    m3_sdr_opipe output_stage (
        .clk,
        .i_cke(sd_cke_i), .i_cs_n(cs_from_mem),
        .i_ras_n(sd_ras_i), .i_cas_n(sd_cas_i), .i_we_n(sd_we_i),
        .i_ba(sd_ba_i), .i_a(sd_a_i), .i_dqm(sd_dqm),
        .i_dq_o(dq_out), .i_dq_oe(dq_oe),
        .sd_cke(SDRAM_CKE), .sd_cs_n(cs_pipe),
        .sd_ras_n(SDRAM_nRAS), .sd_cas_n(SDRAM_nCAS), .sd_we_n(SDRAM_nWE),
        .sd_ba(SDRAM_BA), .sd_a(SDRAM_A), .sd_dqm(sd_dqm_pipe),
        .sd_dq_o(dq_out_pipe), .sd_dq_oe(dq_oe_pipe)
    );
    // The top level must gate these outputs before driving each physical
    // header, especially SDRAM2 when SDRAM2_EN is low.
    assign SDRAM_DQ_OUT = dq_out_pipe;
    assign SDRAM_DQ_OE = mem_rst_n && dq_oe_pipe;
    assign SDRAM_nCS = mem_rst_n ? cs_pipe : 1'b1;
    assign {SDRAM_DQMH, SDRAM_DQML} = SDRAM_A[12:11];
    m3_sdr_clk #(.INV(1'b1)) out_clk (.clk, .pin(SDRAM_CLK));

    function automatic logic [25:0] address_of(input logic [16:0] index,
                                               input logic [1:0] capacity);
        // For 32 MiB, column bit 9 is not decoded: move logical bit 9 to
        // a row bit instead, so the actual stress addresses stay distinct.
        if (capacity == 2'd1)
            address_of = {1'b0, 8'd0, index[15:9], 1'b0, index[8:0]};
        else
            address_of = {index[16], 9'd0, index[15:0]};
    endfunction

    // The size probe writes distinct patterns to three physically different
    // locations. 32 MiB aliases column 512 to column 0; 64 MiB distinguishes
    // them; 128 MiB also reads the second chip on inverted nCS.
    function automatic logic [25:0] probe_addr(input logic [1:0] site,
                                               input logic [1:0] position);
        case (site)
            2'd1: probe_addr = 26'd512 | {24'd0, position}; // column 512..515
            2'd2: probe_addr = {1'b1, 23'd0, position}; // upper 64 MiB chip
            default: probe_addr = {24'd0, position};
        endcase
    endfunction
    function automatic logic [15:0] probe_pattern(input logic [1:0] site,
                                                  input logic [1:0] position);
        probe_pattern = (site == 2'd0 ? 16'h3ea5 : site == 2'd1 ? 16'hb791 : 16'h64de)
                        ^ (16'(position) * 16'h1a73);
    endfunction
    function automatic logic probe_match(input logic [63:0] value,
                                         input logic [1:0] site);
        probe_match = 1'b1;
        for (int k = 0; k < 4; k++)
            if (value[k*16 +: 16] != probe_pattern(site, 2'(k))) probe_match = 1'b0;
    endfunction

    function automatic logic [63:0] probe_words(input logic [1:0] site);
        for (int k = 0; k < 4; k++)
            probe_words[k*16 +: 16] = probe_pattern(site, 2'(k));
    endfunction

    function automatic logic [15:0] pattern(input logic [16:0] index, input logic [31:0] pass_no);
        logic [31:0] x;
        // A reversible xorshift mixer avoids two cascaded DSP multipliers
        // between the pass counter and the SDRAM write-data register. The
        // former constant multiply was the 150-MHz slow-corner critical path
        // (11.655 ns data delay; -5.339 ns setup slack). This permutation
        // exercises every 16-bit value over one 64K-word pass; the upper
        // chip and each subsequent pass receive different patterns.
        // Use exactly the same function for write data and readback checks.
        x = 32'(index) ^ {pass_no[15:0], pass_no[31:16]} ^ 32'h6d38_c27b;
        x = x ^ (x >> 7);
        x = x ^ (x << 9);
        x = x ^ (x >> 13);
        pattern = 16'(x ^ (x >> 16));
    endfunction

    function automatic logic four_match(input logic [63:0] value,
                                        input logic [16:0] start_index,
                                        input logic [31:0] pass_no);
        four_match = 1'b1;
        for (int k = 0; k < 4; k++)
            if (value[k*16 +: 16] != pattern(start_index + 17'(k), pass_no)) four_match = 1'b0;
    endfunction

    function automatic logic [63:0] stress_words(input logic [16:0] index,
                                                 input logic [31:0] pass_no);
        for (int k = 0; k < 4; k++)
            stress_words[k*16 +: 16] = pattern(index + 17'(k), pass_no);
    endfunction

    // DQ0..15 walking-one and walking-zero readback after SDRAM geometry
    // detection, before the destructive long-running memory sweep. Each
    // 64-bit readback consists of four consecutive 16-bit SDRAM transfers.
    // One-hot registered state avoids a variable shifter at 150 MHz.
    logic [15:0] bit_pattern = 16'h0001;
    logic bit_invert = 1'b0;
    logic bit_upper_chip = 1'b0;
    logic [1:0] bit_word_pos = 2'd0;
    logic bit_good = 1'b0;
    logic [63:0] expected_bit_q = '0;
    wire [15:0] bit_test_word = bit_invert ? ~bit_pattern : bit_pattern;

    typedef enum logic [4:0] {
        S_WAIT_READY, S_PW_REQ, S_PW_ACK, S_PW_GAP,
        S_CAL_SETTLE, S_CAL_REQ, S_CAL_ACK, S_CAL_GAP,
        S_PR_REQ, S_PR_ACK, S_PR_GAP,
        S_LOW_REQ, S_LOW_ACK, S_LOW_GAP,
        S_BW_REQ, S_BW_ACK, S_BW_GAP,
        S_BR_REQ, S_BR_ACK, S_BR_GAP,
        S_W_REQ, S_W_ACK, S_W_GAP,
        S_R_REQ, S_R_ACK, S_R_GAP, S_HOLD
    } state_t;
    state_t state = S_WAIT_READY;
    logic [16:0] word_index = '0;
    // S_R_GAP's late read_good decision must not feed the address adder
    // before writing word_index at 150 MHz (#31 hot corner -0.306 ns).
    // At least REQ and ACK cycles separate changes to word_index from the
    // next GAP decision, so this registered +4 always matches the index
    // used by the pending four-word read.
    logic [16:0] word_index_plus4_q = 17'd4;
    always_ff @(posedge clk or negedge mem_rst_n) begin
        if (!mem_rst_n) word_index_plus4_q <= 17'd4;
        else word_index_plus4_q <= word_index + 17'd4;
    end
    logic [9:0] settle = '0;
    logic [1:0] choice_idx = '0;
    logic [1:0] probe_site = '0, probe_pos = '0;
    logic cal_good = 1'b0, read_good = 1'b0, probe_good = 1'b0;
    // Prepare the entire four-word expected read during S_R_REQ, one clock
    // before S_R_ACK can compare it with incoming SDRAM data. This removes
    // the 150-MHz index->pattern->64-bit comparator critical path (build
    // #34 cold corner -0.023 ns), while preserving the expected snapshot.
    logic [63:0] expected_read_q = '0;
    logic low_base = 1'b0, low_alias = 1'b0;
    // These are captured on the read ACK, *before* the later GAP state
    // decides whether the failure is terminal. Capture-training retries and
    // an absent second chip are not mistaken for a terminal data error.
    logic [63:0] last_read_data_q = '0, last_expected_q = '0;
    logic [25:0] last_read_addr_q = '0;
    logic [2:0] last_read_kind_q = 3'd0, last_capture_q = 3'd0;

    // Baseline keeps the original [1,0,2,3] capture-training order. Three
    // confirmation attempts rotate the first capture candidate to 0, 2, 3,
    // respectively. Each still tries all four phases if earlier ones fail.
    // This permits 150-MHz phase comparisons without a different RBF build.
    function automatic logic [2:0] capture_candidate(
        input logic [1:0] choice, input logic [1:0] attempt);
        case (2'(choice + attempt))
            2'd0: capture_candidate = 3'd1;
            2'd1: capture_candidate = 3'd0;
            2'd2: capture_candidate = 3'd2;
            default: capture_candidate = 3'd3;
        endcase
    endfunction
    wire pause = pause_sync[1];
    wire bit_write = (state == S_BW_REQ || state == S_BW_ACK || state == S_BW_GAP);
    wire bit_read = (state == S_BR_REQ || state == S_BR_ACK || state == S_BR_GAP);
    wire [25:0] bit_base_addr = bit_upper_chip ? 26'h2000004 : 26'd4;
    wire probing_write = (state == S_PW_REQ || state == S_PW_ACK || state == S_PW_GAP);
    wire probing_read = (state == S_CAL_REQ || state == S_CAL_ACK || state == S_CAL_GAP ||
                         state == S_PR_REQ || state == S_PR_ACK || state == S_PR_GAP ||
                         state == S_LOW_REQ || state == S_LOW_ACK || state == S_LOW_GAP);
    wire [1:0] read_site = (state == S_LOW_REQ || state == S_LOW_ACK || state == S_LOW_GAP ||
                            state == S_CAL_REQ || state == S_CAL_ACK || state == S_CAL_GAP) ? 2'd0 : probe_site;
    wire [16:0] last_word = (capacity_code == 2'd3) ? 17'd131071 : 17'd65535;
    wire terminal_fail = !pause && !rd_ack && (
        (state == S_CAL_GAP && !cal_good && choice_idx == 2'd3) ||
        (state == S_PR_GAP && probe_site == 2'd1 && !probe_good) ||
        (state == S_LOW_GAP && !low_alias && !low_base) ||
        (state == S_BR_GAP && !bit_good) ||
        (state == S_R_GAP && !read_good));
    assign idle = !mem_rst_n || state == S_HOLD || (state == S_WAIT_READY && !sd_ready);
    assign wr_addr = bit_write ? (bit_base_addr | {24'd0, bit_word_pos}) :
                     probing_write ? probe_addr(probe_site, probe_pos) : address_of(word_index, capacity_code);
    assign wr_data = bit_write ? bit_test_word :
                     probing_write ? probe_pattern(probe_site, probe_pos) : pattern(word_index, passes);
    assign rd_addr = bit_read ? bit_base_addr :
                     probing_read ? probe_addr(read_site, 2'd0) : address_of(word_index, capacity_code);

    always_ff @(posedge clk or negedge mem_rst_n) begin
        if (!mem_rst_n) begin
            state <= S_WAIT_READY;
            word_index <= '0;
            choice_idx <= '0;
            probe_site <= '0; probe_pos <= '0;
            bit_pattern <= 16'h0001; bit_invert <= 1'b0; bit_upper_chip <= 1'b0;
            bit_word_pos <= 2'd0; bit_good <= 1'b0;
            expected_bit_q <= '0;
            capture_choice <= 3'd1;
            settle <= '0;
            pause_sync <= 2'b11;
            wr_req <= 1'b0; rd_req <= 1'b0;
            errors <= 32'd0; passes <= 32'd0; trained <= 1'b0;
            capacity_code <= 2'd0;
            cal_good <= 1'b0; read_good <= 1'b0; probe_good <= 1'b0;
            expected_read_q <= '0;
            low_base <= 1'b0; low_alias <= 1'b0;
            last_read_data_q <= '0; last_expected_q <= '0;
            last_read_addr_q <= '0; last_read_kind_q <= 3'd0;
            last_capture_q <= 3'd0;
            first_fail_valid <= 1'b0; first_fail_kind <= 3'd0;
            first_fail_addr <= '0; first_fail_expected <= '0;
            first_fail_actual <= '0; first_fail_capture <= 3'd0;
        end else begin
            pause_sync <= {pause_sync[0], pause_issue};
            if (rd_ack && (state == S_CAL_ACK || state == S_PR_ACK ||
                           state == S_LOW_ACK || state == S_BR_ACK || state == S_R_ACK)) begin
                last_read_data_q <= rd_data;
                last_read_addr_q <= rd_addr;
                last_capture_q <= capture_choice;
                last_read_kind_q <= state == S_CAL_ACK ? 3'd1 :
                                    state == S_PR_ACK ? 3'd2 :
                                    state == S_LOW_ACK ? 3'd3 :
                                    state == S_BR_ACK ? 3'd5 : 3'd4;
                last_expected_q <= state == S_BR_ACK ? expected_bit_q :
                                   state == S_R_ACK ? expected_read_q :
                                   probe_words(read_site);
            end
            if (terminal_fail && !first_fail_valid) begin
                first_fail_valid <= 1'b1;
                first_fail_kind <= last_read_kind_q;
                first_fail_addr <= last_read_addr_q;
                first_fail_expected <= last_expected_q;
                first_fail_actual <= last_read_data_q;
                first_fail_capture <= last_capture_q;
            end
            case (state)
                S_WAIT_READY: if (sd_ready) state <= pause ? S_HOLD : S_PW_REQ;
                // Write the four-word reference, then each address-alias
                // probe. The data pattern differs for each tested location.
                S_PW_REQ: if (pause) state <= S_HOLD;
                          else begin wr_req <= 1'b1; state <= S_PW_ACK; end
                S_PW_ACK: if (wr_ack) begin wr_req <= 1'b0; state <= S_PW_GAP; end
                S_PW_GAP: if (!wr_ack) begin
                    if (pause) state <= S_HOLD;
                    else if (probe_pos == 2'd3) begin
                        probe_pos <= 2'd0;
                        if (probe_site == 2'd0) begin
                            choice_idx <= '0;
                            capture_choice <= capture_candidate(2'd0, attempt_index);
                            settle <= '0;
                            state <= S_CAL_SETTLE;
                        end else state <= S_PR_REQ;
                    end else begin
                        probe_pos <= probe_pos + 2'd1;
                        state <= S_PW_REQ;
                    end
                end
                S_W_REQ: if (pause) state <= S_HOLD;
                         else begin wr_req <= 1'b1; state <= S_W_ACK; end
                S_W_ACK: if (wr_ack) begin wr_req <= 1'b0; state <= S_W_GAP; end
                S_W_GAP: if (!wr_ack) begin
                    if (pause) state <= S_HOLD;
                    else if (word_index == last_word) begin
                        word_index <= '0;
                        state <= S_R_REQ;
                    end else begin word_index <= word_index + 17'd1; state <= S_W_REQ; end
                end
                S_CAL_SETTLE: if (pause) state <= S_HOLD;
                    else if (settle == 10'd511) state <= S_CAL_REQ;
                    else settle <= settle + 10'd1;
                S_CAL_REQ: if (pause) state <= S_HOLD;
                    else begin rd_req <= 1'b1; state <= S_CAL_ACK; end
                S_CAL_ACK: if (rd_ack) begin
                    rd_req <= 1'b0;
                    cal_good <= probe_match(rd_data, 2'd0);
                    state <= S_CAL_GAP;
                end
                S_CAL_GAP: if (!rd_ack) begin
                    if (pause) state <= S_HOLD;
                    else if (cal_good) begin
                        // Capture trained; now test for 32-vs-64-MiB column
                        // aliasing before exercising any further RAM.
                        probe_site <= 2'd1;
                        probe_pos <= 2'd0;
                        state <= S_PW_REQ;
                    end else if (choice_idx == 2'd3) begin
                        if (errors != 32'hffff_ffff) errors <= errors + 32'd1;
                        state <= S_HOLD;
                    end else begin
                        choice_idx <= choice_idx + 2'd1;
                        capture_choice <= capture_candidate(choice_idx + 2'd1, attempt_index);
                        settle <= '0;
                        state <= S_CAL_SETTLE;
                    end
                end
                S_PR_REQ: if (pause) state <= S_HOLD;
                    else begin rd_req <= 1'b1; state <= S_PR_ACK; end
                S_PR_ACK: if (rd_ack) begin
                    rd_req <= 1'b0;
                    probe_good <= probe_match(rd_data, probe_site);
                    state <= S_PR_GAP;
                end
                S_PR_GAP: if (!rd_ack) begin
                    if (pause) state <= S_HOLD;
                    else if (probe_site == 2'd1) begin
                        // The high column has to accept the distinct pattern.
                        // Read low column next to check if it was overwritten.
                        if (probe_good) state <= S_LOW_REQ;
                        else begin
                            errors <= errors + 32'd1; state <= S_HOLD;
                        end
                    end else begin
                        // nCS high selects chip 1 on a 128-MiB module. An
                        // absent chip cannot reproduce this 64-bit pattern.
                        capacity_code <= probe_good ? 2'd3 : 2'd2;
                        trained <= 1'b1;
                        word_index <= '0;
                        state <= S_BW_REQ;
                    end
                end
                S_LOW_REQ: if (pause) state <= S_HOLD;
                    else begin rd_req <= 1'b1; state <= S_LOW_ACK; end
                S_LOW_ACK: if (rd_ack) begin
                    rd_req <= 1'b0;
                    low_base <= probe_match(rd_data, 2'd0);
                    low_alias <= probe_match(rd_data, 2'd1);
                    state <= S_LOW_GAP;
                end
                S_LOW_GAP: if (!rd_ack) begin
                    if (pause) state <= S_HOLD;
                    else if (low_alias) begin
                        capacity_code <= 2'd1; // 32 MiB, high column aliases
                        trained <= 1'b1;
                        word_index <= '0;
                        state <= S_BW_REQ;
                    end else if (low_base) begin
                        // 64 MiB or 128 MiB: write/read the upper chip.
                        probe_site <= 2'd2;
                        probe_pos <= 2'd0;
                        state <= S_PW_REQ;
                    end else begin
                        errors <= errors + 32'd1; state <= S_HOLD;
                    end
                end
                // One 64-bit read per DQ walking pattern. Four consecutive
                // writes use 4..7 on every geometry and the upper chip's
                // equivalent addresses on 128-MiB modules.
                S_BW_REQ: if (pause) state <= S_HOLD;
                    else begin wr_req <= 1'b1; state <= S_BW_ACK; end
                S_BW_ACK: if (wr_ack) begin
                    wr_req <= 1'b0;
                    state <= S_BW_GAP;
                end
                S_BW_GAP: if (!wr_ack) begin
                    if (pause) state <= S_HOLD;
                    else if (bit_word_pos == 2'd3) begin
                        bit_word_pos <= 2'd0;
                        state <= S_BR_REQ;
                    end else begin
                        bit_word_pos <= bit_word_pos + 2'd1;
                        state <= S_BW_REQ;
                    end
                end
                S_BR_REQ: if (pause) state <= S_HOLD;
                    else begin
                        expected_bit_q <= {4{bit_test_word}};
                        rd_req <= 1'b1;
                        state <= S_BR_ACK;
                    end
                S_BR_ACK: if (rd_ack) begin
                    rd_req <= 1'b0;
                    bit_good <= (rd_data == expected_bit_q);
                    state <= S_BR_GAP;
                end
                S_BR_GAP: if (!rd_ack) begin
                    if (pause) state <= S_HOLD;
                    else if (!bit_good) begin
                        if (errors != 32'hffff_ffff) errors <= errors + 32'd1;
                        state <= S_HOLD;
                    end else if (bit_pattern == 16'h8000) begin
                        bit_pattern <= 16'h0001;
                        if (bit_invert) begin
                            if (!bit_upper_chip && capacity_code == 2'd3) begin
                                bit_upper_chip <= 1'b1;
                                bit_invert <= 1'b0;
                                state <= S_BW_REQ;
                            end else begin
                                word_index <= '0;
                                state <= S_W_REQ;
                            end
                        end else begin
                            bit_invert <= 1'b1;
                            state <= S_BW_REQ;
                        end
                    end else begin
                        bit_pattern <= {bit_pattern[14:0], bit_pattern[15]};
                        state <= S_BW_REQ;
                    end
                end
                S_R_REQ: if (pause) state <= S_HOLD;
                    else begin
                        expected_read_q <= stress_words(word_index, passes);
                        rd_req <= 1'b1;
                        state <= S_R_ACK;
                    end
                S_R_ACK: if (rd_ack) begin
                    rd_req <= 1'b0;
                    read_good <= (rd_data == expected_read_q);
                    state <= S_R_GAP;
                end
                S_R_GAP: if (!rd_ack) begin
                    if (pause) state <= S_HOLD;
                    else if (!read_good) begin
                        if (errors != 32'hffff_ffff) errors <= errors + 32'd1;
                        state <= S_HOLD;
                    end else if (word_index == last_word - 17'd3) begin
                        passes <= passes + 32'd1;
                        word_index <= '0;
                        state <= S_W_REQ;
                    end else begin word_index <= word_index_plus4_q; state <= S_R_REQ; end
                end
                S_HOLD: ;  // reset by manager before the next PLL frequency
                default: state <= S_HOLD;
            endcase
        end
    end
endmodule
