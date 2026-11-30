// SPDX-License-Identifier: GPL-3.0-or-later
// Experimental 60..150 MHz / 5 MHz MiSTer Cyclone V DDRAM+SDRAM+CPU-fabric
// stress core. The OSD/video/UART stay at fixed 100 MHz while the three test
// loads share the reconfigurable clock. Build ONLY from quartus/ms2_stress.
module emu (
    `include "sys/emu_ports.vh"
);
    assign ADC_BUS  = 'Z;
    assign USER_OUT = '1;
    assign {UART_RTS, UART_DTR} = 0;
    assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
    assign VGA_SL = 0;
    assign VGA_F1 = 0;
    assign VGA_SCALER = 0;
    assign VGA_DISABLE = 0;
    assign HDMI_FREEZE = 0;
    assign HDMI_BLACKOUT = 0;
    assign HDMI_BOB_DEINT = 0;
    assign AUDIO_S = 0;
    assign AUDIO_L = 0;
    assign AUDIO_R = 0;
    assign AUDIO_MIX = 0;
    assign LED_DISK = 0;
    assign BUTTONS = 0;
    assign VIDEO_ARX = 12'd4;
    assign VIDEO_ARY = 12'd3;

    `include "build_id.v"
    localparam CONF_STR = {
        "MS2_Stress_60_150;;",
        "-;",
        "R[0],Restart selected sweep;",
        "O[1],Failure detail,Latest,First;",
        "O[6:2],Sweep start,Auto 60,65,70,75,80,85,90,95,100,105,110,115,120,125,130,135,140,145,150;",
        "V,v", `BUILD_DATE
    };
    wire [1:0] buttons;
    wire [127:0] status;
    wire clk_fixed, fixed_locked;
    pll pll (
        .refclk(CLK_50M), .rst(1'b0),
        .outclk_0(clk_fixed), .outclk_1(), .locked(fixed_locked)
    );
    hps_io #(.CONF_STR(CONF_STR)) hps_io (
        .clk_sys(clk_fixed), .HPS_BUS(HPS_BUS), .EXT_BUS(), .gamma_bus(),
        .buttons(buttons), .status(status), .status_menumask(16'd0)
    );

    wire management_reset = RESET || status[0] || buttons[1] || !fixed_locked;
    reg [2:0] fixed_por = 3'b000, fixed_reset = 3'b000;
    always @(posedge clk_fixed) begin
        fixed_por <= {fixed_por[1:0], fixed_locked};
        fixed_reset <= {fixed_reset[1:0], !management_reset};
    end

    // MiSTer releases the HPS FPGA-to-DDR port after the RBF is loaded.
    // Do not issue a single DDRAM command before the first HPS_IO enable,
    // RESET has settled low, and a further continuous 100 ms have elapsed.
    reg [2:0] ioe_s = '0, rs_s = '0;
    reg hps_alive = 1'b0, ddr_ok = 1'b0;
    reg [23:0] ok_cnt = '0;
    always @(posedge clk_fixed) begin
        ioe_s <= {ioe_s[1:0], HPS_BUS[34]};
        rs_s <= {rs_s[1:0], RESET};
        if (!fixed_por[2]) begin
            hps_alive <= 1'b0;
            ddr_ok <= 1'b0;
            ok_cnt <= '0;
        end else begin
            if (ioe_s[2]) hps_alive <= 1'b1;
            if (rs_s[2] || !hps_alive) begin
                ddr_ok <= 1'b0;
                ok_cnt <= '0;
            end else if (!ddr_ok) begin
                ok_cnt <= ok_cnt + 24'd1;
                if (ok_cnt >= 24'd10_000_000) ddr_ok <= 1'b1;
            end
        end
    end

    wire clk_test, test_pll_locked, pll_ack, pll_invalid;
    wire [4:0] freq_index;
    wire [1:0] attempt_index;
    wire pll_request;
    wire pause_issue, test_reset_n, sweep_done, sweep_fail, sweep_any_fail, result_valid;
    wire [2:0] failure_reason;
    wire [3:0] sweep_state;
    wire [2:0] sweep_minutes;
    wire [5:0] sweep_seconds;
    wire [18:0] sweep_history_tested, sweep_history_failed;
    // The MiSTer OSD is clocked at 100 MHz; let the selected start step
    // settle through two 50-MHz management flops. Only controller reset
    // consumes it, so changing the menu never retunes a running PLL.
    reg [4:0] start_freq_s1 = 5'd0, start_freq_s2 = 5'd0;
    always @(posedge CLK_50M) begin
        start_freq_s1 <= status[6:2];
        start_freq_s2 <= start_freq_s1;
    end
    ms2_sweep_pll sweep_pll (
        .clk_50(CLK_50M), .reset(management_reset),
        .request_index(freq_index), .request_toggle(pll_request),
        .acknowledge_toggle(pll_ack), .invalid_index(pll_invalid),
        .test_clk(clk_test), .locked(test_pll_locked)
    );

    wire ddr_idle, ddr_error, ddr_multi_error, ddr_complete_toggle;
    wire sdram_idle, sdram_trained;
    wire [2:0] sdram_capture;
    wire [1:0] sdram_capacity;
    wire [31:0] sdram_errors, sdram_passes, cpu_mul_errors, cpu_alu_errors, cpu_sig;
    wire s1_first_fail_valid;
    wire [2:0] s1_first_fail_kind, s1_first_fail_capture;
    wire [25:0] s1_first_fail_addr;
    wire [63:0] s1_first_fail_expected, s1_first_fail_actual;
    wire sdram2_idle, sdram2_trained;
`ifdef MISTER_DUAL_SDRAM
    wire second_enabled = SDRAM2_EN;
`else
    wire second_enabled = 1'b0;
`endif
    wire [1:0] sdram2_capacity;
    wire [2:0] sdram2_capture;
    wire [31:0] sdram2_errors, sdram2_passes;
    wire s2_first_fail_valid;
    wire [2:0] s2_first_fail_kind, s2_first_fail_capture;
    wire [25:0] s2_first_fail_addr;
    wire [63:0] s2_first_fail_expected, s2_first_fail_actual;
    wire [63:0] cpu_cycles;
    wire s1_err = sdram_errors != 32'd0;
    wire s2_err = sdram2_errors != 32'd0;
    wire cpu_mul_err = cpu_mul_errors != 32'd0;
    wire cpu_alu_err = cpu_alu_errors != 32'd0;
    // Per-test-clock monotone counters are reduced to sticky predicates
    // before CDC. The sweep controller synchronizes this level at 50 MHz.
    wire test_multiple_errors = ddr_multi_error ||
        (sdram_errors >= 32'd2) || (sdram2_errors >= 32'd2) ||
        (cpu_mul_errors >= 32'd2) || (cpu_alu_errors >= 32'd2) ||
        (s1_err && s2_err) || (cpu_mul_err && cpu_alu_err) ||
        (ddr_error && (s1_err || s2_err || cpu_mul_err || cpu_alu_err)) ||
        ((s1_err || s2_err) && (cpu_mul_err || cpu_alu_err));
    reg [2:0] ddr_idle_s = '0, avl_idle_s = '0;
    reg [2:0] sdram_idle_s = '0, sdram2_idle_s = '0, cpu_idle_s = '0;
    wire cpu_idle;
    // The production Model 3 DDR output stage buffers accepted commands.
    // Include BOTH its output and skid slot in the drain handshake; a PLL
    // switch while either contains a command would lose a transfer.
    wire probe_ddram_busy;
    wire avl_stage_idle = !DDRAM_RD && !DDRAM_WE && !probe_ddram_busy;
    always @(posedge CLK_50M) begin
        ddr_idle_s <= {ddr_idle_s[1:0], ddr_idle};
        avl_idle_s <= {avl_idle_s[1:0], avl_stage_idle};
        sdram_idle_s <= {sdram_idle_s[1:0], sdram_idle};
        sdram2_idle_s <= {sdram2_idle_s[1:0], sdram2_idle};
        cpu_idle_s <= {cpu_idle_s[1:0], cpu_idle};
    end
    wire all_idle = ddr_idle_s[2] && avl_idle_s[2] &&
                    sdram_idle_s[2] && sdram2_idle_s[2] && cpu_idle_s[2];
    ms2_sweep_manager #(.REF_HZ(50_000_000), .DWELL_SECONDS(300)) controller (
        .clk_ref(CLK_50M), .rst(management_reset), .start(ddr_ok),
        .start_index(start_freq_s2),
        .pll_locked(test_pll_locked), .pll_ack_toggle(pll_ack), .pll_invalid,
        .ddram_idle(all_idle), .window_complete_toggle(ddr_complete_toggle),
        .memory_pass_complete((sdram_passes != 32'd0) &&
                              (!second_enabled || (sdram2_passes != 32'd0))),
        .test_error(ddr_error || (sdram_errors != 32'd0) ||
                    (sdram2_errors != 32'd0) ||
                    (cpu_mul_errors != 32'd0) || (cpu_alu_errors != 32'd0)),
        .test_error_multiple(test_multiple_errors),
        .freq_index, .attempt_index, .pll_request_toggle(pll_request), .pause_issue,
        .test_reset_n, .result_valid, .finished(sweep_done),
        .failed(sweep_fail), .any_failed(sweep_any_fail),
        .debug_state(sweep_state), .failure_reason,
        .elapsed_minutes(sweep_minutes), .elapsed_seconds(sweep_seconds),
        .history_tested(sweep_history_tested), .history_failed(sweep_history_failed)
    );

    reg [2:0] test_reset_sync = '0;
    always @(posedge clk_test or negedge test_reset_n) begin
        if (!test_reset_n) test_reset_sync <= '0;
        else test_reset_sync <= {test_reset_sync[1:0], test_pll_locked};
    end
    wire test_run = test_reset_sync[2];
    // The pause request comes from 50 MHz management and must not directly
    // gate registers in the independently reconfigured test-clock domain.
    reg [1:0] cpu_enable_sync = 2'b00;
    always @(posedge clk_test or negedge test_run) begin
        if (!test_run) cpu_enable_sync <= 2'b00;
        else cpu_enable_sync <= {cpu_enable_sync[0], !pause_issue};
    end
    ms2_cpu_fabric_stress cpu_stress (
        .clk(clk_test), .rst_n(test_run), .enable(cpu_enable_sync[1]), .idle(cpu_idle), .cycles(cpu_cycles),
        .multiply_errors(cpu_mul_errors), .alu_errors(cpu_alu_errors),
        .signature(cpu_sig)
    );

    wire [15:0] sdram_dq_out;
    wire sdram_dq_oe;
    assign SDRAM_DQ = sdram_dq_oe ? sdram_dq_out : 16'hzzzz;
    ms2_sdram_stress sdram_stress (
        .clk(clk_test), .rst_n(test_run), .enable(1'b1), .pause_issue, .attempt_index,
        .idle(sdram_idle), .trained(sdram_trained),
        .capacity_code(sdram_capacity),
        .capture_choice(sdram_capture), .errors(sdram_errors), .passes(sdram_passes),
        .first_fail_valid(s1_first_fail_valid), .first_fail_kind(s1_first_fail_kind),
        .first_fail_addr(s1_first_fail_addr),
        .first_fail_expected(s1_first_fail_expected),
        .first_fail_actual(s1_first_fail_actual),
        .first_fail_capture(s1_first_fail_capture),
        .SDRAM_CLK, .SDRAM_CKE, .SDRAM_nCS, .SDRAM_nRAS,
        .SDRAM_nCAS, .SDRAM_nWE, .SDRAM_BA, .SDRAM_A,
        .SDRAM_DQML, .SDRAM_DQMH,
        .SDRAM_DQ_OUT(sdram_dq_out), .SDRAM_DQ_OE(sdram_dq_oe), .SDRAM_DQ_IN(SDRAM_DQ)
    );

`ifdef MISTER_DUAL_SDRAM
    // SDRAM2_EN is MiSTer's external header-enable indication. Every second
    // header output stays high-Z until enabled, matching sys/emu_ports.vh.
    wire s2_enable = second_enabled;
    wire s2_clk, s2_cke, s2_cs, s2_ras, s2_cas, s2_we, s2_dqml, s2_dqmh, s2_dq_oe;
    wire [1:0] s2_ba;
    wire [12:0] s2_a;
    wire [15:0] s2_dq_out;
    assign SDRAM2_DQ = s2_enable && s2_dq_oe ? s2_dq_out : 16'hzzzz;
    assign SDRAM2_CLK = s2_enable ? s2_clk : 1'bz;
    assign SDRAM2_A = s2_enable ? s2_a : 13'bz;
    assign SDRAM2_BA = s2_enable ? s2_ba : 2'bz;
    assign SDRAM2_nCS = s2_enable ? s2_cs : 1'bz;
    assign SDRAM2_nRAS = s2_enable ? s2_ras : 1'bz;
    assign SDRAM2_nCAS = s2_enable ? s2_cas : 1'bz;
    assign SDRAM2_nWE = s2_enable ? s2_we : 1'bz;
    ms2_sdram_stress sdram2_stress (
        .clk(clk_test), .rst_n(test_run), .enable(s2_enable), .pause_issue, .attempt_index,
        .idle(sdram2_idle), .trained(sdram2_trained),
        .capacity_code(sdram2_capacity),
        .capture_choice(sdram2_capture), .errors(sdram2_errors), .passes(sdram2_passes),
        .first_fail_valid(s2_first_fail_valid), .first_fail_kind(s2_first_fail_kind),
        .first_fail_addr(s2_first_fail_addr),
        .first_fail_expected(s2_first_fail_expected),
        .first_fail_actual(s2_first_fail_actual),
        .first_fail_capture(s2_first_fail_capture),
        .SDRAM_CLK(s2_clk), .SDRAM_CKE(s2_cke),
        .SDRAM_nCS(s2_cs), .SDRAM_nRAS(s2_ras), .SDRAM_nCAS(s2_cas),
        .SDRAM_nWE(s2_we), .SDRAM_BA(s2_ba), .SDRAM_A(s2_a),
        .SDRAM_DQML(s2_dqml), .SDRAM_DQMH(s2_dqmh),
        .SDRAM_DQ_OUT(s2_dq_out), .SDRAM_DQ_OE(s2_dq_oe), .SDRAM_DQ_IN(SDRAM2_DQ)
    );
`else
    assign sdram2_idle = 1'b1;
    assign sdram2_trained = 1'b0;
    assign sdram2_capacity = 2'd0;
    assign sdram2_capture = 3'd0;
    assign sdram2_errors = 32'd0;
    assign sdram2_passes = 32'd0;
    assign s2_first_fail_valid = 1'b0;
    assign s2_first_fail_kind = 3'd0;
    assign s2_first_fail_addr = 26'd0;
    assign s2_first_fail_expected = 64'd0;
    assign s2_first_fail_actual = 64'd0;
    assign s2_first_fail_capture = 3'd0;
`endif

    // The memory probe draws to its own text framebuffer, not to MiSTer's
    // SDRAM-backed video buffer. The serial log is 115200 8N1 on UART_TXD.
    wire ce_pix, v_hs, v_vs, v_hb, v_vb;
    wire [7:0] v_r, v_g, v_b;
    wire [1:0] legacy_clk_sel;
    wire legacy_cfg_tgl;
    wire [4:0][31:0] debug_emu = '0;
    wire [7:0] probe_ddram_burstcnt, probe_ddram_be;
    wire [28:0] probe_ddram_addr;
    wire [63:0] probe_ddram_din;
    wire probe_ddram_we, probe_ddram_rd;
    // Existing, production-tested Avalon command register/skid stage.
    // It removes the direct HPS cmd_ready -> m3_ddr3p arbitration path;
    // read return signals remain directly connected to the core.
    m3_avl_reg #(.SKF(1'b1)) ddram_stage (
        .clk(clk_test), .rst_n(test_run),
        .u_rd(probe_ddram_rd), .u_we(probe_ddram_we),
        .u_addr(probe_ddram_addr), .u_burstcnt(probe_ddram_burstcnt),
        .u_din(probe_ddram_din), .u_be(probe_ddram_be),
        .u_busy(probe_ddram_busy),
        .DDRAM_RD, .DDRAM_WE, .DDRAM_ADDR, .DDRAM_BURSTCNT,
        .DDRAM_DIN, .DDRAM_BE, .DDRAM_BUSY
    );

    // HPS read-return VALID must not feed the read-head arbitration mux
    // directly at 150 MHz. Register data and valid together at the bridge
    // boundary; this adds one measured return-latency clock but preserves
    // every beat, its order and the outstanding-read drain handshake.
    // Unlike the FPGA command skid buffer, this stage has no backpressure:
    // every input cycle becomes exactly one output cycle, including gaps.
    logic [63:0] ddram_return_data_q;
    logic        ddram_return_valid_q;
    always_ff @(posedge clk_test or negedge test_run) begin
        if (!test_run) begin
            ddram_return_data_q <= '0;
            ddram_return_valid_q <= 1'b0;
        end else begin
            ddram_return_data_q <= DDRAM_DOUT;
            ddram_return_valid_q <= DDRAM_DOUT_READY;
        end
    end

    dp_core #(.BUILD(`BUILD_DATE), .SWEEP19(1'b1)) probe (
        .clk(clk_fixed), .por_n(fixed_por[2]), .rst_n(fixed_reset[2]),
        .ddr_ok(ddr_ok), .dbg_emu(debug_emu), .status(17'd0),
        .diag_show_first(status[1]),
        .sweep_index(freq_index), .sweep_attempt(attempt_index),
        .sweep_debug_state(sweep_state), .sweep_pll_ok(test_pll_locked),
        .sweep_all_idle(all_idle), .sweep_hps_ready(ddr_ok),
        .sweep_any_failed(sweep_any_fail),
        .sweep_minutes, .sweep_seconds,
        .sweep_history_tested, .sweep_history_failed,
        .sweep_pause(pause_issue),
        .cpu_mul_errors, .cpu_alu_errors,
        .sdram_errors, .sdram_passes, .sdram_capture, .sdram2_capture,
        .sdram1_first_fail_valid(s1_first_fail_valid),
        .sdram1_first_fail_kind(s1_first_fail_kind),
        .sdram1_first_fail_addr(s1_first_fail_addr),
        .sdram1_first_fail_expected(s1_first_fail_expected),
        .sdram1_first_fail_actual(s1_first_fail_actual),
        .sdram1_first_fail_capture(s1_first_fail_capture),
        .sdram2_first_fail_valid(s2_first_fail_valid),
        .sdram2_first_fail_kind(s2_first_fail_kind),
        .sdram2_first_fail_addr(s2_first_fail_addr),
        .sdram2_first_fail_expected(s2_first_fail_expected),
        .sdram2_first_fail_actual(s2_first_fail_actual),
        .sdram2_first_fail_capture(s2_first_fail_capture),
        .sdram1_capacity(sdram_capacity), .sdram2_capacity,
        .sdram2_errors, .sdram2_passes,
        .step_result_valid(result_valid), .step_failed(sweep_fail),
        .step_failure_reason(failure_reason),
        .sweep_idle(ddr_idle), .sweep_complete_toggle(ddr_complete_toggle),
        .sweep_error(ddr_error), .sweep_multiple_errors(ddr_multi_error),
        .clk_d(clk_test), .d_locked(test_pll_locked),
        .clk_sel(legacy_clk_sel), .cfg_tgl(legacy_cfg_tgl),
        .DDRAM_CLK, .DDRAM_BUSY(probe_ddram_busy),
        .DDRAM_BURSTCNT(probe_ddram_burstcnt), .DDRAM_ADDR(probe_ddram_addr),
        .DDRAM_DIN(probe_ddram_din), .DDRAM_BE(probe_ddram_be),
        .DDRAM_WE(probe_ddram_we), .DDRAM_RD(probe_ddram_rd),
        .DDRAM_DOUT(ddram_return_data_q), .DDRAM_DOUT_READY(ddram_return_valid_q),
        .ce_pix, .v_hs, .v_vs, .v_hblank(v_hb), .v_vblank(v_vb),
        .v_r, .v_g, .v_b, .uart_tx(UART_TXD)
    );

    assign CLK_VIDEO = clk_fixed;
    assign CE_PIXEL = ce_pix;
    assign VGA_R = v_r;
    assign VGA_G = v_g;
    assign VGA_B = v_b;
    assign VGA_HS = v_hs;
    assign VGA_VS = v_vs;
    assign VGA_DE = !(v_hb || v_vb);
    assign LED_USER = sweep_any_fail;
    assign LED_POWER = sweep_done;
endmodule
