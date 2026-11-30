// SPDX-License-Identifier: GPL-3.0-or-later
// 19-frequency sweep controller, on a fixed 50 MHz management clock.
// The DDRAM traffic generator MUST implement pause_issue and idle semantics:
// idle means NO outstanding DDRAM reads/writes and NO pending read data.
// Connected only in the separate ms2_stress_emu project; legacy probes do
// not enable the SWEEP19 parameter or its clock-domain drain handshake.
module ms2_sweep_manager #(
    parameter int unsigned REF_HZ = 50_000_000,
    parameter int unsigned DWELL_SECONDS = 300,    // 5 minutes per step: 95 min total
    parameter int unsigned SETTLE_MS = 20,
    parameter int unsigned REPORT_MS = 100,  // UART snapshot before next PLL reset
    parameter int unsigned TIMEOUT_SECONDS = 30
) (
    input  logic       clk_ref,
    input  logic       rst,
    input  logic       start,
    input  logic [4:0] start_index, // sampled only on reset; 0=60 MHz, 18=150 MHz
    input  logic       pll_locked,
    input  logic       pll_ack_toggle,
    input  logic       pll_invalid,     // invalid PLL reconfiguration is fatal
    input  logic       ddram_idle,
    input  logic       window_complete_toggle, // CDC toggle: full DDR case sweep
    input  logic       test_error,       // CDC sticky: DDRAM/SDRAM/CPU data error
    input  logic       test_error_multiple, // at least two data mismatches in this attempt
    input  logic       memory_pass_complete, // SDRAM passes > 0 for all enabled slots
    output logic [4:0] freq_index = 5'd0,
    output logic [1:0] attempt_index = 2'd0, // 0 initial, 1..3 confirmation attempts
    output logic       pll_request_toggle = 1'b0,
    output logic       pause_issue,
    output logic       test_reset_n,
    output logic       result_valid = 1'b0,  // one ref-clock cycle at end of a step
    output logic       finished = 1'b0,
    output logic       failed = 1'b0,   // per-frequency flag in the S report
    output logic       any_failed = 1'b0, // sticky flag across the full sweep
    output logic [3:0] debug_state, // current management state for video scoreboard
    output logic [2:0] elapsed_minutes = 3'd0,
    output logic [5:0] elapsed_seconds = 6'd0,
    output logic [18:0] history_tested = 19'd0,
    output logic [18:0] history_failed = 19'd0,
    output logic [2:0] failure_reason = 3'd0
);
    typedef enum logic [3:0] {
        S_WAIT, S_REQUEST, S_ACK, S_LOCK, S_TEST, S_DRAIN,
        S_REPORT, S_DONE, S_FAIL
    } state_t;
    state_t state = S_WAIT;
    assign debug_state = 4'(state);
    logic [63:0] ticks = '0;
    logic [63:0] lock_wait = '0;
    logic [63:0] window_wait = '0;
    logic [31:0] second_ticks = 32'd0;
    logic [1:0] lock_sync = 2'b00;
    logic [1:0] invalid_sync = 2'b00;
    logic [1:0] ack_sync = 2'b00;
    logic [1:0] idle_sync = 2'b00;
    logic [1:0] error_sync = 2'b00;
    logic [1:0] multiple_sync = 2'b00;
    logic [1:0] memory_sync = 2'b00;
    logic [1:0] complete_sync = 2'b00;
    logic complete_prev = 1'b0;
    logic saw_complete = 1'b0;
    logic step_had_error = 1'b0;
    logic retry_needed = 1'b0;
    logic retry_failed = 1'b0;
    logic [2:0] retry_failure_reason = 3'd0;
    localparam logic [63:0] DWELL_CYCLES = 64'(REF_HZ) * 64'(DWELL_SECONDS);
    localparam logic [63:0] LOCK_CYCLES = 64'(REF_HZ) * 64'(SETTLE_MS) / 64'd1000;
    localparam logic [63:0] REPORT_CYCLES = 64'(REF_HZ) * 64'(REPORT_MS) / 64'd1000;
    localparam logic [63:0] TIMEOUT_CYCLES = 64'(REF_HZ) * 64'(TIMEOUT_SECONDS);

    assign pause_issue = state != S_TEST;
    assign test_reset_n = state == S_TEST || state == S_DRAIN || state == S_REPORT;

    always_ff @(posedge clk_ref) begin
        lock_sync <= {lock_sync[0], pll_locked};
        invalid_sync <= {invalid_sync[0], pll_invalid};
        ack_sync <= {ack_sync[0], pll_ack_toggle};
        idle_sync <= {idle_sync[0], ddram_idle};
        error_sync <= {error_sync[0], test_error};
        multiple_sync <= {multiple_sync[0], test_error_multiple};
        memory_sync <= {memory_sync[0], memory_pass_complete};
        complete_sync <= {complete_sync[0], window_complete_toggle};
        complete_prev <= complete_sync[1];
        result_valid <= 1'b0;
        if (rst) begin
            state <= S_WAIT;
            freq_index <= (start_index <= 5'd18) ? start_index : 5'd0;
            attempt_index <= 2'd0;
            ticks <= '0;
            lock_wait <= '0;
            window_wait <= '0;
            second_ticks <= 32'd0;
            elapsed_minutes <= 3'd0;
            elapsed_seconds <= 6'd0;
            history_tested <= 19'd0;
            history_failed <= 19'd0;
            saw_complete <= 1'b0;
            step_had_error <= 1'b0;
            retry_needed <= 1'b0;
            retry_failed <= 1'b0;
            retry_failure_reason <= 3'd0;
            failed <= 1'b0;
            any_failed <= 1'b0;
            finished <= 1'b0;
            failure_reason <= 3'd0;
            pll_request_toggle <= ack_sync[1];
        end else begin
            case (state)
                S_WAIT: if (start && idle_sync[1]) state <= S_REQUEST;
                S_REQUEST: begin
                    pll_request_toggle <= !pll_request_toggle;
                    ticks <= '0;
                    saw_complete <= 1'b0;
                    second_ticks <= 32'd0;
                    elapsed_minutes <= 3'd0;
                    elapsed_seconds <= 6'd0;
                    step_had_error <= 1'b0;
                    retry_needed <= 1'b0;
                    failed <= 1'b0;
                    failure_reason <= 3'd0;
                    state <= S_ACK;
                end
                S_ACK: if (ack_sync[1] == pll_request_toggle) begin
                    ticks <= '0;
                    lock_wait <= '0;
                    state <= S_LOCK;
                end else if (ticks >= TIMEOUT_CYCLES) begin
                    failed <= 1'b1; any_failed <= 1'b1;
                    failure_reason <= 3'd1; state <= S_FAIL;
                end else ticks <= ticks + 64'd1;
                S_LOCK: begin
                    lock_wait <= lock_wait + 64'd1;
                    if (lock_wait >= TIMEOUT_CYCLES) begin
                        failed <= 1'b1; any_failed <= 1'b1;
                        failure_reason <= 3'd5; state <= S_FAIL;
                    end else if (!lock_sync[1]) ticks <= '0;
                    else if (ticks >= LOCK_CYCLES) begin
                        ticks <= '0;
                        window_wait <= '0;
                        state <= S_TEST;
                    end else ticks <= ticks + 64'd1;
                end
                S_TEST: if (!lock_sync[1] || invalid_sync[1]) begin
                    // We cannot trust DDR drain or subsequent clocks after
                    // a PLL failure. Abort rather than blindly sweeping.
                    failed <= 1'b1; any_failed <= 1'b1;
                    failure_reason <= invalid_sync[1] ? 3'd5 : 3'd2;
                    state <= S_FAIL;
                end else begin
                    // Measured on the stable 50-MHz reference, never on the
                    // PLL clock being stressed. Only time in S_TEST counts.
                    if (second_ticks == 32'(REF_HZ - 1)) begin
                        second_ticks <= 32'd0;
                        if (elapsed_seconds == 6'd59) begin
                            elapsed_seconds <= 6'd0;
                            if (elapsed_minutes != 3'd7)
                                elapsed_minutes <= elapsed_minutes + 3'd1;
                        end else elapsed_seconds <= elapsed_seconds + 6'd1;
                    end else second_ticks <= second_ticks + 32'd1;
                    // A first error at this MHz triggers three full-length
                    // confirmations, even if the SDRAM engine stops after
                    // its first terminal mismatch. Keep the failed baseline
                    // in the history and drain DDRAM before retrying.
                    if (error_sync[1]) begin
                        if (!step_had_error) begin
                            if (attempt_index == 2'd0)
                                retry_needed <= 1'b1;
                            step_had_error <= 1'b1;
                        end
                        // Also catch a second mismatch in this very attempt.
                        if (multiple_sync[1] && attempt_index == 2'd0)
                            retry_needed <= 1'b1;
                        if (!failed) begin
                            failed <= 1'b1; any_failed <= 1'b1;
                            failure_reason <= 3'd3;
                        end
                    end
                    if (complete_sync[1] != complete_prev) begin
                        saw_complete <= 1'b1;
                        window_wait <= '0;
                    end else window_wait <= window_wait + 64'd1;
                    if (window_wait >= TIMEOUT_CYCLES) begin
                        failed <= 1'b1; any_failed <= 1'b1;
                        if (!failed && !error_sync[1]) failure_reason <= 3'd6;
                        if (!step_had_error) begin
                            if (attempt_index == 2'd0)
                                retry_needed <= 1'b1;
                            step_had_error <= 1'b1;
                        end
                        state <= S_DRAIN;
                        ticks <= '0;
                    end else if (ticks >= DWELL_CYCLES && saw_complete) begin
                        ticks <= '0;
                        if (!memory_sync[1]) begin
                            failed <= 1'b1; any_failed <= 1'b1;
                            if (!failed && !error_sync[1]) failure_reason <= 3'd7;
                            if (!step_had_error) begin
                                if (attempt_index == 2'd0)
                                    retry_needed <= 1'b1;
                                step_had_error <= 1'b1;
                            end
                        end
                        state <= S_DRAIN;
                    end else if (ticks < DWELL_CYCLES) ticks <= ticks + 64'd1;
                end
                S_DRAIN: if (idle_sync[1]) begin
                    result_valid <= 1'b1;
                    ticks <= '0;
                    state <= S_REPORT;
                end else if (ticks >= TIMEOUT_CYCLES) begin
                    failed <= 1'b1; any_failed <= 1'b1;
                    failure_reason <= 3'd4; state <= S_FAIL;
                end else ticks <= ticks + 64'd1;
                // Keep the test clock and error counters unchanged while
                // UART reporting drains. A missing snapshot must not be
                // replaced with values from the *next* frequency.
                S_REPORT: if (ticks >= REPORT_CYCLES) begin
                    ticks <= '0;
                    history_tested[freq_index] <= 1'b1;
                    if (failed) history_failed[freq_index] <= 1'b1;
                    if (attempt_index != 2'd0) begin
                        if (failed) begin
                            retry_failed <= 1'b1;
                            if (!retry_failed) retry_failure_reason <= failure_reason;
                        end
                        if (attempt_index == 2'd3) begin
                            // All three 5-minute confirmations are logged.
                            // Even ONE failed retry means stop the sweep.
                            if (failed || retry_failed) begin
                                // The final confirmation may pass after an
                                // earlier failing retry. Preserve its actual
                                // cause instead of displaying REASON 0.
                                if (!failed) failure_reason <= retry_failure_reason;
                                state <= S_FAIL;
                            end
                            else if (freq_index == 5'd18) begin
                                finished <= 1'b1; state <= S_DONE;
                            end else begin
                                attempt_index <= 2'd0;
                                freq_index <= freq_index + 5'd1;
                                state <= S_REQUEST;
                            end
                        end else begin
                            attempt_index <= attempt_index + 2'd1;
                            state <= S_REQUEST;
                        end
                    end else if (retry_needed) begin
                        // Any failed baseline at this MHz: verify 3 times.
                        retry_failed <= 1'b0;
                        retry_failure_reason <= 3'd0;
                        attempt_index <= 2'd1;
                        state <= S_REQUEST;
                    end else if (freq_index == 5'd18) begin
                        finished <= 1'b1; state <= S_DONE;
                    end else begin
                        freq_index <= freq_index + 5'd1;
                        state <= S_REQUEST;
                    end
                end else ticks <= ticks + 64'd1;
                default: ; // S_DONE/S_FAIL latch until reset
            endcase
        end
    end
endmodule
