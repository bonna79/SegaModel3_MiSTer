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
    input  logic       pll_locked,
    input  logic       pll_ack_toggle,
    input  logic       ddram_idle,
    input  logic       window_complete_toggle, // CDC toggle: full DDR case sweep
    input  logic       test_error,       // CDC sticky: DDRAM or CPU error observed
    input  logic       memory_pass_complete, // SDRAM passes > 0 for all enabled slots
    output logic [4:0] freq_index = 5'd0,
    output logic       pll_request_toggle = 1'b0,
    output logic       pause_issue,
    output logic       test_reset_n,
    output logic       result_valid = 1'b0,  // one ref-clock cycle at end of a step
    output logic       finished = 1'b0,
    output logic       failed = 1'b0,
    output logic [2:0] failure_reason = 3'd0
);
    typedef enum logic [3:0] {
        S_WAIT, S_REQUEST, S_ACK, S_LOCK, S_TEST, S_DRAIN,
        S_REPORT, S_DONE, S_FAIL
    } state_t;
    state_t state = S_WAIT;
    logic [63:0] ticks = '0;
    logic [63:0] lock_wait = '0;
    logic [63:0] window_wait = '0;
    logic [1:0] lock_sync = 2'b00;
    logic [1:0] ack_sync = 2'b00;
    logic [1:0] idle_sync = 2'b00;
    logic [1:0] error_sync = 2'b00;
    logic [1:0] memory_sync = 2'b00;
    logic [1:0] complete_sync = 2'b00;
    logic complete_prev = 1'b0;
    logic saw_complete = 1'b0;
    localparam logic [63:0] DWELL_CYCLES = 64'(REF_HZ) * 64'(DWELL_SECONDS);
    localparam logic [63:0] LOCK_CYCLES = 64'(REF_HZ) * 64'(SETTLE_MS) / 64'd1000;
    localparam logic [63:0] REPORT_CYCLES = 64'(REF_HZ) * 64'(REPORT_MS) / 64'd1000;
    localparam logic [63:0] TIMEOUT_CYCLES = 64'(REF_HZ) * 64'(TIMEOUT_SECONDS);

    assign pause_issue = state != S_TEST;
    assign test_reset_n = state == S_TEST || state == S_DRAIN || state == S_REPORT;

    always_ff @(posedge clk_ref) begin
        lock_sync <= {lock_sync[0], pll_locked};
        ack_sync <= {ack_sync[0], pll_ack_toggle};
        idle_sync <= {idle_sync[0], ddram_idle};
        error_sync <= {error_sync[0], test_error};
        memory_sync <= {memory_sync[0], memory_pass_complete};
        complete_sync <= {complete_sync[0], window_complete_toggle};
        complete_prev <= complete_sync[1];
        result_valid <= 1'b0;
        if (rst) begin
            state <= S_WAIT;
            freq_index <= 5'd0;
            ticks <= '0;
            lock_wait <= '0;
            window_wait <= '0;
            saw_complete <= 1'b0;
            failed <= 1'b0;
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
                    state <= S_ACK;
                end
                S_ACK: if (ack_sync[1] == pll_request_toggle) begin
                    ticks <= '0;
                    lock_wait <= '0;
                    state <= S_LOCK;
                end else if (ticks >= TIMEOUT_CYCLES) begin
                    failed <= 1'b1; failure_reason <= 3'd1; state <= S_FAIL;
                end else ticks <= ticks + 64'd1;
                S_LOCK: begin
                    lock_wait <= lock_wait + 64'd1;
                    if (lock_wait >= TIMEOUT_CYCLES) begin
                        failed <= 1'b1; failure_reason <= 3'd5; state <= S_FAIL;
                    end else if (!lock_sync[1]) ticks <= '0;
                    else if (ticks >= LOCK_CYCLES) begin
                        ticks <= '0;
                        window_wait <= '0;
                        state <= S_TEST;
                    end else ticks <= ticks + 64'd1;
                end
                S_TEST: if (!lock_sync[1]) begin
                    failed <= 1'b1; failure_reason <= 3'd2; state <= S_FAIL;
                end else if (error_sync[1]) begin
                    failed <= 1'b1; failure_reason <= 3'd3; state <= S_DRAIN;
                    ticks <= '0;
                end else begin
                    if (complete_sync[1] != complete_prev) begin
                        saw_complete <= 1'b1;
                        window_wait <= '0;
                    end else window_wait <= window_wait + 64'd1;
                    if (window_wait >= TIMEOUT_CYCLES) begin
                        failed <= 1'b1; failure_reason <= 3'd6; state <= S_DRAIN;
                        ticks <= '0;
                    end else if (ticks >= DWELL_CYCLES && saw_complete) begin
                        ticks <= '0;
                        if (!memory_sync[1]) begin
                            failed <= 1'b1; failure_reason <= 3'd7;
                        end
                        state <= S_DRAIN;
                    end else if (ticks < DWELL_CYCLES) ticks <= ticks + 64'd1;
                end
                S_DRAIN: if (idle_sync[1]) begin
                    result_valid <= 1'b1;
                    ticks <= '0;
                    state <= S_REPORT;
                end else if (ticks >= TIMEOUT_CYCLES) begin
                    failed <= 1'b1; failure_reason <= 3'd4; state <= S_FAIL;
                end else ticks <= ticks + 64'd1;
                // Keep the test clock and error counters unchanged while
                // UART reporting drains. A missing snapshot must not be
                // replaced with values from the *next* frequency.
                S_REPORT: if (ticks >= REPORT_CYCLES) begin
                    ticks <= '0;
                    if (failed) state <= S_FAIL;
                    else if (freq_index == 5'd18) begin finished <= 1'b1; state <= S_DONE; end
                    else begin freq_index <= freq_index + 5'd1; state <= S_REQUEST; end
                end else ticks <= ticks + 64'd1;
                default: ; // S_DONE/S_FAIL latch until reset
            endcase
        end
    end
endmodule
