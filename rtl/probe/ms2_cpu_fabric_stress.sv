// SPDX-License-Identifier: GPL-3.0-or-later
// Arithmetic/DSP/ALM stress at the exact FPGA clock under test.
// This is NOT a PPC603 pipeline test; it exercises independent multiplier
// decompositions, carry chains, XOR logic and counters in the Cyclone V fabric.
// Read outputs only after disabling the clock domain and synchronizing them.
module ms2_cpu_fabric_stress (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        enable, // held stable while RAM requests drain/log
    output logic        idle,   // all compare stages and counters have drained
    output logic [63:0] cycles = 64'd0,
    output logic [31:0] multiply_errors = 32'd0,
    output logic [31:0] alu_errors = 32'd0,
    output logic [31:0] signature = 32'h31415926
);
    logic [31:0] lfsr = 32'hac12_4567;
    logic [31:0] product_full, product_parts;
    logic [31:0] sum_full, sum_parts;
    logic         compare_valid = 1'b0;
    // Stress-only second result stage separates the Cyclone V DSP-output
    // carry chain from the mismatch comparator at 150 MHz. The #28–#30
    // fits repeatedly routed DSP OTERM -> 32-bit product carry -> compare
    // flag with about -0.27 ns slack. Preserve the sample association by
    // registering BOTH the full and decomposed products (and ALU values).
    logic [31:0] full_check_q, parts_check_q, sum_check_q, sum_parts_check_q;
    logic compare_valid_q = 1'b0;
    // Four independent byte comparisons avoid a single 32-bit XOR/reduction
    // tree between DSP outputs and the mismatch flop (the #13 150-MHz path).
    // The OR of these REGISTERED flags reaches the saturating error counters
    // on the next clock, preserving the existing comparison latency.
    logic [3:0]   mul_bad_byte_q = '0, alu_bad_byte_q = '0;
    wire          mul_bad_q = |mul_bad_byte_q;
    wire          alu_bad_q = |alu_bad_byte_q;
    assign idle = !enable && !compare_valid && !compare_valid_q &&
                  !mul_bad_q && !alu_bad_q;

    wire [31:0] a = lfsr ^ 32'hc7a2_9d11;
    wire [31:0] b = {lfsr[10:0], lfsr[31:11]} ^ 32'h5b6e_3133;
    wire [31:0] cross0 = 32'(a[15:0] * b[15:0]);
    wire [15:0] cross1 = 16'(a[31:16] * b[15:0]);
    wire [15:0] cross2 = 16'(a[15:0] * b[31:16]);

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            cycles <= 64'd0;
            multiply_errors <= 32'd0;
            alu_errors <= 32'd0;
            signature <= 32'h31415926;
            lfsr <= 32'hac12_4567;
            compare_valid <= 1'b0;
            compare_valid_q <= 1'b0;
            full_check_q <= '0;
            parts_check_q <= '0;
            sum_check_q <= '0;
            sum_parts_check_q <= '0;
            mul_bad_byte_q <= '0;
            alu_bad_byte_q <= '0;
        end else begin
            // One register between multiplier results and error counters.
            // The old DSP output -> 32-bit compare -> saturating increment
            // was a 150-MHz critical path (-1.278 ns in TimeQuest #8).
            // compare_valid is a one-cycle delayed sample-enable: the final
            // multiplication is still checked after enable falls, and both
            // pending flags flush before the manager may reset this clock.
            compare_valid <= enable;
            compare_valid_q <= compare_valid;
            full_check_q <= product_full;
            parts_check_q <= product_parts;
            sum_check_q <= sum_full;
            sum_parts_check_q <= sum_parts;
            for (int k = 0; k < 4; k++) begin
                mul_bad_byte_q[k] <= compare_valid_q &&
                    (full_check_q[k*8 +: 8] != parts_check_q[k*8 +: 8]);
                alu_bad_byte_q[k] <= compare_valid_q &&
                    (sum_check_q[k*8 +: 8] != sum_parts_check_q[k*8 +: 8]);
            end
            if (mul_bad_q && multiply_errors != 32'hffff_ffff)
                multiply_errors <= multiply_errors + 32'd1;
            if (alu_bad_q && alu_errors != 32'hffff_ffff)
                alu_errors <= alu_errors + 32'd1;
            if (enable) begin
                lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                product_full <= a * b;
                product_parts <= cross0 + {cross1 + cross2, 16'd0};
                sum_full <= a + b;
                sum_parts <= (a ^ b) + ((a & b) << 1);
                cycles <= cycles + 64'd1;
                if (compare_valid)
                    signature <= {signature[30:0], signature[31]} ^ product_full ^ sum_full;
            end
        end
    end
endmodule
