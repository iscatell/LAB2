/*
 * atan2_cordic_pipelined.sv
 *
 * Fully pipelined CORDIC atan2(y, x) accelerator.
 * Laboratory Work #4 (Variant 10).
 *
 * Bit-accurate to Python reference model (10-atan2_cordic.py).
 * Format:
 *   Inputs:  x_bi, y_bi (32-bit signed integers, Q16.16)
 *   Output:  angle_bo (32-bit signed, Q3.29 format, radians in [-pi, pi])
 *
 * Pipeline Architecture:
 *   - Stage 0:       Input capture & pre-rotation to right half-plane (x >= 0)
 *   - Stages 1..32:  32 pipelined CORDIC vectoring stages (1 iteration per stage)
 *   - Stage 33:      Angle normalization to [-pi, pi] & output register
 *
 * Performance:
 *   - Initiation Interval (II): 1 clock cycle
 *   - Latency:                  34 clock cycles (340 ns @ 100 MHz)
 *   - Throughput:               1 operation/cycle (100 Mop/s @ 100 MHz)
 */

`timescale 1ns / 1ps

module atan2_cordic_pipelined (
    input  logic               clk_i,
    input  logic               rst_i,
    input  logic               valid_i,
    input  logic signed [31:0] y_bi,
    input  logic signed [31:0] x_bi,
    output logic signed [31:0] angle_bo,
    output logic               valid_bo
);

    // ============================================================
    // CORDIC Constants (Q3.29 format: 3 integer bits, 29 frac bits)
    // ============================================================
    localparam int ITERATIONS = 32;

    localparam logic signed [63:0] PI     = 64'sh000000006487ed51; // round(pi * 2^29)
    localparam logic signed [63:0] TWO_PI = 64'sh00000000c90fdaa2; // round(2*pi * 2^29)

    // Precomputed atan(2^-i) table in Q3.29 format
    localparam logic signed [63:0] ATAN_TABLE [0:31] = '{
        64'sh1921fb54, 64'sh0ed63383, 64'sh07d6dd7e, 64'sh03fab753,
        64'sh01ff55bb, 64'sh00ffeaae, 64'sh007ffd55, 64'sh003fffab,
        64'sh001ffff5, 64'sh000fffff, 64'sh00080000, 64'sh00040000,
        64'sh00020000, 64'sh00010000, 64'sh00008000, 64'sh00004000,
        64'sh00002000, 64'sh00001000, 64'sh00000800, 64'sh00000400,
        64'sh00000200, 64'sh00000100, 64'sh00000080, 64'sh00000040,
        64'sh00000020, 64'sh00000010, 64'sh00000008, 64'sh00000004,
        64'sh00000002, 64'sh00000001, 64'sh00000000, 64'sh00000000
    };

    // ============================================================
    // Pipeline Registers: Stage 0 (pre-rotation) .. Stage 32 (after iter 31)
    // ============================================================
    logic signed [63:0] x_pipe       [0:ITERATIONS];
    logic signed [63:0] y_pipe       [0:ITERATIONS];
    logic signed [63:0] angle_pipe   [0:ITERATIONS];
    logic               is_zero_pipe [0:ITERATIONS];
    logic               valid_pipe   [0:ITERATIONS];

    // ============================================================
    // Stages 0..32: Pre-rotation and 32 CORDIC Vectoring Stages
    // ============================================================
    always_ff @(posedge clk_i) begin : cordic_pipeline_stages
        if (rst_i) begin
            for (int i = 0; i <= ITERATIONS; i++) begin
                x_pipe[i]       <= 64'sd0;
                y_pipe[i]       <= 64'sd0;
                angle_pipe[i]   <= 64'sd0;
                is_zero_pipe[i] <= 1'b0;
                valid_pipe[i]   <= 1'b0;
            end
        end else begin
            // Stage 0: Input capture & pre-rotation into right half-plane (x >= 0)
            valid_pipe[0]   <= valid_i;
            is_zero_pipe[0] <= (x_bi == 32'sd0 && y_bi == 32'sd0);

            if (x_bi < 32'sd0) begin
                x_pipe[0]     <= -{{32{x_bi[31]}}, x_bi};
                y_pipe[0]     <= -{{32{y_bi[31]}}, y_bi};
                angle_pipe[0] <= PI;
            end else begin
                x_pipe[0]     <= {{32{x_bi[31]}}, x_bi};
                y_pipe[0]     <= {{32{y_bi[31]}}, y_bi};
                angle_pipe[0] <= 64'sd0;
            end

            // Stages 1..32: 1 CORDIC iteration per pipeline register stage
            for (int i = 0; i < ITERATIONS; i++) begin
                valid_pipe[i+1]   <= valid_pipe[i];
                is_zero_pipe[i+1] <= is_zero_pipe[i];

                if (y_pipe[i] > 64'sd0) begin
                    x_pipe[i+1]     <= x_pipe[i] + ($signed(y_pipe[i]) >>> i);
                    y_pipe[i+1]     <= y_pipe[i] - ($signed(x_pipe[i]) >>> i);
                    angle_pipe[i+1] <= angle_pipe[i] + ATAN_TABLE[i];
                end else begin
                    x_pipe[i+1]     <= x_pipe[i] - ($signed(y_pipe[i]) >>> i);
                    y_pipe[i+1]     <= y_pipe[i] + ($signed(x_pipe[i]) >>> i);
                    angle_pipe[i+1] <= angle_pipe[i] - ATAN_TABLE[i];
                end
            end
        end
    end

    // ============================================================
    // Stage 33: Angle Normalization to [-PI, PI] and Output Register
    // ============================================================
    logic signed [63:0] angle_norm_comb;

    always_comb begin : normalize_stage_comb
        if (angle_pipe[ITERATIONS] > PI) begin
            angle_norm_comb = angle_pipe[ITERATIONS] - TWO_PI;
        end else if (angle_pipe[ITERATIONS] < -PI) begin
            angle_norm_comb = angle_pipe[ITERATIONS] + TWO_PI;
        end else begin
            angle_norm_comb = angle_pipe[ITERATIONS];
        end
    end

    always_ff @(posedge clk_i) begin : output_stage_reg
        if (rst_i) begin
            angle_bo <= 32'sd0;
            valid_bo <= 1'b0;
        end else begin
            valid_bo <= valid_pipe[ITERATIONS];
            if (is_zero_pipe[ITERATIONS]) begin
                angle_bo <= 32'sd0;
            end else begin
                angle_bo <= angle_norm_comb[31:0];
            end
        end
    end

endmodule
