/*
 * tb.sv
 *
 * Testbench for Lab 4: Pipelined CORDIC atan2(y, x) accelerator.
 * Verifies:
 *   1. UDM SoC CSR integration across all 4 quadrants, axes, and (0, 0).
 *   2. Direct streaming pipeline burst at Initiation Interval II = 1 clock cycle.
 */

`timescale 1ns / 1ps

`define HALF_PERIOD			5						//external 100 MHZ
`define DIVIDER_115200		32'd8680
`define DIVIDER_19200		32'd52083
`define DIVIDER_9600		32'd104166
`define DIVIDER_4800		32'd208333
`define DIVIDER_2400		32'd416666


module tb ();
//
logic CLK_100MHZ, RST, rx;
logic [15:0] SW;
logic [15:0] LED;

always #`HALF_PERIOD CLK_100MHZ = ~CLK_100MHZ;

always #1000 SW = SW + 8'h1;
	
NEXYS4_DDR
#(
	.SIM("YES")
) DUT (
	.CLK100MHZ(CLK_100MHZ)
    , .CPU_RESETN(!RST)
    
    , .SW(SW)
    , .LED(LED)

    , .UART_TXD_IN(rx)
    , .UART_RXD_OUT()
);

// Standalone pipelined instance for II = 1 back-to-back streaming verification
logic               pipe_tb_valid_in;
logic signed [31:0] pipe_tb_y_in;
logic signed [31:0] pipe_tb_x_in;
logic signed [31:0] pipe_tb_angle_out;
logic               pipe_tb_valid_out;

atan2_cordic_pipelined pipe_burst_inst (
    .clk_i   (CLK_100MHZ),
    .rst_i   (RST),
    .valid_i (pipe_tb_valid_in),
    .y_bi    (pipe_tb_y_in),
    .x_bi    (pipe_tb_x_in),
    .angle_bo(pipe_tb_angle_out),
    .valid_bo(pipe_tb_valid_out)
);

////reset all////
task RESET_ALL ();
    begin
    CLK_100MHZ = 1'b0;
    RST = 1'b1;
    rx = 1'b1;
    pipe_tb_valid_in = 1'b0;
    pipe_tb_y_in = 32'sd0;
    pipe_tb_x_in = 32'sd0;
    #(`HALF_PERIOD/2);
    RST = 1;
    #(`HALF_PERIOD*6);
    RST = 0;
    while (DUT.srst) WAIT(10);
    end
endtask

////wait////
task WAIT
    (
     input logic [15:0] periods
     );
    begin
    integer i;
    for (i=0; i<periods; i=i+1)
        begin
        #(`HALF_PERIOD*2);
        end
    end
endtask

`define UDM_RX_SIGNAL rx
`define UDM_BLOCK DUT.udm
`include "udm.svh"
udm_driver udm = new();

/////////////////////////
// main test procedure //
localparam CSR_LED_ADDR         = 32'h00000000;
localparam CSR_SW_ADDR          = 32'h00000004;
localparam CSR_Y_ADDR           = 32'h10000000;
localparam CSR_X_ADDR           = 32'h10000004;
localparam CSR_START_ADDR       = 32'h10000008;
localparam CSR_ANGLE_ADDR       = 32'h20000000;
localparam CSR_STATUS_ADDR      = 32'h20000004;
localparam TESTMEM_ADDR         = 32'h80000000;

localparam int BURST_LEN = 8;
logic signed [31:0] burst_y   [0:BURST_LEN-1];
logic signed [31:0] burst_x   [0:BURST_LEN-1];
logic signed [31:0] burst_exp [0:BURST_LEN-1];
int                 burst_out_idx;
int                 errors;

initial
    begin
    errors = 0;
    burst_out_idx = 0;

    burst_y   = '{ 32'sd100,  32'sd100, -32'sd100, -32'sd100,  32'sd100,  32'sd0,  32'sd0,   32'sd0 };
    burst_x   = '{ 32'sd100, -32'sd100, -32'sd100,  32'sd100,  32'sd0,    32'sd0,  32'sd100, -32'sd100 };
    burst_exp = '{ 32'sh191c9ac2, 32'sh4b60916b, 32'shb494ad71, 32'she6d8a41a,
                   32'sh324a5b8e, 32'sh00000000, 32'sh000664e6, 32'sh9b7e7795 };
    
	$display ("### SIMULATION STARTED (LAB 4 PIPELINED CORDIC) ###");
	
	SW = 8'h30;
	RESET_ALL();
	WAIT(100);

	// ============================================================
	// Part 1: Direct Pipeline Burst Test (II = 1 cycle, Latency = 34 cycles)
	// ============================================================
	$display ("--- Part 1: Pipeline Streaming Burst Test (II = 1, 8 consecutive cycles) ---");
	@(negedge CLK_100MHZ);
	for (int k = 0; k < BURST_LEN; k++) begin
	    pipe_tb_valid_in = 1'b1;
	    pipe_tb_y_in     = burst_y[k];
	    pipe_tb_x_in     = burst_x[k];
	    @(posedge CLK_100MHZ);
	    // Check if any output emerged simultaneously (for long bursts)
	    if (pipe_tb_valid_out) begin
	        if (pipe_tb_angle_out !== burst_exp[burst_out_idx]) begin
	            $error("[BURST FAIL] idx=%0d got=0x%08x exp=0x%08x", burst_out_idx, pipe_tb_angle_out, burst_exp[burst_out_idx]);
	            errors++;
	        end
	        burst_out_idx++;
	    end
	    @(negedge CLK_100MHZ);
	end
	pipe_tb_valid_in = 1'b0;
	pipe_tb_y_in     = 32'sd0;
	pipe_tb_x_in     = 32'sd0;

	// Drain pipeline and verify consecutive cycle-by-cycle outputs
	for (int c = 0; c < 45; c++) begin
	    @(posedge CLK_100MHZ);
	    #1;
	    if (pipe_tb_valid_out) begin
	        if (pipe_tb_angle_out !== burst_exp[burst_out_idx]) begin
	            $error("[BURST FAIL] idx=%0d y=%0d x=%0d got=0x%08x exp=0x%08x",
	                   burst_out_idx, burst_y[burst_out_idx], burst_x[burst_out_idx],
	                   pipe_tb_angle_out, burst_exp[burst_out_idx]);
	            errors++;
	        end else begin
	            $display("[BURST OK] idx=%0d y=%0d x=%0d angle=0x%08x",
	                     burst_out_idx, burst_y[burst_out_idx], burst_x[burst_out_idx], pipe_tb_angle_out);
	        end
	        burst_out_idx++;
	    end
	end

	if (burst_out_idx != BURST_LEN) begin
	    $error("[BURST FAIL] Expected %0d valid outputs, got %0d", BURST_LEN, burst_out_idx);
	    errors++;
	end

	// ============================================================
	// Part 2: UDM SoC Bus Integration Verification
	// ============================================================
	$display ("--- Part 2: UDM CSR Integration Verification ---");
	udm.cfg(`DIVIDER_115200, 2'b00);
	udm.check();
	udm.hreset();
	WAIT(100);

	// Test 1: Quadrant I (y = 100, x = 100) -> Expected: 0x191c9ac2
	$display ("Testing Quadrant I: y = 100, x = 100");
	udm.wr32(CSR_Y_ADDR, 32'd100);
	udm.wr32(CSR_X_ADDR, 32'd100);
	udm.wr32(CSR_START_ADDR, 32'd1);
	WAIT(50);
	udm.rd32(CSR_STATUS_ADDR);
	udm.rd32(CSR_ANGLE_ADDR);
	if (DUT.csr_angle_out !== 32'sh191c9ac2 || !DUT.csr_ready) begin
	    $error("[UDM FAIL] Test 1 got=0x%08x ready=%0b", DUT.csr_angle_out, DUT.csr_ready);
	    errors++;
	end

	// Test 2: Quadrant II (y = 100, x = -100) -> Expected: 0x4b60916b
	$display ("Testing Quadrant II: y = 100, x = -100");
	udm.wr32(CSR_Y_ADDR, 32'd100);
	udm.wr32(CSR_X_ADDR, -32'd100);
	udm.wr32(CSR_START_ADDR, 32'd1);
	WAIT(50);
	udm.rd32(CSR_STATUS_ADDR);
	udm.rd32(CSR_ANGLE_ADDR);
	if (DUT.csr_angle_out !== 32'sh4b60916b || !DUT.csr_ready) begin
	    $error("[UDM FAIL] Test 2 got=0x%08x ready=%0b", DUT.csr_angle_out, DUT.csr_ready);
	    errors++;
	end

	// Test 3: Quadrant III (y = -100, x = -100) -> Expected: 0xb494ad71
	$display ("Testing Quadrant III: y = -100, x = -100");
	udm.wr32(CSR_Y_ADDR, -32'd100);
	udm.wr32(CSR_X_ADDR, -32'd100);
	udm.wr32(CSR_START_ADDR, 32'd1);
	WAIT(50);
	udm.rd32(CSR_STATUS_ADDR);
	udm.rd32(CSR_ANGLE_ADDR);
	if (DUT.csr_angle_out !== 32'shb494ad71 || !DUT.csr_ready) begin
	    $error("[UDM FAIL] Test 3 got=0x%08x ready=%0b", DUT.csr_angle_out, DUT.csr_ready);
	    errors++;
	end

	// Test 4: Quadrant IV (y = -100, x = 100) -> Expected: 0xe6d8a41a
	$display ("Testing Quadrant IV: y = -100, x = 100");
	udm.wr32(CSR_Y_ADDR, -32'd100);
	udm.wr32(CSR_X_ADDR, 32'd100);
	udm.wr32(CSR_START_ADDR, 32'd1);
	WAIT(50);
	udm.rd32(CSR_STATUS_ADDR);
	udm.rd32(CSR_ANGLE_ADDR);
	if (DUT.csr_angle_out !== 32'she6d8a41a || !DUT.csr_ready) begin
	    $error("[UDM FAIL] Test 4 got=0x%08x ready=%0b", DUT.csr_angle_out, DUT.csr_ready);
	    errors++;
	end

	// Test 5: Positive Y-axis (y = 100, x = 0) -> Expected: 0x324a5b8e
	$display ("Testing +Y axis: y = 100, x = 0");
	udm.wr32(CSR_Y_ADDR, 32'd100);
	udm.wr32(CSR_X_ADDR, 32'd0);
	udm.wr32(CSR_START_ADDR, 32'd1);
	WAIT(50);
	udm.rd32(CSR_STATUS_ADDR);
	udm.rd32(CSR_ANGLE_ADDR);
	if (DUT.csr_angle_out !== 32'sh324a5b8e || !DUT.csr_ready) begin
	    $error("[UDM FAIL] Test 5 got=0x%08x ready=%0b", DUT.csr_angle_out, DUT.csr_ready);
	    errors++;
	end

	// Test 6: Zero point (y = 0, x = 0) -> Expected: 0x00000000
	$display ("Testing (0, 0): y = 0, x = 0");
	udm.wr32(CSR_Y_ADDR, 32'd0);
	udm.wr32(CSR_X_ADDR, 32'd0);
	udm.wr32(CSR_START_ADDR, 32'd1);
	WAIT(50);
	udm.rd32(CSR_STATUS_ADDR);
	udm.rd32(CSR_ANGLE_ADDR);
	if (DUT.csr_angle_out !== 32'sh00000000 || !DUT.csr_ready) begin
	    $error("[UDM FAIL] Test 6 got=0x%08x ready=%0b", DUT.csr_angle_out, DUT.csr_ready);
	    errors++;
	end
	
	WAIT(1000);

	if (errors == 0) begin
	    $display ("### ALL LAB 4 TESTS PASSED (0 ERRORS) ###");
	end else begin
	    $display ("### LAB 4 TESTS FAILED WITH %0d ERRORS ###", errors);
	end
	$stop;
    end


endmodule
