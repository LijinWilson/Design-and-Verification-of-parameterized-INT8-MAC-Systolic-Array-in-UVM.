`timescale 1ns/1ps 
 
module tb_systolic_top #(
 
    parameter int N = 4, // Change to 8 to test the 8x8 array! 
    parameter int DATA_W = 8, 
    parameter int ACC_W = 32,
	parameter NUM_RAND_TESTS = 500, // Number of random tests to run.
	parameter bit VERBOSE = 1'b0 // Set -GVERBOSE=1 to print matrices on PASS too
);

logic clk; 
logic rst_n; 
logic start; 
logic out_ready; 
logic signed [DATA_W-1:0] a_in [N]; 
logic signed [DATA_W-1:0] b_in [N]; 
logic in_ready; 
logic valid_out; 
logic busy; 
logic done; 
logic signed [ACC_W-1:0] c_row_out [N]; 

int error_count = 0;

// Range of signed values
/*
* The corner values like -8'sd128 and 8'sd127 were hardcoded for 8-bit inputs. Once DATA_W became an overridable parameter, hardcoding those numbers broke the testbench.
* Using localparam int MIN_VAL and MAX_VAL makes the testbench calculate the exact signed minimum and maximum automatically from DATA_W.
* In SystemVerilog, 1 << (DATA_W - 1) shifts binary 1 left by DATA_W - 1 positions, which equals 2^(DATA_W} - 1);
* DATA_W - 1 = 7, 1 << 7 = binary 1000_0000 = 128
* This ensures the testbench works correctly regardless of the DATA_W parameter.
*/
localparam MIN_VAL = -(1 << (DATA_W - 1)); // for 8 bit, -(1<<(8-1)) = -(1<<7) = -128
localparam MAX_VAL = (1 << (DATA_W - 1)) - 1; // for 8 bit, (1<<(8-1))-1 = (1<<7)-1 = 128-1 = 127

// DPI-C implementation for golden matrix calculation;
import "DPI-C" function void MatrixMul(
	input  int A [N][N],
	input  int B [N][N],
	output int C [N][N],
	input  int mat_size
);

// Instantiate Top-Level DUT 
systolic_top #( 
	.N (N), 
	.DATA_W(DATA_W), 
	.ACC_W (ACC_W) 
) dut ( 
	.clk (clk), 
	.rst_n (rst_n), 
	.start (start), 
	.out_ready(out_ready), 
	.a_in (a_in), 
	.b_in (b_in), 
	.in_ready (in_ready), 
	.valid_out(valid_out), 
	.busy (busy), 
	.done (done), 
	.c_row_out(c_row_out) 
); 

// 100 MHz Clock Generation (10ns period) 
initial clk = 0; 
always #5 clk = ~clk;

// ---------------------------------------------------
// Print Input Matrix (INT8: A or B) in 2D matrix form
// ---------------------------------------------------	
task automatic print_in_matrix(
	input string title,
	input logic signed [DATA_W-1:0] mat [N][N]
);
	$display("\n%s (%0dx%0d):", title, N, N);
	for (int r = 0; r < N; r++) begin
		$write("  [ ");
		for (int c = 0; c < N; c++) begin
			$write("%5d ", mat[r][c]);
		end
		$display("]");
	end
endtask

// Print Output Matrix (INT32: Actual C or Expected C) in 2D matrix form
task automatic print_out_matrix(
	input string title,
	input logic signed [ACC_W-1:0] mat [N][N]
);
	$display("\n%s (%0dx%0d):", title, N, N);
	for (int r = 0; r < N; r++) begin
		$write("  [ ");
		for (int c = 0; c < N; c++) begin
			$write("%9d ", mat[r][c]);
		end
		$display("]");
	end
endtask

// ------------------------------------------------
// Random Weighted Val - to pick the random value
// ------------------------------------------------
function automatic logic signed [DATA_W-1:0] rand_weighted_val();
	if ($urandom_range(0, 1) == 0) begin
            case ($urandom_range(0, 4))
                0: return signed'(DATA_W'(MIN_VAL));
                1: return signed'(DATA_W'(-1));
                2: return '0;
                3: return signed'(DATA_W'(1));
                default: return signed'(DATA_W'(MAX_VAL));
            endcase
        end else begin
            return signed'(DATA_W'($urandom_range(0, (1 << DATA_W) - 1)));
        end
endfunction

task automatic apply_reset(
    input int    cycle     = 3,
    input string test_name = "Reset"
);
    rst_n     = 1'b0;
    start     = 1'b0;
    out_ready = 1'b0;

    for (int i = 0; i < N; i++) begin
        a_in[i] = '0;
        b_in[i] = '0;
    end
    repeat (cycle) @(posedge clk);
    @(negedge clk);
    if ({busy, done, in_ready, valid_out} !== 4'b0000) begin
        $error("[FAIL] %s | Reset check: outputs=%b (expected 0000) before reset release!", test_name, {busy, done, in_ready, valid_out});
        error_count++;
    end else begin
        $display("[RST_PASS] %s | rst_n released after %0d cycles", test_name, cycle);
    end
    rst_n = 1'b1;
    @(posedge clk);
    @(negedge clk);
endtask

// ------------------------------------------------------------------------- 
// Golden Reference Model + Full Matrix Transaction Task 
// ------------------------------------------------------------------------- 
task automatic run_matrix_test( 
	input logic signed [DATA_W-1:0] mat_a [N][N],
	input logic signed [DATA_W-1:0] mat_b [N][N],
	input bit enable_backpressure,
	input int first_row_stall_cycles,
	input int last_row_stall_cycles,
	input bit hold_start_multi,
	input bit inject_start_while_busy,
	input bit pulse_start_on_done,
	input bit quiet_pass,
	input string test_name
); 
	logic signed [ACC_W-1:0] exp_c [N][N]; 
	logic signed [ACC_W-1:0] act_c [N][N]; 
	int a_dpi [N][N];
	int b_dpi [N][N];
	int c_dpi [N][N];
	int row_idx; 
	int start_hold_rem;
	int first_stall_rem;
	int last_stall_rem;
	int timeout_cnt;
	int timeout_limit;
	bit test_failed; 

	// 1. Compute Golden Expected Matrix C = A * B 
	for (int r = 0; r < N; r++) begin 
		for (int c = 0; c < N; c++) begin 
			a_dpi[r][c] = int'(mat_a[r][c]);
			b_dpi[r][c] = int'(mat_b[r][c]);
		end 
	end

	MatrixMul(a_dpi, b_dpi, c_dpi, N);
	
	for (int r = 0; r < N; r++) begin
		for (int c = 0; c < N; c++) begin
			exp_c[r][c] = c_dpi[r][c];
		end
	end

	// 2. Assert start (1 cycle normally, or 4 cycles when hold_start_multi=1)
    start_hold_rem = hold_start_multi ? 3 : 0;
	start = 1'b1;
	out_ready = 1'b1;
	@(posedge clk);
	@(negedge clk);
	if (start_hold_rem == 0) begin
		start = 1'b0;
	end

	// 3a. Wait for FSM CLEAR -> COMPUTE (in_ready asserted) with watchdog
	timeout_cnt = 0;
	while (!in_ready) begin
		timeout_cnt++;
		if (timeout_cnt > (10 * N + 20)) begin
			$fatal(1, "[TIMEOUT] %s | Timed out waiting for in_ready", test_name);
		end
		@(posedge clk);
		@(negedge clk);
		if (start_hold_rem > 0) begin
			start_hold_rem--;
			if (start_hold_rem == 0) start = 1'b0;
		end
	end

	// 3b. Drive Column k of A and Row k of B while checking in_ready every cycle
	for (int k = 0; k < N; k++) begin
		if (!in_ready) begin
			$error("[FAIL] %s | in_ready dropped prematurely at k=%0d", test_name, k);
			error_count++;
		end
		if (inject_start_while_busy && (k == (N / 2))) begin
			start = 1'b1;
		end else if (start_hold_rem == 0) begin
			start = 1'b0;
		end
		for (int i = 0; i < N; i++) begin
			a_in[i] = mat_a[i][k];
			b_in[i] = mat_b[k][i];
		end
		@(posedge clk);
		@(negedge clk);
		if (start_hold_rem > 0) begin
			start_hold_rem--;
			if (start_hold_rem == 0) start = 1'b0;
		end
	end
	start = 1'b0;

	// Drive deliberate non-zero garbage after N cycles to verify input zero-gating
	for (int i = 0; i < N; i++) begin
		a_in[i] = signed'(DATA_W'(MAX_VAL));
		b_in[i] = signed'(DATA_W'(MIN_VAL));
	end 

	// 4. Wait for DRAIN and capture N rows with optional/forced backpressure
	row_idx = 0;
	timeout_cnt = 0;
	first_stall_rem = first_row_stall_cycles;
	last_stall_rem  = last_row_stall_cycles;
	timeout_limit   = (10 * N) + first_row_stall_cycles + last_row_stall_cycles + 50;

	while (row_idx < N) begin
		if (valid_out && (row_idx == 0) && (first_stall_rem > 0)) begin
			out_ready = 1'b0;
			first_stall_rem--;
		end else if (valid_out && (row_idx == N - 1) && (last_stall_rem > 0)) begin
			out_ready = 1'b0;
			last_stall_rem--;
		end else if (enable_backpressure) begin
			out_ready = ($urandom_range(0, 1) == 1);
		end else begin
			out_ready = 1'b1;
		end

		if (inject_start_while_busy && valid_out && (row_idx == 0)) begin
			start = 1'b1;
		end else begin
			start = 1'b0;
		end

		@(posedge clk);
		if (valid_out && out_ready) begin
			for (int c = 0; c < N; c++) begin
				act_c[row_idx][c] = c_row_out[c];
			end
			row_idx++;
		end

		timeout_cnt++;
		if (timeout_cnt > timeout_limit) begin
			$fatal(1, "[TIMEOUT] %s | Stuck waiting for valid_out (row_idx=%0d)", test_name, row_idx);
		end
		@(negedge clk);
	end

	// 5. Verify DONE pulse and clean return to IDLE (even if start=1 during DONE)
	out_ready = 1'b1;
	start     = pulse_start_on_done ? 1'b1 : 1'b0;
	if (!done) begin
		$error("[FAIL] %s | Expected 'done' pulse after draining all rows!", test_name);
		error_count++;
	end
	@(posedge clk);
	@(negedge clk);
	start = 1'b0;
	if (busy || done || valid_out || in_ready) begin
		$error("[FAIL] %s | Expected clean IDLE after DONE pulse!", test_name);
		error_count++;
	end

	// 6. Compare Actual vs. Golden Matrix C (print full matrices on FAIL)
	test_failed = 1'b0;
	for (int r = 0; r < N; r++) begin
		for (int c = 0; c < N; c++) begin
			if (act_c[r][c] !== exp_c[r][c]) begin
				$error("[FAIL] %s | C[%0d][%0d] Got: %0d | Exp: %0d",
					test_name, r, c, act_c[r][c], exp_c[r][c]);
				error_count++;
				test_failed = 1'b1;
			end
		end
	end

	if (test_failed) begin
		$display("-------------------------------------------------");
		$display("[FAIL DETAILS] %s (Matrix Size = %0dx%0d)", test_name, N, N);
		print_in_matrix ("Matrix A", mat_a);
		print_in_matrix ("Matrix B", mat_b);
		print_out_matrix("Matrix C (Actual DUT)", act_c);
		print_out_matrix("Matrix C (Expected)  ", exp_c);
		$display("-------------------------------------------------\n");
	end else if (VERBOSE) begin
		$display("-------------------------------------------------");
		$display("TEST: %s (Matrix Size = %0dx%0d)", test_name, N, N);
		print_in_matrix ("Matrix A", mat_a);
		print_in_matrix ("Matrix B", mat_b);
		print_out_matrix("Matrix C (Actual DUT)", act_c);
		print_out_matrix("Matrix C (Expected)  ", exp_c);
		$display("\n[PASS] %s | All %0dx%0d outputs matched Golden Model!", test_name, N, N);
		$display("-------------------------------------------------\n");
	end else if (!quiet_pass) begin
		$display("[PASS] %s", test_name);
	end
endtask

// -------------------------------------------------------------------------
// Mid-Transaction Reset Recovery Tests
// -------------------------------------------------------------------------
task automatic test_mid_compute_reset(input logic signed [DATA_W-1:0] rec_a [N][N], input logic signed [DATA_W-1:0] rec_b [N][N]);
	int timeout_cnt = 0;
	start     = 1'b1;
	out_ready = 1'b1;
	@(posedge clk);
	@(negedge clk);
	start = 1'b0;

	while (!in_ready) begin
		timeout_cnt++;
		if (timeout_cnt > (10 * N + 20)) begin
			$fatal(1, "[TIMEOUT] Mid-compute reset test waiting for in_ready");
		end
		@(posedge clk);
		@(negedge clk);
	end

	// Drive 1 partial cycle of non-zero data, then assert reset mid-COMPUTE
	for (int i = 0; i < N; i++) begin
		a_in[i] = signed'(DATA_W'(i + 1));
		b_in[i] = signed'(DATA_W'(-(i + 1)));
	end
	@(posedge clk);
	@(negedge clk);
	apply_reset(3);

	run_matrix_test(rec_a, rec_b, 1'b0, 0, 0, 1'b0, 1'b0, 1'b0, 1'b0, "Protocol: Mid-Compute Reset Recovery");
endtask

task automatic test_mid_drain_reset(input logic signed [DATA_W-1:0] rec_a [N][N], input logic signed [DATA_W-1:0] rec_b [N][N]);
	int timeout_cnt = 0;
	start     = 1'b1;
	out_ready = 1'b1;
	@(posedge clk);
	@(negedge clk);
	start = 1'b0;

	while (!in_ready) begin
		timeout_cnt++;
		if (timeout_cnt > (10 * N + 20)) begin
			$fatal(1, "[TIMEOUT] Mid-drain reset test waiting for in_ready");
		end
		@(posedge clk);
		@(negedge clk);
	end

	for (int k = 0; k < N; k++) begin
		for (int i = 0; i < N; i++) begin
			a_in[i] = signed'(DATA_W'(MAX_VAL));
			b_in[i] = signed'(DATA_W'(MIN_VAL));
		end
		@(posedge clk);
		@(negedge clk);
	end

	timeout_cnt = 0;
	while (!valid_out) begin
		timeout_cnt++;
		if (timeout_cnt > (10 * N + 20)) begin
			$fatal(1, "[TIMEOUT] Mid-drain reset test waiting for valid_out");
		end
		@(posedge clk);
		@(negedge clk);
	end

	// Accept row 0, then abort via reset while remaining rows are still in DRAIN
	out_ready = 1'b1;
	@(posedge clk);
	@(negedge clk);
	apply_reset(3);

	run_matrix_test(rec_a, rec_b, 1'b0, 0, 0, 1'b0, 1'b0, 1'b0, 1'b0, "Protocol: Mid-Drain Reset Recovery");
endtask

// -------------------------------------------------------------------------
// Main Stimulus Sequence
// -------------------------------------------------------------------------
initial begin
	logic signed [DATA_W-1:0] A [N][N];
	logic signed [DATA_W-1:0] B [N][N];
	int rand_errors_before;
	int gap_cycles;

	// Initial Reset (released safely on negedge)
	@(negedge clk);
	apply_reset(3);

	// --- TEST 1: Identity Matrix (sanity check) ---
	for (int r = 0; r < N; r++) begin
		for (int c = 0; c < N; c++) begin
			A[r][c] = signed'(DATA_W'((r * N) + c + 1));
			B[r][c] = (r == c) ? signed'(DATA_W'(1)) : '0;
		end
	end
	run_matrix_test(A, B, 1'b0, 0, 0, 1'b0, 1'b0, 1'b0, 1'b0, "Directed 1: Identity Matrix");

	// --- TEST 2: Asymmetric Non-Identity (catches swaps & transposes) ---
	for (int r = 0; r < N; r++) begin
		for (int c = 0; c < N; c++) begin
			A[r][c] = signed'(DATA_W'(((r * 5 + c * 3 + 1) % 31) - 15));
			B[r][c] = signed'(DATA_W'(((r * 2 + c * 7 + 4) % 29) - 14));
		end
	end
	run_matrix_test(A, B, 1'b0, 0, 0, 1'b0, 1'b0, 1'b0, 1'b0, "Directed 2: Asymmetric Signed Matrix");

	// --- TEST 3: Extreme INT8 Corner (non-constant A/B + max accumulator sum) ---
	for (int r = 0; r < N; r++) begin
		for (int c = 0; c < N; c++) begin
			A[r][c] = (r % 2 == 0) ? signed'(DATA_W'(MIN_VAL)) : signed'(DATA_W'(MAX_VAL));
			B[r][c] = (c % 2 == 0) ? signed'(DATA_W'(MIN_VAL)) : signed'(DATA_W'(MAX_VAL));
		end
	end
	run_matrix_test(A, B, 1'b0, 0, 0, 1'b0, 1'b0, 1'b0, 1'b0, "Directed 3: Extreme Signed Corner");

	// --- TEST 4: Sparse Matrix ---
	for (int r = 0; r < N; r++) begin
		for (int c = 0; c < N; c++) begin
			A[r][c] = (((r + 2 * c) % 5) == 0) ? signed'(DATA_W'(MIN_VAL)) : '0;
			B[r][c] = (((2 * r + c) % 5) == 0) ? signed'(DATA_W'(MAX_VAL)) : '0;
		end
	end
	run_matrix_test(A, B, 1'b0, 0, 0, 1'b0, 1'b0, 1'b0, 1'b0, "Directed 4: Sparse Matrix");

	// --- TEST 5: Permutation (One-Hot) Row-Shift Matrix ---
	for (int r = 0; r < N; r++) begin
		for (int c = 0; c < N; c++) begin
			A[r][c] = (c == ((r + 1) % N)) ? signed'(DATA_W'(r + 1)) : '0;
			B[r][c] = signed'(DATA_W'(((r * 3 + c + 2) % 19) - 9));
		end
	end
	run_matrix_test(A, B, 1'b0, 0, 0, 1'b0, 1'b0, 1'b0, 1'b0, "Directed 5: Permutation / One-Hot Shift");

	// --- Protocol Corner Tests ---
	for (int r = 0; r < N; r++) begin
		for (int c = 0; c < N; c++) begin
			A[r][c] = signed'(DATA_W'(((r * 5 + c * 3 + 1) % 31) - 15));
			B[r][c] = signed'(DATA_W'(((r * 2 + c * 7 + 4) % 29) - 14));
		end
	end

	run_matrix_test(A, B, 1'b0, 5, 0, 1'b0, 1'b0, 1'b0, 1'b0, "Protocol: Medium Stall (5 cycles on row 0)");
	run_matrix_test(A, B, 1'b0, 12, 8, 1'b0, 1'b0, 1'b0, 1'b0, "Protocol: Long Stall (12 cycles) + Last-Row Stall (8 cycles)");
	run_matrix_test(A, B, 1'b1, 0, 0, 1'b1, 1'b0, 1'b0, 1'b0, "Protocol: Multi-Cycle Start Held (4 cycles)");
	run_matrix_test(A, B, 1'b1, 0, 0, 1'b0, 1'b1, 1'b0, 1'b0, "Protocol: Hostile Start While Busy");
	run_matrix_test(A, B, 1'b0, 0, 0, 1'b0, 1'b0, 1'b1, 1'b0, "Protocol: Start Asserted on DONE Cycle");

	test_mid_compute_reset(A, B);
	test_mid_drain_reset(A, B);

	// --- Constrained-Random Regression with Weighted Corners & Idle Gaps ---
	rand_errors_before = error_count;
	for (int t = 0; t < NUM_RAND_TESTS; t++) begin
		gap_cycles = $urandom_range(0, 5);
		repeat (gap_cycles) begin
			@(posedge clk);
			@(negedge clk);
		end
		for (int r = 0; r < N; r++) begin
			for (int c = 0; c < N; c++) begin
				A[r][c] = rand_weighted_val();
				B[r][c] = rand_weighted_val();
			end
		end
		run_matrix_test(
			A, B,
			($urandom_range(0, 1) == 1),
			0, 0, 1'b0, 1'b0, 1'b0, 1'b1,
			$sformatf("Random_%0d", t)
		);
	end
	$display("[RAND SUMMARY] %0d randomized matrices finished (%0d error(s))", NUM_RAND_TESTS, error_count - rand_errors_before);

	// --- Final Summary & Exit Code ---
	$display("=================================================");
	if (error_count == 0) begin
		$display("ALL %0dx%0d SYSTOLIC ARRAY TESTS PASSED! (0 errors)", N, N);
		$display("=================================================");
		$finish;
	end else begin
		$display("=================================================");
		$fatal(1, "SIMULATION FAILED with %0d error(s).", error_count);
	end
end
 
endmodule 