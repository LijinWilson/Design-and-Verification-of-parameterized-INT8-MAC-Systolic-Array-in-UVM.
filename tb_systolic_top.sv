`timescale 1ns/1ps 
 
module tb_systolic_top; 
 
    localparam int N = 4; // Change to 8 to test the 8x8 array! 
    localparam int DATA_W = 8; 
    localparam int ACC_W  = 32; 
 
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
    logic signed [ACC_W-1:0]  c_row_out [N]; 
 
    int error_count = 0; 
 
    // Instantiate Top-Level DUT 
    systolic_top #( 
			.N     (N), 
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
        input string                    title,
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
 
    // ------------------------------------------------------------------------- 
    // Golden Reference Model + Full Matrix Transaction Task 
    // ------------------------------------------------------------------------- 
    task automatic run_matrix_test( 
			input logic signed [DATA_W-1:0] mat_a [N][N], 
			input logic signed [DATA_W-1:0] mat_b [N][N], 
			input bit enable_backpressure, 
			input string test_name 
    ); 
			logic signed [ACC_W-1:0] exp_c [N][N]; 
			logic signed [ACC_W-1:0] act_c [N][N]; 
			int row_idx; 
			bit test_failed;
			int timeout_cnt = 0; 
 
			// 1. Compute Golden Expected Matrix C = A * B 
			for (int r = 0; r < N; r++) begin 
					for (int c = 0; c < N; c++) begin 
							exp_c[r][c] = '0; 
							for (int k = 0; k < N; k++) begin 
									exp_c[r][c] += mat_a[r][k] * mat_b[k][c]; 
							end 
					end 
			end 
 
			// 2. Pulse 'start' for 1 clock cycle (IDLE -> COMPUTE) 
			@(negedge clk); 
			start     = 1'b1; 
			out_ready = 1'b1; 
			@(posedge clk); 
 
			// 3. Drive Column k of A and Row k of B for N cycles while in_ready == 1 
			for (int k = 0; k < N; k++) begin 
				@(negedge clk); 
				start = 1'b0; 
				for (int i = 0; i < N; i++) begin 
					a_in[i] = mat_a[i][k]; // Column k of A 
					b_in[i] = mat_b[k][i]; // Row k of B 
				end 
				@(posedge clk); 
			end 
 
			// Drive deliberate garbage after N cycles to verify input zero-gating 
			@(negedge clk); 
			for (int i = 0; i < N; i++) begin 
				a_in[i] = 8'sd99; 
				b_in[i] = -8'sd99; 
			end 
 
      // 4. Wait for DRAIN phase and capture N rows with optional backpressure 
			row_idx = 0;
			timeout_cnt = 0;	
			while (row_idx < N) begin 
				@(negedge clk); 
				if(enable_backpressure) begin 
					// Stall out_ready intermittently during drain 
					out_ready = ($urandom_range(0, 1) == 1); 
				end else begin 
					out_ready = 1'b1; 
				end 

				@(posedge clk); 
				if (valid_out && out_ready) begin 
						for (int c = 0; c < N; c++) begin 
								act_c[row_idx][c] = c_row_out[c]; 
						end 
						row_idx++; 
				end 
				
				// valid out watch dog
				timeout_cnt++;
				if (timeout_cnt > (10 * N + 50)) begin
					$fatal(1, "[TIMEOUT] %s | Stuck waiting for valid_out (row_idx=%0d)", test_name, row_idx);
				end
			end 

			// 5. Verify 'done' pulse on the next cycle 
			@(negedge clk); 
			out_ready = 1'b1; 
			@(posedge clk); 
			if (!done) begin 
				$error("[FAIL] %s | Expected 'done' pulse after draining all rows!", test_name); 
				error_count++; 
			end 

			// 6. Compare Actual vs. Golden Matrix C 
			test_failed = 0; 
			for (int r = 0; r < N; r++) begin 
				for (int c = 0; c < N; c++) begin 
					if (act_c[r][c] !== exp_c[r][c]) begin 
						$error("[FAIL] %s | C[%0d][%0d] Got: %0d | Exp: %0d", 
						test_name, r, c, act_c[r][c], exp_c[r][c]); 
						error_count++; 
						test_failed = 1; 
					end 
					end 
			end 
 
			if (!test_failed) begin 
				// Print A, B, Actual C, and Expected C in real 2D matrix form
        $display("-------------------------------------------------");
        $display("TEST: %s (Matrix Size = %0dx%0d)", test_name, N, N);
        print_in_matrix ("Matrix A", mat_a);
        print_in_matrix ("Matrix B", mat_b);
        print_out_matrix("Matrix C (Actual DUT)", act_c);
        print_out_matrix("Matrix C (Expected)  ", exp_c);

        if (!test_failed) begin
					$display("\n[PASS] %s | All %0dx%0d outputs matched Golden Model!", test_name, N, N);
        end
        $display("-------------------------------------------------\n");
			end

			// if (!test_failed) begin 
				// $display("[PASS] %s | All %0dx%0d outputs matched Golden Model!", test_name, N, N);
				// for (int r = 0; r < N; r++) begin
					// for (int c = 0; c < N; c++) begin
						// $display("  C[%0d][%0d]: act = %0d | exp = %0d", r, c, act_c[r][c], exp_c[r][c]);
					// end
				// end
			// end
    endtask 
 
    // ------------------------------------------------------------------------- 
    // Main Stimulus Sequence 
    // ------------------------------------------------------------------------- 
    initial begin 
			logic signed [DATA_W-1:0] A [N][N]; 
			logic signed [DATA_W-1:0] B [N][N]; 

			// Initialize & Reset 
			rst_n     = 1'b0; 
			start     = 1'b0; 
			out_ready = 1'b0; 
			for (int i = 0; i < N; i++) begin 
					a_in[i] = '0; 
					b_in[i] = '0; 
			end 
			repeat (3) @(posedge clk); 
			rst_n = 1'b1; 
			@(posedge clk); 

			// --- TEST 1: Identity Matrix (A * I = A) --- 
			for (int r = 0; r < N; r++) begin 
				for (int c = 0; c < N; c++) begin 
					A[r][c] = (r * N) + c + 1; 
					B[r][c] = (r == c) ? 8'sd1 : 8'sd0; 
				end 
			end 
			run_matrix_test(A, B, 1'b0, "Test 1: Identity Matrix"); 

			// --- TEST 2: Random Signed Matrix + out_ready Backpressure --- 
			for (int r = 0; r < N; r++) begin 
				for (int c = 0; c < N; c++) begin 
					A[r][c] = signed'($urandom_range(0, 255));
					B[r][c] = signed'($urandom_range(0, 255));
				end 
			end 
			run_matrix_test(A, B, 1'b1, "Test 2: Signed Random + Backpressure"); 

			// --- TEST 3: Back-to-Back Corner Case (-128 and +127, NO reset) --- 
			for (int r = 0; r < N; r++) begin 
				for (int c = 0; c < N; c++) begin 
					A[r][c] = -8'sd128; 
					B[r][c] = ((r + c) % 2 == 0) ? -8'sd128 : 8'sd127; 
				end 
			end 
			run_matrix_test(A, B, 1'b0, "Test 3: Back-to-Back Extreme INT8 Corner"); 

			// Final Summary 
			$display("================================================="); 
			if (error_count == 0) 
				$display("ALL %0dx%0d SYSTOLIC ARRAY TESTS PASSED! (0 errors)", N, 
N); 
			else 
				$display("SIMULATION FAILED with %0d error(s).", error_count); 
				$display("================================================="); 
				$finish; 
    end 
 
endmodule 