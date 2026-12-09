// Making whole NXN PE structure including the wiring
// Here we are using n+1 wiring concept for making the wiring, so to avoid the complex nested if else structure
module systolic_array #( 
    parameter int N = 4, 
    parameter int DATA_W = 8, 
    parameter int ACC_W  = 32 
	) ( 
    input  logic clk, 
    input  logic rst_n, 
    input  logic en, 
    input  logic clear_acc, 
    input  logic signed [DATA_W-1:0] a_in  [N], 
    input  logic signed [DATA_W-1:0] b_in  [N], 
    output logic signed [ACC_W-1:0] c_out [N][N] 
); 
 
	// Internal interconnect meshes (N+1 dimension eliminates edge special-cases) 
	logic signed [DATA_W-1:0] a_wire [N][N+1]; 
	logic signed [DATA_W-1:0] b_wire [N+1][N]; 

	genvar r, c; 
	generate 
		// 1. Connect external left & top edges into the wire grid 
		for (r = 0; r < N; r++) begin : gen_a_edge 
			assign a_wire[r][0] = a_in[r]; 
		end 

		for (c = 0; c < N; c++) begin : gen_b_edge 
			assign b_wire[0][c] = b_in[c]; 
		end 

		// 2. Instantiate the N x N Processing Element mesh 
		for (r = 0; r < N; r++) begin : gen_row 
			for (c = 0; c < N; c++) begin : gen_col 
				pe #( 
					.DATA_W(DATA_W), 
					.ACC_W (ACC_W) 
				) u_pe ( 
					.clk      (clk), 
					.rst_n    (rst_n), 
					.en       (en), 
					.clear_acc(clear_acc), 
					.a_in     (a_wire[r][c]), 
					.b_in     (b_wire[r][c]), 
					.a_out    (a_wire[r][c+1]), 
					.b_out    (b_wire[r+1][c]), 
					.c_out    (c_out[r][c]) 
				); 
			end 
		end 
	endgenerate 
 
endmodule 