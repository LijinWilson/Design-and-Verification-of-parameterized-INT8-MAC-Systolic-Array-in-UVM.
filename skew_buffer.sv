module skew_buffer #( 
    parameter int N = 4, 
    parameter int DATA_W = 8 
) ( 
    input  logic clk, 
    input  logic rst_n, 
    input  logic en, 
    input  logic clear, 
    input  logic signed [DATA_W-1:0] data_in [N], 
    output logic signed [DATA_W-1:0] data_out [N] 
);
 
genvar i; 
generate 
for (i = 0; i < N; i++) begin : gen_lane 
	// Every lane i is registered with (i + 1) stages (no combinational bypass on lane 0). so removed the check for i = 0;
	// Lane i: i-stage shift register 
	logic signed [DATA_W-1:0] shift_reg [i]; 

	always_ff @(posedge clk or negedge rst_n) begin 
		if (!rst_n) begin 
			for (int k = 0; k < i; k++) begin 
				shift_reg[k] <= '0; 
			end 
		end else if (clear) begin 
			for (int k = 0; k < i; k++) begin 
				shift_reg[k] <= '0; 	
			end 
		end else if (en) begin 
			shift_reg[0] <= data_in[i]; 
			for (int k = 1; k < i; k++) begin 
				shift_reg[k] <= shift_reg[k-1]; 
			end 
		end 
	end 

	assign data_out[i] = shift_reg[i-1]; 
end 
endgenerate 

endmodule 