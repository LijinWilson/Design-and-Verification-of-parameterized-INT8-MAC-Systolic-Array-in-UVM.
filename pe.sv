module pe #( 
    parameter int DATA_W = 8, 
    parameter int ACC_W  = 32 
) ( 
    input  logic clk, 
    input  logic rst_n, 
    input  logic en, 
    input  logic clear_acc, 
    input  logic signed [DATA_W-1:0] a_in, 
    input  logic signed [DATA_W-1:0] b_in, 
    output logic signed [DATA_W-1:0] a_out, 
    output logic signed [DATA_W-1:0] b_out, 
    output logic signed [ACC_W-1:0]  c_out 
); 
 
    // 1. Combinational signed multiplication (8-bit x 8-bit = 16-bit) 
    logic signed [2*DATA_W-1:0] product; 
    assign product = a_in * b_in; 
 
    // 2. Sequential registers (MAC accumulator + neighbor forwarding) 
    always_ff @(posedge clk or negedge rst_n) begin 
        if (!rst_n) begin 
            a_out <= '0; 
            b_out <= '0; 
            c_out <= '0; 
        end else if (clear_acc) begin 
            a_out <= '0; 
            b_out <= '0; 
            c_out <= '0; 
        end else if (en) begin 
            a_out <= a_in; 
            b_out <= b_in; 
            c_out <= c_out + product; // Automatic sign-extension since both are signed 
        end 
    end 
 
endmodule 