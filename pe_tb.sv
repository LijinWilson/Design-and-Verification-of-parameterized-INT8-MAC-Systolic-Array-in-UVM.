`timescale 1ns/1ps 
 
module tb_pe; 
 
    localparam int DATA_W = 8; 
    localparam int ACC_W  = 32; 
 
    logic                     clk; 
    logic                     rst_n; 
    logic                     en; 
    logic                     clear_acc; 
    logic signed [DATA_W-1:0] a_in; 
    logic signed [DATA_W-1:0] b_in; 
    logic signed [DATA_W-1:0] a_out; 
    logic signed [DATA_W-1:0] b_out; 
    logic signed [ACC_W-1:0]  c_out; 
 
    int error_count = 0; 
 
    // Instantiate the Processing Element (DUT) 
    pe #( 
        .DATA_W(DATA_W), 
        .ACC_W (ACC_W) 
    ) dut ( 
        .clk      (clk), 
        .rst_n    (rst_n), 
        .en       (en), 
        .clear_acc(clear_acc), 
        .a_in     (a_in), 
        .b_in     (b_in), 
        .a_out    (a_out), 
        .b_out    (b_out), 
        .c_out    (c_out) 
    ); 
 
    // 100 MHz Clock Generation (10ns period) 
    initial clk = 0; 
    always #5 clk = ~clk; 
 
    // Helper task: drives inputs on negedge, checks outputs after posedge 
    task automatic apply_and_check( 
        input logic signed [DATA_W-1:0] t_a, 
        input logic signed [DATA_W-1:0] t_b, 
        input logic                     t_en, 
        input logic                     t_clear, 
        input logic signed [ACC_W-1:0]  exp_c, 
        input logic signed [DATA_W-1:0] exp_a, 
        input logic signed [DATA_W-1:0] exp_b, 
        input string                    test_name 
    ); 
        @(negedge clk); 
        a_in      = t_a; 
        b_in      = t_b; 
        en        = t_en; 
        clear_acc = t_clear; 
 
        @(posedge clk); 
        #1; // Wait 1ns for flip-flops to settle 
 
        if (c_out !== exp_c || a_out !== exp_a || b_out !== exp_b) begin 
            $error("[FAIL] %s | Got: c=%0d, a_out=%0d, b_out=%0d | Exp: c=%0d, a_out=%0d, b_out=%0d", test_name, c_out, a_out, b_out, exp_a, exp_b); 
            error_count++; 
        end else begin 
            $display("[PASS] %s | c_out=%0d, a_out=%0d, b_out=%0d", 
                     test_name, c_out, a_out, b_out); 
        end 
    endtask 
 
    initial begin 
        // 1. Initialize and Assert Reset 
        rst_n     = 0; 
        en        = 0; 
        clear_acc = 0; 
        a_in      = 0; 
        b_in      = 0; 
        repeat (2) @(posedge clk); 
        #1; 
        if (c_out !== 0 || a_out !== 0 || b_out !== 0) begin 
            $error("[FAIL] Reset check failed"); 
            error_count++; 
        end else begin 
            $display("[PASS] Reset cleared all outputs to 0"); 
        end 
        rst_n = 1; 
 
        // 2. Positive MAC Operations 
        // 0 + (3 * 4) = 12 
        apply_and_check(8'sd3, 8'sd4, 1'b1, 1'b0, 32'sd12, 8'sd3, 8'sd4, "Pos MAC #1 (3*4)"); 
        // 12 + (2 * 5) = 22 
        apply_and_check(8'sd2, 8'sd5, 1'b1, 1'b0, 32'sd22, 8'sd2, 8'sd5, "Pos MAC #2 (2*5)"); 
 
        // 3. Stall Check (en = 0 should freeze c_out, a_out, b_out) 
        apply_and_check(8'sd10, 8'sd10, 1'b0, 1'b0, 32'sd22, 8'sd2, 8'sd5, "Enable Stall (en=0)"); 
 
        // 4. Negative & Mixed-Sign MAC Operations 
        // 22 + (-5 * 6) = 22 - 30 = -8 
        apply_and_check(-8'sd5, 8'sd6, 1'b1, 1'b0, -32'sd8, -8'sd5, 8'sd6, "Neg MAC #1 (-5*6)"); 
        // -8 + (-4 * -3) = -8 + 12 = 4 
        apply_and_check(-8'sd4, -8'sd3, 1'b1, 1'b0, 32'sd4, -8'sd4, -8'sd3, "Neg MAC #2 (-4*-3)"); 
 
        // 5. Clear Accumulator Check 
        apply_and_check(8'sd9, 8'sd9, 1'b1, 1'b1, 32'sd0, 8'sd0, 8'sd0, "Clear Accumulator"); 
 
        // 6. INT8 Corner Cases (-128 x -128 and -128 x 127) 
        // 0 + (-128 * -128) = +16384 
        apply_and_check(-8'sd128, -8'sd128, 1'b1, 1'b0, 32'sd16384, -8'sd128, -8'sd128, "Corner (-128 * -128)"); 
        // 16384 + (-128 * 127) = 16384 - 16256 = 128 
        apply_and_check(-8'sd128, 8'sd127, 1'b1, 1'b0, 32'sd128, -8'sd128, 8'sd127, "Corner (-128 * 127)"); 
 
        // Final Summary 
        $display("-----------------------------------------"); 
        if (error_count == 0) 
            $display("ALL TESTS PASSED! (0 errors)"); 
        else 
            $display("TESTBENCH FAILED with %0d error(s).", error_count); 
        $display("-----------------------------------------"); 
        $finish; 
    end 
 
endmodule 