module systolic_top #(
    parameter int N = 4,
    parameter int DATA_W = 8,
    parameter int ACC_W  = 32
) (
    input  logic clk,
    input  logic rst_n,
    input  logic start,
    input  logic out_ready,
    input  logic signed [DATA_W-1:0] a_in [N],
    input  logic signed [DATA_W-1:0] b_in [N],
    output logic in_ready,
    output logic valid_out,
    output logic busy,
    output logic done,
    output logic signed [ACC_W-1:0] c_row_out [N]
);

    initial begin
        if (N < 2) begin
            $fatal(1, "[PARAM ERROR] systolic_top: N (%0d) must be >= 2", N);
        end else if (ACC_W < (2 * DATA_W + $clog2(N))) begin
            $fatal(1, "[PARAM ERROR] systolic_top: ACC_W (%0d) must be >= %0d for N=%0d, DATA_W=%0d",
                   ACC_W, 2 * DATA_W + $clog2(N), N, DATA_W);
        end
    end

    // Internal control signals from FSM
    logic pe_en;
    logic clear_acc;
    logic [$clog2(N)-1:0] drain_row_idx;

    // Internal datapath buses
    logic signed [DATA_W-1:0] a_gated [N];
    logic signed [DATA_W-1:0] b_gated [N];
    logic signed [DATA_W-1:0] a_skewed [N];
    logic signed [DATA_W-1:0] b_skewed [N];
    logic signed [ACC_W-1:0]  c_matrix [N][N];

    // 1. Control FSM
    controller_fsm #(
        .N(N)
    ) u_ctrl (
        .clk          (clk),
        .rst_n        (rst_n),
        .start        (start),
        .out_ready    (out_ready),
        .in_ready     (in_ready),
        .pe_en        (pe_en),
        .clear_acc    (clear_acc),
        .valid_out    (valid_out),
        .drain_row_idx(drain_row_idx),
        .busy         (busy),
        .done         (done)
    );

    // 2. Input Zero-Gating (automatically flushes with 0s after first N cycles)
    always_comb begin
        for (int i = 0; i < N; i++) begin
            a_gated[i] = in_ready ? a_in[i] : '0;
            b_gated[i] = in_ready ? b_in[i] : '0;
        end
    end

    // 3. Input Skew Buffers (one for Matrix A, one for Matrix B)
    skew_buffer #(
        .N     (N),
        .DATA_W(DATA_W)
    ) u_skew_a (
        .clk     (clk),
        .rst_n   (rst_n),
        .en      (pe_en),
        .clear   (clear_acc),
        .data_in (a_gated),
        .data_out(a_skewed)
    );

    skew_buffer #(
        .N     (N),
        .DATA_W(DATA_W)
    ) u_skew_b (
        .clk     (clk),
        .rst_n   (rst_n),
        .en      (pe_en),
        .clear   (clear_acc),
        .data_in (b_gated),
        .data_out(b_skewed)
    );

    // 4. N x N Systolic Array Mesh
    systolic_array #(
        .N     (N),
        .DATA_W(DATA_W),
        .ACC_W (ACC_W)
    ) u_array (
        .clk      (clk),
        .rst_n    (rst_n),
        .en       (pe_en),
        .clear_acc(clear_acc),
        .a_in     (a_skewed),
        .b_in     (b_skewed),
        .c_out    (c_matrix)
    );

    // 5. Output Drain Mux (streams out one row of Matrix C per cycle)
    always_comb begin
        for (int c = 0; c < N; c++) begin
            c_row_out[c] = c_matrix[drain_row_idx][c];
        end
    end

endmodule