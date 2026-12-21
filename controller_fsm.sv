module controller_fsm #( 
    parameter int N = 4 
) ( 
    input  logic clk, 
    input  logic rst_n, 
    input  logic start, 
    input  logic out_ready, 
    output logic in_ready, 
    output logic pe_en, 
    output logic clear_acc, 
    output logic valid_out, 
    output logic [$clog2(N)-1:0] drain_row_idx, 
    output logic busy, 
    output logic done 
); 
 
    localparam int COMPUTE_CYCLES = 3 * N - 1; // to match registering lane 0 in skew buffer
    localparam int CNT_W = $clog2(COMPUTE_CYCLES); 
    localparam int ROW_W = $clog2(N);
    
    // Checking value of N is more than 2
    initial begin
        if(N < 2) begin
            $fatal(1, "[PARAM ERROR] controller_fsm.sv: N (%0d) must be greater >= 2", N);
        end
    end
 
    typedef enum logic [2:0] { 
        IDLE = 3'b000,
        CLEAR = 3'b001, 
        COMPUTE = 3'b010, 
        DRAIN = 3'b011, 
        DONE = 3'b100
    } state_t; 
 
    state_t state, next_state; 
 
    logic [CNT_W-1:0] cycle_cnt; 
    logic [ROW_W-1:0] row_cnt; 
 
    // 1. Sequential Block: State Register & Counters 
    always_ff @(posedge clk or negedge rst_n) begin 
        if (!rst_n) begin 
            state <= IDLE; 
            cycle_cnt <= '0; 
            row_cnt <= '0; 
        end else begin 
            state <= next_state; 
 
        // Compute cycle counter 
        if (state == COMPUTE) begin 
            if (cycle_cnt == COMPUTE_CYCLES - 1) 
                cycle_cnt <= '0; 
            else 
                cycle_cnt <= cycle_cnt + 1'b1; 
        end else begin 
            cycle_cnt <= '0; 
        end 

        // Drain row counter (respects downstream out_ready backpressure) 
        if (state == DRAIN) begin 
            if (out_ready) begin 
                if (row_cnt == N - 1) 
                    row_cnt <= '0; 
                else 
                    row_cnt <= row_cnt + 1'b1; 
            end 
        end else begin 
            row_cnt <= '0; 
        end 
        end 
    end 
 
    // 2. Combinational Block: Next-State Logic & Outputs 
    always_comb begin 
        // Default assignments (prevents inferred latches) 
        next_state = state; 
        in_ready = 1'b0; 
        pe_en = 1'b0; 
        clear_acc = 1'b0; 
        valid_out = 1'b0; 
        drain_row_idx = row_cnt; 
        busy = (state != IDLE); 
        done = 1'b0; 
 
        case (state) 
            IDLE: begin 
                if (start) begin 
                    next_state = CLEAR; 
                end 
            end
            
            CLEAR: begin
                clear_acc = 1'b1; // Registered Moore clear for PEs & skew buffers
                next_state = COMPUTE; 
            end
 
            COMPUTE: begin 
                pe_en    = 1'b1; 
                in_ready = (cycle_cnt < N); // Accept external data for first N cycles only 
 
                if (cycle_cnt == COMPUTE_CYCLES - 1) begin 
                    next_state = DRAIN; 
                end 
            end 
 
            DRAIN: begin 
                valid_out = 1'b1; // pe_en stays 0 to freeze accumulators during readout 
 
                if (out_ready && (row_cnt == N - 1)) begin 
                    next_state = DONE; 
                end 
            end 
 
            DONE: begin 
                done = 1'b1; 
                next_state = IDLE; 
            end 
 
            default: begin 
                next_state = IDLE; 
            end 
        endcase 
    end 
 
endmodule