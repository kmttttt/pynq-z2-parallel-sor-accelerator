`timescale 1ns / 1ps

// Eight-lane fixed-point SOR accelerator.
// Configuration addresses are 32-bit WORD addresses, not byte addresses:
//   A:    [0, N*N-1]
//   b:    [N*N, N*N+N-1]
//   x:    [N*N+N, N*N+2*N-1]
//   invD: [N*N+2*N, N*N+3*N-1]
//
// N must be divisible by LANES.
// The adder tree below is intentionally 8 lanes.

module sor_scalable_core #(
    parameter integer N = 8,
    parameter integer LANES = 8,
    parameter integer MAX_ITERS = 1000,
    parameter signed [31:0] TOLERANCE = 32'sd65
) (
    input  wire               clk,
    input  wire               reset,
    input  wire               start,

    input  wire               cfg_we,
    input  wire [20:0]        cfg_addr,
    input  wire [31:0]        cfg_data,

    input  wire [9:0]         x_rd_index,
    output wire signed [31:0] x_rd_data,

    output reg                busy,
    output reg                done,
    output reg                overflow,

    output wire [3:0]         debug_state,
    output wire [15:0]        debug_iter,
    
    // Hardware Cycle Counter
    output reg [31:0]         cycle_count
);

    localparam integer CHUNKS = N / LANES;
    localparam integer A_WORDS = N * N;
    localparam integer B_BASE = A_WORDS;
    localparam integer X_BASE = A_WORDS + N;
    localparam integer D_BASE = A_WORDS + 2*N;
    localparam integer TOTAL_WORDS = A_WORDS + 3*N;

    localparam integer I_W =
        (N <= 2) ? 1 : $clog2(N);

    localparam integer C_W =
        (CHUNKS <= 2) ? 1 : $clog2(CHUNKS);

    localparam integer A_DEPTH = N * CHUNKS;

    localparam integer A_AW =
        (A_DEPTH <= 2) ? 1 : $clog2(A_DEPTH);


    // FSM states

    localparam [3:0] S_IDLE          = 4'd0;
    localparam [3:0] S_ITER_START    = 4'd1;
    localparam [3:0] S_ROW_START     = 4'd2;
    localparam [3:0] S_MAC_ADDR      = 4'd3;
    localparam [3:0] S_MAC_FETCH     = 4'd4;
    localparam [3:0] S_MAC_MULT      = 4'd5;
    localparam [3:0] S_MAC_ACCUM     = 4'd6;
    localparam [3:0] S_ROW_X_ADDR    = 4'd7;
    localparam [3:0] S_ROW_X_CAPTURE = 4'd8;
    localparam [3:0] S_ROW_DIV_PRE   = 4'd9;
    localparam [3:0] S_ROW_DIV_REG   = 4'd10;
    localparam [3:0] S_ROW_FINALIZE  = 4'd11;


    reg [3:0] state;
    reg [15:0] iter;

    reg [I_W-1:0] i;
    reg [C_W-1:0] chunk;

    reg iter_converged;

    assign debug_state = state;
    assign debug_iter = iter;


    // Small vectors b and invD

    reg signed [31:0] b_ram [0:N-1];
    reg signed [31:0] inv_D_ram [0:N-1];

    reg signed [31:0] b_curr;
    reg signed [31:0] inv_D_curr;
    reg signed [31:0] x_curr;


    always @(posedge clk) begin
        if (!reset && state == S_IDLE && cfg_we) begin

            if (cfg_addr >= B_BASE && cfg_addr < X_BASE)
                b_ram[cfg_addr - B_BASE] <= $signed(cfg_data);

            else if (cfg_addr >= D_BASE && cfg_addr < TOTAL_WORDS)
                inv_D_ram[cfg_addr - D_BASE] <= $signed(cfg_data);

        end
    end


    // Matrix banking

    wire [20:0] cfg_a_col = cfg_addr % N;
    wire [20:0] cfg_a_row = cfg_addr / N;

    wire [20:0] cfg_a_bank_addr_full =
        cfg_a_row * CHUNKS + (cfg_a_col / LANES);

    wire [A_AW-1:0] a_rd_addr =
        (i * CHUNKS) + chunk;

    wire a_rd_en = (state == S_MAC_ADDR);

    wire [31:0] a_bank_dout [0:LANES-1];


    // Solution vector x banking

    wire [20:0] cfg_x_index = cfg_addr - X_BASE;

    wire cfg_x_range =
        (cfg_addr >= X_BASE) && (cfg_addr < D_BASE);

    wire [C_W-1:0] x_compute_rd_addr =
        (state == S_ROW_X_ADDR) ? (i / LANES) : chunk;

    wire [C_W-1:0] x_readback_rd_addr =
        x_rd_index / LANES;

    wire [31:0] x_bank_dout [0:LANES-1];


    // Declared before the generated bank logic that uses it.

    wire signed [33:0] x_new_ext;


    genvar g;

    generate
        for (g = 0; g < LANES; g = g + 1) begin : GEN_BANKS

            // Matrix bank write control

            wire a_wr_en =
                cfg_we &&
                (state == S_IDLE) &&
                (cfg_addr < A_WORDS) &&
                ((cfg_a_col % LANES) == g);


            sor_sdp_ram #(
                .DATA_WIDTH(32),
                .DEPTH(A_DEPTH),
                .ADDR_WIDTH(A_AW)
            ) u_a_bank (
                .clk(clk),

                .wr_en(a_wr_en),
                .wr_addr(cfg_a_bank_addr_full[A_AW-1:0]),
                .wr_data(cfg_data),

                .rd_en(a_rd_en),
                .rd_addr(a_rd_addr),
                .rd_data(a_bank_dout[g])
            );


            // x bank write control

            wire cfg_x_wr_en =
                cfg_we &&
                (state == S_IDLE) &&
                cfg_x_range &&
                ((cfg_x_index % LANES) == g);

            wire core_x_wr_en =
                (state == S_ROW_FINALIZE) &&
                ((i % LANES) == g);

            wire x_wr_en =
                cfg_x_wr_en || core_x_wr_en;


            wire [C_W-1:0] x_wr_addr =
                core_x_wr_en
                ? (i / LANES)
                : (cfg_x_index / LANES);


            wire [31:0] x_wr_data =
                core_x_wr_en
                ? x_new_ext[31:0]
                : cfg_data;


            wire x_rd_en =
                (state == S_IDLE) ||
                (state == S_MAC_ADDR) ||
                (state == S_ROW_X_ADDR);


            wire [C_W-1:0] x_rd_addr =
                (state == S_IDLE)
                ? x_readback_rd_addr
                : x_compute_rd_addr;


            sor_sdp_ram #(
                .DATA_WIDTH(32),
                .DEPTH(CHUNKS),
                .ADDR_WIDTH(C_W)
            ) u_x_bank (
                .clk(clk),

                .wr_en(x_wr_en),
                .wr_addr(x_wr_addr),
                .wr_data(x_wr_data),

                .rd_en(x_rd_en),
                .rd_addr(x_rd_addr),
                .rd_data(x_bank_dout[g])
            );

        end
    endgenerate


    // Readback interface

    assign x_rd_data =
        $signed(x_bank_dout[x_rd_index % LANES]);


    // Eight parallel multipliers

    reg signed [31:0] A_reg [0:LANES-1];
    reg signed [31:0] x_reg [0:LANES-1];

    reg signed [63:0] mult_reg [0:LANES-1];

    reg signed [71:0] mac_acc;

    wire signed [71:0] p [0:LANES-1];


    generate
        for (g = 0; g < LANES; g = g + 1) begin : GEN_PRODUCT_EXT

            assign p[g] =
                {{8{mult_reg[g][63]}}, mult_reg[g]};

        end
    endgenerate


    wire signed [71:0] lane_sum =
          p[0] + p[1] + p[2] + p[3]
        + p[4] + p[5] + p[6] + p[7];


    // Q16.16 row reduction and final relaxation arithmetic

    wire signed [71:0] scaled_sum_wide =
        mac_acc >>> 16;

    wire signed [31:0] scaled_sum =
        scaled_sum_wide[31:0];

    wire scaled_sum_overflow =
        (scaled_sum_wide[71:32] !=
        {40{scaled_sum_wide[31]}});


    wire signed [32:0] rhs_ext =
        {b_curr[31], b_curr} -
        {scaled_sum[31], scaled_sum};

    wire rhs_overflow =
        (rhs_ext[32] != rhs_ext[31]);

    wire signed [31:0] rhs_q16 =
        rhs_ext[31:0];


    // Reciprocal multiplication

    reg signed [63:0] div_mult_reg;

    wire signed [63:0] x_star_wide =
        div_mult_reg >>> 16;

    wire signed [31:0] x_star_q16 =
        x_star_wide[31:0];

    wire x_star_overflow =
        (x_star_wide[63:32] !=
        {32{x_star_wide[31]}});


    // SOR relaxation

    wire signed [32:0] diff_ext =
        {x_star_q16[31], x_star_q16} -
        {x_curr[31], x_curr};

    wire signed [33:0] diff_ext_34 =
        {{1{diff_ext[32]}}, diff_ext};

    wire signed [33:0] omega_diff_ext =
        diff_ext_34 + (diff_ext_34 >>> 2);


    wire [33:0] abs_omega_diff =
        omega_diff_ext[33]
        ? (~omega_diff_ext + 34'd1)
        : omega_diff_ext;


    // Q16.16 updated x value

    assign x_new_ext =
        {{2{x_curr[31]}}, x_curr} + omega_diff_ext;


    wire x_new_overflow =
        (x_new_ext[33:32] !=
        {2{x_new_ext[31]}});


    integer k;


    // Main FSM

    always @(posedge clk) begin

        if (reset) begin

            state <= S_IDLE;

            iter <= 0;
            i <= 0;
            chunk <= 0;

            iter_converged <= 1'b1;

            mac_acc <= 0;

            b_curr <= 0;
            inv_D_curr <= 0;
            x_curr <= 0;

            div_mult_reg <= 0;

            busy <= 1'b0;
            done <= 1'b0;
            overflow <= 1'b0;

            for (k = 0; k < LANES; k = k + 1) begin
                A_reg[k] <= 0;
                x_reg[k] <= 0;
                mult_reg[k] <= 0;
            end

        end else begin

            case (state)

                // IDLE

                S_IDLE: begin

                    busy <= 1'b0;

                    if (start) begin

                        done <= 1'b0;
                        overflow <= 1'b0;

                        iter <= 0;

                        busy <= 1'b1;

                        state <= S_ITER_START;

                    end

                end


                // Start iteration

                S_ITER_START: begin

                    i <= 0;

                    iter_converged <= 1'b1;

                    state <= S_ROW_START;

                end


                // Start row

                S_ROW_START: begin

                    chunk <= 0;

                    mac_acc <= 0;

                    b_curr <= b_ram[i];
                    inv_D_curr <= inv_D_ram[i];

                    state <= S_MAC_ADDR;

                end


                // Clock synchronous RAM read ports

                S_MAC_ADDR: begin

                    state <= S_MAC_FETCH;

                end


                // Capture matrix and x values

                S_MAC_FETCH: begin

                    for (k = 0; k < LANES; k = k + 1) begin

                        if ((chunk * LANES + k) == i)
                            A_reg[k] <= 32'sd0;
                        else
                            A_reg[k] <= $signed(a_bank_dout[k]);

                        x_reg[k] <= $signed(x_bank_dout[k]);

                    end

                    state <= S_MAC_MULT;

                end


                // Parallel multiplication

                S_MAC_MULT: begin

                    for (k = 0; k < LANES; k = k + 1)
                        mult_reg[k] <= A_reg[k] * x_reg[k];

                    state <= S_MAC_ACCUM;

                end


                // Accumulate products

                S_MAC_ACCUM: begin

                    mac_acc <= mac_acc + lane_sum;

                    if (chunk == CHUNKS - 1) begin

                        state <= S_ROW_X_ADDR;

                    end else begin

                        chunk <= chunk + 1'b1;

                        state <= S_MAC_ADDR;

                    end

                end


                // Read current x value

                S_ROW_X_ADDR: begin

                    state <= S_ROW_X_CAPTURE;

                end


                // Capture current x value

                S_ROW_X_CAPTURE: begin

                    x_curr <= $signed(x_bank_dout[i % LANES]);

                    state <= S_ROW_DIV_PRE;

                end


                // Calculate RHS times inverse diagonal

                S_ROW_DIV_PRE: begin

                    if (scaled_sum_overflow || rhs_overflow)
                        overflow <= 1'b1;

                    div_mult_reg <= rhs_q16 * inv_D_curr;

                    state <= S_ROW_DIV_REG;

                end


                // Register settling stage

                S_ROW_DIV_REG: begin

                    state <= S_ROW_FINALIZE;

                end


                // Finalize row and update x

                S_ROW_FINALIZE: begin

                    if (x_star_overflow || x_new_overflow)
                        overflow <= 1'b1;


                    if (abs_omega_diff > $unsigned(TOLERANCE))
                        iter_converged <= 1'b0;


                    if (i == N - 1) begin

                        if (
                            (iter_converged &&
                             (abs_omega_diff <= $unsigned(TOLERANCE)))
                            ||
                            (iter >= MAX_ITERS - 1)
                        ) begin

                            done <= 1'b1;
                            busy <= 1'b0;

                            state <= S_IDLE;

                        end else begin

                            iter <= iter + 1'b1;

                            state <= S_ITER_START;

                        end

                    end else begin

                        i <= i + 1'b1;

                        state <= S_ROW_START;

                    end

                end


                default: begin

                    state <= S_IDLE;

                    busy <= 1'b0;

                end

            endcase

        end

    end

    // -------------------------------------------------------------------------
    // Hardware Cycle Counter
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (reset) begin
            cycle_count <= 32'd0;
        end else if (start) begin
            cycle_count <= 32'd0;
        end else if (busy) begin
            cycle_count <= cycle_count + 1'b1;
        end
    end


`ifndef SYNTHESIS

    initial begin

        if (LANES != 8)
            $error("This adder tree currently requires LANES=8.");

        if ((N % LANES) != 0)
            $error("N must be divisible by LANES.");

        if (N < LANES)
            $error("N must be at least LANES.");

    end

`endif

endmodule