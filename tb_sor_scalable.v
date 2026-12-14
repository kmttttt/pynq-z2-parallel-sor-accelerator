`timescale 1ns / 1ps

module tb_sor_scalable;

    localparam integer N = 8;

    localparam [31:0] Q_ONE   = 32'h0001_0000;
    localparam [31:0] Q_EIGHT = 32'h0008_0000;

    // 0.125 in Q16.16
    localparam [31:0] Q_INV8 = 32'd8192;


    reg clk = 1'b0;
    reg reset = 1'b1;
    reg start = 1'b0;

    reg cfg_we = 1'b0;

    reg [20:0] cfg_addr = 0;
    reg [31:0] cfg_data = 0;

    reg [9:0] x_rd_index = 0;


    wire busy;
    wire done;
    wire overflow;

    wire signed [31:0] x_rd_data;

    wire [3:0] debug_state;
    wire [15:0] debug_iter;
    
    // NEW: Wire to catch the hardware cycle count
    wire [31:0] cycle_count;


    integer row;
    integer col;
    integer cycles;
    integer idx;


    real got;
    real expected;
    real err;
    real max_err;


    // 100 MHz simulation clock

    always #5 clk = ~clk;


    // DUT

    sor_scalable_core #(
        .N(N),
        .LANES(8),
        .MAX_ITERS(1000),
        .TOLERANCE(32'sd65)
    ) dut (

        .clk(clk),
        .reset(reset),
        .start(start),

        .cfg_we(cfg_we),
        .cfg_addr(cfg_addr),
        .cfg_data(cfg_data),

        .x_rd_index(x_rd_index),
        .x_rd_data(x_rd_data),

        .busy(busy),
        .done(done),
        .overflow(overflow),

        .debug_state(debug_state),
        .debug_iter(debug_iter),
        
        // NEW: Connect the cycle count port
        .cycle_count(cycle_count)

    );


    // Configuration write task

    task write_word;

        input [20:0] address;
        input [31:0] value;

        begin

            @(negedge clk);

            cfg_addr = address;
            cfg_data = value;

            cfg_we = 1'b1;

            @(negedge clk);

            cfg_we = 1'b0;

        end

    endtask


    // Main testbench

    initial begin

        max_err = 0.0;


        $display(
            "--- SOR core self-check: N=%0d LANES=8 ---",
            N
        );


        // Reset

        repeat (5) @(negedge clk);

        reset = 1'b0;


        // -------------------------------------------------
        // Load matrix A
        //
        // Diagonal elements = 8
        // Off-diagonal elements = 1
        // -------------------------------------------------

        for (row = 0; row < N; row = row + 1) begin

            for (col = 0; col < N; col = col + 1) begin

                write_word(
                    row*N + col,
                    (row == col) ? Q_EIGHT : Q_ONE
                );

            end

        end


        // -------------------------------------------------
        // Load vector b
        //
        // b = [1,2,3,4,1,2,3,4]
        // -------------------------------------------------

        for (idx = 0; idx < N; idx = idx + 1)

            write_word(
                N*N + idx,
                (idx % 4 + 1) * Q_ONE
            );


        // -------------------------------------------------
        // Initial solution vector x = 0
        // -------------------------------------------------

        for (idx = 0; idx < N; idx = idx + 1)

            write_word(
                N*N + N + idx,
                32'd0
            );


        // -------------------------------------------------
        // Load inverse diagonal
        //
        // inv_D = 1/8 = 0.125
        // -------------------------------------------------

        for (idx = 0; idx < N; idx = idx + 1)

            write_word(
                N*N + 2*N + idx,
                Q_INV8
            );


        $display("Configuration loaded. Starting accelerator.");


        // Start accelerator

        @(negedge clk);

        start = 1'b1;

        @(negedge clk);

        start = 1'b0;


        // Count computation cycles

        cycles = 0;

        while ((done !== 1'b1) && (cycles < 200000)) begin

            @(posedge clk);

            cycles = cycles + 1;

        end


        // Check watchdog

        if (done !== 1'b1)

            $fatal(
                1,
                "FAIL: watchdog timeout; state=%0d iter=%0d",
                debug_state,
                debug_iter
            );


        // Check arithmetic overflow

        if (overflow)

            $fatal(
                1,
                "FAIL: accelerator reported arithmetic overflow"
            );


        // Display completed iterations.
        // Internal counter is zero-based, hence +1.

        $display(
            "DONE: cycles after start=%0d, completed_iterations=%0d",
            cycles,
            debug_iter + 16'd1
        );
        
        // NEW: Print the internal hardware cycle count and time mapping
        $display("Exact Hardware Cycles: %0d", cycle_count);
        $display("Calculated Physical Time (50 MHz): %0d ns", cycle_count * 20);


        // -------------------------------------------------
        // Readback and numerical verification
        // -------------------------------------------------

        $display("--- Readback and numerical check ---");


        for (idx = 0; idx < N; idx = idx + 1) begin

            @(negedge clk);

            x_rd_index = idx;

            @(posedge clk);

            #1;


            // Convert Q16.16 result into real value

            got = $itor($signed(x_rd_data)) / 65536.0;


            // Exact expected solution

            case (idx % 4)

                0: expected = -1.0/21.0;
                1: expected =  2.0/21.0;
                2: expected =  5.0/21.0;
                3: expected =  8.0/21.0;

            endcase


            // Absolute error

            err = (got >= expected)
                ? (got - expected)
                : (expected - got);


            if (err > max_err)
                max_err = err;


            // Display result

            $display(
                "x[%0d] = %0.7f | expected = %0.7f | abs_err = %0.7f",
                idx,
                got,
                expected,
                err
            );


            // Numerical tolerance check

            if (err > 0.005)

                $fatal(
                    1,
                    "FAIL: x[%0d] outside tolerance",
                    idx
                );

        end


        $display(
            "PASS: all solution values within 0.005. max_abs_error=%0.7f",
            max_err
        );


        $finish;

    end

endmodule