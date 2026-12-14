`timescale 1ns / 1ps

// Thin integration wrapper for a Vivado block design or an AXI-GPIO bridge.
// The cfg_* pins are NOT an AXI-Lite slave. Connect them to an AXI GPIO/controller
// in the Zynq block design, or replace this wrapper with a packaged AXI4-Lite IP.
module sor_core_board_wrapper #(
    parameter integer N = 8
) (
    input  wire         pl_clk,
    input  wire         pl_reset,
    input  wire         start,
    input  wire         cfg_we,
    input  wire [20:0]  cfg_addr,
    input  wire [31:0]  cfg_data,
    input  wire [9:0]   x_rd_index,
    output wire [31:0]  x_rd_data,
    output wire         busy,
    output wire         done,
    output wire         overflow,
    output wire         scope_busy,
    output wire         scope_done,
    output wire [31:0]  cycle_count  // <-- Added this new port
);
    wire [3:0] unused_state;
    wire [15:0] unused_iter;

    sor_scalable_core #(.N(N), .LANES(8)) u_sor (
        .clk(pl_clk),
        .reset(pl_reset),
        .start(start),
        .cfg_we(cfg_we),
        .cfg_addr(cfg_addr),
        .cfg_data(cfg_data),
        .x_rd_index(x_rd_index),
        .x_rd_data(x_rd_data),
        .busy(busy),
        .done(done),
        .overflow(overflow),
        .debug_state(unused_state),
        .debug_iter(unused_iter),
        .cycle_count(cycle_count)    // <-- Connected the cycle counter here
    );

    assign scope_busy = busy;
    assign scope_done = done;
    assign scope_start = start;
endmodule