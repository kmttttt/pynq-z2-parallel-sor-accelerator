`timescale 1ns / 1ps

// Simple dual-port RAM: one synchronous write port and one synchronous read port.
// This structure is intended for Xilinx BRAM inference. Read data updates on the
// rising edge when rd_en is high. Same-address read/write behavior is not used
// by the SOR controller; avoid relying on it.
module sor_sdp_ram #(
    parameter integer DATA_WIDTH = 32,
    parameter integer DEPTH = 8,
    parameter integer ADDR_WIDTH = (DEPTH <= 2) ? 1 : $clog2(DEPTH)
) (
    input  wire                      clk,
    input  wire                      wr_en,
    input  wire [ADDR_WIDTH-1:0]     wr_addr,
    input  wire [DATA_WIDTH-1:0]     wr_data,
    input  wire                      rd_en,
    input  wire [ADDR_WIDTH-1:0]     rd_addr,
    output reg  [DATA_WIDTH-1:0]     rd_data
);
    (* ram_style = "block" *) reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (wr_en)
            mem[wr_addr] <= wr_data;
        if (rd_en)
            rd_data <= mem[rd_addr];
    end
endmodule
