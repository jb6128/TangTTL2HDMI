// sd_lbuf.v - line buffer, 2 halves of 256 words x 32 bit (4 pixels per word, 768 pixels = 192 words used per half).
// Write port: capture clock (from sd_fetch), read port: pixel clock, 1 clock latency (address -> pix).
`timescale 1ns/1ps
module sd_lbuf (
    input  wire        wclk,
    input  wire        we,
    input  wire [8:0]  waddr,
    input  wire [31:0] wdata,
    input  wire        rclk,
    input  wire        rbuf,                 // half being displayed
    input  wire [9:0]  rcol,                 // pixel column 0..767
    output wire [7:0]  pix
);
    reg [31:0] mem [0:511] /* synthesis syn_ramstyle="block_ram" */;
    always @(posedge wclk) if (we) mem[waddr] <= wdata;
    reg [31:0] rw;
    reg [1:0]  sel;
    always @(posedge rclk) begin
        rw  <= mem[{rbuf, rcol[9:2]}];
        sel <= rcol[1:0];
    end
    assign pix = rw[sel*8 +: 8];
endmodule
