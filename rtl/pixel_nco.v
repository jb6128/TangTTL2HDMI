// pixel_nco.v - recovered pixel clock (phase accumulator).
//
//   acc  : fractional position inside the current pixel, 2^32 = one pixel.
//          Pixel BOUNDARY = carry out of the accumulator (acc wraps).
//          Pixel CENTRE   = acc crosses 0x8000_0000  -> px_center strobe.
//   ph_start[43:32] : integer pixel index loaded into k at HSYNC (includes
//                     a bias so k stays positive), ph_start[31:0] : start phase.
//   Keeping the integer part with the phase makes the pixel numbering
//   continuous when the estimator moves the phase across a pixel boundary.
`timescale 1ns/1ps
module pixel_nco (
    input  wire        clk,
    input  wire        rst,
    input  wire        run,
    input  wire        hs_rise,
    input  wire [31:0] inc,          // pixels per capture clock * 2^32 (< 2^31)
    input  wire [43:0] ph_start,
    output reg  [31:0] acc,
    output reg  [11:0] k,
    output reg         px_center,
    output reg         px_bound
);
    wire [32:0] sum = {1'b0, acc} + {1'b0, inc};

    always @(posedge clk) begin
        px_center <= 1'b0;
        px_bound  <= 1'b0;
        if (rst) begin
            acc <= 32'd0;
            k   <= 12'd0;
        end else if (hs_rise) begin
            acc <= ph_start[31:0];
            k   <= ph_start[43:32];
        end else if (run) begin
            acc <= sum[31:0];
            if (sum[32]) begin
                px_bound <= 1'b1;
                k <= k + 1'b1;               // wraps after 4095 px without HSYNC (harmless; saturation compare was 6 levels)
            end
            if (~acc[31] & sum[31] & ~sum[32]) px_center <= 1'b1;
        end
    end
endmodule
