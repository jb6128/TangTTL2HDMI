// video_timing.v - output timing: CEA-861 1280x720p60 (VIC 4), pixel clock 74.25 MHz, both syncs positive.
//   H: 1280 active + 110 front porch + 40 sync + 220 back porch = 1650
//   V:  720 active +   5 front porch +  5 sync +  20 back porch =  750
// All outputs registered together so de/hs/vs/x/y stay aligned.
`timescale 1ns/1ps
module video_timing (
    input  wire        clk,
    input  wire        rst,
    output reg         de,
    output reg         hs,
    output reg         vs,
    output reg  [10:0] x,          // 0..1279 while de
    output reg  [9:0]  y           // 0..719  while de
);
    localparam H_ACT = 1280, H_FP = 110, H_SYN = 40, H_TOT = 1650;
    localparam V_ACT = 720,  V_FP = 5,   V_SYN = 5,  V_TOT = 750;

    reg [10:0] hc = 11'd0;
    reg [9:0]  vc = 10'd0;
    always @(posedge clk) begin
        if (rst) begin
            hc <= 11'd0; vc <= 10'd0;
        end else if (hc == H_TOT - 1) begin
            hc <= 11'd0;
            vc <= (vc == V_TOT - 1) ? 10'd0 : vc + 1'b1;
        end else begin
            hc <= hc + 1'b1;
        end
    end

    always @(posedge clk) begin
        de <= (hc < H_ACT) && (vc < V_ACT);
        hs <= (hc >= H_ACT + H_FP) && (hc < H_ACT + H_FP + H_SYN);
        vs <= (vc >= V_ACT + V_FP) && (vc < V_ACT + V_FP + V_SYN);
        x  <= hc;
        y  <= vc;
    end
endmodule
