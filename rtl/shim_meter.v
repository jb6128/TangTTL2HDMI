// shim_meter.v - shimmer meter: does the picture change from frame to frame?
//
// A CRC-32 over all pixel values of a frame (px_valid pixels, 6 bit) is compared with the one of the previous frame.
// A still picture with the right pixel clock gives the same CRC every frame (a blinking cursor changes it twice per
// blink period); jitter / shimmer changes it nearly every frame.  hist = last 16 frames (bit 0 = newest, 1 = changed),
// cnt = number of changed frames of the last 16.  No frame memory needed.
`timescale 1ns/1ps
module shim_meter (
    input  wire        clk,
    input  wire        rst,
    input  wire        px_valid,
    input  wire [5:0]  px_data,
    input  wire        frame_start,
    output reg  [15:0] hist,
    output reg  [4:0]  cnt
);
    function [31:0] crc6(input [31:0] c, input [5:0] d);
        integer i;
        reg [31:0] r;
        reg        fb;
        begin
            r = c;
            for (i = 0; i < 6; i = i + 1) begin
                fb = r[31] ^ d[i];
                r  = {r[30:0], 1'b0} ^ (fb ? 32'h04C11DB7 : 32'h0);
            end
            crc6 = r;
        end
    endfunction
    reg [31:0] h = 32'hFFFFFFFF, hp = 32'd0;
    reg [1:0]  have = 2'b00;                // first frame_start only starts a frame, the second one stores the first CRC
    reg [7:0]  s0, s1, s2, s3;
    always @(posedge clk) begin
        if (rst) begin
            h <= 32'hFFFFFFFF; hp <= 32'd0; have <= 2'b00; hist <= 16'd0; cnt <= 5'd0;
        end else begin
            if (frame_start) begin
                hist <= {hist[14:0], have[1] & (h != hp)};
                hp   <= h; have <= {have[0], 1'b1};
                h    <= 32'hFFFFFFFF;
            end else if (px_valid) begin
                h <= crc6(h, px_data);
            end
        end
        // population count in two registered stages (hist changes once per frame)
        s0 <= {4'd0, hist[0]}  + {4'd0, hist[1]}  + {4'd0, hist[2]}  + {4'd0, hist[3]};
        s1 <= {4'd0, hist[4]}  + {4'd0, hist[5]}  + {4'd0, hist[6]}  + {4'd0, hist[7]};
        s2 <= {4'd0, hist[8]}  + {4'd0, hist[9]}  + {4'd0, hist[10]} + {4'd0, hist[11]};
        s3 <= {4'd0, hist[12]} + {4'd0, hist[13]} + {4'd0, hist[14]} + {4'd0, hist[15]};
        cnt <= s0[4:0] + s1[4:0] + s2[4:0] + s3[4:0];
    end
endmodule
