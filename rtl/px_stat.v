// px_stat.v - per frame statistics of the captured pixel stream (capture clock domain), for the debug screen and the colour decode choice.
//   seen     : 64 bit mask, bit v = the 6 bit pixel value v occurred during the last frame (px_valid samples, whole line incl. blanking)
//   ega_flag : an EGA card (not CGA) is driving: DB9 pin 2 (px_data[0], the secondary red of EGA, ground / unused on a CGA card) is set on at least 256 pixels of
//              a frame that also had the previous sample set (a single sample glitch does not count); kept for 8 frames after the last such frame, so it
//              follows the card between modes.  Pin 7 is not used: some CGA cards drive it as a monochrome video output (high whenever a colour pin is high;
//              user's card, photo Dec 16), which the old "pins 2 / 7 toggle" test mistook for EGA (EGA decode: too bright, flat colours).  Colours that an EGA
//              card sends without pin 2 (e.g. dark blue on black) decode the same with the CGA decode.
`timescale 1ns/1ps
module px_stat (
    input  wire        clk,
    input  wire        rst,
    input  wire        px_valid,
    input  wire [5:0]  px_data,
    input  wire        frame_start,
    output reg  [63:0] seen,
    output reg         ega_flag
);
    reg [63:0] acc  = 64'd0;
    reg        mm_last = 1'b0;
    reg [11:0] cnt  = 12'd0;
    reg [3:0]  quiet = 4'd0;
    initial begin seen = 64'd0; ega_flag = 1'b0; end
    wire mism = px_data[0];
    always @(posedge clk) begin
        if (rst) begin
            acc <= 64'd0; cnt <= 12'd0; quiet <= 4'd0; ega_flag <= 1'b0; seen <= 64'd0;
        end else begin
            if (px_valid) begin
                acc  <= acc | (64'd1 << px_data);
                mm_last <= mism;
                if (mism && mm_last && cnt != 12'hFFF) cnt <= cnt + 1'b1;
            end
            if (frame_start) begin
                seen <= acc;
                acc  <= 64'd0;
                cnt  <= 12'd0;
                if (cnt >= 12'd256) begin ega_flag <= 1'b1; quiet <= 4'd0; end
                else if (quiet == 4'd7) ega_flag <= 1'b0;
                else quiet <= quiet + 1'b1;
            end
        end
    end
endmodule
