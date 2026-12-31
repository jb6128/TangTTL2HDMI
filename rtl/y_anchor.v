// y_anchor.v - vertical capture window start relative to the END of the frame (capture clock domain).
//   Some cards (ATI EGA Wonder 800+, EGA2) use a longer frame for their graphics modes than for text (366 / 398 lines) and put the extra lines
//   between VSYNC and the picture, so the picture starts 32 lines later while the gap behind the picture stays the same.  With the anchor at the
//   BOTTOM the window start follows the frame length:   y0_eff = y0 + (lines - LINES_REF(mode)),  clamped to y0 + [-32, +64] and to 0 .. 1023.
//   The menu Y0 is then the offset "as if the frame had LINES_REF lines".  TOP: y0_eff = y0 (old behaviour).
//   `lines` is the debounced line count: it takes a new value only after it was measured 4 frames in a row (one odd frame or an alternating
//   count does not move the picture); 0 = not yet known (no shift).
`timescale 1ns/1ps
module y_anchor (
    input  wire        clk,
    input  wire        frame_start,
    input  wire [9:0]  lines_last,    // lines of the last frame (ttl_front)
    input  wire [2:0]  mode_id,
    input  wire        bottom,        // 1 = anchor at the bottom of the frame
    input  wire [9:0]  y0,            // menu value
    output reg  [9:0]  y0_eff,
    output reg  [9:0]  lines_st       // debounced line count (debug row)
);
    reg [9:0] cand = 10'd0;
    reg [1:0] cnt  = 2'd0;
    initial begin lines_st = 10'd0; y0_eff = 10'd0; end
    always @(posedge clk) begin
        if (frame_start) begin
            if (lines_last == cand) begin
                if (cnt == 2'd3) lines_st <= cand; else cnt <= cnt + 1'b1;
            end else begin
                cand <= lines_last; cnt <= 2'd0;
            end
        end
    end
    // nominal frame length of the mode the menu Y0 refers to
    reg [9:0] ref;
    always @(*) begin
        case (mode_id)
            3'd1:    ref = 10'd262;    // CGA / EGA 200 lines
            3'd2:    ref = 10'd366;    // EGA2 (ATI BIOS screen / text)
            3'd3:    ref = 10'd370;    // MDA
            3'd4:    ref = 10'd370;    // Hercules
            default: ref = 10'd0;
        endcase
    end
    // one operation per clock (timing): everything here changes at most once per frame
    reg        [9:0]  ref_r = 10'd0;
    reg               use_d = 1'b0;
    reg signed [11:0] d  = 12'sd0;
    reg signed [11:0] dc = 12'sd0;
    reg signed [11:0] s  = 12'sd0;
    always @(posedge clk) begin
        ref_r  <= ref;
        use_d  <= bottom && (lines_st != 10'd0) && (ref_r != 10'd0);
        d      <= $signed({2'b00, lines_st}) - $signed({2'b00, ref_r});
        dc     <= !use_d ? 12'sd0 : (d < -12'sd32) ? -12'sd32 : (d > 12'sd64) ? 12'sd64 : d;
        s      <= $signed({2'b00, y0}) + dc;
        y0_eff <= (s < 12'sd0) ? 10'd0 : (s > 12'sd1023) ? 10'd1023 : s[9:0];
    end
endmodule
