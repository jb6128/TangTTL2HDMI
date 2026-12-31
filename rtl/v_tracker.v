// v_tracker.v - vertical sync tracking.
//
// VSYNC is sampled ONCE PER LINE, a quarter of a line (samp_dly clocks) after the HSYNC leading
// edge, NOT at the HSYNC edge itself.  Reason (Dec 10, old CGA card with an MC6845P): its VSYNC
// edges change on the same clock as HSYNC, so sampling at the HSYNC edge sees VSYNC high or low by
// a nanosecond of skew and the frame start jumps by a line.  A quarter line after HSYNC the level is
// stable for any card whose VSYNC edge is near the HSYNC edge.
//
// The frame start is then reported at the NEXT HSYNC edge (whole-line aligned, as before).  That
// line is one line later than the old scheme, so y is set to 1 there: the line index y of every
// picture line is unchanged against the old behaviour (VSYNC edge at the start of line 0).
// lines_last = number of lines between two frame starts.
`timescale 1ns/1ps
module v_tracker (
    input  wire        clk,
    input  wire        rst,
    input  wire        hs_rise,      // 1-clock pulse, normalised HSYNC leading edge
    input  wire        vs,           // normalised VSYNC pulse (active high)
    input  wire [13:0] samp_dly,     // VSYNC sampling point: clocks after hs_rise (a quarter line = t16 / 64)
    output reg         frame_start,  // 1-clock pulse, coincides with an hs_rise (line 1 of the frame)
    output reg  [9:0]  lines_last,   // lines in the previous frame
    output reg  [9:0]  y,            // line index since frame_start (1 at frame_start)
    // diagnostics only (do not influence frame_start / y / lines_last)
    output reg  [13:0] ph_min,       // VSYNC leading edge position in the line (clocks since hs_rise), min since reset
    output reg  [13:0] ph_max,       // ... max since reset (0 = same clock as HSYNC; near the line period = just before it)
    output reg  [15:0] chg_cnt       // number of frames whose line count differed from the previous frame (since reset)
);
    // ---- VSYNC sample, one per line ----
    reg [13:0] ph_cnt = 14'd0;       // clocks since the last hs_rise (0 in the clock after it)
    reg        ge_r   = 1'b0;        // ph_cnt >= samp_dly (registered, cleared by hs_rise)
    reg        armed  = 1'b0;
    reg        vs_s   = 1'b0;        // VSYNC level sampled in the current line
    reg        vs_l   = 1'b0;        // sample of the previous line
    always @(posedge clk) begin
        ph_cnt <= hs_rise ? 14'd0 : ph_cnt + 1'b1;
        ge_r   <= hs_rise ? 1'b0 : (ph_cnt >= samp_dly);
        if (hs_rise)           armed <= 1'b1;
        else if (armed & ge_r) armed <= 1'b0;
        if (armed & ge_r & ~hs_rise) vs_s <= vs;
    end

    always @(posedge clk) begin
        frame_start <= 1'b0;
        if (rst) begin
            vs_l <= 1'b0; y <= 10'd0; lines_last <= 10'd0;
        end else if (hs_rise) begin
            vs_l <= vs_s;
            if (vs_s & ~vs_l) begin
                frame_start <= 1'b1;
                lines_last  <= y;            // y = lines since the previous frame start (it started at 1)
                y           <= 10'd1;
            end else if (y != 10'h3FF) begin
                y <= y + 1'b1;
            end
        end
    end

    // ---- diagnostics: position of the VSYNC leading edge inside the line ----
    // vs is delayed by one clock (vs_q1) so that the phase counter is 0 in the clock where the edge is seen
    // when it coincides with the hs_rise clock; an edge one clock earlier reads (line period - 1).
    reg        vs_q1 = 1'b0, vs_q2 = 1'b0;
    reg        ev1 = 1'b0, ev2 = 1'b0;
    reg [13:0] ph_s = 14'd0, ph_s2 = 14'd0;
    reg        lt_r = 1'b0, gt_r = 1'b0;
    wire       vs_rise_q = vs_q1 & ~vs_q2;
    always @(posedge clk) begin
        vs_q1 <= vs;
        vs_q2 <= vs_q1;
        ev1   <= vs_rise_q;
        ph_s  <= ph_cnt;                            // phase of this edge (same clock as ev1's source)
        ev2   <= ev1;
        ph_s2 <= ph_s;
        lt_r  <= (ph_s < ph_min);                   // compare for the edge now in ph_s / ev1 ...
        gt_r  <= (ph_s > ph_max);                   // ... used one clock later together with ev2 / ph_s2
        if (rst) begin
            ph_min <= 14'h3FFF; ph_max <= 14'd0;
        end else if (ev2) begin
            if (lt_r) ph_min <= ph_s2;
            if (gt_r) ph_max <= ph_s2;
        end
    end

    // ---- diagnostics: frames whose line count changed ----
    reg       fs_d = 1'b0;
    reg [9:0] lines_prev = 10'd0;
    always @(posedge clk) begin
        fs_d <= frame_start;
        if (rst) begin
            chg_cnt <= 16'd0; lines_prev <= 10'd0;
        end else if (fs_d) begin                    // lines_last is valid one clock after frame_start
            lines_prev <= lines_last;
            if (lines_last != lines_prev) chg_cnt <= chg_cnt + 1'b1;
        end
    end
endmodule
