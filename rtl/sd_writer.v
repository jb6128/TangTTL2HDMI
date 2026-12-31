// sd_writer.v - capture window -> SDRAM frame store, bursts of 32 pixels (capture clock domain).
//
// Window: px_k in [x0, x0+768), px_y in [y0, y0+512)  (768 = 24 bursts; was 704 = 22 bursts: MDA / Hercules have 720 pixels; CGA / EGA show the first 704).  Pixels are stored as raw 6 bit px_data in one byte, 32 pixels = 1 burst of 8 words.
// Frame store: 4 frames of 512 lines (line = 1024 bytes = one SDRAM row of 256 words, lines of one frame are spread over the 4 banks):
//   L = {frame[1:0], line[8:0]},  burst address = {bank = L[1:0], row = {2'b00, L[10:2]}, col[7:3] = x[9:5]}
// A frame that received at least one burst is published as `latest` at the next frame_start; the next write frame is a free one
// (not latest, not the previous latest, not the frame the output is showing: disp_f, synchronised from the pixel domain).
`timescale 1ns/1ps
module sd_writer (
    input  wire         clk,
    input  wire         rst,
    input  wire         px_valid,
    input  wire [5:0]   px_data,
    input  wire [11:0]  px_k,
    input  wire [9:0]   px_y,
    input  wire [11:0]  x0,
    input  wire [9:0]   y0,
    input  wire         frame_start,
    input  wire         hold,                        // frame store is being cleared: ignore pixels
    input  wire [1:0]   disp_f,
    input  wire         w_ack,
    output reg          w_pend,
    output reg  [17:0]  w_addr,
    output reg  [255:0] w_data,
    output reg  [1:0]   wr_f,
    output reg  [1:0]   latest,
    output reg  [31:0]  n_bursts,
    output reg  [31:0]  n_frames,
    output reg  [15:0]  n_ovf
);
    // stage A: window relative coordinates
    reg        v1;
    reg [12:0] dx1;
    reg [10:0] dy1;
    reg [5:0]  d1;
    always @(posedge clk) begin
        v1  <= px_valid;
        dx1 <= {1'b0, px_k} - {1'b0, x0};
        dy1 <= {1'b0, px_y} - {1'b0, y0};
        d1  <= px_data;
    end
    // stage B: inside the window?
    reg        ok2;
    reg [9:0]  dx2;
    reg [8:0]  dy2;
    reg [7:0]  d2;
    always @(posedge clk) begin
        ok2 <= v1 && !dx1[12] && (dx1[11:0] < 12'd768) && !dy1[10] && !dy1[9];
        dx2 <= dx1[9:0];
        dy2 <= dy1[8:0];
        d2  <= {2'b00, d1};
    end
    // stage C: every pixel goes into its own byte slot dx[4:0] of the 256 bit group register (a missing pixel is black: the group register is cleared when a new group starts; the
    // group register is NOT carried over, a copy of the previous group showed up as a second right border).  The group is written as one burst when the stream moves on to another
    // group / line (first pixel of the next group), or at frame_start.  (The old version wrote the burst when pixel 31 arrived: if that pixel never
    // came, e.g. at the end of the line, the whole group of 32 pixels was lost.)
    reg [255:0] wsh = 256'd0;
    reg         cur_v = 1'b0;                            // wsh holds a (partial) group
    reg [8:0]   cur_dy = 9'd0;
    reg [4:0]   cur_g = 5'd0;
    reg         got = 1'b0;                              // the frame being written has data
    initial begin w_pend = 1'b0; w_addr = 18'd0; w_data = 256'd0; wr_f = 2'd1; latest = 2'd0; n_bursts = 32'd0; n_frames = 32'd0; n_ovf = 16'd0; end
    wire [10:0] L = {wr_f, cur_dy};
    wire        pix_in   = ok2 && !hold;
    wire        new_grp  = pix_in && (!cur_v || dy2 != cur_dy || dx2[9:5] != cur_g);
    wire        commit   = cur_v && (new_grp || frame_start);
    wire [3:0]  fr_free = {(2'd3 != wr_f) && (2'd3 != latest) && (2'd3 != disp_f),
                           (2'd2 != wr_f) && (2'd2 != latest) && (2'd2 != disp_f),
                           (2'd1 != wr_f) && (2'd1 != latest) && (2'd1 != disp_f),
                           (2'd0 != wr_f) && (2'd0 != latest) && (2'd0 != disp_f)};
    // candidates for the next write frame: not the frame just finished (wr_f), not the previous latest, not the displayed one
    wire [1:0]  nxt = fr_free[0] ? 2'd0 : fr_free[1] ? 2'd1 : fr_free[2] ? 2'd2 : 2'd3;
    always @(posedge clk) begin
        if (rst) begin
            w_pend <= 1'b0; got <= 1'b0;
        end else begin
            if (w_ack) w_pend <= 1'b0;
            if (hold) cur_v <= 1'b0;                     // frame store is being cleared: drop the partial group
            if (commit && !hold) begin
                if (w_pend && !w_ack) n_ovf <= n_ovf + 1'b1;
                w_data   <= wsh;
                w_addr   <= {L[1:0], 2'b00, L[10:2], cur_g};
                w_pend   <= 1'b1;
                n_bursts <= n_bursts + 1'b1;
                got      <= 1'b1;
                cur_v    <= 1'b0;
            end
            if (pix_in) begin
                if (new_grp) wsh <= {248'd0, d2} << {dx2[4:0], 3'b000};     // new group: missing pixels are black (not a copy of the previous group)
                else         wsh[{dx2[4:0], 3'b000} +: 8] <= d2;
                cur_v  <= 1'b1;
                cur_dy <= dy2;
                cur_g  <= dx2[9:5];
            end
            if (frame_start) begin
                n_frames <= n_frames + 1'b1;
                if (got) begin
                    latest <= wr_f;
                    wr_f   <= nxt;                       // nxt excludes the frame just finished (wr_f), the old latest and disp_f
                    got    <= 1'b0;
                end
            end
        end
    end
endmodule
