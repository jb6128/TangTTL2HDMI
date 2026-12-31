// sd_fb.v - SDRAM frame store: capture window writer, line fetch, line buffer, frame store clear (boot and every mode change) and the pixel domain trigger logic.
//
//   capture domain (clk_cap): sd_writer (pixels -> 32 pixel bursts), sd_arb (one request at a time to sdram_ctrl, fetch first),
//                             sd_fetch (reads a line = 22 bursts into the line buffer half chosen by the pixel domain)
//   pixel domain (clk_pix)  : for every output line y = 0..719 the row of the NEXT line (row_next from dbg_overlay) is requested
//                             at x = 2 (toggle + bundle {half, frame, row}); the half shown is swapped at x = 1290; the shown
//                             frame is re-latched at line 719 so that line 0 of the next frame uses it.
//   The 4 frames of the store: the writer never writes the latest, the previous latest or the shown frame.
`timescale 1ns/1ps
module sd_fb (
    input  wire         clk_cap,
    input  wire         rst,
    input  wire         en,                  // SDRAM ready (self-test finished)
    input  wire [2:0]   mode_id,             // every change clears the frame store
    output wire         clr_busy,
    // capture stream
    input  wire         px_valid,
    input  wire [5:0]   px_data,
    input  wire [11:0]  px_k,
    input  wire [9:0]   px_y,
    input  wire [11:0]  x0,
    input  wire [9:0]   y0,
    input  wire         frame_start,
    input  wire [9:0]   lines,               // lines per frame of the source (debounced), 0 = not yet known
    // sdram_ctrl side
    output wire         a_req,
    output wire         a_we,
    output wire [17:0]  a_addr,
    output wire [255:0] a_wdata,
    input  wire         busy,
    input  wire         rvalid,
    input  wire [255:0] rdata,
    // pixel domain
    input  wire         clk_pix,
    input  wire [10:0]  t_x,
    input  wire [9:0]   t_y,
    input  wire [8:0]   row_next,
    input  wire [9:0]   img_col,
    output wire [7:0]   pix,
    // debug (capture domain values)
    output wire [1:0]   wr_f,
    output wire [1:0]   latest,
    output wire [1:0]   disp_c,
    output wire [31:0]  n_wr_bursts,
    output wire [31:0]  n_wr_frames,
    output wire [15:0]  n_wr_ovf,
    output wire [31:0]  n_rd_bursts,
    output wire [31:0]  n_rd_lines,
    output wire [15:0]  n_rd_late
);
    // ---- pixel domain ----
    wire [7:0] lb_q;
    reg        rd_buf = 1'b0, fx_tgl = 1'b0;
    // Rows the source frame does not have (row >= lines - y0) are never written: they would show what an earlier, longer frame left there
    // (half a line "Press any key to continue" below a 350 line picture).  They are shown black.
    reg [9:0]  lim_c = 10'h3FF, lim_a = 10'h3FF, lim_b = 10'h3FF, lim_p = 10'h3FF;
    reg        blank_nx = 1'b0, blank = 1'b0;                // row in the line buffer half being fetched / shown
    reg [11:0] fx_bundle = 12'd0;
    reg [1:0]  disp_f = 2'd0, lt_a = 2'd0, lt_b = 2'd0, latest_p = 2'd0;
    // The same for columns: a source line shorter than x0 + 768 pixels leaves the rest of the row unwritten (old pictures, different in
    // each of the 4 frames: shimmer).  Columns from the end of the line on are shown black.
    reg [9:0]  col_c = 10'h3FF, col_a = 10'h3FF, col_b = 10'h3FF, col_p = 10'h3FF;
    reg        cblank = 1'b0;                                // aligned with lb_q (1 clock after img_col)
    always @(posedge clk_pix) begin
        col_a <= col_c; col_b <= col_a;
        if (col_a == col_b) col_p <= col_b;
        cblank <= (img_col >= col_p);
        lim_a <= lim_c; lim_b <= lim_a;
        if (lim_a == lim_b) lim_p <= lim_b;
        lt_a <= latest; lt_b <= lt_a;
        if (lt_a == lt_b) latest_p <= lt_b;
        if (t_y < 10'd720) begin
            if (t_x == 11'd2) begin
                blank_nx  <= ({1'b0, row_next} >= lim_p);
                fx_tgl    <= ~fx_tgl;
                fx_bundle <= {~rd_buf, (t_y == 10'd719) ? latest_p : disp_f, row_next};
                if (t_y == 10'd719) disp_f <= latest_p;
            end
            if (t_x == 11'd1290) begin
                rd_buf <= ~rd_buf;
                blank  <= blank_nx;
            end
        end
    end
    // ---- capture domain: toggle (3 flip-flops) and bundle (two stages agree) ----
    reg [2:0]  fx_s = 3'd0;
    reg [11:0] bd_a = 12'd0, bd_b = 12'd0, bd_u = 12'd0;
    always @(posedge clk_cap) begin
        fx_s <= {fx_s[1:0], fx_tgl};
        bd_a <= fx_bundle; bd_b <= bd_a;
        if (bd_a == bd_b) bd_u <= bd_b;
    end
    assign disp_c = bd_u[10:9];
    wire signed [11:0] lim_s = $signed({2'b00, lines}) - $signed({2'b00, y0});
    always @(posedge clk_cap) lim_c <= (lines == 10'd0) ? 10'h3FF : lim_s[11] ? 10'd0 : lim_s[9:0];
    // end of line = last pixel index of one source line per frame (window row 64), minus 1 for jitter of the recovered clock
    reg [9:0]  probe_y = 10'd0;
    reg        p_hit = 1'b0, p_seen = 1'b0;
    reg [11:0] p_k = 12'd0, p_end = 12'd0;
    reg signed [12:0] col_s = 13'sd0;
    reg        col_upd = 1'b0, col_upd2 = 1'b0;
    always @(posedge clk_cap) begin
        probe_y <= y0 + 10'd64;
        p_hit   <= px_valid && (px_y == probe_y);
        p_k     <= px_k;
        if (p_hit) begin p_end <= p_k; p_seen <= 1'b1; end
        col_upd <= 1'b0;
        if (frame_start && p_seen) begin p_seen <= 1'b0; col_upd <= 1'b1; end
        col_upd2 <= col_upd;
        if (col_upd)  col_s <= $signed({1'b0, p_end} + {1'b1, ~x0});           // p_end - x0 - 1, one adder
        if (col_upd2) col_c <= col_s[12] ? 10'd0 : (col_s[11:10] != 2'd0) ? 10'h3FF : col_s[9:0];
    end
    reg        en_q = 1'b0;
    reg [2:0]  mid_q = 3'd0;
    always @(posedge clk_cap) begin en_q <= en; mid_q <= mode_id; end
    wire clr_go = (en && !en_q) || (en && (mid_q != mode_id));
    wire         c_pend, c_ack;
    wire [17:0]  c_addr;
    sd_clear u_c (.clk(clk_cap), .rst(rst), .go(clr_go), .c_ack(c_ack), .c_pend(c_pend), .c_addr(c_addr), .busy(clr_busy));
    wire         w_pend, w_ack, f_req, f_gnt, lb_we;
    wire [17:0]  w_addr, f_addr;
    wire [255:0] w_data;
    wire [8:0]   lb_addr;
    wire [31:0]  lb_data;
    sd_writer u_w (.clk(clk_cap), .rst(rst), .px_valid(px_valid), .px_data(px_data), .px_k(px_k), .px_y(px_y),
        .x0(x0), .y0(y0), .frame_start(frame_start), .hold(clr_busy), .disp_f(disp_c), .w_ack(w_ack), .w_pend(w_pend),
        .w_addr(w_addr), .w_data(w_data), .wr_f(wr_f), .latest(latest), .n_bursts(n_wr_bursts),
        .n_frames(n_wr_frames), .n_ovf(n_wr_ovf));
    sd_arb u_a (.clk(clk_cap), .rst(rst), .en(en), .req(a_req), .we(a_we), .addr(a_addr), .wdata(a_wdata),
        .busy(busy), .w_pend(w_pend), .w_addr(w_addr), .w_data(w_data), .w_ack(w_ack),
        .c_pend(c_pend), .c_addr(c_addr), .c_ack(c_ack), .f_req(f_req), .f_addr(f_addr), .f_gnt(f_gnt));
    sd_fetch u_f (.clk(clk_cap), .rst(rst), .tgl_s(fx_s[2]), .bundle(bd_u), .f_req(f_req), .f_addr(f_addr), .f_gnt(f_gnt),
        .rvalid(rvalid), .rdata(rdata), .lb_we(lb_we), .lb_addr(lb_addr), .lb_data(lb_data),
        .n_bursts(n_rd_bursts), .n_lines(n_rd_lines), .n_late(n_rd_late));
    sd_lbuf u_l (.wclk(clk_cap), .we(lb_we), .waddr(lb_addr), .wdata(lb_data),
        .rclk(clk_pix), .rbuf(rd_buf), .rcol(img_col), .pix(lb_q));
    assign pix = (blank || cblank) ? 8'd0 : lb_q;
endmodule
