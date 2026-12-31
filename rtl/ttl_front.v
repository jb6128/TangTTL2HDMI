// ttl_front.v - capture front end: DB9 inputs -> pixel stream with coordinates.
//
// Clock: 'clk' is the capture clock (CAP_CLK_HZ, default 185.625 MHz; top.v passes 123.75 MHz).
// Output: one strobe (px_valid) at the centre of every recovered pixel, with
// the 6 video bits, pixel index px_k (since HSYNC, includes a +64 bias) and
// line index px_y (since VSYNC).  Everything downstream (window, colour decode,
// buffer, scaler) hangs on this interface.
`timescale 1ns/1ps
module ttl_front #(
    parameter CAP_CLK_HZ = 185625000
)(
    input  wire        clk,
    input  wire        rst,
    input  wire [7:0]  in_raw,

    // OSD / manual overrides
    input  wire        man_mode_en,
    input  wire [2:0]  man_mode,
    input  wire        h_auto,         // 1 = joint phase+clock estimator active
    input  wire        probe,          // N AUTO search active (estimator stays in ACQ)
    input  wire        ps_clr,         // N AUTO: restart the edge phase sums
    output wire signed [31:0] ps_sx,   // edge phase sums (edge_phase_stat)
    output wire signed [31:0] ps_sy,
    output wire [31:0] ps_n,
    input  wire [43:0] ph_man,         // manual start phase (used when h_auto = 0)
    input  wire [31:0] trim_man,       // manual increment trim (used when h_auto = 0)

    // pixel stream
    output reg  [5:0]  px_data,
    output reg         px_valid,
    output reg  [11:0] px_k,
    output reg  [9:0]  px_y,
    output wire        line_start,
    output wire        frame_start,

    // status / diagnostics
    output wire [2:0]  mode_id,
    output wire        mode_valid,
    output wire        h_locked,
    output wire        est_track,
    output wire        hs_pol,
    output wire        vs_pol,
    output wire        sync_ok,
    output wire [23:0] t16,
    output wire [23:0] t_line,         // line period the estimator was started with (16 lines)
    output wire [9:0]  lines_last,
    output wire [23:0] q_phase,
    output wire [23:0] q_slope,
    output wire [31:0] dbg_inc,
    output wire [43:0] dbg_ph,
    output wire [23:0] vs_hi,
    output wire [23:0] vs_lo,
    input  wire [7:0]  n_off,          // signed offset added to the pixels per line N of the current mode (menu)
    output reg  [9:0]  n_eff,          // N used by the estimator
    output wire [13:0] vs_ph_min,
    output wire [13:0] vs_ph_max,
    output wire [15:0] chg_cnt
);
    wire [31:0] inc;
    wire [43:0] ph_start;
    wire [5:0] pix_f;
    wire       hs, vs;

    input_sync u_in (
        .clk(clk), .rst(rst), .in_raw(in_raw), .pix_f(pix_f),
        .hs(hs), .vs(vs), .hs_pol(hs_pol), .vs_pol(vs_pol), .sync_ok(sync_ok),
        .vs_hi(vs_hi), .vs_lo(vs_lo));

    reg hs_d;
    always @(posedge clk) hs_d <= hs;
    wire hs_rise = hs & ~hs_d;
    assign line_start = hs_rise;

    wire [9:0] y;
    v_tracker u_v (
        .clk(clk), .rst(rst), .hs_rise(hs_rise), .vs(vs),
        .frame_start(frame_start), .lines_last(lines_last), .y(y),
        .samp_dly(t16[19:6]), .ph_min(vs_ph_min), .ph_max(vs_ph_max), .chg_cnt(chg_cnt));

    wire [9:0]  n_pix;
    wire        t16_vld;
    mode_detect #(.CAP_CLK_HZ(CAP_CLK_HZ)) u_mode (
        .clk(clk), .rst(rst), .hs_rise(hs_rise), .frame_start(frame_start),
        .lines_last(lines_last), .sync_ok(sync_ok),
        .man_en(man_mode_en), .man_mode(man_mode),
        .mode_id(mode_id), .mode_valid(mode_valid), .n_pix(n_pix),
        .t16(t16), .t16_vld(t16_vld));

    // N used by the estimator = table N of the mode + menu offset (registered).  The estimator is restarted
    // (mode_valid dropped for 100 clocks) when N or the mode changes, because its base value is only
    // computed when mode_valid rises.
    // It is also restarted when the line period moves away from the one the base value was computed with (a BIOS mode switch can pass through an
    // intermediate timing inside the same mode window): the tracking loop only corrects about 0.05 %, beyond that it settles at a wrong pixel
    // clock and still reports lock.  Limit t16 / 2048 = 0.049 %, in 8 measurements in a row (16 lines each), so single odd lines do nothing.
    reg [23:0] t16_ref = 24'd0;                              // line period of the last restart (follows t16 while the estimator is stopped)
    reg [24:0] t16_d = 25'd0;
    reg [23:0] t16_abs = 24'd0;
    assign t_line = t16_ref;
    reg        t16_far = 1'b0;
    reg [2:0]  t16_vd = 3'd0;                                // t16_vld delayed until t16_far is settled
    reg [2:0]  far_cnt = 3'd0;
    reg        t16_moved = 1'b0;
    reg [9:0] n_chk = 10'd0;
    reg [2:0] id_chk = 3'd0;
    reg [6:0] n_hold = 7'd0;
    wire mv_est = mode_valid & (n_hold == 7'd0);
    reg        chg_n = 1'b0, chg_id = 1'b0;                  // registered compares (timing)
    always @(posedge clk) begin
        if (!mv_est) t16_ref <= t16;
        t16_d   <= {1'b0, t16} - {1'b0, t16_ref};
        t16_abs <= t16_d[24] ? (24'd0 - t16_d[23:0]) : t16_d[23:0];
        t16_far <= t16_abs > {11'd0, t16_ref[23:11]};
        t16_vd  <= {t16_vd[1:0], t16_vld};
        t16_moved <= 1'b0;
        if (!mv_est)        far_cnt <= 3'd0;
        else if (t16_vd[2]) begin
            if (!t16_far)   far_cnt <= 3'd0;
            else begin
                far_cnt   <= far_cnt + 1'b1;
                t16_moved <= (far_cnt == 3'd7);
            end
        end
    end
    always @(posedge clk) begin
        n_eff  <= n_pix + {{2{n_off[7]}}, n_off};
        n_chk  <= n_eff;
        id_chk <= mode_id;
        chg_n  <= (n_chk != n_eff);
        chg_id <= (id_chk != mode_id);
        if (rst)                                         n_hold <= 7'd0;
        else if (chg_n || chg_id || t16_moved)           n_hold <= 7'd100;
        else if (n_hold != 7'd0)                         n_hold <= n_hold - 1'b1;
    end

    assign dbg_inc = inc;
    assign dbg_ph  = ph_start;

    reg [5:0] pix_d;
    always @(posedge clk) pix_d <= pix_f;
    wire edge_pulse = |(pix_f ^ pix_d);

    wire [31:0] acc;
    wire [11:0] k;
    wire        run, px_center, px_bound;

    h_estimator u_est (
        .clk(clk), .rst(rst), .mode_valid(mv_est), .n_pix(n_eff), .t16(t16),
        .frame_end(frame_start), .edge_pulse(edge_pulse), .acc(acc), .k(k),
        .h_auto(h_auto), .probe(probe), .ph_man(ph_man), .trim_man(trim_man),
        .inc(inc), .ph_start(ph_start), .run(run), .h_locked(h_locked),
        .est_track(est_track), .q_phase(q_phase), .q_slope(q_slope));

    edge_phase_stat u_ps (.clk(clk), .clr(ps_clr), .en(run), .edge_pulse(edge_pulse), .ph6(acc[31:26]), .sx(ps_sx), .sy(ps_sy), .n(ps_n));

    pixel_nco u_nco (
        .clk(clk), .rst(rst), .run(run), .hs_rise(hs_rise), .inc(inc),
        .ph_start(ph_start), .acc(acc), .k(k),
        .px_center(px_center), .px_bound(px_bound));

    always @(posedge clk) begin
        px_valid <= px_center & run;
        if (px_center) begin
            px_data <= pix_f;
            px_k    <= k;
            px_y    <= y;
        end
    end
endmodule
