// n_auto.v - automatic search for the pixels per line offset (N OFFSET) of the current mode.
//
// Why: the pixel clock is N / (line period).  With a wrong N the sampling grid drifts against the dots of the card
// (shimmer).  The estimator's "locked" flag cannot tell: for edges spread evenly over the pixel the mean error and the
// slope are 0, too, so it reports lock at a wrong N (OAK card: lock at N 882 with shimmer, picture without shimmer at 980).
//
// Metric (edge_phase_stat.v): the NCO phase of every edge is an angle on a circle; R = |sum of unit vectors| / n.
//   R near 1 (model: 0.9 .. 0.96): all edges at the same sampling phase = N right.  R near 0 (model 0.02 .. 0.1): wrong N
//   or an alias of it (10/9 ...).  One frame is enough per candidate, no lock / convergence of the estimator needed;
//   during the search the estimator is held in ACQ ('probe' = run) so the NCO runs with the unadjusted start value.
// Start: one pulse on 'start' (menu page N AUTO, S2).  A second pulse while running aborts (state STOP).
// Search: spiral around the table N: offsets 0, +1, -1, +2, -2, ... up to +-R (8 bit signed offset, R <= 127).
//   Per candidate: 'off' is applied and the sums are cleared; at the frame pulses the sums are read as soon as at least
//   N_MIN edges were counted (a partial first frame is skipped if it is too short, up to 3 frames); then
//   q = 256 * (|v| / n) with |v| = max + min/2 of (sx, sy) (octagon approximation, reads 0 .. +12 % high), computed with a serial divider
//   (q = 127 * 256 * R at most).
//   q >= Q_HI (R >= 0.55): clear peak, the neighbours c-1 and c+1 are measured too (the true clock can lie between two integers), the best of the three wins and the search ends.  Otherwise the sweep goes on over the whole range, best q wins (equal: smaller |offset|)
//   if q >= Q_MIN (R >= 0.25), else FAIL (the offset of the mode is left as it was; no edges counts as q = 0).
// Result: 'best' + pulse 'done_ok'; win_ctl stores it in the N offset of the mode that was active at the start.
// STOP also when the mode is lost or changes, or when no frame arrives for 1.1 s.
// States (state[2:0]): 0 IDLE, 1 RUN, 2 DONE, 3 FAIL, 4 STOP.
`timescale 1ns/1ps
module n_auto #(
    parameter [6:0]  R     = 7'd127,        // search range: offsets -R .. +R around the table N
    parameter [31:0] N_MIN = 32'd2000,      // edges needed for a measurement
    parameter [15:0] Q_HI  = 16'd17900,     // 0.55 * 127 * 256
    parameter [15:0] Q_MIN = 16'd8100       // 0.25 * 127 * 256
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        start,
    input  wire        frame,           // frame_start pulse of the capture front end
    input  wire        mode_valid,
    input  wire [2:0]  mode_id,
    input  wire signed [31:0] ps_sx,    // edge phase sums (edge_phase_stat)
    input  wire signed [31:0] ps_sy,
    input  wire [31:0] ps_n,
    output reg         ps_clr,          // pulse: restart the sums
    output reg         run,             // 1 = 'off' overrides the N offset of the mode, estimator held in ACQ
    output reg  [7:0]  off,             // candidate offset (signed)
    output reg         done_ok,         // pulse: 'best' is valid
    output reg  [7:0]  best,
    output reg  [2:0]  state,
    output reg  [2:0]  mode_at,         // mode id the search started in
    output reg  [15:0] q_best,          // best q so far / result
    output reg  [15:0] q_cur,           // q of the last measured candidate
    output wire [7:0]  shown            // value for the debug screen (candidate while running, result when done)
);
    localparam [3:0] S_IDLE = 4'd0, S_APPLY = 4'd1, S_WAIT = 4'd2, S_MAG = 4'd3, S_MAG2 = 4'd4, S_DIV = 4'd5,
                     S_DEC = 4'd6, S_NEXT = 4'd7, S_FIN = 4'd8, S_DIVI = 4'd9, S_Q = 4'd10, S_CMP = 4'd11, S_NEG = 4'd12, S_MAG3 = 4'd13;

    reg  [3:0]  st;
    reg  [7:0]  cand;
    reg  [7:0]  c0;                     // first candidate with a clear peak
    reg  [1:0]  phs;                    // 0 spiral, 1 neighbour c0-1, 2 neighbour c0+1
    reg  [7:0]  k;                      // spiral index
    reg  [1:0]  fcnt;
    reg         any_ok;
    reg  [6:0]  best_abs;
    reg  signed [31:0] l_sx, l_sy;
    reg  [31:0] l_n;
    reg  [31:0] ax, ay, mag;
    reg  [35:0] num;
    reg  [35:0] qd;
    reg  [32:0] rem;
    reg  [5:0]  dcnt;
    reg  [27:0] wd;
    reg  [2:0]  nocnt;                  // candidates in a row without enough edges

    wire [6:0]  cand_abs = cand[7] ? (~cand[6:0] + 7'd1) : cand[6:0];
    // next spiral candidate: k = 0, 1, 2, 3, 4 -> 0, +1, -1, +2, -2
    wire [7:0]  kn   = k + 8'd1;
    wire [7:0]  kmag = kn[0] ? ((kn + 8'd1) >> 1) : (kn >> 1);
    wire [7:0]  cand_sp = kn[0] ? kmag : (8'd0 - kmag);
    wire        sp_end  = (kn > {R, 1'b0});
    wire [32:0] rem_n   = {rem[31:0], num[35]};
    wire        sub_ok  = (rem_n >= {1'b0, l_n});
    wire [15:0] q_new   = (|qd[35:16]) ? 16'hFFFF : qd[15:0];

    // one clock each (timing): S_Q saturates the quotient, S_CMP compares it with the best one, S_DEC decides
    reg  [31:0] neg_x = 32'd0, neg_y = 32'd0;      // free running, settled in S_NEG
    reg  [15:0] q_r   = 16'd0;
    reg         upd_r = 1'b0;

    // long compares get their own clock (timing)
    reg         enough = 1'b0;          // ps_n >= N_MIN
    reg         x_ge_y = 1'b0;          // ax >= ay
    always @(posedge clk) begin
        enough <= !ps_clr && (ps_n >= N_MIN);
        x_ge_y <= (ax >= ay);
    end

    wire        better = (q_r > q_best) || (q_r == q_best && cand_abs < best_abs);

    assign shown = (state == 3'd1) ? off : (state == 3'd2) ? best : 8'd0;

    always @(posedge clk) begin
        neg_x <= 32'd0 - l_sx;
        neg_y <= 32'd0 - l_sy;
    end

    always @(posedge clk) begin
        done_ok <= 1'b0;
        ps_clr  <= 1'b0;
        wd      <= (frame || !run) ? 28'd0 : (wd + 28'd1);
        if (rst) begin
            st <= S_IDLE; run <= 1'b0; off <= 8'd0; best <= 8'd0; state <= 3'd0; mode_at <= 3'd0;
            cand <= 8'd0; k <= 8'd0; c0 <= 8'd0; phs <= 2'd0; fcnt <= 2'd0; any_ok <= 1'b0; best_abs <= 7'd0;
            nocnt <= 3'd0; q_best <= 16'd0; q_cur <= 16'd0; l_sx <= 32'sd0; l_sy <= 32'sd0; l_n <= 32'd0;
            ax <= 32'd0; ay <= 32'd0; mag <= 32'd0; num <= 36'd0; qd <= 36'd0; rem <= 33'd0; dcnt <= 6'd0;
        end else if (run && start) begin                          // second press: abort
            run <= 1'b0; state <= 3'd4; st <= S_IDLE;
        end else if (run && wd[27]) begin                         // no frames for 1.08 s (2^27 clocks at 123.75 MHz)
            run <= 1'b0; state <= 3'd4; st <= S_IDLE;
        end else begin
            case (st)
            S_IDLE: if (start && mode_valid && mode_id != 3'd0) begin
                mode_at <= mode_id; cand <= 8'd0; k <= 8'd0; phs <= 2'd0;
                any_ok <= 1'b0; nocnt <= 3'd0; q_best <= 16'd0; q_cur <= 16'd0; best_abs <= 7'h7F; best <= 8'd0;
                run <= 1'b1; state <= 3'd1; st <= S_APPLY;
            end
            S_APPLY: begin                                         // apply the candidate, the estimator restarts in ttl_front
                off <= cand; ps_clr <= 1'b1; fcnt <= 2'd0;
                st <= S_WAIT;
            end
            S_WAIT: if (frame) begin
                if (!mode_valid || mode_id != mode_at) begin
                    run <= 1'b0; state <= 3'd4; st <= S_IDLE;
                end else if (enough && !ps_clr) begin
                    l_sx <= ps_sx; l_sy <= ps_sy; l_n <= ps_n;     // consistent snapshot
                    nocnt <= 3'd0; st <= S_NEG;
                end else if (fcnt == 2'd2) begin                   // not enough edges: no measurement; 4 candidates in a row (blank screen) end the search
                    qd <= 36'd0; nocnt <= nocnt + 3'd1;
                    st <= (nocnt == 3'd3) ? S_FIN : S_Q;
                end else fcnt <= fcnt + 2'd1;
            end
            S_NEG: st <= S_MAG;
            S_MAG: begin
                ax <= l_sx[31] ? neg_x : l_sx;
                ay <= l_sy[31] ? neg_y : l_sy;
                st <= S_MAG2;
            end
            S_MAG2: st <= S_MAG3;                                  // x_ge_y settles
            S_MAG3: begin
                mag <= x_ge_y ? (ax + (ay >> 1)) : (ay + (ax >> 1));
                st  <= S_DIVI;
            end
            S_DIVI: begin                                          // q = (mag << 8) / n, restoring division, 36 steps
                num <= {mag[27:0], 8'd0}; rem <= 33'd0; qd <= 36'd0; dcnt <= 6'd35;
                st  <= (l_n == 32'd0) ? S_Q : S_DIV;
            end
            S_DIV: begin
                num <= {num[34:0], 1'b0};
                rem <= sub_ok ? (rem_n - {1'b0, l_n}) : rem_n;
                qd  <= {qd[34:0], sub_ok};
                if (dcnt == 6'd0) st <= S_Q; else dcnt <= dcnt - 6'd1;
            end
            S_Q: begin
                q_r <= q_new;
                st  <= S_CMP;
            end
            S_CMP: begin
                upd_r <= (q_r != 16'd0) && better;
                st    <= S_DEC;
            end
            S_DEC: begin
                q_cur <= q_r;
                if (upd_r) begin best <= cand; q_best <= q_r; best_abs <= cand_abs; end
                if (q_r >= Q_MIN) any_ok <= 1'b1;
                if (phs == 2'd1) begin                             // neighbour c0-1 done: c0+1 next (not beyond +127)
                    if (c0 == 8'h7F) st <= S_FIN;
                    else begin cand <= c0 + 8'd1; phs <= 2'd2; st <= S_APPLY; end
                end else if (phs == 2'd2) st <= S_FIN;
                else if (q_r >= Q_HI) begin                      // clear peak: measure both neighbours too, the best of the three wins
                    c0 <= cand; cand <= cand - 8'd1; phs <= 2'd1; st <= S_APPLY;
                end else st <= S_NEXT;
            end
            S_NEXT: begin
                if (sp_end) st <= S_FIN;
                else begin k <= kn; cand <= cand_sp; st <= S_APPLY; end
            end
            S_FIN: begin
                run <= 1'b0; st <= S_IDLE;
                if (any_ok || q_best >= Q_MIN) begin state <= 3'd2; done_ok <= 1'b1; end
                else state <= 3'd3;
            end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
