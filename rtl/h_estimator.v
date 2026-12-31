// h_estimator.v - joint horizontal phase + pixel-clock estimator (pipelined).
//
// Same algorithm as model/ttl_model.py (reference), restructured for 185.6 MHz:
// every state does at most one adder / one RAM read / one compare.  The first
// synthesis run (rpt 809ab07) showed Fmax 81 MHz: 14 logic levels in the
// histogram scan.  Changes: histogram = real RAM (cleared by the scan itself),
// scan pipelined (read -> add -> compare), registered edge inputs, DSP
// multipliers with input and output registers, S_APPLY split into 5 states.
//
// Edge error: whenever the filtered pixel bits change, the NCO phase 'acc'
// is the sampling error e (signed, 2^32 = 1 pixel).  e(k) = a0 + s*k.
//   ACQ   : 32-bin histogram of acc[31:27] over one frame -> coarse phase.
//   TRACK : edges with |e| < 0.25 px summed in a LEFT / RIGHT window (split
//           at N/2): count, sum k, sum e.  At frame end: means (serial divider),
//           s = (eR-eL)/(kR-kL), a0 = eL - s*kL, phase -= a0/2, inc_trim -= inc*s/2.
//   h_locked after 3 consecutive frames with |a0| < 0.031 px, |s|*N < 0.056 px.
// Units: e = acc[31:8] (2^-24 pixel); s in 2^-24 pixel per pixel.
`timescale 1ns/1ps
module h_estimator #(
    parameter BIAS_PIX  = 64,
    parameter MIN_EDGES = 64,
    parameter MIN_ACQ   = 200,
    parameter LOCK_PH   = 1 << 19,
    parameter LOCK_SL   = 1024,
    parameter BAD_PH    = 1 << 22
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        mode_valid,
    input  wire [9:0]  n_pix,
    input  wire [23:0] t16,
    input  wire        frame_end,
    input  wire        edge_pulse,
    input  wire [31:0] acc,
    input  wire [11:0] k,
    input  wire        h_auto,
    input  wire        probe,          // 1 = N AUTO search: stay in ACQ (no phase shift, no TRACK), the NCO runs with the unadjusted start value
    input  wire [43:0] ph_man,
    input  wire [31:0] trim_man,
    output wire [31:0] inc,
    output wire [43:0] ph_start,
    output reg         run,
    output reg         h_locked,
    output reg         est_track,
    output reg  [23:0] q_phase,
    output reg  [23:0] q_slope
);
    localparam [11:0] BIAS12 = BIAS_PIX;

    localparam S_IDLE  = 5'd0,  S_BASE  = 5'd1,  S_HIST = 5'd2,  S_HIST2 = 5'd3,
               S_HIST3 = 5'd4,  S_ISSUE = 5'd5,  S_WAIT = 5'd6,  S_MUL   = 5'd7,
               S_MUL2  = 5'd8,  S_MUL3  = 5'd9,  S_AP1  = 5'd10, S_AP2   = 5'd11,
               S_AP3   = 5'd12, S_AP4   = 5'd13, S_AP5  = 5'd14,
               S_AP6   = 5'd15, S_PRE   = 5'd16, S_WQ = 5'd17, S_PRE2 = 5'd18, S_AP7 = 5'd19, S_AP1B = 5'd20;

    reg [4:0]  state /* synthesis syn_encoding = "onehot" */;
    reg [31:0] inc_base;
    reg signed [31:0] inc_trim;
    // the state machine only raises these flags; inc_trim follows one clock later (timing: state -> CE of 32 flip-flops)
    reg        trim_clr = 1'b0, trim_upd = 1'b0;
    reg [31:0] inc_o;
    reg [43:0] ph;
    reg        base_req, mv_d;

    // ---- registered edge inputs (one clock late, consistent with each other) ----
    reg        ev_acq, ev_trk;
    reg [4:0]  a5_r;
    reg [23:0] e24_r;
    reg [11:0] k_r, k_split_r;
    always @(posedge clk) begin
        k_split_r <= BIAS12 + {2'b0, n_pix[9:1]} ;
        ev_acq    <= run & h_auto & edge_pulse & ~est_track;
        ev_trk    <= run & h_auto & edge_pulse &  est_track & (acc[31] == acc[30]);
        a5_r      <= acc[31:27];
        e24_r     <= acc[31:8];
        k_r       <= k;
    end

    // ---- histogram RAM: 32 x 20 bit, async read, one write port -------------------
    reg  [19:0] hist [0:31];
    reg  [5:0]  idx;
    reg         scan_r;                           // registered copy of (state == S_HIST)
    reg         idx_end_r;                        // (idx == 35), registered one clock early (rpt 01f2354: idx -> state CE 6 levels)
    always @(posedge clk) idx_end_r <= (idx == 6'd34);
    // registered idle-state conditions (rpt ee178279: state CE decode was 7 levels)
    reg         go_base_r, go_frm_r;
    always @(posedge clk) begin
        go_base_r <= base_req & mode_valid;
        go_frm_r  <= run & h_auto & ~(base_req & mode_valid) & frame_end;
    end
    wire        idle_ok = (state == S_IDLE) && !(base_req && mode_valid) && run && h_auto;
    // edge counting is a 3-stage pipeline (rpt 9822225: read-add-write in one
    // cycle was 9 logic levels): stage 1 read, stage 2 add, stage 3 write.
    // A second hit on the same bin within 2 clocks loses one count (harmless).
    reg  [4:0]  a5_r2, a5_r3;
    reg         ev2, ev3;
    reg  [19:0] hrd_r, hwd_r;
    wire [4:0]  h_ra = scan_r ? idx[4:0] : a5_r;
    wire [4:0]  h_wa = scan_r ? idx[4:0] : a5_r3;
    wire        h_we = scan_r ? ~idx[5] : ev3;   // scan clears bins 0..31
    wire [19:0] h_rd = hist[h_ra];
    wire [19:0] h_wd = scan_r ? 20'd0 : hwd_r;
    always @(posedge clk) begin
        hrd_r <= h_rd;   a5_r2 <= a5_r;   ev2 <= idle_ok & ev_acq;
        hwd_r <= hrd_r + 20'd1;  a5_r3 <= a5_r2;  ev3 <= ev2;
        if (h_we) hist[h_wa] <= h_wd;
    end

    reg [20:0] best, pair_r;
    reg [4:0]  bidx, cb_r;
    reg [19:0] rd_r, rd_prev, h0;
    reg        scan_ign, hist_ok_r;
    wire [43:0] dlt_w = {12'd0, cb_r, 27'd0} - ((cb_r >= 5'd16) ? 44'h1_0000_0000 : 44'd0);

    // ---- TRACK accumulators -------------------------------------------------------
    reg [19:0] nL, nR;
    reg        acc_clr;
    reg [31:0] SkL, SkR;
    reg signed [47:0] SeL, SeR;

    // second edge stage: the left/right decision is registered (rpt 6240c20: the
    // compare + 100-fanout enable + DSP input mux was the critical path)
    reg        ev_t2, left_q, ev_l, ev_r;
    reg [23:0] e24_q, e24_r2;
    reg [11:0] k_q, k_r2;
    wire [12:0] kcmp = {1'b0, k_r} - {1'b0, k_split_r};   // negative <=> k_r < k_split_r
    always @(posedge clk) begin
        left_q <= kcmp[12];    ev_t2  <= ev_trk;   e24_q <= e24_r;   k_q <= k_r;
        ev_l   <= ev_t2 &  left_q;
        ev_r   <= ev_t2 & ~left_q;
        e24_r2 <= e24_q;       k_r2   <= k_q;
    end

    // ---- divider ------------------------------------------------------------------
    reg         div_start;
    reg  [47:0] div_num;
    reg  [23:0] div_den;
    wire        div_busy, div_done;
    wire [47:0] div_quo;
    serdiv #(.WN(48), .WD(24)) u_div (
        .clk(clk), .rst(rst), .start(div_start), .num(div_num), .den(div_den),
        .busy(div_busy), .done(div_done), .quo(div_quo));

    // divider operands: the state machine only registers WHAT to divide (dsel, one hot) and a load flag;
    // operands and start follow one clock later.  Loading them straight from the state decode was too slow
    // (state -> CE of 72 flip-flops).  All sources hold their values during the solve.
    reg        ld = 1'b0;
    reg  [7:0] dsel = 8'd0;
    localparam [7:0] D_BASE = 8'h01, D_LNEG = 8'h02, D_LPOS = 8'h04, D_LK = 8'h08,
                     D_RNEG = 8'h10, D_RPOS = 8'h20, D_RK = 8'h40, D_SL = 8'h80;

    // ---- working registers --------------------------------------------------------
    reg [2:0]  step;
    reg        sgn_a;
    reg signed [25:0] eL, eR, s_r;
    reg signed [20:0] kLf, kRf;
    reg [2:0]  lock_cnt, bad_cnt;

    // Decision flags are registered (rpt 84dd6e3: kLf -> span -> span_ok -> FSM
    // enable was 11 levels).  They settle 4 clocks after kRf changes, so the
    // ISSUE state waits 3 extra steps (5,6,7) before step 4 uses them.
    reg have_l_r, have_r_r, span_ok_r, full_r;
    reg signed [20:0] span_r;
    always @(posedge clk) begin
        have_l_r  <= (nL >= MIN_EDGES);
        have_r_r  <= (nR >= MIN_EDGES);
        span_r    <= kRf - kLf;
        span_ok_r <= (span_r >= $signed({5'b0, n_pix, 6'b0}));
        full_r    <= have_l_r & have_r_r & span_ok_r;
    end
    wire have_l = have_l_r;
    wire have_r = have_r_r;
    wire signed [20:0] span = span_r;
    wire span_ok = span_ok_r;
    wire full    = full_r;

    reg signed [26:0] dif_r;                       // eR - eL (free running)
    always @(posedge clk) dif_r <= {eR[25], eR} - {eL[25], eL};
    // negations registered separately from the select (rpt fcff43d: negate+mux into div_num)
    reg [47:0] negL_r, negR_r;
    reg signed [25:0] sneg_r;
    reg signed [25:0] q_r, qneg_r;      // divider result and its negation, registered
    reg [26:0] dif_abs_r, dif_neg_r;
    always @(posedge clk) begin
        negL_r    <= -SeL;
        negR_r    <= -SeR;
        dif_neg_r <= -dif_r;
        dif_abs_r <= dif_r[26] ? dif_neg_r : dif_r;   // dif_r is stable for dozens of clocks
        q_r       <= $signed(div_quo[25:0]);
        qneg_r    <= -$signed(div_quo[25:0]);
        sneg_r    <= -s_r;
    end

    // ---- edge accumulators: own always block with a registered enable and a registered
    //      clear (rpt 0f0dd6b: nR counter behind the big FSM else-if chain was critical) ----
    reg ev_l2, ev_r2;
    reg [23:0] e24_r3;
    reg [11:0] k_r3;
    always @(posedge clk) begin
        ev_l2  <= ev_l & run & h_auto & (state == S_IDLE);
        ev_r2  <= ev_r & run & h_auto & (state == S_IDLE);
        e24_r3 <= e24_r2;
        k_r3   <= k_r2;
    end
    always @(posedge clk) begin
        if (rst || acc_clr) begin
            nL <= 20'd0; nR <= 20'd0; SkL <= 32'd0; SkR <= 32'd0;
            SeL <= 48'sd0; SeR <= 48'sd0;
        end else begin
            if (ev_l2) begin
                nL  <= nL + 1'b1;
                SkL <= SkL + k_r3;
                SeL <= SeL + {{24{e24_r3[23]}}, e24_r3};
            end
            if (ev_r2) begin
                nR  <= nR + 1'b1;
                SkR <= SkR + k_r3;
                SeR <= SeR + {{24{e24_r3[23]}}, e24_r3};
            end
        end
    end


    wire [31:0] inc_cur = inc_base + inc_trim;

    // runaway guard: the base value is N / line period, so the tracking correction is tiny.  Beyond base / 1024 (about 0.1 %) the loop has
    // settled at a wrong pixel clock (it averages to zero there and reports lock): start again from the base value.
    reg [31:0] trim_abs = 32'd0;
    reg        trim_bad = 1'b0;
    always @(posedge clk) begin
        trim_abs <= inc_trim[31] ? (32'd0 - inc_trim) : inc_trim;
        trim_bad <= trim_abs > {10'd0, inc_base[31:10]};
    end

    // ---- DSP multipliers: input regs -> multiply -> output regs (free running) ----
    reg signed [25:0] m_a;
    reg signed [20:0] m_b1;
    reg signed [33:0] m_b2;
    reg signed [46:0] prod1;
    reg signed [59:0] prod2;
    always @(posedge clk) begin
        m_a   <= s_r;
        m_b1  <= kLf;
        m_b2  <= {2'b00, inc_cur};
        prod1 <= m_a * m_b1;
        prod2 <= m_a * m_b2;
    end

    // ---- apply pipeline registers --------------------------------------------------
    reg               ap_valid, ap_full, ap_both;
    reg signed [47:0] x1, y1, a0_r, a0abs_r, a0neg_r, ph_d_r;
    reg signed [59:0] it_d_r;
    reg        [25:0] sabs_r;
    reg               good_r, badph_r;

    // threshold flags, free running (rpt d0b1cbb7: 48-bit compare into good_r was 7 levels);
    // a0abs_r / sabs_r are stable for several clocks before they are used in S_AP6.
    wire signed [47:0] eL_x = {{22{eL[25]}}, eL};
    wire signed [47:0] eR_x = {{22{eR[25]}}, eR};
    wire signed [47:0] p1s  = prod1 >>> 8;

    // rpt 2b2a89d5: eR -> 48-bit add -> x1 mux -> DSP input register was 8 levels.  eL / eR /
    // have_l / have_r / full are stable for >= 8 clocks before S_AP1, so the sum and the selected
    // x1 candidate are free-running registers, and x1 - y1 / x1 >>> 1 get their own wait state.
    reg signed [47:0] sumLR_r, x1_c_r, a0_sub_r, a0_half_r;
    always @(posedge clk) begin
        sumLR_r   <= eL_x + eR_x;
        x1_c_r    <= full ? eL_x : (have_l & have_r) ? sumLR_r : have_l ? eL_x : eR_x;
        a0_sub_r  <= x1 - y1;
        a0_half_r <= x1 >>> 1;
    end

    reg a_hi_nz_r, lt_lock_ph_r, ge_bad_ph_r, lt_lock_sl_r, ap7_r;
    always @(posedge clk) begin
        a_hi_nz_r    <= |a0abs_r[47:24];
        lt_lock_ph_r <= (a0abs_r[47:24] == 24'd0) && (a0abs_r[23:0] <  LOCK_PH);
        ge_bad_ph_r  <= (|a0abs_r[47:24])         || (a0abs_r[23:0] >= BAD_PH);
        lt_lock_sl_r <= (sabs_r < LOCK_SL);
        ap7_r        <= (state == S_AP7);
    end

    assign ph_start = h_auto ? ph : ph_man;
    assign inc      = inc_o;
    always @(posedge clk) inc_o <= inc_base + (h_auto ? inc_trim : trim_man);


    always @(posedge clk) begin
        ld        <= 1'b0;
        trim_clr  <= 1'b0;
        trim_upd  <= 1'b0;
        mv_d      <= mode_valid;
        acc_clr   <= 1'b0;
        if (rst) begin
            state <= S_IDLE; inc_base <= 32'd0;
            ph <= {BIAS12, 32'd0}; base_req <= 1'b0; run <= 1'b0;
            h_locked <= 1'b0; est_track <= 1'b0; q_phase <= 24'd0; q_slope <= 24'd0;
            lock_cnt <= 3'd0; bad_cnt <= 3'd0;
            step <= 3'd0; s_r <= 26'sd0; eL <= 26'sd0; eR <= 26'sd0;
            kLf <= 21'sd0; kRf <= 21'sd0; idx <= 6'd0; best <= 21'd0; bidx <= 5'd0;
            scan_ign <= 1'b0; ap_valid <= 1'b0; scan_r <= 1'b0;
        end else begin
            if (mode_valid & ~mv_d) base_req <= 1'b1;
            if (!mode_valid) begin
                run <= 1'b0; h_locked <= 1'b0; est_track <= 1'b0;
            end

            if (state == S_IDLE && trim_bad && mode_valid) base_req <= 1'b1;   // before the case: S_IDLE's own clear wins

            case (state)
            // ---------------------------------------------------------------
            S_IDLE: begin
                if (go_base_r) begin                 // go_base_r and go_frm_r are mutually exclusive
                    base_req  <= 1'b0;
                    dsel      <= D_BASE;                     // N * 2^36 / sum of 16 lines
                    ld        <= 1'b1;
                    state     <= S_BASE;
                end
                if (go_frm_r) begin
                    if (!est_track) begin
                        idx <= 6'd0; best <= 21'd0; bidx <= 5'd0;
                        scan_ign <= 1'b0; scan_r <= 1'b1; state <= S_HIST;
                    end else begin
                        step <= 3'd0; s_r <= 26'sd0; state <= S_PRE;
                    end
                end
            end
            // ---------------------------------------------------------------
            S_BASE: if (div_done) begin
                inc_base  <= div_quo[31:0];
                trim_clr  <= 1'b1;
                ph        <= {BIAS12, 32'd0};
                est_track <= 1'b0; h_locked <= 1'b0;
                lock_cnt  <= 3'd0; bad_cnt <= 3'd0;
                acc_clr <= 1'b1;
                idx <= 6'd0; best <= 21'd0; bidx <= 5'd0;
                scan_ign <= 1'b1;                            // scan only clears the RAM
                scan_r   <= 1'b1;
                state    <= S_HIST;
            end
            // ---------------------------------------------------------------
            // histogram scan: cycle c reads bin c (and clears it); rd_r holds
            // v[c-1], rd_prev v[c-2]; pair_r (bin c-3 when compared) is a
            // registered sum; bin 31 pairs with bin 0 (saved in h0).
            S_HIST: begin
                rd_r    <= (idx == 6'd32) ? h0 : h_rd;
                rd_prev <= rd_r;
                if (idx == 6'd0) h0 <= h_rd;
                pair_r  <= {1'b0, rd_prev} + {1'b0, rd_r};
                if (idx >= 6'd3 && idx <= 6'd34 && pair_r > best) begin
                    best <= pair_r;
                    bidx <= idx[4:0] - 5'd3;
                end
                idx <= idx + 1'b1;
                if (idx_end_r) begin scan_r <= 1'b0; state <= S_HIST2; end
            end
            S_HIST2: begin
                cb_r      <= bidx + 5'd1;                    // edge phase = cb/32 px
                hist_ok_r <= (best >= MIN_ACQ);
                state     <= S_HIST3;
            end
            S_HIST3: begin
                if (scan_ign) begin
                    run <= mode_valid; scan_ign <= 1'b0;
                end else if (hist_ok_r && !probe) begin
                    ph <= ph - dlt_w;
                    if (cb_r == 5'd0 || cb_r == 5'd1 || cb_r == 5'd31) begin
                        est_track <= 1'b1; lock_cnt <= 3'd0; bad_cnt <= 3'd0;
                    end
                end
                state <= S_IDLE;
            end
            // ---------------------------------------------------------------
            S_PRE:  state <= S_PRE2;                          // accumulators drain, negL_r / negR_r settle
            S_PRE2: state <= S_ISSUE;
            S_ISSUE: begin
                case (step)
                3'd0: if (have_l) begin
                          sgn_a <= SeL[47];
                          dsel <= SeL[47] ? D_LNEG : D_LPOS;
                          ld <= 1'b1; state <= S_WAIT;
                      end else step <= 3'd2;
                3'd1: begin
                          dsel <= D_LK;
                          ld <= 1'b1; state <= S_WAIT;
                      end
                3'd2: if (have_r) begin
                          sgn_a <= SeR[47];
                          dsel <= SeR[47] ? D_RNEG : D_RPOS;
                          ld <= 1'b1; state <= S_WAIT;
                      end else step <= 3'd4;
                3'd3: begin
                          dsel <= D_RK;
                          ld <= 1'b1; state <= S_WAIT;
                      end
                3'd4: if (full) begin
                          sgn_a <= dif_r[26];
                          dsel <= D_SL;
                          ld <= 1'b1; state <= S_WAIT;
                      end else begin
                          s_r <= 26'sd0; state <= S_MUL;
                      end
                3'd5: step <= 3'd6;                  // wait for span / full flags
                3'd6: step <= 3'd7;
                3'd7: step <= 3'd4;
                default: state <= S_MUL;
                endcase
            end
            S_WAIT: if (div_done) state <= S_WQ;
            S_WQ: begin
                case (step)
                3'd0: begin eL  <= sgn_a ? qneg_r : q_r; step <= 3'd1; state <= S_ISSUE; end
                3'd1: begin kLf <= $signed({1'b0, div_quo[19:0]}) - $signed({BIAS12, 8'd0}); step <= 3'd2; state <= S_ISSUE; end
                3'd2: begin eR  <= sgn_a ? qneg_r : q_r; step <= 3'd3; state <= S_ISSUE; end
                3'd3: begin kRf <= $signed({1'b0, div_quo[19:0]}) - $signed({BIAS12, 8'd0}); step <= 3'd5; state <= S_ISSUE; end
                3'd4: begin s_r <= sgn_a ? qneg_r : q_r; state <= S_MUL; end
                default: state <= S_MUL;
                endcase
            end
            // ---------------------------------------------------------------
            S_MUL:  state <= S_MUL2;        // m_a, m_b1, m_b2 load
            S_MUL2: state <= S_MUL3;        // prod1, prod2 load
            S_MUL3: state <= S_AP1;         // products valid
            S_AP1: begin
                ap_valid <= have_l | have_r;
                ap_full  <= full;
                ap_both  <= have_l & have_r;
                x1 <= x1_c_r;
                y1 <= full ? p1s : 48'sd0;
                state <= S_AP1B;
            end
            S_AP1B: state <= S_AP2;                          // a0_sub_r / a0_half_r settle
            S_AP2: begin
                a0_r  <= ap_full ? a0_sub_r : ap_both ? a0_half_r : x1;
                state <= S_AP3;
            end
            S_AP3: begin
                a0neg_r <= -a0_r;
                sabs_r  <= s_r[25] ? sneg_r : s_r;           // sneg_r free-running, s_r stable since S_WQ
                ph_d_r  <= a0_r <<< 7;                       // gain 1/2, 2^-24 -> 2^-32
                it_d_r  <= prod2 >>> 25;                     // gain 1/2, s in 2^-24
                state   <= S_AP4;
            end
            S_AP4: begin
                a0abs_r <= a0_r[47] ? a0neg_r : a0_r;
                if (ap_valid) begin
                    ph       <= ph - ph_d_r[43:0];           // modulo 2^44 by design
                    trim_upd <= 1'b1;
                end
                state <= S_AP5;
            end
            S_AP5: state <= S_AP6;                           // threshold flags settle (free-running regs)
            S_AP6: begin
                if (ap_valid) begin
                    good_r   <= lt_lock_ph_r & lt_lock_sl_r;
                    badph_r  <= ge_bad_ph_r;
                    q_phase  <= a_hi_nz_r ? 24'hFFFFFF : a0abs_r[23:0];
                    q_slope  <= (|sabs_r[25:24]) ? 24'hFFFFFF : sabs_r[23:0];
                end
                state <= S_AP7;
            end
            S_AP7: begin
                acc_clr <= 1'b1;
                state <= S_IDLE;
            end
            default: state <= S_IDLE;
            endcase

            // lock tracking: own enable (ap7_r) instead of a decode of the big state register
            if (ap7_r && ap_valid) begin
                lock_cnt <= good_r ? (lock_cnt == 3'd7 ? lock_cnt : lock_cnt + 1'b1) : 3'd0;
                h_locked <= good_r && (lock_cnt >= 3'd2);
                if (badph_r) begin
                    if (bad_cnt >= 3'd2) begin
                        est_track <= 1'b0; h_locked <= 1'b0; bad_cnt <= 3'd0; lock_cnt <= 3'd0;
                    end else bad_cnt <= bad_cnt + 1'b1;
                end else bad_cnt <= 3'd0;
            end
        end
    end

    always @(posedge clk) begin
        div_start <= ld & ~rst;
        if (ld) begin
            div_num <= ({48{dsel[0]}} & {2'b00, n_pix, 36'd0}) | ({48{dsel[1]}} & negL_r) |
                       ({48{dsel[2]}} & SeL)                  | ({48{dsel[3]}} & {8'd0, SkL, 8'd0}) |
                       ({48{dsel[4]}} & negR_r)               | ({48{dsel[5]}} & SeR) |
                       ({48{dsel[6]}} & {8'd0, SkR, 8'd0})    | ({48{dsel[7]}} & {13'd0, dif_abs_r, 8'd0});
            div_den <= ({24{dsel[0]}} & t16)                  | ({24{|dsel[3:1]}} & {4'd0, nL}) |
                       ({24{|dsel[6:4]}} & {4'd0, nR})        | ({24{dsel[7]}} & {4'd0, span[19:0]});
        end
    end

    always @(posedge clk) begin
        if (rst || trim_clr) inc_trim <= 32'sd0;
        else if (trim_upd)   inc_trim <= inc_trim - it_d_r[31:0];      // it_d_r is stable until the next solve
    end
endmodule
