// top.v - Tang Nano 20K top level: capture front end + HDMI debug screen (bring-up version).
//
//   clk27 (pin 4) -> rPLL: CLKOUT = 371.25 MHz (= 5 x 74.25 MHz) -> clk_tmds
//                           CLKOUTD3 = CLKOUT/3 = 123.75 MHz        -> clk_cap (CLKOUTD 185.625 MHz did not close timing)
//   clk_pix = clk_tmds / 5 (CLKDIV) = 74.25 MHz, 1280x720p60
//
//   Capture domain (clk_cap) collects debug values; they are snapshotted every ~90 ms and passed
//   to the pixel domain with a toggle handshake (values are static while being sampled).
//   The HDMI output shows them as text plus colour bars (dbg_overlay).
//
//   LEDs (active low): led[2:0] mode_id, led[3] mode_valid, led[4] h_locked, led[5] activity
`timescale 1ns/1ps
module top #(
    parameter CAP_HZ = 123750000, // capture clock = CLKOUTD3
    parameter DIAG = 0          // 0 = capture status LEDs (default), 1 = bring-up LEDs (clock / PLL health)
)(
    input  wire       clk27,
    input  wire [7:0] in_raw,
    input  wire       btn1, btn2,        // on-board buttons S1 / S2 (capture window position)
    output wire [5:0] led,
    // on board SPI flash (profiles)
    output wire       mspi_clk, mspi_cs, mspi_do,
    input  wire       mspi_di,
    output wire       tmds_clk_p, tmds_clk_n,
    output wire [2:0] tmds_d_p,   tmds_d_n,
    // embedded SDRAM of the GW2AR-18 (32 bit SDR, 64 Mbit); port names as used by the Gowin tools, no pin constraints needed
    output wire        O_sdram_clk, O_sdram_cke, O_sdram_cs_n, O_sdram_ras_n, O_sdram_cas_n, O_sdram_wen_n,
    output wire [3:0]  O_sdram_dqm,
    output wire [10:0] O_sdram_addr,
    output wire [1:0]  O_sdram_ba,
    inout  wire [31:0] IO_sdram_dq
);
    wire clk_tmds, clk_cap, pll_lock;

    rPLL #(
        .FCLKIN("27"), .DEVICE("GW2AR-18C"),
        .DYN_IDIV_SEL("false"), .IDIV_SEL(3),
        .DYN_FBDIV_SEL("false"), .FBDIV_SEL(54),
        .DYN_ODIV_SEL("false"), .ODIV_SEL(2),
        .PSDA_SEL("0000"), .DYN_DA_EN("true"), .DUTYDA_SEL("1000"),
        .CLKOUT_FT_DIR(1'b1), .CLKOUTP_FT_DIR(1'b1),
        .CLKOUT_DLY_STEP(0), .CLKOUTP_DLY_STEP(0),
        .CLKFB_SEL("internal"),
        .CLKOUT_BYPASS("false"), .CLKOUTP_BYPASS("false"), .CLKOUTD_BYPASS("false"),
        .DYN_SDIV_SEL(2), .CLKOUTD_SRC("CLKOUT"), .CLKOUTD3_SRC("CLKOUT")
    ) u_pll (
        .CLKOUT(clk_tmds), .LOCK(pll_lock), .CLKOUTP(), .CLKOUTD(), .CLKOUTD3(clk_cap),
        .RESET(1'b0), .RESET_P(1'b0), .CLKIN(clk27), .CLKFB(1'b0),
        .FBDSEL(6'b0), .IDSEL(6'b0), .ODSEL(6'b0),
        .PSDA(4'b0), .DUTYDA(4'b0), .FDLY(4'b0));

    // pixel clock: 371.25 / 5 = 74.25 MHz
    wire clk_pix;
    CLKDIV #(.DIV_MODE("5"), .GSREN("false")) u_clkdiv
        (.HCLKIN(clk_tmds), .RESETN(pll_lock), .CALIB(1'b0), .CLKOUT(clk_pix));

    // ---------------- capture domain reset ----------------
    reg [8:0] rst_cnt = 9'd0;
    reg       rst     = 1'b1;
    always @(posedge clk_cap or negedge pll_lock) begin
        if (!pll_lock) begin
            rst_cnt <= 9'd0; rst <= 1'b1;
        end else if (!rst_cnt[8]) begin
            rst_cnt <= rst_cnt + 1'b1;
        end else begin
            rst <= 1'b0;
        end
    end

    // ---------------- capture front end ----------------
    wire [5:0]  px_data;
    wire        px_valid, h_locked, mode_valid, est_track, hs_pol, vs_pol, sync_ok;
    wire        frame_start;
    wire [11:0] px_k;
    wire [9:0]  px_y, lines_last;
    wire [2:0]  mode_id;
    wire [23:0] t_line, n_ref;                       // line period and the one the N offset of the mode was set at
    wire [7:0]  n_corr, n_app;                       // N correction for the line period (n_scale), offset in use
    wire        na_moved;
    wire [23:0] t16, q_phase, q_slope;
    wire [31:0] dbg_inc;
    wire [43:0] dbg_ph;
    wire [23:0] vs_hi, vs_lo;
    wire [13:0] vs_ph_min, vs_ph_max;
    wire [15:0] chg_cnt;
    wire        man_en;                              // menu: forced mode (win_ctl)
    wire [2:0]  man_mode, msel;
    wire [7:0]  n_off;                               // menu: N offset of the current mode
    wire [9:0]  n_eff;                               // N used by the estimator

    ttl_front #(.CAP_CLK_HZ(CAP_HZ)) u_front (
        .clk(clk_cap), .rst(rst), .in_raw(in_raw),
        .man_mode_en(man_en), .man_mode(man_mode),
        .h_auto(1'b1), .probe(na_run), .ps_clr(na_clr), .ps_sx(ps_sx), .ps_sy(ps_sy), .ps_n(ps_n), .ph_man(44'd0), .trim_man(32'd0),
        .px_data(px_data), .px_valid(px_valid), .px_k(px_k), .px_y(px_y),
        .line_start(), .frame_start(frame_start),
        .mode_id(mode_id), .mode_valid(mode_valid), .h_locked(h_locked),
        .est_track(est_track), .hs_pol(hs_pol), .vs_pol(vs_pol), .sync_ok(sync_ok),
        .t16(t16), .t_line(t_line), .lines_last(lines_last), .q_phase(q_phase), .q_slope(q_slope),
        .dbg_inc(dbg_inc), .dbg_ph(dbg_ph),
        .vs_hi(vs_hi), .vs_lo(vs_lo), .n_off(n_app), .n_eff(n_eff),
        .vs_ph_min(vs_ph_min), .vs_ph_max(vs_ph_max), .chg_cnt(chg_cnt));

    reg act;
    always @(posedge clk_cap) if (px_valid) act <= ^{px_data, px_k[3:0], px_y[3:0]};

    // ---------------- capture window and menu (the frame store itself is in the SDRAM, sd_fb) ----------------
    wire [11:0] win_x0;
    wire [9:0]  win_y0;
    wire [3:0]  win_page;
    wire [2:0]  win_pre;
    wire        y_bottom;                            // menu page 6: vertical anchor BOTTOM (win_ctl)
    wire [9:0]  y0_eff, lines_st;                    // capture window start after the anchor (y_anchor), debounced line count
    // N AUTO (menu page 10): searches the N offset of the current mode (n_auto.v), result goes into the N offset of the mode (win_ctl)
    wire        na_start, na_run, na_done, na_clr;
    wire [7:0]  na_off, na_best, na_shown;
    wire [2:0]  na_state, na_mode;
    wire [15:0] na_q_best, na_q_cur;
    wire signed [31:0] ps_sx, ps_sy;
    wire [31:0] ps_n;
    wire [11:0] win_x0_eff;
    wire [15:0] shim_hist;
    wire [4:0]  shim_cnt;
    // profiles (menu pages 11..13)
    wire        pf_load, pf_save, pf_del;
    wire [3:0]  pf_slot;
    wire [5:0]  pf_ld;
    wire [31:0] pf_w1, pf_w2, pf_w3, pf_w4, pf_w5, pf_w6, pf_data, pf_stat;
    wire [15:0] pf_used;
    wire        pf_boot, pf_nodata, fl_loaded, fl_we, fl_req, fl_ack, fl_dirty, fl_dirty_ack;
    wire [3:0]  pf_boot_slot, fl_state;
    wire [7:0]  fl_idx;
    wire [31:0] fl_wdata, fl_rdata;
    wire [23:0] fl_id;
    pf_flash u_flash (.clk(clk_cap), .rst(rst), .ld_we(fl_we), .rd_req(fl_req), .rd_ack(fl_ack), .rd_data(fl_rdata), .idx(fl_idx),
        .ld_data(fl_wdata), .loaded(fl_loaded), .dirty(fl_dirty), .dirty_ack(fl_dirty_ack), .state(fl_state), .jedec(fl_id),
        .sck(mspi_clk), .cs_n(mspi_cs), .mosi(mspi_do), .miso(mspi_di));
    wire        nm_we;
    wire [4:0]  nm_addr;
    wire [7:0]  nm_data;
    profile u_prof (.nm_cur(pf_stat[3:0]), .nm_tgt(pf_stat[11:8]), .nm_we(nm_we), .nm_addr(nm_addr), .nm_data(nm_data),
        .clk(clk_cap), .rst(rst), .boot(pf_boot), .boot_slot(pf_boot_slot), .no_data(pf_nodata), .fl_loaded(fl_loaded),
        .fl_we(fl_we), .fl_req(fl_req), .fl_ack(fl_ack), .fl_idx(fl_idx), .fl_wdata(fl_wdata), .fl_rdata(fl_rdata), .dirty(fl_dirty),
        .dirty_ack(fl_dirty_ack), .load(pf_load), .save(pf_save), .del(pf_del), .slot(pf_slot),
        .w1(pf_w1), .w2(pf_w2), .w3(pf_w3), .w4(pf_w4), .w5(pf_w5), .w6(pf_w6), .ld_en(pf_ld), .ld_data(pf_data), .used(pf_used));
    n_scale u_nsc (.clk(clk_cap), .t(t_line), .ref_t(n_ref), .noff(n_off), .nbase(mode_id == 3'd2 ? 10'd744 : 10'd912), .corr(n_corr));
    win_ctl u_win (.clk(clk_cap), .btn1(btn1), .btn2(btn2), .mode_id(mode_id), .x0(win_x0), .x0_eff(win_x0_eff), .y0(win_y0), .y_bottom(y_bottom),
        .page(win_page), .pre(win_pre), .msel(msel), .man_en(man_en), .man_mode(man_mode), .n_off(n_off),
        .na_start(na_start), .na_run(na_run), .na_off(na_off), .na_done(na_done), .na_best(na_best), .na_mode(na_mode),
        .pf_load(pf_load), .pf_save(pf_save), .pf_del(pf_del), .pf_slot(pf_slot), .pf_w1(pf_w1), .pf_w2(pf_w2), .pf_w3(pf_w3), .pf_w4(pf_w4), .pf_w5(pf_w5), .pf_w6(pf_w6), .t_line(t_line), .n_corr(n_corr), .n_ref(n_ref), .n_app(n_app), .na_moved(na_moved),
        .pf_ld(pf_ld), .pf_data(pf_data), .pf_used(pf_used), .pf_boot(pf_boot), .pf_boot_slot(pf_boot_slot), .pf_stat(pf_stat));
    n_auto u_na (.clk(clk_cap), .rst(rst), .start(na_start), .frame(frame_start),
        .mode_valid(mode_valid && !na_moved),                  // a change of the line period stops the search
        .mode_id(mode_id),
        .ps_sx(ps_sx), .ps_sy(ps_sy), .ps_n(ps_n), .ps_clr(na_clr),
        .run(na_run), .off(na_off), .done_ok(na_done), .best(na_best), .state(na_state), .mode_at(na_mode),
        .q_best(na_q_best), .q_cur(na_q_cur), .shown(na_shown));
    shim_meter u_shim (.clk(clk_cap), .rst(rst), .px_valid(px_valid), .px_data(px_data), .frame_start(frame_start), .hist(shim_hist), .cnt(shim_cnt));
    y_anchor u_yan (.clk(clk_cap), .frame_start(frame_start), .lines_last(lines_last), .mode_id(mode_id), .bottom(y_bottom), .y0(win_y0), .y0_eff(y0_eff), .lines_st(lines_st));
    // ---------------- SDRAM: controller + self-test (step 1 of the SDRAM frame buffer, result on the debug screen) ----------------
    wire        sd_init_go, sd_cfg_cl, sd_cfg_sel, sd_req, sd_we, sd_busy, sd_rvalid, sd_init_done, sd_done, sd_ready, sd_dq_oe;
    wire        t_req, t_we, a_req, a_we;
    wire [17:0]  sd_addr, t_addr, a_addr;
    wire [255:0] sd_wdata, sd_rdata, t_wdata, a_wdata;
    wire [31:0]  sd_dq_o, sd_wr_clks, sd_rd_clks;
    wire [1:0]  sd_combo;
    wire [3:0]  sd_pass, sd_tmo;
    wire [255:0] sd_res;
    sdram_test u_sdt (.clk(clk_cap), .rst(rst), .init_go(sd_init_go), .cfg_cl(sd_cfg_cl), .cfg_sel(sd_cfg_sel), .req(t_req), .we(t_we),
        .addr(t_addr), .wdata(t_wdata), .busy(sd_busy), .rvalid(sd_rvalid), .init_done(sd_init_done), .rdata(sd_rdata),
        .done(sd_done), .ready(sd_ready), .combo(sd_combo), .pass(sd_pass), .tmo(sd_tmo), .res(sd_res), .wr_clks(sd_wr_clks), .rd_clks(sd_rd_clks));
    // after the self-test (ready) the frame store arbiter owns the controller
    wire [1:0]  fb_wr_f, fb_latest, disp_c;
    wire [31:0] fb_wr_bursts, fb_wr_frames, fb_rd_bursts, fb_rd_lines;
    wire [15:0] fb_n_ovf, fb_n_late;
    wire [63:0] px_seen;
    wire        ega_flag;
    px_stat u_pxs (.clk(clk_cap), .rst(rst), .px_valid(px_valid), .px_data(px_data), .frame_start(frame_start), .seen(px_seen), .ega_flag(ega_flag));
    assign sd_req   = sd_ready ? a_req   : t_req;
    assign sd_we    = sd_ready ? a_we    : t_we;
    assign sd_addr  = sd_ready ? a_addr  : t_addr;
    assign sd_wdata = sd_ready ? a_wdata : t_wdata;
    sdram_ctrl u_sd (.clk(clk_cap), .rst(rst), .init_go(sd_init_go), .cfg_cl(sd_cfg_cl), .cfg_sel(sd_cfg_sel), .req(sd_req), .we(sd_we),
        .addr(sd_addr), .wdata(sd_wdata), .busy(sd_busy), .rvalid(sd_rvalid), .rdata(sd_rdata), .init_done(sd_init_done),
        .sd_clk(O_sdram_clk), .sd_rise(), .sd_cke(O_sdram_cke), .sd_cs_n(O_sdram_cs_n), .sd_ras_n(O_sdram_ras_n),
        .sd_cas_n(O_sdram_cas_n), .sd_we_n(O_sdram_wen_n), .sd_dqm(O_sdram_dqm), .sd_a(O_sdram_addr), .sd_ba(O_sdram_ba),
        .dq_o(sd_dq_o), .dq_oe(sd_dq_oe), .dq_i(IO_sdram_dq));
    assign IO_sdram_dq = sd_dq_oe ? sd_dq_o : 32'bz;

    // ---------------- debug counters (capture domain) ----------------
    reg [7:0]  in_q, in_prev, in_chg;       // live sample + "has ever toggled" mask
    always @(posedge clk_cap) begin
        in_q    <= in_raw;
        in_prev <= in_q;
        if (rst) in_chg <= 8'd0;
        else     in_chg <= in_chg | (in_q ^ in_prev);
    end

    wire [31:0] hfreq_w, vfreq_w;                        // sync frequencies as BCD digits for the debug screen
    freq_meter #(.CAP_HZ(CAP_HZ)) u_freq (.clk(clk_cap), .rst(rst), .sync_ok(sync_ok), .hs_pol(hs_pol), .vs_pol(vs_pol),
        .t16(t16), .vs_hi(vs_hi), .vs_lo(vs_lo), .h_word(hfreq_w), .v_word(vfreq_w));

    // snapshot every 2^24 clocks (~90 ms), toggle 16 clocks later
    // (rpt a00fb569: 24-bit equality compares were 6 levels; use the counter carry out + a delay line)
    reg [23:0] snap_cnt = 24'd0;
    reg        snap_tgl = 1'b0;
    reg        snap_hit = 1'b0;
    reg [15:0] snap_dly = 16'd0;
    wire [24:0] snap_nxt = {1'b0, snap_cnt} + 25'd1;
    localparam NR = 29;                            // debug text rows
    reg [NR*32-1:0] dbg_cap;
    always @(posedge clk_cap) begin
        snap_cnt <= snap_nxt[23:0];
        snap_hit <= snap_nxt[24];                   // high in the cycle where snap_cnt == 0
        snap_dly <= {snap_dly[14:0], snap_hit};
        if (snap_hit) begin
            dbg_cap <= {
                {(pf_nodata && fl_state == 4'd1) ? 4'd2 : fl_state, 4'd0, fl_id},   // row 28 FLASH: state digit, JEDEC id
                {11'd0, shim_cnt, shim_hist},                                   // row 27 SHIMMER 16F: [20:16] changed frames of the last 16, [15:0] history
                {16'd0, fb_n_late},                                             // row 26 FB RD LATE (line fetch triggers that arrived while busy)
                {16'd0, fb_n_ovf},                                              // row 25 FB WR OVFL (bursts lost: writer too slow)
                {19'd0, ega_flag, 3'd0, sd_ready, 2'd0, disp_c, fb_latest, fb_wr_f},// row 24 FB STATE: [1:0] write, [3:2] latest, [5:4] shown, [8] SDRAM ready, [12] EGA card
                {18'd0, sd_tmo, sd_pass, 2'd0, sd_combo, sd_init_done, sd_done},// row 23 RAM STATUS: [0] test done, [1] init done, [3:2] combo, [9:6] pass, [13:10] timeout
                {22'd0, lines_st},                                              // row 22 LINES STABLE (line count that moves the window, 4 identical frames)
                {22'd0, y0_eff},                                                // row 21 Y0 EFF (capture window start in lines after the anchor)
                px_seen[31:0],                                                  // row 20 PX SEEN LO (values 0..31)
                px_seen[63:32],                                                 // row 19 PX SEEN HI (bit v = 6 bit pixel value v occurred in the last frame, values 32..63)
                {16'd0, chg_cnt},                                               // row 18 FRM LINE CHG (frames whose line count changed)
                {8'd0, q_slope},                                                // row 17 QSLOPE
                {8'd0, q_phase},                                                // row 16 QPHASE
                dbg_inc,                                                        // row 15 INC
                {22'd0, n_eff},                                                 // row 14 N PIX (pixels per line used by the estimator)
                {16'd0, 5'd0, mode_id, 2'b0, h_locked, est_track, mode_valid, vs_pol, hs_pol, sync_ok},// row 13 STATUS
                {16'd0, in_chg, in_q},                                          // row 12 INRAW
                {22'd0, lines_last},                                            // row 11 LINES
                vfreq_w,                                                        // row 10 V FREQ HZ  (text: sign + Hz)
                hfreq_w,                                                        // row 9 H FREQ KHZ (text: sign + kHz, freq_meter)
                pf_stat,                                                        // row 8 PROFILE / SAVE / DELETE (text, win_ctl)
                {31'd0, y_bottom},                                              // row 7 Y ANCHOR (text TOP / BOTTOM)
                {21'd0, na_state, na_shown},                                    // row 6 N AUTO (text: state + hex offset)
                {15'd0, n_app != n_off, n_app, n_off},                  // row 5 N OFFSET (text: 2 hex digits, 'set > in use' when rescaled)
                {29'd0, win_pre},                                               // row 4 SCALE preset
                {29'd0, msel},                                                  // row 3 MODE SELECT (text: AUTO, MDA, CGA/EGA, EGA2, HERCULES)
                {28'd0, mode_valid, mode_id},                                   // row 2 DETECTED (text)
                {22'd0, win_y0},                                                // row 1 Y0
                {20'd0, win_x0}                                                 // row 0 X0
            };
        end
        if (snap_dly[15]) snap_tgl <= ~snap_tgl;     // 16 clocks after the snapshot
    end

    // ---------------- pixel domain ----------------
    reg [2:0] prst = 3'b111;                 // reset release synchronous to clk_pix
    always @(posedge clk_pix or negedge pll_lock)
        if (!pll_lock) prst <= 3'b111; else prst <= {prst[1:0], 1'b0};
    wire rst_pix = prst[2];

    // ---- bring-up diagnostics (DIAG = 1), LEDs are active low ----
    //   led0 blinks (~0.6 s)  : 27 MHz input clock alive (needs no PLL)
    //   led1 on               : PLL locked
    //   led2 blinks           : clk_pix (74.25 MHz, CLKDIV) running
    //   led3 blinks           : clk_cap (123.75 MHz) running
    //   led4 on               : pixel-domain reset released (HDMI timing running)
    //   led5 on               : HSYNC or VSYNC input has toggled since reset
    reg [24:0] hb27 = 25'd0;
    always @(posedge clk27) hb27 <= hb27 + 1'b1;
    reg [26:0] hb_pix = 27'd0;
    always @(posedge clk_pix) hb_pix <= hb_pix + 1'b1;
    reg [26:0] hb_cap = 27'd0;
    always @(posedge clk_cap) hb_cap <= hb_cap + 1'b1;
    wire [5:0] led_diag = {in_chg[7] | in_chg[6], ~rst_pix, hb_cap[26], hb_pix[26], pll_lock, hb27[24]};
    wire [5:0] led_norm = {act, h_locked, mode_valid, mode_id};
    assign led = (DIAG != 0) ? ~led_diag : ~led_norm;

    reg [2:0] tgl_s;
    reg [NR*32-1:0] dbg_pix = {NR*32{1'b0}};
    // menu / mode state into the pixel domain (quasi static): [10] monochrome decode (MDA / Hercules), [9] show, [8:5] page, [4:2] preset, [1] SDRAM ready (black picture until then), [0] 6 bit EGA colour decode (EGA2, or CGA/EGA mode with an EGA card driving pins 2 / 7)
    reg [10:0] ctl_a = 11'd0, ctl_b = 11'd0;
    always @(posedge clk_pix) begin ctl_a <= {mode_valid && (mode_id == 3'd3 || mode_id == 3'd4), win_page != 4'd0, win_page, win_pre, sd_ready, mode_valid && (mode_id == 3'd2 || (mode_id == 3'd1 && ega_flag))}; ctl_b <= ctl_a; end
    always @(posedge clk_pix) begin
        tgl_s <= {tgl_s[1:0], snap_tgl};
        if (tgl_s[2] ^ tgl_s[1]) dbg_pix <= dbg_cap;
    end

    wire        t_de, t_hs, t_vs;
    wire [10:0] t_x;
    wire [9:0]  t_y;
    video_timing u_vt (.clk(clk_pix), .rst(rst_pix),
        .de(t_de), .hs(t_hs), .vs(t_vs), .x(t_x), .y(t_y));

    wire [7:0] o_r, o_g, o_b;
    wire       o_de, o_hs, o_vs;
    wire [9:0]  img_col;
    wire [8:0]  row_next;
    // ---------------- SDRAM frame store (sd_fb): writer, line fetch, line buffer, pixel domain trigger ----------------
    wire [7:0] lb_pix;
    sd_fb u_sdfb (.clk_cap(clk_cap), .rst(rst), .en(sd_ready), .mode_id(mode_id), .clr_busy(),
        .px_valid(px_valid), .px_data(px_data), .px_k(px_k), .px_y(px_y), .x0(win_x0_eff), .y0(y0_eff), .frame_start(frame_start),
        .lines(lines_st),
        .a_req(a_req), .a_we(a_we), .a_addr(a_addr), .a_wdata(a_wdata), .busy(sd_busy), .rvalid(sd_rvalid), .rdata(sd_rdata),
        .clk_pix(clk_pix), .t_x(t_x), .t_y(t_y), .row_next(row_next), .img_col(img_col), .pix(lb_pix),
        .wr_f(fb_wr_f), .latest(fb_latest), .disp_c(disp_c), .n_wr_bursts(fb_wr_bursts), .n_wr_frames(fb_wr_frames),
        .n_wr_ovf(fb_n_ovf), .n_rd_bursts(fb_rd_bursts), .n_rd_lines(fb_rd_lines), .n_rd_late(fb_n_late));
    wire [5:0]  img_data;                        // raw 6 bit pixel from the line buffer
    assign img_data = lb_pix[5:0];

    dbg_overlay #(.NROWS(NR)) u_ovl (
        .show(ctl_b[9]), .page(ctl_b[8:5]), .pre(ctl_b[4:2]), .ega_dec(ctl_b[0]), .mono_dec(ctl_b[10]), .no_img(~ctl_b[1]),
        .clk(clk_pix), .de_i(t_de), .hs_i(t_hs), .vs_i(t_vs), .x_i(t_x), .y_i(t_y),
        .dbg(dbg_pix), .nm_clk(clk_cap), .nm_we(nm_we), .nm_addr(nm_addr), .nm_data(nm_data), .img_col(img_col), .row_next(row_next), .img_data(img_data), .r(o_r), .g(o_g), .b(o_b), .de(o_de), .hs(o_hs), .vs(o_vs));

    hdmi_tx u_hdmi (
        .clk_pix(clk_pix), .clk_x5(clk_tmds), .rst(rst_pix),
        .r(o_r), .g(o_g), .b(o_b), .hs(o_hs), .vs(o_vs), .de(o_de),
        .tmds_clk_p(tmds_clk_p), .tmds_clk_n(tmds_clk_n),
        .tmds_d_p(tmds_d_p), .tmds_d_n(tmds_d_n));
endmodule
