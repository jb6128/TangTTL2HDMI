// mode_detect.v - line-period measurement and video-mode classification.
//
// Mode IDs: 0 none, 1 CGA / EGA-200 (RGBI), 2 EGA-350 (rgbRGB),
//           3 MDA (all monochrome text: MDA 54.25 us, OAK OTI037 54.5 us, Hercules text 55.1 us, ATI Wonder mono state 56.97 us = one wide window 54.11 .. 57.35 us; N from the table 882, N AUTO finds the real one),
//           4 Hercules graphics (864 dots, 54.0 us, narrow window just below the text window).
// Polarity is NOT used (MDA and EGA-350 share H+/V-); detection is by line
// period (averaged over 16 lines) and lines per frame.  A mode is declared
// valid after it was seen on 4 consecutive frames, and dropped on any
// mismatch or loss of sync.
`timescale 1ns/1ps
module mode_detect #(
    parameter CAP_CLK_HZ = 185625000,
    parameter T_TXT_LO_X1E8 = 5411,  // mono text window lower end in 10 ns units (5411 = 54.11 us) ...
    parameter T_TXT_HI_X1E8 = 5735,  // ... upper end (5735 = 57.35 us): MDA 54.25, OAK OTI037 54.50, Hercules text 55.10, ATI Wonder in its mono state 56.97 us (369 lines) all fall inside
    parameter TOL_SHIFT_G = 9,       // Hercules graphics window = +-T/2^TOL_SHIFT_G (0.195 %) = 53.9 .. 54.1 us, directly below the text window (no overlap)
    parameter TOL_SHIFT_W = 5,       // CGA / EGA1 / EGA2 window = +-T/32 (3.1 %): cards differ in line total and dot clock (ATI Wonder 800+: EGA2 line 0.69 % long)
    parameter LINE_TOL   = 8,        // allowed deviation of lines per frame (ATI EGA2 BIOS screen: 366 instead of 364)
    parameter LINE_TOL2  = 40        // EGA2 only: the ATI shows 398 lines (about 54 Hz) in the Lemmings menu with the same line period
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        hs_rise,
    input  wire        frame_start,
    input  wire [9:0]  lines_last,
    input  wire        sync_ok,
    input  wire        man_en,       // 1 = mode forced from OSD
    input  wire [2:0]  man_mode,
    output reg  [2:0]  mode_id,
    output reg         mode_valid,
    output reg  [9:0]  n_pix,        // pixel clocks per line for this mode
    output reg  [23:0] t16,          // sum of 16 line periods (capture clocks)
    output reg         t16_vld
);
    localparam [63:0] CAP64 = CAP_CLK_HZ;
    localparam [31:0] T_CGA  = (CAP64 * 912) / 14318180;
    localparam [31:0] T_EGA2 = (CAP64 * 744) / 16257000;
    localparam [31:0] T_HGFX = (CAP64 * 864) / 16000000;   // Hercules graphics: 864 dots at 16 MHz = 54.0 us (Prince of Persia: T16 0x1A188)
    localparam [9:0]  N_HGFX = 10'd864;               // Hercules graphics dots per line (text 882); same 16 MHz dot clock, so N must follow the line period (h_estimator: inc_base = N / t16)
    localparam [31:0] T_MIN  = CAP_CLK_HZ / 40000;   // 40 kHz
    localparam [31:0] T_MAX  = CAP_CLK_HZ / 10000;   // 10 kHz

    function lines_ok;
        input [2:0] c;
        input [9:0] l;
        reg   [9:0] nom;
        reg   [9:0] tol;
        begin
            case (c)
                3'd1:    nom = 10'd262;
                3'd2:    nom = 10'd364;
                3'd3:    nom = 10'd370;
                3'd4:    nom = 10'd370;
                default: nom = 10'd0;
            endcase
            tol = (c == 3'd2) ? LINE_TOL2 : LINE_TOL;
            lines_ok = (nom != 0) && (l + tol >= nom) && (l <= nom + tol);
        end
    endfunction

    function [9:0] n_of;
        input [2:0] c;
        begin
            case (c)
                3'd1:    n_of = 10'd912;
                3'd2:    n_of = 10'd744;
                3'd3:    n_of = 10'd882;
                3'd4:    n_of = 10'd882;
                default: n_of = 10'd0;
            endcase
        end
    endfunction

    // ---- 16-line average of the line period -------------------------------
    // line-period counter split in two halves (rpt ee178279: 18-bit saturating counter was 7 levels):
    // low 6 bits count, the carry into the high 12 bits is registered one clock ahead.
    reg [5:0]  t_lo;
    reg [11:0] t_hi;
    reg        t_hi_en;
    wire [17:0] t_cnt = {t_hi, t_lo};
    reg [3:0]  n16;
    reg [23:0] acc16;
    reg        t16_seen;

    // range check registered (one count stale, irrelevant for a plausibility window)
    // rpt a00fb569: LUT-chain compares were 6 levels; use subtractions (carry chain), sign bit registered
    wire [18:0] rng_lo_d = {1'b0, t_cnt} - T_MIN[18:0];      // sign: t_cnt <  T_MIN
    wire [18:0] rng_hi_d = T_MAX[18:0] - {1'b0, t_cnt};      // sign: t_cnt >  T_MAX
    reg rng_lo_n, rng_hi_n, rng_r;
    always @(posedge clk) begin
        rng_lo_n <= rng_lo_d[18];
        rng_hi_n <= rng_hi_d[18];
        rng_r    <= ~rng_lo_n & ~rng_hi_n;
    end

    always @(posedge clk) begin
        t16_vld <= 1'b0;
        if (rst) begin
            t_lo <= 6'd0; t_hi <= 12'd0; t_hi_en <= 1'b0; n16 <= 4'd0; acc16 <= 24'd0; t16 <= 24'd0; t16_seen <= 1'b0;
        end else begin
            t_lo    <= t_lo + 1'b1;
            t_hi_en <= (t_lo == 6'd62) & ~t_hi[11];         // next clock t_lo == 63 -> carry; saturates at 2^17 (> T_MAX)
            if (t_hi_en) t_hi <= t_hi + 1'b1;
            if (hs_rise) begin
                t_lo <= 6'd1; t_hi <= 12'd0; t_hi_en <= 1'b0;
                if (rng_r) begin
                    if (n16 == 4'd15) begin
                        t16 <= acc16 + t_cnt; t16_vld <= 1'b1; t16_seen <= 1'b1;
                        n16 <= 4'd0; acc16 <= 24'd0;
                    end else begin
                        n16 <= n16 + 1'b1; acc16 <= acc16 + t_cnt;
                    end
                end else begin
                    n16 <= 4'd0; acc16 <= 24'd0;
                end
            end
        end
    end

    // ---- classification ---------------------------------------------------
    reg [2:0] cand, last_cand, stable;

    // window compares: t > c-w and t < c+w as subtractions (carry chain) with the sign bit
    // registered (rpt a00fb569: LUT-chain compare + AND was 6 levels), then combined one stage
    // later.  t16 only changes with t16_vld; cand loads three clocks after t16 is valid.
    localparam [31:0] C1 = T_CGA  * 16, C2 = T_EGA2 * 16, C5 = T_HGFX * 16;
    localparam [31:0] LO1 = C1 - (C1 >> TOL_SHIFT_W), HI1 = C1 + (C1 >> TOL_SHIFT_W);
    localparam [31:0] LO2 = C2 - (C2 >> TOL_SHIFT_W), HI2 = C2 + (C2 >> TOL_SHIFT_W);
    localparam [31:0] LO3 = (CAP64 * 16 * T_TXT_LO_X1E8) / 100000000, HI3 = (CAP64 * 16 * T_TXT_HI_X1E8) / 100000000;   // mono text window (asymmetric)
    localparam [31:0] LO5 = C5 - (C5 >> TOL_SHIFT_G), HI5 = C5 + (C5 >> TOL_SHIFT_G);
    // t > LO  <=>  t - (LO+1) >= 0 ;  t < HI  <=>  (HI-1) - t >= 0
    wire [24:0] dl1 = {1'b0, t16} - (LO1[24:0] + 25'd1),  dh1 = (HI1[24:0] - 25'd1) - {1'b0, t16};
    wire [24:0] dl2 = {1'b0, t16} - (LO2[24:0] + 25'd1),  dh2 = (HI2[24:0] - 25'd1) - {1'b0, t16};
    wire [24:0] dl3 = {1'b0, t16} - (LO3[24:0] + 25'd1),  dh3 = (HI3[24:0] - 25'd1) - {1'b0, t16};
    wire [24:0] dl5 = {1'b0, t16} - (LO5[24:0] + 25'd1),  dh5 = (HI5[24:0] - 25'd1) - {1'b0, t16};
    reg l1_n, h1_n, l2_n, h2_n, l3_n, h3_n, l5_n, h5_n;
    reg w1_r, w2_r, w3_r, w5_r, vld_d1, vld_d2, vld_d3;
    always @(posedge clk) begin
        l1_n <= dl1[24]; h1_n <= dh1[24];  l2_n <= dl2[24]; h2_n <= dh2[24];
        l3_n <= dl3[24]; h3_n <= dh3[24];
        l5_n <= dl5[24]; h5_n <= dh5[24];
        w1_r <= ~l1_n & ~h1_n;  w2_r <= ~l2_n & ~h2_n;
        w3_r <= ~l3_n & ~h3_n;  w5_r <= ~l5_n & ~h5_n;
        vld_d1 <= t16_vld;  vld_d2 <= vld_d1;  vld_d3 <= vld_d2;
    end
    wire       gfx_w  = w5_r;           // Hercules graphics window hit (disjoint from the text window)
    wire [2:0] cand_w = w1_r ? 3'd1 : w2_r ? 3'd2 : w3_r ? 3'd3 : w5_r ? 3'd4 : 3'd0;   // mono text -> MDA (3), Hercules graphics -> 4

    // decision flags registered; lines_ok split into stages (nominal line count, two
    // subtractions, combine).  frame_start is delayed by four clocks so everything is settled.
    reg        same_r, ge2_r, diff_id_r, ok_r, ln_lo_n, ln_hi_n;
    reg        fs_d1, fs_d2, fs_d3, fs_d4;
    reg  [9:0] nom_r, tol_r;
    wire [11:0] ln_lo_d = {2'b00, lines_last} + {2'b00, tol_r} - {2'b00, nom_r};   // sign: l + TOL < nom
    wire [11:0] ln_hi_d = {2'b00, nom_r} + {2'b00, tol_r} - {2'b00, lines_last};   // sign: nom + TOL < l
    always @(posedge clk) begin
        tol_r <= (cand == 3'd2) ? LINE_TOL2 : LINE_TOL;
        case (cand)
            3'd1:    nom_r <= 10'd262;
            3'd2:    nom_r <= 10'd364;
            3'd3:    nom_r <= 10'd370;
            3'd4:    nom_r <= 10'd370;
            default: nom_r <= 10'd0;
        endcase
        ln_lo_n   <= ln_lo_d[11];
        ln_hi_n   <= ln_hi_d[11];
        ok_r      <= (nom_r != 10'd0) & ~ln_lo_n & ~ln_hi_n;
        same_r    <= (cand == last_cand);
        ge2_r     <= (stable >= 3'd2);
        diff_id_r <= (cand != mode_id);
        fs_d1 <= frame_start; fs_d2 <= fs_d1; fs_d3 <= fs_d2; fs_d4 <= fs_d3;
    end

    always @(posedge clk) begin
        if (rst)          cand <= 3'd0;
        else if (vld_d3) cand <= cand_w;
    end

    always @(posedge clk) begin
        if (rst) begin
            last_cand <= 3'd0; stable <= 3'd0;
            mode_id <= 3'd0; mode_valid <= 1'b0; n_pix <= 10'd0;
        end else if (!sync_ok) begin
            stable <= 3'd0; mode_valid <= 1'b0; last_cand <= 3'd0;
        end else if (man_en) begin
            mode_id    <= man_mode;
            n_pix      <= (man_mode == 3'd4 && gfx_w) ? N_HGFX : n_of(man_mode);   // forced Hercules follows text / graphics by the measured line period
            mode_valid <= t16_seen && (man_mode != 3'd0);
        end else if (fs_d4) begin
            last_cand <= cand;
            if (ok_r) begin
                if (same_r) begin
                    if (stable != 3'd7) stable <= stable + 1'b1;
                    if (ge2_r) begin
                        mode_id <= cand; n_pix <= (cand == 3'd4) ? N_HGFX : n_of(cand); mode_valid <= 1'b1;
                    end
                end else begin
                    stable <= 3'd0;
                    if (diff_id_r) mode_valid <= 1'b0;
                end
            end else begin
                stable <= 3'd0; mode_valid <= 1'b0;
            end
        end
    end
endmodule
