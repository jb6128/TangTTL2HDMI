// win_ctl.v - tiny button menu (debug aid until the OSD exists).  Clock: capture clock.
//   S1 : next page  0 -> 1 -> ... -> 13 -> 0   (page order = line order of the left block of the debug screen)
//        page 0 : clean picture (debug text, frame and bars hidden), S2 does nothing
//        page 1 : S2 selects the video mode: auto -> MDA -> CGA/EGA -> EGA2 -> Hercules -> auto  (manual = forced mode)
//        page 2 : S2 moves the picture LEFT   (capture window x0 += 4 dots,  wraps over 64 .. 572)
//        page 3 : S2 moves the picture RIGHT  (x0 -= 4 dots)
//        page 4 : S2 moves the picture UP     (capture window y0 += 2 lines, wraps over 0 .. 126)
//        page 5 : S2 moves the picture DOWN   (y0 -= 2 lines)
//        page 6 : S2 toggles the vertical anchor of the capture window of the current mode: TOP (y0 counted from VSYNC) / BOTTOM (y0 follows the frame length, see y_anchor.v);
//                 default BOTTOM for EGA2, TOP for the other modes
//        page 7 : S2 cycles the picture scale preset of the current mode 2 (704x512) -> 4 (1056x720, 3x vertical) -> 5 (1056x720, 2x vertical, 350 lines) -> 6 (unscaled 1:1, centred); presets 0, 1, 3, 7 are parked (see dbg_overlay)
//        page 8 : S2 adds 1 to the pixels per line N of the current mode (per mode, 8 bit signed offset)
//        page 9 : S2 subtracts 1 from N of the current mode
//        page 10: N AUTO: S2 starts the automatic search of the N offset of the current mode (n_auto.v); S2 again while it runs aborts.  The result is stored in the N offset of the mode (pages 8 / 9 trim it further)
//        page 11: PROFILE: S2 steps DEFAULT (0) -> 1 -> ... -> 8 -> 0 and loads the slot at once (an empty slot leaves the settings as they are)
//        page 12: SAVE: a short S2 press chooses the target slot 1..8, holding S2 (~2 s) saves the settings into it and selects it
//        page 13: DELETE: holding S2 (~2 s) deletes the selected profile and loads DEFAULT
//        Pages 11..13 do nothing while N AUTO runs.  The slots are in profile.v (block RAM).
//   The picture position (pages 2..5), the anchor (6) and the scale preset (7) are stored per mode (no mode, CGA/EGA, EGA2, MDA, Hercules); not kept over power-off.
//   Hold S2 = auto repeat (pages 2..5, 8, 9).  The idle level of each button is learned after power-up (active high or low).
//   The debug text names the active function in the hint line ("S2: X LEFT" ...).
`timescale 1ns/1ps
module win_ctl #(
    parameter [6:0] NX_INIT = 7'd40,        // x0 = 64 + 4*nx  -> 224 (704 wide window: 32 dots margin left of a 256 start)
    parameter [5:0] NY_INIT = 6'd7,         // y0 = 2*ny        -> 14 (window has 256 lines, CGA picture ~200 lines starting ~35)
    parameter [3:0] PAGE_INIT = 4'd1,
    parameter [2:0] PRE_INIT = 3'd2,
    parameter       TICK_BITS = 20,          // button tick = 2^TICK_BITS clocks (testbench: smaller)
    parameter [7:0] HOLD_TICKS = 8'd236      // S2 hold time on the SAVE / DELETE pages (236 ticks = 2.0 s)
)(
    input  wire        clk,
    input  wire        btn1,
    input  wire        btn2,
    input  wire [2:0]  mode_id,           // current mode (selects which N offset the N pages change)
    // CGA/EGA and EGA2: the N offset is stored with the line period it was set at, n_scale.v rescales it for other periods
    input  wire [23:0] t_line,            // current line period
    input  wire [7:0]  n_corr,            // correction from n_scale
    output reg  [23:0] n_ref,             // stored period of the current mode (0 = none)
    output reg  [7:0]  n_app,             // offset in use: set offset + correction (saturated)
    output reg         na_moved,          // the line period changed while N AUTO runs
    output wire [11:0] x0,                // X0 as set in the menu (defined at the table N of the mode)
    output reg  [11:0] x0_eff,            // capture window start used: X0 scaled with N (X0 * (N + offset) / N): the picture keeps its place when N changes
    output wire [9:0]  y0,
    output reg  [3:0]  page,
    output reg  [2:0]  pre,               // picture scale preset 0..7 (of the current mode)
    output reg  [2:0]  msel,              // mode selection 0 auto, 1 MDA, 2 CGA/EGA, 3 EGA2, 4 Hercules
    output wire        man_en,            // 1 = mode forced
    output reg  [2:0]  man_mode,          // mode id of the forced mode (1 CGA/EGA, 2 EGA2, 3 MDA, 4 Hercules)
    output reg  [7:0]  n_off,             // signed N offset of the current mode
    output reg         y_bottom,          // 1 = vertical anchor BOTTOM for the current mode (page 6)
    // N AUTO (n_auto.v)
    output reg         na_start,          // pulse: S2 on page 10
    input  wire        na_run,            // 1 = the search overrides the N offset
    input  wire [7:0]  na_off,            // candidate offset of the search
    input  wire        na_done,           // pulse: search finished with a result
    input  wire [7:0]  na_best,
    input  wire [2:0]  na_mode,           // mode id the search ran in
    // profiles (profile.v)
    output reg         pf_load, pf_save, pf_del,   // pulses
    output reg  [3:0]  pf_slot,
    output wire [31:0] pf_w1, pf_w2, pf_w3, pf_w4, // settings of modes 1..4 as mode words
    output wire [31:0] pf_w5,             // [23:0] line period of the CGA/EGA N offset
    output wire [31:0] pf_w6,             // the same for EGA2
    input  wire [5:0]  pf_ld,             // one-hot: pf_data is loaded into mode 1..4 / the CGA/EGA / EGA2 line period
    input  wire [31:0] pf_data,
    input  wire [15:0] pf_used,
    input  wire        pf_boot,           // pulse at start-up: pf_boot_slot was loaded from the flash
    input  wire [3:0]  pf_boot_slot,
    output reg  [31:0] pf_stat            // for the debug screen: [3:0] selected, [4] in use, [11:8] save target, [12] in use, [17:16] 1 saved / 2 deleted
);
    reg [TICK_BITS-1:0] tick = {TICK_BITS{1'b0}};   // ~8.5 ms at 123.75 MHz (TICK_BITS = 20)
    always @(posedge clk) tick <= tick + 1'b1;
    // Registered: tick_hit enables most menu registers.  Straight from the counter compare it arrived too late at some of them (clk_cap misses timing):
    // bit 0 of msel then updated one clock after the other bits, so HERCULES -> AUTO ended in MDA (AUTO "skipped", depending on placement).
    reg tick_hit = 1'b0;
    always @(posedge clk) tick_hit <= &tick;          // all ones now -> high while tick is 0

    reg [1:0] s1 = 2'b00, s2 = 2'b00;
    always @(posedge clk) begin s1 <= {s1[0], btn1}; s2 <= {s2[0], btn2}; end

    reg       armed = 1'b0, idle1 = 1'b0, idle2 = 1'b0;
    reg       p1 = 1'b0, p2 = 1'b0, p1d = 1'b0, p2d = 1'b0;
    reg [4:0] rep2 = 5'd0;
    // picture position per mode: entry 0 = no mode, 1..4 = mode id; 13 bits per entry {ny[5:0], nx[6:0]}
    //   EGA2 (entry 2) starts further left (estimated from the first EGA2 photo: first 5 characters were cut off at x0 = 224)
    reg [12:0] pos0 = {NY_INIT, NX_INIT}, pos1 = {NY_INIT, NX_INIT}, pos2 = {NY_INIT, 7'd22}, pos3 = {NY_INIT, 7'd36}, pos4 = {NY_INIT, 7'd36};   // entries 3 MDA (also Hercules text) and 4 Hercules graphics: nx 36 = x0 0xD0; EGA2 nx 22 (x0 0x98, effective 157 with the ATI offset 0x18); CGA/EGA 40
    // picture scale preset per mode, same indexing (entry 0 = no mode): CGA 4 (1056x720), EGA2 / MDA / Hercules 5 (1056x720, 350 lines)
    reg [4:0]  anc_all = 5'b00100;      // vertical anchor per mode (index = mode_id): 1 = BOTTOM; default EGA2 only
    reg [14:0] pre_all = {3'd5, 3'd5, 3'd5, 3'd4, 3'd2};   // index = mode_id: Hercules 5, MDA 5, EGA2 5 (350 lines), CGA/EGA 4 (1056x720, 3x vertical), none 2
    // registered mode index (timing: no multiply / dynamic slice behind mode_id; mode_id is quasi static)
    reg  [2:0] midx = 3'd0;
    always @(posedge clk) midx <= (mode_id > 3'd4) ? 3'd0 : mode_id;
    // entry of the current mode, registered (timing); midx_d is the index it belongs to, used when a step writes it back
    reg [12:0] pos_cur = {NY_INIT, NX_INIT};
    reg [2:0]  midx_d  = 3'd0;
    always @(posedge clk) begin
        midx_d <= midx;
        case (midx) 3'd1: pos_cur <= pos1; 3'd2: pos_cur <= pos2; 3'd3: pos_cur <= pos3; 3'd4: pos_cur <= pos4; default: pos_cur <= pos0; endcase
    end
    reg [2:0] pre_cur;
    always @* case (midx) 3'd1: pre_cur = pre_all[5:3]; 3'd2: pre_cur = pre_all[8:6]; 3'd3: pre_cur = pre_all[11:9]; 3'd4: pre_cur = pre_all[14:12]; default: pre_cur = pre_all[2:0]; endcase
    reg [12:0] pos_new;
    always @* case (page)
        4'd2:    pos_new = {pos_cur[12:7], pos_cur[6:0] + 1'b1};     // 7 bit: wraps
        4'd3:    pos_new = {pos_cur[12:7], pos_cur[6:0] - 1'b1};
        4'd4:    pos_new = {pos_cur[12:7] + 1'b1, pos_cur[6:0]};     // 6 bit: wraps
        default: pos_new = {pos_cur[12:7] - 1'b1, pos_cur[6:0]};
    endcase
    wire [2:0] pre_new = (pre_cur == 3'd2) ? 3'd4 : (pre_cur == 3'd4) ? 3'd5 : (pre_cur == 3'd5) ? 3'd6 : 3'd2;   // presets 2, 4, 5, 6 in the cycle (per mode); 0, 1, 3, 7 are parked in dbg_overlay
    always @(posedge clk) y_bottom <= anc_all[midx];
    reg  [6:0] nx_c = NX_INIT;
    reg  [5:0] ny_c = NY_INIT;
    always @(posedge clk) begin
        nx_c <= pos_cur[6:0];
        ny_c <= pos_cur[12:7];
    end
    reg [23:0] ref1 = 24'd0, ref2 = 24'd0, na_t = 24'd0;
    reg [7:0] noff1 = 8'd0, noff2 = 8'h18, noff3 = 8'd0, noff4 = 8'd0;   // N offsets of modes 1..4; EGA2 default 0x18 (N PIX 0x300, ATI EGA Wonder 800+, no shimmer)
    always @(posedge clk) pre <= pre_cur;
    initial begin y_bottom = 1'b0; page = PAGE_INIT; pre = PRE_INIT; msel = 3'd0; man_mode = 3'd0; n_off = 8'd0; end

    assign man_en = (msel != 3'd0);

    // offset of the current mode (registered; mode_id is quasi static)
    always @(posedge clk) begin
        case (mode_id)
            3'd1:    n_off <= noff1;
            3'd2:    n_off <= noff2;
            3'd3:    n_off <= noff3;
            3'd4:    n_off <= noff4;
            default: n_off <= 8'd0;
        endcase
        if (na_run) n_off <= na_off;                 // N AUTO search in progress
    end

    // offset in use and the steps from it: N +1 / -1 change what is in use by one
    wire [8:0] n_sum = {n_off[7], n_off} + {n_corr[7], n_corr};
    wire [7:0] n_up = n_app + 1'b1, n_dn = n_app - 1'b1;
    reg [24:0] na_d = 25'd0;
    reg [23:0] na_ad = 24'd0;
    always @(posedge clk) begin
        n_app    <= (n_sum[8] != n_sum[7]) ? (n_sum[8] ? 8'h80 : 8'h7F) : n_sum[7:0];
        n_ref    <= na_run ? 24'd0 : (mode_id == 3'd1) ? ref1 : (mode_id == 3'd2) ? ref2 : 24'd0;
        na_d     <= {1'b0, t_line} - {1'b0, na_t};
        na_ad    <= na_d[24] ? (24'd0 - na_d[23:0]) : na_d[23:0];
        na_moved <= na_run && na_ad > {8'd0, na_t[23:8]};                    // 0.4 %
    end

    // auto repeat only on the pages where holding the button makes sense (position and N); toggles / selections (scale, mode, buffer) step once per press
    wire rep_ok = (page >= 4'd2 && page <= 4'd5) || page == 4'd8 || page == 4'd9;
    wire s2_step = p2 && (!p2d || (rep_ok && rep2 == 5'd31));
    wire [2:0] msel_nx = (msel == 3'd4) ? 3'd0 : msel + 1'b1;
    function [2:0] man_of(input [2:0] s);     // MODE SELECT value -> forced mode id
        case (s) 3'd1: man_of = 3'd3; 3'd2: man_of = 3'd1; 3'd3: man_of = 3'd2; 3'd4: man_of = 3'd4; default: man_of = 3'd0; endcase
    endfunction
    // profiles: selected slot, save target, hold timer of the SAVE / DELETE pages
    reg [3:0] cur = 4'd0, tgt = 4'd1;
    reg [1:0] note = 2'd0;
    reg [7:0] held = 8'd0;
    reg       arm = 1'b0;                     // S2 was pressed on page 12 / 13 and the action is still open
    wire [3:0] cur_nx = (cur == 4'd8) ? 4'd0 : cur + 1'b1;
    assign pf_w1 = {noff1, 1'b1, msel, anc_all[1], pre_all[5:3],   2'd0, pos1[12:7], 1'b0, pos1[6:0]};
    assign pf_w2 = {noff2, 1'b1, 3'd0, anc_all[2], pre_all[8:6],   2'd0, pos2[12:7], 1'b0, pos2[6:0]};
    assign pf_w3 = {noff3, 1'b1, 3'd0, anc_all[3], pre_all[11:9],  2'd0, pos3[12:7], 1'b0, pos3[6:0]};
    assign pf_w4 = {noff4, 1'b1, 3'd0, anc_all[4], pre_all[14:12], 2'd0, pos4[12:7], 1'b0, pos4[6:0]};
    assign pf_w5 = {8'd0, ref1};
    assign pf_w6 = {8'd0, ref2};
    wire [12:0] ld_pos = {pf_data[13:8], pf_data[6:0]};
    initial begin n_ref = 24'd0; n_app = 8'd0; na_moved = 1'b0; pf_load = 1'b0; pf_save = 1'b0; pf_del = 1'b0; pf_slot = 4'd0; pf_stat = 32'd0; end
    always @(posedge clk) pf_stat <= {14'd0, note, 3'd0, pf_used[tgt], tgt, 3'd0, pf_used[cur], cur};
    always @(posedge clk) begin
        na_start <= 1'b0;
        if (!na_run) na_t <= t_line;
        pf_load <= 1'b0; pf_save <= 1'b0; pf_del <= 1'b0;
        if (tick_hit) begin
            if (!armed) begin
                armed <= 1'b1; idle1 <= s1[1]; idle2 <= s2[1];   // first tick: learn idle level
            end else begin
                p1 <= (s1[1] != idle1); p1d <= p1;
                p2 <= (s2[1] != idle2); p2d <= p2;
                rep2 <= p2 ? rep2 + 1'b1 : 5'd0;
                if (p1 && !p1d) page <= (page == 4'd13) ? 4'd0 : page + 1'b1;
                // SAVE / DELETE: act after HOLD_TICKS; on SAVE a shorter press steps the target.  A page change cancels.
                if (p1 && !p1d) begin
                    arm <= 1'b0; note <= 2'd0;
                end else if (p2 && !p2d) begin
                    arm <= (page == 4'd12 || page == 4'd13) && !na_run; held <= 8'd0; note <= 2'd0;
                end else if (arm && p2) begin
                    if (held == HOLD_TICKS) begin
                        arm <= 1'b0;
                        if (!na_run && page == 4'd12) begin
                            pf_save <= 1'b1; pf_slot <= tgt; cur <= tgt; note <= 2'd1;
                        end else if (!na_run && cur != 4'd0 && pf_used[cur]) begin
                            pf_del <= 1'b1; pf_slot <= cur; tgt <= cur; cur <= 4'd0; note <= 2'd2;
                        end
                    end else held <= held + 1'b1;
                end else if (arm) begin
                    arm <= 1'b0;
                    if (page == 4'd12) tgt <= (tgt == 4'd8) ? 4'd1 : tgt + 1'b1;
                end
                if (s2_step) begin
                    case (page)
                        4'd2, 4'd3, 4'd4, 4'd5: case (midx_d)
                            3'd1: pos1 <= pos_new;
                            3'd2: pos2 <= pos_new;
                            3'd3: pos3 <= pos_new;
                            3'd4: pos4 <= pos_new;
                            default: pos0 <= pos_new;
                        endcase
                        4'd6: anc_all[midx] <= ~anc_all[midx];
                        4'd7: case (midx)
                            3'd1: pre_all[5:3]   <= pre_new;
                            3'd2: pre_all[8:6]   <= pre_new;
                            3'd3: pre_all[11:9]  <= pre_new;
                            3'd4: pre_all[14:12] <= pre_new;
                            default: pre_all[2:0] <= pre_new;
                        endcase
                        4'd1: begin
                            msel <= msel_nx;
                            case (msel_nx)
                                3'd1:    man_mode <= 3'd3;   // MDA
                                3'd2:    man_mode <= 3'd1;   // CGA/EGA
                                3'd3:    man_mode <= 3'd2;   // EGA2
                                3'd4:    man_mode <= 3'd4;   // Hercules
                                default: man_mode <= 3'd0;   // auto
                            endcase
                        end
                        4'd8: case (mode_id)
                                  3'd1: begin noff1 <= n_up; ref1 <= t_line; end
                                  3'd2: begin noff2 <= n_up; ref2 <= t_line; end
                                  3'd3: noff3 <= noff3 + 1'b1;
                                  3'd4: noff4 <= noff4 + 1'b1;
                                  default: ;
                              endcase
                        4'd9: case (mode_id)
                                  3'd1: begin noff1 <= n_dn; ref1 <= t_line; end
                                  3'd2: begin noff2 <= n_dn; ref2 <= t_line; end
                                  3'd3: noff3 <= noff3 - 1'b1;
                                  3'd4: noff4 <= noff4 - 1'b1;
                                  default: ;
                              endcase
                        4'd10: na_start <= 1'b1;
                        4'd11: if (!na_run) begin
                                   cur <= cur_nx; pf_slot <= cur_nx; pf_load <= 1'b1;
                                   tgt <= (cur_nx == 4'd0) ? 4'd1 : cur_nx;
                               end
                        default: ;
                    endcase
                end
            end
        end
        // values of a loaded profile (profile.v), one mode per pulse
        if (pf_ld[0]) begin
            pos1 <= ld_pos; pre_all[5:3] <= pf_data[18:16]; anc_all[1] <= pf_data[19]; noff1 <= pf_data[31:24];
            msel <= pf_data[22:20]; man_mode <= man_of(pf_data[22:20]);
        end
        if (pf_ld[1]) begin pos2 <= ld_pos; pre_all[8:6]   <= pf_data[18:16]; anc_all[2] <= pf_data[19]; noff2 <= pf_data[31:24]; end
        if (pf_ld[2]) begin pos3 <= ld_pos; pre_all[11:9]  <= pf_data[18:16]; anc_all[3] <= pf_data[19]; noff3 <= pf_data[31:24]; end
        if (pf_ld[3]) begin pos4 <= ld_pos; pre_all[14:12] <= pf_data[18:16]; anc_all[4] <= pf_data[19]; noff4 <= pf_data[31:24]; end
        if (pf_ld[4]) ref1 <= pf_data[23:0];
        if (pf_ld[5]) ref2 <= pf_data[23:0];
        if (pf_boot) begin cur <= pf_boot_slot; tgt <= (pf_boot_slot == 4'd0) ? 4'd1 : pf_boot_slot; end
        if (na_done) begin                           // N AUTO result into the N offset of the mode it ran in
            case (na_mode)
                3'd1: begin noff1 <= na_best; ref1 <= na_t; end
                3'd2: begin noff2 <= na_best; ref2 <= na_t; end
                3'd3: noff3 <= na_best;
                3'd4: noff4 <= na_best;
                default: ;
            endcase
        end
    end
    assign x0 = 12'd64 + {3'd0, nx_c, 2'b00};
    // X0 follows N: the capture window starts k = X0 pixels after HSYNC, one pixel lasts line / N, so the same place on the line is
    // X0 * (N + off) / N.  1 / N_table as 16 bit fraction per mode (912 -> 72, 744 -> 88, 882 -> 74, 864 -> 76); registered in two stages (quasi static).
    reg [6:0]          recip;
    reg signed [19:0]  xp1;
    reg signed [28:0]  xp2;
    always @(posedge clk) begin
        case (mode_id)
            3'd2:    recip <= 7'd88;
            3'd4:    recip <= 7'd76;
            3'd1:    recip <= 7'd72;
            default: recip <= 7'd74;
        endcase
        xp1    <= $signed({1'b0, x0}) * $signed(n_app);
        xp2    <= xp1 * $signed({1'b0, recip}) + 29'sd32768;
        x0_eff <= x0 + xp2[28:16];
    end
    assign y0 = {3'd0, ny_c, 1'b0};
endmodule
