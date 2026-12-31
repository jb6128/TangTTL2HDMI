// dbg_overlay.v - debug text screen + colour bars for the HDMI output (pixel clock domain).
//
// 1280x720, 8x16 font.  SCALE=1: native 8x16 cells (160 columns x 45 rows, default, crisp);
// SCALE=2: pixel-doubled 16x32 cells (80 x 22).  Each of the first NROWS
// rows shows a 12-character label, a blank, and an 8-digit hex value (dbg[row*32 +: 32]).
// Captured picture: 704x256 image from the frame store, runtime scaled (wide: 5:4 horizontal; vm: 1x, 2x, or 1x with an empty
// line after every 2 lines = 3:2), centred; text drawn on top where they meet. show = 0 hides text, frame and bars.
// Below it (y 640..679) eight colour bars check the R/G/B channel order and the wiring,
// a 2 pixel white frame marks the picture borders.  Pipeline: 5 clocks, de/hs/vs delayed to match.
// Picture interface: img_col (registered, stage 2) -> img_data (line buffer of sd_fb) must return 1 clock later.
`timescale 1ns/1ps
module dbg_overlay #(
    parameter NROWS = 29,
    parameter SCALE = 1,          // 1 = native 8x16, 2 = doubled 16x32
    parameter SHOW_BARS = 0,      // 1 = draw the 8 colour bars at y 640..679 (channel order check, parked: channels verified)
    parameter [23:0] BG_RGB = 24'h000000   // background outside the picture (was 24'h101830, dark blue)
)(
    // runtime picture options (quasi static, from the menu)
    input  wire                 show,    // 1 = debug text, frame and colour bars visible
    input  wire [3:0]           page,    // menu page 1..13 (selects the hint text in row 19)
    input  wire [2:0]           pre,     // picture scale preset: 0 = 704x256 (1x1), 1 = 704x384 (1x1.5: empty line after every 2 lines),
                                         // 2 = 704x512 (1x2), 3 = 880x720 (5:4 horizontal, 3x vertical: each line twice + empty line, 240 lines; central 800x600 = 4:3 for 200-line CGA),
                                         // 4 = 1056x720 (3:2 horizontal, each line 3x, 240 lines): preset 2 (1:2 pixel shape) enlarged to full screen height
                                         // 5 = 1056x720 (3:2 horizontal, each line 2x, 360 lines): 350-line modes (EGA2), 4:3 picture (960 x 700 of the 640 x 350)
                                         // 6 = unscaled 1:1 (each pixel once, 360 rows, centred): MDA / Hercules 720 x 350 (mono: 768 x 360 window; other modes 704 x 360)
                                         // 7 = 938x720 (4:3 horizontal, each line 2x, 360 lines): 720 x 350 -> 960 x 700 (parked: text looked unclean, not in the menu cycle)
    input  wire                 clk,
    input  wire                 de_i,
    input  wire                 hs_i,
    input  wire                 vs_i,
    input  wire [10:0]          x_i,
    input  wire [9:0]           y_i,
    input  wire [NROWS*32-1:0]  dbg,
    // profile names, written by profile.v (capture clock): characters 0..15 = selected profile, 16..31 = SAVE target
    input  wire                 nm_clk,
    input  wire                 nm_we,
    input  wire [4:0]           nm_addr,
    input  wire [7:0]           nm_data,
    output reg  [9:0]           img_col,     // picture column (stage 2), for the SDRAM line buffer
    output wire [8:0]           row_next,    // source row of the NEXT output line (valid during the whole current line)
    input  wire [5:0]           img_data,    // raw pixel {b,g,B,G,R,r} (EGA) / bits 4:1 = {I,B,G,R} (CGA decode)
    input  wire                 ega_dec,     // 1 = decode img_data as EGA rgbRGB (6 bit, 4 levels per channel), 0 = CGA decode of bits 4:1
    input  wire                 mono_dec,    // 1 = monochrome (MDA / Hercules): DB9 pin 7 = video (img_data[5]), pin 6 = intensity (img_data[4]); wins over ega_dec
    input  wire                 no_img,      // 1 = no picture (SDRAM not ready): the picture area is black
    output reg  [7:0]           r,
    output reg  [7:0]           g,
    output reg  [7:0]           b,
    output reg                  de,
    output reg                  hs,
    output reg                  vs
);
    // 12 characters per label, row 0 first (most significant)
    // 32 rows of 16 characters (12 used), row 0 first (most significant): the character address is the plain
    // concatenation {row, column}, no multiplier or adder in front of the ROM (timing)
    localparam [32*16*8-1:0] LABELS = {
        "X0              ", "Y0              ", "DETECTED        ", "MODE SELECT     ",
        "SCALE           ", "N OFFSET        ", "N AUTO          ", "Y ANCHOR        ",
        "                ", "H FREQ KHZ      ", "V FREQ HZ       ", "LINES           ",
        "INRAW           ", "STATUS          ", "N PIX           ", "INC             ",
        "QPHASE          ", "QSLOPE          ", "FRM LINE CHG    ", "PX SEEN HI      ",
        "PX SEEN LO      ", "Y0 EFF          ", "LINES STABLE    ", "RAM STATUS      ",
        "FB STATE        ", "FB WR OVFL      ", "FB RD LATE      ", "SHIMMER 16F     ",
        "PROFILE         ", "SAVE            ", "DELETE          ", "FLASH ID        "
    };

    // picture geometry (centred): 640x256 source (256 stored lines = 200 CGA lines + margin for card offsets)
    wire        wide   = (pre >= 3'd3) && (pre != 3'd6);  // presets 3, 4, 5, 7: horizontal 5:4 / 3:2 / 4:3 (6 = 1:1)
    wire        h32    = (pre == 3'd4) || (pre == 3'd5);      // 3:2 horizontal (1056 wide)
    wire        h43    = (pre == 3'd7);                       // 4:3 horizontal (938 wide)
    wire        h54    = (pre == 3'd3);                       // 5:4 horizontal (880 wide)
    wire [1:0]  vm     = (pre == 3'd0 || pre == 3'd6) ? 2'd0 : (pre == 3'd1) ? 2'd2 : (pre == 3'd5 || pre >= 3'd6) ? 2'd1 : (pre >= 3'd3) ? 2'd3 : 2'd1;   // 0 = 1x, 1 = 2x, 2 = 1.5x, 3 = 3x
    // monochrome modes (MDA / Hercules) show the full 768 pixel stored line (720 active pixels + margin), all other modes the first 704
    wire [10:0] img_w  = mono_dec ? (h32 ? 11'd1152 : h43 ? 11'd1024 : h54 ? 11'd960 : 11'd768)
                                  : (h32 ? 11'd1056 : h43 ? 11'd938  : h54 ? 11'd880 : 11'd704);
    wire [10:0] img_xs = mono_dec ? (h32 ? 11'd64   : h43 ? 11'd128  : h54 ? 11'd160 : 11'd256)
                                  : (h32 ? 11'd112  : h43 ? 11'd171  : h54 ? 11'd200 : 11'd288);     // (1280 - w) / 2
    wire [9:0]  img_h  = (pre == 3'd0) ? 10'd256 : (pre == 3'd1) ? 10'd384 : (pre == 3'd6) ? 10'd360 : (pre >= 3'd3) ? 10'd720 : 10'd512;
    wire [9:0]  img_ys = (pre == 3'd0) ? 10'd232 : (pre == 3'd1) ? 10'd168 : (pre == 3'd6) ? 10'd180 : (pre >= 3'd3) ? 10'd0   : 10'd104;   // (720 - h) / 2
    wire [8:0]  row0   = (pre == 3'd5 || pre >= 3'd6) ? 9'd0 : (pre >= 3'd3) ? 9'd8 : 9'd0;   // presets 3, 4 show 240 of the 256 stored lines, presets 5, 6, 7 show rows 0..359

    // source row counter: advanced at the end of each line for the NEXT line (so it is stable for a whole line)
    reg [8:0] yrow = 9'd0;
    reg [1:0] ysub = 2'd0;
    reg [8:0] yrow_nx;
    reg [1:0] ysub_nx;
    always @(*) begin
        yrow_nx = yrow; ysub_nx = ysub;
        if (y_i == img_ys - 1'b1 || (img_ys == 10'd0 && y_i == 10'd719)) begin
            yrow_nx = row0; ysub_nx = 2'd0;
        end else case (vm)
            2'd0: yrow_nx = yrow + 1'b1;
            2'd1: if (ysub == 2'd1) begin ysub_nx = 2'd0; yrow_nx = yrow + 1'b1; end
                  else ysub_nx = 2'd1;
            2'd2: begin                            // 3 output lines: row n, row n+1, empty
                if (ysub == 2'd1)      ysub_nx = 2'd2;
                else begin yrow_nx = yrow + 1'b1; ysub_nx = (ysub == 2'd0) ? 2'd1 : 2'd0; end
            end
            default: begin                         // 3 output lines: row n, row n, empty
                if (ysub == 2'd2) begin yrow_nx = yrow + 1'b1; ysub_nx = 2'd0; end
                else ysub_nx = ysub + 1'b1;
            end
        endcase
    end
    always @(posedge clk) begin
        if (de_i && x_i == 11'd1279) begin yrow <= yrow_nx; ysub <= ysub_nx; end
    end
    assign row_next = yrow_nx;

    // ---- P1: cell coordinates, row word ------------------------------------------
    // text block is shifted by TXT_X / TXT_Y pixels (space between the border and the text); coordinates left of /
    // above the block wrap to large values, which the code selection below turns into blanks
    localparam TXT_X = 16, TXT_Y = 16;
    wire [10:0] xt = x_i - TXT_X;
    wire [9:0]  yt = y_i - TXT_Y;
    wire [5:0] rsel = (SCALE == 1) ? yt[9:4] : {1'b0, yt[9:5]};
    // TXT_X is a multiple of the character width, so the column is x / width minus a constant
    wire [7:0] xchr = (SCALE == 1) ? x_i[10:3] : {1'b0, x_i[10:4]};
    reg        de1, hs1, vs1;
    reg [7:0]  bcol;                  // text column relative to the block of this pixel
    reg [3:0]  lci;                   // label character 0..11 (= bcol - 1)
    reg [5:0]  row1;
    reg [2:0]  cx1;
    reg [3:0]  cy1;
    reg [31:0] word1;
    reg        sel1;                  // 1 = right block (measurements), 0 = left block (settings)
    reg [3:0]  kind1;
    reg [5:0]  drow1;                 // dbg row shown in this text line / block

    // ---- two text blocks: left = detected mode + menu settings (one line per S2 page, '>' marks the selected one),
    // right = measurements.  Per text line the dbg row and the value kind are looked up once per line (registered; they lag one clock,
    // text starts 16 pixels from the border so this is invisible).  Block columns: 0 marker, 1..12 label, 13 blank, 14..21 value.
    localparam [3:0] K_HEX = 4'd0, K_DET = 4'd1, K_SEL = 4'd2, K_HINT = 4'd4, K_NONE = 4'd5, K_ANC = 4'd6, K_NA = 4'd7, K_HF = 4'd8, K_VF = 4'd9,
                     K_PROF = 4'd3, K_SAVE = 4'd10, K_DEL = 4'd11, K_NOFF = 4'd12, K_FL = 4'd13;
    localparam [7:0] BW = 8'd22;                                 // block width in characters
    localparam [7:0] BWL = 8'd32;                                // left block: wider, profile lines are "n " + 16 characters
    localparam [7:0] RX = (SCALE == 1) ? 8'd134 : 8'd56;         // first column of the right block
    localparam [7:0] COL_L = (SCALE == 1) ? TXT_X / 8 : TXT_X / 16;
    localparam [7:0] COL_R = COL_L + RX;
    localparam [3:0] LCI_L = COL_L[3:0] + 4'd1;
    localparam [3:0] LCI_R = COL_R[3:0] + 4'd1;
    function [9:0] lmap(input [5:0] l);                          // {kind, dbg row} of left line l
        case (l)
            6'd0:    lmap = {K_DET,  6'd2};                      // detected mode (text)
            6'd1:    lmap = {K_SEL,  6'd3};                      // MODE SELECT (text)        page 1
            6'd2:    lmap = {K_HEX,  6'd0};                      // X0                        pages 2, 3
            6'd3:    lmap = {K_HEX,  6'd1};                      // Y0                        pages 4, 5
            6'd4:    lmap = {K_ANC,  6'd7};                      // Y ANCHOR (text TOP / BOTTOM) page 6
            6'd5:    lmap = {K_HEX,  6'd4};                      // SCALE preset              page 7
            6'd6:    lmap = {K_NOFF, 6'd5};                      // N OFFSET                  pages 8, 9
            6'd7:    lmap = {K_NA,   6'd6};                      // N AUTO (text state + offset) page 10
            6'd9:    lmap = {K_PROF, 6'd8};                      // PROFILE                   page 11   (line 8 empty: separates the profile entries)
            6'd10:   lmap = {K_SAVE, 6'd8};                      // SAVE                      page 12
            6'd11:   lmap = {K_DEL,  6'd8};                      // DELETE                    page 13
            6'd13:   lmap = {K_HINT, 6'd63};                     // what S2 does on the selected page
            default: lmap = {K_NONE, 6'd63};
        endcase
    endfunction
    function [9:0] rmap(input [5:0] l);                          // right line l -> measurement rows 9 .. 27
        if (l == 6'd0)      rmap = {K_HF,  6'd9};
        else if (l == 6'd1) rmap = {K_VF,  6'd10};
        else if (l < 6'd19) rmap = {K_HEX, l + 6'd9};
        else if (l == 6'd19) rmap = {K_FL, 6'd28};               // flash state and id
        else                rmap = {K_NONE, 6'd63};
    endfunction
    reg [9:0] lm_r = 10'd0, rm_r = 10'd0;
    reg       selr_q = 1'b0;
    wire [10:0] xt1 = x_i - TXT_X + 11'd1;                       // column of the NEXT pixel
    always @(posedge clk) begin
        lm_r   <= lmap(rsel);
        rm_r   <= rmap(rsel);
        selr_q <= ((SCALE == 1) ? xt1[10:3] : {1'b0, xt1[10:4]}) >= RX;
    end
    wire [9:0] mm = selr_q ? rm_r : lm_r;
    reg [2:0]  bar1;
    reg        isbar1, isframe1, isimg1, isgap1;
    reg [9:0]  ixx1;
    // 5:4 (preset 3) or 3:2 (preset 4) horizontal scaling: source column = floor(4n/5) or floor(2n/3) for output pixel n.  Running counters, state for the
    // current pixel is held in ixn / c5n (reset one pixel before the picture starts).
    reg [9:0]  ixn = 10'd0;
    reg [2:0]  c5n = 3'd0;
    wire [2:0] c5nx = (c5n == (h32 ? 3'd2 : h43 ? 3'd3 : 3'd4)) ? 3'd0 : c5n + 1'b1;   // modulus 5 (5:4), 3 (3:2) or 4 (4:3: floor(3n/4))
    always @(posedge clk) begin
        if (x_i == img_xs - 1'b1) begin
            ixn <= 10'd0; c5n <= 3'd0;
        end else begin
            c5n <= c5nx;
            if (c5nx != 3'd1) ixn <= ixn + 1'b1;
        end
    end
    wire [10:0] xrel = x_i - img_xs;
    always @(posedge clk) begin
        de1 <= de_i; hs1 <= hs_i; vs1 <= vs_i;
        bcol <= xchr - (selr_q ? COL_R : COL_L);
        lci  <= xchr[3:0] - (selr_q ? LCI_R : LCI_L);
        row1 <= (SCALE == 1) ? yt[9:4]  : {1'b0, yt[9:5]};
        cx1  <= (SCALE == 1) ? xt[2:0]  : xt[3:1];
        cy1  <= (SCALE == 1) ? yt[3:0]  : yt[4:1];
        sel1  <= selr_q;
        kind1 <= mm[9:6];
        drow1 <= mm[5:0];
        word1 <= (mm[5:0] < NROWS) ? dbg[mm[5:0]*32 +: 32] : 32'd0;
        bar1  <= (x_i < 11'd160) ? 3'd0 : (x_i < 11'd320) ? 3'd1 : (x_i < 11'd480) ? 3'd2 :
                 (x_i < 11'd640) ? 3'd3 : (x_i < 11'd800) ? 3'd4 : (x_i < 11'd960) ? 3'd5 :
                 (x_i < 11'd1120) ? 3'd6 : 3'd7;
        isbar1   <= (y_i >= 10'd640) && (y_i < 10'd680);
        isimg1   <= (x_i >= img_xs) && (x_i < img_xs + img_w) && (y_i >= img_ys) && (y_i < img_ys + img_h) && !no_img;
        isgap1   <= (pre == 3'd1 || pre == 3'd3) && (ysub == 2'd2);     // empty line in presets 1 and 3
        ixx1     <= wide ? ixn : xrel[9:0];
        isframe1 <= (x_i < 11'd2) || (x_i >= 11'd1278) || (y_i < 10'd2) || (y_i >= 10'd718);
    end

    // ---- P2: character code ---------------------------------------------------------
    reg        de2, hs2, vs2, isbar2, isframe2, isimg2, isgap2;
    reg [2:0]  cx2, bar2;
    reg [3:0]  cy2;
    reg [6:0]  code2;
    // row hint text depends on the menu page (what S2 does): picture moves left/right/up/down, scale
    localparam [16*16*8-1:0] PAGELAB = {
        "S2: MODE SEL    ", "S2: X LEFT      ", "S2: X RIGHT     ", "S2: Y UP        ",
        "S2: Y DOWN      ", "S2: Y ANCHOR    ", "S2: SCALE       ", "S2: N +1        ",
        "S2: N -1        ", "S2: N AUTO      ", "S2: PROFILE     ", "S2: TAP/HOLD    ",
        "S2: HOLD DEL    ", "                ", "                ", "                "
    };
    reg  [3:0] pg = 4'd0;
    always @(posedge clk) pg <= (page == 4'd0) ? 4'd0 : page - 1'b1;
    wire       inblk = (bcol < (sel1 ? BW : BWL));                             // bcol: column inside the block (wraps left of it)
    wire [4:0] labrow = (kind1 == K_PROF) ? 5'd28 : (kind1 == K_SAVE) ? 5'd29 : (kind1 == K_DEL) ? 5'd30 : (kind1 == K_FL) ? 5'd31 : drow1[4:0];
    wire [7:0] lab_s = LABELS[{~labrow, ~lci, 3'b000} +: 8];
    wire [7:0] lab_p = PAGELAB[{~pg, ~lci, 3'b000} +: 8];
    // left line of the selected page (marker '>')
    reg [5:0] sl;
    always @(*) begin
        case (page)
            4'd1:       sl = 6'd1;
            4'd2, 4'd3: sl = 6'd2;
            4'd4, 4'd5: sl = 6'd3;
            4'd6:       sl = 6'd4;
            4'd7:       sl = 6'd5;
            4'd8, 4'd9: sl = 6'd6;
            4'd10:      sl = 6'd7;
            4'd11:      sl = 6'd9;
            4'd12:      sl = 6'd10;
            4'd13:      sl = 6'd11;
            default:    sl = 6'd63;
        endcase
    end
    // detected mode as text: word1[3] = mode_valid, word1[2:0] = mode_id
    reg [63:0] mstr;
    always @(*) begin
        if (!word1[3]) mstr = "NO MODE ";
        else case (word1[2:0])
            3'd1:    mstr = "CGA/EGA ";
            3'd2:    mstr = "EGA2    ";
            3'd3:    mstr = "MDA     ";
            3'd4:    mstr = "HERCULES";
            default: mstr = "NO MODE ";
        endcase
    end
    wire [7:0] vcol = 8'd21 - bcol;                             // value digit index from the right (bcol 14..21)
    wire [7:0] mchr = mstr[vcol * 8 +: 8];
    // MODE SELECT as text: word1[2:0] = 0 auto, 1 MDA, 2 CGA/EGA, 3 EGA2, 4 Hercules
    reg [63:0] sstr;
    always @(*) begin
        case (word1[2:0])
            3'd1:    sstr = "MDA     ";
            3'd2:    sstr = "CGA/EGA ";
            3'd3:    sstr = "EGA2    ";
            3'd4:    sstr = "HERCULES";
            default: sstr = "AUTO    ";
        endcase
    end
    wire [7:0] schr = sstr[vcol * 8 +: 8];
    function [7:0] hxc(input [3:0] n);
        hxc = (n < 4'd10) ? (8'h30 + {4'd0, n}) : (8'h37 + {4'd0, n});
    endfunction
    // profile lines (11 characters): word1 = pf_stat of win_ctl
    wire [7:0]  pcur = 8'h30 + {4'd0, word1[3:0]};
    wire [7:0]  ptgt = 8'h30 + {4'd0, word1[11:8]};
    wire [87:0] pstr = (word1[3:0] == 4'd0) ? "0 DEFAULT  " : word1[4] ? {pcur, "          "} : {pcur, " EMPTY    "};   // used slot: the name follows at bcol 16
    wire [87:0] svstr = {ptgt, (word1[17:16] == 2'd1) ? " SAVED    " : word1[12] ? "          " : " FREE     "};
    wire [87:0] dstr = (word1[17:16] == 2'd2) ? "DELETED    " : (word1[3:0] != 4'd0 && word1[4]) ? "HOLD S2    " : "-          ";
    wire [7:0]  pcol = 8'd24 - bcol;                             // bcol 14..24
    wire [7:0]  pch = pstr[pcol * 8 +: 8];
    wire [7:0]  svch = svstr[pcol * 8 +: 8];
    wire [7:0]  dch = dstr[pcol * 8 +: 8];
    // names: small dual clock RAM with asynchronous read (changes only on button presses)
    reg [7:0] nmem [0:31];
    always @(posedge nm_clk) if (nm_we) nmem[nm_addr] <= nm_data;
    // timing: read and column decode one stage early (with bcol), the line condition is registered (constant along a line)
    reg [7:0]  nmch = 8'h20;
    reg        nm_col = 1'b0;                  // left block columns 16..31 = characters 0..15
    reg        short_col = 1'b0;               // left block columns up to 24: the fixed profile texts
    reg        nm_line = 1'b0;                 // this line shows a name
    always @(posedge clk) begin
        nmch      <= nmem[{rsel == 6'd10, xchr[3:0] - COL_L[3:0]}];          // line 10 = SAVE, else PROFILE
        nm_col    <= (xchr >= COL_L + 8'd16) && (xchr < COL_L + 8'd32);
        short_col <= (xchr <= COL_L + 8'd24);
        nm_line   <= (kind1 == K_PROF && word1[3:0] != 4'd0 && word1[4]) || (kind1 == K_SAVE && word1[12] && word1[17:16] != 2'd1);
    end
    // N OFFSET: word1[7:0] = set offset, [15:8] = offset in use, [16] = they differ ("40 > 48 ")
    wire [63:0] ostr = {hxc(word1[7:4]), hxc(word1[3:0]), word1[16] ? {" > ", hxc(word1[15:12]), hxc(word1[11:8]), " "} : "      "};
    wire [7:0]  och = ostr[vcol * 8 +: 8];
    // left block hex values, left aligned: X0 / Y0 (dbg rows 0 / 1) 4 digits, SCALE (row 4) 2 digits
    wire [7:0]  hend = (drow1 == 6'd4) ? 8'd15 : 8'd17;          // column of the last digit
    wire [7:0]  hidx = hend - bcol;                              // digit index from the right
    wire [31:0] lsh  = word1 >> {hidx[1:0], 2'b00};
    wire [6:0]  lch  = (bcol > hend) ? 7'h20 : (lsh[3:0] < 4'd10) ? (7'h30 + {3'd0, lsh[3:0]}) : (7'h37 + {3'd0, lsh[3:0]});
    // Y anchor as text: word1[0] = 0 TOP, 1 BOTTOM
    wire [63:0] astr = word1[0] ? "BOTTOM  " : "TOP     ";
    wire [7:0] achr = astr[vcol * 8 +: 8];
    // N AUTO as text: word1[10:8] = state (0 IDLE, 1 RUN, 2 DONE, 3 FAIL, 4 STOP), word1[7:0] = candidate (RUN) / found offset (DONE), hex
    reg [31:0] nst;
    always @(*) begin
        case (word1[10:8])
            3'd1:    nst = "RUN ";
            3'd2:    nst = "DONE";
            3'd3:    nst = "FAIL";
            3'd4:    nst = "STOP";
            default: nst = "IDLE";
        endcase
    end
    wire [63:0] nastr = (word1[10:8] == 3'd1 || word1[10:8] == 3'd2) ? {nst, 8'h20, hxc(word1[7:4]), hxc(word1[3:0]), 8'h20} : {nst, 32'h20202020};
    wire [7:0]  nachr = nastr[vcol * 8 +: 8];
    // sync frequencies: word1 = {valid, positive, 10'd0, 5 BCD digits} -> "+22.278 " (kHz) / "-60.54  " (Hz)
    wire [7:0]  sgn  = word1[30] ? "+" : "-";
    wire [63:0] hfs  = word1[31] ? {sgn, 4'h3, word1[19:16], 4'h3, word1[15:12], ".", 4'h3, word1[11:8], 4'h3, word1[7:4], 4'h3, word1[3:0], " "} : "--      ";
    wire [63:0] vfs  = word1[31] ? {sgn, 4'h3, word1[15:12], 4'h3, word1[11:8], ".", 4'h3, word1[7:4], 4'h3, word1[3:0], "  "} : "--      ";
    wire [7:0]  hfch = hfs[vcol * 8 +: 8];
    wire [7:0]  vfch = vfs[vcol * 8 +: 8];
    wire [31:0] nsh = word1 >> (vcol * 4);
    wire [3:0]  nib = nsh[3:0];
    always @(posedge clk) begin
        de2 <= de1; hs2 <= hs1; vs2 <= vs1; isbar2 <= isbar1; isframe2 <= isframe1; isimg2 <= isimg1; isgap2 <= isgap1;
        img_col  <= ixx1;
        cx2 <= cx1; cy2 <= cy1; bar2 <= bar1;
        if (!inblk || kind1 == K_NONE)
            code2 <= 7'h20;
        else if (bcol == 8'd0)
            code2 <= (!sel1 && page != 4'd0 && row1 == sl) ? 7'h3E : 7'h20;      // '>'
        else if (bcol <= 8'd12)
            code2 <= (kind1 == K_HINT) ? lab_p[6:0] : lab_s[6:0];
        else if (bcol == 8'd13 || kind1 == K_HINT)
            code2 <= 7'h20;
        else if (bcol >= BW && kind1 != K_PROF && kind1 != K_SAVE && kind1 != K_DEL)
            code2 <= 7'h20;                                      // other lines keep their 8 value characters
        else case (kind1)
            K_DET:   code2 <= mchr[6:0];
            K_SEL:   code2 <= schr[6:0];
            K_ANC:   code2 <= achr[6:0];
            K_NOFF:  code2 <= och[6:0];
            K_PROF:  code2 <= (nm_line && nm_col) ? nmch[6:0] : short_col ? pch[6:0] : 7'h20;
            K_SAVE:  code2 <= (nm_line && nm_col) ? nmch[6:0] : short_col ? svch[6:0] : 7'h20;
            K_DEL:   code2 <= short_col ? dch[6:0] : 7'h20;
            K_NA:    code2 <= nachr[6:0];
            K_HF:    code2 <= hfch[6:0];
            K_VF:    code2 <= vfch[6:0];
            default: code2 <= !sel1 ? lch : (nib < 4'd10) ? (7'h30 + {3'd0, nib}) : (7'h37 + {3'd0, nib});
        endcase
    end

    // ---- P3: font ROM address (ROM output registered -> P4) --------------------------------
    wire [10:0] faddr = {(code2 - 7'h20), cy2};
    wire [7:0]  fbyte;
    font_rom u_font (.clk(clk), .addr(faddr), .data(fbyte));
    reg        de3, hs3, vs3, isbar3, isframe3, isimg3, isgap3;
    reg [2:0]  cx3, bar3;
    always @(posedge clk) begin
        de3 <= de2; hs3 <= hs2; vs3 <= vs2; isbar3 <= isbar2; isframe3 <= isframe2; isimg3 <= isimg2; isgap3 <= isgap2;
        cx3 <= cx2; bar3 <= bar2;
    end

    // ---- P4/P5: pixel -------------------------------------------------------------------------
    reg        de4, hs4, vs4, isbar4, isframe4, isimg4, isgap4;
    reg [2:0]  cx4, bar4;
    reg [7:0]  fbyte4;
    reg [5:0]  img4;
    always @(posedge clk) begin
        de4 <= de3; hs4 <= hs3; vs4 <= vs3; isbar4 <= isbar3; isframe4 <= isframe3; isimg4 <= isimg3; isgap4 <= isgap3;
        fbyte4 <= fbyte; img4 <= img_data;
        cx4 <= cx3; bar4 <= bar3;
    end
    wire txt = fbyte4[3'd7 - cx4];

    reg [23:0] bar_rgb;
    always @(*) begin
        case (bar4)
            3'd0: bar_rgb = 24'hFFFFFF;   // white
            3'd1: bar_rgb = 24'hFFFF00;   // yellow
            3'd2: bar_rgb = 24'h00FFFF;   // cyan
            3'd3: bar_rgb = 24'h00FF00;   // green
            3'd4: bar_rgb = 24'hFF00FF;   // magenta
            3'd5: bar_rgb = 24'hFF0000;   // red
            3'd6: bar_rgb = 24'h0000FF;   // blue
            default: bar_rgb = 24'h000000;
        endcase
    end

    // CGA colours: channel = 0xAA*level + 0x55*I, colour 6 (R+G, no B, no I) is brown: G halved
    wire cR = img4[1], cG = img4[2], cB = img4[3], cI = img4[4];
    wire brown = cR & cG & ~cB & ~cI;
    wire [7:0] cga_r = (cR ? 8'hAA : 8'h00) + (cI ? 8'h55 : 8'h00);
    wire [7:0] cga_g = brown ? 8'h55 : ((cG ? 8'hAA : 8'h00) + (cI ? 8'h55 : 8'h00));
    wire [7:0] cga_b = (cB ? 8'hAA : 8'h00) + (cI ? 8'h55 : 8'h00);
    // EGA rgbRGB: img4 = {b, g, B, G, R, r} (DB9 pins 7, 6, 5, 4, 3, 2); each channel = 2 bits = 0, 0x55, 0xAA, 0xFF.  The brown of the default palette
    // (R = 1, g = 1) comes out as AA / 55 / 00 without a special case.
    function [7:0] lvl(input hi, input lo);
        lvl = {hi, lo} == 2'd0 ? 8'h00 : {hi, lo} == 2'd1 ? 8'h55 : {hi, lo} == 2'd2 ? 8'hAA : 8'hFF;
    endfunction
    wire [7:0] ega_r = lvl(img4[1], img4[0]);
    wire [7:0] ega_g = lvl(img4[2], img4[4]);
    wire [7:0] ega_b = lvl(img4[3], img4[5]);
    // monochrome: 0 = black, video = 0xAA, video + intensity = 0xFF (grey scale; MDA / Hercules)
    wire [7:0] mono_v = img4[5] ? (img4[4] ? 8'hFF : 8'hAA) : 8'h00;
    wire [7:0] img_r = mono_dec ? mono_v : ega_dec ? ega_r : cga_r;
    wire [7:0] img_g = mono_dec ? mono_v : ega_dec ? ega_g : cga_g;
    wire [7:0] img_b = mono_dec ? mono_v : ega_dec ? ega_b : cga_b;

    always @(posedge clk) begin
        de <= de4; hs <= hs4; vs <= vs4;
        if (!de4) begin
            {r, g, b} <= 24'h000000;
        end else if (show && isframe4) begin
            {r, g, b} <= 24'hFFFFFF;
        end else if (SHOW_BARS != 0 && show && isbar4) begin
            {r, g, b} <= bar_rgb;
        end else if (show && txt) begin
            {r, g, b} <= 24'hFFFFFF;          // text overlay on top of the picture (transparent background)
        end else if (isgap4) begin
            {r, g, b} <= 24'h000000;          // empty line between line pairs
        end else if (isimg4) begin
            {r, g, b} <= {img_r, img_g, img_b};
        end else begin
            {r, g, b} <= BG_RGB;
        end
    end
endmodule
