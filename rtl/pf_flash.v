// pf_flash.v - reads and writes the profile area of the on board SPI flash (64 Mbit).  Clock: capture clock.
// Only one 4 KB sector at BASE (0x700000) is ever erased or programmed; the bitstream sits at 0x000000.
// Image = words 0 .. 143 of the profile RAM (576 bytes: header 64 + 8 slots of 64), little endian bytes.
//   start  : wait, release power down (AB), read JEDEC id (9F), read the image (03) into the RAM, then `loaded`
//   flush  : when `dirty`: write enable (06), sector erase (20), 3 page programs (02), then read back and compare
//   Busy polling with 05; after TMO clocks the write is given up (state E).
// SPI mode 0, SCK = clk / 8 (15.5 MHz).  The clock simply pauses while a word is fetched from the RAM.
// state: 0 reading, 1 read done, 3 writing, 4 written and verified, E write failed (profile.v reports 2 = no valid data).
`timescale 1ns/1ps
module pf_flash #(
    parameter [23:0] BASE     = 24'h700000,
    parameter [27:0] BOOT_CYC = 28'd1237500,     // 10 ms before the first access
    parameter [27:0] PD_CYC   = 28'd12375,       // 100 us after AB
    parameter [27:0] TMO      = 28'd250000000    // about 2 s for erase / program
)(
    input  wire        clk,
    input  wire        rst,
    // profile RAM port (profile.v)
    output reg         ld_we,          // pulse: word ld_idx <= ld_data (start)
    output reg         rd_req,         // level: want word ld_idx
    input  wire        rd_ack,         // pulse: rd_data valid
    input  wire [31:0] rd_data,
    output reg  [7:0]  idx,
    output reg  [31:0] ld_data,
    output reg         loaded,         // 1 = image read
    input  wire        dirty,          // level: RAM differs from the flash
    output reg         dirty_ack,      // pulse: flush started
    output reg  [3:0]  state,
    output reg  [23:0] jedec,
    // flash pins
    output reg         sck,
    output reg         cs_n,
    output reg         mosi,
    input  wire        miso
);
    localparam [7:0] NW = 8'd144;

    // ---- byte engine: go + tx -> done + rx -----------------------------------
    reg       go = 1'b0, run = 1'b0, done = 1'b0;
    reg [7:0] tx = 8'd0, sh = 8'd0, rx = 8'd0;
    reg [2:0] ph = 3'd0, bn = 3'd0;
    reg       mi = 1'b0;
    initial begin sck = 1'b0; mosi = 1'b0; end
    always @(posedge clk) begin
        mi   <= miso;
        done <= 1'b0;
        if (rst) begin
            run <= 1'b0; sck <= 1'b0;
        end else if (!run) begin
            if (go) begin run <= 1'b1; ph <= 3'd0; bn <= 3'd0; sh <= tx; mosi <= tx[7]; end
        end else begin
            ph <= ph + 1'b1;
            if (ph == 3'd3) sck <= 1'b1;
            if (ph == 3'd7) begin
                sck <= 1'b0;
                rx  <= {rx[6:0], mi};
                sh  <= {sh[6:0], 1'b0};
                mosi <= sh[6];
                bn  <= bn + 1'b1;
                if (bn == 3'd7) begin run <= 1'b0; done <= 1'b1; end
            end
        end
    end

    // ---- sequencer ------------------------------------------------------------
    localparam [4:0] Q_BOOT = 5'd0, Q_PD = 5'd1, Q_PDW = 5'd2, Q_ID = 5'd3, Q_RDCMD = 5'd4, Q_RDB = 5'd5, Q_IDLE = 5'd6,
                     Q_WREN = 5'd7, Q_ERASE = 5'd8, Q_POLL = 5'd9, Q_POLL2 = 5'd10, Q_PWREN = 5'd11, Q_PCMD = 5'd12,
                     Q_PGET = 5'd13, Q_PB = 5'd14, Q_CSUP = 5'd15, Q_SEND = 5'd16, Q_VGET = 5'd17, Q_VCHK = 5'd18, Q_FAIL = 5'd19;
    reg [4:0]  q = Q_BOOT, ret = Q_BOOT, after = Q_BOOT;
    reg [27:0] t = 28'd0;
    reg [31:0] word = 32'd0;
    reg [1:0]  bi = 2'd0;               // byte in word
    reg [1:0]  hb = 2'd0;               // command header byte
    reg [1:0]  page = 2'd0;
    reg        prog = 1'b0;             // 0 = erasing, 1 = programming
    reg        verify = 1'b0;
    reg        bad = 1'b0;
    reg [31:0] cmd = 32'd0;             // command + address, most significant byte first
    reg [2:0]  ncmd = 3'd0;
    reg [3:0]  gap = 4'd0;
    initial begin cs_n = 1'b1; ld_we = 1'b0; rd_req = 1'b0; idx = 8'd0; ld_data = 32'd0; loaded = 1'b0; dirty_ack = 1'b0; state = 4'd0; jedec = 24'd0; end

    // long comparisons are registered (timing); t is held at 0 before each wait
    reg hit_boot = 1'b0, hit_pd = 1'b0, hit_tmo = 1'b0;
    always @(posedge clk) begin
        hit_boot <= (t == BOOT_CYC);
        hit_pd   <= (t == PD_CYC);
        hit_tmo  <= (t >= TMO);
    end

    // send `ncmd` bytes of `cmd` with CS low, then continue at `ret`
    always @(posedge clk) begin
        go <= 1'b0; ld_we <= 1'b0; dirty_ack <= 1'b0;
        if (rst) begin
            q <= Q_BOOT; t <= 28'd0; cs_n <= 1'b1; rd_req <= 1'b0; loaded <= 1'b0; state <= 4'd0;
        end else case (q)
            Q_BOOT: begin
                t <= t + 1'b1;
                if (hit_boot) begin cmd <= {8'hAB, 24'd0}; ncmd <= 3'd1; ret <= Q_CSUP; after <= Q_PDW; q <= Q_SEND; hb <= 2'd0; end
            end
            Q_SEND: begin                                   // command bytes
                cs_n <= 1'b0;
                if (ncmd == 3'd0) q <= ret;
                else if (!run && !go && !done) begin tx <= cmd[31:24]; go <= 1'b1; end
                else if (done) begin cmd <= {cmd[23:0], 8'd0}; ncmd <= ncmd - 1'b1; end
            end
            Q_CSUP: begin                                   // end of command: CS high for 16 clocks
                cs_n <= 1'b1; gap <= gap + 1'b1; t <= 28'd0;
                if (gap == 4'd15) q <= after;
            end
            Q_PDW: begin
                t <= t + 1'b1;
                if (hit_pd) begin cmd <= {8'h9F, 24'd0}; ncmd <= 3'd1; ret <= Q_ID; q <= Q_SEND; bi <= 2'd0; end
            end
            Q_ID: begin                                     // 3 id bytes
                if (!run && !go && !done) begin tx <= 8'h00; go <= 1'b1; end
                else if (done) begin
                    jedec <= {jedec[15:0], rx}; bi <= bi + 1'b1;
                    if (bi == 2'd2) begin after <= Q_RDCMD; q <= Q_CSUP; end
                end
            end
            Q_RDCMD: begin                                  // read the image (also used to verify)
                cmd <= {8'h03, BASE}; ncmd <= 3'd4; idx <= 8'd0; bi <= 2'd0; ret <= Q_RDB; q <= Q_SEND;
            end
            Q_RDB: begin
                if (!run && !go && !done) begin tx <= 8'h00; go <= 1'b1; end
                else if (done) begin
                    word <= {rx, word[31:8]}; bi <= bi + 1'b1;
                    if (bi == 2'd3) q <= Q_VGET;
                end
            end
            Q_VGET: begin                                   // a word has been read
                if (!verify) begin ld_data <= word; ld_we <= 1'b1; q <= Q_VCHK; end
                else begin
                    rd_req <= 1'b1;
                    if (rd_ack) begin rd_req <= 1'b0; if (rd_data != word) bad <= 1'b1; q <= Q_VCHK; end
                end
            end
            Q_VCHK: if (!ld_we) begin                       // ld_idx was used: next word
                if (idx == NW - 8'd1) begin
                    q <= Q_CSUP;
                    if (!verify) begin loaded <= 1'b1; state <= 4'd1; after <= Q_IDLE; end
                    else begin state <= bad ? 4'hE : 4'd4; verify <= 1'b0; after <= Q_IDLE; end
                end else begin idx <= idx + 1'b1; q <= Q_RDB; end
            end
            Q_IDLE: if (dirty) begin
                dirty_ack <= 1'b1; state <= 4'd3; bad <= 1'b0; prog <= 1'b0; page <= 2'd0;
                q <= Q_WREN;
            end
            Q_WREN: begin cmd <= {8'h06, 24'd0}; ncmd <= 3'd1; ret <= Q_CSUP; after <= prog ? Q_PCMD : Q_ERASE; q <= Q_SEND; end
            Q_ERASE: begin cmd <= {8'h20, BASE}; ncmd <= 3'd4; ret <= Q_CSUP; after <= Q_POLL; q <= Q_SEND; t <= 28'd0; end
            Q_POLL: begin cmd <= {8'h05, 24'd0}; ncmd <= 3'd1; ret <= Q_POLL2; q <= Q_SEND; end
            Q_POLL2: begin                                  // status register: bit 0 = busy
                t <= t + 1'b1;
                if (hit_tmo) q <= Q_FAIL;
                else if (!run && !go && !done) begin tx <= 8'h00; go <= 1'b1; end
                else if (done && !rx[0]) begin
                    q <= Q_CSUP;
                    if (!prog) begin prog <= 1'b1; page <= 2'd0; idx <= 8'd0; after <= Q_WREN; end
                    else if (page == 2'd2) begin verify <= 1'b1; after <= Q_RDCMD; end
                    else begin page <= page + 1'b1; idx <= idx + 1'b1; after <= Q_WREN; end
                end
            end
            Q_PCMD: begin cmd <= {8'h02, BASE[23:10], page, 8'd0}; ncmd <= 3'd4; ret <= Q_PGET; q <= Q_SEND; end
            Q_PGET: begin
                rd_req <= 1'b1; bi <= 2'd0;
                if (rd_ack) begin rd_req <= 1'b0; word <= rd_data; q <= Q_PB; end
            end
            Q_PB: begin
                if (!run && !go && !done) begin tx <= word[7:0]; go <= 1'b1; end
                else if (done) begin
                    word <= {8'd0, word[31:8]}; bi <= bi + 1'b1;
                    if (bi == 2'd3) begin
                        if (idx[5:0] == 6'd63 || idx == NW - 8'd1) begin q <= Q_CSUP; after <= Q_POLL; t <= 28'd0; end
                        else begin idx <= idx + 1'b1; q <= Q_PGET; end
                    end
                end
            end
            Q_FAIL: begin state <= 4'hE; prog <= 1'b0; verify <= 1'b0; after <= Q_IDLE; q <= Q_CSUP; end
            default: q <= Q_BOOT;
        endcase
    end
endmodule
