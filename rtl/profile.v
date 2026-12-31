// profile.v - per card profile slots.  Clock: capture clock.
// The RAM mirrors the flash area at 0x700000 (pf_flash.v), word address = byte offset / 4:
//   header (words 0..15):  word 0 = "TTLP" (bytes 54 54 4C 50), word 1: byte 4 = version 1, byte 5 = selected profile
//   slot n = 1..8 (words 16 n .. 16 n + 15, address 0x700000 + 64 n):
//     words 0..3   name, 16 characters, shown in the OSD; a 00 byte ends it.  Empty name: SAVE writes "PROFILE n".  Kept on SAVE,
//                  cleared on DELETE
//     words 4..7   modes 1 CGA/EGA, 2 EGA2, 3 MDA / Hercules text, 4 Hercules graphics.  Mode word, byte 0 first:
//                  [7:0] nx (X0 = 64 + 4 nx)   [15:8] ny (Y0 = 2 ny)   [18:16] scale preset (2, 4, 5, 6)  [19] anchor BOTTOM
//                  [22:20] MODE SELECT (0..4)  [23] slot in use   [31:24] N offset (signed).  MODE SELECT / in use: mode 1 word only.
//     words 8 / 9  [23:0] line period (t16) the N offset of CGA/EGA / EGA2 was set at, 0 = never set (n_scale.v)
//     words 10..15 spare
// Slot 0 = DEFAULT: built in.  The win_ctl registers are the working settings.
//   start: header invalid -> RAM cleared (flash untouched); slots with out of range values count as empty; the selected slot is loaded
//          if it exists, else the defaults stay.
//   load : slot 0 -> defaults; used slot -> its values; empty slot -> nothing
//   save : working settings -> slot, selected, flash written
//   del  : slot cleared, defaults loaded and selected, flash written
//   sel  : (PROFILE page) the selection is written SEL_CYC clocks after the last step, if the slot exists
`timescale 1ns/1ps
module profile #(
    parameter [27:0] SEL_CYC = 28'd268000000     // about 2.2 s
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        load,          // pulses, one at a time
    input  wire        save,
    input  wire        del,
    input  wire [3:0]  slot,
    input  wire [31:0] w1, w2, w3, w4, // working settings of modes 1..4 as mode words
    input  wire [31:0] w5,            // line period of the CGA/EGA N offset in [23:0]
    input  wire [31:0] w6,            // line period of the EGA2 N offset
    output reg  [5:0]  ld_en,         // one-hot: ld_data is valid for mode 1..4 / word 8 / word 9
    output reg  [31:0] ld_data,
    output reg  [15:0] used,          // bit n = slot n holds a profile
    output reg         boot,          // pulse after the start: boot_slot is the selected profile
    output reg  [3:0]  boot_slot,
    output reg         no_data,       // 1 = the flash held no valid header at the start
    // pf_flash
    input  wire        fl_loaded,
    input  wire        fl_we,
    input  wire        fl_req,
    output reg         fl_ack,
    input  wire [7:0]  fl_idx,
    input  wire [31:0] fl_wdata,
    output wire [31:0] fl_rdata,
    output reg         dirty,
    input  wire        dirty_ack,
    // names for the OSD: the two shown slots are copied over and over into a 32 character RAM in dbg_overlay
    input  wire [3:0]  nm_cur,        // selected profile   -> characters 0..15
    input  wire [3:0]  nm_tgt,        // SAVE target        -> characters 16..31
    output reg         nm_we,
    output reg  [4:0]  nm_addr,
    output reg  [7:0]  nm_data
);
    localparam [31:0] DEF1 = {8'h00, 8'h04, 8'd7, 8'd40},   // CGA/EGA: x0 224, y0 14, scale 4, TOP
                      DEF2 = {8'h18, 8'h0D, 8'd7, 8'd22},   // EGA2:    x0 152, scale 5, BOTTOM, N offset 0x18
                      DEF3 = {8'h00, 8'h05, 8'd7, 8'd36},   // MDA:     x0 208, scale 5, TOP
                      DEF4 = {8'h00, 8'h05, 8'd7, 8'd36},   // Hercules graphics
                      DEF5 = 32'd0,                          // no CGA/EGA line period
                      DEF6 = 32'd0;                          // no EGA2 line period
    localparam [31:0] MAGIC = 32'h504C5454;

    function [31:0] defname(input [3:0] s, input [1:0] wd);      // "PROFILE n", little endian
        case (wd)
            2'd0:    defname = 32'h464F5250;                     // "PROF"
            2'd1:    defname = 32'h20454C49;                     // "ILE "
            2'd2:    defname = {24'd0, 4'h3, s};                 // digit
            default: defname = 32'd0;
        endcase
    endfunction

    reg [31:0] mem [0:255];
    reg [31:0] din = 32'd0, dout = 32'd0;
    reg [7:0]  addr = 8'd0;
    reg        we = 1'b0;
    always @(posedge clk) begin
        if (we) mem[addr] <= din;
        dout <= mem[addr];
    end
    assign fl_rdata = dout;

    localparam [4:0] S_BOOT = 5'd0, S_HDR = 5'd1, S_HDR1 = 5'd2, S_WIPE = 5'd3, S_WHDR = 5'd4, S_CHK = 5'd5, S_SEL = 5'd6,
                     S_IDLE = 5'd7, S_WR = 5'd8, S_RD = 5'd9, S_CLR = 5'd10, S_PTR = 5'd11, S_FL = 5'd12,
                     S_NM = 5'd13, S_NMB = 5'd14, S_NCHK = 5'd15, S_NWR = 5'd16, S_NMD = 5'd17;
    reg [2:0]  ni = 3'd0;             // name copier: bit 2 = cur / tgt, bits 1..0 = word
    reg [1:0]  nb = 2'd0;             // byte
    reg [31:0] nsh = 32'd0;
    reg        ndef = 1'b0, nend = 1'b0;
    initial begin nm_we = 1'b0; nm_addr = 5'd0; nm_data = 8'h20; end
    // timing: the name copier takes one small step per clock (speed does not matter here)
    reg [3:0]  nsl = 4'd0;            // slot being copied
    reg        dz = 1'b0;             // first name byte of dout is 0
    reg [1:0]  ph = 2'd0;             // step per character
    reg [7:0]  cb = 8'd0;             // character
    reg        cz = 1'b0, cbad = 1'b0;
    always @(posedge clk) dz <= (dout[7:0] == 8'd0);
    reg [4:0] st = S_BOOT;
    reg [1:0] w = 2'd0;               // RAM read wait
    reg [2:0] m = 3'd0;               // 0..5 -> words 4..9
    reg [3:0] sl = 4'd0, k = 4'd0;
    reg [8:0] c = 9'd0;
    reg       dflt = 1'b0, ok = 1'b0;
    reg       p_load = 1'b0, p_save = 1'b0, p_del = 1'b0;
    reg [3:0] p_slot = 4'd0;
    reg       tm_on = 1'b0, tm_hit = 1'b0, tm_end = 1'b0;
    reg [27:0] tm = 28'd0;
    reg [3:0] sel_slot = 4'd0;        // last step on the PROFILE page
    reg [3:0] ptr = 4'd0;             // selection in the header
    initial begin ld_en = 6'd0; ld_data = 32'd0; used = 16'd0; boot = 1'b0; boot_slot = 4'd0; no_data = 1'b0; fl_ack = 1'b0; dirty = 1'b0; end

    wire scale_ok = dout[18:16] == 3'd2 || dout[18:16] == 3'd4 || dout[18:16] == 3'd5 || dout[18:16] == 3'd6;

    always @(posedge clk) begin
        we <= 1'b0; ld_en <= 6'd0; boot <= 1'b0; fl_ack <= 1'b0; nm_we <= 1'b0;
        if (dirty_ack) dirty <= 1'b0;
        tm_end <= !load && tm_on && (tm == SEL_CYC);
        // commands are kept until the sequencer is free (the flash may be reading words)
        if (load) begin p_load <= 1'b1; p_slot <= slot; tm_on <= 1'b1; tm <= 28'd0; sel_slot <= slot; end
        else if (tm_on) begin
            tm <= tm + 1'b1;
            if (tm_end) begin tm_on <= 1'b0; tm_hit <= 1'b1; end
        end
        if (save) begin p_save <= 1'b1; p_slot <= slot; tm_on <= 1'b0; tm_hit <= 1'b0; end
        if (del)  begin p_del  <= 1'b1; p_slot <= slot; tm_on <= 1'b0; tm_hit <= 1'b0; end

        if (rst) begin
            st <= S_BOOT; dirty <= 1'b0; used <= 16'd0; p_load <= 1'b0; p_save <= 1'b0; p_del <= 1'b0; tm_on <= 1'b0; tm_hit <= 1'b0;
        end else case (st)
            S_BOOT: begin                                   // the flash fills the RAM
                if (fl_we) begin addr <= fl_idx; din <= fl_wdata; we <= 1'b1; end
                else if (fl_loaded && !we) begin addr <= 8'd0; w <= 2'd0; st <= S_HDR; end
            end
            S_HDR: begin                                    // word 0
                w <= w + 1'b1;
                if (w == 2'd2) begin ok <= (dout == MAGIC); addr <= 8'd1; w <= 2'd0; st <= S_HDR1; end
            end
            S_HDR1: begin                                   // word 1: version, selection
                w <= w + 1'b1;
                if (w == 2'd2) begin
                    w <= 2'd0; c <= 9'd0; sl <= 4'd1; m <= 3'd0;
                    if (ok && dout[7:0] == 8'd1) begin ptr <= (dout[15:8] <= 8'd8) ? dout[11:8] : 4'd0; st <= S_CHK; addr <= 8'd20; end
                    else begin ptr <= 4'd0; no_data <= 1'b1; st <= S_WIPE; end
                end
            end
            S_WIPE: begin
                addr <= c[7:0]; din <= 32'd0; we <= 1'b1; c <= c + 1'b1;
                if (c == 9'd255) begin c <= 9'd0; st <= S_WHDR; end
            end
            S_WHDR: begin
                addr <= {7'd0, c[0]}; din <= c[0] ? 32'd1 : MAGIC; we <= 1'b1; c <= c + 1'b1;
                if (c[0]) st <= S_SEL;
            end
            S_CHK: begin                                    // slot sl, mode words m = 0..3
                w <= w + 1'b1;
                if (w == 2'd2) begin
                    w <= 2'd0;
                    if (m == 3'd0) ok <= dout[23] && scale_ok && dout[22:20] <= 3'd4;
                    else           ok <= ok && scale_ok;
                    if (m == 3'd3) begin
                        used[sl] <= ok && scale_ok;
                        m <= 3'd0; sl <= sl + 1'b1;
                        addr <= {sl + 4'd1, 4'd4};
                        if (sl == 4'd8) st <= S_SEL;
                    end else begin
                        m <= m + 1'b1;
                        addr <= {sl, {1'b0, m} + 4'd5};
                    end
                end
            end
            S_SEL: begin
                boot <= 1'b1; w <= 2'd0; m <= 3'd0;
                if (ptr != 4'd0 && used[ptr]) begin boot_slot <= ptr; sl <= ptr; dflt <= 1'b0; st <= S_RD; end
                else begin boot_slot <= 4'd0; st <= S_IDLE; end
            end
            S_IDLE: begin
                m <= 3'd0; w <= 2'd0; k <= 4'd0;
                if (p_save) begin
                    p_save <= 1'b0; sl <= p_slot;
                    if (p_slot != 4'd0) st <= S_WR;
                end else if (p_del) begin
                    p_del <= 1'b0; sl <= p_slot;
                    if (p_slot != 4'd0) st <= S_CLR;
                end else if (p_load) begin
                    p_load <= 1'b0; sl <= p_slot; dflt <= (p_slot == 4'd0);
                    if (p_slot == 4'd0 || used[p_slot]) st <= S_RD;
                end else if (tm_hit) begin
                    tm_hit <= 1'b0;
                    if (sel_slot != ptr && (sel_slot == 4'd0 || used[sel_slot])) begin ptr <= sel_slot; st <= S_PTR; end
                end else if (fl_req && !fl_ack) begin addr <= fl_idx; st <= S_FL; end
                else begin nsl <= ni[2] ? nm_tgt : nm_cur; st <= S_NM; end          // idle: copy the next name word
            end
            S_NM: begin                                     // address, RAM, dz, then take the word
                w <= w + 1'b1;
                if (w == 2'd0) addr <= {nsl, 2'b00, ni[1:0]};
                if (w == 2'd3) begin
                    if (ni[1:0] == 2'd0) begin ndef <= dz; nend <= 1'b0; end
                    nsh <= dout; w <= 2'd0; nb <= 2'd0; ph <= 2'd0; st <= S_NMD;
                end
            end
            S_NMD: begin                                    // empty name: the default instead
                if (ndef) nsh <= defname(nsl, ni[1:0]);
                st <= S_NMB;
            end
            S_NMB: begin                                    // 4 characters; blank after the end and for non printable bytes
                ph <= ph + 1'b1;
                if (ph == 2'd0) cb <= nsh[7:0];
                if (ph == 2'd1) begin cz <= (cb == 8'd0); cbad <= (cb[7:5] == 3'd0) || cb[7] || (cb == 8'h7F); end
                if (ph == 2'd2) begin
                    nm_we <= 1'b1; nm_addr <= {ni, nb};
                    nm_data <= (nend || cz || cbad) ? 8'h20 : cb;
                    nend <= nend || cz;
                end
                if (ph == 2'd3) begin
                    ph <= 2'd0; nsh <= {8'd0, nsh[31:8]}; nb <= nb + 1'b1;
                    if (nb == 2'd3) begin ni <= ni + 1'b1; st <= S_IDLE; end
                end
            end
            S_FL: begin                                     // one word for the flash writer
                w <= w + 1'b1;
                if (w == 2'd1) begin fl_ack <= 1'b1; st <= S_IDLE; end
            end
            S_WR: begin                                     // 6 words, one per 2 clocks
                if (!w[0]) begin
                    addr <= {sl, {1'b0, m} + 4'd4};
                    if (m == 3'd0)      din <= w1;
                    else if (m == 3'd1) din <= w2;
                    else if (m == 3'd2) din <= w3;
                    else if (m == 3'd3) din <= w4;
                    else if (m == 3'd4) din <= w5;
                    else                din <= w6;
                    we <= 1'b1; w <= 2'd1;
                end else begin
                    w <= 2'd0; m <= m + 1'b1;
                    if (m == 3'd5) begin used[sl] <= 1'b1; ptr <= sl; st <= S_NCHK; end
                end
            end
            S_NCHK: begin                                   // a slot without a name gets "PROFILE n"
                w <= w + 1'b1;
                if (w == 2'd0) addr <= {sl, 4'd0};
                if (w == 2'd3) begin w <= 2'd0; k <= 4'd0; st <= dz ? S_NWR : S_PTR; end
            end
            S_NWR: begin
                addr <= {sl, 2'b00, k[1:0]}; din <= defname(sl, k[1:0]); we <= 1'b1; k <= k + 1'b1;
                if (k[1:0] == 2'd3) st <= S_PTR;
            end
            S_CLR: begin                                    // all 16 words of the slot
                addr <= {sl, k}; din <= 32'd0; we <= 1'b1; k <= k + 1'b1;
                if (k == 4'd15) begin used[sl] <= 1'b0; ptr <= 4'd0; st <= S_PTR; dflt <= 1'b1; p_load <= 1'b1; p_slot <= 4'd0; end
            end
            S_PTR: begin                                    // header word 1, then the flash is written
                addr <= 8'd1; din <= {16'd0, 4'd0, ptr, 8'd1}; we <= 1'b1; dirty <= 1'b1; st <= S_IDLE;
            end
            S_RD: begin
                w <= w + 1'b1;
                if (w == 2'd0) addr <= {sl, {1'b0, m} + 4'd4};
                if (w == 2'd3) begin
                    if (!dflt)          ld_data <= dout;
                    else if (m == 3'd0) ld_data <= DEF1;
                    else if (m == 3'd1) ld_data <= DEF2;
                    else if (m == 3'd2) ld_data <= DEF3;
                    else if (m == 3'd3) ld_data <= DEF4;
                    else if (m == 3'd4) ld_data <= DEF5;
                    else                ld_data <= DEF6;
                    ld_en <= 6'd1 << m;
                    m <= m + 1'b1;
                    if (m == 3'd5) st <= S_IDLE;
                end
            end
            default: st <= S_IDLE;
        endcase
    end
endmodule
