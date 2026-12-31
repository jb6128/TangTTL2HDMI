// input_sync.v - synchroniser, glitch filter and polarity-agnostic sync
// normalisation for the 8 DB9 inputs.
//
//   in_raw[0] DB9-2  (EGA r)        in_raw[4] DB9-6 (I / g / Intensity)
//   in_raw[1] DB9-3  (R)            in_raw[5] DB9-7 (EGA b / MDA video)
//   in_raw[2] DB9-4  (G)            in_raw[6] DB9-8 (HSYNC)
//   in_raw[3] DB9-5  (B)            in_raw[7] DB9-9 (VSYNC)
//
// All inputs: 2-FF synchroniser, then 3-sample majority vote (kills single
// sample glitches / ringing).  Sync polarity is detected by measuring the two
// level durations: the SHORTER level is the pulse (works for H+/H-/V+/V-).
`timescale 1ns/1ps

module sync_pol #(
    parameter W = 24
)(
    input  wire clk,
    input  wire rst,
    input  wire s,
    output reg  pol_hi,      // 1 = pulse is the high level
    output wire pulse,       // normalised: 1 during the sync pulse
    output wire present,     // 1 while edges keep arriving
    output wire [W-1:0] hi_o, // length of the last HIGH level (clocks)
    output wire [W-1:0] lo_o  // length of the last LOW level (clocks)
);
    reg         s_d;
    reg [W-1:0] cnt;
    reg [W-1:0] hi_len, lo_len;
    reg         hi_ok, lo_ok;

    always @(posedge clk) begin
        if (rst) begin
            s_d <= 1'b0; cnt <= {W{1'b0}};
            hi_len <= {W{1'b0}}; lo_len <= {W{1'b0}};
            hi_ok <= 1'b0; lo_ok <= 1'b0; pol_hi <= 1'b1;
        end else begin
            s_d <= s;
            if (s & ~s_d) begin             // rising edge: low level ended
                lo_len <= cnt; lo_ok <= 1'b1; cnt <= {W{1'b0}};
            end else if (~s & s_d) begin    // falling edge: high level ended
                hi_len <= cnt; hi_ok <= 1'b1; cnt <= {W{1'b0}};
            end else if (~&cnt) begin
                cnt <= cnt + 1'b1;
            end
            if (hi_ok & lo_ok) pol_hi <= (hi_len < lo_len);
        end
    end

    assign pulse   = pol_hi ? s : ~s;
    assign hi_o    = hi_len;
    assign lo_o    = lo_len;
    assign present = ~cnt[W-1];             // < 2^(W-1) clocks since last edge
endmodule


module input_sync (
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] in_raw,
    output reg  [5:0] pix_f,        // filtered video bits (in_raw[5:0])
    output wire       hs,           // normalised HSYNC pulse (active high)
    output wire       vs,           // normalised VSYNC pulse (active high)
    output wire       hs_pol,
    output wire       vs_pol,
    output wire       sync_ok,      // both syncs present
    output wire [23:0] vs_hi,       // diagnostics: last VSYNC high / low level length (clocks)
    output wire [23:0] vs_lo
);
    reg [7:0] s1, s2, s3, s4;
    reg       hs_f, vs_f;

    always @(posedge clk) begin
        s1 <= in_raw;
        s2 <= s1;
        s3 <= s2;
        s4 <= s3;
    end

    wire [7:0] maj = (s2 & s3) | (s3 & s4) | (s2 & s4);

    always @(posedge clk) begin
        pix_f <= maj[5:0];
        hs_f  <= maj[6];
        vs_f  <= maj[7];
    end

    wire hs_present, vs_present;

    sync_pol #(.W(24)) u_hpol (.clk(clk), .rst(rst), .s(hs_f),
        .pol_hi(hs_pol), .pulse(hs), .present(hs_present), .hi_o(), .lo_o());
    sync_pol #(.W(24)) u_vpol (.clk(clk), .rst(rst), .s(vs_f),
        .pol_hi(vs_pol), .pulse(vs), .present(vs_present), .hi_o(vs_hi), .lo_o(vs_lo));

    assign sync_ok = hs_present & vs_present;
endmodule
