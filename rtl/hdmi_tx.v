// hdmi_tx.v - DVI-style TMDS transmitter for the Tang Nano 20K (GW2AR-18).
//   3 x tmds_encoder (blue carries HSYNC/VSYNC), clock channel, 4 x OSER10 (10:1, DDR),
//   4 x ELVDS_OBUF (pseudo differential), as used by the known-good TangCPC sample.
//   clk_pix  = pixel clock (74.25 MHz), clk_x5 = 5 x pixel clock (371.25 MHz), phase aligned
//   (clk_pix comes from a CLKDIV of clk_x5).
//   No InfoFrames / audio: monitors treat this as DVI (RGB, full range). Add the AVI InfoFrame later
//   if a monitor insists on HDMI (aspect ratio flag etc.).
`timescale 1ns/1ps
module hdmi_tx (
    input  wire       clk_pix,
    input  wire       clk_x5,
    input  wire       rst,           // synchronous to clk_pix, active high
    input  wire [7:0] r,
    input  wire [7:0] g,
    input  wire [7:0] b,
    input  wire       hs,
    input  wire       vs,
    input  wire       de,
    output wire       tmds_clk_p,
    output wire       tmds_clk_n,
    output wire [2:0] tmds_d_p,
    output wire [2:0] tmds_d_n
);
    wire [9:0] t_b, t_g, t_r;
    tmds_encoder u_enc_b (.clk(clk_pix), .d(b), .c({vs, hs}), .de(de), .q(t_b));
    tmds_encoder u_enc_g (.clk(clk_pix), .d(g), .c(2'b00),    .de(de), .q(t_g));
    tmds_encoder u_enc_r (.clk(clk_pix), .d(r), .c(2'b00),    .de(de), .q(t_r));

    // clock channel: 5 low bits then 5 high bits per pixel (bit 0 is sent first)
    wire [9:0] t_c = 10'b1111100000;

    wire [3:0] ser;
    OSER10 u_ser_b (.Q(ser[0]), .D0(t_b[0]), .D1(t_b[1]), .D2(t_b[2]), .D3(t_b[3]), .D4(t_b[4]),
                    .D5(t_b[5]), .D6(t_b[6]), .D7(t_b[7]), .D8(t_b[8]), .D9(t_b[9]),
                    .PCLK(clk_pix), .FCLK(clk_x5), .RESET(rst));
    OSER10 u_ser_g (.Q(ser[1]), .D0(t_g[0]), .D1(t_g[1]), .D2(t_g[2]), .D3(t_g[3]), .D4(t_g[4]),
                    .D5(t_g[5]), .D6(t_g[6]), .D7(t_g[7]), .D8(t_g[8]), .D9(t_g[9]),
                    .PCLK(clk_pix), .FCLK(clk_x5), .RESET(rst));
    OSER10 u_ser_r (.Q(ser[2]), .D0(t_r[0]), .D1(t_r[1]), .D2(t_r[2]), .D3(t_r[3]), .D4(t_r[4]),
                    .D5(t_r[5]), .D6(t_r[6]), .D7(t_r[7]), .D8(t_r[8]), .D9(t_r[9]),
                    .PCLK(clk_pix), .FCLK(clk_x5), .RESET(rst));
    OSER10 u_ser_c (.Q(ser[3]), .D0(t_c[0]), .D1(t_c[1]), .D2(t_c[2]), .D3(t_c[3]), .D4(t_c[4]),
                    .D5(t_c[5]), .D6(t_c[6]), .D7(t_c[7]), .D8(t_c[8]), .D9(t_c[9]),
                    .PCLK(clk_pix), .FCLK(clk_x5), .RESET(rst));

    ELVDS_OBUF u_ob_b (.I(ser[0]), .O(tmds_d_p[0]), .OB(tmds_d_n[0]));
    ELVDS_OBUF u_ob_g (.I(ser[1]), .O(tmds_d_p[1]), .OB(tmds_d_n[1]));
    ELVDS_OBUF u_ob_r (.I(ser[2]), .O(tmds_d_p[2]), .OB(tmds_d_n[2]));
    ELVDS_OBUF u_ob_c (.I(ser[3]), .O(tmds_clk_p),  .OB(tmds_clk_n));
endmodule
