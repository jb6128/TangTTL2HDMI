// tmds_encoder.v - DVI/HDMI TMDS 8b/10b encoder (own implementation of the public DVI 1.0
// algorithm), two pipeline stages: (1) transition-minimised 9-bit word, (2) DC balancing.
// Latency 2 clocks. During blanking (de = 0) the 2-bit control value c is sent as a control token.
`timescale 1ns/1ps
module tmds_encoder (
    input  wire       clk,
    input  wire [7:0] d,
    input  wire [1:0] c,
    input  wire       de,
    output reg  [9:0] q
);
    function [3:0] ones8;
        input [7:0] v;
        integer i;
        begin
            ones8 = 4'd0;
            for (i = 0; i < 8; i = i + 1) ones8 = ones8 + v[i];
        end
    endfunction

    // ---- stage 1: q_m ------------------------------------------------------
    wire [3:0] n1d = ones8(d);
    wire       use_xnor = (n1d > 4'd4) || (n1d == 4'd4 && !d[0]);
    wire [8:0] qm_w;
    assign qm_w[0] = d[0];
    assign qm_w[1] = use_xnor ? ~(qm_w[0] ^ d[1]) : (qm_w[0] ^ d[1]);
    assign qm_w[2] = use_xnor ? ~(qm_w[1] ^ d[2]) : (qm_w[1] ^ d[2]);
    assign qm_w[3] = use_xnor ? ~(qm_w[2] ^ d[3]) : (qm_w[2] ^ d[3]);
    assign qm_w[4] = use_xnor ? ~(qm_w[3] ^ d[4]) : (qm_w[3] ^ d[4]);
    assign qm_w[5] = use_xnor ? ~(qm_w[4] ^ d[5]) : (qm_w[4] ^ d[5]);
    assign qm_w[6] = use_xnor ? ~(qm_w[5] ^ d[6]) : (qm_w[5] ^ d[6]);
    assign qm_w[7] = use_xnor ? ~(qm_w[6] ^ d[7]) : (qm_w[6] ^ d[7]);
    assign qm_w[8] = ~use_xnor;

    reg [8:0] qm;
    reg [1:0] c_r;
    reg       de_r;
    always @(posedge clk) begin
        qm <= qm_w; c_r <= c; de_r <= de;
    end

    // ---- stage 2: DC balance -------------------------------------------------
    wire [3:0]        n1q  = ones8(qm[7:0]);
    // dif2 = N1 - N0 = 2*N1 - 8
    wire signed [5:0] dif2 = ($signed({2'b00, n1q}) <<< 1) - 6'sd8;

    reg signed [5:0] cnt;
    always @(posedge clk) begin
        if (!de_r) begin
            cnt <= 6'sd0;
            case (c_r)
                2'b00: q <= 10'b1101010100;
                2'b01: q <= 10'b0010101011;
                2'b10: q <= 10'b0101010100;
                default: q <= 10'b1010101011;
            endcase
        end else if (cnt == 6'sd0 || dif2 == 6'sd0) begin
            q[9]   <= ~qm[8];
            q[8]   <= qm[8];
            q[7:0] <= qm[8] ? qm[7:0] : ~qm[7:0];
            if (qm[8]) cnt <= cnt + dif2; else cnt <= cnt - dif2;
        end else if ((cnt > 6'sd0 && dif2 > 6'sd0) || (cnt < 6'sd0 && dif2 < 6'sd0)) begin
            q <= {1'b1, qm[8], ~qm[7:0]};
            cnt <= cnt + (qm[8] ? 6'sd2 : 6'sd0) - dif2;
        end else begin
            q <= {1'b0, qm[8], qm[7:0]};
            cnt <= cnt - (qm[8] ? 6'sd0 : 6'sd2) + dif2;
        end
    end
endmodule
