// freq_meter.v - HSYNC / VSYNC frequency and polarity for the debug screen, as decimal (BCD) digits.
//   H [Hz]    = 16 * CAP_HZ / t16                 (t16 = capture clocks of 16 lines; shown as kHz with 3 decimals)
//   V [0.01Hz]= 100 * CAP_HZ / (vs_hi + vs_lo + 2) (the two level counters of VSYNC each read one less than the level lasts)
// One serial divider and a serial binary to BCD conversion, alternating between H and V: nothing here has to be fast.
// Word: [31] value valid, [30] sync polarity (1 = positive), [19:0] BCD digits.
`timescale 1ns/1ps
module freq_meter #(
    parameter CAP_HZ = 123750000
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        sync_ok,
    input  wire        hs_pol,
    input  wire        vs_pol,
    input  wire [23:0] t16,
    input  wire [23:0] vs_hi,
    input  wire [23:0] vs_lo,
    output reg  [31:0] h_word,
    output reg  [31:0] v_word
);
    localparam [47:0] H_NUM = 48'd16  * CAP_HZ;
    localparam [47:0] V_NUM = 48'd100 * CAP_HZ;
    localparam [2:0] S_LOAD = 3'd0, S_NUM = 3'd1, S_DIV = 3'd2, S_WAIT = 3'd3, S_CHK = 3'd4, S_BCD = 3'd5, S_OUT = 3'd6, S_CHK2 = 3'd7;

    reg [2:0]  st = S_LOAD;
    reg        sel = 1'b0;               // 0 = H, 1 = V
    reg [24:0] per = 25'd0;
    reg [47:0] num = 48'd0;
    reg        ok = 1'b0, big = 1'b0, start = 1'b0;
    reg [16:0] bin = 17'd0;
    reg [19:0] bcd = 20'd0;
    reg [4:0]  cnt = 5'd0;
    wire        busy, done;
    wire [47:0] quo;
    serdiv #(.WN(48), .WD(24)) u_div (.clk(clk), .rst(rst), .start(start), .num(num), .den(per[23:0]), .busy(busy), .done(done), .quo(quo));

    function [3:0] adj(input [3:0] d);   // double dabble: add 3 before the shift when the digit is 5 or more
        adj = (d >= 4'd5) ? d + 4'd3 : d;
    endfunction
    wire [19:0] bcd_a = {adj(bcd[19:16]), adj(bcd[15:12]), adj(bcd[11:8]), adj(bcd[7:4]), adj(bcd[3:0])};

    initial begin h_word = 32'd0; v_word = 32'd0; end
    // the VSYNC period is summed in two free-running stages (timing)
    reg [24:0] vsum0 = 25'd0, vsum = 25'd0;
    always @(posedge clk) begin
        vsum0 <= {1'b0, vs_hi} + {1'b0, vs_lo};
        vsum  <= vsum0 + 25'd2;
    end

    always @(posedge clk) begin
        start <= 1'b0;
        if (rst) begin
            st <= S_LOAD; sel <= 1'b0; h_word <= 32'd0; v_word <= 32'd0;
        end else case (st)
            S_LOAD: begin
                per <= sel ? vsum : {1'b0, t16};
                st  <= S_NUM;
            end
            S_NUM: begin
                num <= (sel ? V_NUM : H_NUM) + {24'd0, per[24:1]};        // + divisor / 2: rounded
                ok  <= sync_ok && !per[24] && (sel ? (per > 25'd2) : (per != 25'd0));
                st  <= S_DIV;
            end
            S_DIV:
                if (ok) begin start <= 1'b1; st <= S_WAIT; end
                else st <= S_OUT;
            S_WAIT: if (done) st <= S_CHK;
            S_CHK: begin
                bin <= quo[16:0];
                big <= |quo[47:17];
                st  <= S_CHK2;
            end
            S_CHK2: begin
                ok  <= !big && (bin <= (sel ? 17'd9999 : 17'd99999));
                bcd <= 20'd0; cnt <= 5'd17;
                st  <= S_BCD;
            end
            S_BCD: begin
                bcd <= {bcd_a[18:0], bin[16]};
                bin <= {bin[15:0], 1'b0};
                cnt <= cnt - 1'b1;
                if (cnt == 5'd1) st <= S_OUT;
            end
            S_OUT: begin
                if (sel) v_word <= {ok, vs_pol, 10'd0, ok ? bcd : 20'd0};
                else     h_word <= {ok, hs_pol, 10'd0, ok ? bcd : 20'd0};
                sel <= ~sel;
                st  <= S_LOAD;
            end
            default: st <= S_LOAD;
        endcase
    end
endmodule
