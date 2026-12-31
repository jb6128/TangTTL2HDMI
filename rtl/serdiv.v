// serdiv.v - unsigned serial restoring divider, one quotient bit per clock.
// quo = num / den.  den must be non-zero (caller guarantees it).
// Latency: WN clocks after 'start'. 'done' is a one-clock pulse; 'quo' is
// valid while 'done' is high and stays until the next start.
`timescale 1ns/1ps
module serdiv #(
    parameter WN = 48,
    parameter WD = 24
)(
    input  wire          clk,
    input  wire          rst,
    input  wire          start,
    input  wire [WN-1:0] num,
    input  wire [WD-1:0] den,
    output reg           busy,
    output reg           done,
    output reg  [WN-1:0] quo
);
    reg [WN-1:0] n;
    reg [WD:0]   r;
    reg [WD-1:0] d;
    reg [7:0]    cnt;

    wire [WD:0] r_sh  = {r[WD-1:0], n[WN-1]};
    wire [WD:0] r_sub = r_sh - {1'b0, d};

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            busy <= 1'b0;
            quo  <= {WN{1'b0}};
        end else if (start && !busy) begin
            busy <= 1'b1;
            n    <= num;
            d    <= den;
            r    <= {(WD+1){1'b0}};
            quo  <= {WN{1'b0}};
            cnt  <= WN[7:0];
        end else if (busy) begin
            if (r_sub[WD]) begin            // r_sh < d : quotient bit 0
                r   <= r_sh;
                quo <= {quo[WN-2:0], 1'b0};
            end else begin                  // quotient bit 1
                r   <= r_sub;
                quo <= {quo[WN-2:0], 1'b1};
            end
            n   <= {n[WN-2:0], 1'b0};
            cnt <= cnt - 1'b1;
            if (cnt == 8'd1) begin
                busy <= 1'b0;
                done <= 1'b1;
            end
        end
    end
endmodule
