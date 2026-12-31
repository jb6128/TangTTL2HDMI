// sd_clear.v - writes zeros into the whole frame store (4 frames x 512 lines x 24 bursts = 49152 bursts, about 11 ms).
// Started by `go` (SDRAM ready, every mode change); `busy` holds the capture writer off meanwhile.  Same request handshake as the writer
// (c_pend / c_ack with sd_arb, lowest priority).  Address as in sd_writer: {bank = L[1:0], row = {2'b00, L[10:2]}, col[7:3] = burst}, L = {frame, line}.
`timescale 1ns/1ps
module sd_clear (
    input  wire         clk,
    input  wire         rst,
    input  wire         go,
    input  wire         c_ack,
    output reg          c_pend,
    output reg  [17:0]  c_addr,
    output reg          busy
);
    reg [10:0] L = 11'd0;
    reg [4:0]  j = 5'd0;
    initial begin c_pend = 1'b0; c_addr = 18'd0; busy = 1'b0; end
    always @(posedge clk) begin
        if (rst) begin
            c_pend <= 1'b0; busy <= 1'b0;
        end else if (go) begin
            L <= 11'd0; j <= 5'd0; busy <= 1'b1; c_pend <= 1'b0;
        end else if (busy) begin
            if (!c_pend) begin
                c_addr <= {L[1:0], 2'b00, L[10:2], j};
                c_pend <= 1'b1;
            end else if (c_ack) begin
                c_pend <= 1'b0;
                if (j == 5'd23) begin
                    j <= 5'd0;
                    L <= L + 1'b1;
                    if (L == 11'd2047) busy <= 1'b0;
                end else j <= j + 1'b1;
            end
        end
    end
endmodule
