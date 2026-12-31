// sd_arb.v - one request at a time to sdram_ctrl; the fetcher (line reads for the output) has priority over the writer, the writer over the clear engine (zeros).
`timescale 1ns/1ps
module sd_arb (
    input  wire         clk,
    input  wire         rst,
    input  wire         en,
    output reg          req,
    output reg          we,
    output reg  [17:0]  addr,
    output reg  [255:0] wdata,
    input  wire         busy,
    input  wire         w_pend,
    input  wire [17:0]  w_addr,
    input  wire [255:0] w_data,
    output reg          w_ack,
    input  wire         c_pend,
    input  wire [17:0]  c_addr,
    output reg          c_ack,
    input  wire         f_req,
    input  wire [17:0]  f_addr,
    output reg          f_gnt
);
    localparam [1:0] A_IDLE = 2'd0, A_BUSY = 2'd1, A_DONE = 2'd2;
    reg [1:0] st = A_IDLE;
    initial begin req = 1'b0; we = 1'b0; addr = 18'd0; wdata = 256'd0; w_ack = 1'b0; c_ack = 1'b0; f_gnt = 1'b0; end
    always @(posedge clk) begin
        w_ack <= 1'b0; c_ack <= 1'b0; f_gnt <= 1'b0;
        if (rst || !en) begin
            st <= A_IDLE; req <= 1'b0;
        end else case (st)
            A_IDLE: if (!busy && !req) begin
                if (f_req) begin
                    req <= 1'b1; we <= 1'b0; addr <= f_addr; f_gnt <= 1'b1; st <= A_BUSY;
                end else if (w_pend) begin
                    req <= 1'b1; we <= 1'b1; addr <= w_addr; wdata <= w_data; w_ack <= 1'b1; st <= A_BUSY;
                end else if (c_pend) begin
                    req <= 1'b1; we <= 1'b1; addr <= c_addr; wdata <= 256'd0; c_ack <= 1'b1; st <= A_BUSY;
                end
            end
            A_BUSY: if (busy) begin req <= 1'b0; st <= A_DONE; end
            A_DONE: if (!busy) st <= A_IDLE;
            default: st <= A_IDLE;
        endcase
    end
endmodule
