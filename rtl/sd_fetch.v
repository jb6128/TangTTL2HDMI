// sd_fetch.v - reads one source line (24 bursts = 768 pixels) from the SDRAM frame store into a line buffer half (capture clock domain).
// Triggered by a toggle from the pixel domain (tgl_s, already synchronised), bundle = {buf, frame[1:0], row[8:0]} (quasi static,
// synchronised in top.v).  Line buffer word address = {buf, burst[4:0], word[2:0]}.
`timescale 1ns/1ps
module sd_fetch (
    input  wire         clk,
    input  wire         rst,
    input  wire         tgl_s,
    input  wire [11:0]  bundle,
    output reg          f_req,
    output reg  [17:0]  f_addr,
    input  wire         f_gnt,
    input  wire         rvalid,
    input  wire [255:0] rdata,
    output reg          lb_we,
    output reg  [8:0]   lb_addr,
    output reg  [31:0]  lb_data,
    output reg  [31:0]  n_bursts,
    output reg  [31:0]  n_lines,
    output reg  [15:0]  n_late
);
    localparam [2:0] F_IDLE = 3'd0, F_WAIT = 3'd1, F_REQ = 3'd2, F_RD = 3'd3, F_WR = 3'd4;
    reg [2:0]  st = F_IDLE;
    reg        tgl_d = 1'b0;
    reg [3:0]  dly = 4'd0;
    reg [11:0] bnd = 12'd0;
    reg [4:0]  j = 5'd0;
    reg [2:0]  k = 3'd0;
    reg [255:0] rd_q = 256'd0;
    wire [10:0] L = bnd[10:0];
    initial begin f_req = 1'b0; f_addr = 18'd0; lb_we = 1'b0; lb_addr = 9'd0; lb_data = 32'd0; n_bursts = 32'd0; n_lines = 32'd0; n_late = 16'd0; end
    always @(posedge clk) begin
        tgl_d <= tgl_s;
        lb_we <= 1'b0;
        if (rst) begin
            st <= F_IDLE; f_req <= 1'b0;
        end else begin
            if (tgl_s ^ tgl_d) begin
                if (st == F_IDLE) begin st <= F_WAIT; dly <= 4'd8; end
                else n_late <= n_late + 1'b1;
            end
            case (st)
                F_WAIT: begin
                    dly <= dly - 1'b1;
                    if (dly == 4'd0) begin bnd <= bundle; j <= 5'd0; st <= F_REQ; end
                end
                F_REQ: begin
                    f_req <= 1'b1; f_addr <= {L[1:0], 2'b00, L[10:2], j};
                    if (f_gnt) begin f_req <= 1'b0; st <= F_RD; end
                end
                F_RD: if (rvalid) begin rd_q <= rdata; k <= 3'd0; st <= F_WR; n_bursts <= n_bursts + 1'b1; end
                F_WR: begin
                    lb_we <= 1'b1; lb_addr <= {bnd[11], j, k}; lb_data <= rd_q[k*32 +: 32];
                    k <= k + 1'b1;
                    if (k == 3'd7) begin
                        if (j == 5'd23) begin st <= F_IDLE; n_lines <= n_lines + 1'b1; end
                        else begin j <= j + 1'b1; st <= F_REQ; end
                    end
                end
                default: ;
            endcase
        end
    end
endmodule
