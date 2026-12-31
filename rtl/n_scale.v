// n_scale.v - keeps the pixel clock when a card changes its line length.  Clock: capture clock.
// A card with one dot clock has N (pixels per line) proportional to the line period.  The menu stores the N offset together with the line
// period (t16) it was set at; here: corr = round(N_set * (t - ref) / ref), N_set = table N + offset.
// corr = 0 if ref = 0 (offset never set) or the period differs by more than 1/64 + 1/256 (1.95 %).
// Free running and serial (timing): one pass takes at most about 80 clocks; corr holds its value until the pass is done.
// OAK OTI037: 808 at 22.278 kHz -> 816 at 22.060 kHz;  896 at 15.805 kHz -> 904 at 15.665 kHz.
`timescale 1ns/1ps
module n_scale (
    input  wire        clk,
    input  wire [23:0] t,          // current line period (16 lines, capture clocks)
    input  wire [23:0] ref_t,      // period the offset was set at, 0 = none
    input  wire [7:0]  noff,       // signed offset as set
    input  wire [9:0]  nbase,      // table N of the mode
    output reg  [7:0]  corr        // signed correction to add to noff
);
    localparam [2:0] S_LOAD = 3'd0, S_DIFF = 3'd1, S_ABS = 3'd2, S_LIM = 3'd3, S_MUL = 3'd4, S_HALF = 3'd5, S_DIV = 3'd6;
    reg [2:0]  st = S_LOAD;
    reg [23:0] tl = 24'd0, r = 24'd0, lim = 24'd0;
    reg [10:0] n = 11'd0;                          // table N + offset: up to 1039
    reg [24:0] d = 25'd0;
    reg [23:0] ad = 24'd0;
    reg        neg = 1'b0;
    reg [35:0] acc = 36'd0, rem = 36'd0;
    reg [3:0]  i = 4'd0;
    reg [6:0]  q = 7'd0;
    initial corr = 8'd0;
    wire [36:0] sub = {1'b0, rem} - {13'd0, r};
    always @(posedge clk) begin
        case (st)
            S_LOAD: begin tl <= t; r <= ref_t; n <= {1'b0, nbase} + {{3{noff[7]}}, noff}; st <= S_DIFF; end
            S_DIFF: begin d <= {1'b0, tl} - {1'b0, r}; lim <= (r >> 6) + (r >> 8); st <= S_ABS; end
            S_ABS:  begin neg <= d[24]; ad <= d[24] ? (24'd0 - d[23:0]) : d[23:0]; st <= S_LIM; end
            S_LIM: begin
                acc <= 36'd0; i <= 4'd10;
                if (r == 24'd0 || ad > lim) begin corr <= 8'd0; st <= S_LOAD; end
                else st <= S_MUL;
            end
            S_MUL: begin                                     // acc = ad * n, shift and add, most significant bit of n first
                acc <= {acc[34:0], 1'b0} + (n[i] ? {12'd0, ad} : 36'd0);
                if (i == 4'd0) st <= S_HALF; else i <= i - 1'b1;
            end
            S_HALF: begin rem <= acc + {13'd0, r[23:1]}; q <= 7'd0; st <= S_DIV; end      // + r / 2: rounding
            S_DIV: begin                                     // quotient by repeated subtraction (small: <= 20 for 1.95 %)
                if (!sub[36] && q != 7'd127) begin rem <= sub[35:0]; q <= q + 1'b1; end
                else begin corr <= neg ? (8'd0 - {1'b0, q}) : {1'b0, q}; st <= S_LOAD; end
            end
            default: st <= S_LOAD;
        endcase
    end
endmodule
