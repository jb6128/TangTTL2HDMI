// sdram_test.v - SDRAM self-test (capture clock domain), runs once after reset, result shown on the debug screen.
//
// For each of the 4 combinations combo = {cfg_cl, cfg_sel} (CL 2 / 3, read capture point 0 / 1): re-initialise the SDRAM,
// then 2 passes over 512 bursts of 8 words (= 4096 words spread over 4 banks and 4 rows, 32 bursts per row): write a pseudo random
// sequence (xorshift32, second pass inverted), read it back and compare. Per combination it stores the number of wrong words
// (err, 0xFFFFFFFF = timeout) and the OR of all wrong bits (mask: shows stuck / swapped data lines).
// combo 0 = CL2 sel0, 1 = CL2 sel1, 2 = CL3 sel0, 3 = CL3 sel1.   pass[c] = 1 when err = 0.
// After the last combination the SDRAM is re-initialised with the first passing combination (cfg_cl / cfg_sel stay at it) and `ready` goes high;
// if no combination passes, `ready` stays low.
// Speed: after the data passes 512 bursts are written and then read back to back, the clock counts of both loops
// (last combination) are reported: 4096 words / clocks = words per clock (handshake included, refresh included).
`timescale 1ns/1ps
module sdram_test (
    input  wire         clk,
    input  wire         rst,
    output reg          init_go,
    output reg          cfg_cl,
    output reg          cfg_sel,
    output reg          req,
    output reg          we,
    output wire [17:0]  addr,
    output wire [255:0] wdata,
    input  wire         busy,
    input  wire         rvalid,
    input  wire         init_done,
    input  wire [255:0] rdata,
    output reg          done,
    output reg          ready,                       // test finished and the SDRAM re-initialised with the first passing combination: free for the frame store
    output reg  [1:0]   combo,
    output reg  [3:0]   pass,
    output reg  [3:0]   tmo,
    output wire [255:0] res,                         // {mask3, mask2, mask1, mask0, err3, err2, err1, err0}
    output reg  [31:0]  wr_clks,                     // clocks for 512 write bursts back to back (last combination)
    output reg  [31:0]  rd_clks                      // clocks for 512 read bursts back to back
);
    localparam [31:0] SEED = 32'h2545F491;
    localparam [4:0] T_WAITRST = 5'd0, T_INIT = 5'd1, T_IGAP = 5'd2, T_IWAIT = 5'd3,
                     T_WGEN = 5'd4, T_WREQ = 5'd5, T_WBUSY = 5'd6, T_WDONE = 5'd7,
                     T_RGEN = 5'd8, T_RREQ = 5'd9, T_RBUSY = 5'd10, T_RWAIT = 5'd11, T_RDONE = 5'd12,
                     T_SWREQ = 5'd13, T_SWBUSY = 5'd14, T_SWDONE = 5'd15,
                     T_SRREQ = 5'd16, T_SRBUSY = 5'd17, T_SRDONE = 5'd18,
                     T_CEND = 5'd19, T_FIN = 5'd20, T_RACC = 5'd21, T_RACC2 = 5'd22;

    reg [4:0]  st = T_WAITRST, st_d = T_WAITRST;
    reg [23:0] wd = 24'd0;
    reg [1:0]  gap = 2'd0;
    reg [3:0]  gcnt = 4'd0;
    reg        final = 1'b0;                             // last init (best combination) running
    reg [8:0]  b = 9'd0;                              // burst index
    reg        pass2 = 1'b0;
    reg [31:0] x = SEED;
    reg [255:0] gbuf = 256'd0;                        // 8 generated words, word 0 in bits [31:0]
    reg [31:0] err = 32'd0, mask = 32'd0;
    reg [31:0] err0 = 32'd0, err1 = 32'd0, err2 = 32'd0, err3 = 32'd0;
    reg [31:0] mask0 = 32'd0, mask1 = 32'd0, mask2 = 32'd0, mask3 = 32'd0;
    reg [31:0] clkc = 32'd0;
    assign res = {mask3, mask2, mask1, mask0, err3, err2, err1, err0};

    wire [31:0] x1 = x ^ (x << 13);
    wire [31:0] x2 = x1 ^ (x1 >> 17);
    wire [31:0] x3 = x2 ^ (x2 << 5);
    wire [255:0] expd = pass2 ? ~gbuf : gbuf;
    assign wdata = expd;
    assign addr  = {b[6:5], 2'b00, b[8:7], 7'h2A, b[4:0]};       // {bank, row (4 rows), burst in row}
    wire        last = (b == 9'd511);
    wire [255:0] diff = rdata ^ expd;
    wire [7:0]  nz = {|diff[255:224], |diff[223:192], |diff[191:160], |diff[159:128],
                      |diff[127:96],  |diff[95:64],   |diff[63:32],    |diff[31:0]};
    // read compare pipelined (timing, 123.75 MHz): stage 1 at rvalid registers nz / dor, stage 2 the popcount, stage 3 the accumulation
    reg  [7:0]  nz_r = 8'd0;
    reg  [31:0] dor_r = 32'd0;
    reg  [3:0]  nzn_r = 4'd0;
    wire [3:0]  nzn = nz_r[0] + nz_r[1] + nz_r[2] + nz_r[3] + nz_r[4] + nz_r[5] + nz_r[6] + nz_r[7];
    wire [31:0] dor = diff[255:224] | diff[223:192] | diff[191:160] | diff[159:128] |
                      diff[127:96]  | diff[95:64]   | diff[63:32]    | diff[31:0];

    wire [3:0] pass_nx = pass | ((err == 32'd0) ? (4'd1 << combo) : 4'd0);
    wire [1:0] best_nx = pass_nx[0] ? 2'd0 : pass_nx[1] ? 2'd1 : pass_nx[2] ? 2'd2 : 2'd3;

    initial begin ready = 1'b0; init_go = 1'b0; cfg_cl = 1'b0; cfg_sel = 1'b0; req = 1'b0; we = 1'b0; done = 1'b0; combo = 2'd0; pass = 4'd0; tmo = 4'd0;
                  wr_clks = 32'd0; rd_clks = 32'd0; end

    always @(posedge clk) begin
        init_go <= 1'b0;
        st_d <= st;
        wd <= (st != st_d) ? 24'd0 : wd + 1'b1;
        if (rst) begin
            st <= T_WAITRST; done <= 1'b0; ready <= 1'b0; final <= 1'b0; combo <= 2'd0; pass <= 4'd0; tmo <= 4'd0; req <= 1'b0;
        end else begin
            case (st)
                T_WAITRST: st <= T_INIT;
                T_INIT: begin
                    cfg_cl <= combo[1]; cfg_sel <= combo[0]; init_go <= 1'b1;
                    err <= 32'd0; mask <= 32'd0; pass2 <= 1'b0; b <= 9'd0; x <= SEED; gap <= 2'd3; req <= 1'b0; gcnt <= 4'd0;
                    st <= T_IGAP;
                end
                T_IGAP:  begin gap <= gap - 1'b1; if (gap == 2'd0) st <= T_IWAIT; end   // init_done falls 1 clock after init_go
                T_IWAIT: if (init_done) begin
                    if (final) begin ready <= 1'b1; st <= T_FIN; end else st <= T_WGEN;
                end
                // ---- write pass: generate 8 words, write the burst ----
                T_WGEN: begin
                    gbuf <= {x, gbuf[255:32]}; x <= x3; gcnt <= gcnt + 1'b1;
                    if (gcnt == 4'd7) begin gcnt <= 4'd0; st <= T_WREQ; end
                end
                T_WREQ:  if (!busy) begin req <= 1'b1; we <= 1'b1; st <= T_WBUSY; end
                T_WBUSY: if (busy) begin req <= 1'b0; st <= T_WDONE; end
                T_WDONE: if (!busy) begin
                    b <= b + 1'b1;
                    if (last) begin x <= SEED; st <= T_RGEN; end else st <= T_WGEN;
                end
                // ---- read pass ----
                T_RGEN: begin
                    gbuf <= {x, gbuf[255:32]}; x <= x3; gcnt <= gcnt + 1'b1;
                    if (gcnt == 4'd7) begin gcnt <= 4'd0; st <= T_RREQ; end
                end
                T_RREQ:  if (!busy) begin req <= 1'b1; we <= 1'b0; st <= T_RBUSY; end
                T_RBUSY: if (busy) begin req <= 1'b0; st <= T_RWAIT; end
                T_RWAIT: if (rvalid) begin
                    nz_r <= nz; dor_r <= dor;
                    st <= T_RACC;
                end
                T_RACC:  begin nzn_r <= nzn; st <= T_RACC2; end
                T_RACC2: begin
                    if (nz_r != 8'd0) begin err <= err + nzn_r; mask <= mask | dor_r; end
                    st <= T_RDONE;
                end
                T_RDONE: if (!busy) begin
                    b <= b + 1'b1;
                    if (last) begin
                        x <= SEED;
                        if (!pass2) begin pass2 <= 1'b1; st <= T_WGEN; end
                        else begin clkc <= 32'd0; st <= T_SWREQ; end
                    end else st <= T_RGEN;
                end
                // ---- speed: 512 write bursts, then 512 read bursts, no pause (constant data) ----
                T_SWREQ:  begin clkc <= clkc + 1'b1; if (!busy) begin req <= 1'b1; we <= 1'b1; st <= T_SWBUSY; end end
                T_SWBUSY: begin clkc <= clkc + 1'b1; if (busy) begin req <= 1'b0; st <= T_SWDONE; end end
                T_SWDONE: begin
                    clkc <= clkc + 1'b1;
                    if (!busy) begin
                        b <= b + 1'b1;
                        if (last) begin wr_clks <= clkc + 1'b1; clkc <= 32'd0; st <= T_SRREQ; end else st <= T_SWREQ;
                    end
                end
                T_SRREQ:  begin clkc <= clkc + 1'b1; if (!busy) begin req <= 1'b1; we <= 1'b0; st <= T_SRBUSY; end end
                T_SRBUSY: begin clkc <= clkc + 1'b1; if (busy) begin req <= 1'b0; st <= T_SRDONE; end end
                T_SRDONE: begin
                    clkc <= clkc + 1'b1;
                    if (!busy) begin
                        b <= b + 1'b1;
                        if (last) begin rd_clks <= clkc + 1'b1; st <= T_CEND; end else st <= T_SRREQ;
                    end
                end
                T_CEND: begin
                    case (combo)
                        2'd0: begin err0 <= err; mask0 <= mask; end
                        2'd1: begin err1 <= err; mask1 <= mask; end
                        2'd2: begin err2 <= err; mask2 <= mask; end
                        default: begin err3 <= err; mask3 <= mask; end
                    endcase
                    pass[combo] <= (err == 32'd0);
                    if (combo == 2'd3) begin
                        done <= 1'b1;
                        if (pass_nx != 4'd0) begin combo <= best_nx; final <= 1'b1; st <= T_INIT; end   // re-init with the best combination
                        else st <= T_FIN;
                    end else begin combo <= combo + 1'b1; st <= T_INIT; end
                end
                default: ;                                                  // T_FIN: stop, SDRAM keeps refreshing
            endcase
            // watchdog: a state that lasts 2^23 clocks (68 ms) means the SDRAM does not answer: mark this combination and go on
            if (wd[23] && final && st != T_FIN) begin
                st <= T_FIN; wd <= 24'd0;                                   // best combination does not come up: no frame store
            end else if (wd[23] && st != T_FIN && st != T_WAITRST && st != T_CEND) begin
                tmo[combo] <= 1'b1; err <= 32'hFFFFFFFF; mask <= 32'hFFFFFFFF; req <= 1'b0; st <= T_CEND; wd <= 24'd0;
            end
        end
    end
endmodule
