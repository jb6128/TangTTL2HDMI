// edge_phase_stat.v - how well the edges of the pixel stream line up with the sampling grid (N AUTO metric).
//
// For every edge of the (filtered) input, the phase of the NCO inside the pixel (acc[31:26], 64 steps, 2^32 = 1 pixel)
// is taken as an angle; the unit vectors are summed: sx = sum cos, sy = sum sin (amplitude 127), n = number of edges.
//   |(sx, sy)| / (127 n) = 1 -> all edges at the same sampling phase = pixel clock (N) right;
//   about 0 -> edges spread over the whole pixel (wrong N, also an alias such as 10/9 of the right N);
// independent of where the peak is (rotation invariant) and of any lock flag.  The estimator itself reports "locked"
// for a flat distribution, too: the mean error of a flat distribution is 0 and so is its slope (seen on the OAK card).
// en = estimator run (NCO running), clr = restart the sums (pulse).  Two stages: ROM lookup, accumulate.
`timescale 1ns/1ps
module edge_phase_stat (
    input  wire        clk,
    input  wire        clr,
    input  wire        en,
    input  wire        edge_pulse,
    input  wire [5:0]  ph6,
    output reg  signed [31:0] sx,
    output reg  signed [31:0] sy,
    output reg         [31:0] n
);
    function signed [8:0] cosv(input [5:0] p);
        case (p)
            6'd0: cosv = 9'sd127;
            6'd1: cosv = 9'sd126;
            6'd2: cosv = 9'sd123;
            6'd3: cosv = 9'sd120;
            6'd4: cosv = 9'sd115;
            6'd5: cosv = 9'sd109;
            6'd6: cosv = 9'sd102;
            6'd7: cosv = 9'sd94;
            6'd8: cosv = 9'sd85;
            6'd9: cosv = 9'sd76;
            6'd10: cosv = 9'sd65;
            6'd11: cosv = 9'sd54;
            6'd12: cosv = 9'sd43;
            6'd13: cosv = 9'sd31;
            6'd14: cosv = 9'sd19;
            6'd15: cosv = 9'sd6;
            6'd16: cosv = -9'sd6;
            6'd17: cosv = -9'sd19;
            6'd18: cosv = -9'sd31;
            6'd19: cosv = -9'sd43;
            6'd20: cosv = -9'sd54;
            6'd21: cosv = -9'sd65;
            6'd22: cosv = -9'sd76;
            6'd23: cosv = -9'sd85;
            6'd24: cosv = -9'sd94;
            6'd25: cosv = -9'sd102;
            6'd26: cosv = -9'sd109;
            6'd27: cosv = -9'sd115;
            6'd28: cosv = -9'sd120;
            6'd29: cosv = -9'sd123;
            6'd30: cosv = -9'sd126;
            6'd31: cosv = -9'sd127;
            6'd32: cosv = -9'sd127;
            6'd33: cosv = -9'sd126;
            6'd34: cosv = -9'sd123;
            6'd35: cosv = -9'sd120;
            6'd36: cosv = -9'sd115;
            6'd37: cosv = -9'sd109;
            6'd38: cosv = -9'sd102;
            6'd39: cosv = -9'sd94;
            6'd40: cosv = -9'sd85;
            6'd41: cosv = -9'sd76;
            6'd42: cosv = -9'sd65;
            6'd43: cosv = -9'sd54;
            6'd44: cosv = -9'sd43;
            6'd45: cosv = -9'sd31;
            6'd46: cosv = -9'sd19;
            6'd47: cosv = -9'sd6;
            6'd48: cosv = 9'sd6;
            6'd49: cosv = 9'sd19;
            6'd50: cosv = 9'sd31;
            6'd51: cosv = 9'sd43;
            6'd52: cosv = 9'sd54;
            6'd53: cosv = 9'sd65;
            6'd54: cosv = 9'sd76;
            6'd55: cosv = 9'sd85;
            6'd56: cosv = 9'sd94;
            6'd57: cosv = 9'sd102;
            6'd58: cosv = 9'sd109;
            6'd59: cosv = 9'sd115;
            6'd60: cosv = 9'sd120;
            6'd61: cosv = 9'sd123;
            6'd62: cosv = 9'sd126;
            6'd63: cosv = 9'sd127;
            default: cosv = 9'sd0;
        endcase
    endfunction

    function signed [8:0] sinv(input [5:0] p);
        case (p)
            6'd0: sinv = 9'sd6;
            6'd1: sinv = 9'sd19;
            6'd2: sinv = 9'sd31;
            6'd3: sinv = 9'sd43;
            6'd4: sinv = 9'sd54;
            6'd5: sinv = 9'sd65;
            6'd6: sinv = 9'sd76;
            6'd7: sinv = 9'sd85;
            6'd8: sinv = 9'sd94;
            6'd9: sinv = 9'sd102;
            6'd10: sinv = 9'sd109;
            6'd11: sinv = 9'sd115;
            6'd12: sinv = 9'sd120;
            6'd13: sinv = 9'sd123;
            6'd14: sinv = 9'sd126;
            6'd15: sinv = 9'sd127;
            6'd16: sinv = 9'sd127;
            6'd17: sinv = 9'sd126;
            6'd18: sinv = 9'sd123;
            6'd19: sinv = 9'sd120;
            6'd20: sinv = 9'sd115;
            6'd21: sinv = 9'sd109;
            6'd22: sinv = 9'sd102;
            6'd23: sinv = 9'sd94;
            6'd24: sinv = 9'sd85;
            6'd25: sinv = 9'sd76;
            6'd26: sinv = 9'sd65;
            6'd27: sinv = 9'sd54;
            6'd28: sinv = 9'sd43;
            6'd29: sinv = 9'sd31;
            6'd30: sinv = 9'sd19;
            6'd31: sinv = 9'sd6;
            6'd32: sinv = -9'sd6;
            6'd33: sinv = -9'sd19;
            6'd34: sinv = -9'sd31;
            6'd35: sinv = -9'sd43;
            6'd36: sinv = -9'sd54;
            6'd37: sinv = -9'sd65;
            6'd38: sinv = -9'sd76;
            6'd39: sinv = -9'sd85;
            6'd40: sinv = -9'sd94;
            6'd41: sinv = -9'sd102;
            6'd42: sinv = -9'sd109;
            6'd43: sinv = -9'sd115;
            6'd44: sinv = -9'sd120;
            6'd45: sinv = -9'sd123;
            6'd46: sinv = -9'sd126;
            6'd47: sinv = -9'sd127;
            6'd48: sinv = -9'sd127;
            6'd49: sinv = -9'sd126;
            6'd50: sinv = -9'sd123;
            6'd51: sinv = -9'sd120;
            6'd52: sinv = -9'sd115;
            6'd53: sinv = -9'sd109;
            6'd54: sinv = -9'sd102;
            6'd55: sinv = -9'sd94;
            6'd56: sinv = -9'sd85;
            6'd57: sinv = -9'sd76;
            6'd58: sinv = -9'sd65;
            6'd59: sinv = -9'sd54;
            6'd60: sinv = -9'sd43;
            6'd61: sinv = -9'sd31;
            6'd62: sinv = -9'sd19;
            6'd63: sinv = -9'sd6;
            default: sinv = 9'sd0;
        endcase
    endfunction

    reg               ev1;
    reg signed [8:0]  c1, s1;
    always @(posedge clk) begin
        ev1 <= en & edge_pulse;
        c1  <= cosv(ph6);
        s1  <= sinv(ph6);
        if (clr) begin
            sx <= 32'sd0; sy <= 32'sd0; n <= 32'd0;
        end else if (ev1) begin
            sx <= sx + c1; sy <= sy + s1; n <= n + 32'd1;
        end
    end
    initial begin sx = 32'sd0; sy = 32'sd0; n = 32'd0; end
endmodule
