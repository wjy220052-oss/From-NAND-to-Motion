`timescale 1ns / 1ps
// EGo1 8-digit 7-segment scanner. Two segment groups (seg0 -> DK1..DK4,
// seg1 -> DK5..DK8), common cathode, segments and digit selects active high.
// left_val is shown on DK1..DK4, right_val on DK5..DK8, most significant
// nibble on the left-most digit. ~1 kHz per digit.
module seg7_scan (
    input  wire        clk,
    input  wire [15:0] left_val,
    input  wire [15:0] right_val,
    output reg  [7:0]  seg0,
    output reg  [7:0]  seg1,
    output reg  [7:0]  digit
);
    function [7:0] hex7;            // {DP,G,F,E,D,C,B,A}
        input [3:0] n;
        case (n)
            4'h0: hex7 = 8'h3F; 4'h1: hex7 = 8'h06; 4'h2: hex7 = 8'h5B; 4'h3: hex7 = 8'h4F;
            4'h4: hex7 = 8'h66; 4'h5: hex7 = 8'h6D; 4'h6: hex7 = 8'h7D; 4'h7: hex7 = 8'h07;
            4'h8: hex7 = 8'h7F; 4'h9: hex7 = 8'h6F; 4'hA: hex7 = 8'h77; 4'hB: hex7 = 8'h7C;
            4'hC: hex7 = 8'h39; 4'hD: hex7 = 8'h5E; 4'hE: hex7 = 8'h79; default: hex7 = 8'h71;
        endcase
    endfunction

    reg [16:0] div = 0;
    reg [1:0]  pos = 0;
    always @(posedge clk) begin
        div <= div + 1;
        if (div == 0) pos <= pos + 1;
        // pos 0 = left-most digit of each group = most significant nibble
        case (pos)
            2'd0: begin seg0 <= hex7(left_val[15:12]); seg1 <= hex7(right_val[15:12]); digit <= 8'b0001_0001; end
            2'd1: begin seg0 <= hex7(left_val[11:8]);  seg1 <= hex7(right_val[11:8]);  digit <= 8'b0010_0010; end
            2'd2: begin seg0 <= hex7(left_val[7:4]);   seg1 <= hex7(right_val[7:4]);   digit <= 8'b0100_0100; end
            default: begin seg0 <= hex7(left_val[3:0]); seg1 <= hex7(right_val[3:0]); digit <= 8'b1000_1000; end
        endcase
    end
endmodule
