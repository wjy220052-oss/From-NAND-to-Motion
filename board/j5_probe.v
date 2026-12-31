`timescale 1ns / 1ps
// J5 probe: verifies the J5 header pin numbering and the +3.3 V / GND pins WITHOUT a multimeter.
// All 32 J5 IO pins are INPUTS only (nothing on J5 is driven), with an internal pull resistor
// selected at build time (board/j5_probe_pulldown.xdc or j5_probe_pullup.xdc).
// Use one female-female jumper wire between two J5 pins:
//   pull-down build: an IO pin jumpered to +3.3 V (J5-35/36) reads 1
//   pull-up   build: an IO pin jumpered to GND   (J5-33/34) reads 0
// Display (decimal): left 4 digits  = J5 number of the lowest "active" IO pin (EEEE = none)
//                    right 4 digits = number of active IO pins
// LED[15:0] = active bits of J5 IO 1..16 (DIP0 = 0) or 17..32 (DIP0 = 1).
module j5_probe (
    input  wire        clk,
    input  wire [31:0] j5,        // j5[n-1] = J5 pin n (n = 1..32)
    input  wire [7:0]  dip,
    output wire [15:0] led,
    output wire [7:0]  seg0,
    output wire [7:0]  seg1,
    output wire [7:0]  digit
);
    parameter PULL_IS_UP = 0;     // 0: pull-down build, 1: pull-up build
    reg [31:0] s1 = 0, s2 = 0;
    always @(posedge clk) begin s1 <= j5; s2 <= s1; end
    wire [31:0] active = PULL_IS_UP ? ~s2 : s2;

    reg [5:0] first;
    reg [5:0] count;
    integer i;
    always @(*) begin
        first = 6'd0;
        count = 6'd0;
        for (i = 31; i >= 0; i = i - 1)
            if (active[i]) first = i + 1;
        for (i = 0; i < 32; i = i + 1)
            count = count + active[i];
    end
    function [7:0] bcd2(input [5:0] v);       // 0..39 -> two BCD digits
        reg [5:0] t, o;
        begin
            t = v / 10;
            o = v % 10;
            bcd2 = {t[3:0], o[3:0]};
        end
    endfunction
    reg [15:0] left_val, right_val;
    always @(posedge clk) begin
        left_val  <= (first == 0) ? 16'hEEEE : {8'h00, bcd2(first)};
        right_val <= {8'h00, bcd2(count)};
    end
    assign led = dip[0] ? active[31:16] : active[15:0];

    seg7_scan u_seg (.clk(clk), .left_val(left_val), .right_val(right_val),
                     .seg0(seg0), .seg1(seg1), .digit(digit));
endmodule
