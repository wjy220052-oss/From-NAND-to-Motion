`timescale 1ns / 1ps
// Top-level wrappers around ego1_board.
//
// ego1_top       : no external robot pins. The robot link RTL is present but its
//                  RX is tied idle (high) and TX is unconnected, so synthesis may
//                  trim it. Used for board tests that need no wiring.
// ego1_top_link  : exposes uart_rx / uart_tx on J5-15 (B11) / J5-16 (A11), see
//                  board/ego1_link.xdc (J5 3.3 V / GND from the vendor manual; physical
//                  pin-1 orientation still to be confirmed before wiring).
module ego1_top #(parameter ROM_FILE = "rom.mem") (
    input  wire clk, input wire [7:0] sw, input wire [7:0] dip,
    input  wire btn_s0, btn_s1, btn_s2, btn_s3, btn_s4,
    output wire [15:0] led, output wire [7:0] seg0, output wire [7:0] seg1, output wire [7:0] digit
);
    ego1_board #(.ROM_FILE(ROM_FILE)) u (
        .clk(clk), .sw(sw), .dip(dip), .btn_s0(btn_s0), .btn_s1(btn_s1), .btn_s2(btn_s2),
        .btn_s3(btn_s3), .btn_s4(btn_s4), .led(led), .seg0(seg0), .seg1(seg1), .digit(digit),
        .uart_rx(1'b1), .uart_tx()
    );
endmodule

module ego1_top_link #(parameter ROM_FILE = "rom.mem") (
    input  wire clk, input wire [7:0] sw, input wire [7:0] dip,
    input  wire btn_s0, btn_s1, btn_s2, btn_s3, btn_s4,
    output wire [15:0] led, output wire [7:0] seg0, output wire [7:0] seg1, output wire [7:0] digit,
    input  wire uart_rx, output wire uart_tx
);
    ego1_board #(.ROM_FILE(ROM_FILE)) u (
        .clk(clk), .sw(sw), .dip(dip), .btn_s0(btn_s0), .btn_s1(btn_s1), .btn_s2(btn_s2),
        .btn_s3(btn_s3), .btn_s4(btn_s4), .led(led), .seg0(seg0), .seg1(seg1), .digit(digit),
        .uart_rx(uart_rx), .uart_tx(uart_tx)
    );
endmodule
