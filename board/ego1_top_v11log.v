`timescale 1ns / 1ps
// V1.1 top + telemetry mirror for ONE-CABLE logging (2026-12-24, D60).
// ego1_top_v11 is instantiated UNCHANGED. The only addition: the bytes the Romeo sends to the FPGA
// (J5-16, ESP -> FPGA telemetry, 50 frames/s) are copied to the EGo1's on-board USB-UART (T4), so the PC
// can record yaw / rate / sample counter / fault through the same USB-C cable that loads the FPGA, while
// the Romeo runs from its battery. Listen-only: nothing from the PC reaches the design (N5 is not used).
module ego1_top_v11log #(
    parameter ROM_FILE = "rom.mem",
    parameter [6:0] OLED_ADDR = 7'h3C,
    parameter [7:0] OLED_CP = 8'h12,
    parameter       OLED_FLIP = 1'b0
) (
    input  wire clk, input wire [7:0] sw, input wire [7:0] dip,
    input  wire btn_s0, btn_s1, btn_s2, btn_s3, btn_s4,
    output wire [15:0] led, output wire [7:0] seg0, output wire [7:0] seg1, output wire [7:0] digit,
    input  wire uart_rx, output wire uart_tx,
    inout  wire oled_scl, inout wire oled_sda,
    output wire pc_tx
);
    ego1_top_v11 #(.ROM_FILE(ROM_FILE), .OLED_ADDR(OLED_ADDR), .OLED_CP(OLED_CP), .OLED_FLIP(OLED_FLIP)) u_v11 (
        .clk(clk), .sw(sw), .dip(dip), .btn_s0(btn_s0), .btn_s1(btn_s1), .btn_s2(btn_s2), .btn_s3(btn_s3),
        .btn_s4(btn_s4), .led(led), .seg0(seg0), .seg1(seg1), .digit(digit), .uart_rx(uart_rx), .uart_tx(uart_tx),
        .oled_scl(oled_scl), .oled_sda(oled_sda)
    );
    reg m1 = 1'b1, m2 = 1'b1;                       // registered copy, idle high
    always @(posedge clk) begin m1 <= uart_rx; m2 <= m1; end
    assign pc_tx = m2;
endmodule
