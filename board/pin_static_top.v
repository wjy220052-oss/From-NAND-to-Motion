`timescale 1ns / 1ps
// STATIC PIN-LEVEL test for the OLED pins (J5-17 = E15 = SCL, J5-18 = E16 = SDA). No I2C at all.
// Open drain only: a line is either pulled LOW or RELEASED; the FPGA never drives it high.
//
//   SW1 SW0 = 0 0 : SCL held LOW,  SDA released      7-seg right = 000C
//   SW1 SW0 = 0 1 : SDA held LOW,  SCL released      7-seg right = 000D
//   SW1 SW0 = 1 x : both released                    7-seg right = 0000
// Left 4 digits: C<SCL pad level> D<SDA pad level> as read back by the FPGA input buffer.
// LED0 = SCL pulled, LED1 = SDA pulled, LED8 = SCL pad, LED9 = SDA pad.
// Drive strength comes from the XDC (4 mA) or build_bit.py --oled-drive.
module pin_static_top (
    input  wire clk, input wire [7:0] sw, input wire [7:0] dip,
    input  wire btn_s0, btn_s1, btn_s2, btn_s3, btn_s4,
    output wire [15:0] led, output reg [7:0] seg0, output reg [7:0] seg1, output reg [7:0] digit,
    inout  wire oled_scl, inout wire oled_sda
);
    reg [1:0] a = 0, b = 0;
    always @(posedge clk) begin a <= sw[1:0]; b <= a; end
    wire pull_scl = !b[1] && !b[0];
    wire pull_sda = !b[1] &&  b[0];
    assign oled_scl = pull_scl ? 1'b0 : 1'bz;
    assign oled_sda = pull_sda ? 1'b0 : 1'bz;
    reg [2:0] cs = 0, ds = 0;
    always @(posedge clk) begin cs <= {cs[1:0], oled_scl}; ds <= {ds[1:0], oled_sda}; end
    assign led = {6'b0, ds[2], cs[2], 6'b0, pull_sda, pull_scl};

    function [6:0] hex7(input [3:0] v);
        case (v)
            4'h0: hex7 = 7'h3F; 4'h1: hex7 = 7'h06; 4'hC: hex7 = 7'h39; 4'hD: hex7 = 7'h5E;
            default: hex7 = 7'h40;
        endcase
    endfunction
    wire [15:0] lv = {4'hC, 3'b0, cs[2], 4'hD, 3'b0, ds[2]};
    wire [15:0] rv = {12'h000, pull_scl ? 4'hC : pull_sda ? 4'hD : 4'h0};
    reg [16:0] div = 0;
    reg [1:0]  pos = 0;
    always @(posedge clk) begin
        div <= div + 1;
        if (div == 0) pos <= pos + 1;
        case (pos)
            2'd0: begin seg0 <= {1'b0, hex7(lv[15:12])}; seg1 <= {1'b0, hex7(rv[15:12])}; digit <= 8'b0001_0001; end
            2'd1: begin seg0 <= {1'b0, hex7(lv[11:8])};  seg1 <= {1'b0, hex7(rv[11:8])};  digit <= 8'b0010_0010; end
            2'd2: begin seg0 <= {1'b0, hex7(lv[7:4])};   seg1 <= {1'b0, hex7(rv[7:4])};   digit <= 8'b0100_0100; end
            default: begin seg0 <= {1'b0, hex7(lv[3:0])}; seg1 <= {1'b0, hex7(rv[3:0])}; digit <= 8'b1000_1000; end
        endcase
    end
endmodule
