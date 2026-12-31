`timescale 1ns / 1ps
// V1.1 OLED STANDALONE TEST bitstream (no Hack CPU, no robot pins).
// Drives the SSD1312 module on J5-17 (E15, SCL) / J5-18 (E16, SDA), open drain.
//
// Switches (read continuously; any change restarts the display controller):
//   SW0     I2C address      0: 0x3C   1: 0x3D
//   SW1     charge pump 8Dh  0: 12h (SSD1312 datasheet)   1: 14h (u8g2 SSD1312 128x64 driver)
//   SW2     orientation      0: A1/C0  1: A0/C8
//   SW4,SW3 test             00 text + integer counter   01 pixel pattern
//                            10 entire display on (A5)  11 address probe only (no init)
//   S4      restart the controller
// LEDs: 0 frame OK  1 init ACKed  2 last error NACK  3 last error bus timeout / SDA low
//       4 probe: 0x3C answered  5 probe: 0x3D answered   15..8 error count
// 7-segment: left = address and charge pump byte (e.g. 3C12), right = frames sent (hex)
// The screen text: board/oled_test_text.vh; row 1 shows the configuration, row 5 a decimal
// counter (+1 every 100 ms) to prove integer output and continuous refresh.
module oled_test_top #(
    parameter integer OLED_QDIV = 2500,     // FROZEN: 10 kHz (hardware-proven); 250 = 100 kHz
    parameter integer I2C_V2 = 1            // FROZEN: hardware-proven i2c_master_v2; 0 = original engine
) (
    input  wire clk, input wire [7:0] sw, input wire [7:0] dip,
    input  wire btn_s0, btn_s1, btn_s2, btn_s3, btn_s4,
    output wire [15:0] led, output wire [7:0] seg0, output wire [7:0] seg1, output wire [7:0] digit,
    inout  wire oled_scl, inout wire oled_sda
);
    `include "oled_test_text.vh"

    reg [2:0] sw_s1 = 0, sw_s2 = 0, sw_s3 = 0;
    reg [1:0] md_s1 = 0, md_s2 = 0;
    always @(posedge clk) begin
        sw_s1 <= sw[2:0]; sw_s2 <= sw_s1; md_s1 <= sw[4:3]; md_s2 <= md_s1;
    end
    wire [4:0] cfg = {md_s2, sw_s2};
    reg  [4:0] cfg_q = 5'h1F;
    reg  [7:0] por = 0;
    reg  [1:0] b4 = 0;
    always @(posedge clk) begin
        b4 <= {b4[0], btn_s4};
        cfg_q <= cfg;
        if (por != 8'hFF) por <= por + 1;
    end
    wire rst = (por != 8'hFF) || (cfg != cfg_q) || b4[1];

    wire [6:0] a7 = sw_s2[0] ? 7'h3D : 7'h3C;
    wire [7:0] cp = sw_s2[1] ? 8'h14 : 8'h12;

    // ---- text writer: rewrites every screen_char via the same MMIO port the CPU uses
    reg [16:0] div = 0;
    reg [6:0]  ms100 = 0;
    reg [19:0] bcd = 0;          // 5 BCD digits
    always @(posedge clk) begin
        if (div == 17'd99_999) begin
            div <= 0;
            if (ms100 == 7'd99) begin
                ms100 <= 0;
                // BCD increment
                if (bcd[3:0] != 9) bcd[3:0] <= bcd[3:0] + 1; else begin bcd[3:0] <= 0;
                if (bcd[7:4] != 9) bcd[7:4] <= bcd[7:4] + 1; else begin bcd[7:4] <= 0;
                if (bcd[11:8] != 9) bcd[11:8] <= bcd[11:8] + 1; else begin bcd[11:8] <= 0;
                if (bcd[15:12] != 9) bcd[15:12] <= bcd[15:12] + 1; else begin bcd[15:12] <= 0;
                if (bcd[19:16] != 9) bcd[19:16] <= bcd[19:16] + 1; else bcd[19:16] <= 0; end end end end
            end else ms100 <= ms100 + 1;
        end else div <= div + 1;
    end

    function [6:0] hexc(input [3:0] v);
        hexc = (v < 10) ? 7'd48 + v : 7'd55 + v;
    endfunction
    function [6:0] screen_char(input [2:0] r, input [4:0] c);
        begin
            screen_char = test_char(r, c);
            if (r == 3'd1) case (c)        // "ADDR ?? CP ?? FLIP ?"
                5'd5:  screen_char = hexc({1'b0, a7[6:4]});
                5'd6:  screen_char = hexc(a7[3:0]);
                5'd11: screen_char = hexc(cp[7:4]);
                5'd12: screen_char = hexc(cp[3:0]);
                5'd19: screen_char = sw_s2[2] ? 7'd49 : 7'd48;
                default: ;
            endcase
            if (r == 3'd5) case (c)        // "COUNT 00000"
                5'd6:  screen_char = 7'd48 + bcd[19:16];
                5'd7:  screen_char = 7'd48 + bcd[15:12];
                5'd8:  screen_char = 7'd48 + bcd[11:8];
                5'd9:  screen_char = 7'd48 + bcd[7:4];
                5'd10: screen_char = 7'd48 + bcd[3:0];
                default: ;
            endcase
        end
    endfunction

    // two MMIO writes per screen_char (cursor, character), one write every 4 clocks; whole screen ~ 1350 clocks
    reg [1:0]  wr_ph = 0;
    reg [2:0]  row = 0;
    reg [4:0]  col = 0;
    reg        step = 0;
    reg        we = 0;
    reg [14:0] wa = 0;
    reg [15:0] wd = 0;
    always @(posedge clk) begin
        we <= 1'b0;
        wr_ph <= wr_ph + 1;
        if (wr_ph == 2'd0) begin
            we <= 1'b1;
            if (!step) begin wa <= 15'h6020; wd <= {8'd0, row, col}; end
            else begin wa <= 15'h6021; wd <= {9'd0, screen_char(row, col)}; end
        end
        if (wr_ph == 2'd3) begin
            step <= ~step;
            if (step) begin
                if (col == 5'd20) begin col <= 0; row <= row + 1; end else col <= col + 1;
            end
        end
    end

    // ---- display controller (same module as the V1.1 computer)
    wire scl_oe, sda_oe;
    wire st_ok, st_init, st_nack, st_timeout;
    wire [7:0] st_errors;
    wire [15:0] st_frames;
    wire [1:0] st_probe;
    oled_console #(.QDIV(OLED_QDIV), .I2C_V2(I2C_V2)) u_oled (
        .clk(clk), .rst(rst), .clr_buf(1'b0), .bus_we(we), .bus_addr(wa), .bus_wdata(wd),
        .cfg_addr7(a7), .cfg_cp(cp), .cfg_flip(sw_s2[2]), .mode(md_s2 == 2'b11 ? 2'd0 : md_s2),
        .probe(md_s2 == 2'b11),
        .scl_oe(scl_oe), .sda_oe(sda_oe), .scl_in(oled_scl), .sda_in(oled_sda),
        .st_ok(st_ok), .st_init(st_init), .st_errors(st_errors), .st_nack(st_nack), .st_timeout(st_timeout),
        .st_frames(st_frames), .st_probe_ack(st_probe)
    );
    assign oled_scl = scl_oe ? 1'b0 : 1'bz;          // open drain: drive low or release
    assign oled_sda = sda_oe ? 1'b0 : 1'bz;

    assign led = {st_errors, 2'b00, st_probe[1], st_probe[0], st_timeout, st_nack, st_init, st_ok};
    seg7_scan u_seg (.clk(clk), .left_val({1'b0, a7, cp}), .right_val(st_frames),
                     .seg0(seg0), .seg1(seg1), .digit(digit));
endmodule
