`timescale 1ns / 1ps
// V1.1 top: the V1.0 board design (Hack computer + robot link on J5-15/16, unchanged) plus the
// FPGA-driven OLED console on J5-17 (SCL) / J5-18 (SDA). The console only SNOOPS the CPU's data
// writes to 0x6020-0x6024; it has no path back into the CPU, memory or robot link, so a missing
// or faulty display cannot stall the program or affect the safety logic.
// OLED_ADDR / OLED_CP / OLED_FLIP: build-time values chosen from the OLED standalone test.
// OLED_QDIV / OLED_I2C_V2: FROZEN 2026-12-19 to the hardware-proven driver (oled_show_v2 lit the
// SSD1312 on the EGo1): rtl/v11/i2c_master_v2.v at 10 kHz (QDIV 2500), pins at DRIVE 16 (XDC).
// The original engine (i2c_master.v) had a 10 ns data setup time and got no ACK on hardware.
module ego1_top_v11 #(
    parameter ROM_FILE = "rom.mem",
    parameter [6:0] OLED_ADDR = 7'h3C,
    parameter [7:0] OLED_CP = 8'h12,
    parameter       OLED_FLIP = 1'b0,
    parameter integer OLED_QDIV = 2500,
    parameter integer OLED_I2C_V2 = 1
) (
    input  wire clk, input wire [7:0] sw, input wire [7:0] dip,
    input  wire btn_s0, btn_s1, btn_s2, btn_s3, btn_s4,
    output wire [15:0] led, output wire [7:0] seg0, output wire [7:0] seg1, output wire [7:0] digit,
    input  wire uart_rx, output wire uart_tx,
    inout  wire oled_scl, inout wire oled_sda
);
    wire        bus_we, cpu_rst;
    wire [14:0] bus_addr;
    wire [15:0] bus_wdata;
    ego1_board #(.ROM_FILE(ROM_FILE)) u (
        .clk(clk), .sw(sw), .dip(dip), .btn_s0(btn_s0), .btn_s1(btn_s1), .btn_s2(btn_s2),
        .btn_s3(btn_s3), .btn_s4(btn_s4), .led(led), .seg0(seg0), .seg1(seg1), .digit(digit),
        .uart_rx(uart_rx), .uart_tx(uart_tx),
        .bus_we(bus_we), .bus_addr(bus_addr), .bus_wdata(bus_wdata), .cpu_rst(cpu_rst)
    );

    reg [7:0] por = 0;
    always @(posedge clk) if (por != 8'hFF) por <= por + 1;

    wire scl_oe, sda_oe;
    oled_console #(.QDIV(OLED_QDIV), .I2C_V2(OLED_I2C_V2)) u_oled (
        .clk(clk), .rst(por != 8'hFF), .clr_buf(cpu_rst), .bus_we(bus_we), .bus_addr(bus_addr),
        .bus_wdata(bus_wdata), .cfg_addr7(OLED_ADDR), .cfg_cp(OLED_CP), .cfg_flip(OLED_FLIP),
        .mode(2'd0), .probe(1'b0),
        .scl_oe(scl_oe), .sda_oe(sda_oe), .scl_in(oled_scl), .sda_in(oled_sda),
        .st_ok(), .st_init(), .st_errors(), .st_nack(), .st_timeout(), .st_frames(), .st_probe_ack()
    );
    assign oled_scl = scl_oe ? 1'b0 : 1'bz;
    assign oled_sda = sda_oe ? 1'b0 : 1'bz;
endmodule
