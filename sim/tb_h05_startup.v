`timescale 1ns / 1ps
// H05 start-up regression (added 2026-12-19 after hardware report "SEG stays 0000, S4 no effect").
// Board-level: the REAL ego1_top_link (power-on reset, S4 debounce, DIP clock mode, robot_link UART)
// with the SHIPPED h05_wheel_test ROM. No Romeo model: the ESP never arms, so the program must sit
// in WAITARM showing 0A01 and sending ARM frames every 300 ms. ALL DATA SIMULATED.
//   +DIP=<0..255>  DIP switch value (default 0 = full speed)   +MAXMS=<ms> run time (default 700)
// Prints: RESULT seg=<hex> led=<hex> pc=<hex> frames=<n> first_op=<n> arm_frames=<n> t_first_ms=<n>
module tb_h05_startup;
    `include "generated/ftnm_defs.vh"
    localparam integer BIT = 100_000_000 / UART_BAUD;     // clocks per UART bit (same as RTL)

    reg clk = 0;
    always #5 clk = ~clk;                                 // 100 MHz, as on the EGo1
    reg [7:0] sw = 8'h00, dip = 8'h00;
    reg s0 = 0, s1 = 0, s2 = 0, s3 = 0, s4 = 0;
    wire [15:0] led;
    wire [7:0] seg0, seg1, digit;
    wire tx;

    ego1_top_link #(.ROM_FILE("rom.mem")) dut (
        .clk(clk), .sw(sw), .dip(dip), .btn_s0(s0), .btn_s1(s1), .btn_s2(s2), .btn_s3(s3), .btn_s4(s4),
        .led(led), .seg0(seg0), .seg1(seg1), .digit(digit), .uart_rx(1'b1), .uart_tx(tx));

    // ---- UART byte decoder on the FPGA TX pin ----
    integer frames = 0, arm_frames = 0, first_op = -1, t_first_ms = -1, nb = 0, k, maxms, dipv;
    reg [7:0] b, prev = 0;
    reg want_op = 0;
    initial begin
        forever begin
            @(negedge tx);
            #(BIT * 10 / 2);                              // middle of start bit
            for (k = 0; k < 8; k = k + 1) begin #(BIT * 10); b[k] = tx; end
            #(BIT * 10);                                  // stop bit
            if (want_op) nb = nb + 1;
            if (want_op && nb == 3) begin                 // A5 5A | TYPE | SEQ | OP ...
                frames = frames + 1;
                if (first_op < 0) begin first_op = b; t_first_ms = $time / 1_000_000; end
                if (b == OP_ARM) arm_frames = arm_frames + 1;
                want_op = 0;
            end
            if (prev == CMD_SYNC0 && b == CMD_SYNC1) begin want_op = 1; nb = 0; end
            prev = b;
        end
    end

    initial begin
        if (!$value$plusargs("DIP=%d", dipv)) dipv = 0;
        if (!$value$plusargs("MAXMS=%d", maxms)) maxms = 700;
        dip = dipv[7:0];
        #(64'd1_000_000 * maxms);
        $display("RESULT seg=%04h led=%04h pc=%04h frames=%0d first_op=%0d arm_frames=%0d t_first_ms=%0d",
                 dut.u.seg_reg, led, dut.u.pc, frames, first_op, arm_frames, t_first_ms);
        $finish;
    end
endmodule
