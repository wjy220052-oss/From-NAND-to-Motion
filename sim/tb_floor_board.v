`timescale 1ns / 1ps
// Board-level simulation of the floor test (2026-12-25): real top, real ROM, real 115200-baud telemetry and command frames,
// real 1 ms tick. The Romeo is a small script: silent for 20 ms, then telemetry every 20 ms; ARMED after the first ARM frame,
// yaw grows 2 deg per frame while DRIVE frames arrive. SIMULATION, not a hardware result.
// Checks (printed): SEG 0A00 without telemetry, 0A10 with it, ARM, DRIVE duties for the switch setting, STOP after the target,
// final SEG/LED, and that pc_tx of the telemetry-mirror top is the received line delayed by two clocks (mirror errors = 0).
module tb_floor_board;
    `include "generated/ftnm_defs.vh"
    localparam integer BIT = 8680;                       // ns
    reg clk = 0; always #5 clk = ~clk;
    reg [7:0] sw = 8'b1110_0010;
    reg rx = 1'b1; wire tx, pc_tx, scl, sda; pullup(scl); pullup(sda);
    wire [15:0] led; wire [7:0] s0, s1, dg;
    ego1_top_v11log #(.ROM_FILE("rom.mem")) dut (.clk(clk), .sw(sw), .dip(8'h00), .btn_s0(1'b0), .btn_s1(1'b0), .btn_s2(1'b0),
        .btn_s3(1'b0), .btn_s4(1'b0), .led(led), .seg0(s0), .seg1(s1), .digit(dg), .uart_rx(rx), .uart_tx(tx),
        .oled_scl(scl), .oled_sda(sda), .pc_tx(pc_tx));
    wire [15:0] seg = dut.u_v11.u.seg_reg;

    // mirror check
    reg d1 = 1, d2 = 1; integer mirror_err = 0, edges = 0;
    always @(posedge clk) begin d1 <= rx; d2 <= d1; if (pc_tx !== d2) mirror_err = mirror_err + 1; end
    always @(pc_tx) edges = edges + 1;

    function [7:0] crc8(input [7:0] c, input [7:0] b); integer j; begin
        crc8 = c ^ b; for (j = 0; j < 8; j = j + 1) crc8 = crc8[7] ? {crc8[6:0], 1'b0} ^ 8'h07 : {crc8[6:0], 1'b0};
    end endfunction
    task send(input [7:0] b); integer j; begin
        rx = 0; #(BIT); for (j = 0; j < 8; j = j + 1) begin rx = b[j]; #(BIT); end rx = 1; #(BIT);
    end endtask

    reg crossed = 0, stopped = 0, shifted = 0, probe = 0; time tc = 0; integer thr = 300, phase = 0;
    // command receiver
    integer k, n = 0, arms = 0, zeros = 0, drives = 0, stops = 0, other = 0; reg [7:0] b, f [0:9];
    reg armed = 0, moving = 0; reg signed [15:0] yaw = 60, m1 = 0, m2 = 0, m1max = 0, m2max = 0; reg [7:0] ack = 0;
    initial forever begin
        @(negedge tx); #(BIT/2); for (k = 0; k < 8; k = k + 1) begin #(BIT); b[k] = tx; end #(BIT);
        if (n == 0 && b != 8'hA5) n = 0; else begin f[n] = b; n = n + 1; end
        if (n == 10) begin
            n = 0; ack = f[3]; m1 = {f[6], f[5]}; m2 = {f[8], f[7]};
            case (f[4])
                OP_ARM: begin arms = arms + 1; armed = 1; end
                OP_ZERO: begin zeros = zeros + 1; yaw = 0; end
                OP_DRIVE: begin if (crossed && !stopped && (m1 == 0 || (m1 < 50 && m1 > -50))) begin stopped = 1; $display("LATENCY target visible in telemetry -> stop/brake frame complete: %0d us (loop phase %0d us)", ($time - tc) / 1000, (tc / 1000) % 20000); if (probe) $finish; end
                    drives = drives + 1; moving = (m1 != 0 || m2 != 0); if (moving) begin m1max = m1; m2max = m2; end end
                OP_STOP: begin stops = stops + 1; moving = 0; armed = 0; end
                default: other = other + 1;
            endcase
        end
    end
    // telemetry
    reg [7:0] c, t [0:12]; integer q; reg [15:0] smp = 0; time t0;
    initial begin
        #20_000_000;
        $display("T20 seg=%04h led=%04h pc_edges=%0d", seg, led, edges);
        forever begin
            if (moving && !shifted) begin shifted = 1; #(phase * 1000); end      // vary telemetry against the 20 ms loop
            t0 = $time;
            if (moving) yaw = (m1 > m2) ? yaw + 20 : yaw - 20;
            smp = smp + 2;
            t[0] = 8'h5A; t[1] = 8'hA5; t[2] = 8'h81; t[3] = ack; t[4] = 8'h03 | (armed << 2) | (moving << 3) | (moving << 4);
            {t[6], t[5]} = yaw; {t[8], t[7]} = moving ? 16'd1000 : 16'd0; {t[10], t[9]} = smp; t[11] = 0;
            c = 0; for (q = 2; q < 12; q = q + 1) c = crc8(c, t[q]); t[12] = c;
            for (q = 0; q < 13; q = q + 1) send(t[q]);
            if (moving && !crossed && ((yaw >= thr) || (yaw <= -thr))) begin crossed = 1; tc = $time; end
            #(20_000_000 - ($time - t0));
        end
    end
    reg seen10 = 0; always @(seg) if (seg == 16'h0A10 && !seen10) begin seen10 = 1; $display("WAIT_BOOT at %0d ms", $time / 1000000); end
    integer w;
    initial begin
        if ($value$plusargs("SW=%d", w)) sw = w[7:0];
        if ($value$plusargs("THR=%d", w)) thr = w;
        if ($value$plusargs("PHASE=%d", w)) phase = w;
        if ($test$plusargs("PROBE")) probe = 1;
        wait (led[14]); #1_000_000;
        $display("RESULT seg=%04h led=%04h arms=%0d zeros=%0d drives=%0d stops=%0d other=%0d m1=%0d m2=%0d yaw=%0d mirror_err=%0d t_ms=%0d",
            seg, led, arms, zeros, drives, stops, other, m1max, m2max, yaw, mirror_err, $time / 1000000);
        $finish;
    end
    integer tmax = 2600;                                 // ms; longer for programs/motion/final_demo.mo
    initial begin #1 if ($value$plusargs("TMAX=%d", w)) tmax = w; repeat (tmax) #1_000_000; $display("TIMEOUT seg=%04h led=%04h arms=%0d drives=%0d", seg, led, arms, drives); $finish; end
endmodule
