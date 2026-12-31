`timescale 1ns / 1ps
// RTL SIMULATION: board/i2c_min_top.v (independent minimal I2C master) and board/pin_static_top.v.
module tb_i2c_min;
    reg clk = 0;
    always #5 clk = ~clk;
    reg [7:0] sw = 0;
    wire [15:0] led, led2; wire [7:0] s0, s1, dg, t0, t1, tg;
    tri1 scl, sda, scl2, sda2;
    wire m_sda, m_scl;
    reg present = 1;
    assign scl = m_scl ? 1'b0 : 1'bz;
    assign sda = m_sda ? 1'b0 : 1'bz;
    i2c_min_top #(.QTICKS(20), .GAP_TICKS(500)) dut (.clk(clk), .sw(8'h0), .dip(8'h0),
        .btn_s0(1'b0), .btn_s1(1'b0), .btn_s2(1'b0), .btn_s3(1'b0), .btn_s4(1'b0),
        .led(led), .seg0(s0), .seg1(s1), .digit(dg), .oled_scl(scl), .oled_sda(sda));
    i2c_oled_model #(.ADDR(7'h3C)) m (.scl(scl), .sda(sda), .sda_pull(m_sda), .scl_pull(m_scl),
        .present(present), .hold_scl(1'b0), .stuck_sda(1'b0));
    pin_static_top ps (.clk(clk), .sw(sw), .dip(8'h0), .btn_s0(1'b0), .btn_s1(1'b0), .btn_s2(1'b0),
        .btn_s3(1'b0), .btn_s4(1'b0), .led(led2), .seg0(t0), .seg1(t1), .digit(tg), .oled_scl(scl2), .oled_sda(sda2));
    integer fails = 0;
    initial begin
        repeat (8000) @(posedge clk);
        if (dut.rx_last !== 9'h0F0 || dut.n_ack < 2 || dut.scl_bad_last) begin fails = fails + 1;
            $display("FAIL ack: rx=%h n=%0d sclbad=%b", dut.rx_last, dut.n_ack, dut.scl_bad_last); end
        else $display("PASS device 0x3C: sampled bits=%h (0x78 + ACK) n_ack=%0d 7seg=%h %h", dut.rx_last, dut.n_ack, dut.lv, dut.rv);
        if (m.n_addr_ack < 2) begin fails = fails + 1; $display("FAIL model saw %0d address ACKs", m.n_addr_ack); end
        else $display("PASS model decoded address and ACKed %0d times", m.n_addr_ack);
        present = 0; repeat (6000) @(posedge clk);
        if (dut.rx_last !== 9'h0F1) begin fails = fails + 1; $display("FAIL nack: rx=%h", dut.rx_last); end
        else $display("PASS no device: sampled bits=%h (0x78 + NACK) 7seg=%h %h", dut.rx_last, dut.lv, dut.rv);
        sw = 0; repeat (10) @(posedge clk);
        if (!(scl2 === 0 && sda2 === 1 && ps.lv === 16'hC0D1 && ps.rv === 16'h000C)) begin fails = fails + 1; $display("FAIL static 00"); end
        else $display("PASS static SW=00: SCL low, SDA released, 7seg %h %h", ps.lv, ps.rv);
        sw = 1; repeat (10) @(posedge clk);
        if (!(scl2 === 1 && sda2 === 0 && ps.lv === 16'hC1D0 && ps.rv === 16'h000D)) begin fails = fails + 1; $display("FAIL static 01"); end
        else $display("PASS static SW=01: SDA low, SCL released, 7seg %h %h", ps.lv, ps.rv);
        sw = 2; repeat (10) @(posedge clk);
        if (!(scl2 === 1 && sda2 === 1 && ps.lv === 16'hC1D1 && ps.rv === 16'h0000)) begin fails = fails + 1; $display("FAIL static 1x"); end
        else $display("PASS static SW=1x: both released, 7seg %h %h", ps.lv, ps.rv);
        if (fails) $display("RESULT FAIL %0d", fails); else $display("RESULT ALL PASS");
        $finish;
    end
    // open drain: the DUTs must never drive a line high
    always @(posedge clk) if (dut.oled_scl === 1'b1 && m_scl) begin fails = fails + 1; $display("FAIL SCL contention"); end
endmodule
