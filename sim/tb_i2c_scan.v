`timescale 1ns / 1ps
// RTL SIMULATION of board/i2c_scan_top.v (full-address I2C scan + pin test) against
// i2c_oled_model instances at 0x3C and 0x51 on an open-drain bus with pull-ups.
module tb_i2c_scan;
    reg clk = 0;
    always #5 clk = ~clk;
    reg [7:0] sw = 8'h00;
    wire [15:0] led;
    wire [7:0] seg0, seg1, digit;
    tri1 scl, sda;
    wire a_sda, a_scl, b_sda, b_scl;
    reg  pa = 1, pb = 1, hold = 0, stuck = 0;
    assign scl = (a_scl | b_scl) ? 1'b0 : 1'bz;
    assign sda = (a_sda | b_sda) ? 1'b0 : 1'bz;
    i2c_scan_top #(.QDIV_SLOW(8), .QDIV_FAST(4), .GAP_CLKS(50), .PASS_GAP_CLKS(200), .PIN_CLKS(5000),
                   .TIMEOUT_CLKS(400)) dut (
        .clk(clk), .sw(sw), .dip(8'h00), .btn_s0(1'b0), .btn_s1(1'b0), .btn_s2(1'b0), .btn_s3(1'b0),
        .btn_s4(1'b0), .led(led), .seg0(seg0), .seg1(seg1), .digit(digit), .oled_scl(scl), .oled_sda(sda));
    i2c_oled_model #(.ADDR(7'h3C)) ma (.scl(scl), .sda(sda), .sda_pull(a_sda), .scl_pull(a_scl),
        .present(pa), .hold_scl(hold), .stuck_sda(stuck));
    i2c_oled_model #(.ADDR(7'h51)) mb (.scl(scl), .sda(sda), .sda_pull(b_sda), .scl_pull(b_scl),
        .present(pb), .hold_scl(1'b0), .stuck_sda(1'b0));

    integer fails = 0;
    task passes(input integer n);   // wait for n complete passes
        integer k;
        begin for (k = 0; k < n; k = k + 1) @(dut.beat); end
    endtask
    task check(input [8*28-1:0] name, input [6:0] f, input [6:0] l, input [7:0] n, input to);
        begin
            passes(2);
            if (dut.first !== f || dut.last !== l || dut.n_ack !== n || dut.hto !== to ||
                dut.rb_scl !== 0 || dut.rb_sda !== 0) begin
                fails = fails + 1;
                $display("FAIL %0s: first=%h last=%h n=%0d to=%b rb=%b%b (want %h %h %0d %b)", name,
                         dut.first, dut.last, dut.n_ack, dut.hto, dut.rb_scl, dut.rb_sda, f, l, n, to);
            end else $display("PASS %0s: first=%h last=%h n=%0d to=%b 7seg=%h %h led=%h", name,
                              dut.first, dut.last, dut.n_ack, dut.hto, dut.lv, dut.rv, led);
        end
    endtask
    initial begin
        sw = 8'h00; check("10k: devices 3C+51", 7'h3C, 7'h51, 8'd2, 1'b0);
        if (led[2] !== 1 || led[3] !== 0 || led[10] !== 1) begin fails = fails + 1; $display("FAIL leds %h", led); end
        sw = 8'h01; check("100k: devices 3C+51", 7'h3C, 7'h51, 8'd2, 1'b0);
        pa = 0;     check("100k: only 51", 7'h51, 7'h51, 8'd1, 1'b0);
        pb = 0; sw = 8'h00; check("10k: no device", 7'h00, 7'h00, 8'd0, 1'b0);
        hold = 1;   check("10k: SCL held low", 7'h00, 7'h00, 8'd0, 1'b1);
        hold = 0; pa = 1; check("10k: recovered 3C", 7'h3C, 7'h3C, 8'd1, 1'b0);
        // pin test: SCL low phase then SDA low phase, read back on the pads
        sw = 8'h02; repeat (2500) @(posedge clk);
        if (!(scl === 1'b0 && sda === 1'b1 && dut.lv === 16'hC0D1 && dut.rv === 16'h000C)) begin
            fails = fails + 1; $display("FAIL pin test phase SCL: scl=%b sda=%b lv=%h rv=%h", scl, sda, dut.lv, dut.rv); end
        else $display("PASS pin test phase SCL: lv=%h rv=%h", dut.lv, dut.rv);
        repeat (5000) @(posedge clk);
        if (!(scl === 1'b1 && sda === 1'b0 && dut.lv === 16'hC1D0 && dut.rv === 16'h000D)) begin
            fails = fails + 1; $display("FAIL pin test phase SDA: scl=%b sda=%b lv=%h rv=%h", scl, sda, dut.lv, dut.rv); end
        else $display("PASS pin test phase SDA: lv=%h rv=%h", dut.lv, dut.rv);
        if (dut.rb_scl !== 0 || dut.rb_sda !== 0) begin fails = fails + 1; $display("FAIL readback flags"); end
        else $display("PASS readback flags clear (pads follow the drivers)");
        if (fails) $display("RESULT FAIL %0d", fails); else $display("RESULT ALL PASS");
        $finish;
    end
endmodule
