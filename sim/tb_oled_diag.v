`timescale 1ns / 1ps
// RTL SIMULATION of board/oled_diag_top.v (minimal switch/LED + I2C address-scan diagnostic)
// against two i2c_oled_model instances (0x3C and 0x3D) on an open-drain bus with pull-ups.
module tb_oled_diag;
    reg clk = 0;
    always #5 clk = ~clk;
    reg [7:0] sw = 8'h00, dip = 8'h00;
    wire [15:0] led;
    wire [7:0] seg0, seg1, digit;
    tri1 scl, sda;                               // pull-ups
    wire m1_sda, m1_scl, m2_sda, m2_scl;
    reg  p3c = 0, p3d = 0, hold = 0, stuck = 0;
    assign scl = (m1_scl | m2_scl) ? 1'b0 : 1'bz;
    assign sda = (m1_sda | m2_sda) ? 1'b0 : 1'bz;

    oled_diag_top #(.QDIV(4), .PWR_CLKS(100), .GAP_CLKS(300), .TIMEOUT_CLKS(400)) dut (
        .clk(clk), .sw(sw), .dip(dip), .btn_s0(1'b0), .btn_s1(1'b0), .btn_s2(1'b0), .btn_s3(1'b0),
        .btn_s4(1'b0), .led(led), .seg0(seg0), .seg1(seg1), .digit(digit), .oled_scl(scl), .oled_sda(sda));
    i2c_oled_model #(.ADDR(7'h3C)) m1 (.scl(scl), .sda(sda), .sda_pull(m1_sda), .scl_pull(m1_scl),
        .present(p3c), .hold_scl(hold), .stuck_sda(stuck));
    i2c_oled_model #(.ADDR(7'h3D)) m2 (.scl(scl), .sda(sda), .sda_pull(m2_sda), .scl_pull(m2_scl),
        .present(p3d), .hold_scl(1'b0), .stuck_sda(1'b0));

    integer fails = 0;
    task check(input [8*24-1:0] name, input [3:0] e3c, input [3:0] e3d, input eScl, input eSda);
        begin
            repeat (6000) @(posedge clk);
            if (dut.res3c !== e3c || dut.res3d !== e3d || dut.scl_idle !== eScl || dut.sda_idle !== eSda) begin
                fails = fails + 1;
                $display("FAIL %0s: 3C=%h 3D=%h sclIdle=%b sdaIdle=%b (want %h %h %b %b)", name,
                         dut.res3c, dut.res3d, dut.scl_idle, dut.sda_idle, e3c, e3d, eScl, eSda);
            end else
                $display("PASS %0s: 3C=%h 3D=%h sclIdle=%b sdaIdle=%b", name, dut.res3c, dut.res3d,
                         dut.scl_idle, dut.sda_idle);
        end
    endtask

    integer beats0;
    initial begin
        // switches -> LEDs, independent of the bus
        sw = 8'hA5; dip = 8'h3C; repeat (10) @(posedge clk);
        if (led !== 16'h3CA5) begin fails = fails + 1; $display("FAIL led map: %h", led); end
        else $display("PASS led map: led=%h (dip=3C sw=A5)", led);
        if (dut.rv !== 16'h3CA5) begin fails = fails + 1; $display("FAIL seg right value %h", dut.rv); end
        else $display("PASS 7seg right = dip,sw = %h", dut.rv);
        check("no device", 4'hE, 4'hE, 1'b1, 1'b1);
        p3c = 1; check("device at 3C", 4'hA, 4'hE, 1'b1, 1'b1);
        p3c = 0; p3d = 1; check("device at 3D", 4'hE, 4'hA, 1'b1, 1'b1);
        p3c = 1; check("both", 4'hA, 4'hA, 1'b1, 1'b1);
        p3c = 0; p3d = 0; hold = 1; check("SCL held low", 4'hF, 4'hF, 1'b0, 1'b1);
        hold = 0; stuck = 1; check("SDA held low", 4'h5, 4'h5, 1'b1, 1'b0);
        stuck = 0; p3c = 1; check("recovered, 3C", 4'hA, 4'hE, 1'b1, 1'b1);
        if (dut.lv !== {4'hC, 4'hA, 4'hD, 4'hE}) begin fails = fails + 1; $display("FAIL seg left %h", dut.lv); end
        else $display("PASS 7seg left = %h", dut.lv);
        // the FPGA must never drive a line high
        $display(fails ? "RESULT FAIL %0d" : "RESULT ALL PASS", fails);
        $finish;
    end
    always @(posedge clk) begin
        if (dut.oled_scl === 1'b1 && (m1_scl | m2_scl)) begin $display("FAIL contention SCL"); fails = fails + 1; end
    end
endmodule
