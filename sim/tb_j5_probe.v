`timescale 1ns / 1ps
module tb_j5_probe;
    reg clk = 0; always #5 clk = ~clk;
    reg [31:0] j5 = 0; reg [7:0] dip = 0;
    wire [15:0] led; wire [7:0] s0, s1, dg;
    j5_probe #(.PULL_IS_UP(0)) dn (.clk(clk), .j5(j5), .dip(dip), .led(led), .seg0(s0), .seg1(s1), .digit(dg));
    j5_probe #(.PULL_IS_UP(1)) up (.clk(clk), .j5(~j5), .dip(dip), .led(), .seg0(), .seg1(), .digit());
    integer f = 0;
    task chk(input [31:0] v, input [15:0] l, input [15:0] r);
        begin
            j5 = v; repeat (5) @(posedge clk);
            if (dn.left_val !== l || dn.right_val !== r || up.left_val !== l || up.right_val !== r) begin
                f = f + 1; $display("FAIL v=%h left=%h right=%h exp %h %h", v, dn.left_val, dn.right_val, l, r);
            end else $display("ok v=%h -> %h %h", v, l, r);
        end
    endtask
    initial begin
        chk(32'h0, 16'hEEEE, 16'h0000);
        chk(32'h1 << 14, 16'h0015, 16'h0001);          // J5-15 only
        chk((32'h1 << 15) | (32'h1 << 31), 16'h0016, 16'h0002);   // J5-16 + J5-32
        chk(32'hFFFFFFFF, 16'h0001, 16'h0032);
        dip = 1; chk(32'h1 << 16, 16'h0017, 16'h0001); if (led !== 16'h0001) begin f = f + 1; $display("FAIL led"); end
        $display("RESULT %s", f ? "FAIL" : "PASS"); $finish;
    end
endmodule
