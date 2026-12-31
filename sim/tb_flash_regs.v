`timescale 1ns / 1ps
// Behavioural N25Q-like flash (read registers only) for board/flash_regs_top.v. SIMULATION.
// Records every opcode; any opcode outside the read-only list, or a clocked partial opcode, is a violation.
module tb_flash_regs;
    reg clk = 0; always #5 clk = ~clk;
    reg [7:0] sw = 0;
    wire [15:0] led; wire [7:0] s0, s1, dg; wire cs, mosi; reg miso = 1'b1;
    reg [7:0] mfg = 8'h20; integer m;
    flash_regs_top #(.HALF(5), .GAP(200)) dut (.clk(clk), .sw(sw), .dip(8'h00), .btn_s0(1'b0), .btn_s1(1'b0),
        .btn_s2(1'b0), .btn_s3(1'b0), .btn_s4(1'b0), .led(led), .seg0(s0), .seg1(s1), .digit(dg),
        .qspi_cs_n(cs), .qspi_mosi(mosi), .qspi_miso(miso), .qspi_wp_n(1'b1), .qspi_hold_n(1'b1));
    wire sck = dut.cclk;
    integer n = 0, bad = 0, cmds = 0, micron_cmds = 0; reg [7:0] opc = 0; reg [23:0] d = 0; reg [7:0] sr = 8'h00;
    always @(negedge cs) n = 0;
    always @(posedge sck) if (!cs) begin
        if (n < 8) opc = {opc[6:0], mosi};
        n = n + 1;
        if (n == 8) begin
            cmds = cmds + 1;
            case (opc)
                8'h9F: d = {mfg, 16'hBA17};
                8'h05: d = {sr, 16'h0};
                8'hB5: begin d = 24'hFFFE00; micron_cmds = micron_cmds + 1; end
                8'h70: begin d = 24'h800000; micron_cmds = micron_cmds + 1; end
                8'h85: begin d = 24'hFB0000; micron_cmds = micron_cmds + 1; end
                8'h65: begin d = 24'hDF0000; micron_cmds = micron_cmds + 1; end
                default: begin bad = bad + 1; $display("VIOLATION opcode %02h", opc); end
            endcase
        end
    end
    always @(negedge sck) if (!cs && n >= 8) begin #6 miso = d[23]; d = {d[22:0], 1'b1}; end
    always @(posedge cs) if (n != 0 && n < 16) begin bad = bad + 1; $display("VIOLATION short frame %0d", n); end
    initial begin
        if ($value$plusargs("MFG=%h", m)) mfg = m[7:0];
        #400_000;
        $display("RESULT done=%b id=%06h sr=%02h nvcr=%04h fsr=%02h vcr=%02h evcr=%02h same=%0d differs=%b cmds=%0d micron_cmds=%0d bad=%0d",
            led[0], dut.first[79:56], dut.first[55:48], dut.first[47:32], dut.first[31:24], dut.first[23:16],
            dut.first[15:8], dut.same, led[15], cmds, micron_cmds, bad);
        sr = 8'h1C; #400_000;                                 // block-protect bits change -> LED15
        $display("RESULT2 differs=%b bad=%0d", led[15], bad);
        $finish;
    end
endmodule
