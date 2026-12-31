`timescale 1ns / 1ps
// Trace testbench for hack_computer.
// Reads rom.mem from the working directory, runs +N=<commits> instructions,
// writes one line per committed instruction to trace.txt:
//   pc ir we addr wdata A_new D_new PC_new      (hex)
// and a final dump of RAM[0..4095], LED, SEG to final.txt.
// +STALL=1 randomly withholds `run` to exercise the clock-enable path
// (the trace must be identical with or without stalls).
module tb_hack;
    reg clk = 0;
    reg rst = 1;
    reg run = 0;
    always #5 clk = ~clk;   // 100 MHz

    wire        commit, mem_we;
    wire [14:0] mem_addr, pc;
    wire [15:0] mem_wdata, ir, a_reg, d_reg, led, seg;

    hack_computer #(.ROM_FILE("rom.mem")) dut (
        .clk(clk), .rst(rst), .run(run),
        .sw_in(16'h1234), .btn_in(16'h0000), .tick_ms(16'h0000),
        .led_out(led), .seg_out(seg),
        .ms_pulse(1'b0), .uart_rx(1'b1), .uart_tx(), .link_tx_frame(), .link_rx_frame(),
        .commit(commit), .mem_we(mem_we), .mem_addr(mem_addr), .mem_wdata(mem_wdata),
        .pc(pc), .ir(ir), .a_reg(a_reg), .d_reg(d_reg)
    );

    integer n_target, stall, count, fd, i, seed;
    reg [14:0] t_pc; reg [15:0] t_ir, t_wd; reg t_we; reg [14:0] t_addr;

    initial begin
        if (!$value$plusargs("N=%d", n_target)) n_target = 1000;
        if (!$value$plusargs("STALL=%d", stall)) stall = 0;
        seed = 12345;
        // +RAMINIT: preload RAM16K from ram_init.mem (hex, 16384 lines), after
        // hack_memory's time-0 zero fill. Models a .tst "set RAM[i] v" setup.
        if ($test$plusargs("RAMINIT")) begin
            #1;
            $readmemh("ram_init.mem", dut.u_mem.ram);
        end
        count = 0;
        fd = $fopen("trace.txt", "w");
        repeat (3) @(posedge clk);
        rst <= 0;
    end

    // run / stall generator
    always @(posedge clk) begin
        if (rst) run <= 0;
        else if (stall) run <= ($random(seed) & 3) == 0;
        else run <= 1;
    end

    always @(posedge clk) begin
        if (!rst && commit) begin
            t_pc = pc; t_ir = ir; t_we = mem_we; t_addr = mem_addr; t_wd = mem_wdata;
            #1;
            $fwrite(fd, "%04h %04h %0d %04h %04h %04h %04h %04h\n",
                    {1'b0, t_pc}, t_ir, t_we, t_we ? {1'b0, t_addr} : 16'h0,
                    t_we ? t_wd : 16'h0, a_reg, d_reg, {1'b0, pc});
            count = count + 1;
            if (count >= n_target) begin
                $fclose(fd);
                fd = $fopen("final.txt", "w");
                for (i = 0; i < 4096; i = i + 1)
                    $fwrite(fd, "RAM %0d %04h\n", i, dut.u_mem.ram[i]);
                $fwrite(fd, "LED %04h\nSEG %04h\n", led, seg);
                $fclose(fd);
                $finish;
            end
        end
    end

    initial begin
        #50_000_000;
        $display("TIMEOUT");
        $finish;
    end
endmodule
