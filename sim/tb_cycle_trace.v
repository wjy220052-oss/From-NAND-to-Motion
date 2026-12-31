`timescale 1ns / 1ps
// Per-clock trace of the CPU for presentation material (RTL SIMULATION data).
// Writes cycle_trace.csv: cycle, state, pc, ir, A, D, mem_addr, mem_q, we, wdata, commit
module tb_cycle_trace;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    integer n_cycles, fd, cyc = 0;
    initial if (!$value$plusargs("CYCLES=%d", n_cycles)) n_cycles = 120;

    wire        commit, mem_we;
    wire [14:0] mem_addr, pc;
    wire [15:0] mem_wdata, ir, a_reg, d_reg;
    hack_computer #(.ROM_FILE("rom.mem")) dut (
        .clk(clk), .rst(rst), .run(1'b1), .sw_in(16'h0), .btn_in(16'h0), .tick_ms(16'h0),
        .led_out(), .seg_out(), .ms_pulse(1'b0), .uart_rx(1'b1), .uart_tx(), .link_tx_frame(), .link_rx_frame(),
        .commit(commit), .mem_we(mem_we), .mem_addr(mem_addr), .mem_wdata(mem_wdata),
        .pc(pc), .ir(ir), .a_reg(a_reg), .d_reg(d_reg)
    );

    initial begin
        fd = $fopen("cycle_trace.csv", "w");
        $fwrite(fd, "cycle,state,pc,rom_q,ir,A,D,mem_addr,mem_q,we,wdata,commit\n");
        repeat (2) @(posedge clk);
        rst <= 0;
    end
    always @(negedge clk) if (!rst) begin
        $fwrite(fd, "%0d,%0d,%0d,%04h,%04h,%0d,%0d,%0d,%04h,%0d,%04h,%0d\n", cyc, dut.u_cpu.state, pc,
                dut.u_cpu.rom_q, ir, $signed(a_reg), $signed(d_reg), mem_addr, dut.u_cpu.mem_q, mem_we,
                mem_wdata, commit);
        cyc = cyc + 1;
        if (cyc >= n_cycles) begin $fclose(fd); $finish; end
    end
endmodule
