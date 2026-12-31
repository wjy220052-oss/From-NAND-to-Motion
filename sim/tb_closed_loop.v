`timescale 1ns / 1ps
// RTL closed loop: the real hack_computer (CPU + memory + robot_link RTL) runs
// turn.hack and talks over its UART pins to a BEHAVIOURAL Romeo written in this
// testbench (NOT the firmware; a deliberately simple stand-in: ARM/ZERO/DRIVE/
// STOP, first-order turn-rate lag, 20 ms telemetry, 200 ms command lease).
// ALL DATA SIMULATED. Time is compressed: 1 simulated ms = MS clock cycles.
// Logs: cl_events.csv (command frames seen on the wire + Hack PC), cl_yaw.csv (per ms).
module tb_closed_loop;
    `include "generated/ftnm_defs.vh"
    localparam integer CPB = 16;
    localparam integer MS  = 5000;           // 5000 clocks = one simulated ms

    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    integer reason_addr, yawstop_addr, max_ms, gain_x1000, deadband, halt_ms, ccw_s1, ccw_s2;
    reg     run_r = 1'b1;
    initial begin
        if (!$value$plusargs("HALTMS=%d", halt_ms)) halt_ms = 0;   // >0: CPU run=0 from then on (step/pause)
        if (!$value$plusargs("CCWS1=%d", ccw_s1)) ccw_s1 = 1;     // H05 E-20261219-11: CCW = M1 +, M2 -
        if (!$value$plusargs("CCWS2=%d", ccw_s2)) ccw_s2 = -1;
        if (!$value$plusargs("REASON=%d", reason_addr)) reason_addr = 16;
        if (!$value$plusargs("YAWSTOP=%d", yawstop_addr)) yawstop_addr = 17;
        if (!$value$plusargs("MAXMS=%d", max_ms)) max_ms = 9000;
        if (!$value$plusargs("GAIN=%d", gain_x1000)) gain_x1000 = 900;   // deg/s per duty unit * 1000
        if (!$value$plusargs("DEADBAND=%d", deadband)) deadband = 40;
    end

    // ---- millisecond time base shared by FPGA (TICK, ms_pulse) and the robot model ----
    reg [15:0] tick = 0;
    reg ms_pulse = 0;
    integer mc = 0, now_ms = 0;
    always @(posedge clk) begin
        ms_pulse <= 0;
        if (mc == MS - 1) begin mc <= 0; ms_pulse <= 1; tick <= tick + 1; now_ms <= now_ms + 1; end
        else mc <= mc + 1;
        if (halt_ms > 0 && now_ms >= halt_ms) run_r <= 1'b0;     // CPU paused, link keeps running
    end

    wire fpga_tx;
    reg  fpga_rx = 1'b1;
    wire [15:0] led, seg;
    wire [14:0] pc;
    hack_computer #(.ROM_FILE("rom.mem"), .CLKS_PER_BIT(CPB)) dut (
        .clk(clk), .rst(rst), .run(run_r), .sw_in(16'h0), .btn_in(16'h0), .tick_ms(tick),
        .led_out(led), .seg_out(seg), .ms_pulse(ms_pulse), .uart_rx(fpga_rx), .uart_tx(fpga_tx),
        .link_tx_frame(), .link_rx_frame(),
        .commit(), .mem_we(), .mem_addr(), .mem_wdata(), .pc(pc), .ir(), .a_reg(), .d_reg()
    );

    function [7:0] crc8_byte(input [7:0] c_in, input [7:0] b);
        integer k; reg [7:0] c;
        begin c = c_in ^ b; for (k = 0; k < 8; k = k + 1) c = c[7] ? ((c << 1) ^ CRC_POLY) : (c << 1); crc8_byte = c; end
    endfunction

    // ---- behavioural robot state ----
    reg        armed = 0, cal_ok = 0, ack_ok = 0;
    reg [7:0]  ack_seq = 0, fault = 0;
    integer    m1 = 0, m2 = 0, last_drive_ms = 0;
    integer    w_mdps = 0;            // true rate, milli-deg/s
    integer    yaw_udeg = 0;          // true yaw, micro-deg
    reg [15:0] sample = 0;
    integer    fe, fy, last_cmd_ms = 0;

    // command frame receiver (decodes the FPGA TX pin)
    reg [7:0] rxb [0:9];
    integer   ri = 0;
    task automatic got_byte(input [7:0] b);
        reg [7:0] c; integer k; integer sm1, sm2;
        begin
            if (ri == 0 && b != CMD_SYNC0) ri = 0;
            else if (ri == 1 && b != CMD_SYNC1) ri = (b == CMD_SYNC0) ? 1 : 0;
            else begin
                rxb[ri] = b; ri = ri + 1;
                if (ri == 10) begin
                    ri = 0;
                    c = 0; for (k = 2; k < 9; k = k + 1) c = crc8_byte(c, rxb[k]);
                    if (c == rxb[9] && rxb[2] == CMD_TYPE) begin
                        sm1 = $signed({rxb[6], rxb[5]}); sm2 = $signed({rxb[8], rxb[7]});
                        $fwrite(fe, "%0d,%0d,%0d,%0d,%0d,%0d\n", now_ms, rxb[3], rxb[4], sm1, sm2, pc);
                        ack_seq = rxb[3];
                        last_cmd_ms = now_ms;
                        case (rxb[4])
                            OP_STOP:  begin m1 = 0; m2 = 0; armed = 0; ack_ok = 1; end
                            OP_ARM:   begin armed = cal_ok && fault == 0; ack_ok = armed; end
                            OP_ZERO:  begin if (m1 == 0 && m2 == 0) yaw_udeg = 0; ack_ok = 1; end
                            OP_DRIVE: begin
                                if (armed && fault == 0) begin m1 = sm1; m2 = sm2; last_drive_ms = now_ms; ack_ok = 1; end
                                else ack_ok = 0;
                            end
                            default: ack_ok = 0;
                        endcase
                    end
                end
            end
        end
    endtask
    initial begin : cmdrx
        integer i; reg [7:0] b;
        forever begin
            @(negedge fpga_tx);
            repeat (CPB / 2) @(posedge clk);
            for (i = 0; i < 8; i = i + 1) begin repeat (CPB) @(posedge clk); b[i] = fpga_tx; end
            repeat (CPB) @(posedge clk);
            got_byte(b);
        end
    end

    // telemetry transmitter
    task send_byte(input [7:0] b);
        integer i;
        begin
            fpga_rx = 0; repeat (CPB) @(posedge clk);
            for (i = 0; i < 8; i = i + 1) begin fpga_rx = b[i]; repeat (CPB) @(posedge clk); end
            fpga_rx = 1; repeat (CPB) @(posedge clk);
        end
    endtask
    task send_tel;
        reg [7:0] f [0:12]; reg [7:0] c; integer k; reg [15:0] y, g; reg [7:0] fl;
        begin
            y = yaw_udeg / 100000; g = w_mdps / 100;
            fl = 8'd1 | (cal_ok << 1) | (armed << 2) | ((m1 != 0 || m2 != 0) << 3) | ((m2 != 0) << 4) |
                 ((fault != 0) << 5) | (ack_ok << 6);
            f[0] = TEL_SYNC0; f[1] = TEL_SYNC1; f[2] = TEL_TYPE; f[3] = ack_seq; f[4] = fl;
            f[5] = y[7:0]; f[6] = y[15:8]; f[7] = g[7:0]; f[8] = g[15:8];
            f[9] = sample[7:0]; f[10] = sample[15:8]; f[11] = fault;
            c = 0; for (k = 2; k < 12; k = k + 1) c = crc8_byte(c, f[k]); f[12] = c;
            for (k = 0; k < 13; k = k + 1) send_byte(f[k]);
        end
    endtask

    // plant: 1 ms steps
    integer u, mag, wcmd;
    always @(posedge clk) if (ms_pulse) begin
        if (now_ms == 300) cal_ok <= 1;                         // "calibration finished"
        // lease (independent safety, like the firmware)
        if ((m1 != 0 || m2 != 0) && now_ms - last_drive_ms >= 200) begin m1 = 0; m2 = 0; fault = FAULT_COMM_TIMEOUT; armed = 0; end
        u = (ccw_s1 * m1 + ccw_s2 * m2) / 2;                    // spec robot.turn_ccw_m*_sign (plusargs CCWS1/CCWS2)
        mag = (u < 0 ? -u : u) - deadband;
        wcmd = (mag > 0) ? ((u < 0 ? -mag : mag) * gain_x1000) : 0;
        w_mdps = w_mdps + (wcmd - w_mdps) / 120;                // first-order lag, tau ~ 120 ms (1 ms steps)
        yaw_udeg = yaw_udeg + w_mdps;                           // mdps * 1 ms = micro-deg
        $fwrite(fy, "%0d,%0d,%0d,%0d,%0d,%0d\n", now_ms, yaw_udeg / 1000, w_mdps, m1, m2, $signed(seg));
    end

    initial begin : tel
        fe = $fopen("cl_events.csv", "w"); $fwrite(fe, "t_ms,seq,op,m1,m2,hack_pc\n");
        fy = $fopen("cl_yaw.csv", "w");    $fwrite(fy, "t_ms,yaw_mdeg_SIM,rate_mdps_SIM,m1,m2,seg\n");
        repeat (5) @(posedge clk); rst = 0;
        forever begin
            repeat (20) @(posedge ms_pulse);
            sample = sample + 1;
            send_tel;
        end
    end

`ifdef TRACE
    // ---- V1.1 execution trace (compiled only with -d TRACE): one line per committed instruction
    // inside [TRACE_FROM_MS, TRACE_TO_MS). Values are the RTL CPU's own registers/wires.
    integer tr_from, tr_to, tr_w0, tr_w1, ft, cyc_n = 0;
    reg     tx_ev = 0, rx_ev = 0;
    initial begin
        if (!$value$plusargs("TRACE_FROM_MS=%d", tr_from)) tr_from = 0;
        if (!$value$plusargs("TRACE_TO_MS=%d", tr_to)) tr_to = 5;
        if (!$value$plusargs("WATCH0=%d", tr_w0)) tr_w0 = 16;
        if (!$value$plusargs("WATCH1=%d", tr_w1)) tr_w1 = 17;
        ft = $fopen("exec_trace.csv", "w");
        $fwrite(ft, "cycle,t_ms,pc,instr,A,D,M_read,alu_x,alu_y,alu_out,zr,ng,jump,mem_we,mem_addr,mem_wdata,");
        $fwrite(ft, "uart_tx_frame,uart_rx_frame,watch0,watch1,led,seg\n");
    end
    always @(posedge clk) begin
        cyc_n <= cyc_n + 1;
        if (dut.link_tx_frame) tx_ev <= 1;
        if (dut.link_rx_frame) rx_ev <= 1;
        if (dut.u_cpu.state == 2'd2) begin
            tx_ev <= dut.link_tx_frame;                // events are counted per committed instruction
            rx_ev <= dut.link_rx_frame;
        end
        if (dut.u_cpu.state == 2'd2 && now_ms >= tr_from && now_ms < tr_to) begin
            $fwrite(ft, "%0d,%0d,%0d,%04h,%04h,%04h,%04h,%04h,%04h,%04h,%0d,%0d,%0d,%0d,%04h,%04h,%0d,%0d,%04h,%04h,%04h,%04h\n",
                    cyc_n, now_ms, dut.u_cpu.PC, dut.u_cpu.IR, dut.u_cpu.A, dut.u_cpu.D, dut.u_cpu.MR,
                    dut.u_cpu.D, dut.u_cpu.IR[12] ? dut.u_cpu.MR : dut.u_cpu.A, dut.u_cpu.alu_out,
                    dut.u_cpu.zr, dut.u_cpu.ng, dut.u_cpu.jump, dut.u_cpu.mem_we, dut.u_cpu.mem_addr,
                    dut.u_cpu.mem_wdata, tx_ev | dut.link_tx_frame, rx_ev | dut.link_rx_frame,
                    dut.u_mem.ram[tr_w0], dut.u_mem.ram[tr_w1], led, seg);
        end
    end
`endif

`ifdef OLED
    // ---- V1.1 (compiled only with -d OLED): the OLED console snoops the same CPU bus while the
    // robot loop runs; a behavioural I2C slave receives the frames. Default build: not present.
    wire o_scl_oe, o_sda_oe, o_m_sda, o_m_scl;
    wire o_scl = ~(o_scl_oe | o_m_scl);
    wire o_sda = ~(o_sda_oe | o_m_sda);
    wire [15:0] o_frames;
    wire [7:0]  o_errors;
    wire        o_ok;
    oled_console #(.QDIV(2), .PWR_CLKS(1000), .RETRY_CLKS(50000), .TIMEOUT_CLKS(2000)) u_oled (
        .clk(clk), .rst(rst), .clr_buf(rst), .bus_we(dut.mem_we), .bus_addr(dut.mem_addr),
        .bus_wdata(dut.mem_wdata), .cfg_addr7(7'h3C), .cfg_cp(8'h12), .cfg_flip(1'b0), .mode(2'd0),
        .probe(1'b0), .scl_oe(o_scl_oe), .sda_oe(o_sda_oe), .scl_in(o_scl), .sda_in(o_sda),
        .st_ok(o_ok), .st_init(), .st_errors(o_errors), .st_nack(), .st_timeout(), .st_frames(o_frames),
        .st_probe_ack()
    );
    i2c_oled_model #(.ADDR(7'h3C)) u_oled_slave (
        .scl(o_scl), .sda(o_sda), .sda_pull(o_m_sda), .scl_pull(o_m_scl),
        .present(1'b1), .hold_scl(1'b0), .stuck_sda(1'b0)
    );
    integer fo, io;
    initial begin : oled_dump
        wait (now_ms >= max_ms || led[14]);
        repeat (45 * MS) @(posedge clk);
        fo = $fopen("oled_fb.txt", "w");
        for (io = 0; io < 1024; io = io + 1) $fwrite(fo, "%02x\n", u_oled_slave.fb[io]);
        $fclose(fo);
        $display("OLED frames=%0d errors=%0d ok=%0d", o_frames, o_errors, o_ok);
    end
`endif

    initial begin : finish
        wait (now_ms >= max_ms || led[14]);
        repeat (50 * MS) @(posedge clk);
        $display("LASTCMD t_ms=%0d", last_cmd_ms);
        $display("RESULT reason=%0d yawstop=%0d led=%h seg=%0d final_true_mdeg=%0d armed=%0d fault=%0d t_ms=%0d",
                 dut.u_mem.ram[reason_addr], $signed(dut.u_mem.ram[yawstop_addr]), led, $signed(seg),
                 yaw_udeg / 1000, armed, fault, now_ms);
        $fclose(fe); $fclose(fy);
        $finish;
    end
endmodule
