`timescale 1ns / 1ps
// Unit testbench for rtl/robot_link.v (+ uart_tx/uart_rx).
// Expected bytes come from the Python reference (tools/ftnm_spec.py) via
// tx_expect.mem / rx_frames.mem written by tools/run_link_tests.py.
// Prints one "CHECK <name> PASS|FAIL ..." line per check, then "DONE".
module tb_robot_link;
    `include "generated/ftnm_defs.vh"
    localparam integer CPB = 16;            // fast UART for simulation
    localparam integer MS  = 4000;          // clocks per simulated millisecond

    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg  [14:0] addr = 0;
    reg  [15:0] wdata = 0;
    reg         we = 0;
    wire [15:0] rdata;
    reg         rx_line = 1'b1;
    wire        tx_line;
    reg         ms_pulse = 0;
    integer     mscnt = 0;
    reg         ms_enable = 1;
    always @(posedge clk) begin
        ms_pulse <= 0;
        if (ms_enable) begin
            if (mscnt == MS - 1) begin mscnt <= 0; ms_pulse <= 1; end
            else mscnt <= mscnt + 1;
        end
    end

    robot_link #(.CLKS_PER_BIT(CPB)) dut (
        .clk(clk), .rst(rst), .ms_pulse(ms_pulse), .addr(addr), .wdata(wdata), .we(we),
        .rdata(rdata), .uart_rx_i(rx_line), .uart_tx_o(tx_line),
        .tx_frame_start(), .rx_frame_ok()
    );

    reg [7:0] tx_expect [0:49];
    reg [7:0] rxf [0:12*13+12];
    initial begin
        $readmemh("tx_expect.mem", tx_expect);
        $readmemh("rx_frames.mem", rxf);
    end

    integer fails = 0, checks = 0;
    task check(input [8*32-1:0] name, input [15:0] got, input [15:0] exp);
        begin
            checks = checks + 1;
            if (got === exp) $display("CHECK %0s PASS %h", name, got);
            else begin fails = fails + 1; $display("CHECK %0s FAIL got=%h exp=%h", name, got, exp); end
        end
    endtask

    // ---- bus helpers (one write = one clock strobe, like the CPU's EXEC cycle) ----
    task wr(input [14:0] a, input [15:0] d);
        begin @(negedge clk); addr = a; wdata = d; we = 1; @(negedge clk); we = 0; end
    endtask
    task rd(input [14:0] a, output [15:0] d);
        begin @(negedge clk); addr = a; #1 d = rdata; end
    endtask
    task wait_ms(input integer n); begin repeat (n * MS) @(posedge clk); end endtask

    // ---- TB UART transmitter (drives the DUT's RX) ----
    task uart_send(input [7:0] b, input stop_ok);
        integer i;
        begin
            rx_line = 0; repeat (CPB) @(posedge clk);
            for (i = 0; i < 8; i = i + 1) begin rx_line = b[i]; repeat (CPB) @(posedge clk); end
            rx_line = stop_ok; repeat (CPB) @(posedge clk);
            rx_line = 1; repeat (2) @(posedge clk);
        end
    endtask
    task send_frame(input integer idx);
        integer i;
        begin for (i = 0; i < 13; i = i + 1) uart_send(rxf[idx * 13 + i], 1); repeat (CPB) @(posedge clk); end
    endtask

    // ---- TB UART receiver (decodes the DUT's TX) ----
    reg [7:0] got_tx [0:63];
    integer ntx = 0;
    initial begin : rxmon
        integer i;
        reg [7:0] b;
        forever begin
            @(negedge tx_line);
            repeat (CPB / 2) @(posedge clk);
            for (i = 0; i < 8; i = i + 1) begin repeat (CPB) @(posedge clk); b[i] = tx_line; end
            repeat (CPB) @(posedge clk);
            if (tx_line !== 1'b1) begin fails = fails + 1; $display("CHECK tx_stop_bit FAIL"); end
            got_tx[ntx] = b; ntx = ntx + 1;
        end
    end

    task send_cmd(input [7:0] op, input [15:0] m1, input [15:0] m2);
        reg [15:0] st;
        begin
            wr(A_ROBOT_OP, op); wr(A_ROBOT_M1, m1); wr(A_ROBOT_M2, m2); wr(A_ROBOT_SEND, 1);
            rd(A_ROBOT_STATUS, st);
            while (st[ST_TX_BUSY]) rd(A_ROBOT_STATUS, st);
            repeat (2 * CPB) @(posedge clk);
        end
    endtask

    reg [15:0] v, st;
    integer i, nbefore;
    initial begin
        repeat (5) @(posedge clk);
        rst = 0;
        // ---------- 1. reset state ----------
        rd(A_ROBOT_STATUS, v); check("reset_status", v, 16'h0000);
        rd(A_ROBOT_AGE, v);    check("reset_age", v, 16'h7FFF);
        check("reset_tx_idle", tx_line, 1'b1);
        rd(A_ROBOT_YAW, v);    check("reset_yaw", v, 16'h0000);

        // ---------- 2. TX: the 5 historical command vectors ----------
        send_cmd(OP_STOP, 0, 0);
        send_cmd(OP_ARM, 0, 0);
        send_cmd(OP_ZERO, 0, 0);
        send_cmd(OP_DRIVE, 16'd160, -16'sd160);
        send_cmd(OP_STOP, 0, 0);
        check("tx_byte_count", ntx, 50);
        for (i = 0; i < 50; i = i + 1)
            if (got_tx[i] !== tx_expect[i]) begin
                fails = fails + 1; $display("CHECK tx_vector_byte%0d FAIL got=%h exp=%h", i, got_tx[i], tx_expect[i]);
            end
        checks = checks + 1;
        $display("CHECK tx_vectors_50_bytes %0s", (fails == 0) ? "PASS" : "FAIL(see above)");
        rd(A_ROBOT_SEND, v); check("tx_seq_after_5", v, 16'd5);

        // ---------- 3. busy + overrun ----------
        wr(A_ROBOT_SEND, 1);
        rd(A_ROBOT_STATUS, v); check("tx_busy_during_frame", v[ST_TX_BUSY], 1'b1);
        nbefore = ntx;
        wr(A_ROBOT_SEND, 1);                       // dropped
        rd(A_ROBOT_STATUS, v); check("tx_overrun_set", v[ST_TX_OVERRUN], 1'b1);
        rd(A_ROBOT_SEND, v);   check("tx_seq_not_advanced", v, 16'd6);
        rd(A_ROBOT_STATUS, st); while (st[ST_TX_BUSY]) rd(A_ROBOT_STATUS, st);
        repeat (40 * CPB) @(posedge clk);
        check("tx_only_one_frame", ntx - nbefore, 10);
        wr(A_ROBOT_SNAP, 1);
        rd(A_ROBOT_STATUS, v); check("overrun_cleared_by_snap", v[ST_TX_OVERRUN], 1'b0);

        // ---------- 4. RX golden telemetry ----------
        send_frame(0);
        rd(A_ROBOT_STATUS, v);
        check("rx_new", v[ST_RX_NEW], 1'b1);
        check("rx_ever", v[ST_RX_EVER], 1'b1);
        check("rx_fresh", v[ST_RX_FRESH], 1'b1);
        rd(A_ROBOT_YAW, v);  check("yaw_before_snap_unchanged", v, 16'h0000);
        wr(A_ROBOT_SNAP, 1);
        rd(A_ROBOT_YAW, v);    check("yaw_900", v, 16'd900);
        rd(A_ROBOT_GZ, v);     check("gz_minus125", v, 16'hFF83);
        rd(A_ROBOT_SAMPLE, v); check("sample_100", v, 16'd100);
        rd(A_ROBOT_ACK, v);    check("ack_4", v, 16'd4);
        rd(A_ROBOT_FLAGS, v);  check("flags_5f_fault0", v, 16'h005F);
        rd(A_ROBOT_STATUS, v); check("rx_new_cleared", v[ST_RX_NEW], 1'b0);
        rd(A_ROBOT_RXOK, v);   check("rxok_1", v, 16'd1);

        // ---------- 5. bad CRC ----------
        send_frame(1);
        rd(A_ROBOT_STATUS, v); check("badcrc_err_set", v[ST_RX_ERR], 1'b1);
        check("badcrc_no_new", v[ST_RX_NEW], 1'b0);
        rd(A_ROBOT_RXBAD, v);  check("rxbad_1", v, 16'd1);
        wr(A_ROBOT_SNAP, 1);
        rd(A_ROBOT_YAW, v);    check("badcrc_yaw_kept", v, 16'd900);
        rd(A_ROBOT_STATUS, v); check("err_cleared_by_snap", v[ST_RX_ERR], 1'b0);

        // ---------- 6. wrong type ----------
        send_frame(2);
        rd(A_ROBOT_RXBAD, v);  check("wrongtype_rxbad_2", v, 16'd2);

        // ---------- 7. garbage + 5A 5A A5 resync, boundary values ----------
        uart_send(8'h00, 1); uart_send(8'hA5, 1); uart_send(8'h5A, 1);   // 5A then frame starts 5A A5
        send_frame(3);
        wr(A_ROBOT_SNAP, 1);
        rd(A_ROBOT_YAW, v);    check("boundary_yaw_min", v, 16'h8000);
        rd(A_ROBOT_GZ, v);     check("boundary_gz_max", v, 16'h7FFF);
        rd(A_ROBOT_SAMPLE, v); check("boundary_sample_ffff", v, 16'hFFFF);
        rd(A_ROBOT_ACK, v);    check("boundary_ack_ff", v, 16'h00FF);
        rd(A_ROBOT_FLAGS, v);  check("boundary_flags_fault", v, 16'h0880);

        // ---------- 8. half frame + timeout, then good frame ----------
        for (i = 0; i < 6; i = i + 1) uart_send(rxf[4 * 13 + i], 1);
        wait_ms(25);
        rd(A_ROBOT_RXBAD, v);  check("halfframe_counted", v, 16'd3);
        send_frame(4);
        wr(A_ROBOT_SNAP, 1);
        rd(A_ROBOT_YAW, v);    check("after_halfframe_yaw_1234", v, 16'd1234);

        // ---------- 9. UART framing error ----------
        uart_send(8'h5A, 0);
        rd(A_ROBOT_RXBAD, v);  check("framing_err_counted", v, 16'd4);

        // ---------- 10. back-to-back frames, snapshot holds until next SNAP ----------
        send_frame(5);
        send_frame(0);
        rd(A_ROBOT_RXOK, v);   check("rxok_after_b2b", v, 16'd5);
        rd(A_ROBOT_YAW, v);    check("snapshot_held", v, 16'd1234);
        wr(A_ROBOT_SNAP, 1);
        rd(A_ROBOT_YAW, v);    check("snapshot_newest", v, 16'd900);

        // ---------- 11. age / freshness ----------
        rd(A_ROBOT_AGE, v);    check("age_small", (v < 3), 1'b1);
        wait_ms(101);
        rd(A_ROBOT_STATUS, v); check("stale_after_100ms", v[ST_RX_FRESH], 1'b0);
        rd(A_ROBOT_AGE, v);    check("age_about_101", (v >= 100 && v <= 103), 1'b1);

        // ---------- 12. reset during TX ----------
        wr(A_ROBOT_SEND, 1);
        repeat (25 * CPB) @(posedge clk);
        nbefore = ntx;
        @(negedge clk) rst = 1; repeat (3) @(posedge clk); @(negedge clk) rst = 0;
        check("reset_tx_line_high", tx_line, 1'b1);
        repeat (150 * CPB) @(posedge clk);
        check("no_bytes_after_reset", ntx - nbefore <= 1, 1'b1);
        rd(A_ROBOT_SEND, v);   check("reset_seq_0", v, 16'd0);
        rd(A_ROBOT_STATUS, v); check("reset_status_0", v, 16'h0000);

        $display("SUMMARY checks=%0d fails=%0d", checks, fails);
        $display("DONE");
        $finish;
    end

    initial begin #200_000_000; $display("TIMEOUT"); $finish; end
endmodule
