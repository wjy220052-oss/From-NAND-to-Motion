`timescale 1ns / 1ps
// OLED console testbench (RTL SIMULATION): oled_console + i2c_master against i2c_oled_model.
// +TEST=<n>  +CP=<hex>  +FLIP=<0|1>  +MODE=<0..2>  +ADDR7=<hex>  +NW=<writes in writes.mem>
//   1 text/pattern frames   2 NACK (wrong address)   3 SCL held low   4 SDA stuck low
//   5 disconnect + recovery 6 address probe
// Outputs (working dir): fb.txt (1024 hex bytes), cmd.txt (command bytes), status.txt
module tb_oled;
    reg clk = 0;
    always #5 clk = ~clk;
    reg rst = 1;

    reg        we = 0;
    reg [14:0] addr = 0;
    reg [15:0] wdata = 0;
    integer test, cp, flip, md, a7, nw;
    reg present = 1, hold = 0, stuck = 0, probe = 0;

    wire scl_oe, sda_oe, m_sda, m_scl;
    wire scl = ~(scl_oe | m_scl);          // pull-ups: line high unless someone pulls low
    wire sda = ~(sda_oe | m_sda);
    wire st_ok, st_init, st_nack, st_timeout;
    wire [7:0] st_errors;
    wire [15:0] st_frames;
    wire [1:0] st_probe;

    reg [7:0] cfg_cp;
    reg [6:0] cfg_a7;
    reg       cfg_flip;
    reg [1:0] cfg_mode;

`ifdef I2C_V1
    localparam integer V2 = 0;            // legacy: the original i2c_master.v (for comparison only)
`else
    localparam integer V2 = 1;            // default: the frozen, hardware-proven i2c_master_v2.v
`endif
    oled_console #(.QDIV(4), .PWR_CLKS(100), .RETRY_CLKS(3000), .TIMEOUT_CLKS(400), .I2C_V2(V2)) dut (
        .clk(clk), .rst(rst), .clr_buf(1'b0), .bus_we(we), .bus_addr(addr), .bus_wdata(wdata),
        .cfg_addr7(cfg_a7), .cfg_cp(cfg_cp), .cfg_flip(cfg_flip), .mode(cfg_mode), .probe(probe),
        .scl_oe(scl_oe), .sda_oe(sda_oe), .scl_in(scl), .sda_in(sda),
        .st_ok(st_ok), .st_init(st_init), .st_errors(st_errors), .st_nack(st_nack),
        .st_timeout(st_timeout), .st_frames(st_frames), .st_probe_ack(st_probe)
    );
    i2c_oled_model #(.ADDR(7'h3C)) slave (
        .scl(scl), .sda(sda), .sda_pull(m_sda), .scl_pull(m_scl),
        .present(present), .hold_scl(hold), .stuck_sda(stuck)
    );

    reg [31:0] wr [0:4095];               // {addr16, data16}
    integer i, fd, cyc = 0, frames_at_cut, err_at_cut;
    always @(posedge clk) cyc <= cyc + 1;

    task cpu_write(input [14:0] a, input [15:0] d);
        begin
            @(posedge clk); we <= 1; addr <= a; wdata <= d;
            @(posedge clk); we <= 0;
            @(posedge clk);                // Hack CPU: at most one write per 3 clocks
        end
    endtask

    task wait_frames(input integer n, input integer max_cyc);
        integer t0;
        begin
            t0 = cyc;
            while (st_frames < n && cyc - t0 < max_cyc) @(posedge clk);
        end
    endtask

    task dump;
        begin
            fd = $fopen("fb.txt", "w");
            for (i = 0; i < 1024; i = i + 1) $fwrite(fd, "%02x\n", slave.fb[i]);
            $fclose(fd);
            fd = $fopen("cmd.txt", "w");
            for (i = 0; i < slave.n_cmd; i = i + 1) $fwrite(fd, "%02x\n", slave.cmd_log[i]);
            $fclose(fd);
        end
    endtask

    // I2C data setup check: SDA must be stable for at least one quarter bit (QDIV = 4 clocks here)
    // before every SCL rising edge (real bus: slow RC edges through the EGo1 J5 protection network).
    integer last_sda_chg = 0, min_setup = 999999, setup_viol = 0;
    reg sda_q = 1'b1, scl_q = 1'b1;
    always @(posedge clk) begin
        sda_q <= sda; scl_q <= scl;
        if (sda !== sda_q) last_sda_chg = cyc;
        if (scl === 1'b1 && scl_q === 1'b0) begin
            if (cyc - last_sda_chg < min_setup) min_setup = cyc - last_sda_chg;
            if (cyc - last_sda_chg < 4) setup_viol = setup_viol + 1;
        end
    end
    task status(input [8*16-1:0] tag);
        begin
            $fwrite(fd, "%0s ok=%0d init=%0d errors=%0d nack=%0d timeout=%0d frames=%0d probe=%0d on=%0d cyc=%0d setupviol=%0d minsetup=%0d\n",
                    tag, st_ok, st_init, st_errors, st_nack, st_timeout, st_frames, st_probe,
                    slave.display_on, cyc, setup_viol, min_setup);
        end
    endtask

    initial begin
        if (!$value$plusargs("TEST=%d", test)) test = 1;
        if (!$value$plusargs("CP=%h", cp)) cp = 8'h12;
        if (!$value$plusargs("FLIP=%d", flip)) flip = 0;
        if (!$value$plusargs("MODE=%d", md)) md = 0;
        if (!$value$plusargs("ADDR7=%h", a7)) a7 = 7'h3C;
        if (!$value$plusargs("NW=%d", nw)) nw = 0;
        cfg_cp = cp; cfg_flip = flip; cfg_mode = md; cfg_a7 = a7;
        if (nw > 0) $readmemh("writes.mem", wr);
        if (test == 3) hold = 1;
        if (test == 4) stuck = 1;
        if (test == 6) probe = 1;
        repeat (5) @(posedge clk);
        rst = 0;
        if (test == 1) begin
            // half of the writes before the first frame, half while frames are being sent
            for (i = 0; i < nw / 2; i = i + 1) cpu_write(wr[i][30:16], wr[i][15:0]);
            wait_frames(1, 3_000_000);
            for (i = nw / 2; i < nw; i = i + 1) cpu_write(wr[i][30:16], wr[i][15:0]);
            wait_frames(st_frames + 2, 3_000_000);
            dump;
            fd = $fopen("status.txt", "w"); status("END"); $fclose(fd);
        end else if (test == 5) begin
            fd = $fopen("status.txt", "w");
            wait_frames(2, 3_000_000);
            status("BEFORE");
            present = 0;
            frames_at_cut = st_frames;
            repeat (60000) @(posedge clk);
            status("CUT");
            present = 1;
            wait_frames(frames_at_cut + 3, 6_000_000);
            status("RECOVERED");
            $fclose(fd);
            dump;
        end else begin
            repeat (40000) @(posedge clk);
            fd = $fopen("status.txt", "w"); status("END"); $fclose(fd);
            dump;
        end
        $finish;
    end
endmodule
