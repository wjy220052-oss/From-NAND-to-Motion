`timescale 1ns / 1ps
// I2C BUS TIMING at the REAL build parameters (oled_console, I2C_V2, QDIV = 2500 -> 10 kHz,
// 100 MHz clock). Runs the init sequence + first page writes against the behavioural slave and
// measures, at the bus pins, the I2C standard-mode parameters (all times in ns, 10 ns per clock).
// Master-driven SDA edges (sda_oe changes) are used for setup/hold; slave ACK edges are excluded.
module tb_i2c_timing;
    reg clk = 0;
    always #5 clk = ~clk;
    reg rst = 1;
    tri1 scl, sda;
    wire scl_oe, sda_oe, m_sda, m_scl;
    assign scl = (scl_oe | m_scl) ? 1'b0 : 1'bz;
    assign sda = (sda_oe | m_sda) ? 1'b0 : 1'bz;
    wire st_ok, st_init, st_nack, st_timeout; wire [7:0] st_errors; wire [15:0] st_frames; wire [1:0] st_probe;
    oled_console #(.QDIV(2500), .PWR_CLKS(100), .RETRY_CLKS(1000000), .TIMEOUT_CLKS(1000000), .I2C_V2(1)) dut (
        .clk(clk), .rst(rst), .clr_buf(1'b0), .bus_we(1'b0), .bus_addr(15'd0), .bus_wdata(16'd0),
        .cfg_addr7(7'h3C), .cfg_cp(8'h12), .cfg_flip(1'b0), .mode(2'd0), .probe(1'b0),
        .scl_oe(scl_oe), .sda_oe(sda_oe), .scl_in(scl), .sda_in(sda),
        .st_ok(st_ok), .st_init(st_init), .st_errors(st_errors), .st_nack(st_nack), .st_timeout(st_timeout),
        .st_frames(st_frames), .st_probe_ack(st_probe));
    i2c_oled_model #(.ADDR(7'h3C)) slave (.scl(scl), .sda(sda), .sda_pull(m_sda), .scl_pull(m_scl),
        .present(1'b1), .hold_scl(1'b0), .stuck_sda(1'b0));

    real t_sda_m = 0, t_scl_rise = 0, t_scl_fall = 0, t_stop = -1, t_start = 0;
    real su_dat = 1e18, hd_dat = 1e18, t_low = 1e18, t_high = 1e18, hd_sta = 1e18, su_sto = 1e18,
         t_buf = 1e18, su_sta = 1e18, period = 0;
    integer rises = 0, starts = 0, stops = 0, master_edges = 0;
    reg sda_oe_q = 0, scl_q = 1, sda_q = 1;
    // event order inside one clock: SCL edges first, then the master's SDA edge of the same clock
    // (V2 changes SDA on the same clock that pulls SCL low -> tHD;DAT = 0 at the FPGA pins).
    always @(posedge clk) begin : meas
        reg fall, rise, medge;
        fall  = (scl === 1'b0 && scl_q === 1'b1);
        rise  = (scl === 1'b1 && scl_q === 1'b0);
        medge = (sda_oe !== sda_oe_q);
        if (rise) begin
            rises = rises + 1;
            if (t_sda_m >= t_scl_fall && t_scl_fall > 0 && $realtime - t_sda_m < su_dat) su_dat = $realtime - t_sda_m;
            if (t_scl_fall > 0 && $realtime - t_scl_fall < t_low) t_low = $realtime - t_scl_fall;
            if (t_scl_rise > 0) period = $realtime - t_scl_rise;
            t_scl_rise = $realtime;
        end
        if (fall) begin
            if ($realtime - t_scl_rise < t_high) t_high = $realtime - t_scl_rise;
            if (starts > 0 && t_start > t_scl_rise && $realtime - t_start < hd_sta) hd_sta = $realtime - t_start;
            t_scl_fall = $realtime;
        end
        if (medge && (scl === 1'b0)) begin                             // master data change while SCL low
            master_edges = master_edges + 1;
            if (t_scl_fall > t_scl_rise && $realtime - t_scl_fall < hd_dat) hd_dat = $realtime - t_scl_fall;
            t_sda_m = $realtime;
        end
        if (scl === 1'b1 && scl_q === 1'b1 && sda === 1'b0 && sda_q === 1'b1) begin   // START
            starts = starts + 1; t_start = $realtime;
            if ($realtime - t_scl_rise < su_sta && t_scl_rise > 0) su_sta = $realtime - t_scl_rise;
            if (t_stop >= 0 && $realtime - t_stop < t_buf) t_buf = $realtime - t_stop;
        end
        if (scl === 1'b1 && scl_q === 1'b1 && sda === 1'b1 && sda_q === 1'b0) begin   // STOP
            stops = stops + 1; t_stop = $realtime;
            if ($realtime - t_scl_rise < su_sto) su_sto = $realtime - t_scl_rise;
        end
        sda_oe_q <= sda_oe; scl_q <= scl; sda_q <= sda;
    end
    initial begin
        repeat (5) @(posedge clk); rst = 0;
        wait (st_init === 1'b1);
        repeat (3_000_000) @(posedge clk);         // + first page command / data transactions
        $display("I2C_TIMING rises=%0d starts=%0d stops=%0d master_sda_edges=%0d init=%0b errors=%0d",
                 rises, starts, stops, master_edges, st_init, st_errors);
        $display("I2C_TIMING f_scl_kHz=%0.2f", 1e6 / period);
        $display("I2C_TIMING tSU_DAT_ns=%0.0f tHD_DAT_ns=%0.0f tLOW_ns=%0.0f tHIGH_ns=%0.0f", su_dat, hd_dat, t_low, t_high);
        $display("I2C_TIMING tHD_STA_ns=%0.0f tSU_STA_ns=%0.0f tSU_STO_ns=%0.0f tBUF_ns=%0.0f", hd_sta, su_sta, su_sto, t_buf);
        $finish;
    end
endmodule
