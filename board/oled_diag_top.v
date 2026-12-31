`timescale 1ns / 1ps
// MINIMAL BOARD + I2C DIAGNOSTIC bitstream (no Hack CPU, no robot pins, no display init).
// Purpose: first prove the FPGA test setup itself (switch/LED/7-segment mapping), then look at
// the OLED bus. Nothing depends on switch settings - the address scan runs by itself.
//
// LEDs      led[7:0]  = sw[7:0]  (the input port "sw",  pins R1 N4 M4 R2 P2 P3 P4 P5)
//           led[15:8] = dip[7:0] (the input port "dip", pins T5 T3 R3 V4 V5 V2 U2 U3)
//           A switch that is ON (reads 1) lights its LED - this shows which physical switch is
//           which bit, and that "up" = 1.
// 7-segment DK1..DK4 (left)  = C x D y : x = result for address 0x3C, y = result for 0x3D
//                     0 power-up wait   1 first scan running
//                     A ACK (a device answered)          E NACK (nobody answered)
//                     F bus timeout (SCL held low / did not rise within 1 ms)
//                     5 SDA held low before START (bus stuck)
//           DK5..DK8 (right) = dip (2 hex digits) then sw (2 hex digits)
//           decimal points: DK1 = SCL idle level is HIGH, DK3 = SDA idle level is HIGH
//                           (sampled while the FPGA releases both lines), DK8 = toggles after
//                           every finished probe (proves the scan is running, ~2.5 Hz)
// The scan repeats forever: probe 0x3C, wait 200 ms, probe 0x3D, wait 200 ms, ...
// One probe = START, address byte with W bit, read ACK, STOP. No data byte is ever sent.
// SCL/SDA are open drain exactly as in oled_test (drive 0 or release), same pins and XDC.
module oled_diag_top #(
    parameter integer QDIV = 250,                 // 100 kHz SCL
    parameter integer PWR_CLKS = 10_000_000,      // 100 ms before the first probe
    parameter integer GAP_CLKS = 20_000_000,      // 200 ms between probes
    parameter integer TIMEOUT_CLKS = 100_000      // 1 ms
) (
    input  wire clk, input wire [7:0] sw, input wire [7:0] dip,
    input  wire btn_s0, btn_s1, btn_s2, btn_s3, btn_s4,
    output wire [15:0] led, output reg [7:0] seg0, output reg [7:0] seg1, output reg [7:0] digit,
    inout  wire oled_scl, inout wire oled_sda
);
    // ---- switches -> LEDs (2-flop synchronised, otherwise untouched)
    reg [7:0] sw_a = 0, sw_b = 0, dip_a = 0, dip_b = 0;
    always @(posedge clk) begin
        sw_a <= sw;   sw_b <= sw_a;
        dip_a <= dip; dip_b <= dip_a;
    end
    assign led = {dip_b, sw_b};

    // ---- I2C engine (same verified module as the OLED console)
    reg        go = 0;
    reg  [1:0] op = 0;
    reg  [7:0] din = 0;
    wire       busy, done, ack, tmo, scl_oe, sda_oe;
    reg  [2:0] scl_s = 3'b111, sda_s = 3'b111;
    always @(posedge clk) begin
        scl_s <= {scl_s[1:0], oled_scl};
        sda_s <= {sda_s[1:0], oled_sda};
    end
    reg  [7:0] por = 0;                     // power-on reset for the I2C engine
    always @(posedge clk) if (por != 8'hFF) por <= por + 1;
    i2c_master #(.QDIV(QDIV), .TIMEOUT_CLKS(TIMEOUT_CLKS)) u_i2c (
        .clk(clk), .rst(por != 8'hFF), .go(go), .op(op), .din(din), .busy(busy), .done(done), .ack(ack),
        .timeout(tmo), .scl_oe(scl_oe), .sda_oe(sda_oe), .scl_in(oled_scl), .sda_in(oled_sda)
    );
    assign oled_scl = scl_oe ? 1'b0 : 1'bz;
    assign oled_sda = sda_oe ? 1'b0 : 1'bz;

    // ---- scan sequencer
    localparam S_WAIT = 3'd0, S_CHECK = 3'd1, S_START = 3'd2, S_ADDR = 3'd3, S_STOP = 3'd4;
    reg [2:0]  s = S_WAIT;
    reg [31:0] cnt = 0;
    reg        sel = 0;                 // 0: 0x3C  1: 0x3D
    reg [3:0]  res3c = 4'h0, res3d = 4'h0, res;
    reg        scl_idle = 1, sda_idle = 1, beat = 0, first = 1;
    wire [6:0] a7 = sel ? 7'h3D : 7'h3C;

    task finish(input [3:0] r);
        begin
            if (sel) res3d <= r; else res3c <= r;
            beat <= ~beat; sel <= ~sel; cnt <= 0; s <= S_WAIT;
        end
    endtask

    always @(posedge clk) begin
        go <= 1'b0;
        case (s)
        S_WAIT: begin
            cnt <= cnt + 1;
            if (cnt >= (first ? PWR_CLKS : GAP_CLKS) && !busy && por == 8'hFF) begin
                first <= 1'b0;
                if (sel) begin if (res3d == 4'h0) res3d <= 4'h1; end
                else     begin if (res3c == 4'h0) res3c <= 4'h1; end
                cnt <= 0; s <= S_CHECK;
            end
        end
        S_CHECK: begin                   // lines released for >= 200 ms: read the idle levels
            scl_idle <= scl_s[2]; sda_idle <= sda_s[2];
            if (!scl_s[2])      finish(4'hF);
            else if (!sda_s[2]) finish(4'h5);
            else begin go <= 1'b1; op <= 2'd0; s <= S_START; end
        end
        S_START: if (done) begin
            if (tmo) finish(4'hF);
            else begin go <= 1'b1; op <= 2'd1; din <= {a7, 1'b0}; s <= S_ADDR; end
        end
        S_ADDR: if (done) begin
            if (tmo) finish(4'hF);
            else begin res <= ack ? 4'hA : 4'hE; go <= 1'b1; op <= 2'd2; s <= S_STOP; end
        end
        S_STOP: if (done) begin
            if (tmo) finish(4'hF); else finish(res);
        end
        default: s <= S_WAIT;
        endcase
    end

    // ---- 7-segment (common cathode, active high, same pins/order as seg7_scan)
    function [6:0] hex7(input [3:0] n);   // {G,F,E,D,C,B,A}
        case (n)
            4'h0: hex7 = 7'h3F; 4'h1: hex7 = 7'h06; 4'h2: hex7 = 7'h5B; 4'h3: hex7 = 7'h4F;
            4'h4: hex7 = 7'h66; 4'h5: hex7 = 7'h6D; 4'h6: hex7 = 7'h7D; 4'h7: hex7 = 7'h07;
            4'h8: hex7 = 7'h7F; 4'h9: hex7 = 7'h6F; 4'hA: hex7 = 7'h77; 4'hB: hex7 = 7'h7C;
            4'hC: hex7 = 7'h39; 4'hD: hex7 = 7'h5E; 4'hE: hex7 = 7'h79; default: hex7 = 7'h71;
        endcase
    endfunction
    wire [15:0] lv = {4'hC, res3c, 4'hD, res3d};
    wire [15:0] rv = {dip_b, sw_b};
    reg [16:0] div = 0;
    reg [1:0]  pos = 0;
    always @(posedge clk) begin
        div <= div + 1;
        if (div == 0) pos <= pos + 1;
        case (pos)
            2'd0: begin seg0 <= {scl_idle, hex7(lv[15:12])}; seg1 <= {1'b0, hex7(rv[15:12])}; digit <= 8'b0001_0001; end
            2'd1: begin seg0 <= {1'b0, hex7(lv[11:8])};      seg1 <= {1'b0, hex7(rv[11:8])};  digit <= 8'b0010_0010; end
            2'd2: begin seg0 <= {sda_idle, hex7(lv[7:4])};   seg1 <= {1'b0, hex7(rv[7:4])};   digit <= 8'b0100_0100; end
            default: begin seg0 <= {1'b0, hex7(lv[3:0])};   seg1 <= {beat, hex7(rv[3:0])};   digit <= 8'b1000_1000; end
        endcase
    end
endmodule
