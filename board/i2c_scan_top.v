`timescale 1ns / 1ps
// I2C FULL-ADDRESS SCAN diagnostic (no Hack CPU, no robot pins, nothing but J5-17/J5-18).
// Same open-drain pins and XDC as oled_test / oled_diag (E15 = SCL, E16 = SDA).
//
// SW0  0: 10 kHz SCL (slow, tolerant of weak pull-ups / long wires)   1: 100 kHz
// SW1  0: scan                     1: pin test (no I2C): SCL pulled low 1 s, then SDA pulled low
//                                     1 s, repeat - measure the voltage AT THE OLED MODULE PINS
// Scan: every 7-bit address 0x08..0x77 is probed with the WRITE bit (START, address, read the
// 9th-clock ACK, STOP; no data byte). One pass takes ~0.3 s at 10 kHz; it repeats forever.
// 7-segment (hex)  left DK1-DK2 = first answering address of the last pass (00 = none)
//                  left DK3-DK4 = number of answering addresses
//                  right DK5-DK6 = last answering address   DK7-DK8 = address being probed now
//           pin test: left = C<scl pad>D<sda pad> (pad levels read back), right = which line the
//                     FPGA pulls now (000C = SCL, 000D = SDA)
// LEDs  0 heartbeat (toggles every pass)   1 any address answered   2 0x3C answered  3 0x3D answered
//       4 bus timeout in the last pass (SCL did not rise)   5 SDA low before a START
//       6 READBACK FAULT SCL: FPGA pulled SCL low but the pin still read high
//       7 READBACK FAULT SDA: same for SDA  (6/7 = output not reaching the pad - should never light)
//       8 SCL pad level now   9 SDA pad level now   10 10 kHz mode   11 pin-test mode
module i2c_scan_top #(
    parameter integer QDIV_SLOW = 2500,           // 100 MHz / (4*2500) = 10 kHz
    parameter integer QDIV_FAST = 250,            // 100 kHz
    parameter integer GAP_CLKS = 100_000,         // 1 ms between probes
    parameter integer PASS_GAP_CLKS = 10_000_000, // 100 ms between passes
    parameter integer PIN_CLKS = 100_000_000,     // pin test: 1 s per phase
    parameter integer TIMEOUT_CLKS = 1_000_000    // 10 ms
) (
    input  wire clk, input wire [7:0] sw, input wire [7:0] dip,
    input  wire btn_s0, btn_s1, btn_s2, btn_s3, btn_s4,
    output wire [15:0] led, output reg [7:0] seg0, output reg [7:0] seg1, output reg [7:0] digit,
    inout  wire oled_scl, inout wire oled_sda
);
    reg [1:0] m_a = 0, m_b = 0, m_q = 0;
    always @(posedge clk) begin m_a <= sw[1:0]; m_b <= m_a; m_q <= m_b; end
    wire fast = m_b[0], pintest = m_b[1];
    reg [7:0] por = 0;
    always @(posedge clk) if (por != 8'hFF) por <= por + 1;
    wire rst = (por != 8'hFF) || (m_b != m_q);           // restart on any mode change

    reg [2:0] scl_s = 3'b111, sda_s = 3'b111;
    always @(posedge clk) begin scl_s <= {scl_s[1:0], oled_scl}; sda_s <= {sda_s[1:0], oled_sda}; end
    wire scl_pad = scl_s[2], sda_pad = sda_s[2];

    // ---- two I2C engines (verified module), only the selected one ever receives `go`
    reg        go = 0;
    reg  [1:0] op = 0;
    reg  [7:0] din = 0;
    wire bs, ds, as, ts, cs, es, bf, df, af, tf, cf, ef;
    i2c_master #(.QDIV(QDIV_SLOW), .TIMEOUT_CLKS(TIMEOUT_CLKS)) u_slow (.clk(clk), .rst(rst),
        .go(go && !fast), .op(op), .din(din), .busy(bs), .done(ds), .ack(as), .timeout(ts),
        .scl_oe(cs), .sda_oe(es), .scl_in(oled_scl), .sda_in(oled_sda));
    i2c_master #(.QDIV(QDIV_FAST), .TIMEOUT_CLKS(TIMEOUT_CLKS)) u_fast (.clk(clk), .rst(rst),
        .go(go && fast), .op(op), .din(din), .busy(bf), .done(df), .ack(af), .timeout(tf),
        .scl_oe(cf), .sda_oe(ef), .scl_in(oled_scl), .sda_in(oled_sda));
    wire busy = fast ? bf : bs, done = fast ? df : ds, ack = fast ? af : as, tmo = fast ? tf : ts;

    // ---- pin test
    reg [31:0] pcnt = 0;
    reg        pph = 0;                                    // 0: SCL low, 1: SDA low
    always @(posedge clk) begin
        if (rst || !pintest) begin pcnt <= 0; pph <= 0; end
        else if (pcnt >= PIN_CLKS - 1) begin pcnt <= 0; pph <= ~pph; end
        else pcnt <= pcnt + 1;
    end
    wire scl_oe = pintest ? (!rst && !pph) : (cs | cf);
    wire sda_oe = pintest ? (!rst &&  pph) : (es | ef);
    assign oled_scl = scl_oe ? 1'b0 : 1'bz;
    assign oled_sda = sda_oe ? 1'b0 : 1'bz;

    // ---- read-back check: a line the FPGA has pulled low for > 20 us must read low
    reg [11:0] lo_scl = 0, lo_sda = 0;
    reg        rb_scl = 0, rb_sda = 0;
    always @(posedge clk) begin
        lo_scl <= scl_oe ? (lo_scl == 12'hFFF ? lo_scl : lo_scl + 1) : 0;
        lo_sda <= sda_oe ? (lo_sda == 12'hFFF ? lo_sda : lo_sda + 1) : 0;
        if (rst) begin rb_scl <= 0; rb_sda <= 0; end
        else begin
            if (lo_scl > 12'd2000 && scl_pad) rb_scl <= 1;
            if (lo_sda > 12'd2000 && sda_pad) rb_sda <= 1;
        end
    end

    // ---- scan sequencer
    localparam S_WAIT = 3'd0, S_CHECK = 3'd1, S_START = 3'd2, S_ADDR = 3'd3, S_STOP = 3'd4;
    reg [2:0]  s = S_WAIT;
    reg [31:0] cnt = 0;
    reg [6:0]  a = 7'h08;
    reg [6:0]  w_first = 0, w_last = 0, first = 0, last = 0, cur = 0;
    reg [7:0]  w_n = 0, n_ack = 0;
    reg        w_3c = 0, w_3d = 0, w_to = 0, w_sd = 0, h3c = 0, h3d = 0, hto = 0, hsd = 0, beat = 0;
    reg        got;
    task next(input acked, input to, input sd);
        begin
            if (acked) begin
                if (w_n == 0) w_first <= a;
                w_last <= a;
                w_n <= w_n + 1;
                if (a == 7'h3C) w_3c <= 1;
                if (a == 7'h3D) w_3d <= 1;
            end
            if (to) w_to <= 1;
            if (sd) w_sd <= 1;
            cnt <= 0; s <= S_WAIT;
            if (a == 7'h77) begin                     // pass complete: publish
                first <= acked && w_n == 0 ? a : w_first;
                last  <= acked ? a : w_last;
                n_ack <= w_n + acked;
                h3c <= w_3c | (acked && a == 7'h3C); h3d <= w_3d | (acked && a == 7'h3D);
                hto <= w_to | to; hsd <= w_sd | sd;
                w_n <= 0; w_first <= 0; w_last <= 0; w_3c <= 0; w_3d <= 0; w_to <= 0; w_sd <= 0;
                beat <= ~beat; a <= 7'h08;
            end else a <= a + 1;
        end
    endtask

    always @(posedge clk) begin
        go <= 1'b0;
        if (rst || pintest) begin
            s <= S_WAIT; cnt <= 0; a <= 7'h08;
            w_n <= 0; w_first <= 0; w_last <= 0; w_3c <= 0; w_3d <= 0; w_to <= 0; w_sd <= 0;
            if (rst) begin first <= 0; last <= 0; n_ack <= 0; h3c <= 0; h3d <= 0; hto <= 0; hsd <= 0; end
        end else case (s)
        S_WAIT: begin
            cnt <= cnt + 1;
            if (cnt >= ((a == 7'h08) ? PASS_GAP_CLKS : GAP_CLKS) && !busy) begin
                cur <= a; cnt <= 0; s <= S_CHECK;
            end
        end
        S_CHECK: begin
            if (!scl_pad)      next(1'b0, 1'b1, 1'b0);
            else if (!sda_pad) next(1'b0, 1'b0, 1'b1);
            else begin go <= 1'b1; op <= 2'd0; s <= S_START; end
        end
        S_START: if (done) begin
            if (tmo) next(1'b0, 1'b1, 1'b0);
            else begin go <= 1'b1; op <= 2'd1; din <= {a, 1'b0}; s <= S_ADDR; end
        end
        S_ADDR: if (done) begin
            if (tmo) next(1'b0, 1'b1, 1'b0);
            else begin got <= ack; go <= 1'b1; op <= 2'd2; s <= S_STOP; end
        end
        S_STOP: if (done) next(got && !tmo, tmo, 1'b0);
        default: s <= S_WAIT;
        endcase
    end

    assign led = {4'b0, pintest, !fast, sda_pad, scl_pad, rb_sda, rb_scl, hsd, hto, h3d, h3c,
                  (n_ack != 0), beat};

    // ---- 7-segment (common cathode, active high, same pins/order as seg7_scan)
    function [6:0] hex7(input [3:0] v);   // {G,F,E,D,C,B,A}
        case (v)
            4'h0: hex7 = 7'h3F; 4'h1: hex7 = 7'h06; 4'h2: hex7 = 7'h5B; 4'h3: hex7 = 7'h4F;
            4'h4: hex7 = 7'h66; 4'h5: hex7 = 7'h6D; 4'h6: hex7 = 7'h7D; 4'h7: hex7 = 7'h07;
            4'h8: hex7 = 7'h7F; 4'h9: hex7 = 7'h6F; 4'hA: hex7 = 7'h77; 4'hB: hex7 = 7'h7C;
            4'hC: hex7 = 7'h39; 4'hD: hex7 = 7'h5E; 4'hE: hex7 = 7'h79; default: hex7 = 7'h71;
        endcase
    endfunction
    wire [15:0] lv = pintest ? {4'hC, 3'b0, scl_pad, 4'hD, 3'b0, sda_pad} : {1'b0, first, n_ack};
    wire [15:0] rv = pintest ? {12'h000, pph ? 4'hD : 4'hC} : {1'b0, last, 1'b0, cur};
    reg [16:0] div = 0;
    reg [1:0]  pos = 0;
    always @(posedge clk) begin
        div <= div + 1;
        if (div == 0) pos <= pos + 1;
        case (pos)
            2'd0: begin seg0 <= {1'b0, hex7(lv[15:12])}; seg1 <= {1'b0, hex7(rv[15:12])}; digit <= 8'b0001_0001; end
            2'd1: begin seg0 <= {1'b0, hex7(lv[11:8])};  seg1 <= {1'b0, hex7(rv[11:8])};  digit <= 8'b0010_0010; end
            2'd2: begin seg0 <= {1'b0, hex7(lv[7:4])};   seg1 <= {1'b0, hex7(rv[7:4])};   digit <= 8'b0100_0100; end
            default: begin seg0 <= {1'b0, hex7(lv[3:0])}; seg1 <= {1'b0, hex7(rv[3:0])}; digit <= 8'b1000_1000; end
        endcase
    end
endmodule
