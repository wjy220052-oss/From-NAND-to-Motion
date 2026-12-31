`timescale 1ns / 1ps
// INDEPENDENT MINIMAL I2C MASTER (does NOT use rtl/v11/i2c_master.v or its state machine).
// One fixed transaction, table driven, repeated every 10 ms:
//     START, 0x78 (= 7-bit 0x3C + WRITE), 9th clock released for ACK, STOP
// at 10 kHz (quarter bit = 25 us). Open drain: lines are only pulled LOW or released.
// Step table (one step = one quarter bit):
//   0-1 idle (both released)   2-3 START: SDA low, SCL high   4 SCL low
//   5+4k .. 8+4k  bit k (k = 0..8): SCL low, SCL low, SCL high, SCL high; SDA = bit for all four,
//                 sampled at the end of the first SCL-high quarter (k = 8: SDA released = ACK slot)
//   41 SCL low, SDA low   42 SCL high, SDA low   43 SDA released (STOP)   then idle
// SDA is read back at every sampling point, so the 9 sampled bits show what was REALLY on the bus:
//   00F0 = 0x78 sent correctly + ACK,   00F1 = 0x78 + NACK,   anything else = bus did not follow.
// Display: left = C<A ACK | E NACK> 0 <1 if SCL ever failed to rise while released>
//          right = the 9 sampled bits (hex)
// LEDs: 0 ACK  1 NACK  2 SCL did not rise  3 data bits read back != 0x78   15..8 ACK count
module i2c_min_top #(
    parameter integer QTICKS = 2500,        // 25 us quarter bit -> 10 kHz SCL
    parameter integer GAP_TICKS = 1_000_000 // 10 ms between transactions
) (
    input  wire clk, input wire [7:0] sw, input wire [7:0] dip,
    input  wire btn_s0, btn_s1, btn_s2, btn_s3, btn_s4,
    output wire [15:0] led, output reg [7:0] seg0, output reg [7:0] seg1, output reg [7:0] digit,
    inout  wire oled_scl, inout wire oled_sda
);
    localparam [7:0] ADDR_W = 8'h78;
    localparam integer LAST = 44;

    reg [2:0] cs = 3'b111, ds = 3'b111;
    always @(posedge clk) begin cs <= {cs[1:0], oled_scl}; ds <= {ds[1:0], oled_sda}; end

    reg [5:0]  step = 0;
    reg [31:0] tick = 0;
    reg        gap = 1;

    // ---- step table -> (pull SCL low, pull SDA low)
    reg pull_scl, pull_sda, sample;
    integer k;
    reg bitv;
    always @(*) begin
        pull_scl = 1'b0; pull_sda = 1'b0; sample = 1'b0; k = 0; bitv = 1'b1;
        if (gap || step <= 1) begin pull_scl = 1'b0; pull_sda = 1'b0; end
        else if (step == 2 || step == 3) begin pull_sda = 1'b1; end
        else if (step == 4) begin pull_scl = 1'b1; pull_sda = 1'b1; end
        else if (step >= 5 && step <= 40) begin
            k = (step - 5) / 4;
            bitv = (k < 8) ? ADDR_W[7 - k] : 1'b1;            // k = 8: release for ACK
            pull_sda = !bitv;
            pull_scl = ((step - 5) % 4) < 2;
            sample = ((step - 5) % 4) == 2;
        end
        else if (step == 41) begin pull_scl = 1'b1; pull_sda = 1'b1; end
        else if (step == 42) begin pull_sda = 1'b1; end
    end
    assign oled_scl = pull_scl ? 1'b0 : 1'bz;
    assign oled_sda = pull_sda ? 1'b0 : 1'bz;

    reg [8:0]  rx = 0, rx_last = 9'h1FF;
    reg        scl_bad = 0, scl_bad_last = 0;
    reg [7:0]  n_ack = 0;
    always @(posedge clk) begin
        tick <= tick + 1;
        if (gap) begin
            if (tick >= GAP_TICKS) begin tick <= 0; gap <= 1'b0; step <= 0; rx <= 0; scl_bad <= 1'b0; end
        end else if (tick >= QTICKS - 1) begin
            tick <= 0;
            // end of the current quarter: checks and sampling
            if (!pull_scl && step >= 2 && step <= 43 && !cs[2]) scl_bad <= 1'b1;
            if (sample) rx <= {rx[7:0], ds[2]};
            if (step == LAST) begin
                gap <= 1'b1;
                rx_last <= rx;
                scl_bad_last <= scl_bad;
                if (!rx[0]) n_ack <= n_ack + 1;
            end else step <= step + 1;
        end
    end

    wire acked = !rx_last[0];
    assign led = {n_ack, 4'b0, (rx_last[8:1] != ADDR_W), scl_bad_last, !acked, acked};

    function [6:0] hex7(input [3:0] v);
        case (v)
            4'h0: hex7 = 7'h3F; 4'h1: hex7 = 7'h06; 4'h2: hex7 = 7'h5B; 4'h3: hex7 = 7'h4F;
            4'h4: hex7 = 7'h66; 4'h5: hex7 = 7'h6D; 4'h6: hex7 = 7'h7D; 4'h7: hex7 = 7'h07;
            4'h8: hex7 = 7'h7F; 4'h9: hex7 = 7'h6F; 4'hA: hex7 = 7'h77; 4'hB: hex7 = 7'h7C;
            4'hC: hex7 = 7'h39; 4'hD: hex7 = 7'h5E; 4'hE: hex7 = 7'h79; default: hex7 = 7'h71;
        endcase
    endfunction
    wire [15:0] lv = {4'hC, acked ? 4'hA : 4'hE, 4'h0, 3'b0, scl_bad_last};
    wire [15:0] rv = {7'b0, rx_last};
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
