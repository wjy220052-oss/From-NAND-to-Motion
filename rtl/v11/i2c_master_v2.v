`timescale 1ns / 1ps
// I2C master V2 (write-only, single master) - same ports as i2c_master.v, so oled_console can use
// either engine. The bus waveform is copied step for step from board/i2c_min_top.v, the minimal
// master that obtained a real ACK from the SSD1312 module on the EGo1 (experiment 2026-12-19):
//
//   one step = one quarter bit (QDIV clocks); the lines are changed ONLY at step boundaries
//   START (5 steps): both released, both released (bus must read SCL=1 SDA=1 at the end, else
//                    bus error -> timeout), SDA low, SDA low, SCL low + SDA low
//   WRITE (36 steps): 9 bits (8 data MSB first + released ACK slot), 4 steps per bit:
//                    SCL low + SDA=bit, SCL low + SDA=bit, SCL released, SCL released
//                    -> SDA is valid for 2 quarter bits before SCL rises (data setup = 2*QDIV clocks)
//                    SDA sampled at the end of the first released step; WRITE leaves SCL released
//   STOP  (3 steps): SCL low + SDA low, SCL released + SDA low, both released
//
// Why V2: i2c_master.v changed SDA at the end of its S_B0 quarter and released SCL on the very
// next clock, i.e. a data setup time of ONE clock (10 ns) regardless of QDIV. With the series
// resistors / clamp network between the FPGA and J5 the slave sampled SDA before it had settled
// (no ACK on hardware at 10 kHz and 100 kHz) while the ideal simulation model accepted it.
//
// Clock stretching / stuck SCL: at the end of a step in which SCL is released, the engine waits
// until SCL reads high; more than TIMEOUT_CLKS -> `timeout`, both lines released, `done`.
module i2c_master_v2 #(
    parameter integer QDIV = 2500,                // 10 kHz at 100 MHz
    parameter integer TIMEOUT_CLKS = 1_000_000
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       go,
    input  wire [1:0] op,             // 0 START, 1 WRITE, 2 STOP
    input  wire [7:0] din,
    output reg        busy,
    output reg        done,
    output reg        ack,
    output reg        timeout,
    output reg        scl_oe,         // 1 = pull SCL low
    output reg        sda_oe,         // 1 = pull SDA low
    input  wire       scl_in,
    input  wire       sda_in
);
    localparam OP_START = 2'd0, OP_WRITE = 2'd1;

    reg [2:0]  scl_s = 3'b111, sda_s = 3'b111;
    always @(posedge clk) begin scl_s <= {scl_s[1:0], scl_in}; sda_s <= {sda_s[1:0], sda_in}; end
    wire scl_h = scl_s[2], sda_h = sda_s[2];

    reg [1:0]  cur;                   // operation in progress
    reg [5:0]  step;                  // step inside the operation
    reg [5:0]  last;                  // last step index of the operation
    reg [15:0] q;                     // clocks inside the step
    reg [20:0] wcnt;                  // SCL-high wait
    reg [7:0]  data;

    // line levels for (operation, step): {pull_scl, pull_sda}
    function [1:0] lines(input [1:0] o, input [5:0] s, input [7:0] d);
        reg b;
        begin
            if (o == OP_START)
                lines = (s <= 1) ? 2'b00 : (s <= 3) ? 2'b01 : 2'b11;
            else if (o == OP_WRITE) begin
                b = (s[5:2] < 8) ? d[7 - s[5:2]] : 1'b1;          // bit 8 = released for ACK
                lines = {(s[1:0] < 2), !b};
            end else
                lines = (s == 0) ? 2'b11 : (s == 1) ? 2'b01 : 2'b00;
        end
    endfunction

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            busy <= 1'b0; ack <= 1'b0; timeout <= 1'b0; scl_oe <= 1'b0; sda_oe <= 1'b0;
            cur <= 0; step <= 0; last <= 0; q <= 0; wcnt <= 0; data <= 0;
        end else if (!busy) begin
            if (go) begin
                busy <= 1'b1; timeout <= 1'b0; cur <= op; step <= 0; q <= 0; wcnt <= 0; data <= din;
                last <= (op == OP_START) ? 6'd4 : (op == OP_WRITE) ? 6'd35 : 6'd2;
                if (op == OP_WRITE) ack <= 1'b0;
                {scl_oe, sda_oe} <= lines(op, 6'd0, din);          // step 0 levels from the first clock
            end
        end else if (q != QDIV - 1) begin
            q <= q + 1;
        end else if (!scl_oe && !scl_h) begin
            // end of a step with SCL released but SCL still low: wait (stretch / slow rise)
            wcnt <= wcnt + 1;
            if (wcnt == TIMEOUT_CLKS) begin
                timeout <= 1'b1; scl_oe <= 1'b0; sda_oe <= 1'b0; busy <= 1'b0; done <= 1'b1;
            end
        end else begin
            // end of a step
            q <= 0; wcnt <= 0;
            if (cur == OP_START && step == 1 && !sda_h) begin       // SDA held low: bus error
                timeout <= 1'b1; scl_oe <= 1'b0; sda_oe <= 1'b0; busy <= 1'b0; done <= 1'b1;
            end else begin
                if (cur == OP_WRITE && step == 6'd34) ack <= !sda_h; // ACK slot, first released step
                if (step == last) begin
                    busy <= 1'b0; done <= 1'b1;                    // lines stay as they are
                end else begin
                    step <= step + 1;
                    {scl_oe, sda_oe} <= lines(cur, step + 6'd1, data);
                end
            end
        end
    end
endmodule
