`timescale 1ns / 1ps
// UART receiver, 8N1. Asynchronous input is synchronised with 2 flip-flops.
// Start bit is re-checked at mid-bit; data sampled at mid-bit; stop bit must be 1
// (otherwise frame_err pulses and the byte is discarded).
module uart_rx #(
    parameter integer CLKS_PER_BIT = 868
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       rx_async,
    output reg        valid = 1'b0,     // 1-cycle pulse with data
    output reg  [7:0] data = 8'd0,
    output reg        frame_err = 1'b0  // 1-cycle pulse
);
    reg s1 = 1'b1, s2 = 1'b1;
    always @(posedge clk) begin s1 <= rx_async; s2 <= s1; end

    localparam IDLE = 2'd0, START = 2'd1, BITS = 2'd2, STOP = 2'd3;
    reg [1:0] st = IDLE;
    reg [$clog2(CLKS_PER_BIT)-1:0] cnt = 0;
    reg [2:0] idx = 0;
    reg [7:0] sh = 0;

    always @(posedge clk) begin
        valid <= 1'b0;
        frame_err <= 1'b0;
        if (rst) begin
            st <= IDLE; cnt <= 0; idx <= 0;
        end else case (st)
            IDLE: if (!s2) begin st <= START; cnt <= 0; end
            START: if (cnt == CLKS_PER_BIT / 2 - 1) begin
                       cnt <= 0;
                       st  <= s2 ? IDLE : BITS;      // glitch -> back to idle
                       idx <= 0;
                   end else cnt <= cnt + 1'b1;
            BITS: if (cnt == CLKS_PER_BIT - 1) begin
                      cnt <= 0;
                      sh  <= {s2, sh[7:1]};
                      if (idx == 3'd7) st <= STOP;
                      idx <= idx + 1'b1;
                  end else cnt <= cnt + 1'b1;
            STOP: if (cnt == CLKS_PER_BIT - 1) begin
                      cnt <= 0;
                      st  <= IDLE;
                      if (s2) begin valid <= 1'b1; data <= sh; end
                      else frame_err <= 1'b1;
                  end else cnt <= cnt + 1'b1;
        endcase
    end
endmodule
