`timescale 1ns / 1ps
// UART transmitter, 8N1, LSB first, idle high.
module uart_tx #(
    parameter integer CLKS_PER_BIT = 868      // 100 MHz / 115200 = 868.06
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       start,     // 1-cycle pulse, accepted when ready
    input  wire [7:0] data,
    output wire       ready,
    output reg        tx = 1'b1
);
    reg [9:0]  shreg = 10'h3FF;
    reg [3:0]  nbits = 0;
    reg [$clog2(CLKS_PER_BIT)-1:0] cnt = 0;
    assign ready = (nbits == 0);

    always @(posedge clk) begin
        if (rst) begin
            tx <= 1'b1; nbits <= 0; cnt <= 0; shreg <= 10'h3FF;
        end else if (nbits == 0) begin
            tx <= 1'b1;
            if (start) begin
                shreg <= {1'b1, data, 1'b0};   // stop, data, start
                nbits <= 4'd10;
                cnt   <= 0;
                tx    <= 1'b0;                 // start bit begins now
            end
        end else if (cnt == CLKS_PER_BIT - 1) begin
            cnt   <= 0;
            shreg <= {1'b1, shreg[9:1]};
            nbits <= nbits - 4'd1;
            tx    <= (nbits == 4'd1) ? 1'b1 : shreg[1];
        end else begin
            cnt <= cnt + 1'b1;
        end
    end
endmodule
