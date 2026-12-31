`timescale 1ns / 1ps
// 2-FF synchroniser + counter debounce: output changes only after the input
// has been stable for CYCLES clocks (1_000_000 = 10 ms at 100 MHz).
module debounce #(
    parameter CYCLES = 1_000_000
) (
    input  wire clk,
    input  wire din,
    output reg  dout = 1'b0
);
    reg s1 = 1'b0, s2 = 1'b0;
    reg [$clog2(CYCLES+1)-1:0] cnt = 0;
    always @(posedge clk) begin
        s1 <= din;
        s2 <= s1;
        if (s2 == dout) cnt <= 0;
        else if (cnt == CYCLES - 1) begin
            dout <= s2;
            cnt  <= 0;
        end else cnt <= cnt + 1;
    end
endmodule
