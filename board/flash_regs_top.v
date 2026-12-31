`timescale 1ns / 1ps
// READ-ONLY identity + register snapshot of the EGo1 configuration flash (2026-12-24, D61).
// Closes the gap in docs/FLASH_AUDIT.md: Vivado cannot show the flash status / nonvolatile configuration
// registers, so "restored byte for byte" could not prove that those registers were unchanged.
// Loaded over JTAG (volatile). The ONLY opcodes this design can send are the constants in op():
//   9F RDID (3 bytes), 05 RDSR (1), B5 RDNVCR (2, Micron), 70 RDFSR (1, Micron), 85 RDVCR (1, Micron),
//   65 RDEVCR (1, Micron). There is no write enable (06), write, erase or reset opcode and no input that can add one.
//   The four Micron opcodes are sent only after RDID returned manufacturer 20h.
// SW[2:0] selects what the right digits show (left digits: C0 + index when the snapshot is complete):
//   0: ID type+capacity (BA17 on this board)  1: ID manufacturer (0020)  2: status register  3: NVCR (raw bytes, low byte first)
//   4: flag status  5: VCR  6: EVCR  7: number of repeated snapshots that were identical to the first (hex, stops at FFFF)
// LED0 = snapshot done, LED1 = manufacturer is Micron, LED15 = a later snapshot differed from the first.
module flash_regs_top #(parameter integer HALF = 50, parameter integer GAP = 1_000_000) (   // 1 MHz SPI, 10 ms gap
    input  wire clk, input wire [7:0] sw, input wire [7:0] dip,
    input  wire btn_s0, btn_s1, btn_s2, btn_s3, btn_s4,
    output wire [15:0] led, output wire [7:0] seg0, output wire [7:0] seg1, output wire [7:0] digit,
    output reg  qspi_cs_n, output reg qspi_mosi, input wire qspi_miso,
    input  wire qspi_wp_n, input wire qspi_hold_n        // never driven; pulled up in the XDC
);
    initial begin qspi_cs_n = 1'b1; qspi_mosi = 1'b0; end
    reg sck = 1'b0;
`ifdef SIM
    wire cclk = sck;
`else
    STARTUPE2 u_start (.CFGCLK(), .CFGMCLK(), .EOS(), .PREQ(), .CLK(1'b0), .GSR(1'b0), .GTS(1'b0),
                       .KEYCLEARB(1'b1), .PACK(1'b0), .USRCCLKO(sck), .USRCCLKTS(1'b0), .USRDONEO(1'b1), .USRDONETS(1'b1));
`endif
    function [7:0] op(input [2:0] i);
        case (i)
            3'd0: op = 8'h9F; 3'd1: op = 8'h05; 3'd2: op = 8'hB5;
            3'd3: op = 8'h70; 3'd4: op = 8'h85; default: op = 8'h65;
        endcase
    endfunction
    function [5:0] nbits(input [2:0] i);                 // opcode + data bits
        nbits = (i == 0) ? 6'd32 : (i == 2) ? 6'd24 : 6'd16;
    endfunction

    reg [27:0] t = 0;                                    // power-up / inter-command timer
    reg [2:0]  idx = 0;
    reg [5:0]  bitn = 0;
    reg [7:0]  sh = 0;
    reg [23:0] rx = 0;
    reg [1:0]  st = 0;                                   // 0 gap, 1 clock low, 2 clock high, 3 store
    reg [1:0]  miso_s = 0;
    reg [79:0] cur = 0, first = 0;
    reg        done = 0, differs = 0;
    reg [15:0] same = 0;
    reg        snap = 0;
    // STARTUPE2 does not pass the first few USRCCLKO edges after configuration: 16 dummy clocks with
    // CS HIGH (the flash ignores them) so that no opcode can ever reach the chip shifted.
    reg [4:0]  burn = 0;
    wire micron = (cur[79:72] == 8'h20);
    always @(posedge clk) begin
        miso_s <= {miso_s[0], qspi_miso};
        if (!burn[4]) begin
            qspi_cs_n <= 1'b1; t <= t + 1;
            if (t == HALF - 1) begin t <= 0; sck <= ~sck; if (sck) burn <= burn + 1; end
        end else case (st)
        2'd0: begin                                      // CS high, clock low
            qspi_cs_n <= 1'b1; sck <= 1'b0; t <= t + 1;
            if (t == GAP) begin
                t <= 0; bitn <= 0; rx <= 0; qspi_cs_n <= 1'b0;
                sh <= {op(idx) << 1}; qspi_mosi <= op(idx) >> 7; st <= 2'd1;
            end
        end
        2'd1: begin                                      // data stable while the clock is low
            t <= t + 1;
            if (t == HALF - 1) begin t <= 0; sck <= 1'b1; st <= 2'd2; end
        end
        2'd2: begin
            t <= t + 1;
            if (t == HALF - 1) begin
                t <= 0; sck <= 1'b0; rx <= {rx[22:0], miso_s[1]}; bitn <= bitn + 1;
                qspi_mosi <= sh[7]; sh <= {sh[6:0], 1'b0};   // zeros after the opcode
                st <= (bitn + 6'd1 == nbits(idx)) ? 2'd3 : 2'd1;
            end
        end
        2'd3: begin
            t <= t + 1;
            if (t == HALF) begin                         // CS high half a clock after the last falling edge
                t <= 0; st <= 2'd0; qspi_cs_n <= 1'b1;
                case (idx)
                    3'd0: cur[79:56] <= rx;
                    3'd1: cur[55:48] <= rx[7:0];
                    3'd2: cur[47:32] <= rx[15:0];
                    3'd3: cur[31:24] <= rx[7:0];
                    3'd4: cur[23:16] <= rx[7:0];
                    default: cur[15:8] <= rx[7:0];
                endcase
                if (idx == 3'd5 || (idx == 3'd1 && !micron)) begin
                    idx <= 0; snap <= 1'b1;
                end else idx <= idx + 1;
            end
        end
        endcase
        if (snap) begin
            snap <= 1'b0;
            if (!done) begin done <= 1'b1; first <= cur; end
            else if (cur != first) differs <= 1'b1;
            else if (same != 16'hFFFF) same <= same + 1;
        end
    end

    reg [15:0] show;
    always @(*) case (sw[2:0])
        3'd0: show = first[71:56];
        3'd1: show = {8'h00, first[79:72]};
        3'd2: show = {8'h00, first[55:48]};
        3'd3: show = first[47:32];
        3'd4: show = {8'h00, first[31:24]};
        3'd5: show = {8'h00, first[23:16]};
        3'd6: show = {8'h00, first[15:8]};
        default: show = same;
    endcase
    assign led = {differs, 13'd0, done && first[79:72] == 8'h20, done};
    seg7_scan u_seg (.clk(clk), .left_val(done ? {8'hC0, 5'd0, sw[2:0]} : 16'h0000), .right_val(show),
                     .seg0(seg0), .seg1(seg1), .digit(digit));
endmodule
