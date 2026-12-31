`timescale 1ns / 1ps
// EGo1 V2.2 board-level design for the Hack computer (wrapped by ego1_top /
// ego1_top_link, see board/ego1_tops.v).
//
// Controls (all buttons active-high per EGo1 manual):
//   S4 (U4)  : CPU reset (also clears LED/SEG MMIO registers)
//   S0 (R11) : single step (one instruction per press) when in STEP mode
//   DIP[1:0] : clock mode  00 = full speed (3 clk/instr, ~33 M instr/s)
//                          01 = 1 kHz instructions
//                          10 = 4 Hz instructions (watch PC count)
//                          11 = STEP (S0)
//   DIP[7:6] : left 4 digits show  00 PC, 01 IR (last committed instr), 10 A, 11 D
// Outputs:
//   LED[15:0]                : Hack MMIO LED register (0x6001)
//   right 4 digits (seg1)    : Hack MMIO SEG register (0x6003), hex
//   left 4 digits  (seg0)    : CPU debug value selected by DIP[7:6]
// Program input:
//   0x6002 SW reads {DIP[7:0], SW[7:0]}; 0x6004 BTN reads {.., S3,S2,S1,S0,S4}
//
// Note: DIP is shared between program input and board config by design; the
// demo programs only use SW[7:0].
module ego1_board #(
    parameter ROM_FILE = "rom.mem"
) (
    input  wire       clk,          // 100 MHz, P17
    input  wire [7:0] sw,
    input  wire [7:0] dip,
    input  wire       btn_s0,       // R11 step
    input  wire       btn_s1,       // R17 (program readable)
    input  wire       btn_s2,       // R15 (program readable)
    input  wire       btn_s3,       // V1  (program readable)
    input  wire       btn_s4,       // U4  reset
    output wire [15:0] led,
    output wire [7:0] seg0,         // left group  {DP,G,F,E,D,C,B,A}
    output wire [7:0] seg1,         // right group
    output wire [7:0] digit,        // DK1..DK8, active high
    // robot link UART (only exposed by ego1_top_link; ego1_top ties RX idle)
    input  wire       uart_rx,
    output wire       uart_tx,
    // V1.1 (added 2026-12-18, read-only taps for bus-snooping peripherals such as the OLED
    // console; left unconnected by the V1.0 wrappers, so V1.0 behaviour is unchanged)
    output wire       bus_we,
    output wire [14:0] bus_addr,
    output wire [15:0] bus_wdata,
    output wire       cpu_rst
);
    // ---------------- power-on reset ----------------
    reg [7:0] por_cnt = 8'd0;
    wire      por = ~&por_cnt;
    always @(posedge clk) if (por) por_cnt <= por_cnt + 8'd1;

    // ---------------- input sync + debounce ----------------
    wire [4:0] btn_raw = {btn_s3, btn_s2, btn_s1, btn_s0, btn_s4};
    wire [4:0] btn_db;
    genvar gi;
    generate for (gi = 0; gi < 5; gi = gi + 1) begin : g_db
        debounce #(.CYCLES(1_000_000)) u_db (.clk(clk), .din(btn_raw[gi]), .dout(btn_db[gi]));
    end endgenerate

    reg [7:0] sw_s1, sw_s2, dip_s1, dip_s2;
    always @(posedge clk) begin
        sw_s1 <= sw;   sw_s2 <= sw_s1;
        dip_s1 <= dip; dip_s2 <= dip_s1;
    end

    wire rst = por | btn_db[0];

    // ---------------- millisecond tick ----------------
    reg [16:0] ms_div = 0;
    reg [15:0] tick_ms = 0;
    reg        ms_pulse = 1'b0;
    always @(posedge clk) begin
        ms_pulse <= 1'b0;
        if (ms_div == 17'd99_999) begin
            ms_div   <= 0;
            tick_ms  <= tick_ms + 16'd1;
            ms_pulse <= 1'b1;
        end else ms_div <= ms_div + 17'd1;
    end

    // ---------------- run / clock-enable generation ----------------
    reg [26:0] rdiv = 0;
    reg        step_prev = 0;
    reg        run;
    wire [1:0] mode = dip_s2[1:0];
    always @(posedge clk) begin
        step_prev <= btn_db[1];
        case (mode)
            2'b00: begin run <= 1'b1; rdiv <= 0; end
            2'b01: begin
                if (rdiv >= 27'd99_999) begin rdiv <= 0; run <= 1'b1; end
                else begin rdiv <= rdiv + 1; run <= 1'b0; end
            end
            2'b10: begin
                if (rdiv >= 27'd24_999_999) begin rdiv <= 0; run <= 1'b1; end
                else begin rdiv <= rdiv + 1; run <= 1'b0; end
            end
            default: begin run <= btn_db[1] & ~step_prev; rdiv <= 0; end
        endcase
    end

    // ---------------- the Hack computer ----------------
    wire [15:0] led_reg, seg_reg, ir, a_reg, d_reg, mem_wdata;
    wire [14:0] pc, mem_addr;
    wire        commit, mem_we;

    hack_computer #(.ROM_FILE(ROM_FILE)) u_hack (
        .clk(clk), .rst(rst), .run(run),
        .sw_in({dip_s2, sw_s2}),
        .btn_in({11'd0, btn_db[4], btn_db[3], btn_db[2], btn_db[1], btn_db[0]}),
        .tick_ms(tick_ms),
        .led_out(led_reg), .seg_out(seg_reg),
        .ms_pulse(ms_pulse), .uart_rx(uart_rx), .uart_tx(uart_tx),
        .link_tx_frame(), .link_rx_frame(),
        .commit(commit), .mem_we(mem_we), .mem_addr(mem_addr), .mem_wdata(mem_wdata),
        .pc(pc), .ir(ir), .a_reg(a_reg), .d_reg(d_reg)
    );

    assign led = led_reg;
    assign bus_we = mem_we;
    assign bus_addr = mem_addr;
    assign bus_wdata = mem_wdata;
    assign cpu_rst = rst;

    reg [15:0] dbg;
    always @(posedge clk) begin
        case (dip_s2[7:6])
            2'b00: dbg <= {1'b0, pc};
            2'b01: dbg <= ir;
            2'b10: dbg <= a_reg;
            default: dbg <= d_reg;
        endcase
    end

    seg7_scan u_seg (
        .clk(clk), .left_val(dbg), .right_val(seg_reg),
        .seg0(seg0), .seg1(seg1), .digit(digit)
    );
endmodule
