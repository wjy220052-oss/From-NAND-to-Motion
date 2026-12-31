`timescale 1ns / 1ps
// Minimal I2C master (write-only, single master) for the V1.1 OLED.
// Open-drain: the FPGA only ever pulls SCL/SDA LOW (scl_oe/sda_oe = 1) or releases them;
// the high level comes from pull-up resistors. It never drives a line high.
//
// One operation per `go` pulse (only when !busy):
//   op 0 START        (also used as repeated START)
//   op 1 WRITE byte   din, then reads the ACK bit: ack = 1 if the slave pulled SDA low
//   op 2 STOP
// `done` pulses for one clock when the operation ends. `timeout` is set (sticky until the
// next go) if SCL stays low longer than TIMEOUT_CLKS after release (held low / shorted /
// clock stretching too long); the operation is then abandoned with both lines released.
// Quarter-bit time = QDIV clocks (100 MHz / (4 * 250) = 100 kHz).
module i2c_master #(
    parameter integer QDIV = 250,
    parameter integer TIMEOUT_CLKS = 100_000      // 1 ms at 100 MHz
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       go,
    input  wire [1:0] op,
    input  wire [7:0] din,
    output reg        busy,
    output reg        done,
    output reg        ack,
    output reg        timeout,
    output reg        scl_oe,
    output reg        sda_oe,
    input  wire       scl_in,
    input  wire       sda_in
);
    localparam OP_START = 2'd0, OP_WRITE = 2'd1, OP_STOP = 2'd2;
    localparam S_IDLE = 4'd0, S_ST0 = 4'd1, S_ST1 = 4'd2, S_ST2 = 4'd3, S_ST3 = 4'd4,
               S_B0 = 4'd5, S_B1 = 4'd6, S_B2 = 4'd7, S_B3 = 4'd8,
               S_SP0 = 4'd9, S_SP1 = 4'd10, S_SP2 = 4'd11, S_SP3 = 4'd12;

    reg [3:0]  st;
    reg [15:0] q;          // quarter-bit counter
    reg [16:0] to_cnt;     // SCL-release wait counter
    reg [3:0]  bitn;       // 8..0 (0 = ACK slot)
    reg [8:0]  sh;         // {data, 1 (release for ACK)}
    reg [2:0]  scl_s, sda_s;
    wire scl_h = scl_s[2];
    wire sda_h = sda_s[2];
    wire qdone = (q == QDIV - 1);

    always @(posedge clk) begin
        scl_s <= {scl_s[1:0], scl_in};
        sda_s <= {sda_s[1:0], sda_in};
    end

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            st <= S_IDLE; busy <= 1'b0; ack <= 1'b0; timeout <= 1'b0;
            scl_oe <= 1'b0; sda_oe <= 1'b0; q <= 0; to_cnt <= 0;
        end else begin
            q <= qdone ? 16'd0 : q + 16'd1;
            case (st)
            S_IDLE: begin
                q <= 0;
                if (go) begin
                    busy <= 1'b1; timeout <= 1'b0; to_cnt <= 0;
                    case (op)
                        OP_START: st <= S_ST0;
                        OP_WRITE: begin sh <= {din, 1'b1}; bitn <= 4'd8; ack <= 1'b0; st <= S_B0; end
                        default:  st <= S_SP0;
                    endcase
                end
            end
            // START: SDA released + SCL released (high), then SDA low, then SCL low
            S_ST0: if (qdone) begin sda_oe <= 1'b0; st <= S_ST1; end
            S_ST1: begin
                scl_oe <= 1'b0;
                if (!scl_h) begin
                    to_cnt <= to_cnt + 1;
                    if (to_cnt == TIMEOUT_CLKS) begin timeout <= 1'b1; st <= S_SP3; end
                end else if (qdone) begin
                    if (!sda_h) begin timeout <= 1'b1; st <= S_SP3; end   // SDA stuck low: bus error
                    else st <= S_ST2;
                end
            end
            S_ST2: if (qdone) begin sda_oe <= 1'b1; st <= S_ST3; end
            S_ST3: if (qdone) begin scl_oe <= 1'b1; busy <= 1'b0; done <= 1'b1; st <= S_IDLE; end
            // one bit: set SDA while SCL low, release SCL, wait high, sample, pull SCL low
            S_B0: if (qdone) begin sda_oe <= ~sh[8]; st <= S_B1; to_cnt <= 0; end
            S_B1: begin
                scl_oe <= 1'b0;
                if (!scl_h) begin
                    to_cnt <= to_cnt + 1;
                    if (to_cnt == TIMEOUT_CLKS) begin timeout <= 1'b1; st <= S_SP3; end
                end else if (qdone) st <= S_B2;
            end
            S_B2: if (qdone) begin
                if (bitn == 0) ack <= ~sda_h;          // ACK = slave holds SDA low
                st <= S_B3;
            end
            S_B3: if (qdone) begin
                scl_oe <= 1'b1;
                sh <= {sh[7:0], 1'b1};
                if (bitn == 0) begin sda_oe <= 1'b0; busy <= 1'b0; done <= 1'b1; st <= S_IDLE; end
                else begin bitn <= bitn - 1; st <= S_B0; end
            end
            // STOP: SDA low while SCL low, release SCL, then release SDA
            S_SP0: if (qdone) begin sda_oe <= 1'b1; st <= S_SP1; to_cnt <= 0; end
            S_SP1: begin
                scl_oe <= 1'b0;
                if (!scl_h) begin
                    to_cnt <= to_cnt + 1;
                    if (to_cnt == TIMEOUT_CLKS) begin timeout <= 1'b1; st <= S_SP3; end
                end else if (qdone) st <= S_SP2;
            end
            S_SP2: if (qdone) begin sda_oe <= 1'b0; st <= S_SP3; end
            // end (also the abandon path after a timeout): release both lines
            S_SP3: if (qdone) begin scl_oe <= 1'b0; sda_oe <= 1'b0; busy <= 1'b0; done <= 1'b1; st <= S_IDLE; end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
