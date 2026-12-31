`timescale 1ns / 1ps
// Robot link: Hack MMIO registers <-> UART frames to/from the Romeo ESP32 bridge.
// Register map, bits, frame layout: spec/robot_link.json (rtl/generated/ftnm_defs.vh).
//
// Deliberately NO control logic here: the Hack program decides every command.
// The block never sends a frame on its own (no automatic re-send), so if the
// Hack program stops, the ESP32 lease watchdog stops the motors.
//
// Writes come from the CPU's single EXEC-cycle write strobe, so each SEND or
// SNAP write has exactly one effect. Reads (rdata) are side-effect free.
module robot_link #(
    parameter integer CLKS_PER_BIT = 868
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        ms_pulse,       // 1-cycle pulse every millisecond
    input  wire [14:0] addr,
    input  wire [15:0] wdata,
    input  wire        we,
    output reg  [15:0] rdata,          // combinational, registered by hack_memory
    input  wire        uart_rx_i,
    output wire        uart_tx_o,
    output wire        tx_frame_start, // debug pulses
    output wire        rx_frame_ok
);
    `include "generated/ftnm_defs.vh"

    function [7:0] crc8_byte(input [7:0] crc_in, input [7:0] b);
        integer k;
        reg [7:0] c;
        begin
            c = crc_in ^ b;
            for (k = 0; k < 8; k = k + 1)
                c = c[7] ? ((c << 1) ^ CRC_POLY) : (c << 1);
            crc8_byte = c;
        end
    endfunction

    // ------------------------------------------------------------------ TX
    reg  [7:0]  op_r, tx_seq;
    reg  [15:0] m1_r, m2_r;
    reg  [7:0]  tx_buf [0:CMD_LEN-1];
    reg  [3:0]  tx_idx;
    reg         tx_active, tx_start, tx_overrun;
    wire        tx_ready;

    wire        wr_send = we && addr == A_ROBOT_SEND;
    wire        wr_snap = we && addr == A_ROBOT_SNAP;
    wire [7:0]  seq_next = tx_seq + 8'd1;
    wire [7:0]  tx_crc = crc8_byte(crc8_byte(crc8_byte(crc8_byte(crc8_byte(crc8_byte(
                         crc8_byte(8'h00, CMD_TYPE), seq_next), op_r), m1_r[7:0]), m1_r[15:8]),
                         m2_r[7:0]), m2_r[15:8]);

    assign tx_frame_start = wr_send && !tx_active;

    always @(posedge clk) begin
        tx_start <= 1'b0;
        if (rst) begin
            op_r <= 8'd0; m1_r <= 16'd0; m2_r <= 16'd0;
            tx_seq <= 8'd0; tx_active <= 1'b0; tx_idx <= 0; tx_overrun <= 1'b0;
        end else begin
            if (we && addr == A_ROBOT_OP) op_r <= wdata[7:0];
            if (we && addr == A_ROBOT_M1) m1_r <= wdata;
            if (we && addr == A_ROBOT_M2) m2_r <= wdata;
            if (wr_send) begin
                if (!tx_active) begin
                    tx_buf[0] <= CMD_SYNC0;  tx_buf[1] <= CMD_SYNC1;
                    tx_buf[2] <= CMD_TYPE;   tx_buf[3] <= seq_next;
                    tx_buf[4] <= op_r;
                    tx_buf[5] <= m1_r[7:0];  tx_buf[6] <= m1_r[15:8];
                    tx_buf[7] <= m2_r[7:0];  tx_buf[8] <= m2_r[15:8];
                    tx_buf[9] <= tx_crc;
                    tx_seq    <= seq_next;
                    tx_active <= 1'b1;
                    tx_idx    <= 0;
                end else tx_overrun <= 1'b1;
            end
            if (wr_snap) tx_overrun <= 1'b0;
            if (wr_send && tx_active) tx_overrun <= 1'b1;   // set wins over clear
            if (tx_active && tx_ready && !tx_start) begin
                if (tx_idx == CMD_LEN) tx_active <= 1'b0;
                else begin
                    tx_start <= 1'b1;
                    tx_idx   <= tx_idx + 1'b1;
                end
            end
        end
    end

    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk(clk), .rst(rst), .start(tx_start), .data(tx_buf[tx_idx - 1'b1]),
        .ready(tx_ready), .tx(uart_tx_o)
    );

    // ------------------------------------------------------------------ RX
    wire       rx_valid, rx_ferr;
    wire [7:0] rx_byte;
    uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_rx (
        .clk(clk), .rst(rst), .rx_async(uart_rx_i),
        .valid(rx_valid), .data(rx_byte), .frame_err(rx_ferr)
    );

    reg [3:0]  rcnt;              // bytes of the current frame received
    reg [7:0]  rcrc;
    reg [7:0]  rb [3:11];         // ACK..FAULT
    reg [7:0]  rtype;
    reg [5:0]  gap_ms;
    // newest valid frame
    reg [7:0]  l_ack, l_flags, l_fault;
    reg [15:0] l_yaw, l_gz, l_sample;
    // snapshot seen by the CPU
    reg [7:0]  s_ack, s_flags, s_fault;
    reg [15:0] s_yaw, s_gz, s_sample;
    reg        rx_new, rx_err, rx_ever;
    reg [14:0] age_ms;
    reg [15:0] rx_ok_cnt, rx_bad_cnt;
    reg        frame_ok, frame_bad;

    assign rx_frame_ok = frame_ok;

    always @(posedge clk) begin
        frame_ok  <= 1'b0;
        frame_bad <= 1'b0;
        if (rst) begin
            rcnt <= 0; rcrc <= 0; gap_ms <= 0;
            l_ack <= 0; l_flags <= 0; l_fault <= 0; l_yaw <= 0; l_gz <= 0; l_sample <= 0;
        end else begin
            if (rx_ferr) begin
                frame_bad <= 1'b1;   // UART framing error always counts as a bad frame
                rcnt <= 0;
            end else if (rx_valid) begin
                gap_ms <= 0;
                case (rcnt)
                    4'd0: if (rx_byte == TEL_SYNC0) rcnt <= 4'd1;
                    4'd1: if (rx_byte == TEL_SYNC1) begin rcnt <= 4'd2; rcrc <= 8'h00; end
                          else if (rx_byte != TEL_SYNC0) rcnt <= 4'd0;
                    4'd2: begin rtype <= rx_byte; rcrc <= crc8_byte(rcrc, rx_byte); rcnt <= 4'd3; end
                    4'd12: begin
                        rcnt <= 0;
                        if (rtype == TEL_TYPE && rx_byte == rcrc) begin
                            frame_ok <= 1'b1;
                            l_ack <= rb[3]; l_flags <= rb[4];
                            l_yaw <= {rb[6], rb[5]}; l_gz <= {rb[8], rb[7]};
                            l_sample <= {rb[10], rb[9]}; l_fault <= rb[11];
                        end else frame_bad <= 1'b1;
                    end
                    default: begin
                        rb[rcnt] <= rx_byte;
                        rcrc <= crc8_byte(rcrc, rx_byte);
                        rcnt <= rcnt + 1'b1;
                    end
                endcase
            end else if (ms_pulse && rcnt != 0) begin
                if (gap_ms >= HALF_FRAME_TIMEOUT_MS - 1) begin
                    rcnt <= 0;
                    gap_ms <= 0;
                    if (rcnt >= 4'd2) frame_bad <= 1'b1;
                end else gap_ms <= gap_ms + 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            s_ack <= 0; s_flags <= 0; s_fault <= 0; s_yaw <= 0; s_gz <= 0; s_sample <= 0;
            rx_new <= 1'b0; rx_err <= 1'b0; rx_ever <= 1'b0;
            age_ms <= 15'h7FFF; rx_ok_cnt <= 0; rx_bad_cnt <= 0;
        end else begin
            if (wr_snap) begin
                s_ack <= l_ack; s_flags <= l_flags; s_fault <= l_fault;
                s_yaw <= l_yaw; s_gz <= l_gz; s_sample <= l_sample;
            end
            rx_new <= frame_ok ? 1'b1 : (wr_snap ? 1'b0 : rx_new);
            rx_err <= frame_bad ? 1'b1 : (wr_snap ? 1'b0 : rx_err);
            if (frame_ok) begin
                rx_ever <= 1'b1;
                age_ms <= 0;
                rx_ok_cnt <= rx_ok_cnt + 1'b1;
            end else if (ms_pulse && age_ms != 15'h7FFF) age_ms <= age_ms + 1'b1;
            if (frame_bad) rx_bad_cnt <= rx_bad_cnt + 1'b1;
        end
    end

    wire rx_fresh = rx_ever && (age_ms < RX_FRESH_MS);
    wire [15:0] status = ({15'd0, tx_active}  << ST_TX_BUSY)    | ({15'd0, rx_fresh} << ST_RX_FRESH) |
                         ({15'd0, rx_new}     << ST_RX_NEW)     | ({15'd0, rx_err}   << ST_RX_ERR)   |
                         ({15'd0, tx_overrun} << ST_TX_OVERRUN) | ({15'd0, rx_ever}  << ST_RX_EVER);

    always @(*) begin
        case (addr)
            A_ROBOT_OP:     rdata = {8'd0, op_r};
            A_ROBOT_M1:     rdata = m1_r;
            A_ROBOT_M2:     rdata = m2_r;
            A_ROBOT_SEND:   rdata = {8'd0, tx_seq};
            A_ROBOT_STATUS: rdata = status;
            A_ROBOT_FLAGS:  rdata = {s_fault, s_flags};
            A_ROBOT_YAW:    rdata = s_yaw;
            A_ROBOT_GZ:     rdata = s_gz;
            A_ROBOT_SAMPLE: rdata = s_sample;
            A_ROBOT_ACK:    rdata = {8'd0, s_ack};
            A_ROBOT_AGE:    rdata = {1'b0, age_ms};
            A_ROBOT_RXOK:   rdata = rx_ok_cnt;
            A_ROBOT_RXBAD:  rdata = rx_bad_cnt;
            default:        rdata = 16'd0;
        endcase
    end
endmodule
