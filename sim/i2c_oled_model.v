`timescale 1ns / 1ps
// Behavioural SSD1312-like I2C slave for simulation (NOT a model of the real chip's timing).
// Receives transactions: address byte, control byte (00h = commands, 40h = data), payload.
// Commands B0-B7 / 00-0F / 10-1F set the page and column (page addressing); data bytes go to
// fb[page*128 + col] with column auto-increment. Every command byte is logged to cmd_log.
// Fault controls (driven by the testbench):
//   present=0      never ACK (no device / disconnected)
//   hold_scl=1     keep SCL low (bus timeout)
//   stuck_sda=1    keep SDA low (bus error)
module i2c_oled_model #(parameter [6:0] ADDR = 7'h3C) (
    input  wire scl,
    input  wire sda,
    output wire sda_pull,          // 1 = pull SDA low
    output wire scl_pull,
    input  wire present,
    input  wire hold_scl,
    input  wire stuck_sda
);
    reg       ack_pull;
    reg [7:0] fb [0:1023];
    reg [7:0] cmd_log [0:4095];
    integer   n_cmd = 0, n_data = 0, n_start = 0, n_addr_ack = 0;
    reg [2:0] page = 0;
    reg [6:0] col = 0;
    reg       display_on = 0;
    integer i;
    initial begin
        for (i = 0; i < 1024; i = i + 1) fb[i] = 8'h00;
        ack_pull = 1'b0;
    end
    assign scl_pull = hold_scl;
    assign sda_pull = ack_pull | stuck_sda;

    reg       active = 0;
    reg [3:0] bitc = 0;
    reg [7:0] sh = 0;
    integer   byten = 0;
    reg       is_data = 0, selected = 0;

    // START / STOP: SDA edge while SCL high
    always @(negedge sda) if (scl === 1'b1 && !stuck_sda) begin
        active = 1; bitc = 0; byten = 0; selected = 0; n_start = n_start + 1;
    end
    always @(posedge sda) if (scl === 1'b1) begin
        active = 0; ack_pull = 1'b0;
    end

    // sample data on SCL rising edge
    always @(posedge scl) if (active) begin
        if (bitc < 8) begin
            sh = {sh[6:0], sda};
            bitc = bitc + 1;
        end
    end

    // after the 8th bit's falling edge: drive ACK; after the ACK's falling edge: release
    always @(negedge scl) if (active) begin
        if (bitc == 8) begin
            if (byten == 0) begin
                selected = present && (sh[7:1] == ADDR) && !sh[0];
                if (selected) n_addr_ack = n_addr_ack + 1;
                ack_pull = selected;
            end else begin
                ack_pull = selected;
                if (selected) begin
                    if (byten == 1) is_data = (sh == 8'h40);
                    else if (is_data) begin
                        fb[{page, col}] = sh;
                        col = col + 1;
                        n_data = n_data + 1;
                    end else begin
                        cmd_log[n_cmd] = sh;
                        n_cmd = n_cmd + 1;
                        if (sh[7:3] == 5'b10110) page = sh[2:0];
                        else if (sh[7:4] == 4'h0) col = {col[6:4], sh[3:0]};
                        else if (sh[7:4] == 4'h1) col = {sh[2:0], col[3:0]};
                        else if (sh == 8'hAF) display_on = 1;
                        else if (sh == 8'hAE) display_on = 0;
                    end
                end
            end
            bitc = 9;
        end else if (bitc == 9) begin
            ack_pull = 1'b0;
            bitc = 0;
            byten = byten + 1;
        end
    end

endmodule
