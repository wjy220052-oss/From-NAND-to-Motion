`timescale 1ns / 1ps
// V1.1 OLED text console: SSD1312 128x64 over I2C, driven directly by the FPGA.
//
// CPU side (write-only, spec/oled_mmio.json) - the module SNOOPS the Hack data bus, so the
// verified hack_memory/hack_cpu RTL is unchanged and a display fault can never stall the CPU:
//   0x6020 POS    row*32+col          0x6021 CHR   one char (10 = new line)
//   0x6022 CLEAR  blank all, cursor 0 0x6023 ROWCLR blank row r, cursor (r,0)
//   0x6024 CHR2   lo char, then hi char if non-zero
// 8 rows x 21 columns, chars at col >= 21 are dropped. The CPU never waits for the display.
//
// Display side: after a power-up delay the controller sends the init sequence, then refreshes
// all 8 pages forever from the character buffer (5x7 font + 1 blank column = 6 px per char).
// Any NACK or bus timeout aborts the transaction, counts an error, waits RETRY_CLKS and
// re-initialises; the character buffer is kept. Nothing here feeds back into the CPU.
//
// mode: 0 text, 1 pixel test pattern, 2 entire display on (A5)   probe: address scan only
module oled_console #(
    parameter integer QDIV = 2500,                // 10 kHz SCL at 100 MHz (hardware-proven, frozen)
    parameter integer PWR_CLKS = 10_000_000,      // 100 ms after configuration before init
    parameter integer RETRY_CLKS = 50_000_000,    // 500 ms between retries after an error
    parameter integer TIMEOUT_CLKS = 100_000,
    parameter integer I2C_V2 = 1                  // 1: rtl/v11/i2c_master_v2.v (hardware-proven, frozen)
                                                  // 0: original i2c_master.v (10 ns data setup, failed on hardware)
) (
    input  wire        clk,
    input  wire        rst,            // whole controller (power-on)
    input  wire        clr_buf,        // CPU reset: blank the text buffer only
    // snooped CPU writes
    input  wire        bus_we,
    input  wire [14:0] bus_addr,
    input  wire [15:0] bus_wdata,
    // configuration
    input  wire [6:0]  cfg_addr7,      // 0x3C or 0x3D
    input  wire [7:0]  cfg_cp,         // charge pump setting byte after 8Dh
    input  wire        cfg_flip,       // 0: A1/C0, 1: A0/C8
    input  wire [1:0]  mode,
    input  wire        probe,          // 1: only scan 0x3C and 0x3D for an ACK
    // I2C (open drain)
    output wire        scl_oe,
    output wire        sda_oe,
    input  wire        scl_in,
    input  wire        sda_in,
    // status (for LEDs / tests)
    output reg         st_ok,          // last full frame sent without error
    output reg         st_init,        // init sequence acknowledged since the last error
    output reg  [7:0]  st_errors,      // NACK + timeout count (saturating)
    output reg         st_nack,        // last error was a NACK
    output reg         st_timeout,     // last error was a bus timeout / SDA stuck low
    output reg  [15:0] st_frames,
    output reg  [1:0]  st_probe_ack    // bit0: 0x3C answered, bit1: 0x3D answered (probe mode)
);
    localparam BASE = 15'h6020;

    // ------------------------------------------------------------ character buffer
    reg [6:0]   ram [0:255];
    reg [255:0] valid;
    reg [2:0]   cur_row;
    reg [4:0]   cur_col;
    reg [6:0]   pend;
    reg         pend_v;
    // the snooped bus is registered first: no combinational path from the CPU into this module
    reg         s_we = 1'b0;
    reg  [14:0] s_addr = 15'd0;
    reg  [15:0] s_wdata = 16'd0;
    always @(posedge clk) begin
        s_we <= bus_we;
        s_addr <= bus_addr;
        s_wdata <= bus_wdata;
    end
    wire        sel = s_we && (s_addr[14:3] == BASE[14:3]) && (s_addr[2:0] <= 3'd4);
    // character RAM: written from registered signals in its own block (infers distributed RAM)
    reg         ram_we = 1'b0;
    reg  [7:0]  ram_wa = 8'd0;
    reg  [6:0]  ram_wd = 7'd0;
    always @(posedge clk) if (ram_we) ram[ram_wa] <= ram_wd;

    task put(input [6:0] c);
        begin
            if (c == 7'd10) begin
                cur_row <= cur_row + 3'd1;
                cur_col <= 5'd0;
            end else if (cur_col < 5'd21) begin
                ram_we <= 1'b1; ram_wa <= {cur_row, cur_col}; ram_wd <= c;
                valid[{cur_row, cur_col}] <= 1'b1;
                cur_col <= cur_col + 5'd1;
            end
        end
    endtask

    integer k;
    always @(posedge clk) begin
        ram_we <= 1'b0;
        if (rst || clr_buf) begin
            valid <= 256'd0;
            cur_row <= 3'd0; cur_col <= 5'd0; pend_v <= 1'b0;
        end else if (pend_v) begin
            put(pend);
            pend_v <= 1'b0;
        end else if (sel) begin
            case (s_addr[2:0])
                3'd0: begin cur_row <= s_wdata[7:5]; cur_col <= s_wdata[4:0]; end
                3'd1: put(s_wdata[6:0]);
                3'd2: begin valid <= 256'd0; cur_row <= 3'd0; cur_col <= 5'd0; end
                3'd3: begin
                    for (k = 0; k < 32; k = k + 1) valid[{s_wdata[2:0], 5'd0} + k] <= 1'b0;
                    cur_row <= s_wdata[2:0]; cur_col <= 5'd0;
                end
                default: begin
                    put(s_wdata[6:0]);
                    if (s_wdata[14:8] != 7'd0) begin pend <= s_wdata[14:8]; pend_v <= 1'b1; end
                end
            endcase
        end
    end

    // ------------------------------------------------------------ I2C engine
    reg        go;
    reg [1:0]  op;
    reg [7:0]  din;
    wire       busy, done, ack, tmo;
    generate if (I2C_V2) begin : g_v2
        i2c_master_v2 #(.QDIV(QDIV), .TIMEOUT_CLKS(TIMEOUT_CLKS)) u_i2c (
            .clk(clk), .rst(rst), .go(go), .op(op), .din(din), .busy(busy), .done(done), .ack(ack),
            .timeout(tmo), .scl_oe(scl_oe), .sda_oe(sda_oe), .scl_in(scl_in), .sda_in(sda_in)
        );
    end else begin : g_v1
        i2c_master #(.QDIV(QDIV), .TIMEOUT_CLKS(TIMEOUT_CLKS)) u_i2c (
            .clk(clk), .rst(rst), .go(go), .op(op), .din(din), .busy(busy), .done(done), .ack(ack),
            .timeout(tmo), .scl_oe(scl_oe), .sda_oe(sda_oe), .scl_in(scl_in), .sda_in(sda_in)
        );
    end endgenerate

    // ------------------------------------------------------------ init sequence (after control byte 00h)
    localparam integer INIT_LEN = 25;
    function [7:0] init_byte(input [4:0] i, input [7:0] cp, input flip, input [1:0] md);
        case (i)
            5'd0:  init_byte = 8'hAE;                     // display off
            5'd1:  init_byte = 8'hD5;  5'd2: init_byte = 8'h80;   // clock divide / oscillator
            5'd3:  init_byte = 8'hA8;  5'd4: init_byte = 8'h3F;   // multiplex 64
            5'd5:  init_byte = 8'hD3;  5'd6: init_byte = 8'h00;   // display offset 0
            5'd7:  init_byte = 8'h40;                     // start line 0
            5'd8:  init_byte = 8'h8D;  5'd9: init_byte = cp;      // charge pump (value under test)
            5'd10: init_byte = 8'h20;  5'd11: init_byte = 8'h02;  // page addressing mode
            5'd12: init_byte = flip ? 8'hA0 : 8'hA1;      // segment remap
            5'd13: init_byte = flip ? 8'hC8 : 8'hC0;      // COM scan direction
            5'd14: init_byte = 8'hDA;  5'd15: init_byte = 8'h12;  // COM pins configuration
            5'd16: init_byte = 8'h81;  5'd17: init_byte = 8'hCF;  // contrast
            5'd18: init_byte = 8'hD9;  5'd19: init_byte = 8'hF1;  // pre-charge
            5'd20: init_byte = 8'hDB;  5'd21: init_byte = 8'h40;  // VCOMH
            5'd22: init_byte = 8'h2E;                     // scroll off
            5'd23: init_byte = (md == 2'd2) ? 8'hA5 : 8'hA4;      // RAM / entire display on
            default: init_byte = 8'hA6;                   // normal (not inverted)
        endcase
    endfunction

    // ------------------------------------------------------------ pixel source for one page
    reg  [2:0] page;
    reg  [6:0] idx;              // column 0..127 within the page
    reg  [4:0] cc;               // character column
    reg  [2:0] gc;               // glyph column 0..5
    wire [7:0] addr8 = {page, cc};
    wire [6:0] ch = (cc < 5'd21 && valid[addr8]) ? ram[addr8] : 7'd32;
    wire [7:0] glyph;
    font5x7_rom u_font (.code(ch), .col(gc), .bits(glyph));
    wire [7:0] text_byte = (cc < 5'd21 && gc < 3'd5) ? glyph : 8'h00;
    wire [7:0] pat_byte = ((idx == 7'd0) || (idx == 7'd127)) ? 8'hFF :
                          (((idx[3] ^ page[0]) ? 8'hF0 : 8'h0F) | (page == 3'd0 ? 8'h01 : 8'h00) |
                           (page == 3'd7 ? 8'h80 : 8'h00));
    wire [7:0] data_byte = (mode == 2'd1) ? pat_byte : text_byte;

    // ------------------------------------------------------------ transaction sequencer
    localparam T_INIT = 3'd0, T_PCMD = 3'd1, T_PDATA = 3'd2, T_ON = 3'd3, T_PROBE = 3'd4;
    localparam P_START = 3'd0, P_ADDR = 3'd1, P_CTRL = 3'd2, P_BYTES = 3'd3, P_STOP = 3'd4, P_WAIT = 3'd5;
    localparam M_PWR = 2'd0, M_RUN = 2'd1, M_ERR = 2'd2;

    reg [1:0]  m;
    reg [31:0] wait_cnt;
    reg [2:0]  t;                // transaction kind
    reg [2:0]  ph;               // phase within the transaction
    reg [7:0]  n;                // byte index within the transaction
    reg        err;              // transaction failed (stop then error wait)
    reg        shown;            // display-on (AFh) already sent since init
    reg        probe_sel;        // 0: 0x3C, 1: 0x3D
    reg [1:0]  probe_acc;
    wire [6:0] addr7 = (t == T_PROBE) ? (probe_sel ? 7'h3D : 7'h3C) : cfg_addr7;

    function [7:0] tx_len(input [2:0] tt);
        case (tt)
            T_INIT:  tx_len = INIT_LEN;
            T_PCMD:  tx_len = 8'd3;
            T_PDATA: tx_len = 8'd128;
            T_ON:    tx_len = 8'd1;
            default: tx_len = 8'd0;
        endcase
    endfunction

    function [7:0] byte_at(input [2:0] tt, input [7:0] nn);
        case (tt)
            T_INIT:  byte_at = init_byte(nn[4:0], cfg_cp, cfg_flip, mode);
            T_PCMD:  byte_at = (nn == 0) ? {5'b10110, page} : (nn == 1) ? 8'h00 : 8'h10;
            T_ON:    byte_at = 8'hAF;
            default: byte_at = data_byte;
        endcase
    endfunction

    task issue(input [1:0] o, input [7:0] d);
        begin go <= 1'b1; op <= o; din <= d; end
    endtask

    task start_tx(input [2:0] tt);
        begin t <= tt; ph <= P_START; n <= 0; err <= 1'b0; issue(2'd0, 8'h00); end
    endtask

    always @(posedge clk) begin
        go <= 1'b0;
        if (rst) begin
            m <= M_PWR; wait_cnt <= 0; st_ok <= 1'b0; st_init <= 1'b0; st_errors <= 0;
            st_nack <= 1'b0; st_timeout <= 1'b0; st_frames <= 0; st_probe_ack <= 2'b00;
            page <= 0; idx <= 0; cc <= 0; gc <= 0; shown <= 1'b0; probe_sel <= 1'b0; probe_acc <= 2'b00;
            t <= T_INIT; ph <= P_WAIT; n <= 0; err <= 1'b0;
        end else case (m)
        M_PWR: begin
            wait_cnt <= wait_cnt + 1;
            if (wait_cnt >= PWR_CLKS) begin
                m <= M_RUN; shown <= 1'b0; page <= 0;
                start_tx(probe ? T_PROBE : T_INIT);
            end
        end
        M_ERR: begin
            wait_cnt <= wait_cnt + 1;
            if (wait_cnt >= RETRY_CLKS) begin
                m <= M_RUN; shown <= 1'b0; page <= 0;
                start_tx(probe ? T_PROBE : T_INIT);
            end
        end
        default: if (done) begin                   // M_RUN: one I2C operation finished
            if (tmo) begin
                // bus timeout or SDA stuck low: lines already released, go to error wait
                st_timeout <= 1'b1; st_nack <= 1'b0; st_ok <= 1'b0; st_init <= 1'b0;
                if (st_errors != 8'hFF) st_errors <= st_errors + 1;
                m <= M_ERR; wait_cnt <= 0;
            end else case (ph)
            P_START: begin ph <= P_ADDR; issue(2'd1, {addr7, 1'b0}); end
            P_ADDR: begin
                if (t == T_PROBE) begin
                    if (ack) probe_acc[probe_sel] <= 1'b1;
                    ph <= P_STOP; issue(2'd2, 8'h00);
                end else if (!ack) begin
                    err <= 1'b1; ph <= P_STOP; issue(2'd2, 8'h00);
                end else begin
                    ph <= P_CTRL; issue(2'd1, (t == T_PDATA) ? 8'h40 : 8'h00);
                    if (t == T_PDATA) begin idx <= 0; cc <= 0; gc <= 0; end
                end
            end
            P_CTRL: begin
                if (!ack) begin err <= 1'b1; ph <= P_STOP; issue(2'd2, 8'h00); end
                else begin ph <= P_BYTES; n <= 0; issue(2'd1, byte_at(t, 8'd0)); end
            end
            P_BYTES: begin
                if (!ack) begin err <= 1'b1; ph <= P_STOP; issue(2'd2, 8'h00); end
                else begin
                    if (t == T_PDATA) begin             // advance the pixel source
                        idx <= idx + 1;
                        if (gc == 3'd5) begin gc <= 0; cc <= cc + 1; end else gc <= gc + 1;
                    end
                    if (n + 1 == tx_len(t)) begin ph <= P_STOP; issue(2'd2, 8'h00); end
                    else begin n <= n + 1; ph <= P_WAIT; end   // byte source settles one clock
                end
            end
            P_STOP: begin
                if (err) begin
                    st_nack <= 1'b1; st_timeout <= 1'b0; st_ok <= 1'b0; st_init <= 1'b0;
                    if (st_errors != 8'hFF) st_errors <= st_errors + 1;
                    m <= M_ERR; wait_cnt <= 0;
                end else case (t)
                    T_PROBE: begin
                        if (probe_sel) begin st_probe_ack <= probe_acc; probe_acc <= 2'b00; end
                        probe_sel <= ~probe_sel;
                        if (!probe) begin m <= M_PWR; wait_cnt <= PWR_CLKS; end
                        else start_tx(T_PROBE);
                    end
                    T_INIT:  begin st_init <= 1'b1; page <= 0; start_tx(T_PCMD); end
                    T_PCMD:  start_tx(T_PDATA);
                    T_PDATA: begin
                        if (page == 3'd7) begin
                            st_ok <= 1'b1; st_frames <= st_frames + 1;
                            page <= 0;
                            if (!shown) begin shown <= 1'b1; start_tx(T_ON); end
                            else if (probe) start_tx(T_PROBE);
                            else start_tx(T_PCMD);
                        end else begin page <= page + 1; start_tx(T_PCMD); end
                    end
                    default: start_tx(probe ? T_PROBE : T_PCMD);   // T_ON
                endcase
            end
            default: ;
            endcase
        end else if (ph == P_WAIT && !busy && !go) begin
            ph <= P_BYTES; issue(2'd1, byte_at(t, n));
        end
        endcase
    end
endmodule
