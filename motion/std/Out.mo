// Out: text output on the OLED display driven directly by the FPGA (spec/oled_mmio.json).
// The display shows 8 rows x 21 columns of 5x7 characters. Writes never wait:
// the display controller refreshes the screen from its own character buffer.
// print(...) / println(...) in any Motion program use these functions.

const POS = 0x6020;         // write row*32 + col
const CHR = 0x6021;         // write one character at the cursor (10 = new line)
const CLEAR = 0x6022;       // write anything: blank screen, cursor to row 0 col 0
const ROWCLR = 0x6023;      // write row: blank that row, cursor to its start

fn at(row: int, col: int) {
    var p = row + row;      // row * 32 without a multiply
    p = p + p;
    p = p + p;
    p = p + p;
    p = p + p;
    poke(POS, p + col);
}

fn clear() {
    poke(CLEAR, 1);
}

fn clearRow(row: int) {
    poke(ROWCLR, row);
}

fn chr(c: int) {
    poke(CHR, c);
}

// decimal integer, no padding; repeated subtraction (no division needed)
fn num(n: int) {
    if (n == -32768) {
        print("-32768");
        return;
    }
    if (n < 0) {
        chr('-');
        n = -n;
    }
    var started = false;
    var p = 10000;
    while (p > 1) {
        var d = 0;
        while (n >= p) {
            n = n - p;
            d = d + 1;
        }
        if (d > 0 or started) {
            chr('0' + d);
            started = true;
        }
        if (p == 10000) {
            p = 1000;
        } else if (p == 1000) {
            p = 100;
        } else if (p == 100) {
            p = 10;
        } else {
            p = 1;
        }
    }
    chr('0' + n);
}

fn truth(b: bool) {
    if (b) {
        print("TRUE");
    } else {
        print("FALSE");
    }
}

// value in tenths, e.g. 905 -> "+90.5", -3 -> "-0.3"
fn dec1(v: int) {
    if (v < 0) {
        chr('-');
        if (v == -32768) {
            print("3276.8");
            return;
        }
        v = -v;
    } else {
        chr('+');
    }
    var whole = 0;
    while (v >= 10) {
        v = v - 10;
        whole = whole + 1;
    }
    num(whole);
    chr('.');
    chr('0' + v);
}

// n spaces (used to overwrite old, longer text without clearing the row)
fn spaces(n: int) {
    while (n > 0) {
        chr(' ');
        n = n - 1;
    }
}
