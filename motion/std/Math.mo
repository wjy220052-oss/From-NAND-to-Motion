// Math: 16-bit integer multiply / divide / remainder for Motion Language.
// The Hack CPU has no multiply or divide instruction; the compiler turns
//   a * b  -> Math.mul(a, b)     a / b -> Math.div(a, b)     a % b -> Math.mod(a, b)
// Semantics (docs/MOTION_LANGUAGE.md section 4):
//   all results wrap modulo 65536 (two's complement), e.g. 200 * 200 = -25536
//   division truncates toward zero; x / 0 = 0; x % 0 = x; -32768 / -1 = -32768
//   x % y = x - (x / y) * y   (the remainder has the sign of x)
// Written for this project in Motion Language (no third-party code).

var rem = 0;        // remainder left by divu()

// shift-and-add: one pass over the 16 bits of b
fn mul(a: int, b: int) -> int {
    var r = 0;
    var bit = 1;
    var i = 0;
    while (i < 16) {
        if (b & bit != 0) {
            r = r + a;
        }
        a = a + a;
        bit = bit + bit;
        i = i + 1;
    }
    return r;
}

// 0 <= x, 0 < y  ->  x / y, and the remainder in 'rem'
fn divu(x: int, y: int) -> int {
    if (y > x) {
        rem = x;
        return 0;
    }
    if (y >= 16384) {           // 2*y would overflow; here x < 2*y so the quotient is 1
        rem = x - y;
        return 1;
    }
    var q = divu(x, y + y);     // x = q*(2y) + rem, 0 <= rem < 2y
    q = q + q;
    if (rem >= y) {
        rem = rem - y;
        q = q + 1;
    }
    return q;
}

fn abs(x: int) -> int {
    if (x < 0) {
        return -x;              // abs(-32768) = -32768 (wraps)
    }
    return x;
}

fn div(a: int, b: int) -> int {
    if (b == 0) {
        return 0;
    }
    if (b == -32768) {
        if (a == -32768) {
            return 1;
        }
        return 0;
    }
    if (a == -32768) {
        if (b == 1) {
            return a;
        }
        if (b == -1) {
            return a;           // +32768 does not fit: wraps to -32768
        }
        // a = a2 - |b| with a2 = a + |b| (fits); trunc((a2 - |b|) / b) = trunc(a2 / b) -/+ 1
        if (b > 0) {
            return div(a + b, b) - 1;
        }
        return div(a - b, b) + 1;
    }
    var q = divu(abs(a), abs(b));
    if ((a < 0) != (b < 0)) {
        return -q;
    }
    return q;
}

fn mod(a: int, b: int) -> int {
    if (b == 0) {
        return a;
    }
    return a - mul(div(a, b), b);
}
