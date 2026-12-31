// Constant-folding experiment (tools/opt_compare.py): many constant sub-expressions.
// EXPECT-SCREEN 0: SECONDS/DAY 20864
// EXPECT-SCREEN 1: AREA 1256 SUM 5050
// EXPECT-SEG: 0x13BA
const R = 20;
const PI100 = 314;

fn main() {
    Out.clear();
    var secs = 24 * 60 * 60;                    // 86400 wraps to 20864 (16-bit)
    println("SECONDS/DAY ", secs);
    var area = PI100 * (R * R / 100);          // folded to 1256 (PI100 * R * R would overflow 16 bits)
    var sum = 0;
    var i = 1;
    while (i <= 10 * 10) {                      // loop bound folded to 100
        sum = sum + i * (2 - 1);                // (2 - 1) folded; i * 1 still calls Math.mul
        i = i + 1;
    }
    println("AREA ", area, " SUM ", sum);
    Board.setSeg(sum);
}
