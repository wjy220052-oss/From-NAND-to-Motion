// Example 5: Hello World on the FPGA-driven OLED (and a value on the 7-segment display).
// EXPECT-SCREEN 0: HELLO, WORLD!
// EXPECT-SCREEN 1: FROM NAND TO MOTION
// EXPECT-SCREEN 2: 6 * 7 = 42
// EXPECT-SEG: 0x0042
fn main() {
    Out.clear();
    println("HELLO, WORLD!");
    println("FROM NAND TO MOTION");
    println("6 * 7 = ", 6 * 7);
    Board.setSeg(0x0042);
}
