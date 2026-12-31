// Example 1: basic arithmetic with the 16-bit semantics of Motion Language.
// EXPECT-SCREEN 0: 7+5=12 7-5=2 7*5=35
// EXPECT-SCREEN 1: 37/5=7 37%5=2
// EXPECT-SCREEN 2: -37/5=-7 -37%5=-2
// EXPECT-SCREEN 3: 32767+1=-32768
// EXPECT-SCREEN 4: 200*200=-25536
// EXPECT-SCREEN 5: 9/0=0 9%0=9
// EXPECT-SCREEN 6: 0X0F0F&0X00FF=15
// EXPECT-SEG: 0x0023
fn main() {
    var a = 7;
    var b = 5;
    Out.clear();
    println(a, "+", b, "=", a + b, " ", a, "-", b, "=", a - b, " ", a, "*", b, "=", a * b);
    var x = 37;
    println(x, "/", b, "=", x / b, " ", x, "%", b, "=", x % b);
    x = -x;
    println(x, "/", b, "=", x / b, " ", x, "%", b, "=", x % b);
    var big = 32767;
    println(big, "+1=", big + 1);
    var h = 200;
    println(h, "*", h, "=", h * h);
    var z = 0;
    println("9/0=", 9 / z, " 9%0=", 9 % z);
    println("0X0F0F&0X00FF=", 0x0F0F & 0x00FF);
    Board.setSeg(a * b);
}
