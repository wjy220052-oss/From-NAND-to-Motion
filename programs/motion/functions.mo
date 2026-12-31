// Example 4: functions, parameters (by value), return values and recursion.
// EXPECT-SCREEN 0: FACT(7)=5040
// EXPECT-SCREEN 1: FIB(15)=610
// EXPECT-SCREEN 2: POW(3,9)=19683
// EXPECT-SCREEN 3: X STILL 5
// EXPECT-SCREEN 4: MAX3=42
// EXPECT-SEG: 0x0262
fn fact(n: int) -> int {
    if (n <= 1) {
        return 1;
    }
    return n * fact(n - 1);
}

fn fib(n: int) -> int {
    if (n < 2) {
        return n;
    }
    return fib(n - 1) + fib(n - 2);
}

fn pow(b: int, e: int) -> int {
    var r = 1;
    while (e > 0) {
        r = r * b;
        e = e - 1;
    }
    return r;
}

fn change(x: int) -> int {
    x = x + 100;               // changes only the local copy
    return x;
}

fn max(a: int, b: int) -> int {
    if (a > b) {
        return a;
    }
    return b;
}

fn main() {
    Out.clear();
    println("FACT(7)=", fact(7));
    var f = fib(15);
    println("FIB(15)=", f);
    println("POW(3,9)=", pow(3, 9));
    var x = 5;
    change(x);
    println("X STILL ", x);
    println("MAX3=", max(max(17, 42), 9));
    Board.setSeg(f);
}
