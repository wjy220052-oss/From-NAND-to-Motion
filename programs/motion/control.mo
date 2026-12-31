// Example 3: conditions and loops (if / else if / else, while, break, continue).
// EXPECT-SCREEN 0: PRIMES 2 3 5 7 11 13
// EXPECT-SCREEN 1: GCD(1071,462)=21
// EXPECT-SCREEN 2: EVEN SUM 0..20=110
// EXPECT-SCREEN 3: SIGN -5:N 0:Z 9:P
// EXPECT-SEG: 0x0015
fn isPrime(n: int) -> bool {
    if (n < 2) {
        return false;
    }
    var d = 2;
    while (d * d <= n) {
        if (n % d == 0) {
            return false;
        }
        d = d + 1;
    }
    return true;
}

fn gcd(a: int, b: int) -> int {
    while (b != 0) {
        var t = a % b;
        a = b;
        b = t;
    }
    return a;
}

fn sign(x: int) {
    print(" ", x, ":");
    if (x < 0) {
        print("N");
    } else if (x == 0) {
        print("Z");
    } else {
        print("P");
    }
}

fn main() {
    Out.clear();
    print("PRIMES");
    var n = 0;
    var found = 0;
    while (true) {
        n = n + 1;
        if (not isPrime(n)) {
            continue;
        }
        print(" ", n);
        found = found + 1;
        if (found == 6) {
            break;
        }
    }
    println();
    var g = gcd(1071, 462);
    println("GCD(1071,462)=", g);
    var s = 0;
    var k = 0;
    while (k <= 20) {
        if (k % 2 == 0) {
            s = s + k;
        }
        k = k + 1;
    }
    println("EVEN SUM 0..20=", s);
    print("SIGN");
    sign(-5);
    sign(0);
    sign(9);
    Board.setSeg(g);
}
