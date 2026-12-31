// Example 2: variables, globals, constants and block scope.
// EXPECT-SCREEN 0: GLOBAL 100 LIMIT 3
// EXPECT-SCREEN 1: INNER 1 2 3
// EXPECT-SCREEN 2: AFTER 6 COUNTER 103
// EXPECT-SCREEN 3: DONE TRUE
// EXPECT-SEG: 0x0067
const LIMIT = 3;
const START = LIMIT * 33 + 1;      // constant expressions are evaluated by the compiler
var counter = START;               // module variable (VM static), private to this module

fn bump() -> int {
    counter = counter + 1;
    return counter;
}

fn main() {
    Out.clear();
    println("GLOBAL ", counter, " LIMIT ", LIMIT);
    var sum = 0;
    var i = 1;
    print("INNER");
    while (i <= LIMIT) {
        var sq = i;                // visible only inside this loop body
        print(" ", sq);
        sum = sum + sq;
        i = i + 1;
        bump();
    }
    println();
    println("AFTER ", sum, " COUNTER ", counter);
    var ok = sum == 6 and counter == 103;
    println("DONE ", ok);
    Board.setSeg(counter);
}
