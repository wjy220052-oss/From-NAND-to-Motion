// final_demo2 = final_demo.mo (the version that ran on the floor on 2026-12-26, unchanged) with three repairs. OFFLINE VERIFIED ONLY.
//   1 The switches are read when BOOT has authorised the run, not when S4 was pressed. Before, a change made between S4 and BOOT was
//     ignored without any notice and the previous program ran.
//   2 OFF COURSE names the wheel that fell behind (std/Drive2.mo). Row 1 of the display ends with "FD2".
//   3 Everything a run leaves behind is cleared at the start. S4 does not clear the RAM, so final_demo kept the target heading of the run before:
//     after a square (-360 deg) or a run stopped after a turn, S4 + BOOT ended at once with OFF COURSE and the robot did not move.
// Final demo: the robot drives the letter N of "From NAND to Motion"; the square is a second program on the same machine.
// Written in Motion Language, runs as machine code on the Hack CPU in the FPGA. One BOOT long-press authorises one run (30 s).
// Turns: cal4, setting X76 (kick 160, cruise 120, T learned from 140 ms, correction with both wheels), always to an ABSOLUTE heading, so
// that the error of one step is corrected by the next. Straight legs: a time, not a measured distance; only the heading is controlled.
//   SW[2:0]  000 = N   001 = square   010 = one straight leg   011 = right 135, left 135   100 = N with 90 + 45 instead of 135
//   SW[3]    0 = heading hold, 1 = off (same duty on both wheels)
//   SW[6:4]  length: 600 + 60 * n ms, diagonal of the N 1.41 times as long
//   SW[7]    straight duty 0 = 120, 1 = 135            all DIP switches down
// Press S4 before a new run; the switches count at the moment BOOT is released. Result rows:  step, F forward / L R turn, target heading > heading measured at rest, s until the next step,
//   turns: end mark and number of correction pulses (cal4), legs: ~ largest heading error on the way
const REC = 8192;           // records in free RAM, 8 words each: kind, target, heading, ms, mark, pulses or swing
const CURSOR = 0x6020;      // OLED: row * 32 + column
const RIGHT = -1;
const LEFT = 1;

var steps = 0;
var turns = 0;
var heading = 0;            // where the robot should point (0.1 deg, absolute)
var tUsed = 140;            // stopping time T of the coarse turn
var leg = 600;              // ms of a side
var diagonal = 848;         // ms of the slanted line of the N
var duty = 120;

// ---------------------------------------------------------------- the programs
fn letterN() {
    forward(leg);
    turn(RIGHT, 1350);
    forward(diagonal);
    turn(LEFT, 1350);
    forward(leg);
}

fn square() {
    var i = 0;
    while (i < 4) {
        forward(leg);
        turn(RIGHT, 900);
        i = i + 1;
    }
}

fn letterNsafe() {
    forward(leg);
    turn(RIGHT, 900);
    turn(RIGHT, 450);
    forward(diagonal);
    turn(LEFT, 900);
    turn(LEFT, 450);
    forward(leg);
}

// ---------------------------------------------------------------- one step each
fn forward(ms: int) {
    var t0 = Board.millis();
    Drive2.go(ms, heading, duty);
    Drive2.wait(25, 0);               // roll out before the next turn
    record('F', t0, '~', Drive2.maxSwing());
}

fn turn(dir: int, angle: int) {
    if (Move.failed()) {
        return;
    }
    var t0 = Board.millis();
    var tol = 27;
    var kind = 'L';
    if (angle == 450) {
        tol = 20;
    }
    if (dir < 0) {
        angle = -angle;
        kind = 'R';
    }
    heading = heading + angle;
    Move.turn(heading);
    Move.trim(heading, tol, t0);
    record(kind, t0, Move.endMark(), Move.pulses());
    if (not Move.failed()) {
        learn(Move.coarseYaw() - heading, dir);
    }
}

// cal4: correct T by the coarse error, the first turn fully, the later ones by half
fn learn(over: int, dir: int) {
    var q = Move.rate4(Move.stopRate());
    if (q < 10) {
        return;
    }
    turns = turns + 1;
    if (turns > 1) {
        q = q + q;
    }
    if (dir < 0) {
        over = -over;
    }
    if (over < 0) {
        tUsed = tUsed - Move.ratio(Move.mul8(-over, 25), q, 60);
    } else {
        tUsed = tUsed + Move.ratio(Move.mul8(over, 25), q, 60);
    }
    if (tUsed < 40) {
        tUsed = 40;
    } else if (tUsed > 190) {
        tUsed = 190;
    }
    Move.setPredict(tUsed);
}

// ---------------------------------------------------------------- results
fn record(kind: int, t0: int, mark: int, extra: int) {
    if (Move.failed()) {
        return;
    }
    var p = at(steps);
    poke(p, kind);
    poke(p + 1, heading);
    poke(p + 2, Robot.yaw());
    poke(p + 3, Board.millis() - t0);
    poke(p + 4, mark);
    poke(p + 5, extra);
    if (steps == 5) {
        page(5);                    // second page: clear the rows of the first
    }
    steps = steps + 1;
    row(steps - 1);
}

fn at(i: int) -> int {
    i = i + i;
    i = i + i;
    return REC + i + i;
}

fn tenths(v: int) {
    var whole = Move.ratio(v, 10, 99);
    Out.num(whole);
    while (v >= 10) {
        v = v - 10;
    }
    print(".");
    Out.num(v);
}

fn row(i: int) {
    var p = at(i);
    var line = i + 2;
    if (i > 4) {
        line = i - 3;
    }
    Out.clearRow(line);
    Out.num(i + 1);
    Out.chr(peek(p));
    var t = peek(p + 1);
    if (t < 0) {
        print("-");
        t = -t;
    } else {
        print("+");
    }
    Out.num(Move.ratio(t, 10, 999));
    print(">");
    Out.dec1(peek(p + 2));
    print(" ");
    tenths(Move.ratio(peek(p + 3), 100, 99));
    Out.chr(peek(p + 4));
    if (peek(p) == 'F') {
        tenths(peek(p + 5));
    } else {
        Out.num(peek(p + 5));
    }
}

fn page(first: int) {
    var i = 2;
    while (i < 7) {
        Out.clearRow(i);
        i = i + 1;
    }
    i = first;
    while (i < steps and i < first + 5) {
        row(i);
        i = i + 1;
    }
}

fn header(pick: int, on: bool) {
    Out.clearRow(0);
    if (pick == 0) {
        print("N");
    } else if (pick == 1) {
        print("Q");
    } else if (pick == 2) {
        print("S");
    } else if (pick == 3) {
        print("V");
    } else {
        print("M");
    }
    if (on) {
        print("+D");
    } else {
        print("-D");
    }
    Out.num(duty);
    print(" ");
    Out.num(leg);
    print("/");
    Out.num(diagonal);
    print(" T");
    Out.num(tUsed);
    if (Move.stopReason() < 2) {    // running or complete; a fault text needs the whole row
        poke(CURSOR, 49);           // row 1, column 17: version mark
        print("FD2");
    }
}

fn noProgram() {
    Out.clear();
    print("NO PROGRAM: SW2-0");
}

fn clearRun() {
    steps = 0;
    turns = 0;
    heading = 0;
    Drive2.reset();
    Move.setPulseBase(0);
}

fn main() {
    clearRun();
    if ((Board.switches() & 7) > 4) {
        noProgram();
        return;
    }
    Move.setTurnSpeed(160);
    Move.setLead(0);
    Move.setPredict(tUsed);
    Move.setTrim(1);
    Move.setCruise(120);
    Move.start();
    var sw = Board.switches();      // now: what the operator sees on the board is what runs
    var pick = sw & 7;
    var on = (sw & 8) == 0;
    if (pick > 4) {
        Robot.stop();               // disarms; the motors have not been switched on yet
        Robot.stop();
        noProgram();
        return;
    }
    var k = sw & 112;
    while (k > 0) {
        k = k - 16;
        leg = leg + 60;
        diagonal = diagonal + 85;
    }
    if ((sw & 128) > 0) {
        duty = 135;
    }
    Drive2.setHold(on);
    Move.setQuiet();
    page(0);
    header(pick, on);
    Drive2.wait(75, 0);             // the hand leaves the picture
    if (pick == 0) {
        letterN();
    } else if (pick == 1) {
        square();
    } else if (pick == 2) {
        forward(leg);
    } else if (pick == 3) {
        turn(RIGHT, 1350);
        turn(LEFT, 1350);
    } else {
        letterNsafe();
    }
    Move.end();
    header(pick, on);
    while (steps > 5) {             // two pages in turn (one photo each); the robot is disarmed
        page(0);
        Board.wait(5000);
        page(5);
        Board.wait(5000);
    }
}
