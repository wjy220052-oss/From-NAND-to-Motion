// Turn calibration (cal4): coarse turn as in cal3, then an optional fine correction from standstill. Press S4 after a switch change.
//   SW[1:0] 00 = L90 R90 L45 R45   01 = L45 R45 L45 R45   10 = one L90   11 = pulse probe (see probe())
//   SW[2]   1 = learn: correct the prediction time T after every turn from the coarse error
//   SW[4:3] fine correction: 00 = off (cal3 baseline)   01 = both wheels   10 = right wheel only
//   SW[6:5] duty after the kick-off with 160: 00 = 160   01 = 135   10 = 120   11 = 110
//   SW[7]   prediction time T: 0 = 140 ms, 1 = 110 ms      DIP2 = +15 ms   DIP3 = -20 ms (normally down)
//   DIP4    first correction pulse 20 ms longer (if the probe shows that short pulses do not move the robot)
// Every turn is relative to the yaw before it. Tolerance 3 % of the angle, but at least 2.0 deg.
// Result rows:  0  X switches, T at the start > T at the end     1  phase
//   2..5  target, coarse angle > final angle, pulses, how it ended (Move.trimEnd), time from start to the final measurement in s
//   6  B learned pulse base (ms), M largest motor time of a turn (ms), K kick-offs     7  END reason
var tUsed = 140;
var most = 0;

fn oneTurn(line: int, a: int, learn: bool) {
    if (Move.failed()) {
        return;
    }
    var y = Robot.yaw();
    var t0 = Board.millis();
    var size = a;
    var tol = 20;
    if (a < 0) {
        size = -a;
    }
    if (size == 900) {
        tol = 27;
    }
    Move.turn(y + a);
    Move.trim(y + a, tol, t0);
    var ms = Board.millis() - t0;
    if (Move.failed()) {
        return;
    }
    if (Move.motorTime() > most) {
        most = Move.motorTime();
    }
    var first = Move.coarseYaw() - y;
    Out.clearRow(line);
    if (a < 0) {
        print("R");
    } else {
        print("L");
    }
    if (size == 900) {
        print("90");
    } else {
        print("45");
    }
    Out.dec1(first);
    print(">");
    Out.dec1(Robot.yaw() - y);
    print(" ");
    Out.num(Move.pulses());
    Out.chr(Move.endMark());
    Out.num(Move.ratio(ms, 1000, 9));
    print(".");
    while (ms >= 1000) {
        ms = ms - 1000;
    }
    Out.num(Move.ratio(ms, 100, 9));
    if (learn) {
        // error in time: over / rate = over * 25 / q ms; the first turn corrects fully, the later ones by half (scatter)
        var over = first - a;
        if (a < 0) {
            over = -over;
        }
        var q = Move.rate4(Move.stopRate());
        if (q < 10) {
            return;
        }
        if (line > 2) {
            q = q + q;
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
}

// Pulses from standstill: B = both wheels to the left, S = right wheel only, to the right. Angle of each pulse in deg.
//   SW3 = 0: length 10 20 30 40 ms with duty 160      SW3 = 1: duty 100 120 140 160 for 60 ms
fn probe(duties: bool) {
    var line = 2;
    var ms = 10;
    var d = 160;
    if (duties) {
        ms = 60;
        d = 100;
    }
    while (line < 6) {
        Move.setPulseDuty(d);
        Out.clearRow(line);
        print("P");
        Out.num(ms);
        print(" D");
        Out.num(d);
        var y = Robot.yaw();
        Move.pulse(ms, true, false);
        if (not Move.stand()) {
            return;
        }
        print("B");
        Out.dec1(Robot.yaw() - y);
        y = Robot.yaw();
        Move.pulse(ms, false, true);
        if (not Move.stand()) {
            return;
        }
        print("S");
        Out.dec1(Robot.yaw() - y);
        if (duties) {
            d = d + 20;
        } else {
            ms = ms + 10;
        }
        line = line + 1;
    }
}

fn main() {
    var sw = Board.switches();
    if ((sw & 128) > 0) {
        tUsed = 110;
    }
    if ((sw & 1024) > 0) {
        tUsed = tUsed + 15;
    }
    if ((sw & 2048) > 0) {
        tUsed = tUsed - 20;
    }
    if ((sw & 4096) > 0) {
        Move.setPulseBase(20);
    }
    var t = tUsed;
    var pick = sw & 96;
    if (pick == 32) {
        Move.setCruise(135);
    } else if (pick == 64) {
        Move.setCruise(120);
    } else if (pick == 96) {
        Move.setCruise(110);
    }
    pick = sw & 24;
    if (pick == 8) {
        Move.setTrim(1);
    } else if (pick > 8) {
        Move.setTrim(2);
    }
    Move.setTurnSpeed(160);
    Move.setLead(0);
    Move.setPredict(t);
    Move.start();
    Move.setQuiet();
    var i = 2;
    while (i < 7) {
        Out.clearRow(i);
        i = i + 1;
    }
    pick = sw & 3;
    if (pick == 3) {
        probe((sw & 8) > 0);
    } else {
        var first = 900;
        if (pick == 1) {
            first = 450;
        }
        var learn = (sw & 4) > 0;
        oneTurn(2, first, learn);
        if (pick < 2) {
            oneTurn(3, -first, learn);
            oneTurn(4, 450, learn);
            oneTurn(5, -450, learn);
        }
    }
    Move.end();
    Out.clearRow(0);
    print("CAL4 X");
    Out.num(sw & 255);
    print(" T");
    Out.num(t);
    print(">");
    Out.num(tUsed);
    Out.clearRow(6);
    print("B");
    Out.num(Move.pulseBase());
    print(" M");
    Out.num(most);
    print(" K");
    Out.num(Move.kickCount());
}
