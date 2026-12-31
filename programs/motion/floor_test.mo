// Floor acceptance test: one closed-loop turn; angle, direction and speed come from the switches, so ONE
// bitstream serves every 30/45/90 degree run. Press S4 after changing a switch, then BOOT on the robot.
//   SW[3:0]  target in steps of 15 deg (2 = 30, 3 = 45, 6 = 90; 0 = 30)
//   SW[4]    0 = counter-clockwise (left), 1 = clockwise (right)
//   SW[7:5]  motor duty 90 + 10 * n  (000 = 90 ... 111 = 160 = the ESP limit)
const LEAD = 0;             // 0.1 degree; 0 while measuring the overshoot, then set from the data
const STEP = 150;           // 15.0 degrees

fn main() {
    var sw = Board.switches();
    var n = sw & 15;
    if (n == 0) {
        n = 2;
    }
    var target = n * STEP;
    if ((sw & 16) > 0) {
        target = -target;
    }
    var speed = 90;
    if ((sw & 32) > 0) {
        speed = speed + 10;
    }
    if ((sw & 64) > 0) {
        speed = speed + 20;
    }
    if ((sw & 128) > 0) {
        speed = speed + 40;
    }
    Move.setTurnSpeed(speed);
    Move.setLead(LEAD);
    Move.start();
    row0(speed);
    Move.turnTo(target);
    Move.finish();
}

// show the duty actually used, so that the video proves the test condition
fn row0(speed: int) {
    Out.at(0, 0);
    print("FLOOR TEST DUTY ");
    Out.num(speed);
    print("  ");
}
