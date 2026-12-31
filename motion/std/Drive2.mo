// Drive2: Drive.mo (which ran on the floor on 2026-12-26 and stays unchanged) with two differences: the OFF COURSE stop names the
// wheel that fell behind, "R?" or "L?", and reset() clears the learned wheel difference. Control law, limits and timing are identical. OFFLINE VERIFIED ONLY, never ran on the robot.
// Why: on the floor both wheels have failed at different times, and the old text did not tell which one (docs: engineering audit 2026-12-26).
// The distance is NOT measured (no wheel encoders): a leg is a time. Only the heading is a closed loop:
//   relay    duty 1 (no torque) for 120 ms closes the relay of the left wheel, so that both wheels start together
//   kick     160 for 100 ms, then the cruise duty
//   hold     every 20 ms: heading error, less the turn that the present rate makes in 125 ms, gives a small duty difference
//   side     slowly learned duty difference of the two wheels; kept for the next leg of the same run
// Safety: every period uses Move.period() (link, ESP fault, IMU, frozen samples), all limits of the ESP32 stay in force.

const TICK = 24581;         // ms counter
const OFF_COURSE = 8;       // stop reason of this module, shown as text; not one of the reasons in spec/robot_link.json

var side = 0;               // in 1/16 duty
var hold = true;
var swing = 0;              // largest heading error of the last leg (0.1 deg)

// forget what an earlier run learned. S4 restarts the CPU but does not clear the RAM, and motionc writes only initial values other than 0
fn reset() {
    side = 0;
    swing = 0;
}

fn setHold(on: bool) {
    hold = on;
}

fn maxSwing() -> int {
    return swing;
}

// n control periods with duty d on both wheels: 0 = stand still and keep the authorisation, 1 = no torque, relay closed
fn wait(n: int, d: int) {
    while (n > 0 and not Move.failed()) {
        Robot.forward(d);
        if (not Move.period()) {
            return;
        }
        n = n - 1;
    }
}

// forward for ms (at most 1500, ESP limit 2 s) along the absolute yaw h (0.1 deg) with this cruise duty
fn go(ms: int, h: int, cruise: int) {
    swing = 0;
    if (ms > 1500) {
        ms = 1500;
    }
    wait(6, 1);
    var t0 = peek(TICK);
    while (not Move.failed()) {
        var gone = peek(TICK) - t0;
        var err = h - Robot.yaw();              // > 0: must turn left
        var size = err;
        if (err < 0) {
            size = -err;
        }
        if (size > swing) {
            swing = size;
        }
        if (size > 300) {                       // a wheel is blocked or slips: 30 deg off course
            Move.fail(OFF_COURSE);
            Out.clearRow(7);
            print("STOP: OFF COURSE ");
            if (err > 0) {                      // the robot has turned right: the right wheel (M1) fell behind
                print("R?");
            } else {
                print("L?");
            }
            return;
        }
        var d = cruise;
        if (gone < 100) {
            d = 160;
        }
        var c = 0;
        if (hold) {
            side = clamp(side + clamp(err, 16), 320);
            c = clamp(part(err - part(Robot.gz(), 8), 4) + part(side, 16), 35);
        }
        Robot.drive(clamp(d + c, 160), clamp(d - c, 160));
        if (ms - gone <= 20) {
            Board.wait(ms - gone);
            Move.rest();
            return;
        }
        if (not Move.period()) {
            return;
        }
    }
}

fn clamp(v: int, most: int) -> int {
    if (v > most) {
        return most;
    }
    if (v < -most) {
        return -most;
    }
    return v;
}

// v / n rounded towards 0, |result| <= 99
fn part(v: int, n: int) -> int {
    if (v < 0) {
        return -Move.ratio(-v, n, 99);
    }
    return Move.ratio(v, n, 99);
}
