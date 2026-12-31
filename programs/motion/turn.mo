// Example 7: closed-loop turn using BMI160 feedback. The Hack program compares the
// measured yaw with the target every 20 ms and decides when to stop (std/Move.mo).
// Change TARGET / SPEED / LEAD, rebuild, and the robot turns differently.
const TARGET = 900;         // 0.1 degree, CCW positive (900 = 90.0 deg)
const SPEED = 120;          // motor duty for turning
const LEAD = 80;            // stop 8.0 deg early to allow for coasting (tune from H06 data)

fn main() {
    Move.setTurnSpeed(SPEED);
    Move.setLead(LEAD);
    Move.start();           // waits for the sensor, then one BOOT long-press authorises
    Move.turnTo(TARGET);
    Move.finish();
}
