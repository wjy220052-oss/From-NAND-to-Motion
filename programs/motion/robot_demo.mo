// Example 8 / V1.1 FINAL DEMO: the full motion program in Motion Language.
// Same sequence as the V1.0 Jack RobotDemo (programs/jack/RobotDemo/Main.jack), kept for comparison.
// Angles in 0.1 degree (900 = 90.0 deg, CCW positive), times in ms.
// Straight moves are open loop and must stay <= 1500 ms (ESP limit: 2 s continuous motion).
// One BOOT long-press on the robot authorises the whole sequence (30 s session).
const TURN_SPEED = 160;     // = ESP limit; the duty that turned the car on the floor (E-20261225-01)
const STRAIGHT_SPEED = 160;
const LEAD = 0;
const CRUISE = 120;         // constant duty after the kick-off with TURN_SPEED (provisional, final value from floor_cal)
const PREDICT = 130;        // ms, provisional: equivalent coasting time, final value from floor_cal (cal3)
const TRIM = 1;             // fine correction from standstill: 1 both wheels, 2 right wheel only, 0 off (provisional, floor_cal decides)
const ANGLE = 900;          // edit this (e.g. 450) and rebuild to change the demo
const PAUSE = 1000;
const STRAIGHT = 800;

fn main() {
    Move.setTurnSpeed(TURN_SPEED);
    Move.setStraightSpeed(STRAIGHT_SPEED);
    Move.setLead(LEAD);
    Move.setCruise(CRUISE);
    Move.setPredict(PREDICT);
    Move.setTrim(TRIM);
    Move.start();
    Move.turnExact(ANGLE);
    Move.pause(PAUSE);
    Move.turnExact(0);
    Move.pause(PAUSE);
    Move.turnExact(-ANGLE);
    Move.pause(PAUSE);
    Move.turnExact(0);
    Move.pause(PAUSE);
    Move.forward(STRAIGHT);
    Move.pause(STRAIGHT);
    Move.backward(STRAIGHT);
    Move.finish();
}
