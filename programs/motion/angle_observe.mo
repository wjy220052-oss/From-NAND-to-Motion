// Example 6: read the BMI160 yaw while the robot is turned BY HAND and show it.
// No motion: this program only ever sends STOP frames (never ARM or DRIVE).
// OLED: link state, yaw (or STALE), yaw rate, sample counter, frames received.
// 7-segment (right): yaw in 0.1 degree (hex). LED0 = link fresh, LED1 = IMU valid + calibrated.
fn main() {
    Out.clear();
    println("ANGLE OBSERVE (HAND)");
    println("NO MOTOR COMMANDS");
    var tShow = Board.millis();
    var tStop = Board.millis();
    while (true) {
        if (Board.millis() - tStop >= 100) {       // keep the ESP in a safe, stopped state
            tStop = Board.millis();
            Robot.stop();
        }
        Robot.refresh();
        var leds = 0;
        if (Robot.fresh()) {
            leds = leds | 1;
        }
        if (Robot.ready()) {
            leds = leds | 2;
        }
        Board.setLed(leds);
        Board.setSeg(Robot.yaw());
        if (Board.millis() - tShow >= 100) {
            tShow = Board.millis();
            Out.at(3, 0);
            if (Robot.fresh()) {
                print("LINK OK  AGE ", Robot.age(), "     ");
                Out.at(4, 0);
                print("YAW ");
                Out.dec1(Robot.yaw());
                print(" DEG      ");
                Out.at(5, 0);
                print("GZ  ");
                Out.dec1(Robot.gz());
                print(" DEG/S    ");
            } else {
                print("LINK STALE AGE ", Robot.age(), "  ");
                Out.at(4, 0);
                print("YAW STALE           ");
                Out.at(5, 0);
                print("GZ  STALE           ");
            }
            Out.at(6, 0);
            if (Robot.ready()) {
                print("IMU OK   ");
            } else {
                print("IMU WAIT ");
            }
            print("SAMPLE ", Robot.sample(), "   ");
            Out.at(7, 0);
            print("RX ", Robot.rxOk(), " BAD ", Robot.rxBad(), "   ");
        }
    }
}
