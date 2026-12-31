// Move: closed-loop robot moves written in Motion Language. Every decision is made
// here, as Hack machine code on the FPGA CPU (port of the V1.0 Jack lib/Motion.jack,
// same safety rules, plus the OLED status monitor):
//   start()           wait for a usable sensor, one ARM (one BOOT long-press on the robot), ZERO
//   turnTo(a)         closed-loop turn to absolute yaw a (0.1 deg); direction fixed at the start,
//                     finished when the target (minus lead) is reached or crossed
//   pause(ms)         stand still, keep the authorisation (DRIVE 0/0 refreshes the lease)
//   forward(ms) / backward(ms)   straight, open loop (no wheel encoders)
//   Stopping a turn: the robot coasts for a time T that is nearly independent of angle and speed, so the motors are switched off when
//   yaw + rate * T reaches the target. T is measured (no fixed angle is subtracted). A small duty after the stop was tried on the
//   floor on 2026-12-25 and did not shorten the way (D78): it is not a brake and is no longer used. No reverse braking.
//   Fine correction: trim() waits until the robot stands still, measures, and corrects the rest with single short pulses.
//   finish()          STOP (disarms), show the result
// Every 20 ms: link fresh, no ESP fault, IMU valid + calibrated, IMU sample counter advancing
// (100 ms), |yaw| <= 1000 deg. On any failure: STOP twice, remember the reason; every later
// call returns at once (no automatic restart). The ESP keeps its own independent limits.
//
// OLED monitor (rows 0..7). Values shown come from the link snapshot of the same period;
// when the link is not fresh the yaw row shows STALE instead of an old value.
//   0 title            1 phase           2 step / move     3 target
//   4 yaw (measured)   5 sensor/link     6 commands sent   7 stop reason / motor report

// Direct register access instead of Board./Out. calls in this file: every avoided call saves about 40 ROM words.
const TICK = 24581;         // ms counter
const SEG = 24579;
const LEDS = 24577;
const POS = 0x6020;         // OLED cursor: row * 32 + column
const ROWCLR = 0x6023;      // OLED: blank a row, cursor to its start

// The first four globals keep the V1.0 layout (simulation tools read Move.0..3).
var reason = 0;             // hack stop reason (spec "hack_stop_reasons"), 0 = running
var yawFinal = 0;
var nSent = 0;
var stepsDone = 0;
var turnSpeed = 120;
var straightSpeed = 90;
var lead = 80;              // stop this much (0.1 deg) before the target to allow for coasting
var predict = 0;            // T in ms: from the newest telemetry frame to the equivalent standstill; 0 = stop at the target
var cruise = 0;             // duty after the kick-off phase; 0 = turnSpeed all the time
var yaw0 = 0;               // measurements of the last turn: yaw at the start and rate (0.1 deg/s, turning direction positive)
var gzStop = 0;             // at the stop decision
var motorMs = 0;            // time with the motors commanded in this turn: coarse turn, relay lead time and pulses together
var trimMode = 0;           // fine correction: 0 off, 1 both wheels, 2 right wheel only (no relay, half the angle per ms)
var trimBase = 0;           // ms a pulse needs before the robot moves; learned from every pulse
var trimCount = 0;          // pulses in the last turn
var trimEnd = '-';          // how the last turn ended: '=' inside the tolerance, '-' correction off, 'N' too many pulses,
                            // 'O' oscillation, 'T' time or motor limit, 'S' does not stand still
var coarse = 0;             // yaw after the coarse turn, standing still
var tolerance = 27;
var pulseDuty = 160;             // duty of the pulses
var kicks = 0;              // how often the kick-off duty was needed since start()
var limit = 4000;           // ms per turn step (HACK_TIMEOUT)
var tLast = 0;
var lastSample = 0;
var tSample = 0;
var target = 0;
var showTick = 0;
var quiet = false;
var title = 0;              // 0 = Motion Language demo, other values reserved

fn setTurnSpeed(s: int) {
    turnSpeed = s;
}

fn setStraightSpeed(s: int) {
    straightSpeed = s;
}

fn setLead(l: int) {
    lead = l;
}

fn setPredict(ms: int) {
    predict = ms;               // 0..190
}

fn setCruise(duty: int) {
    cruise = duty;
}

fn startYaw() -> int {
    return yaw0;
}

fn stopRate() -> int {
    return gzStop;
}

fn kickCount() -> int {
    return kicks;
}

// a program that draws its own result rows keeps only rows 1 and 7 of the monitor
fn setQuiet() {
    quiet = true;
}

// a * b for b in 0..255 by shift and add (the Math library costs 2,700 ROM words)
fn mul8(a: int, b: int) -> int {
    var r = 0;
    var bit = 1;
    while (bit < 256) {
        if ((b & bit) > 0) {
            r = r + a;
        }
        a = a + a;
        bit = bit + bit;
    }
    return r;
}

// rate g (0.1 deg/s) in units of 4 deg/s, 0..140. One unit turns the robot by 0.1 deg in 25 ms: angle * 25 = rate4 * ms
fn rate4(g: int) -> int {
    var q = 0;
    while (g >= 400) {
        g = g - 400;
        q = q + 10;
    }
    while (g >= 40) {
        g = g - 40;
        q = q + 1;
    }
    if (q > 140) {
        return 140;
    }
    return q;
}

// ms until the motors must be switched off, 99 = not within this 20 ms period. left: angle to go (0.1 deg), g: rate towards it
fn msToStop(left: int, g: int) -> int {
    if (left <= 0) {
        return 0;
    }
    if (left > 1300) {
        return 99;                  // out of the 16-bit range below, and more than any stopping distance
    }
    var q = rate4(g);
    var t = Robot.age();            // the yaw is that old
    if (t > 40) {
        t = 40;
    }
    var need = mul8(left, 25);
    var way = mul8(q, predict + t);
    var k = 0;
    while (k < 20) {
        if (way >= need) {
            return k;
        }
        way = way + q;
        k = k + 1;
    }
    return 99;
}

fn failed() -> bool {
    return reason > 0;
}

fn stopReason() -> int {
    return reason;
}

// ---------------- monitor helpers
fn showPhase(p: int) {
    poke(ROWCLR, 1);
    print("PHASE ");
    if (p == 0) {
        print("WAIT SENSOR");
    } else if (p == 1) {
        print("WAIT BOOT AUTH");
    } else if (p == 2) {
        print("RUNNING");
    } else if (p == 3) {
        print("DONE");
    } else if (p == 5) {
        print("ESP FAULT ");
        Out.num(Robot.fault());
    } else {
        print("STOPPED: FAULT");
    }
}

fn reasonName(r: int) {
    if (r == Robot.REASON_TARGET_REACHED) {
        print("COMPLETE");
    } else if (r == Robot.REASON_LINK_STALE) {
        print("LINK STALE");
    } else if (r == Robot.REASON_SENSOR_INVALID) {
        print("SENSOR INVAL");
    } else if (r == Robot.REASON_ESP_FAULT) {
        print("ESP FAULT ");
        Out.num(Robot.fault());
    } else if (r == Robot.REASON_HACK_TIMEOUT) {
        print("HACK TIMEOUT");
    } else if (r == Robot.REASON_SAMPLE_FROZEN) {
        print("IMU FROZEN");
    } else {
        print("RUNNING");
    }
}

// sensor / link row: every value read from the current snapshot
fn showLink() {
    poke(POS, 160);
    if (not Robot.fresh()) {
        print("LINK STALE AGE ");
        Out.num(Robot.age());                     // up to 5 digits: 20 of 21 columns
        print(" ");
        poke(POS, 128);
        print("YAW  STALE");
        print("        ");     // never show an old yaw as live data
        return;
    }
    print("LINK OK IMU ");
    if (Robot.imuValid() and Robot.calibrated()) {
        print("OK");
        print("       ");                       // every variant fills the row (21 columns), so that nothing
    } else if (Robot.imuValid()) {                // of an older, longer text can stay behind
        print("CAL...");
        print("   ");
    } else {
        print("BAD");
        print("      ");
    }
    poke(POS, 128);
    print("YAW ");
    Out.dec1(Robot.yaw());
    print(" DEG");
    print("     ");
}

// at most every 100 ms (the screen refreshes on its own; this only limits CPU time)
fn show() {
    if (quiet) {
        return;
    }
    if (peek(TICK) - showTick < 100) {
        return;
    }
    showTick = peek(TICK);
    showLink();
    poke(POS, 192);
    print("CMDS ");
    Out.num(nSent);
    print("  ");
}

fn showStep(name: int) {
    poke(POS, 64);
    print("STEP ");
    Out.num(stepsDone + 1);
    if (name == 1) {
        print(" TURN");
        print("    ");
    } else if (name == 2) {
        print(" PAUSE");
        print("   ");
    } else if (name == 3) {
        print(" FORWARD ");
    } else {
        print(" BACKWARD");
    }
    poke(POS, 96);
    if (name == 1) {
        print("TGT ");
        Out.dec1(target);
        print(" DEG");
        print("    ");
    } else {
        print("TGT -");
        Out.spaces(13);
    }
}

// ---------------- one control period: wait for the 20 ms tick, snapshot, safety checks
fn period() -> bool {
    while (peek(TICK) - tLast < Robot.TELEMETRY_PERIOD_MS) {
    }
    tLast = peek(TICK);
    Robot.refresh();
    if (not Robot.fresh()) {
        fail(Robot.REASON_LINK_STALE);
        return false;
    }
    if (Robot.fault() > 0) {
        fail(Robot.REASON_ESP_FAULT);
        return false;
    }
    if (not Robot.ready()) {
        fail(Robot.REASON_SENSOR_INVALID);
        return false;
    }
    var s = Robot.sample();
    if (s == lastSample) {
        if (peek(TICK) - tSample >= Robot.SAMPLE_TIMEOUT_MS) {
            fail(Robot.REASON_SAMPLE_FROZEN);
            return false;
        }
    } else {
        lastSample = s;
        tSample = peek(TICK);
    }
    var y = Robot.yaw();
    poke(SEG, y);
    if (y > 10000 or y < -10000) {
        fail(Robot.REASON_SENSOR_INVALID);
        return false;
    }
    show();
    return true;
}

fn fail(r: int) {
    reason = r;
    Robot.stop();
    Robot.stop();
    nSent = nSent + 2;
    showPhase(4);
    poke(ROWCLR, 7);
    print("STOP: ");
    reasonName(r);
    if (not quiet) {
        showLink();
    }
}

// ---------------- waiting for the robot (nothing here can move it)
// The ESP keeps a fault latched until a CLEAR_FAULT arrives AFTER a local BOOT long-press. A rejected calibration (robot moved
// during the first 2 s) is such a fault: without CLEAR_FAULT both sides would wait for each other for ever.
var gzMin = 0;
var gzMax = 0;
var stillFrom = 0;

fn stillReset() {
    gzMin = Robot.gz();
    gzMax = gzMin;
    stillFrom = peek(TICK);
}

// one second without movement: gyro spread at most 2.0 deg/s
fn still() -> bool {
    var g = Robot.gz();
    if (g < gzMin) {
        gzMin = g;
    }
    if (g > gzMax) {
        gzMax = g;
    }
    if (gzMax - gzMin > 20) {
        stillReset();
    }
    return peek(TICK) - stillFrom >= 1000;
}

// motor driver and protocol faults are not cleared from here: they need a power cycle and a look at the robot
fn clearable(f: int) -> bool {
    return f > 0 and not (f == 4) and not (f == 7);
}

fn showFault(f: int) {
    if (peek(TICK) - showTick < 100) {
        return;
    }
    showTick = peek(TICK);
    showPhase(5);
    poke(POS, 128);
    print("GZ  ");
    Out.dec1(Robot.gz());                         // raw rate: shows whether the robot is really still
    print(" DEG/S");
    print("    ");
    poke(POS, 160);
    if (f == 3) {
        print("CAL REJECTED: MOVED? ");
    } else {
        Out.spaces(21);           // the number in row 1 says which one (spec "faults")
    }
    poke(POS, 224);
    if (clearable(f)) {
        print("BOOT = CLEAR");
        print("         ");
    } else {
        print("POWER CYCLE");
        Out.spaces(10);
    }
}

fn start() {
    reason = 0;
    kicks = 0;
    poke(LEDS, 0);
    Out.clear();
    poke(POS, 0);
    if (title == 0) {
        print("FTNM V1.1 MOTION");
    }
    var phase = 9;                                // 0 sensor, 1 BOOT, 5 ESP fault
    var disarmed = false;                         // the ESP must be seen disarmed first: a restart (S4) in the
                                                  // middle of an authorised run needs a new BOOT press
    Robot.refresh();
    stillReset();
    while (not (disarmed and Robot.fresh() and Robot.armed())) {
        var f = Robot.fault();
        if (Robot.fresh() and Robot.armed()) {    // left over from the program before the restart
            Robot.stop();
            Board.wait(100);
        } else if (Robot.fresh() and f > 0) {
            if (not (phase == 5)) {
                phase = 5;
                stillReset();
            }
            poke(SEG, 0x0E00 + f);             // 0E0n: ESP fault n, BOOT clears it (motors stay disarmed)
            showFault(f);
            if (still() and clearable(f)) {       // refused by the ESP unless BOOT was held for 1 s; sent only while
                Robot.clearFault();               // the robot is still, because fault 2/3 starts a new calibration
                nSent = nSent + 1;
                stillReset();
                Board.wait(100);
            }
        } else if (Robot.ready()) {
            disarmed = true;
            if (not (phase == 1)) {
                phase = 1;
                showPhase(1);
                poke(ROWCLR, 7);
                print("CPU HACK RUNNING");
                poke(SEG, 0x0A10);             // 0A10: waiting for the BOOT authorisation
            }
            Robot.arm();
            nSent = nSent + 1;
            Board.wait(200);
            Robot.refresh();
            showLink();
        } else {
            if (not (phase == 0)) {
                phase = 0;
                showPhase(0);
                poke(ROWCLR, 7);
                print("KEEP ROBOT STILL");
                poke(SEG, 0x0A00);             // 0A00: waiting for the sensor
            }
            show();
        }
        Robot.refresh();
    }
    Robot.zero();
    nSent = nSent + 1;
    Board.wait(100);
    Robot.refresh();
    tLast = peek(TICK);
    tSample = tLast;
    lastSample = Robot.sample();
    showPhase(2);
    poke(ROWCLR, 7);
}

fn turnTo(t: int) {
    if (reason > 0) {
        return;
    }
    target = t;
    showStep(1);
    turn(t);
}

// coarse turn, then the fine correction (setTrim, setTolerance)
fn turnExact(t: int) {
    var t0 = peek(TICK);
    turnTo(t);
    trim(t, tolerance, t0);
}

fn setTolerance(tol: int) {
    tolerance = tol;            // 0.1 deg, for turnTo
}

// the turn without screen output (absolute yaw t, 0.1 deg)
fn turn(t: int) {
    if (reason > 0) {
        return;
    }
    var t0 = peek(TICK);
    yaw0 = Robot.yaw();
    gzStop = 0;
    var ccw = t - yaw0 >= 0;
    var last = 0;
    var slow = false;                   // false: kick-off with turnSpeed, true: constant cruise duty
    kicks = kicks + 1;
    while (true) {
        if (not period()) {
            return;
        }
        if (peek(TICK) - t0 > limit) {
            fail(Robot.REASON_HACK_TIMEOUT);
            return;
        }
        var left = t - Robot.yaw();
        var g = Robot.gz();
        if (not ccw) {
            left = -left;
            g = -g;
        }
        left = left - lead;
        var wait = 99;
        if (predict == 0) {
            if (left <= 0) {
                wait = 0;
            }
        } else {
            var up = g - last;          // still accelerating: count the gain of one telemetry period (delay of the chain)
            if (up < 0) {
                up = 0;
            } else if (up > 1000) {
                up = 1000;
            }
            last = g;
            wait = msToStop(left, g + up);
        }
        if (wait < 99) {
            Board.wait(wait);           // at most 19 ms, exact to 1 ms instead of one 20 ms period
            gzStop = g;
            motorMs = peek(TICK) - t0;
            rest();
            return;
        }
        // after both motors have started (relay of M2: 100 ms) and the robot turns: one constant lower duty, so that the rate at
        // the stop is smaller and steady. Kick again if the robot nearly stops.
        if (slow) {
            if (g < 400) {
                slow = false;
                kicks = kicks + 1;
            }
        } else if (cruise > 0 and g > 1000 and peek(TICK) - t0 > 140) {
            slow = true;
        }
        var d = turnSpeed;
        if (slow) {
            d = cruise;
        }
        if (not ccw) {
            d = -d;
        }
        Robot.turn(d);
        nSent = nSent + 1;
    }
}

// ---------------- standing still, short pulses, fine correction
// The gyro is the only sensor: "still" = |rate| <= 1.5 deg/s in 10 periods in a row and at least 300 ms with the motors off. That is
// longer than the direction pause (100 ms) of the ESP, so a pulse in the other direction never meets a turning wheel.
fn stand() -> bool {
    var t0 = peek(TICK);
    var quietFor = 0;
    while (quietFor < 10 or peek(TICK) - t0 < 300) {
        if (peek(TICK) - t0 > 1500) {
            return false;
        }
        Robot.forward(0);
        nSent = nSent + 1;
        if (not period()) {
            return false;
        }
        var g = Robot.gz();
        quietFor = quietFor + 1;
        if (g > 15 or g < -15) {
            quietFor = 0;
        }
    }
    return true;
}

// one pulse from standstill. Both wheels: duty 1 (4 us per ms, below the wake-up time of the drivers, no torque) for 120 ms closes the
// relay of the left wheel first, otherwise the right wheel would start 100 ms earlier.
fn pulse(ms: int, ccw: bool, one: bool) {
    var sign = 1;
    var d = pulseDuty;
    if (not ccw) {
        sign = -1;
        d = -d;
    }
    motorMs = motorMs + ms;
    if (one) {
        Robot.drive(d, 0);
    } else {
        var i = 0;
        while (i < 6) {
            Robot.turn(sign);
            if (not period()) {
                return;
            }
            i = i + 1;
        }
        motorMs = motorMs + 120;
        Robot.turn(d);
    }
    Board.wait(ms);
    Robot.forward(0);
    nSent = nSent + 8;
}

// a / b, at most cap
fn ratio(a: int, b: int, cap: int) -> int {
    var n = 0;
    while (a >= b and n < cap) {
        a = a - b;
        n = n + 1;
    }
    return n;
}

fn setPulseDuty(d: int) {
    pulseDuty = d;              // at most 160 (ESP limit)
}

fn motorTime() -> int {
    return motorMs;
}

fn coarseYaw() -> int {
    return coarse;
}

fn pulses() -> int {
    return trimCount;
}

fn endMark() -> int {
    return trimEnd;
}

fn pulseBase() -> int {
    return trimBase;
}

fn setPulseBase(ms: int) {
    trimBase = ms;
}

fn setTrim(mode: int) {
    trimMode = mode;
}

// after a coarse turn to t: still -> measure -> pulse -> still -> measure ... Result in trimEnd; faults end up in reason as always.
// Limits per turn: 5 pulses, 1.9 s of motor time including the coarse turn (the ESP allows 2 s in one go), 5 s, 2 changes of direction.
fn trim(t: int, tol: int, t0: int) {
    var flips = 0;
    var wasLeft = false;
    var lastErr = 0;
    var lastYaw = 0;
    var slope = 6;                          // 0.1 deg per ms of pulse (model value, corrected through trimBase)
    if (trimMode == 2) {
        slope = 3;
    }
    trimCount = 0;
    while (true) {
        trimEnd = 'S';
        if (reason > 0 or not stand()) {
            return;
        }
        var y = Robot.yaw();
        var err = t - y;
        var left = err > 0;
        if (not left) {
            err = -err;
        }
        if (trimCount == 0) {
            coarse = y;
        } else {
            var got = y - lastYaw;
            if (not wasLeft) {
                got = -got;
            }
            if (got < 5) {                  // did not move: longer next time
                trimBase = trimBase + 8;
            } else if (got > lastErr) {
                trimBase = trimBase - ratio(got - lastErr, slope + slope, 10);
            } else {
                trimBase = trimBase + ratio(lastErr - got, slope + slope, 10);
            }
            if (trimBase > 60) {
                trimBase = 60;
            } else if (trimBase < -20) {
                trimBase = -20;
            }
            if (not (left == wasLeft)) {
                flips = flips + 1;
            }
        }
        trimEnd = '=';
        if (err <= tol) {
            return;
        }
        trimEnd = '-';
        if (trimMode == 0) {
            return;
        }
        trimEnd = 'N';
        if (trimCount == 5) {
            return;
        }
        trimEnd = 'O';
        if (flips == 2) {
            return;
        }
        trimEnd = 'T';
        if (motorMs > 1690 or peek(TICK) - t0 > 4200) {
            return;
        }
        lastErr = err;
        lastYaw = y;
        wasLeft = left;
        var ms = trimBase + ratio(err, slope, 90);
        if (ms < 3) {
            ms = 3;
        } else if (ms > 90) {
            ms = 90;
        }
        if (ms > 60 and trimMode == 1) {
            ms = 60;
        }
        trimCount = trimCount + 1;
        pulse(ms, left, trimMode == 2);
    }
}

// timed step: duty d for ms milliseconds (pause: d = 0)
fn timed(d: int, ms: int, name: int) {
    if (reason > 0) {
        return;
    }
    showStep(name);
    var t0 = peek(TICK);
    while (peek(TICK) - t0 < ms) {
        if (not period()) {
            return;
        }
        Robot.forward(d);
        nSent = nSent + 1;
    }
    rest();
}

fn pause(ms: int) {
    timed(0, ms, 2);
}

fn forward(ms: int) {
    timed(straightSpeed, ms, 3);
}

fn backward(ms: int) {
    timed(-straightSpeed, ms, 4);
}

fn rest() {
    stepsDone = stepsDone + 1;
    var led = stepsDone;                        // * 256 by doubling: keeps the Math library out of the ROM
    var i = 0;
    while (i < 8) {
        led = led + led;
        i = i + 1;
    }
    poke(LEDS, led);
    Robot.forward(0);
    nSent = nSent + 1;
}

// end of a program that draws its own result rows: STOP (disarms), phase and reason only
fn end() {
    if (reason == 0) {
        reason = Robot.REASON_TARGET_REACHED;
        Robot.stop();
        Robot.stop();
        nSent = nSent + 2;
        showPhase(3);
        poke(ROWCLR, 7);
        print("END ");
        reasonName(reason);
    }
    Board.wait(200);
    Robot.refresh();
    yawFinal = Robot.yaw();
    poke(SEG, yawFinal);
    poke(LEDS, reason | 16384);
}

fn finish() {
    if (reason == 0) {                          // sequence complete
        reason = Robot.REASON_TARGET_REACHED;
        Robot.stop();
        Robot.stop();
        nSent = nSent + 2;
    }
    Board.wait(1000);
    Robot.refresh();
    yawFinal = Robot.yaw();
    poke(SEG, yawFinal);
    if (reason == Robot.REASON_TARGET_REACHED) {
        showPhase(3);
    } else {
        showPhase(4);
    }
    showLink();
    poke(POS, 192);
    print("CMDS ");
    Out.num(nSent);
    print(" STOP SENT ");
    poke(ROWCLR, 7);
    print("END ");
    reasonName(reason);
    poke(POS, 64);
    print("ESP MOTOR CMD ");
    if (not Robot.fresh()) {
        print("?");
        print("    ");
    } else if (Robot.motorActive()) {
        print("ON");
        print("   ");
    } else {
        print("OFF  ");
    }
    poke(LEDS, reason | 16384);
}
