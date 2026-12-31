// GENERATED from spec/robot_link.json by tools/gen_motion_std.py - DO NOT EDIT
// Robot: FPGA <-> Romeo link registers for Motion Language programs.
// Only moves values between the program and the memory-mapped link; every motion
// decision stays in the calling Motion program (see std/Move.mo).

const OP = 24592;
const M1 = 24593;
const M2 = 24594;
const SEND = 24595;
const STATUS = 24596;
const FLAGS = 24597;
const YAW = 24598;
const GZ = 24599;
const SAMPLE = 24600;
const ACK = 24601;
const SNAP = 24602;
const AGE = 24603;
const RXOK = 24604;
const RXBAD = 24605;

const OP_STOP = 0;
const OP_DRIVE = 1;
const OP_ZERO = 2;
const OP_ARM = 3;
const OP_CLEAR_FAULT = 4;
const REASON_NONE = 0;
const REASON_TARGET_REACHED = 1;
const REASON_LINK_STALE = 2;
const REASON_SENSOR_INVALID = 3;
const REASON_ESP_FAULT = 4;
const REASON_HACK_TIMEOUT = 5;
const REASON_ZERO_FAILED = 6;
const REASON_SAMPLE_FROZEN = 7;
const FAULT_NONE = 0;
const FAULT_COMM_TIMEOUT = 1;
const FAULT_IMU_FAULT = 2;
const FAULT_CAL_REJECTED = 3;
const FAULT_MOTOR_ERROR = 4;
const FAULT_LOCAL_STOP = 5;
const FAULT_MOTION_TIME_LIMIT = 6;
const FAULT_PROTOCOL = 7;
const FAULT_ANGLE_OVERFLOW = 8;
const SAMPLE_TIMEOUT_MS = 100;
const TELEMETRY_PERIOD_MS = 20;

// ---- commands: each call sends one frame (waits while the transmitter is busy)
fn command(op: int, m1: int, m2: int) {
    while (peek(STATUS) & 1 != 0) {
    }
    poke(OP, op);
    poke(M1, m1);
    poke(M2, m2);
    poke(SEND, 1);
}

fn stop() {
    command(OP_STOP, 0, 0);
}

fn drive(m1: int, m2: int) {
    command(OP_DRIVE, m1, m2);
}

// turn in place: speed > 0 = CCW (positive yaw), < 0 = CW; wheel signs from spec "robot"
fn turn(speed: int) {
    command(OP_DRIVE, speed, -speed);
}

// straight: speed > 0 = forward, < 0 = backward (open loop, no wheel encoders)
fn forward(speed: int) {
    command(OP_DRIVE, speed, speed);
}

fn zero() {
    command(OP_ZERO, 0, 0);
}

fn arm() {
    command(OP_ARM, 0, 0);
}

fn clearFault() {
    command(OP_CLEAR_FAULT, 0, 0);
}

// ---- telemetry: refresh() copies the newest valid frame into the snapshot registers
fn refresh() {
    poke(SNAP, 1);
}

fn status() -> int {
    return peek(STATUS);
}

fn fresh() -> bool {
    return peek(STATUS) & 2 != 0;
}

fn everReceived() -> bool {
    return peek(STATUS) & 32 != 0;
}

fn flags() -> int {
    return peek(FLAGS) & 255;
}

// ESP fault code (bits 8..14 of FLAGS)
fn fault() -> int {
    var f = peek(FLAGS) & 0x7F00;   // / 256 by subtraction: at most 8 rounds for the defined codes, and
    var n = 0;                      // the Math library (2,700 ROM words) is not needed
    while (f > 0) {
        f = f - 256;
        n = n + 1;
    }
    return n;
}

fn armed() -> bool {
    return peek(FLAGS) & 4 != 0;
}

fn imuValid() -> bool {
    return peek(FLAGS) & 1 != 0;
}

fn calibrated() -> bool {
    return peek(FLAGS) & 2 != 0;
}

// motor output state as REPORTED by the ESP (not a measurement of wheel motion)
fn motorActive() -> bool {
    return peek(FLAGS) & 8 != 0;
}

// sensor usable: link fresh, IMU valid, calibrated, no latched fault
fn ready() -> bool {
    if (not fresh()) {
        return false;
    }
    if (peek(FLAGS) & 3 != 3) {
        return false;
    }
    return peek(FLAGS) & 32544 == 0;
}

fn yaw() -> int {
    return peek(YAW);           // 0.1 degree, CCW positive
}

fn gz() -> int {
    return peek(GZ);            // 0.1 degree/s
}

fn sample() -> int {
    return peek(SAMPLE);
}

fn ack() -> int {
    return peek(ACK);
}

fn age() -> int {
    return peek(AGE);           // ms since the newest valid frame (32767 = never)
}

fn rxOk() -> int {
    return peek(RXOK);
}

fn rxBad() -> int {
    return peek(RXBAD);
}
