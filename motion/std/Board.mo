// Board: EGo1 on-board I/O of the Hack computer (memory-mapped, spec/robot_link.json "mmio").
const LED = 24577;          // 16 LEDs, bit i = LED i
const SW = 24578;           // {DIP[7:0], SW[7:0]}
const SEG = 24579;          // right 4 digits of the 7-segment display (hex)
const BTN = 24580;          // bit0 S4(reset) bit1 S0 bit2 S1 bit3 S2 bit4 S3
const TICK = 24581;         // free-running millisecond counter (wraps at 65536)

fn setLed(bits: int) {
    poke(LED, bits);
}

fn led() -> int {
    return peek(LED);
}

fn switches() -> int {
    return peek(SW);
}

fn setSeg(value: int) {
    poke(SEG, value);
}

fn buttons() -> int {
    return peek(BTN);
}

fn millis() -> int {
    return peek(TICK);
}

// busy-wait ms milliseconds (wrap-safe for ms <= 32767)
fn wait(ms: int) {
    var start = millis();
    while (millis() - start < ms) {
    }
}
