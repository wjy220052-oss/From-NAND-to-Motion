// =====================================================================
// turn.asm - BMI160-feedback turn, decided by the Hack CPU.
//
// Every normal-motion decision happens in THIS program: waiting for a usable
// sensor, arming, zeroing, choosing the wheel commands, comparing the measured
// yaw with the target, and deciding when to STOP. The FPGA link only moves
// bytes; the ESP32 only executes commands and enforces safety limits.
//
// Build-time parameters (assembler symbols, see tools/robot_build.py):
//   TARGET_ABS  |target| in 0.1 deg (e.g. 900 = 90.0 deg)
//   DIR_CW      0 = turn CCW (positive yaw), 1 = turn CW (negative yaw)
//   SPEED       wheel duty magnitude (1..160)
//   LEAD        stop this many 0.1 deg before the target (overshoot compensation)
//   PERIOD_MS   command refresh period (20 = 50 Hz)
//   LIMIT_MS    give up after this many ms of turning (Hack-side timeout)
//   M1_CCW_NEG  1 if M1 must be negative to turn CCW (spec robot.turn_ccw_m1_sign)
//   M2_CCW_NEG  1 if M2 must be negative to turn CCW
//   PARAM_FROM_SW 1 = take target/direction/speed from the switches at start (see init)
// MMIO / flag / op / reason symbols come from spec/robot_link.json.
//
// Outputs: variables reason, yawstop, yawfinal, nsent (assembler allocates them
// from RAM[16]); LED[3:0] = reason, LED[15] = done; SEG = yaw (0.1 deg, hex).
// =====================================================================

// ---------- init ----------
    @LED
    M=0
    @SEG
    M=0
    @reason
    M=0
    @nsent
    M=0
    // defaults from build-time constants
    @SPEED
    D=A
    @speedv
    M=D
    @DIR_CW
    D=A
    @dircw
    M=D
    @TARGET_ABS
    D=A
    @tabs
    M=D
    // PARAM_FROM_SW=1: read the switches once at start (one bitstream, many experiments)
    //   target = SW[3:0] * 15 deg (SW[3:0]=0 keeps TARGET_ABS), SW[4] = 1 -> CW,
    //   speed  = 50 + 10*SW[5] + 20*SW[6] + 40*SW[7]
    @PARAM_FROM_SW
    D=A
    @PARAMSDONE
    D;JEQ
    @SW
    D=M
    @sw
    M=D
    @16
    D=D&A
    @dircw
    M=D               // non-zero = CW
    @50
    D=A
    @speedv
    M=D
    @sw
    D=M
    @32
    D=D&A
    @SPD1
    D;JEQ
    @10
    D=A
    @speedv
    M=M+D
(SPD1)
    @sw
    D=M
    @64
    D=D&A
    @SPD2
    D;JEQ
    @20
    D=A
    @speedv
    M=M+D
(SPD2)
    @sw
    D=M
    @128
    D=D&A
    @SPD3
    D;JEQ
    @40
    D=A
    @speedv
    M=M+D
(SPD3)
    @sw
    D=M
    @15
    D=D&A
    @n15
    M=D
    @PARAMSDONE
    D;JEQ             // SW[3:0] = 0 -> keep TARGET_ABS
    @tabs
    M=0
(MUL150)              // tabs = n15 * 150 (0.1 deg) by repeated addition
    @150
    D=A
    @tabs
    M=M+D
    @n15
    MD=M-1
    @MUL150
    D;JGT
(PARAMSDONE)
    // m1cmd/m2cmd = wheel duties for the requested direction
    @speedv
    D=M
    @m1cmd
    M=D
    @m2cmd
    M=D
    @M1_CCW_NEG
    D=A
    @M1POS
    D;JEQ
    @m1cmd
    M=-M
(M1POS)
    @M2_CCW_NEG
    D=A
    @M2POS
    D;JEQ
    @m2cmd
    M=-M
(M2POS)
    @dircw
    D=M
    @DIRDONE
    D;JEQ
    @m1cmd
    M=-M
    @m2cmd
    M=-M
(DIRDONE)
    // threshold = target - LEAD
    @tabs
    D=M
    @LEAD
    D=D-A
    @thresh
    M=D

// ---------- 1. wait until the sensor link is usable (no motion here) ----------
(WAITREADY)
    @2560             // SEG = 0A00 : waiting for sensor
    D=A
    @SEG
    M=D
    @ROBOT_SNAP
    M=1
    @CHECKOK_RET1
    D=A
    @cret
    M=D
    @CHECKOK
    0;JMP
(CHECKOK_RET1)
    @ok
    D=M
    @WAITREADY
    D;JEQ
    @reason           // waiting is over: clear the reason left by CHECKOK while waiting
    M=0

// ---------- 2. ARM (the ESP accepts it only after a local BOOT authorisation) ----------
(ARMLOOP)
    @2576             // SEG = 0A10 : waiting for local authorisation / ARM
    D=A
    @SEG
    M=D
    @OP_ARM
    D=A
    @cop
    M=D
    @cm1
    M=0
    @cm2
    M=0
    @ARM_SENT
    D=A
    @sret
    M=D
    @SEND
    0;JMP
(ARM_SENT)
    @200
    D=A
    @wms
    M=D
    @ARM_WAITED
    D=A
    @wret
    M=D
    @WAITMS
    0;JMP
(ARM_WAITED)
    @ROBOT_SNAP
    M=1
    @ROBOT_FLAGS
    D=M
    @FL_ARMED
    D=D&A
    @ARMLOOP
    D;JEQ

// ---------- 3. ZERO the yaw reference, confirm by ACK and |yaw| <= 0.5 deg ----------
    @OP_ZERO
    D=A
    @cop
    M=D
    @ZERO_SENT
    D=A
    @sret
    M=D
    @SEND
    0;JMP
(ZERO_SENT)
    @TICK
    D=M
    @tz
    M=D
(ZEROWAIT)
    @ROBOT_SNAP
    M=1
    @ROBOT_ACK
    D=M
    @lastseq
    D=D-M
    @ZEROCHK
    D;JEQ
(ZERONOTYET)
    @TICK
    D=M
    @tz
    D=D-M
    @1000
    D=D-A
    @ZEROWAIT
    D;JLT
    @SR_ZERO_FAILED
    D=A
    @reason
    M=D
    @STOPNOW
    0;JMP
(ZEROCHK)
    @ROBOT_YAW
    D=M
    @5
    D=D-A
    @ZERONOTYET
    D;JGT             // yaw > 0.5 deg
    @ROBOT_YAW
    D=M
    @5
    D=D+A
    @ZERONOTYET
    D;JLT             // yaw < -0.5 deg

// ---------- 4. control loop: one decision per PERIOD_MS ----------
    @TICK
    D=M
    @tstart
    M=D
    @tlast
    M=D
    @tsample          // time the IMU sample counter last advanced
    M=D
    @ROBOT_SAMPLE
    D=M
    @lastsample
    M=D
(LOOP)
    @TICK             // wait for the next period
    D=M
    @tlast
    D=D-M
    @PERIOD_MS
    D=D-A
    @LOOP
    D;JLT
    @TICK
    D=M
    @tlast
    M=D
    @ROBOT_SNAP       // atomic copy of the newest telemetry
    M=1
    @CHECKOK_RET2
    D=A
    @cret
    M=D
    @CHECKOK
    0;JMP
(CHECKOK_RET2)
    @ok
    D=M
    @STOPNOW          // reason already set by CHECKOK
    D;JEQ
    // frozen data: the ESP sample counter must advance within SAMPLE_TIMEOUT_MS
    @ROBOT_SAMPLE
    D=M
    @lastsample
    D=D-M
    @SAMPLEMOVED
    D;JNE
    @TICK
    D=M
    @tsample
    D=D-M
    @SAMPLE_TIMEOUT_MS
    D=D-A
    @SAMPLEOK
    D;JLT
    @SR_SAMPLE_FROZEN
    D=A
    @reason
    M=D
    @STOPNOW
    0;JMP
(SAMPLEMOVED)
    @ROBOT_SAMPLE
    D=M
    @lastsample
    M=D
    @TICK
    D=M
    @tsample
    M=D
(SAMPLEOK)
    // Hack-side time limit
    @TICK
    D=M
    @tstart
    D=D-M
    @LIMIT_MS
    D=D-A
    @NOTIMEOUT
    D;JLT
    @SR_HACK_TIMEOUT
    D=A
    @reason
    M=D
    @STOPNOW
    0;JMP
(NOTIMEOUT)
    // progress = yaw (CCW) or -yaw (CW); reached when progress >= thresh
    @ROBOT_YAW
    D=M
    @yaw
    M=D
    @SEG
    M=D
    @dircw
    D=M
    @CCWPROG
    D;JEQ
    @yaw
    M=-M
(CCWPROG)
    @yaw              // negative progress never counts as reached (and avoids
    D=M               // signed overflow in yaw - thresh for extreme yaw values)
    @NOTREACHED
    D;JLT
    @thresh
    D=D-M
    @REACHED
    D;JGE
(NOTREACHED)
    // not reached: refresh the DRIVE command
    @OP_DRIVE
    D=A
    @cop
    M=D
    @m1cmd
    D=M
    @cm1
    M=D
    @m2cmd
    D=M
    @cm2
    M=D
    @DRIVE_SENT
    D=A
    @sret
    M=D
    @SEND
    0;JMP
(DRIVE_SENT)
    @LOOP
    0;JMP
(REACHED)
    @SR_TARGET_REACHED
    D=A
    @reason
    M=D

// ---------- 5. STOP, record, show ----------
(STOPNOW)
    @OP_STOP
    D=A
    @cop
    M=D
    @cm1
    M=0
    @cm2
    M=0
    @STOP_SENT1
    D=A
    @sret
    M=D
    @SEND
    0;JMP
(STOP_SENT1)
    @ROBOT_YAW
    D=M
    @yawstop
    M=D
    // second STOP for robustness (STOP is always accepted)
    @STOP_SENT2
    D=A
    @sret
    M=D
    @SEND
    0;JMP
(STOP_SENT2)
    @1000             // let the robot settle, then record the final yaw
    D=A
    @wms
    M=D
    @SETTLED
    D=A
    @wret
    M=D
    @WAITMS
    0;JMP
(SETTLED)
    @ROBOT_SNAP
    M=1
    @ROBOT_YAW
    D=M
    @yawfinal
    M=D
    @SEG
    M=D
(DONE)
    @reason
    D=M
    @16384            // LED[14] = finished marker (LED15 bit would need -32768)
    D=D|A
    @LED
    M=D
(HALT)
    @HALT
    0;JMP

// =====================================================================
// SEND: wait TX idle, write cop/cm1/cm2, ring the doorbell. Return to sret.
// =====================================================================
(SEND)
    @ROBOT_STATUS
    D=M
    @ST_TX_BUSY
    D=D&A
    @SEND
    D;JNE
    @cop
    D=M
    @ROBOT_OP
    M=D
    @cm1
    D=M
    @ROBOT_M1
    M=D
    @cm2
    D=M
    @ROBOT_M2
    M=D
    @ROBOT_SEND
    M=1
    @ROBOT_SEND       // read back the sequence number just used
    D=M
    @lastseq
    M=D
    @nsent
    M=M+1
    @sret
    A=M
    0;JMP

// =====================================================================
// CHECKOK: ok = 1 if link fresh, IMU valid, calibrated, no ESP fault.
// Otherwise ok = 0 and reason = LINK_STALE / SENSOR_INVALID / ESP_FAULT.
// Uses the current snapshot. Return to cret.
// =====================================================================
(CHECKOK)
    @ok
    M=0
    @ROBOT_STATUS
    D=M
    @ST_RX_FRESH
    D=D&A
    @CK_FRESH
    D;JNE
    @SR_LINK_STALE
    D=A
    @reason
    M=D
    @CK_END
    0;JMP
(CK_FRESH)
    @ROBOT_FLAGS      // fault code (high byte) or FAULT_LATCHED -> ESP_FAULT
    D=M
    @32512            // 0x7F00
    D=D&A
    @CK_FAULT
    D;JNE
    @ROBOT_FLAGS
    D=M
    @FL_FAULT_LATCHED
    D=D&A
    @CK_FAULT
    D;JNE
    @ROBOT_FLAGS      // need IMU_VALID and CAL_OK
    D=M
    @FL_IMU_VALID
    D=D&A
    @CK_INVALID
    D;JEQ
    @ROBOT_FLAGS
    D=M
    @FL_CAL_OK
    D=D&A
    @CK_INVALID
    D;JEQ
    @ok
    M=1
    @CK_END
    0;JMP
(CK_FAULT)
    @SR_ESP_FAULT
    D=A
    @reason
    M=D
    @CK_END
    0;JMP
(CK_INVALID)
    @SR_SENSOR_INVALID
    D=A
    @reason
    M=D
(CK_END)
    @cret
    A=M
    0;JMP

// =====================================================================
// WAITMS: busy-wait wms milliseconds using TICK. Return to wret.
// =====================================================================
(WAITMS)
    @TICK
    D=M
    @wt0
    M=D
(WAITMS_L)
    @TICK
    D=M
    @wt0
    D=D-M
    @wms
    D=D-M
    @WAITMS_L
    D;JLT
    @wret
    A=M
    0;JMP
