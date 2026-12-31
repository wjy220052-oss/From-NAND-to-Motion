/*
 * bridge_core: hardware-independent logic of the Romeo FPGA bridge firmware.
 * Pure C99, no ESP-IDF. The same file runs
 *   - on the ESP32-C3 (main.c feeds it real UART bytes, BMI160 samples, BOOT),
 *   - in host unit tests (test/host_test.c, gcc),
 *   - inside the Python virtual Romeo (ctypes, tools/virtual_romeo.py).
 *
 * ROLE BOUNDARY: this code NEVER decides a normal stop angle or direction.
 * It executes validated commands from the Hack program and only ever REMOVES
 * motion permission (faults, timeouts, local stop).
 *
 * Contract (constants from ftnm_link_defs.h, generated from spec/robot_link.json):
 *
 * Calibration: after init the core is CALIBRATING. It averages the first
 *   cfg.cal_samples valid IMU samples (motors are always off then). Pass if
 *   |mean| <= cal_max_mean_dps and SD <= cal_max_sd_dps -> CAL_OK, yaw = 0.
 *   Fail -> fault CAL_REJECTED (latched). A latched-fault CLEAR_FAULT restarts
 *   calibration.
 * IMU: sample rate in dps = raw_gz / gyro_lsb_per_dps - bias; rate *= yaw_sign.
 *   yaw += trapezoid(rate, dt). No integration across a gap > imu_stale_ms or
 *   after an invalid sample (only the previous-sample state is reset).
 *   |raw_gz| >= 32700 counts as invalid (saturation). IMU_VALID = a valid
 *   sample within the last imu_stale_ms. |yaw*10| > FTNM_YAW_ABS_MAX ->
 *   fault ANGLE_OVERFLOW.
 * Local button (BOOT): a press while motors are commanded/active -> fault
 *   LOCAL_STOP. A press held >= 1000 ms then released while no motion is
 *   commanded -> one "local authorization" token (valid 10 s).
 * Commands (frames validated: sync, type, CRC; half-frame timeout resets parser):
 *   STOP         always executed (any seq, any state): motors 0, relay off,
 *                ARMED cleared. ACK_OK = 1.
 *   ARM          needs token (consumed), CAL_OK, no latched fault -> ARMED.
 *   ZERO         needs motors off -> yaw = 0.
 *   CLEAR_FAULT  needs token (consumed) -> clear latched fault, restart
 *                calibration if the fault was CAL_REJECTED or IMU_FAULT; stays disarmed.
 *   DRIVE        needs ARMED, CAL_OK, IMU_VALID, no fault, seq "new"
 *                (1..127 ahead of last accepted seq, mod 256), |m1|,|m2| <= duty_max.
 *                Out-of-range duty or unknown op while moving -> fault PROTOCOL.
 *                Accepted DRIVE refreshes the lease.
 *   Non-DRIVE commands do not refresh the lease. ACK_SEQ = seq of the last
 *   processed command frame; ACK_OK = whether it was accepted.
 * Safety in bridge_tick():
 *   motors commanded and no accepted DRIVE for lease_ms -> fault COMM_TIMEOUT
 *   motors commanded and IMU not valid                   -> fault IMU_FAULT
 *   continuous motor-on time > max_motion_ms             -> fault MOTION_TIME_LIMIT
 *     (the timer resets only after motion_rest_ms with commands AND outputs at 0;
 *      DRIVE 0/0 pauses keep ARMED, so one authorisation can cover several moves)
 *   ARMED for >= arm_session_ms: disarm; if moving at that moment -> fault MOTION_TIME_LIMIT
 *   Any fault: outputs 0, relay off, ARMED cleared, fault latched until CLEAR_FAULT.
 * Outputs: relay is closed whenever M2 is commanded non-zero; M2 PWM is held 0
 *   for relay_settle_ms after the relay closes. If a motor's commanded sign
 *   flips, its PWM is held 0 for dir_pause_ms before the new direction.
 *   Relay opens when M2 command is 0 (after PWM is already 0).
 */
#ifndef BRIDGE_CORE_H
#define BRIDGE_CORE_H

#include <stdint.h>
#include <stdbool.h>
#include "ftnm_link_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int32_t lease_ms;          /* FTNM_ESP_COMMAND_LEASE_MS */
    int32_t imu_stale_ms;      /* FTNM_ESP_IMU_STALE_MS */
    int32_t max_motion_ms;     /* FTNM_ESP_MAX_MOTION_MS: max CONTINUOUS motion */
    int16_t duty_max;          /* FTNM_DUTY_MAX */
    int8_t  yaw_sign;          /* +1/-1, set after the hand-rotation sign test */
    float   gyro_lsb_per_dps;  /* 65.6 for +/-500 dps (B004 config) */
    int32_t cal_samples;       /* 200 (B004) */
    float   cal_max_mean_dps;  /* 15 (B004 screening) */
    float   cal_max_sd_dps;    /* 2  (B004 screening) */
    int32_t dir_pause_ms;      /* 100 */
    int32_t relay_settle_ms;   /* 100 (V2) */
    int32_t auth_hold_ms;      /* 1000 */
    int32_t auth_valid_ms;     /* 10000 */
    int32_t motion_rest_ms;    /* FTNM_ESP_MOTION_REST_MS: outputs+commands 0 this long resets the motion timer */
    int32_t arm_session_ms;    /* FTNM_ESP_ARM_SESSION_MS: one authorisation expires after this */
} bridge_cfg_t;

typedef struct {
    bridge_cfg_t cfg;
    /* parser */
    uint8_t rx[FTNM_CMD_LEN];
    int rx_len;
    int64_t rx_last_us;
    uint32_t rx_good, rx_bad;
    /* command state */
    uint8_t ack_seq, last_drive_seq;
    bool have_drive_seq, ack_ok, armed;
    int16_t cmd_m1, cmd_m2;
    int64_t lease_us;          /* time of last accepted DRIVE */
    int64_t motion_us;         /* continuous motor-on time (reset after motion_rest_ms at rest) */
    int64_t rest_us;           /* time at rest since motion last stopped */
    int64_t armed_at_us;       /* time of the accepted ARM */
    int64_t last_tick_us;
    /* outputs */
    int16_t out_m1, out_m2;
    bool relay;
    int64_t relay_on_us, m1_pause_until, m2_pause_until;
    int8_t m1_dir, m2_dir;     /* last applied non-zero sign */
    /* imu */
    bool cal_ok, calibrating;
    int32_t cal_n;
    double cal_sum, cal_sq, bias_dps;
    bool have_prev;
    float prev_rate;
    int64_t prev_us, last_valid_us;
    bool ever_valid;
    double yaw_deg;
    float rate_dps;
    uint16_t sample_seq;
    /* faults, local button */
    uint8_t fault;
    bool button_down;
    int64_t button_since_us;
    bool auth;
    int64_t auth_until_us;
} bridge_t;

void bridge_default_cfg(bridge_cfg_t *cfg);
void bridge_init(bridge_t *b, const bridge_cfg_t *cfg, int64_t now_us);

/* inputs */
void bridge_rx_byte(bridge_t *b, uint8_t byte, int64_t now_us);
void bridge_imu_sample(bridge_t *b, int16_t raw_gz, bool ok, int64_t t_us);
void bridge_button(bridge_t *b, bool pressed, int64_t now_us);
void bridge_motor_error(bridge_t *b);           /* driver API failure */
void bridge_tick(bridge_t *b, int64_t now_us);  /* call every <= 5 ms */

/* outputs */
void bridge_outputs(const bridge_t *b, int16_t *m1, int16_t *m2, bool *relay);
void bridge_telemetry(const bridge_t *b, uint8_t out[FTNM_TEL_LEN]);
uint8_t bridge_flags(const bridge_t *b);
int16_t bridge_yaw_0p1(const bridge_t *b);
uint8_t bridge_fault(const bridge_t *b);

/* protocol helpers (shared with tests) */
uint8_t ftnm_crc8(const uint8_t *p, int n);
void ftnm_encode_command(uint8_t out[FTNM_CMD_LEN], uint8_t seq, uint8_t op, int16_t m1, int16_t m2);

/* ctypes helper: size of bridge_t for the Python virtual Romeo */
int bridge_sizeof(void);

#ifdef __cplusplus
}
#endif
#endif
