/*
 * bridge_core.c - hardware-independent logic of the Romeo FPGA bridge.
 * Pure C99: no ESP-IDF, no malloc, no libm. Deterministic for a given input
 * sequence. See bridge_core.h for the behavioural contract.
 *
 * ROLE BOUNDARY: nothing in this file chooses a normal stop angle, a target
 * or a direction. Commands from the Hack program are validated and executed;
 * the core only ever removes motion permission (faults, timeouts, local stop).
 *
 * Interpretation notes (where the header contract left room):
 *  - Time base for flags/telemetry (which take no 'now'): b->last_tick_us.
 *    IMU_VALID in telemetry therefore reflects the state at the last tick.
 *  - "moving" = a motor is commanded non-zero OR an output is non-zero.
 *  - Half-frame timeout = gap between consecutive bytes >= 20 ms (mirrors
 *    rtl/robot_link.v). A timed-out partial frame counts as rx_bad only if
 *    the full sync (A5 5A) had been seen.
 *  - Bad frames (CRC/type) reset the parser; no re-scan of the payload.
 *  - DRIVE seq "new" is relative to last_drive_seq, which ARM sets to the
 *    ARM frame's own seq (a new safety session).
 *  - Order of DRIVE checks: armed/cal/imu/fault -> seq -> duty range. A
 *    stale-seq frame is only rejected, never faults.
 *  - Calibration compares variance with sd_max^2 (no sqrt needed).
 *  - The button is level-checked in bridge_tick too: holding BOOT while
 *    motion is commanded -> LOCAL_STOP. A press that caused/overlapped a
 *    LOCAL_STOP never yields an authorization token.
 *  - CLEAR_FAULT always needs (and consumes) a token, even with no fault.
 *  - Relay opens in the same update in which M2 PWM goes to 0; the platform
 *    layer must apply PWM before the relay (main.c does).
 */
#include "bridge_core.h"
#include <string.h>

#define BUTTON_SINCE_INVALID INT64_MIN

/* ------------------------------------------------------------------ CRC */

uint8_t ftnm_crc8(const uint8_t *p, int n)
{
    uint8_t crc = 0;
    for (int i = 0; i < n; i++) {
        crc ^= p[i];
        for (int k = 0; k < 8; k++)
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ FTNM_CRC_POLY)
                                : (uint8_t)(crc << 1);
    }
    return crc;
}

void ftnm_encode_command(uint8_t out[FTNM_CMD_LEN], uint8_t seq, uint8_t op,
                         int16_t m1, int16_t m2)
{
    uint16_t u1 = (uint16_t)m1, u2 = (uint16_t)m2;
    out[0] = FTNM_CMD_SYNC0;
    out[1] = FTNM_CMD_SYNC1;
    out[2] = FTNM_CMD_TYPE;
    out[3] = seq;
    out[4] = op;
    out[5] = (uint8_t)(u1 & 0xFFu);
    out[6] = (uint8_t)(u1 >> 8);
    out[7] = (uint8_t)(u2 & 0xFFu);
    out[8] = (uint8_t)(u2 >> 8);
    out[9] = ftnm_crc8(&out[2], 7);
}

/* -------------------------------------------------------------- helpers */

static int32_t iabs32(int32_t v) { return v < 0 ? -v : v; }

static bool is_moving(const bridge_t *b)
{
    return b->cmd_m1 != 0 || b->cmd_m2 != 0 || b->out_m1 != 0 || b->out_m2 != 0;
}

static bool imu_valid_at(const bridge_t *b, int64_t now_us)
{
    return b->ever_valid &&
           (now_us - b->last_valid_us) <= (int64_t)b->cfg.imu_stale_ms * 1000;
}

static bool auth_valid_at(const bridge_t *b, int64_t now_us)
{
    return b->auth && now_us < b->auth_until_us;
}

static void consume_auth(bridge_t *b) { b->auth = false; b->auth_until_us = 0; }

static int16_t round_clamp16(double v)
{
    double r = v >= 0 ? v + 0.5 : v - 0.5;
    if (r > 32767.0) return 32767;
    if (r < -32768.0) return -32768;
    return (int16_t)(int32_t)r;
}

/* Force an output channel to 0; remember when it stopped for the
 * direction-change pause. */
static void zero_motor(int16_t *out, int64_t *pause_until, int64_t now_us,
                       int32_t pause_ms)
{
    if (*out != 0) *pause_until = now_us + (int64_t)pause_ms * 1000;
    *out = 0;
}

static void outputs_off(bridge_t *b, int64_t now_us)
{
    zero_motor(&b->out_m1, &b->m1_pause_until, now_us, b->cfg.dir_pause_ms);
    zero_motor(&b->out_m2, &b->m2_pause_until, now_us, b->cfg.dir_pause_ms);
    b->relay = false;
}

static void set_fault(bridge_t *b, uint8_t code, int64_t now_us)
{
    if (b->fault == FTNM_FAULT_NONE) b->fault = code;   /* first cause wins */
    b->armed = false;
    b->cmd_m1 = 0;
    b->cmd_m2 = 0;
    outputs_off(b, now_us);
}

static void start_calibration(bridge_t *b)
{
    b->calibrating = true;
    b->cal_ok = false;
    b->cal_n = 0;
    b->cal_sum = 0.0;
    b->cal_sq = 0.0;
    b->bias_dps = 0.0;
    b->have_prev = false;
    b->yaw_deg = 0.0;
}

/* Compute one motor channel honouring the direction-change pause. */
static int16_t motor_channel(int16_t cmd, int16_t out, int8_t *dir,
                             int64_t *pause_until, int64_t now_us,
                             int32_t pause_ms)
{
    if (cmd == 0) {
        zero_motor(&out, pause_until, now_us, pause_ms);
        return 0;
    }
    int8_t s = cmd > 0 ? 1 : -1;
    if (*dir != 0 && s != *dir) {
        if (out != 0) zero_motor(&out, pause_until, now_us, pause_ms);
        if (now_us < *pause_until) return 0;
    }
    *dir = s;
    return cmd;
}

static void update_outputs(bridge_t *b, int64_t now_us)
{
    if (b->fault != FTNM_FAULT_NONE || !b->armed) {
        b->cmd_m1 = 0;
        b->cmd_m2 = 0;
        outputs_off(b, now_us);
        return;
    }
    b->out_m1 = motor_channel(b->cmd_m1, b->out_m1, &b->m1_dir,
                              &b->m1_pause_until, now_us, b->cfg.dir_pause_ms);
    if (b->cmd_m2 != 0) {
        if (!b->relay) {
            b->relay = true;
            b->relay_on_us = now_us;
        }
        int16_t v = motor_channel(b->cmd_m2, b->out_m2, &b->m2_dir,
                                  &b->m2_pause_until, now_us, b->cfg.dir_pause_ms);
        if (now_us - b->relay_on_us < (int64_t)b->cfg.relay_settle_ms * 1000)
            v = 0;   /* relay contact settling: PWM held 0 */
        b->out_m2 = v;
    } else {
        zero_motor(&b->out_m2, &b->m2_pause_until, now_us, b->cfg.dir_pause_ms);
        b->relay = false;   /* PWM is 0 in the same update; apply PWM first */
    }
}

/* ------------------------------------------------------------ commands */

static void process_command(bridge_t *b, uint8_t seq, uint8_t op,
                            int16_t m1, int16_t m2, int64_t now_us)
{
    bool ok = false;
    b->ack_seq = seq;
    switch (op) {
    case FTNM_OP_STOP:
        b->armed = false;
        b->cmd_m1 = 0;
        b->cmd_m2 = 0;
        outputs_off(b, now_us);
        ok = true;
        break;
    case FTNM_OP_ARM:
        if (auth_valid_at(b, now_us) && b->cal_ok && !b->calibrating &&
            b->fault == FTNM_FAULT_NONE) {
            consume_auth(b);
            b->armed = true;
            b->cmd_m1 = 0;
            b->cmd_m2 = 0;
            b->motion_us = 0;
            b->rest_us = 0;
            b->armed_at_us = now_us;
            b->last_drive_seq = seq;
            b->have_drive_seq = true;
            b->lease_us = now_us;
            ok = true;
        }
        break;
    case FTNM_OP_ZERO:
        if (!is_moving(b)) {
            b->yaw_deg = 0.0;
            ok = true;
        }
        break;
    case FTNM_OP_CLEAR_FAULT:
        if (auth_valid_at(b, now_us)) {
            uint8_t old = b->fault;
            consume_auth(b);
            b->fault = FTNM_FAULT_NONE;
            b->armed = false;
            b->cmd_m1 = 0;
            b->cmd_m2 = 0;
            outputs_off(b, now_us);
            if (old == FTNM_FAULT_CAL_REJECTED || old == FTNM_FAULT_IMU_FAULT)
                start_calibration(b);
            ok = true;
        }
        break;
    case FTNM_OP_DRIVE: {
        if (!b->armed || !b->cal_ok || !imu_valid_at(b, now_us) ||
            b->fault != FTNM_FAULT_NONE || !b->have_drive_seq)
            break;
        uint8_t ahead = (uint8_t)(seq - b->last_drive_seq);
        if (ahead < 1 || ahead > 127)
            break;
        if (iabs32(m1) > b->cfg.duty_max || iabs32(m2) > b->cfg.duty_max) {
            if (is_moving(b)) set_fault(b, FTNM_FAULT_PROTOCOL, now_us);
            break;
        }
        b->cmd_m1 = m1;
        b->cmd_m2 = m2;
        b->last_drive_seq = seq;
        b->lease_us = now_us;
        update_outputs(b, now_us);
        ok = true;
        break;
    }
    default:
        if (is_moving(b)) set_fault(b, FTNM_FAULT_PROTOCOL, now_us);
        break;
    }
    b->ack_ok = ok;
}

/* ---------------------------------------------------------- public API */

void bridge_default_cfg(bridge_cfg_t *cfg)
{
    cfg->lease_ms = FTNM_ESP_COMMAND_LEASE_MS;
    cfg->imu_stale_ms = FTNM_ESP_IMU_STALE_MS;
    cfg->max_motion_ms = FTNM_ESP_MAX_MOTION_MS;
    cfg->motion_rest_ms = FTNM_ESP_MOTION_REST_MS;
    cfg->arm_session_ms = FTNM_ESP_ARM_SESSION_MS;
    cfg->duty_max = FTNM_DUTY_MAX;
    cfg->yaw_sign = 1;
    cfg->gyro_lsb_per_dps = 65.6f;
    cfg->cal_samples = 200;
    cfg->cal_max_mean_dps = 15.0f;
    cfg->cal_max_sd_dps = 2.0f;
    cfg->dir_pause_ms = 100;
    cfg->relay_settle_ms = 100;
    cfg->auth_hold_ms = 1000;
    cfg->auth_valid_ms = 10000;
}

void bridge_init(bridge_t *b, const bridge_cfg_t *cfg, int64_t now_us)
{
    memset(b, 0, sizeof *b);
    if (cfg) b->cfg = *cfg;
    else bridge_default_cfg(&b->cfg);
    if (b->cfg.yaw_sign >= 0) b->cfg.yaw_sign = 1;
    else b->cfg.yaw_sign = -1;
    if (b->cfg.cal_samples < 1) b->cfg.cal_samples = 1;
    b->rx_last_us = now_us;
    b->last_tick_us = now_us;
    b->lease_us = now_us;
    b->prev_us = now_us;
    b->button_since_us = BUTTON_SINCE_INVALID;
    start_calibration(b);
}

void bridge_rx_byte(bridge_t *b, uint8_t byte, int64_t now_us)
{
    if (b->rx_len > 0 &&
        now_us - b->rx_last_us >= (int64_t)FTNM_HALF_FRAME_TIMEOUT_MS * 1000) {
        if (b->rx_len >= 2) b->rx_bad++;
        b->rx_len = 0;
    }
    b->rx_last_us = now_us;
    if (b->rx_len < 0 || b->rx_len >= FTNM_CMD_LEN) b->rx_len = 0;   /* defensive */

    if (b->rx_len == 0) {
        if (byte == FTNM_CMD_SYNC0) b->rx[b->rx_len++] = byte;
        return;
    }
    if (b->rx_len == 1) {
        if (byte == FTNM_CMD_SYNC1) b->rx[b->rx_len++] = byte;
        else if (byte != FTNM_CMD_SYNC0) b->rx_len = 0;   /* A5 A5 5A stays synced */
        return;
    }
    b->rx[b->rx_len++] = byte;
    if (b->rx_len < FTNM_CMD_LEN) return;

    b->rx_len = 0;
    if (b->rx[2] != FTNM_CMD_TYPE || ftnm_crc8(&b->rx[2], 7) != b->rx[9]) {
        b->rx_bad++;
        return;
    }
    b->rx_good++;
    int16_t m1 = (int16_t)(uint16_t)(b->rx[5] | ((uint16_t)b->rx[6] << 8));
    int16_t m2 = (int16_t)(uint16_t)(b->rx[7] | ((uint16_t)b->rx[8] << 8));
    process_command(b, b->rx[3], b->rx[4], m1, m2, now_us);
}

void bridge_imu_sample(bridge_t *b, int16_t raw_gz, bool ok, int64_t t_us)
{
    if (!ok || iabs32(raw_gz) >= 32700) {
        b->have_prev = false;   /* no integration across an invalid sample */
        return;
    }
    double raw_dps = (double)raw_gz / (double)b->cfg.gyro_lsb_per_dps;
    b->sample_seq++;
    b->last_valid_us = t_us;
    b->ever_valid = true;

    if (b->calibrating) {
        b->rate_dps = (float)(raw_dps * b->cfg.yaw_sign);
        b->cal_sum += raw_dps;
        b->cal_sq += raw_dps * raw_dps;
        b->cal_n++;
        if (b->cal_n >= b->cfg.cal_samples) {
            double n = (double)b->cal_n;
            double mean = b->cal_sum / n;
            double var = b->cal_sq / n - mean * mean;
            double amean = mean < 0 ? -mean : mean;
            double sdmax = (double)b->cfg.cal_max_sd_dps;
            if (var < 0) var = 0;
            b->calibrating = false;
            b->have_prev = false;
            if (amean <= (double)b->cfg.cal_max_mean_dps && var <= sdmax * sdmax) {
                b->bias_dps = mean;
                b->cal_ok = true;
                b->yaw_deg = 0.0;
            } else {
                b->cal_ok = false;
                set_fault(b, FTNM_FAULT_CAL_REJECTED, b->last_tick_us);
            }
        }
        return;
    }

    double rate = (raw_dps - b->bias_dps) * b->cfg.yaw_sign;
    b->rate_dps = (float)rate;
    if (!b->cal_ok) {
        b->have_prev = false;
        return;
    }
    int64_t dt = t_us - b->prev_us;
    if (b->have_prev && dt > 0 && dt <= (int64_t)b->cfg.imu_stale_ms * 1000)
        b->yaw_deg += 0.5 * (rate + (double)b->prev_rate) * (double)dt / 1e6;
    b->prev_rate = (float)rate;
    b->prev_us = t_us;
    b->have_prev = true;

    double y10 = b->yaw_deg * 10.0;
    if (y10 > FTNM_YAW_ABS_MAX || y10 < -FTNM_YAW_ABS_MAX)
        set_fault(b, FTNM_FAULT_ANGLE_OVERFLOW, b->last_tick_us);
}

void bridge_button(bridge_t *b, bool pressed, int64_t now_us)
{
    if (pressed) {
        if (!b->button_down) {
            b->button_down = true;
            b->button_since_us = now_us;
        }
        if (is_moving(b)) {
            set_fault(b, FTNM_FAULT_LOCAL_STOP, now_us);
            b->button_since_us = BUTTON_SINCE_INVALID;
        }
        return;
    }
    if (b->button_down) {
        b->button_down = false;
        if (b->button_since_us != BUTTON_SINCE_INVALID && !is_moving(b) &&
            now_us - b->button_since_us >= (int64_t)b->cfg.auth_hold_ms * 1000) {
            b->auth = true;
            b->auth_until_us = now_us + (int64_t)b->cfg.auth_valid_ms * 1000;
        }
        b->button_since_us = BUTTON_SINCE_INVALID;
    }
}

void bridge_motor_error(bridge_t *b)
{
    set_fault(b, FTNM_FAULT_MOTOR_ERROR, b->last_tick_us);
}

void bridge_tick(bridge_t *b, int64_t now_us)
{
    /* parser half-frame timeout even when no further byte arrives */
    if (b->rx_len > 0 &&
        now_us - b->rx_last_us >= (int64_t)FTNM_HALF_FRAME_TIMEOUT_MS * 1000) {
        if (b->rx_len >= 2) b->rx_bad++;
        b->rx_len = 0;
    }
    if (b->auth && now_us >= b->auth_until_us) consume_auth(b);

    bool moving = is_moving(b);
    int64_t dt = now_us > b->last_tick_us ? now_us - b->last_tick_us : 0;
    if (moving) {
        b->motion_us += dt;
        b->rest_us = 0;
    } else {
        b->rest_us += dt;
        if (b->rest_us >= (int64_t)b->cfg.motion_rest_ms * 1000) b->motion_us = 0;
    }
    if (b->armed && now_us - b->armed_at_us >= (int64_t)b->cfg.arm_session_ms * 1000) {
        if (moving) set_fault(b, FTNM_FAULT_MOTION_TIME_LIMIT, now_us);
        else b->armed = false;       /* authorisation expired: a new BOOT press + ARM is needed */
    }

    if (moving) {
        if (b->button_down) {
            set_fault(b, FTNM_FAULT_LOCAL_STOP, now_us);
            b->button_since_us = BUTTON_SINCE_INVALID;
        } else if (now_us - b->lease_us >= (int64_t)b->cfg.lease_ms * 1000) {
            set_fault(b, FTNM_FAULT_COMM_TIMEOUT, now_us);
        } else if (!imu_valid_at(b, now_us)) {
            set_fault(b, FTNM_FAULT_IMU_FAULT, now_us);
        } else if (b->motion_us > (int64_t)b->cfg.max_motion_ms * 1000) {
            set_fault(b, FTNM_FAULT_MOTION_TIME_LIMIT, now_us);
        }
    }
    update_outputs(b, now_us);
    b->last_tick_us = now_us;
}

void bridge_outputs(const bridge_t *b, int16_t *m1, int16_t *m2, bool *relay)
{
    bool off = b->fault != FTNM_FAULT_NONE || !b->armed;
    if (m1) *m1 = off ? 0 : b->out_m1;
    if (m2) *m2 = off ? 0 : b->out_m2;
    if (relay) *relay = off ? false : b->relay;
}

uint8_t bridge_flags(const bridge_t *b)
{
    uint8_t f = 0;
    if (imu_valid_at(b, b->last_tick_us)) f |= FTNM_FLAG_IMU_VALID;
    if (b->cal_ok) f |= FTNM_FLAG_CAL_OK;
    if (b->armed) f |= FTNM_FLAG_ARMED;
    if (is_moving(b)) f |= FTNM_FLAG_MOTOR_ACTIVE;
    if (b->relay) f |= FTNM_FLAG_RELAY_ON;
    if (b->fault != FTNM_FAULT_NONE) f |= FTNM_FLAG_FAULT_LATCHED;
    if (b->ack_ok) f |= FTNM_FLAG_ACK_OK;
    /* FTNM_FLAG_OLED_OK: no OLED driver in this firmware -> always 0 */
    return f;
}

int16_t bridge_yaw_0p1(const bridge_t *b) { return round_clamp16(b->yaw_deg * 10.0); }

uint8_t bridge_fault(const bridge_t *b) { return b->fault; }

void bridge_telemetry(const bridge_t *b, uint8_t out[FTNM_TEL_LEN])
{
    uint16_t yaw = (uint16_t)bridge_yaw_0p1(b);
    uint16_t gz = (uint16_t)round_clamp16((double)b->rate_dps * 10.0);
    out[0] = FTNM_TEL_SYNC0;
    out[1] = FTNM_TEL_SYNC1;
    out[2] = FTNM_TEL_TYPE;
    out[3] = b->ack_seq;
    out[4] = bridge_flags(b);
    out[5] = (uint8_t)(yaw & 0xFFu);
    out[6] = (uint8_t)(yaw >> 8);
    out[7] = (uint8_t)(gz & 0xFFu);
    out[8] = (uint8_t)(gz >> 8);
    out[9] = (uint8_t)(b->sample_seq & 0xFFu);
    out[10] = (uint8_t)(b->sample_seq >> 8);
    out[11] = b->fault;
    out[12] = ftnm_crc8(&out[2], 10);
}

int bridge_sizeof(void) { return (int)sizeof(bridge_t); }
