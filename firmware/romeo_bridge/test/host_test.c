/*
 * Host unit tests for bridge_core.c (gcc, no ESP-IDF).
 * Build/run: python test/run_host_tests.py
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "../main/bridge_core.h"

static int g_pass, g_fail;
static const char *g_test = "";

#define CHECK(cond) do { \
    if (cond) g_pass++; \
    else { g_fail++; printf("FAIL [%s] %s:%d: %s\n", g_test, __FILE__, __LINE__, #cond); } \
} while (0)
#define CHECK_EQ(a, b) do { \
    long long _a = (long long)(a), _b = (long long)(b); \
    if (_a == _b) g_pass++; \
    else { g_fail++; printf("FAIL [%s] %s:%d: %s == %s (%lld != %lld)\n", \
                            g_test, __FILE__, __LINE__, #a, #b, _a, _b); } \
} while (0)

#define MS(x) ((int64_t)(x) * 1000)

/* ------------------------------------------------------------ harness */

typedef struct {
    bridge_t b;
    int64_t t;          /* current time, us */
    int64_t next_imu;   /* next IMU sample time */
    bool imu_on;        /* feed IMU samples while advancing */
    int16_t raw;        /* raw gz fed */
    uint8_t seq;        /* next command seq */
} sim_t;

static void sim_init_cfg(sim_t *s, const bridge_cfg_t *cfg)
{
    memset(s, 0, sizeof *s);
    s->t = MS(1);
    bridge_init(&s->b, cfg, s->t);
    s->next_imu = s->t + MS(10);
    s->imu_on = true;
    s->seq = 1;
}

static void sim_init(sim_t *s) { sim_init_cfg(s, NULL); }

/* Advance time by ms in 1 ms steps; tick every 5 ms, IMU every 10 ms. */
static void advance(sim_t *s, int ms)
{
    for (int i = 0; i < ms; i++) {
        s->t += MS(1);
        if (s->imu_on && s->t >= s->next_imu) {
            bridge_imu_sample(&s->b, s->raw, true, s->t);
            s->next_imu += MS(10);
        } else if (!s->imu_on && s->t >= s->next_imu) {
            s->next_imu += MS(10);
        }
        if ((s->t / 1000) % 5 == 0) bridge_tick(&s->b, s->t);
    }
}

static void feed(sim_t *s, const uint8_t *p, int n)
{
    for (int i = 0; i < n; i++) bridge_rx_byte(&s->b, p[i], s->t);
}

static void send_seq(sim_t *s, uint8_t seq, uint8_t op, int16_t m1, int16_t m2)
{
    uint8_t f[FTNM_CMD_LEN];
    ftnm_encode_command(f, seq, op, m1, m2);
    feed(s, f, FTNM_CMD_LEN);
}

static void send(sim_t *s, uint8_t op, int16_t m1, int16_t m2)
{
    send_seq(s, s->seq++, op, m1, m2);
}

static void calibrate(sim_t *s)
{
    s->raw = 0;
    advance(s, 2100);   /* 200 samples at 10 ms */
}

static void give_token(sim_t *s)
{
    bridge_button(&s->b, false, s->t);
    bridge_button(&s->b, true, s->t);
    advance(s, 1000);
    bridge_button(&s->b, false, s->t);
}

/* calibrated + token + ARM accepted */
static void armed_sim(sim_t *s)
{
    sim_init(s);
    calibrate(s);
    give_token(s);
    send(s, FTNM_OP_ARM, 0, 0);
}

static void outs(sim_t *s, int16_t *m1, int16_t *m2, bool *relay)
{
    bridge_outputs(&s->b, m1, m2, relay);
}

static bool all_off(sim_t *s)
{
    int16_t m1, m2; bool r;
    outs(s, &m1, &m2, &r);
    return m1 == 0 && m2 == 0 && !r;
}

/* Keep DRIVE heartbeat every 20 ms for ms milliseconds. */
static void drive_for(sim_t *s, int16_t m1, int16_t m2, int ms)
{
    for (int i = 0; i < ms; i += 20) {
        send(s, FTNM_OP_DRIVE, m1, m2);
        advance(s, 20);
    }
}

static int parse_hex(const char *line, uint8_t *out, int max)
{
    int n = 0;
    const char *p = line;
    while (*p && n < max) {
        unsigned v;
        int used;
        while (*p == ' ') p++;
        if (sscanf(p, "%2x%n", &v, &used) != 1 || used != 2) break;
        out[n++] = (uint8_t)v;
        p += used;
    }
    return n;
}

/* --------------------------------------------------------------- tests */

static void test_crc_and_golden(void)
{
    g_test = "crc_golden";
    CHECK_EQ(ftnm_crc8((const uint8_t *)"123456789", 9), 0xF4);

    static const struct { uint8_t seq, op; int16_t m1, m2; const char *hex; } g[] = {
        {1, FTNM_OP_STOP, 0, 0, "A5 5A 01 01 00 00 00 00 00 F6"},
        {2, FTNM_OP_ARM, 0, 0, "A5 5A 01 02 03 00 00 00 00 2B"},
        {3, FTNM_OP_ZERO, 0, 0, "A5 5A 01 03 02 00 00 00 00 60"},
        {4, FTNM_OP_DRIVE, 160, -160, "A5 5A 01 04 01 A0 00 60 FF E0"},
        {5, FTNM_OP_STOP, 0, 0, "A5 5A 01 05 00 00 00 00 00 52"},
    };
    for (unsigned i = 0; i < sizeof g / sizeof g[0]; i++) {
        uint8_t want[FTNM_CMD_LEN], got[FTNM_CMD_LEN];
        CHECK_EQ(parse_hex(g[i].hex, want, FTNM_CMD_LEN), FTNM_CMD_LEN);
        ftnm_encode_command(got, g[i].seq, g[i].op, g[i].m1, g[i].m2);
        CHECK(memcmp(want, got, FTNM_CMD_LEN) == 0);
    }
    uint8_t tel[FTNM_TEL_LEN];
    CHECK_EQ(parse_hex("5A A5 81 04 5F 84 03 83 FF 64 00 00 07", tel, FTNM_TEL_LEN), FTNM_TEL_LEN);
    CHECK_EQ(ftnm_crc8(&tel[2], 10), tel[12]);
}

static void test_telemetry_golden(void)
{
    g_test = "telemetry_golden";
    /* Real scenario: calibrate, token, ARM(2), ZERO(3), DRIVE(4) +160/-160 */
    sim_t s;
    sim_init(&s);
    calibrate(&s);
    give_token(&s);
    send_seq(&s, 2, FTNM_OP_ARM, 0, 0);
    CHECK(s.b.armed);
    send_seq(&s, 3, FTNM_OP_ZERO, 0, 0);
    CHECK(s.b.ack_ok);
    send_seq(&s, 4, FTNM_OP_DRIVE, 160, -160);
    advance(&s, 5);
    /* Measurement state of the golden example (yaw 90.0, gz -12.5, sample 100) */
    s.b.yaw_deg = 90.0;
    s.b.rate_dps = -12.5f;
    s.b.sample_seq = 100;
    uint8_t want[FTNM_TEL_LEN], got[FTNM_TEL_LEN];
    parse_hex("5A A5 81 04 5F 84 03 83 FF 64 00 00 07", want, FTNM_TEL_LEN);
    bridge_telemetry(&s.b, got);
    CHECK_EQ(bridge_flags(&s.b), 0x5F);
    CHECK_EQ(bridge_yaw_0p1(&s.b), 900);
    CHECK(memcmp(want, got, FTNM_TEL_LEN) == 0);
    if (memcmp(want, got, FTNM_TEL_LEN) != 0) {
        printf("  got:");
        for (int i = 0; i < FTNM_TEL_LEN; i++) printf(" %02X", got[i]);
        printf("\n");
    }
}

static void test_parser(void)
{
    sim_t s;
    uint8_t f[FTNM_CMD_LEN];

    g_test = "parser_split";
    sim_init(&s);
    ftnm_encode_command(f, 7, FTNM_OP_STOP, 0, 0);
    feed(&s, f, 4);
    advance(&s, 5);
    feed(&s, f + 4, 6);
    CHECK_EQ(s.b.rx_good, 1);
    CHECK_EQ(s.b.ack_seq, 7);
    CHECK(s.b.ack_ok);

    g_test = "parser_garbage";
    sim_init(&s);
    {
        uint8_t junk[] = {0x00, 0xFF, 0x5A, 0x12, 0xA5, 0x00, 0x5A};
        feed(&s, junk, sizeof junk);
        ftnm_encode_command(f, 9, FTNM_OP_STOP, 0, 0);
        feed(&s, f, FTNM_CMD_LEN);
        CHECK_EQ(s.b.rx_good, 1);
        CHECK_EQ(s.b.ack_seq, 9);
    }

    g_test = "parser_A5A55A";
    sim_init(&s);
    {
        uint8_t a5 = 0xA5;
        feed(&s, &a5, 1);
        ftnm_encode_command(f, 11, FTNM_OP_STOP, 0, 0);
        feed(&s, f, FTNM_CMD_LEN);
        CHECK_EQ(s.b.rx_good, 1);
        CHECK_EQ(s.b.ack_seq, 11);
        CHECK_EQ(s.b.rx_bad, 0);
    }

    g_test = "parser_bad_crc";
    sim_init(&s);
    ftnm_encode_command(f, 12, FTNM_OP_STOP, 0, 0);
    f[9] ^= 0x01;
    feed(&s, f, FTNM_CMD_LEN);
    CHECK_EQ(s.b.rx_good, 0);
    CHECK_EQ(s.b.rx_bad, 1);
    CHECK_EQ(s.b.ack_seq, 0);
    ftnm_encode_command(f, 13, FTNM_OP_STOP, 0, 0);
    feed(&s, f, FTNM_CMD_LEN);
    CHECK_EQ(s.b.rx_good, 1);
    CHECK_EQ(s.b.ack_seq, 13);

    g_test = "parser_wrong_type";
    sim_init(&s);
    ftnm_encode_command(f, 14, FTNM_OP_STOP, 0, 0);
    f[2] = 0x81;
    f[9] = ftnm_crc8(&f[2], 7);
    feed(&s, f, FTNM_CMD_LEN);
    CHECK_EQ(s.b.rx_good, 0);
    CHECK_EQ(s.b.rx_bad, 1);
    CHECK_EQ(s.b.ack_seq, 0);

    g_test = "parser_half_frame_timeout";
    sim_init(&s);
    ftnm_encode_command(f, 15, FTNM_OP_STOP, 0, 0);
    feed(&s, f, 5);
    s.t += MS(FTNM_HALF_FRAME_TIMEOUT_MS + 1);
    feed(&s, f + 5, 5);          /* tail after timeout: must not complete */
    CHECK_EQ(s.b.rx_good, 0);
    CHECK_EQ(s.b.rx_bad, 1);
    feed(&s, f, FTNM_CMD_LEN);   /* a fresh full frame is fine */
    CHECK_EQ(s.b.rx_good, 1);
    CHECK_EQ(s.b.ack_seq, 15);
    /* timeout detected by bridge_tick with no further bytes */
    feed(&s, f, 3);
    advance(&s, 30);
    CHECK_EQ(s.b.rx_len, 0);
    CHECK_EQ(s.b.rx_bad, 2);
    /* a 19 ms inter-byte gap is still accepted */
    ftnm_encode_command(f, 16, FTNM_OP_STOP, 0, 0);
    feed(&s, f, 5);
    s.t += MS(FTNM_HALF_FRAME_TIMEOUT_MS - 1);
    feed(&s, f + 5, 5);
    CHECK_EQ(s.b.rx_good, 2);
}

static void test_calibration(void)
{
    sim_t s;
    g_test = "cal_pass";
    sim_init(&s);
    CHECK(s.b.calibrating);
    CHECK(!s.b.cal_ok);
    s.raw = 66;   /* ~1 dps bias, well inside 15 dps */
    advance(&s, 2100);
    CHECK(s.b.cal_ok);
    CHECK(!s.b.calibrating);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    CHECK(s.b.bias_dps > 1.0 && s.b.bias_dps < 1.02);
    CHECK_EQ(bridge_yaw_0p1(&s.b), 0);   /* bias removed -> no drift */

    g_test = "cal_fail_mean";
    sim_init(&s);
    s.raw = (int16_t)(16 * 65.6);   /* 16 dps > 15 */
    advance(&s, 2100);
    CHECK(!s.b.cal_ok);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_CAL_REJECTED);
    CHECK(bridge_flags(&s.b) & FTNM_FLAG_FAULT_LATCHED);

    g_test = "cal_fail_sd";
    sim_init(&s);
    for (int i = 0; i < 200; i++) {
        s.t += MS(10);
        /* +/-3 dps alternating: mean 0, SD 3 > 2 */
        bridge_imu_sample(&s.b, (int16_t)((i & 1) ? 197 : -197), true, s.t);
    }
    CHECK(!s.b.cal_ok);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_CAL_REJECTED);

    g_test = "cal_sd_ok";
    sim_init(&s);
    for (int i = 0; i < 200; i++) {
        s.t += MS(10);
        bridge_imu_sample(&s.b, (int16_t)((i & 1) ? 98 : -98), true, s.t);  /* SD 1.5 */
    }
    CHECK(s.b.cal_ok);

    g_test = "cal_restart_after_clear";
    sim_init(&s);
    s.raw = 2000;
    advance(&s, 2100);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_CAL_REJECTED);
    give_token(&s);
    send(&s, FTNM_OP_CLEAR_FAULT, 0, 0);
    CHECK(s.b.ack_ok);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    CHECK(s.b.calibrating);
    s.raw = 0;
    advance(&s, 2100);
    CHECK(s.b.cal_ok);
    CHECK(!s.b.armed);

    g_test = "cal_skips_invalid";
    sim_init(&s);
    for (int i = 0; i < 199; i++) { s.t += MS(10); bridge_imu_sample(&s.b, 0, true, s.t); }
    s.t += MS(10); bridge_imu_sample(&s.b, 0, false, s.t);
    s.t += MS(10); bridge_imu_sample(&s.b, 32700, true, s.t);
    CHECK(s.b.calibrating);
    s.t += MS(10); bridge_imu_sample(&s.b, 0, true, s.t);
    CHECK(s.b.cal_ok);
}

static void test_yaw(void)
{
    sim_t s;
    bridge_cfg_t cfg;

    g_test = "yaw_integration";
    sim_init(&s);
    calibrate(&s);
    s.raw = 656;   /* 10.0 dps */
    /* first sample at new rate integrates trapezoid with prev 0; run 1 s */
    {
        double y0;
        advance(&s, 10);      /* one transition sample */
        y0 = s.b.yaw_deg;
        advance(&s, 1000);    /* 100 more samples at 10 dps */
        double dy = s.b.yaw_deg - y0;
        CHECK(dy > 9.99 && dy < 10.01);
        CHECK_EQ(bridge_flags(&s.b) & FTNM_FLAG_IMU_VALID, FTNM_FLAG_IMU_VALID);
        uint8_t tel[FTNM_TEL_LEN];
        bridge_telemetry(&s.b, tel);
        CHECK_EQ((int16_t)(tel[7] | (tel[8] << 8)), 100);   /* gz 10.0 dps */
    }

    g_test = "yaw_sign_flip";
    bridge_default_cfg(&cfg);
    cfg.yaw_sign = -1;
    sim_init_cfg(&s, &cfg);
    calibrate(&s);
    s.raw = 656;
    advance(&s, 10);
    {
        double y0 = s.b.yaw_deg;
        advance(&s, 1000);
        double dy = s.b.yaw_deg - y0;
        CHECK(dy < -9.99 && dy > -10.01);
        CHECK(s.b.rate_dps < -9.99f);
    }

    g_test = "yaw_gap_not_integrated";
    sim_init(&s);
    calibrate(&s);
    {
        int64_t t = s.t;
        bridge_imu_sample(&s.b, 656, true, t + MS(10));
        double y1 = s.b.yaw_deg;
        bridge_imu_sample(&s.b, 656, true, t + MS(10) + MS(FTNM_ESP_IMU_STALE_MS + 10));
        CHECK(s.b.yaw_deg == y1);   /* 40 ms gap skipped */
        bridge_imu_sample(&s.b, 656, true, t + MS(60));
        CHECK(s.b.yaw_deg > y1 + 0.09 && s.b.yaw_deg < y1 + 0.11);   /* 10 ms at 10 dps */
        double y2 = s.b.yaw_deg;
        bridge_imu_sample(&s.b, 656, false, t + MS(70));   /* invalid resets prev */
        bridge_imu_sample(&s.b, 656, true, t + MS(80));
        CHECK(s.b.yaw_deg == y2);
        bridge_imu_sample(&s.b, 32700, true, t + MS(90));  /* saturation invalid */
        bridge_imu_sample(&s.b, 656, true, t + MS(100));
        CHECK(s.b.yaw_deg == y2);
    }

    g_test = "imu_valid_flag_stale";
    sim_init(&s);
    calibrate(&s);
    CHECK(bridge_flags(&s.b) & FTNM_FLAG_IMU_VALID);
    s.imu_on = false;
    advance(&s, FTNM_ESP_IMU_STALE_MS + 15);
    CHECK(!(bridge_flags(&s.b) & FTNM_FLAG_IMU_VALID));
}

static void test_drive_rejections(void)
{
    sim_t s;
    g_test = "drive_not_calibrated";
    sim_init(&s);
    give_token(&s);
    send(&s, FTNM_OP_ARM, 0, 0);
    CHECK(!s.b.ack_ok);
    CHECK(!s.b.armed);
    send(&s, FTNM_OP_DRIVE, 100, 100);
    CHECK(!s.b.ack_ok);
    advance(&s, 10);
    CHECK(all_off(&s));

    g_test = "drive_not_armed";
    sim_init(&s);
    calibrate(&s);
    send(&s, FTNM_OP_DRIVE, 100, 100);
    CHECK(!s.b.ack_ok);
    advance(&s, 10);
    CHECK(all_off(&s));
    CHECK_EQ(s.b.cmd_m1, 0);

    g_test = "drive_not_calibrated_but_armed_state";
    armed_sim(&s);
    s.b.cal_ok = false;   /* defensive: armed but CAL_OK lost */
    send(&s, FTNM_OP_DRIVE, 100, 0);
    CHECK(!s.b.ack_ok);

    g_test = "drive_seq";
    armed_sim(&s);
    CHECK(s.b.armed);
    send_seq(&s, 10, FTNM_OP_DRIVE, 50, 0);
    CHECK(s.b.ack_ok);
    send_seq(&s, 10, FTNM_OP_DRIVE, 60, 0);   /* duplicate */
    CHECK(!s.b.ack_ok);
    CHECK_EQ(s.b.ack_seq, 10);
    CHECK_EQ(s.b.cmd_m1, 50);
    send_seq(&s, 9, FTNM_OP_DRIVE, 60, 0);    /* old */
    CHECK(!s.b.ack_ok);
    send_seq(&s, (uint8_t)(10 + 128), FTNM_OP_DRIVE, 60, 0);   /* 128 ahead = old */
    CHECK(!s.b.ack_ok);
    send_seq(&s, (uint8_t)(10 + 127), FTNM_OP_DRIVE, 60, 0);   /* 127 ahead = new */
    CHECK(s.b.ack_ok);
    CHECK_EQ(s.b.cmd_m1, 60);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    /* wraparound 255 -> 0 */
    s.b.last_drive_seq = 255;
    send_seq(&s, 0, FTNM_OP_DRIVE, 70, 0);
    CHECK(s.b.ack_ok);

    g_test = "drive_imu_stale";
    armed_sim(&s);
    s.imu_on = false;
    advance(&s, FTNM_ESP_IMU_STALE_MS + 15);
    send(&s, FTNM_OP_DRIVE, 100, 0);
    CHECK(!s.b.ack_ok);
    advance(&s, 10);
    CHECK(all_off(&s));
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);   /* not moving -> no fault */

    g_test = "drive_out_of_range_idle";
    armed_sim(&s);
    send(&s, FTNM_OP_DRIVE, FTNM_DUTY_MAX + 1, 0);
    CHECK(!s.b.ack_ok);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    send(&s, FTNM_OP_DRIVE, -32768, 0);
    CHECK(!s.b.ack_ok);
    send(&s, FTNM_OP_DRIVE, FTNM_DUTY_MAX, -FTNM_DUTY_MAX);
    CHECK(s.b.ack_ok);
}

static void test_arm_auth(void)
{
    sim_t s;
    g_test = "arm_needs_token";
    sim_init(&s);
    calibrate(&s);
    send(&s, FTNM_OP_ARM, 0, 0);
    CHECK(!s.b.ack_ok);
    CHECK(!s.b.armed);

    g_test = "arm_short_press";
    bridge_button(&s.b, true, s.t);
    advance(&s, 900);
    bridge_button(&s.b, false, s.t);
    CHECK(!s.b.auth);
    send(&s, FTNM_OP_ARM, 0, 0);
    CHECK(!s.b.armed);

    g_test = "arm_held_not_released";
    bridge_button(&s.b, true, s.t);
    advance(&s, 1500);
    send(&s, FTNM_OP_ARM, 0, 0);
    CHECK(!s.b.armed);   /* token only on release */
    bridge_button(&s.b, false, s.t);
    CHECK(s.b.auth);
    send(&s, FTNM_OP_ARM, 0, 0);
    CHECK(s.b.ack_ok);
    CHECK(s.b.armed);
    CHECK(!s.b.auth);    /* consumed */
    CHECK(bridge_flags(&s.b) & FTNM_FLAG_ARMED);

    g_test = "arm_token_single_use";
    send(&s, FTNM_OP_STOP, 0, 0);
    CHECK(!s.b.armed);
    send(&s, FTNM_OP_ARM, 0, 0);
    CHECK(!s.b.ack_ok);
    CHECK(!s.b.armed);

    g_test = "arm_token_expires";
    give_token(&s);
    advance(&s, 10005);
    CHECK(!s.b.auth);
    send(&s, FTNM_OP_ARM, 0, 0);
    CHECK(!s.b.armed);
    give_token(&s);
    advance(&s, 9000);
    send(&s, FTNM_OP_ARM, 0, 0);
    CHECK(s.b.armed);
}

static void test_stop(void)
{
    sim_t s;
    g_test = "stop_always";
    sim_init(&s);
    send_seq(&s, 77, FTNM_OP_STOP, 0, 0);
    CHECK(s.b.ack_ok);
    CHECK_EQ(s.b.ack_seq, 77);
    send_seq(&s, 77, FTNM_OP_STOP, 0, 0);   /* duplicate seq still OK */
    CHECK(s.b.ack_ok);

    g_test = "stop_while_moving";
    armed_sim(&s);
    drive_for(&s, 100, 100, 200);
    {
        int16_t m1, m2; bool r;
        outs(&s, &m1, &m2, &r);
        CHECK_EQ(m1, 100);
        CHECK_EQ(m2, 100);
        CHECK(r);
    }
    uint8_t old = s.b.last_drive_seq;
    send_seq(&s, old, FTNM_OP_STOP, 0, 0);   /* old seq STOP still works */
    CHECK(s.b.ack_ok);
    CHECK(!s.b.armed);
    CHECK(all_off(&s));
    advance(&s, 10);
    CHECK(all_off(&s));
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    send(&s, FTNM_OP_DRIVE, 100, 100);
    CHECK(!s.b.ack_ok);   /* disarmed */
    CHECK(all_off(&s));

    g_test = "stop_during_fault";
    armed_sim(&s);
    bridge_motor_error(&s.b);
    send(&s, FTNM_OP_STOP, 0, 0);
    CHECK(s.b.ack_ok);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_MOTOR_ERROR);   /* STOP doesn't clear */
}

static void test_safety_faults(void)
{
    sim_t s;
    int16_t m1, m2; bool r;

    g_test = "lease_timeout";
    armed_sim(&s);
    drive_for(&s, 80, 0, 100);
    outs(&s, &m1, &m2, &r);
    CHECK_EQ(m1, 80);
    advance(&s, FTNM_ESP_COMMAND_LEASE_MS - 30);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    advance(&s, 40);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_COMM_TIMEOUT);
    CHECK(all_off(&s));
    CHECK(!s.b.armed);

    g_test = "unknown_op";
    sim_init(&s);
    send(&s, 9, 0, 0);                  /* idle: rejected only */
    CHECK(!s.b.ack_ok);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    armed_sim(&s);
    send(&s, FTNM_OP_DRIVE, 80, 0);
    send(&s, 9, 0, 0);                  /* moving: PROTOCOL fault */
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_PROTOCOL);
    CHECK(all_off(&s));

    g_test = "lease_not_refreshed_by_non_drive";
    armed_sim(&s);
    send(&s, FTNM_OP_DRIVE, 80, 0);
    for (int i = 0; i < 12; i++) {
        send_seq(&s, s.b.last_drive_seq, FTNM_OP_DRIVE, 80, 0);   /* duplicates */
        send(&s, FTNM_OP_ZERO, 0, 0);
        advance(&s, 20);
    }
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_COMM_TIMEOUT);

    g_test = "imu_stale_moving";
    armed_sim(&s);
    drive_for(&s, 80, 0, 100);
    s.imu_on = false;
    drive_for(&s, 80, 0, 60);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_IMU_FAULT);
    CHECK(all_off(&s));

    g_test = "imu_fault_clear_recalibrates";
    s.imu_on = true;
    give_token(&s);
    send(&s, FTNM_OP_CLEAR_FAULT, 0, 0);
    CHECK(s.b.ack_ok);
    CHECK(s.b.calibrating);
    CHECK(!s.b.cal_ok);
    CHECK(!s.b.armed);

    g_test = "motion_time_limit";
    armed_sim(&s);
    drive_for(&s, 80, 0, FTNM_ESP_MAX_MOTION_MS - 100);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    drive_for(&s, 80, 0, 200);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_MOTION_TIME_LIMIT);
    CHECK(all_off(&s));

    /* Continuous-motion semantics (decision D29, 2026-12-17): a pause shorter than
       motion_rest_ms still counts as continuous motion; a real rest resets the timer. */
    g_test = "motion_time_short_pause_counts";
    armed_sim(&s);
    drive_for(&s, 80, 0, 1200);
    send(&s, FTNM_OP_DRIVE, 0, 0);   /* pause < motion_rest_ms, still armed */
    advance(&s, 100);
    CHECK(s.b.armed);
    drive_for(&s, 80, 0, 1000);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_MOTION_TIME_LIMIT);
    CHECK(all_off(&s));

    g_test = "motion_time_resets_after_rest";
    armed_sim(&s);
    drive_for(&s, 80, 0, 1600);
    for (int i = 0; i < 30; i++) { send(&s, FTNM_OP_DRIVE, 0, 0); advance(&s, 20); }  /* 600 ms at rest */
    CHECK(s.b.armed);
    drive_for(&s, 80, 0, 1600);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    CHECK(s.b.armed);
    drive_for(&s, 80, 0, 600);        /* 2.2 s continuous -> limit */
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_MOTION_TIME_LIMIT);

    g_test = "arm_session_expires_idle";
    armed_sim(&s);
    for (int i = 0; i < (FTNM_ESP_ARM_SESSION_MS / 20) - 50; i++) { send(&s, FTNM_OP_DRIVE, 0, 0); advance(&s, 20); }
    CHECK(s.b.armed);
    for (int i = 0; i < 100; i++) { send(&s, FTNM_OP_DRIVE, 0, 0); advance(&s, 20); }
    CHECK(!s.b.armed);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    send(&s, FTNM_OP_DRIVE, 80, 0);   /* refused: authorisation expired */
    advance(&s, 20);
    CHECK(all_off(&s));
    CHECK(!s.b.ack_ok);

    g_test = "arm_session_expires_moving";
    armed_sim(&s);
    for (int k = 0; k < 12; k++) {    /* 1.5 s moves + 0.5 s rests: never 2 s continuous */
        drive_for(&s, 80, 0, 1500);
        for (int i = 0; i < 25; i++) { send(&s, FTNM_OP_DRIVE, 0, 0); advance(&s, 20); }
    }
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    drive_for(&s, 80, 0, 1500);       /* crosses 30 s while moving */
    drive_for(&s, 80, 0, 1500);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_MOTION_TIME_LIMIT);
    CHECK(all_off(&s));

    g_test = "local_stop";
    armed_sim(&s);
    drive_for(&s, 80, 80, 200);
    bridge_button(&s.b, true, s.t);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_LOCAL_STOP);
    CHECK(all_off(&s));
    advance(&s, 1200);
    bridge_button(&s.b, false, s.t);
    CHECK(!s.b.auth);   /* press that stopped motion is not an authorization */

    g_test = "local_stop_held_button";
    armed_sim(&s);
    bridge_button(&s.b, true, s.t);   /* held before motion starts */
    send(&s, FTNM_OP_DRIVE, 80, 0);
    advance(&s, 10);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_LOCAL_STOP);
    CHECK(all_off(&s));

    g_test = "fault_latched_until_clear";
    armed_sim(&s);
    drive_for(&s, 80, 0, 100);
    bridge_motor_error(&s.b);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_MOTOR_ERROR);
    CHECK(all_off(&s));
    advance(&s, 1000);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_MOTOR_ERROR);
    send(&s, FTNM_OP_DRIVE, 80, 0);
    CHECK(!s.b.ack_ok);
    give_token(&s);
    send(&s, FTNM_OP_ARM, 0, 0);       /* ARM refused while faulted */
    CHECK(!s.b.ack_ok);
    CHECK(s.b.auth);                   /* token not consumed by refused ARM */
    send(&s, FTNM_OP_CLEAR_FAULT, 0, 0);
    CHECK(s.b.ack_ok);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    CHECK(!s.b.armed);
    CHECK(s.b.cal_ok);                 /* MOTOR_ERROR does not recalibrate */
    send(&s, FTNM_OP_DRIVE, 80, 0);
    CHECK(!s.b.ack_ok);
    send(&s, FTNM_OP_ARM, 0, 0);       /* needs a new token */
    CHECK(!s.b.armed);
    give_token(&s);
    send(&s, FTNM_OP_ARM, 0, 0);
    CHECK(s.b.armed);

    g_test = "clear_fault_needs_token";
    armed_sim(&s);
    bridge_motor_error(&s.b);
    send(&s, FTNM_OP_CLEAR_FAULT, 0, 0);
    CHECK(!s.b.ack_ok);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_MOTOR_ERROR);

    g_test = "protocol_out_of_range_moving";
    armed_sim(&s);
    drive_for(&s, 80, 0, 60);
    send(&s, FTNM_OP_DRIVE, FTNM_DUTY_MAX + 1, 0);
    CHECK(!s.b.ack_ok);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_PROTOCOL);
    CHECK(all_off(&s));

    g_test = "angle_overflow";
    armed_sim(&s);
    s.b.yaw_deg = FTNM_YAW_ABS_MAX / 10.0 - 0.05;
    s.raw = 656 * 5;   /* 50 dps */
    advance(&s, 50);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_ANGLE_OVERFLOW);
    CHECK(!s.b.armed);
    {
        uint8_t tel[FTNM_TEL_LEN];
        bridge_telemetry(&s.b, tel);
        CHECK_EQ(tel[11], FTNM_FAULT_ANGLE_OVERFLOW);
        CHECK(tel[4] & FTNM_FLAG_FAULT_LATCHED);
        CHECK_EQ(ftnm_crc8(&tel[2], 10), tel[12]);
    }
}

static void test_outputs_timing(void)
{
    sim_t s;
    int16_t m1, m2; bool r;

    g_test = "relay_before_m2";
    armed_sim(&s);
    send(&s, FTNM_OP_DRIVE, 0, 120);
    outs(&s, &m1, &m2, &r);
    CHECK(r);
    CHECK_EQ(m2, 0);
    {
        int64_t closed = s.b.relay_on_us;
        int ok_hold = 1;
        while (s.t - closed < MS(95)) {
            send(&s, FTNM_OP_DRIVE, 0, 120);
            advance(&s, 5);
            outs(&s, &m1, &m2, &r);
            if (s.t - closed < MS(FTNM_ESP_COMMAND_LEASE_MS) && s.t - closed < MS(100))
                if (m2 != 0 || !r) ok_hold = 0;
        }
        CHECK(ok_hold);
        advance(&s, 10);
        send(&s, FTNM_OP_DRIVE, 0, 120);
        outs(&s, &m1, &m2, &r);
        CHECK_EQ(m2, 120);
        CHECK(r);
    }
    send(&s, FTNM_OP_DRIVE, 0, 0);
    outs(&s, &m1, &m2, &r);
    CHECK_EQ(m2, 0);
    CHECK(!r);

    g_test = "m1_no_relay";
    armed_sim(&s);
    send(&s, FTNM_OP_DRIVE, 90, 0);
    outs(&s, &m1, &m2, &r);
    CHECK_EQ(m1, 90);   /* M1 is not behind the relay */
    CHECK(!r);

    g_test = "relay_not_toggled_by_heartbeat";
    armed_sim(&s);
    drive_for(&s, 0, 100, 300);
    {
        int64_t on = s.b.relay_on_us;
        drive_for(&s, 0, 100, 100);
        CHECK(s.b.relay_on_us == on);
        CHECK(s.b.relay);
    }

    g_test = "dir_flip_pause";
    armed_sim(&s);
    drive_for(&s, 100, 0, 60);
    outs(&s, &m1, &m2, &r);
    CHECK_EQ(m1, 100);
    send(&s, FTNM_OP_DRIVE, -100, 0);
    outs(&s, &m1, &m2, &r);
    CHECK_EQ(m1, 0);
    {
        int64_t flip = s.t;
        int ok_hold = 1;
        while (s.t - flip < MS(95)) {
            send(&s, FTNM_OP_DRIVE, -100, 0);
            advance(&s, 5);
            outs(&s, &m1, &m2, &r);
            if (s.t - flip < MS(100) && m1 != 0) ok_hold = 0;
        }
        CHECK(ok_hold);
        advance(&s, 10);
        send(&s, FTNM_OP_DRIVE, -100, 0);
        outs(&s, &m1, &m2, &r);
        CHECK_EQ(m1, -100);
    }

    g_test = "dir_flip_after_long_stop_no_pause";
    armed_sim(&s);
    drive_for(&s, 100, 0, 40);
    drive_for(&s, 0, 0, 200);
    send(&s, FTNM_OP_DRIVE, -100, 0);
    outs(&s, &m1, &m2, &r);
    CHECK_EQ(m1, -100);

    g_test = "dir_flip_via_zero_short";
    armed_sim(&s);
    drive_for(&s, 100, 0, 40);
    send(&s, FTNM_OP_DRIVE, 0, 0);
    advance(&s, 20);
    send(&s, FTNM_OP_DRIVE, -100, 0);
    outs(&s, &m1, &m2, &r);
    CHECK_EQ(m1, 0);   /* still inside pause from the stop */

    g_test = "zero_only_when_off";
    armed_sim(&s);
    s.b.yaw_deg = 12.3;
    send(&s, FTNM_OP_DRIVE, 80, 0);
    send(&s, FTNM_OP_ZERO, 0, 0);
    CHECK(!s.b.ack_ok);
    CHECK(s.b.yaw_deg > 12.0);
    send(&s, FTNM_OP_STOP, 0, 0);
    send(&s, FTNM_OP_ZERO, 0, 0);
    CHECK(s.b.ack_ok);
    CHECK_EQ(bridge_yaw_0p1(&s.b), 0);

    g_test = "power_on_defaults";
    sim_init(&s);
    CHECK(all_off(&s));
    CHECK(!s.b.armed);
    CHECK(!s.b.cal_ok);
    CHECK_EQ(bridge_fault(&s.b), FTNM_FAULT_NONE);
    CHECK_EQ(bridge_flags(&s.b), 0);
    advance(&s, 50);
    CHECK(all_off(&s));
    CHECK_EQ(bridge_sizeof(), (int)sizeof(bridge_t));
    {
        bridge_cfg_t c;
        bridge_default_cfg(&c);
        CHECK_EQ(c.lease_ms, 200);
        CHECK_EQ(c.imu_stale_ms, 30);
        CHECK_EQ(c.max_motion_ms, 2000);
        CHECK_EQ(c.duty_max, 160);
        CHECK_EQ(c.yaw_sign, 1);
        CHECK_EQ(c.cal_samples, 200);
        CHECK_EQ(c.dir_pause_ms, 100);
        CHECK_EQ(c.relay_settle_ms, 100);
        CHECK_EQ(c.auth_hold_ms, 1000);
        CHECK_EQ(c.auth_valid_ms, 10000);
    }

    g_test = "ack_flag";
    armed_sim(&s);
    CHECK(bridge_flags(&s.b) & FTNM_FLAG_ACK_OK);
    send(&s, FTNM_OP_ARM, 0, 0);   /* no token -> rejected */
    CHECK(!(bridge_flags(&s.b) & FTNM_FLAG_ACK_OK));
}

int main(void)
{
    test_crc_and_golden();
    test_telemetry_golden();
    test_parser();
    test_calibration();
    test_yaw();
    test_drive_rejections();
    test_arm_auth();
    test_stop();
    test_safety_faults();
    test_outputs_timing();
    printf("HOST_TEST SUMMARY: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
