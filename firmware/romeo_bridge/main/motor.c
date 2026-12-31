/*
 * Motor/relay outputs. Reused from romeo_hw_check_v2 main.c (output(),
 * motors_init(), set_pwm(), stop_all()) and B004 motors_init() preload.
 * NOT YET COMPILED (no ESP-IDF on the development PC).
 * Software cannot prevent reset-time pin behaviour; the relay needs its
 * hardware pull-down and the first runs must be with wheels lifted.
 */
#include "motor.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"

#define M1_PWM GPIO_NUM_0
#define M1_DIR GPIO_NUM_1
#define M2_PWM GPIO_NUM_2
#define M2_DIR GPIO_NUM_10
#define RELAY GPIO_NUM_7          /* M2 relay, active high */
#define M1_FORWARD_LEVEL 0
#define M2_FORWARD_LEVEL 1
#define MODE LEDC_LOW_SPEED_MODE
#define CH_M1 LEDC_CHANNEL_0
#define CH_M2 LEDC_CHANNEL_1
#define DUTY_LIMIT 255            /* 8-bit; bridge_core already limits to duty_max */

static bool s_ledc_ok;

static bool set_pwm(ledc_channel_t ch, unsigned duty)
{
    return ledc_set_duty(MODE, ch, duty) == ESP_OK && ledc_update_duty(MODE, ch) == ESP_OK;
}

/* Preload LOW (or the given level) before enabling the pin as output. */
static bool output_pin(gpio_num_t pin, int level)
{
    bool ok = gpio_set_level(pin, level) == ESP_OK;
    gpio_config_t c = {.pin_bit_mask = 1ULL << pin, .mode = GPIO_MODE_OUTPUT};
    ok = (gpio_config(&c) == ESP_OK) && ok;
    ok = (gpio_set_level(pin, level) == ESP_OK) && ok;
    return ok;
}

bool motor_stop_all(void)
{
    bool a = s_ledc_ok && set_pwm(CH_M1, 0);
    bool b = s_ledc_ok && set_pwm(CH_M2, 0);
    if (!a || !b) {
        ledc_stop(MODE, CH_M1, 0);
        ledc_stop(MODE, CH_M2, 0);
    }
    bool r = gpio_set_level(RELAY, 0) == ESP_OK;
    return a && b && r;
}

bool motor_init(void)
{
    bool ok = true;
    /* 1. relay OFF first (LOW = open) */
    ok = output_pin(RELAY, 0) && ok;
    /* 2. PWM pins LOW before LEDC owns them (B004 preload) */
    ok = (gpio_set_level(M1_PWM, 0) == ESP_OK) && ok;
    ok = (gpio_set_level(M2_PWM, 0) == ESP_OK) && ok;
    /* 3. DIR pins at the forward levels (V2/B004) */
    ok = output_pin(M1_DIR, M1_FORWARD_LEVEL) && ok;
    ok = output_pin(M2_DIR, M2_FORWARD_LEVEL) && ok;
    /* 4. LEDC timer + channels at duty 0; LEDC alone owns GPIO0/2 */
    ledc_timer_config_t t = {
        .speed_mode = MODE, .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = 1000, .clk_cfg = LEDC_AUTO_CLK,
    };
    s_ledc_ok = ledc_timer_config(&t) == ESP_OK;
    ledc_channel_config_t c = {
        .gpio_num = M1_PWM, .speed_mode = MODE, .channel = CH_M1,
        .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0, .intr_type = LEDC_INTR_DISABLE,
    };
    s_ledc_ok = s_ledc_ok && ledc_channel_config(&c) == ESP_OK;
    c.gpio_num = M2_PWM;
    c.channel = CH_M2;
    s_ledc_ok = s_ledc_ok && ledc_channel_config(&c) == ESP_OK;
    ok = s_ledc_ok && ok;
    ok = motor_stop_all() && ok;
    return ok;
}

static bool apply_one(ledc_channel_t ch, gpio_num_t dir_pin, int fwd_level, int16_t duty)
{
    if (duty == 0) return set_pwm(ch, 0);    /* DIR left unchanged while stopped */
    int32_t mag = duty < 0 ? -(int32_t)duty : duty;
    if (mag > DUTY_LIMIT) mag = DUTY_LIMIT;
    int level = duty > 0 ? fwd_level : !fwd_level;
    if (gpio_set_level(dir_pin, level) != ESP_OK) return false;   /* DIR before PWM */
    return set_pwm(ch, (unsigned)mag);
}

bool motor_apply(int16_t m1, int16_t m2, bool relay)
{
    if (!s_ledc_ok) return false;
#if !FTNM_MOTORS_ENABLED
    /* Motors-disabled build (bench stages H02-H04): outputs are forced off here,
       independent of bridge_core, which still runs its full logic and reports it. */
    m1 = 0; m2 = 0; relay = false;
#endif
    bool ok = true;
    if (relay) ok = (gpio_set_level(RELAY, 1) == ESP_OK) && ok;
    ok = apply_one(CH_M1, M1_DIR, M1_FORWARD_LEVEL, m1) && ok;
    ok = apply_one(CH_M2, M2_DIR, M2_FORWARD_LEVEL, m2) && ok;
    if (!relay) ok = (gpio_set_level(RELAY, 0) == ESP_OK) && ok;   /* after PWM 0 */
    return ok;
}
