/*
 * Romeo FPGA bridge - ESP32-C3 firmware entry point.
 *
 * ***************************************************************************
 * *  NOT YET COMPILED. ESP-IDF is not installed on the PC where this was    *
 * *  written; it targets ESP-IDF v6.x APIs as used by romeo_hw_check_v2 and *
 * *  B004. Expect to fix small API differences on the first build.          *
 * *                                                                          *
 * *  UART1 pins TX=GPIO21 / RX=GPIO20 are CANDIDATES (vendor silkscreen),   *
 * *  NOT verified on this board. Check uart_set_pin() against the local     *
 * *  IDF header before trusting it.                                         *
 * *                                                                          *
 * *  FIRST RUNS: motors DISCONNECTED or wheels LIFTED, battery switch within *
 * *  reach. BOOT is a local stop, not a certified emergency stop.           *
 * ***************************************************************************
 *
 * ROLE BOUNDARY: this firmware never decides a normal stop angle. The Hack
 * program on the FPGA decides; bridge_core only validates commands and
 * removes motion permission on faults (see bridge_core.h).
 *
 * Tasks:
 *   control_task (prio 6, 5 ms): UART RX -> bridge_rx_byte, BOOT -> bridge_button,
 *       bridge_tick, bridge_outputs -> motor_apply (failure -> bridge_motor_error +
 *       motor_stop_all), telemetry every 20 ms on UART1, LEDs.
 *   imu_task (prio 5, 10 ms absolute schedule): BMI160 read -> bridge_imu_sample.
 *   log_task (prio 1, 100 ms): CSV line on the USB Serial/JTAG console:
 *       t_us,seq,flags,fault,yaw_0p1,rate_0p1,cmd_m1,cmd_m2,out_m1,out_m2,relay,rx_good,rx_bad
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_err.h"

#include "bridge_core.h"
#include "imu_bmi160.h"
#include "motor.h"

#define RED_LED GPIO_NUM_4
#define GREEN_LED GPIO_NUM_3
#define BOOT_PIN GPIO_NUM_9          /* active low, internal pull-up */

#define LINK_UART UART_NUM_1
#define LINK_TX GPIO_NUM_21          /* CANDIDATE, unverified */
#define LINK_RX GPIO_NUM_20          /* CANDIDATE, unverified */
#define UART_RX_BUF 256
#define UART_TX_BUF 256

#define CONTROL_PERIOD_MS 5
#define LOG_PERIOD_MS 100

static bridge_t s_bridge;
static SemaphoreHandle_t s_lock;
static bool s_uart_ok, s_imu_ok, s_motor_init_ok;

static void lock(void) { xSemaphoreTake(s_lock, portMAX_DELAY); }
static void unlock(void) { xSemaphoreGive(s_lock); }

static void led_init(gpio_num_t pin)
{
    gpio_set_level(pin, 0);
    gpio_config_t c = {.pin_bit_mask = 1ULL << pin, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&c);
    gpio_set_level(pin, 0);
}

static bool uart_link_init(void)
{
    uart_config_t cfg = {
        .baud_rate = FTNM_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(LINK_UART, UART_RX_BUF, UART_TX_BUF, 0, NULL, 0) != ESP_OK) return false;
    if (uart_param_config(LINK_UART, &cfg) != ESP_OK) return false;
    /* Verify the prototype in the local IDF header (handoff 5.2 warning). */
    if (uart_set_pin(LINK_UART, LINK_TX, LINK_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK)
        return false;
    return true;
}

static void imu_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        /* Absolute 10 ms schedule (B004 style): no catch-up bursts. */
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(FTNM_IMU_PERIOD_MS));
        int16_t raw[6] = {0};
        bool ok = false;
        int64_t t0 = esp_timer_get_time();
        if (s_imu_ok) ok = imu_read(raw);
        int64_t t = (t0 + esp_timer_get_time()) / 2;   /* mid-read timestamp */
        lock();
        bridge_imu_sample(&s_bridge, raw[2], ok, t);
        unlock();
        if (xTaskGetTickCount() - wake > pdMS_TO_TICKS(3 * FTNM_IMU_PERIOD_MS))
            wake = xTaskGetTickCount();   /* badly late: resync, gap is not integrated */
    }
}

static void control_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    int64_t next_tel = esp_timer_get_time();
    bool seen_release = false;   /* BOOT held at power-up never counts */
    uint8_t rx[64];
    for (;;) {
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
        int64_t now = esp_timer_get_time();
        int n = s_uart_ok ? uart_read_bytes(LINK_UART, rx, sizeof rx, 0) : 0;
        bool pressed = gpio_get_level(BOOT_PIN) == 0;
        if (!pressed) seen_release = true;

        int16_t m1, m2;
        bool relay;
        uint8_t tel[FTNM_TEL_LEN];
        bool send_tel = false;
        lock();
        for (int i = 0; i < n; i++) bridge_rx_byte(&s_bridge, rx[i], now);
        if (seen_release) bridge_button(&s_bridge, pressed, now);
        bridge_tick(&s_bridge, now);
        bridge_outputs(&s_bridge, &m1, &m2, &relay);
        unlock();

        if (!motor_apply(m1, m2, relay)) {
            lock();
            bridge_motor_error(&s_bridge);
            unlock();
            motor_stop_all();
        }

        lock();
        if (now >= next_tel) {
            bridge_telemetry(&s_bridge, tel);
            send_tel = true;
            next_tel += (int64_t)FTNM_TELEMETRY_PERIOD_MS * 1000;
            if (next_tel < now) next_tel = now + (int64_t)FTNM_TELEMETRY_PERIOD_MS * 1000;
        }
        uint8_t flags = bridge_flags(&s_bridge);
        uint8_t fault = bridge_fault(&s_bridge);
        unlock();

        if (send_tel && s_uart_ok) uart_write_bytes(LINK_UART, tel, FTNM_TEL_LEN);
        bool green = (flags & FTNM_FLAG_CAL_OK) && fault == FTNM_FAULT_NONE;
        bool red = fault != FTNM_FAULT_NONE || !s_imu_ok || !s_uart_ok || !s_motor_init_ok;
        gpio_set_level(GREEN_LED, green);
        gpio_set_level(RED_LED, red);
    }
}

static void log_task(void *arg)
{
    (void)arg;
    puts("t_us,seq,flags,fault,yaw_0p1,rate_0p1,cmd_m1,cmd_m2,out_m1,out_m2,relay,rx_good,rx_bad");
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(LOG_PERIOD_MS));
        lock();
        bridge_t b = s_bridge;   /* snapshot, print outside the lock */
        unlock();
        int16_t m1, m2;
        bool relay;
        bridge_outputs(&b, &m1, &m2, &relay);
        double r10 = (double)b.rate_dps * 10.0;
        printf("%lld,%u,0x%02X,%u,%d,%d,%d,%d,%d,%d,%d,%lu,%lu\n",
               (long long)esp_timer_get_time(), (unsigned)b.ack_seq,
               (unsigned)bridge_flags(&b), (unsigned)bridge_fault(&b),
               (int)bridge_yaw_0p1(&b), (int)(r10 >= 0 ? r10 + 0.5 : r10 - 0.5),
               (int)b.cmd_m1, (int)b.cmd_m2, (int)m1, (int)m2, relay ? 1 : 0,
               (unsigned long)b.rx_good, (unsigned long)b.rx_bad);
    }
}

void app_main(void)
{
    /* SAFE INIT ORDER: relay off and motors 0 FIRST, before anything else. */
    s_motor_init_ok = motor_init();
    led_init(RED_LED);
    led_init(GREEN_LED);
    gpio_config_t btn = {.pin_bit_mask = 1ULL << BOOT_PIN, .mode = GPIO_MODE_INPUT,
                         .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&btn);
    gpio_set_level(RED_LED, 1);   /* red until calibrated */

    puts("ROMEO_FPGA_BRIDGE (UNVERIFIED BUILD; wheels lifted / motors disconnected)");
    puts(FTNM_MOTORS_ENABLED ? "MOTOR_OUTPUTS_ENABLED" : "MOTOR_OUTPUTS_DISABLED_BUILD (PWM 0, relay off, always)");
    printf("MOTOR_INIT_%s\n", s_motor_init_ok ? "OK" : "FAIL");

    s_lock = xSemaphoreCreateMutex();
    bridge_cfg_t cfg;
    bridge_default_cfg(&cfg);
    cfg.gyro_lsb_per_dps = IMU_GYRO_LSB_PER_DPS;
    /* cfg.yaw_sign: set to -1 if the hand-rotation sign test shows CCW negative */
    bridge_init(&s_bridge, &cfg, esp_timer_get_time());
    if (!s_motor_init_ok) bridge_motor_error(&s_bridge);

    s_uart_ok = uart_link_init();
    printf("UART1_%s tx=GPIO%d rx=GPIO%d baud=%d (pins CANDIDATE)\n",
           s_uart_ok ? "OK" : "FAIL", (int)LINK_TX, (int)LINK_RX, FTNM_UART_BAUD);

    s_imu_ok = imu_init();
    printf("BMI160_%s addr=0x%02X err=%s\n", s_imu_ok ? "INIT_OK" : "FAIL",
           (unsigned)imu_address(), imu_last_error());
    if (!s_imu_ok) puts("IMU_ERROR: calibration cannot complete; motion inhibited");
    puts("CALIBRATING: keep the robot still for ~2 s");

    xTaskCreate(control_task, "control", 4096, NULL, 6, NULL);
    xTaskCreate(imu_task, "imu", 4096, NULL, 5, NULL);
    xTaskCreate(log_task, "log", 4096, NULL, 1, NULL);
}
