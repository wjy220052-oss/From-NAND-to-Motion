/*
 * BMI160 driver - init/read reused from B004 (reference/B004/firmware_main.c).
 * Only the IMU part is reused; B004's traffic-light code (which drives GPIO7)
 * is deliberately NOT copied: on this robot GPIO7 is the M2 RELAY.
 * NOT YET COMPILED (no ESP-IDF on the development PC).
 */
#include "imu_bmi160.h"

#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"

#define SDA_PIN GPIO_NUM_5
#define SCL_PIN GPIO_NUM_6
#define I2C_TIMEOUT_MS 10

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_imu;
static uint8_t s_addr;
static const char *s_err = "not_initialised";

static void ms(unsigned n)
{
    TickType_t t = pdMS_TO_TICKS(n);
    vTaskDelay(t ? t : 1);
}

static bool rd(uint8_t reg, uint8_t *data, size_t n)
{
    return s_imu && i2c_master_transmit_receive(s_imu, &reg, 1, data, n, I2C_TIMEOUT_MS) == ESP_OK;
}

static bool wr(uint8_t reg, uint8_t val)
{
    uint8_t data[2] = {reg, val};
    bool ok = s_imu && i2c_master_transmit(s_imu, data, 2, I2C_TIMEOUT_MS) == ESP_OK;
    ms(3);
    return ok;
}

bool imu_init(void)
{
    i2c_master_bus_config_t b = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&b, &s_bus) != ESP_OK) { s_err = "bus_init"; return false; }
    s_addr = 0;
    if (i2c_master_probe(s_bus, 0x69, 50) == ESP_OK) s_addr = 0x69;
    else if (i2c_master_probe(s_bus, 0x68, 50) == ESP_OK) s_addr = 0x68;
    if (!s_addr) { s_err = "no_device"; return false; }
    i2c_device_config_t d = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = s_addr,
        .scl_speed_hz = 100000,
    };
    if (i2c_master_bus_add_device(s_bus, &d, &s_imu) != ESP_OK) { s_err = "add_device"; return false; }

    uint8_t id = 0, pmu = 0, cfg[4] = {0};
    if (!rd(0x00, &id, 1) || id != 0xD1) { s_err = "chip_id"; return false; }
    if (!wr(0x7E, 0xB6)) { s_err = "soft_reset"; return false; }
    ms(100);
    if (!wr(0x7E, 0x11)) { s_err = "acc_normal"; return false; }   /* accel normal mode */
    ms(10);
    if (!wr(0x7E, 0x15)) { s_err = "gyr_normal"; return false; }   /* gyro normal mode */
    ms(100);
    /* 200 Hz internal ODR, host reads at ~100 Hz, normal bandwidth, +/-4 g, +/-500 dps */
    if (!wr(0x40, 0x29) || !wr(0x41, 0x05) || !wr(0x42, 0x29) || !wr(0x43, 0x02)) {
        s_err = "config_write"; return false;
    }
    ms(50);
    if (!rd(0x03, &pmu, 1) || (pmu & 0x3c) != 0x14) { s_err = "pmu_status"; return false; }
    if (!rd(0x40, cfg, 4) || cfg[0] != 0x29 || cfg[1] != 0x05 || cfg[2] != 0x29 || cfg[3] != 0x02) {
        s_err = "config_readback"; return false;
    }
    s_err = "none";
    return true;
}

bool imu_read(int16_t raw[6])
{
    uint8_t status = 0, b[12];
    if (!rd(0x1B, &status, 1)) { s_err = "status_i2c"; return false; }
    if ((status & 0xC0) != 0xC0) { s_err = "not_ready"; return false; }
    if (!rd(0x0C, b, sizeof b)) { s_err = "data_i2c"; return false; }
    for (int i = 0; i < 6; i++)
        raw[i] = (int16_t)((uint16_t)b[2 * i] | ((uint16_t)b[2 * i + 1] << 8));
    s_err = "none";
    return true;
}

uint8_t imu_address(void) { return s_addr; }
const char *imu_last_error(void) { return s_err; }
