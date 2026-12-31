/*
 * BMI160 access for the Romeo bridge (I2C SDA GPIO5 / SCL GPIO6, 100 kHz).
 * Init/read sequence reused from the proven B004 firmware
 * (reference/B004/firmware_main.c: sensor_init / read_raw).
 * NOT YET COMPILED (no ESP-IDF on the development PC).
 */
#ifndef IMU_BMI160_H
#define IMU_BMI160_H

#include <stdbool.h>
#include <stdint.h>

#define IMU_GYRO_LSB_PER_DPS 65.6f   /* +/-500 dps, B004 config 0x43=0x02 */

/* Create the I2C bus, probe 0x69 then 0x68, check chip id 0xD1, reset,
 * power up acc+gyro, configure and read back. Returns false on any failure. */
bool imu_init(void);

/* Read status (DRDY) then 12 bytes from 0x0C: gx,gy,gz,ax,ay,az (LE int16).
 * Returns false on I2C error or data not ready. */
bool imu_read(int16_t raw[6]);

uint8_t imu_address(void);
const char *imu_last_error(void);

#endif
