/* GENERATED from spec/robot_link.json by tools/gen_spec.py - DO NOT EDIT */
#ifndef FTNM_LINK_DEFS_H
#define FTNM_LINK_DEFS_H

#define FTNM_SPEC_VERSION "1.0"
#define FTNM_OP_STOP 0
#define FTNM_OP_DRIVE 1
#define FTNM_OP_ZERO 2
#define FTNM_OP_ARM 3
#define FTNM_OP_CLEAR_FAULT 4
#define FTNM_FLAG_IMU_VALID (1u << 0)
#define FTNM_FLAG_CAL_OK (1u << 1)
#define FTNM_FLAG_ARMED (1u << 2)
#define FTNM_FLAG_MOTOR_ACTIVE (1u << 3)
#define FTNM_FLAG_RELAY_ON (1u << 4)
#define FTNM_FLAG_FAULT_LATCHED (1u << 5)
#define FTNM_FLAG_ACK_OK (1u << 6)
#define FTNM_FLAG_OLED_OK (1u << 7)
#define FTNM_FAULT_NONE 0
#define FTNM_FAULT_COMM_TIMEOUT 1
#define FTNM_FAULT_IMU_FAULT 2
#define FTNM_FAULT_CAL_REJECTED 3
#define FTNM_FAULT_MOTOR_ERROR 4
#define FTNM_FAULT_LOCAL_STOP 5
#define FTNM_FAULT_MOTION_TIME_LIMIT 6
#define FTNM_FAULT_PROTOCOL 7
#define FTNM_FAULT_ANGLE_OVERFLOW 8
#define FTNM_SR_NONE 0  /* Hack program stop reason */
#define FTNM_SR_TARGET_REACHED 1  /* Hack program stop reason */
#define FTNM_SR_LINK_STALE 2  /* Hack program stop reason */
#define FTNM_SR_SENSOR_INVALID 3  /* Hack program stop reason */
#define FTNM_SR_ESP_FAULT 4  /* Hack program stop reason */
#define FTNM_SR_HACK_TIMEOUT 5  /* Hack program stop reason */
#define FTNM_SR_ZERO_FAILED 6  /* Hack program stop reason */
#define FTNM_SR_SAMPLE_FROZEN 7  /* Hack program stop reason */
#define FTNM_CMD_SYNC0 0xA5
#define FTNM_CMD_SYNC1 0x5A
#define FTNM_CMD_TYPE 0x01
#define FTNM_CMD_LEN 10
#define FTNM_TEL_SYNC0 0x5A
#define FTNM_TEL_SYNC1 0xA5
#define FTNM_TEL_TYPE 0x81
#define FTNM_TEL_LEN 13
#define FTNM_CRC_POLY 0x07
#define FTNM_UART_BAUD 115200
#define FTNM_TELEMETRY_PERIOD_MS 20
#define FTNM_RX_FRESH_MS 100
#define FTNM_HALF_FRAME_TIMEOUT_MS 20
#define FTNM_ESP_COMMAND_LEASE_MS 200
#define FTNM_ESP_IMU_STALE_MS 30
#define FTNM_ESP_MAX_MOTION_MS 2000
#define FTNM_ESP_MOTION_REST_MS 300
#define FTNM_ESP_ARM_SESSION_MS 30000
#define FTNM_IMU_PERIOD_MS 10
#define FTNM_DUTY_MAX 160
#define FTNM_YAW_ABS_MAX 32000

#endif
