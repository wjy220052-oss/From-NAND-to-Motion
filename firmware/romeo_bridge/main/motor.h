/*
 * Low-level motor/relay outputs for the Romeo bridge. Single writer: only the
 * control task calls these. Reused from romeo_hw_check_v2 (safe init,
 * set_pwm, stop_all with ledc_stop fallback) and B004 (output preload).
 *   M1: PWM GPIO0 (LEDC ch0), DIR GPIO1, forward DIR level 0
 *   M2: PWM GPIO2 (LEDC ch1), DIR GPIO10, forward DIR level 1, behind relay
 *   M2 relay: GPIO7, active high (LOW = open)
 *   LEDC low-speed timer0, 1 kHz, 8-bit
 * NOT YET COMPILED (no ESP-IDF on the development PC).
 */
#ifndef MOTOR_H
#define MOTOR_H

#ifndef FTNM_MOTORS_ENABLED
#define FTNM_MOTORS_ENABLED 1   /* build with -D FTNM_MOTORS_ENABLED=0 for bench tests */
#endif
#include <stdbool.h>
#include <stdint.h>

/* Relay off and PWM 0 first, then DIR, then LEDC. Returns false on failure
 * (outputs are still forced off as far as possible). */
bool motor_init(void);

/* Apply signed duties (positive = forward) and the relay command.
 * Order: relay open -> PWM first, then relay; relay close -> relay first.
 * DIR is changed only together with a non-zero duty, before the PWM.
 * Returns false if any driver call failed (caller must latch MOTOR_ERROR
 * and call motor_stop_all()). */
bool motor_apply(int16_t m1, int16_t m2, bool relay);

/* PWM 0 on both channels (ledc_stop fallback), relay off. */
bool motor_stop_all(void);

#endif
