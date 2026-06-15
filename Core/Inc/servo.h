#ifndef SERVO_H
#define SERVO_H

#include "main.h"

/*
 * Servo driver — maps a 0–180° angle to a PWM compare value for each of the
 * 6 servos.  Each servo is on its own timer channel (see Servo_Init in servo.c).
 *
 * CCR endpoints assume the 50 Hz / 3.2 MHz timer setup (prescaler 19, ARR
 * 63999 → tick = 0.3125 µs).  At that tick rate:
 *   1600 counts × 0.3125 µs = 0.5 ms,  8000 counts × 0.3125 µs = 2.5 ms.
 * Re-derive these if the timer base changes.
 */
#define SERVO_COUNT   6U
#define SERVO_MIN_CCR 1600U   /* 0.5 ms pulse → 0°   */
#define SERVO_MAX_CCR 8000U   /* 2.5 ms pulse → 180° */

/* Bind each servo to its timer channel and start PWM output. Call once at boot. */
void Servo_Init(void);

/* Drive servo `index` (0..SERVO_COUNT-1) to `angle` degrees.
   Angle is clamped to 0–180°; out-of-range index is ignored. */
void Servo_SetAngle(uint8_t index, float angle);

#endif /* SERVO_H */
