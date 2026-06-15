#ifndef PLATFORM_CONFIG_H
#define PLATFORM_CONFIG_H

/* ==========================================================================
 * Stewart Platform — Hardware Geometry Constants
 *
 * All lengths in mm.  All angles in radians.
 * Edit these values to match your physical build.
 *
 * Leg naming: the 6 legs form 3 pairs (A, B, C), each with a Left and Right
 * leg → AL, AR, BL, BR, CL, CR.  The same suffix is used across every
 * per-leg constant below so a single leg's parameters line up by name.
 *
 * Coordinate frames: base anchors (bk) are in the fixed base frame; platform
 * anchors (pk) are in the moving platform's local frame.  Both lie in their
 * own z = 0 plane; the IK solver places the platform frame at the commanded
 * pose relative to the base.
 * ========================================================================== */

/* --------------------------------------------------------------------------
 * Base anchor points (bk) — fixed to the base frame
 * -------------------------------------------------------------------------- */
#define BK_AL  { -30.00f, -93.84f, 0.0f }
#define BK_AR  {  30.00f, -93.84f, 0.0f }
#define BK_BL  {  96.29f,  20.95f, 0.0f }
#define BK_BR  {  66.27f,  72.90f, 0.0f }
#define BK_CL  { -66.27f,  72.90f, 0.0f }
#define BK_CR  { -96.29f,  20.95f, 0.0f }

/* --------------------------------------------------------------------------
 * Platform anchor points (pk) — in the platform local frame
 * -------------------------------------------------------------------------- */
#define PK_AL  { -71.28f, -70.97f, 0.0f }
#define PK_AR  {  71.28f, -70.97f, 0.0f }
#define PK_BL  {  97.10f, -26.24f, 0.0f }
#define PK_BR  {  25.82f,  97.22f, 0.0f }
#define PK_CL  { -25.82f,  97.22f, 0.0f }
#define PK_CR  { -97.10f, -26.24f, 0.0f }

/* --------------------------------------------------------------------------
 * Servo mounting compass angles (beta) — tangential build
 *
 * Angle of each servo's rotation axis in the base XY plane, measured from
 * the +X axis.  Determines the direction the horn tip sweeps; used by the
 * IK solver to project the leg vector onto the servo's plane of motion.
 * -------------------------------------------------------------------------- */

#define BETA_AL   3.14159265f   /*  180° */
#define BETA_AR   0.0f          /*  0°   */
#define BETA_BL  -1.04719755f   /* -60°  */
#define BETA_BR   2.09439510f   /*  120° */
#define BETA_CL   1.04719755f   /*  60°  */
#define BETA_CR  -2.09439510f   /* -120° */

/* --------------------------------------------------------------------------
 * Mechanical linkage lengths and tilt limit
 * -------------------------------------------------------------------------- */
/* Maximum platform tilt the IK/control layers are allowed to command.
   Keeps the legs within reach and the small-angle assumptions valid. */
#define MAX_TILT_DEG   13.0f
#define MAX_TILT_RAD   (MAX_TILT_DEG * (3.14159265358979f / 180.0f))


#define HORN_LENGTH_MM   40.0f    /* servo horn arm (pivot → rod joint)        */
#define ROD_LENGTH_MM   185.0f    /* push rod (horn tip → platform anchor)     */

/* --------------------------------------------------------------------------
 * Servo mounting conventions
 *
 * SERVO_NEUTRAL_DEG: servo command that places the horn at the IK zero
 *   position (horizontal horn).  90° = mechanical centre of a standard servo.
 *
 * Invert flags — applied after the neutral offset:
 *   0 = direct  : servo_cmd =               neutral + ik_angle
 *   1 = inverted : servo_cmd = 180 - (neutral + ik_angle)
 *
 * Horns face AWAY from each other → left legs inverted, right legs direct.
 * (Swap all 0s and 1s below if horns face TOWARD each other instead.)
 * -------------------------------------------------------------------------- */
#define SERVO_NEUTRAL_DEG  90.0f
#define SERVO_SIDE_AL  1   /* inverted */
#define SERVO_SIDE_AR  0   /* direct   */
#define SERVO_SIDE_BL  1   /* inverted */
#define SERVO_SIDE_BR  0   /* direct   */
#define SERVO_SIDE_CL  1   /* inverted */
#define SERVO_SIDE_CR  0   /* direct   */

/* --------------------------------------------------------------------------
 * Per-servo horn mounting offsets (degrees)
 *
 * Compensates for the physical angle between the servo shaft reference and
 * the actual horn position.  Added to the neutral before the invert formula,
 * so it is automatically added for direct servos and subtracted for inverted.
 *
 * How to measure: command each servo to 90°, observe how many degrees the
 * horn deviates from horizontal, and set the offset to that deviation.
 * -------------------------------------------------------------------------- */
#define SERVO_OFFSET_AL  3.0f
#define SERVO_OFFSET_AR  5.0f
#define SERVO_OFFSET_BL  7.0f
#define SERVO_OFFSET_BR  7.0f
#define SERVO_OFFSET_CL  9.0f
#define SERVO_OFFSET_CR  5.0f

/* --------------------------------------------------------------------------
 * Default platform pose
 * -------------------------------------------------------------------------- */
#define DEFAULT_ROLL_DEG   0.0f
#define DEFAULT_PITCH_DEG  0.0f
#define DEFAULT_YAW_DEG    0.0f
#define DEFAULT_HEIGHT_MM  180.0f

/* --------------------------------------------------------------------------
 * Resistive touch panel
 * -------------------------------------------------------------------------- */
#define TOUCH_CENTER  2000.0f   /* midpoint of the 1000–3000 raw ADC range  */
#define FILTER_SIZE   4U        /* moving-average depth                      */

/* --------------------------------------------------------------------------
 * Ball-balance PID
 *
 * PID_DT  = 2 × TIM16 period (one ISR period per axis).
 *           Update if TIM16 ARR changes: ARR=319 (5 ms) → dt = 0.010 s.
 *
 * PID_KP  maps ±1000 ADC error → ±MAX_TILT_RAD output.
 *         Kp = MAX_TILT_RAD / 1000 ≈ 0.000227
 * -------------------------------------------------------------------------- */
#define PID_DT           0.010f
#define PID_KP           0.000227f
#define PID_KI           0.0f
#define PID_KD           0.0f
#define PID_INTEG_LIMIT  0.0873f   /* ±5°  in radians */
#define PID_OUT_LIMIT    0.2269f   /* ±13° in radians */

/* --------------------------------------------------------------------------
 * Operating mode (selected over UART; see HAL_UART_RxCpltCallback)
 * -------------------------------------------------------------------------- */
#define UART_MODE_PID     0U   /* ball-balance (PID) active      */
#define UART_MODE_MANUAL  1U   /* manual roll/pitch from Python  */
#define UART_MODE_IDLE    2U   /* awaiting mode selection        */

#endif /* PLATFORM_CONFIG_H */
