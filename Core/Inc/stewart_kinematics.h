#ifndef STEWART_KINEMATICS_H
#define STEWART_KINEMATICS_H

#include <stdint.h>

#define DEG_TO_RAD(d)  ((d) * (3.14159265358979f / 180.0f))

typedef struct {
    float x;
    float y;
    float z;
} Vec3;

typedef enum {
    LEG_AL = 0,
    LEG_AR,
    LEG_BL,
    LEG_BR,
    LEG_CL,
    LEG_CR,
    LEG_COUNT
} LegIndex;

/* Precomputes constant beta trig values. Call once before Stewart_SolveIK. */
void Stewart_Init(void);

/*
 * Convert raw IK horn angles to servo command angles (0–180°),
 * accounting for left/right mirrored mounting.
 *
 * Left  legs: servo_cmd =       ik_angle
 * Right legs: servo_cmd = 180 - ik_angle
 */
void Stewart_ToServoAngles(const float ik_angles[LEG_COUNT],
                           float servo_angles[LEG_COUNT]);

/*
 * Solve inverse kinematics for all 6 legs.
 *
 * roll, pitch, yaw  : platform orientation in radians (ZYX — yaw applied last)
 * T                 : platform centre translation in mm
 * angles_deg        : output — servo horn angles in degrees, indexed by LegIndex
 *
 * Returns  0 on success.
 * Returns -1 if any leg's target is geometrically out of reach (no solution).
 */
int Stewart_SolveIK(float roll, float pitch, float yaw,
                    const Vec3 *T,
                    float angles_deg[LEG_COUNT]);

#endif /* STEWART_KINEMATICS_H */
