#include "stewart_kinematics.h"
#include "platform_config.h"
#include <math.h>
#include <stdint.h>

#define PI_F  3.14159265358979f

/* --------------------------------------------------------------------------
 * Geometry tables — indexed by LegIndex (AL, AR, BL, BR, CL, CR)
 * Values come from platform_config.h macros.
 * -------------------------------------------------------------------------- */
static const Vec3 bk[LEG_COUNT] = {
    BK_AL, BK_AR, BK_BL, BK_BR, BK_CL, BK_CR
};

static const Vec3 pk[LEG_COUNT] = {
    PK_AL, PK_AR, PK_BL, PK_BR, PK_CL, PK_CR
};

static const float beta[LEG_COUNT] = {
    BETA_AL, BETA_AR, BETA_BL, BETA_BR, BETA_CL, BETA_CR
};

/* 1 = inverted (servo_cmd = 180 - cmd), 0 = direct (servo_cmd = cmd) */
static const uint8_t is_inverted[LEG_COUNT] = {
    SERVO_SIDE_AL, SERVO_SIDE_AR,
    SERVO_SIDE_BL, SERVO_SIDE_BR,
    SERVO_SIDE_CL, SERVO_SIDE_CR
};

/* Horn mounting offset per servo in degrees (from platform_config.h) */
static const float servo_offset[LEG_COUNT] = {
    SERVO_OFFSET_AL, SERVO_OFFSET_AR,
    SERVO_OFFSET_BL, SERVO_OFFSET_BR,
    SERVO_OFFSET_CL, SERVO_OFFSET_CR
};

/*
 * cos/sin of each fixed beta angle — computed once at startup,
 * reused on every IK call instead of recomputing per solve.
 */
static float cos_beta[LEG_COUNT];
static float sin_beta[LEG_COUNT];

void Stewart_Init(void)
{
    for (int i = 0; i < LEG_COUNT; i++)
    {
        cos_beta[i] = cosf(beta[i]);
        sin_beta[i] = sinf(beta[i]);
    }
}

/* --------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */
void Stewart_ToServoAngles(const float ik_angles[LEG_COUNT],
                           float servo_angles[LEG_COUNT])
{
    for (int i = 0; i < LEG_COUNT; i++)
    {
        float cmd = SERVO_NEUTRAL_DEG + servo_offset[i] + ik_angles[i];
        servo_angles[i] = is_inverted[i] ? (180.0f - cmd) : cmd;
    }
}

/**
 * ATTENTION: Does not validate the yaw and X,Y,Z translation values.
 * Current 13 deg max is if the yaw and X,Y is zero
 * while the Z is 180.
 */
int Stewart_SolveIK(float roll, float pitch, float yaw,
                    const Vec3 *T,
                    float angles_deg[LEG_COUNT])
{
    if (roll  >  MAX_TILT_RAD || roll  < -MAX_TILT_RAD ||
        pitch >  MAX_TILT_RAD || pitch < -MAX_TILT_RAD)
        return -1;

    const float h           = HORN_LENGTH_MM;
    const float d2_minus_h2 = ROD_LENGTH_MM * ROD_LENGTH_MM
                            - HORN_LENGTH_MM * HORN_LENGTH_MM;

    /* Build rotation matrix R = Rz(yaw)*Ry(pitch)*Rx(roll) once for all legs */
    float cx = cosf(roll),  sx = sinf(roll);
    float cy = cosf(pitch), sy = sinf(pitch);
    float cz = cosf(yaw),   sz = sinf(yaw);

    float R[3][3] = {
        { cy*cz,  cz*sx*sy - cx*sz,  cx*cz*sy + sx*sz },
        { cy*sz,  cx*cz + sx*sy*sz,  cx*sy*sz - cz*sx },
        { -sy,    cy*sx,             cx*cy            }
    };

    for (int i = 0; i < LEG_COUNT; i++)
    {
        /* Vector from servo shaft to the rotated+translated platform joint */
        float lx = R[0][0]*pk[i].x + R[0][1]*pk[i].y + R[0][2]*pk[i].z + T->x - bk[i].x;
        float ly = R[1][0]*pk[i].x + R[1][1]*pk[i].y + R[1][2]*pk[i].z + T->y - bk[i].y;
        float lz = R[2][0]*pk[i].x + R[2][1]*pk[i].y + R[2][2]*pk[i].z + T->z - bk[i].z;

        /* Trigonometric intermediate values (Stewart Platform IK derivation) */
        float e_k = 2.0f * h * lz;
        float f_k = 2.0f * h * (cos_beta[i] * lx + sin_beta[i] * ly);
        float g_k = lx*lx + ly*ly + lz*lz - d2_minus_h2;

        float sqrt_ef = sqrtf(e_k*e_k + f_k*f_k);
        float ratio   = g_k / sqrt_ef;

        if (ratio < -1.0f || ratio > 1.0f)
            return -1;  /* target is out of reach for this leg */

        float alpha   = asinf(ratio) - atan2f(f_k, e_k);
        angles_deg[i] = alpha * (180.0f / PI_F);
    }

    return 0;
}
