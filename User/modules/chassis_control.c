#include "chassis_control.h"

#include <math.h>
#include <string.h>
#include "uart_comm.h"
#include "stm32f4xx_hal.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* ========================================================================
 * Mechanical parameters — adjust to match your chassis
 * ======================================================================== */

#define CHASSIS_WHEEL_RADIUS_M       0.0295f   /* 29.5 mm — aligned with F401 */
#define CHASSIS_WHEEL_BASE_X_M       0.119f    /* half track width — aligned with F401 */
#define CHASSIS_WHEEL_BASE_Y_M       0.1f      /* half wheelbase — aligned with F401 */
#define CHASSIS_MAX_WHEEL_RPM        282.0f    /* safety limit — aligned with F401 */
#define CHASSIS_RPM_TO_RADPS         (M_PI / 30.0f)
#define CHASSIS_RADPS_TO_RPM         (30.0f / M_PI)

/* ========================================================================
 * Static variables
 * ======================================================================== */

static uint8_t s_initialized;
static ChassisControl_WheelSpeeds s_commanded;
static float s_max_wheel_rpm = CHASSIS_MAX_WHEEL_RPM;

/* ========================================================================
 * Public API
 * ======================================================================== */

bool ChassisControl_Init(void)
{
    if (s_initialized) {
        return true;
    }

    (void)memset(&s_commanded, 0, sizeof(s_commanded));

    s_initialized = 1U;

    return true;
}

bool ChassisControl_SetMotion(float vx, float vy, float omega)
{
    float wheel_radps[4];
    int16_t wheel_rpm[4];
    float lx_ly;
    float inv_r;
    int i;

    if (!s_initialized) {
        return false;
    }

    lx_ly = CHASSIS_WHEEL_BASE_X_M + CHASSIS_WHEEL_BASE_Y_M;
    inv_r = 1.0f / CHASSIS_WHEEL_RADIUS_M;

    /*
     * Mecanum inverse kinematics:
     *   FL = (vx - vy - (Lx+Ly)*omega) / R
     *   FR = (vx + vy + (Lx+Ly)*omega) / R
     *   RL = (vx + vy - (Lx+Ly)*omega) / R
     *   RR = (vx - vy + (Lx+Ly)*omega) / R
     */
    wheel_radps[0] = (vx - vy - lx_ly * omega) * inv_r;  /* FL */
    wheel_radps[1] = (vx + vy + lx_ly * omega) * inv_r;  /* FR */
    wheel_radps[2] = (vx + vy - lx_ly * omega) * inv_r;  /* RL */
    wheel_radps[3] = (vx - vy + lx_ly * omega) * inv_r;  /* RR */

    /* Convert to RPM and clamp */
    for (i = 0; i < 4; i++) {
        float rpm_f = wheel_radps[i] * CHASSIS_RADPS_TO_RPM;

        if (rpm_f > (float)s_max_wheel_rpm) {
            rpm_f = (float)s_max_wheel_rpm;
        } else if (rpm_f < -(float)s_max_wheel_rpm) {
            rpm_f = -(float)s_max_wheel_rpm;
        }

        wheel_rpm[i] = (int16_t)(rpm_f + (rpm_f >= 0.0f ? 0.5f : -0.5f));
    }

    s_commanded.fl_rpm = wheel_rpm[0];
    s_commanded.fr_rpm = wheel_rpm[1];
    s_commanded.rl_rpm = wheel_rpm[2];
    s_commanded.rr_rpm = wheel_rpm[3];

    return (UartComm_SendWheelSpeeds(wheel_rpm[0], wheel_rpm[1],
                                     wheel_rpm[2], wheel_rpm[3]) == UART_COMM_OK);
}

bool ChassisControl_EmergencyStop(void)
{
    if (!s_initialized) {
        return false;
    }

    (void)memset(&s_commanded, 0, sizeof(s_commanded));

    return (UartComm_SendEmergencyStop() == UART_COMM_OK);
}

bool ChassisControl_GetCommandedSpeeds(ChassisControl_WheelSpeeds *speeds)
{
    if ((speeds == NULL) || (!s_initialized)) {
        return false;
    }

    *speeds = s_commanded;

    return true;
}

bool ChassisControl_IsOnline(void)
{
    return s_initialized;
}

bool ChassisControl_SetMaxWheelSpeed(float max_rpm)
{
    if (max_rpm <= 0.0f || max_rpm > CHASSIS_MAX_WHEEL_RPM) {
        return false;
    }

    s_max_wheel_rpm = max_rpm;
    return true;
}

float ChassisControl_GetMaxWheelSpeed(void)
{
    return s_max_wheel_rpm;
}
