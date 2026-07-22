#ifndef __CHASSIS_CONTROL_H__
#define __CHASSIS_CONTROL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ========================================================================
 * Data structures
 * ======================================================================== */

typedef struct {
    int16_t fl_rpm;
    int16_t fr_rpm;
    int16_t rl_rpm;
    int16_t rr_rpm;
} ChassisControl_WheelSpeeds;

/* ========================================================================
 * Public API
 * ======================================================================== */

bool ChassisControl_Init(void);

/*
 * Set chassis motion.
 *   vx:   forward velocity  (m/s, positive = forward)
 *   vy:   lateral velocity  (m/s, positive = left)
 *   omega: angular velocity (rad/s, positive = CCW)
 *
 * Converts to mecanum wheel speeds and sends to F401 via UART6.
 */
bool ChassisControl_SetMotion(float vx, float vy, float omega);

bool ChassisControl_EmergencyStop(void);

bool ChassisControl_GetCommandedSpeeds(ChassisControl_WheelSpeeds *speeds);

bool ChassisControl_IsOnline(void);

/*
 * Runtime-configurable max wheel speed.
 * Clamped to [0, CHASSIS_MAX_WHEEL_RPM]. Used by SetMotion to limit outputs.
 */
bool ChassisControl_SetMaxWheelSpeed(float max_rpm);
float ChassisControl_GetMaxWheelSpeed(void);

#ifdef __cplusplus
}
#endif

#endif /* __CHASSIS_CONTROL_H__ */
