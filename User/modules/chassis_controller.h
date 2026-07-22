#ifndef __CHASSIS_CONTROLLER_H__
#define __CHASSIS_CONTROLLER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ========================================================================
 * Control modes
 * ======================================================================== */

typedef enum {
    CHASSIS_CTRL_IDLE = 0,         /* No chassis commands sent */
    CHASSIS_CTRL_HEADING_HOLD,     /* Lock current yaw, resist disturbances */
    CHASSIS_CTRL_STOP              /* Send zero velocity (brake) */
} ChassisCtrlMode;

/* ========================================================================
 * PID parameters (volatile — tunable via debugger at runtime)
 * ======================================================================== */

typedef struct {
    volatile float kp;
    volatile float ki;
    volatile float kd;
    volatile float max_output;     /* output clamp, e.g. ±π rad/s */
    volatile float integral_limit;
} ChassisCtrlPID;

/* ========================================================================
 * Public API
 * ======================================================================== */

/*
 * Create the controller RTOS task and enter HEADING_HOLD mode.
 * Must be called from a FreeRTOS task context (after scheduler start).
 */
bool ChassisController_Init(void);

/*
 * Switch control mode at runtime.
 */
void ChassisController_SetMode(ChassisCtrlMode mode);

/*
 * Get current mode.
 */
ChassisCtrlMode ChassisController_GetMode(void);

/*
 * Get current PID parameters for debugger inspection / tuning.
 */
const ChassisCtrlPID *ChassisController_GetPID(void);

#ifdef __cplusplus
}
#endif

#endif /* __CHASSIS_CONTROLLER_H__ */
