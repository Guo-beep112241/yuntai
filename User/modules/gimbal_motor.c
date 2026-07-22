#include "gimbal_motor.h"

#include <stddef.h>
#include <string.h>

#include "FreeRTOS.h"
#include "can_driver.h"
#include "zdt_stepper.h"
#include "stm32f4xx_hal.h"
#include "task.h"

#define GIMBAL_MOTOR_YAW_ID                         2U
#define GIMBAL_MOTOR_PITCH_ID                       1U
#define GIMBAL_MOTOR_DEFAULT_ACCEL                  20U
#define GIMBAL_MOTOR_POSITION_FEEDBACK_INTERVAL_MS  10U
#define GIMBAL_MOTOR_FEEDBACK_TIMEOUT_MS            100U

typedef enum
{
    GIMBAL_MOTOR_AXIS_YAW = 0,
    GIMBAL_MOTOR_AXIS_PITCH,
} gimbal_motor_axis_t;

typedef enum
{
    GIMBAL_MOTOR_DIR_NEGATIVE = -1,
    GIMBAL_MOTOR_DIR_POSITIVE = 1,
} gimbal_motor_direction_t;

typedef struct
{
    bool valid;
    float angle_deg;
    uint32_t timestamp_ms;
} gimbal_motor_feedback_t;

static ZdtStepper_Handle s_yaw_motor;
static ZdtStepper_Handle s_pitch_motor;
static uint8_t s_initialized;
static uint8_t s_yaw_running;
static uint8_t s_pitch_running;
static volatile float s_yaw_speed_rpm;
static volatile float s_pitch_speed_rpm;
static gimbal_motor_feedback_t s_yaw_feedback;
static gimbal_motor_feedback_t s_pitch_feedback;

static ZdtStepper_Handle *get_motor(gimbal_motor_axis_t axis)
{
    if (axis == GIMBAL_MOTOR_AXIS_YAW)
    {
        return &s_yaw_motor;
    }

    if (axis == GIMBAL_MOTOR_AXIS_PITCH)
    {
        return &s_pitch_motor;
    }

    return NULL;
}

static uint8_t *get_running_flag(gimbal_motor_axis_t axis)
{
    if (axis == GIMBAL_MOTOR_AXIS_YAW)
    {
        return &s_yaw_running;
    }

    if (axis == GIMBAL_MOTOR_AXIS_PITCH)
    {
        return &s_pitch_running;
    }

    return NULL;
}

static ZdtStepper_Direction map_direction(gimbal_motor_axis_t axis,
                                          gimbal_motor_direction_t direction)
{
    if (axis == GIMBAL_MOTOR_AXIS_PITCH)
    {
        /*
         * Pitch physical positive direction is shown as the negative direction
         * on the motor angle display.
         */
        return (direction == GIMBAL_MOTOR_DIR_POSITIVE) ?
               ZDT_STEPPER_DIR_CCW :
               ZDT_STEPPER_DIR_CW;
    }

    return (direction == GIMBAL_MOTOR_DIR_POSITIVE) ?
           ZDT_STEPPER_DIR_CW :
           ZDT_STEPPER_DIR_CCW;
}

static uint16_t speed_to_rpm(float speed_rpm)
{
    float magnitude = speed_rpm;

    if (magnitude < 0.0f)
    {
        magnitude = -magnitude;
    }

    if (magnitude > (float)ZDT_STEPPER_MAX_SPEED_RPM)
    {
        magnitude = (float)ZDT_STEPPER_MAX_SPEED_RPM;
    }

    return (uint16_t)(magnitude + 0.5f);
}

static gimbal_motor_feedback_t *get_feedback(gimbal_motor_axis_t axis)
{
    if (axis == GIMBAL_MOTOR_AXIS_YAW)
    {
        return &s_yaw_feedback;
    }

    if (axis == GIMBAL_MOTOR_AXIS_PITCH)
    {
        return &s_pitch_feedback;
    }

    return NULL;
}

static bool feedback_is_fresh(const gimbal_motor_feedback_t *feedback)
{
    const uint32_t now_ms = HAL_GetTick();

    return (feedback != NULL) &&
           feedback->valid &&
           ((uint32_t)(now_ms - feedback->timestamp_ms) <= GIMBAL_MOTOR_FEEDBACK_TIMEOUT_MS);
}

static void update_feedback(gimbal_motor_axis_t axis,
                            const ZdtStepper_PositionFeedback *position,
                            uint32_t timestamp_ms)
{
    gimbal_motor_feedback_t *feedback = get_feedback(axis);

    if ((feedback == NULL) || (position == NULL))
    {
        return;
    }

    taskENTER_CRITICAL();
    feedback->valid = true;
    feedback->angle_deg = position->angle_deg;
    feedback->timestamp_ms = timestamp_ms;
    taskEXIT_CRITICAL();
}

static void can_rx_callback(const CanDriver_Frame *frame)
{
    ZdtStepper_PositionFeedback position;

    if (ZdtStepper_ParsePositionFeedback(frame, &position) != ZDT_STEPPER_OK)
    {
        return;
    }

    if (position.address == GIMBAL_MOTOR_YAW_ID)
    {
        update_feedback(GIMBAL_MOTOR_AXIS_YAW, &position, frame->timestamp_ms);
    }
    else if (position.address == GIMBAL_MOTOR_PITCH_ID)
    {
        update_feedback(GIMBAL_MOTOR_AXIS_PITCH, &position, frame->timestamp_ms);
    }
}

static bool enable_axis(gimbal_motor_axis_t axis, bool enable)
{
    ZdtStepper_Handle *motor = get_motor(axis);

    if ((s_initialized == 0U) || (motor == NULL))
    {
        return false;
    }

    return ZdtStepper_Enable(motor, enable ? 1U : 0U, 0U) == ZDT_STEPPER_OK;
}

static bool stop_axis(gimbal_motor_axis_t axis)
{
    ZdtStepper_Handle *motor = get_motor(axis);
    uint8_t *running = get_running_flag(axis);

    if ((s_initialized == 0U) || (motor == NULL) || (running == NULL))
    {
        return false;
    }

    if (*running == 0U)
    {
        return true;
    }

    if (ZdtStepper_Stop(motor, 0U) != ZDT_STEPPER_OK)
    {
        return false;
    }

    *running = 0U;
    return true;
}

static bool set_axis_speed(gimbal_motor_axis_t axis, float speed_rpm)
{
    ZdtStepper_Handle *motor = get_motor(axis);
    uint8_t *running = get_running_flag(axis);
    const uint16_t command_speed_rpm = speed_to_rpm(speed_rpm);
    const gimbal_motor_direction_t direction = (speed_rpm >= 0.0f) ?
                                               GIMBAL_MOTOR_DIR_POSITIVE :
                                               GIMBAL_MOTOR_DIR_NEGATIVE;

    if ((s_initialized == 0U) || (motor == NULL) || (running == NULL))
    {
        return false;
    }

    if (command_speed_rpm == 0U)
    {
        return stop_axis(axis);
    }

    if (ZdtStepper_SetSpeed(motor,
                            map_direction(axis, direction),
                            command_speed_rpm,
                            GIMBAL_MOTOR_DEFAULT_ACCEL,
                            0U) != ZDT_STEPPER_OK)
    {
        *running = 0U;
        return false;
    }

    *running = 1U;

    /* Store commanded speed for telemetry */
    if (axis == GIMBAL_MOTOR_AXIS_YAW) {
        s_yaw_speed_rpm = speed_rpm;
    } else {
        s_pitch_speed_rpm = speed_rpm;
    }

    return true;
}

static bool start_position_feedback(void)
{
    if (ZdtStepper_SetTimedFeedback(&s_yaw_motor,
                                    ZDT_STEPPER_INFO_POSITION,
                                    GIMBAL_MOTOR_POSITION_FEEDBACK_INTERVAL_MS) != ZDT_STEPPER_OK)
    {
        return false;
    }

    if (ZdtStepper_SetTimedFeedback(&s_pitch_motor,
                                    ZDT_STEPPER_INFO_POSITION,
                                    GIMBAL_MOTOR_POSITION_FEEDBACK_INTERVAL_MS) != ZDT_STEPPER_OK)
    {
        return false;
    }

    return true;
}

static bool get_axis_angle(gimbal_motor_axis_t axis, float *angle_deg)
{
    gimbal_motor_feedback_t feedback;
    gimbal_motor_feedback_t *source = get_feedback(axis);

    if ((angle_deg == NULL) || (source == NULL))
    {
        return false;
    }

    taskENTER_CRITICAL();
    feedback = *source;
    taskEXIT_CRITICAL();

    if (!feedback_is_fresh(&feedback))
    {
        return false;
    }

    *angle_deg = feedback.angle_deg;
    return true;
}

bool GimbalMotor_Init(void)
{
    if (s_initialized != 0U)
    {
        return true;
    }

    ZdtStepper_Init(&s_yaw_motor, GIMBAL_MOTOR_YAW_ID);
    ZdtStepper_Init(&s_pitch_motor, GIMBAL_MOTOR_PITCH_ID);
    (void)memset(&s_yaw_feedback, 0, sizeof(s_yaw_feedback));
    (void)memset(&s_pitch_feedback, 0, sizeof(s_pitch_feedback));
    CanDriver_RegisterRxCallback(can_rx_callback);
    s_yaw_running = 0U;
    s_pitch_running = 0U;

    if (!start_position_feedback())
    {
        return false;
    }

    s_initialized = 1U;
    return true;
}

bool GimbalMotor_EnableAll(void)
{
    return enable_axis(GIMBAL_MOTOR_AXIS_YAW, true) &&
           enable_axis(GIMBAL_MOTOR_AXIS_PITCH, true);
}

bool GimbalMotor_EnableYaw(void)
{
    return enable_axis(GIMBAL_MOTOR_AXIS_YAW, true);
}

bool GimbalMotor_EnablePitch(void)
{
    return enable_axis(GIMBAL_MOTOR_AXIS_PITCH, true);
}

bool GimbalMotor_SetYawAngle(float angle_deg)
{
    ZdtStepper_Handle *motor = get_motor(GIMBAL_MOTOR_AXIS_YAW);
    ZdtStepper_Direction direction;
    float abs_angle;
    uint32_t degrees_x10;
    uint32_t pulses;

    if ((s_initialized == 0U) || (motor == NULL))
    {
        return false;
    }

    abs_angle = (angle_deg >= 0.0f) ? angle_deg : -angle_deg;
    direction = (angle_deg >= 0.0f) ? ZDT_STEPPER_DIR_CW : ZDT_STEPPER_DIR_CCW;

    degrees_x10 = (uint32_t)(abs_angle * 10.0f + 0.5f);
    pulses = ZdtStepper_DegreesX10ToPulses(ZDT_STEPPER_PROJECT_PULSES_PER_REV, degrees_x10);

    if (ZdtStepper_SetPosition(motor,
                                direction,
                                GIMBAL_MOTOR_YAW_POSITION_SPEED,
                                GIMBAL_MOTOR_DEFAULT_ACCEL,
                                pulses,
                                ZDT_STEPPER_POS_ABSOLUTE,
                                0U) != ZDT_STEPPER_OK)
    {
        return false;
    }

    s_yaw_running = 1U;

    return true;
}

static bool move_axis_relative(gimbal_motor_axis_t axis,
                                float delta_deg,
                                uint16_t speed_rpm)
{
    ZdtStepper_Handle *motor = get_motor(axis);
    gimbal_motor_direction_t gimbal_dir;
    ZdtStepper_Direction dir;
    float abs_delta;
    uint32_t degrees_x10;
    uint32_t pulses;
    uint8_t *running;

    if ((s_initialized == 0U) || (motor == NULL))
    {
        return false;
    }

    if (speed_rpm == 0U)
    {
        return false;
    }

    if (speed_rpm > ZDT_STEPPER_MAX_SPEED_RPM)
    {
        speed_rpm = ZDT_STEPPER_MAX_SPEED_RPM;
    }

    gimbal_dir = (delta_deg >= 0.0f) ? GIMBAL_MOTOR_DIR_POSITIVE
                                     : GIMBAL_MOTOR_DIR_NEGATIVE;
    dir = map_direction(axis, gimbal_dir);

    abs_delta = (delta_deg >= 0.0f) ? delta_deg : -delta_deg;
    degrees_x10 = (uint32_t)(abs_delta * 10.0f + 0.5f);
    pulses = ZdtStepper_DegreesX10ToPulses(ZDT_STEPPER_PROJECT_PULSES_PER_REV,
                                            degrees_x10);

    if (pulses == 0U)
    {
        return true;
    }

    if (ZdtStepper_SetPosition(motor,
                                dir,
                                speed_rpm,
                                GIMBAL_MOTOR_DEFAULT_ACCEL,
                                pulses,
                                ZDT_STEPPER_POS_RELATIVE_CURRENT,
                                0U) != ZDT_STEPPER_OK)
    {
        return false;
    }

    running = get_running_flag(axis);
    if (running != NULL)
    {
        *running = 1U;
    }

    return true;
}

bool GimbalMotor_MoveYawRelative(float delta_deg, uint16_t speed_rpm)
{
    return move_axis_relative(GIMBAL_MOTOR_AXIS_YAW, delta_deg, speed_rpm);
}

bool GimbalMotor_MovePitchRelative(float delta_deg, uint16_t speed_rpm)
{
    return move_axis_relative(GIMBAL_MOTOR_AXIS_PITCH, delta_deg, speed_rpm);
}

bool GimbalMotor_DisableAll(void)
{
    const bool yaw_ok = enable_axis(GIMBAL_MOTOR_AXIS_YAW, false);
    const bool pitch_ok = enable_axis(GIMBAL_MOTOR_AXIS_PITCH, false);

    s_yaw_running = 0U;
    s_pitch_running = 0U;

    return yaw_ok && pitch_ok;
}

bool GimbalMotor_StopAll(void)
{
    const bool yaw_ok = stop_axis(GIMBAL_MOTOR_AXIS_YAW);
    const bool pitch_ok = stop_axis(GIMBAL_MOTOR_AXIS_PITCH);

    return yaw_ok && pitch_ok;
}

bool GimbalMotor_SetYawSpeed(float speed_rpm)
{
    return set_axis_speed(GIMBAL_MOTOR_AXIS_YAW, speed_rpm);
}

bool GimbalMotor_SetPitchSpeed(float speed_rpm)
{
    return set_axis_speed(GIMBAL_MOTOR_AXIS_PITCH, speed_rpm);
}

bool GimbalMotor_GetYawAngle(float *angle_deg)
{
    return get_axis_angle(GIMBAL_MOTOR_AXIS_YAW, angle_deg);
}

bool GimbalMotor_GetPitchAngle(float *angle_deg)
{
    return get_axis_angle(GIMBAL_MOTOR_AXIS_PITCH, angle_deg);
}

bool GimbalMotor_GetYawSpeed(float *speed_rpm)
{
    if (speed_rpm == NULL) {
        return false;
    }
    *speed_rpm = s_yaw_speed_rpm;
    return true;
}

bool GimbalMotor_GetPitchSpeed(float *speed_rpm)
{
    if (speed_rpm == NULL) {
        return false;
    }
    *speed_rpm = s_pitch_speed_rpm;
    return true;
}

bool GimbalMotor_IsOnline(void)
{
    float yaw_angle_deg;
    float pitch_angle_deg;

    return GimbalMotor_GetYawAngle(&yaw_angle_deg) &&
           GimbalMotor_GetPitchAngle(&pitch_angle_deg);
}
