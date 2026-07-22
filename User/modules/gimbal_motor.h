#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ========================================================================
 * Yaw axis startup position (degrees) — modify to set your starting angle
 * ======================================================================== */
#define GIMBAL_MOTOR_YAW_START_ANGLE_DEG  0.0f

/* Yaw positioning speed (RPM) when moving to start position */
#define GIMBAL_MOTOR_YAW_POSITION_SPEED   500U

bool GimbalMotor_Init(void);
bool GimbalMotor_EnableAll(void);
bool GimbalMotor_EnableYaw(void);
bool GimbalMotor_EnablePitch(void);
bool GimbalMotor_DisableAll(void);
bool GimbalMotor_StopAll(void);
bool GimbalMotor_SetYawSpeed(float speed_rpm);
bool GimbalMotor_SetPitchSpeed(float speed_rpm);
bool GimbalMotor_SetYawAngle(float angle_deg);
bool GimbalMotor_MoveYawRelative(float delta_deg, uint16_t speed_rpm);
bool GimbalMotor_MovePitchRelative(float delta_deg, uint16_t speed_rpm);
bool GimbalMotor_GetYawAngle(float *angle_deg);
bool GimbalMotor_GetPitchAngle(float *angle_deg);
bool GimbalMotor_GetYawSpeed(float *speed_rpm);
bool GimbalMotor_GetPitchSpeed(float *speed_rpm);
bool GimbalMotor_IsOnline(void);
