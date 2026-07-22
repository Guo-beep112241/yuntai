#pragma once

#include <stdbool.h>

bool GimbalMotor_Init(void);
bool GimbalMotor_EnableAll(void);
bool GimbalMotor_DisableAll(void);
bool GimbalMotor_StopAll(void);
bool GimbalMotor_SetYawSpeed(float speed_rpm);
bool GimbalMotor_SetPitchSpeed(float speed_rpm);
bool GimbalMotor_GetYawAngle(float *angle_deg);
bool GimbalMotor_GetPitchAngle(float *angle_deg);
bool GimbalMotor_IsOnline(void);
