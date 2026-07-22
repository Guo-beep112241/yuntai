#ifndef ZDT_STEPPER_H
#define ZDT_STEPPER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "can_driver.h"

#define ZDT_STEPPER_BROADCAST_ADDR 0x00U
#define ZDT_STEPPER_DEFAULT_TIMEOUT_MS 10U
#define ZDT_STEPPER_EMM_MAX_SPEED_RPM 3000U
#define ZDT_STEPPER_MAX_SPEED_RPM ZDT_STEPPER_EMM_MAX_SPEED_RPM
#define ZDT_STEPPER_CHECKSUM 0x6BU

#define ZDT_STEPPER_STEP_ANGLE_0P9_X10 9U
#define ZDT_STEPPER_STEP_ANGLE_1P8_X10 18U
#define ZDT_STEPPER_PROJECT_STEP_ANGLE_X10 ZDT_STEPPER_STEP_ANGLE_1P8_X10
#define ZDT_STEPPER_PROJECT_MICROSTEPS 32U
#define ZDT_STEPPER_PROJECT_PULSES_PER_REV 6400UL

#define ZDT_STEPPER_INFO_SPEED 0x35U
#define ZDT_STEPPER_INFO_POSITION 0x36U
#define ZDT_STEPPER_INFO_POSITION_ERROR 0x37U
#define ZDT_STEPPER_INFO_STATUS 0x3AU
#define ZDT_STEPPER_INFO_HOME_AND_STATUS 0x3CU

#define ZDT_STEPPER_STATUS_FLAG_ENABLED 0x01U
#define ZDT_STEPPER_STATUS_FLAG_POSITION_REACHED 0x02U
#define ZDT_STEPPER_STATUS_FLAG_STALL 0x04U
#define ZDT_STEPPER_STATUS_FLAG_STALL_PROTECTION 0x08U
#define ZDT_STEPPER_STATUS_FLAG_LEFT_LIMIT 0x10U
#define ZDT_STEPPER_STATUS_FLAG_RIGHT_LIMIT 0x20U
#define ZDT_STEPPER_STATUS_FLAG_POWER_LOSS 0x80U

typedef enum {
    ZDT_STEPPER_OK = 0,
    ZDT_STEPPER_ERROR,
    ZDT_STEPPER_INVALID_ARG,
    ZDT_STEPPER_CAN_ERROR
} ZdtStepper_Status;

typedef enum {
    ZDT_STEPPER_DIR_CW = 0,
    ZDT_STEPPER_DIR_CCW = 1
} ZdtStepper_Direction;

typedef enum {
    ZDT_STEPPER_POS_RELATIVE_TARGET = 0,
    ZDT_STEPPER_POS_ABSOLUTE = 1,
    ZDT_STEPPER_POS_RELATIVE_CURRENT = 2,
    ZDT_STEPPER_POS_RELATIVE = ZDT_STEPPER_POS_RELATIVE_TARGET
} ZdtStepper_PositionMode;

typedef enum {
    ZDT_STEPPER_REPLY_OK = 0x02,
    ZDT_STEPPER_REPLY_AT_ZERO = 0x12,
    ZDT_STEPPER_REPLY_LIMIT_TRIGGERED = 0x22,
    ZDT_STEPPER_REPLY_CONDITION_NOT_MET = 0xE2,
    ZDT_STEPPER_REPLY_COMMAND_ERROR = 0xEE,
    ZDT_STEPPER_REPLY_COMPLETE = 0x9F
} ZdtStepper_ReplyCode;

typedef struct {
    uint8_t address;
    uint8_t default_accel;
    uint32_t timeout_ms;
} ZdtStepper_Handle;

typedef struct {
    uint8_t address;
    uint8_t command;
    uint8_t status;
    uint8_t has_status;
} ZdtStepper_Response;

typedef struct {
    uint8_t address;
    float angle_deg;
    uint32_t raw_position;
    uint8_t negative;
} ZdtStepper_PositionFeedback;

typedef struct {
    uint8_t address;
    float speed_rpm;
    uint16_t raw_speed;
    uint8_t negative;
} ZdtStepper_SpeedFeedback;

typedef struct {
    uint8_t address;
    uint8_t flags;
    uint8_t enabled;
    uint8_t position_reached;
    uint8_t stalled;
    uint8_t stall_protection;
    uint8_t left_limit;
    uint8_t right_limit;
    uint8_t power_loss;
} ZdtStepper_StatusFeedback;

void ZdtStepper_Init(ZdtStepper_Handle *motor, uint8_t address);
void ZdtStepper_SetDefaultAccel(ZdtStepper_Handle *motor, uint8_t accel);
void ZdtStepper_SetTimeout(ZdtStepper_Handle *motor, uint32_t timeout_ms);

/*
 * The current motion APIs use the X42S FW_Emm command format from the manual:
 * speed is in RPM, accel is an Emm accel level, and position is in pulses.
 */
ZdtStepper_Status ZdtStepper_Enable(ZdtStepper_Handle *motor, uint8_t enable, uint8_t sync);
ZdtStepper_Status ZdtStepper_SetSpeed(ZdtStepper_Handle *motor,
                                      ZdtStepper_Direction direction,
                                      uint16_t speed_rpm,
                                      uint8_t accel,
                                      uint8_t sync);
ZdtStepper_Status ZdtStepper_SetPosition(ZdtStepper_Handle *motor,
                                         ZdtStepper_Direction direction,
                                         uint16_t speed_rpm,
                                         uint8_t accel,
                                         uint32_t pulses,
                                         ZdtStepper_PositionMode mode,
                                         uint8_t sync);
ZdtStepper_Status ZdtStepper_Stop(ZdtStepper_Handle *motor, uint8_t sync);
ZdtStepper_Status ZdtStepper_RunSync(uint8_t address);
ZdtStepper_Status ZdtStepper_ClearPosition(ZdtStepper_Handle *motor);
ZdtStepper_Status ZdtStepper_ReleaseStall(ZdtStepper_Handle *motor);
ZdtStepper_Status ZdtStepper_ReadSpeed(ZdtStepper_Handle *motor);
ZdtStepper_Status ZdtStepper_ReadPosition(ZdtStepper_Handle *motor);
ZdtStepper_Status ZdtStepper_ReadStatus(ZdtStepper_Handle *motor);
ZdtStepper_Status ZdtStepper_SetTimedFeedback(ZdtStepper_Handle *motor,
                                              uint8_t info_code,
                                              uint16_t interval_ms);
ZdtStepper_Status ZdtStepper_StopTimedFeedback(ZdtStepper_Handle *motor,
                                               uint8_t info_code);

uint32_t ZdtStepper_MakeCanExtId(uint8_t address, uint8_t packet_index);
uint32_t ZdtStepper_CalcPulsesPerRev(uint16_t step_angle_x10_deg, uint16_t microsteps);
uint32_t ZdtStepper_DegreesX10ToPulses(uint32_t pulses_per_rev, uint32_t degrees_x10);
uint8_t ZdtStepper_IsResponseFrame(const CanDriver_Frame *frame);
ZdtStepper_Status ZdtStepper_ParseResponse(const CanDriver_Frame *frame,
                                           ZdtStepper_Response *response);
ZdtStepper_Status ZdtStepper_ParsePositionFeedback(const CanDriver_Frame *frame,
                                                   ZdtStepper_PositionFeedback *feedback);
ZdtStepper_Status ZdtStepper_ParseSpeedFeedback(const CanDriver_Frame *frame,
                                                ZdtStepper_SpeedFeedback *feedback);
ZdtStepper_Status ZdtStepper_ParseStatusFeedback(const CanDriver_Frame *frame,
                                                 ZdtStepper_StatusFeedback *feedback);

#ifdef __cplusplus
}
#endif

#endif
