#include "zdt_stepper.h"

#include <string.h>

#define ZDT_CMD_CALIBRATE_ENCODER 0x06U
#define ZDT_CMD_CLEAR_POSITION 0x0AU
#define ZDT_CMD_RELEASE_STALL 0x0EU
#define ZDT_CMD_TIMED_FEEDBACK 0x11U
#define ZDT_CMD_READ_SPEED 0x35U
#define ZDT_CMD_READ_POSITION 0x36U
#define ZDT_CMD_READ_STATUS 0x3AU
#define ZDT_CMD_ENABLE 0xF3U
#define ZDT_CMD_SPEED 0xF6U
#define ZDT_CMD_POSITION 0xFDU
#define ZDT_CMD_STOP 0xFEU
#define ZDT_CMD_SYNC 0xFFU

#define ZDT_KEY_ENABLE 0xABU
#define ZDT_KEY_CLEAR_POSITION 0x6DU
#define ZDT_KEY_RELEASE_STALL 0x52U
#define ZDT_KEY_TIMED_FEEDBACK 0x18U
#define ZDT_KEY_STOP 0x98U
#define ZDT_KEY_SYNC 0x66U

#define ZDT_CAN_PACKET_BYTES 8U
#define ZDT_CAN_PACKET_INDEX_MASK 0xFFU

static ZdtStepper_Status ZdtStepper_SendCommand(ZdtStepper_Handle *motor,
                                                const uint8_t *command,
                                                uint8_t length);
static ZdtStepper_Status ZdtStepper_SendByAddress(uint8_t address,
                                                  const uint8_t *command,
                                                  uint8_t length,
                                                  uint32_t timeout_ms);
static ZdtStepper_Status ZdtStepper_MapCanStatus(CanDriver_Status status);
static uint8_t ZdtStepper_IsValidMotor(const ZdtStepper_Handle *motor);
static uint8_t ZdtStepper_NormalizeFlag(uint8_t flag);
static uint8_t ZdtStepper_HasValidChecksum(const CanDriver_Frame *frame);
static uint8_t ZdtStepper_IsReplyCode(uint8_t value);

void ZdtStepper_Init(ZdtStepper_Handle *motor, uint8_t address)
{
    if (motor == NULL) {
        return;
    }

    motor->address = address;
    motor->default_accel = 0U;
    motor->timeout_ms = ZDT_STEPPER_DEFAULT_TIMEOUT_MS;
}

void ZdtStepper_SetDefaultAccel(ZdtStepper_Handle *motor, uint8_t accel)
{
    if (motor == NULL) {
        return;
    }

    motor->default_accel = accel;
}

void ZdtStepper_SetTimeout(ZdtStepper_Handle *motor, uint32_t timeout_ms)
{
    if (motor == NULL) {
        return;
    }

    motor->timeout_ms = timeout_ms;
}

ZdtStepper_Status ZdtStepper_Enable(ZdtStepper_Handle *motor, uint8_t enable, uint8_t sync)
{
    uint8_t command[5];

    if (!ZdtStepper_IsValidMotor(motor)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    command[0] = ZDT_CMD_ENABLE;
    command[1] = ZDT_KEY_ENABLE;
    command[2] = ZdtStepper_NormalizeFlag(enable);
    command[3] = ZdtStepper_NormalizeFlag(sync);
    command[4] = ZDT_STEPPER_CHECKSUM;

    return ZdtStepper_SendCommand(motor, command, sizeof(command));
}

ZdtStepper_Status ZdtStepper_SetSpeed(ZdtStepper_Handle *motor,
                                      ZdtStepper_Direction direction,
                                      uint16_t speed_rpm,
                                      uint8_t accel,
                                      uint8_t sync)
{
    uint8_t command[7];

    if (!ZdtStepper_IsValidMotor(motor) ||
        (speed_rpm > ZDT_STEPPER_MAX_SPEED_RPM) ||
        ((direction != ZDT_STEPPER_DIR_CW) && (direction != ZDT_STEPPER_DIR_CCW))) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    command[0] = ZDT_CMD_SPEED;
    command[1] = (uint8_t)direction;
    command[2] = (uint8_t)(speed_rpm >> 8);
    command[3] = (uint8_t)(speed_rpm & 0xFFU);
    command[4] = accel;
    command[5] = ZdtStepper_NormalizeFlag(sync);
    command[6] = ZDT_STEPPER_CHECKSUM;

    return ZdtStepper_SendCommand(motor, command, sizeof(command));
}

ZdtStepper_Status ZdtStepper_SetPosition(ZdtStepper_Handle *motor,
                                         ZdtStepper_Direction direction,
                                         uint16_t speed_rpm,
                                         uint8_t accel,
                                         uint32_t pulses,
                                         ZdtStepper_PositionMode mode,
                                         uint8_t sync)
{
    uint8_t command[12];

    if (!ZdtStepper_IsValidMotor(motor) ||
        (speed_rpm > ZDT_STEPPER_MAX_SPEED_RPM) ||
        ((direction != ZDT_STEPPER_DIR_CW) && (direction != ZDT_STEPPER_DIR_CCW)) ||
        ((mode != ZDT_STEPPER_POS_RELATIVE_TARGET) &&
         (mode != ZDT_STEPPER_POS_ABSOLUTE) &&
         (mode != ZDT_STEPPER_POS_RELATIVE_CURRENT))) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    command[0] = ZDT_CMD_POSITION;
    command[1] = (uint8_t)direction;
    command[2] = (uint8_t)(speed_rpm >> 8);
    command[3] = (uint8_t)(speed_rpm & 0xFFU);
    command[4] = accel;
    command[5] = (uint8_t)(pulses >> 24);
    command[6] = (uint8_t)(pulses >> 16);
    command[7] = (uint8_t)(pulses >> 8);
    command[8] = (uint8_t)(pulses & 0xFFU);
    command[9] = (uint8_t)mode;
    command[10] = ZdtStepper_NormalizeFlag(sync);
    command[11] = ZDT_STEPPER_CHECKSUM;

    return ZdtStepper_SendCommand(motor, command, sizeof(command));
}

ZdtStepper_Status ZdtStepper_Stop(ZdtStepper_Handle *motor, uint8_t sync)
{
    uint8_t command[4];

    if (!ZdtStepper_IsValidMotor(motor)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    command[0] = ZDT_CMD_STOP;
    command[1] = ZDT_KEY_STOP;
    command[2] = ZdtStepper_NormalizeFlag(sync);
    command[3] = ZDT_STEPPER_CHECKSUM;

    return ZdtStepper_SendCommand(motor, command, sizeof(command));
}

ZdtStepper_Status ZdtStepper_RunSync(uint8_t address)
{
    uint8_t command[3];

    command[0] = ZDT_CMD_SYNC;
    command[1] = ZDT_KEY_SYNC;
    command[2] = ZDT_STEPPER_CHECKSUM;

    return ZdtStepper_SendByAddress(address,
                                    command,
                                    sizeof(command),
                                    ZDT_STEPPER_DEFAULT_TIMEOUT_MS);
}

ZdtStepper_Status ZdtStepper_ClearPosition(ZdtStepper_Handle *motor)
{
    uint8_t command[3];

    if (!ZdtStepper_IsValidMotor(motor)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    command[0] = ZDT_CMD_CLEAR_POSITION;
    command[1] = ZDT_KEY_CLEAR_POSITION;
    command[2] = ZDT_STEPPER_CHECKSUM;

    return ZdtStepper_SendCommand(motor, command, sizeof(command));
}

ZdtStepper_Status ZdtStepper_ReleaseStall(ZdtStepper_Handle *motor)
{
    uint8_t command[3];

    if (!ZdtStepper_IsValidMotor(motor)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    command[0] = ZDT_CMD_RELEASE_STALL;
    command[1] = ZDT_KEY_RELEASE_STALL;
    command[2] = ZDT_STEPPER_CHECKSUM;

    return ZdtStepper_SendCommand(motor, command, sizeof(command));
}

ZdtStepper_Status ZdtStepper_ReadSpeed(ZdtStepper_Handle *motor)
{
    uint8_t command[2];

    if (!ZdtStepper_IsValidMotor(motor)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    command[0] = ZDT_CMD_READ_SPEED;
    command[1] = ZDT_STEPPER_CHECKSUM;

    return ZdtStepper_SendCommand(motor, command, sizeof(command));
}

ZdtStepper_Status ZdtStepper_ReadPosition(ZdtStepper_Handle *motor)
{
    uint8_t command[2];

    if (!ZdtStepper_IsValidMotor(motor)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    command[0] = ZDT_CMD_READ_POSITION;
    command[1] = ZDT_STEPPER_CHECKSUM;

    return ZdtStepper_SendCommand(motor, command, sizeof(command));
}

ZdtStepper_Status ZdtStepper_ReadStatus(ZdtStepper_Handle *motor)
{
    uint8_t command[2];

    if (!ZdtStepper_IsValidMotor(motor)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    command[0] = ZDT_CMD_READ_STATUS;
    command[1] = ZDT_STEPPER_CHECKSUM;

    return ZdtStepper_SendCommand(motor, command, sizeof(command));
}

ZdtStepper_Status ZdtStepper_SetTimedFeedback(ZdtStepper_Handle *motor,
                                              uint8_t info_code,
                                              uint16_t interval_ms)
{
    uint8_t command[6];

    if (!ZdtStepper_IsValidMotor(motor)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    command[0] = ZDT_CMD_TIMED_FEEDBACK;
    command[1] = ZDT_KEY_TIMED_FEEDBACK;
    command[2] = info_code;
    command[3] = (uint8_t)(interval_ms >> 8);
    command[4] = (uint8_t)(interval_ms & 0xFFU);
    command[5] = ZDT_STEPPER_CHECKSUM;

    return ZdtStepper_SendCommand(motor, command, sizeof(command));
}

ZdtStepper_Status ZdtStepper_StopTimedFeedback(ZdtStepper_Handle *motor,
                                               uint8_t info_code)
{
    return ZdtStepper_SetTimedFeedback(motor, info_code, 0U);
}

uint32_t ZdtStepper_MakeCanExtId(uint8_t address, uint8_t packet_index)
{
    return (((uint32_t)address) << 8) | ((uint32_t)packet_index);
}

uint32_t ZdtStepper_CalcPulsesPerRev(uint16_t step_angle_x10_deg, uint16_t microsteps)
{
    if ((step_angle_x10_deg == 0U) || (microsteps == 0U)) {
        return 0U;
    }

    return (3600UL * (uint32_t)microsteps) / (uint32_t)step_angle_x10_deg;
}

uint32_t ZdtStepper_DegreesX10ToPulses(uint32_t pulses_per_rev, uint32_t degrees_x10)
{
    if (pulses_per_rev == 0U) {
        return 0U;
    }

    return ((degrees_x10 * pulses_per_rev) + 1800UL) / 3600UL;
}

uint8_t ZdtStepper_IsResponseFrame(const CanDriver_Frame *frame)
{
    if (frame == NULL) {
        return 0U;
    }

    return ((frame->id_type == CAN_DRIVER_ID_EXT) &&
            (frame->frame_type == CAN_DRIVER_FRAME_DATA) &&
            ((frame->id & ZDT_CAN_PACKET_INDEX_MASK) == 0U) &&
            (frame->dlc >= 2U)) ? 1U : 0U;
}

ZdtStepper_Status ZdtStepper_ParseResponse(const CanDriver_Frame *frame,
                                           ZdtStepper_Response *response)
{
    uint8_t address;

    if ((frame == NULL) || (response == NULL) || !ZdtStepper_IsResponseFrame(frame)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    (void)memset(response, 0, sizeof(*response));
    address = (uint8_t)(frame->id >> 8);
    response->address = address;

    if (!ZdtStepper_HasValidChecksum(frame)) {
        return ZDT_STEPPER_ERROR;
    }

    if ((frame->dlc >= 4U) && (frame->data[0] == address)) {
        response->command = frame->data[1];
        response->status = frame->data[2];
        response->has_status = ZdtStepper_IsReplyCode(response->status);
    } else if (frame->dlc >= 3U) {
        response->command = frame->data[0];
        response->status = frame->data[1];
        response->has_status = ZdtStepper_IsReplyCode(response->status);
    } else {
        response->command = frame->data[0];
        response->status = 0U;
        response->has_status = 0U;
    }

    return ZDT_STEPPER_OK;
}

ZdtStepper_Status ZdtStepper_ParsePositionFeedback(const CanDriver_Frame *frame,
                                                   ZdtStepper_PositionFeedback *feedback)
{
    uint32_t raw_position;
    float angle_deg;

    if ((frame == NULL) || (feedback == NULL) || !ZdtStepper_IsResponseFrame(frame)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    if ((frame->dlc < 7U) ||
        (frame->data[0] != ZDT_CMD_READ_POSITION) ||
        ((frame->data[1] != 0U) && (frame->data[1] != 1U)) ||
        !ZdtStepper_HasValidChecksum(frame)) {
        return ZDT_STEPPER_ERROR;
    }

    raw_position = ((uint32_t)frame->data[2] << 24) |
                   ((uint32_t)frame->data[3] << 16) |
                   ((uint32_t)frame->data[4] << 8) |
                   (uint32_t)frame->data[5];

    /*
     * Manual 5.5.13, Emm firmware:
     * angle = raw_position * 360 / 65536.
     */
    angle_deg = ((float)raw_position * 360.0f) / 65536.0f;
    if (frame->data[1] != 0U) {
        angle_deg = -angle_deg;
    }

    feedback->address = (uint8_t)(frame->id >> 8);
    feedback->angle_deg = angle_deg;
    feedback->raw_position = raw_position;
    feedback->negative = frame->data[1];

    return ZDT_STEPPER_OK;
}

ZdtStepper_Status ZdtStepper_ParseSpeedFeedback(const CanDriver_Frame *frame,
                                                ZdtStepper_SpeedFeedback *feedback)
{
    uint16_t raw_speed;
    float speed_rpm;

    if ((frame == NULL) || (feedback == NULL) || !ZdtStepper_IsResponseFrame(frame)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    if ((frame->dlc < 5U) ||
        (frame->data[0] != ZDT_CMD_READ_SPEED) ||
        ((frame->data[1] != 0U) && (frame->data[1] != 1U)) ||
        !ZdtStepper_HasValidChecksum(frame)) {
        return ZDT_STEPPER_ERROR;
    }

    raw_speed = ((uint16_t)frame->data[2] << 8) | (uint16_t)frame->data[3];

    /*
     * Manual 5.5.11, Emm firmware:
     * real-time speed is returned in RPM.
     */
    speed_rpm = (float)raw_speed;
    if (frame->data[1] != 0U) {
        speed_rpm = -speed_rpm;
    }

    feedback->address = (uint8_t)(frame->id >> 8);
    feedback->speed_rpm = speed_rpm;
    feedback->raw_speed = raw_speed;
    feedback->negative = frame->data[1];

    return ZDT_STEPPER_OK;
}

ZdtStepper_Status ZdtStepper_ParseStatusFeedback(const CanDriver_Frame *frame,
                                                 ZdtStepper_StatusFeedback *feedback)
{
    uint8_t flags;

    if ((frame == NULL) || (feedback == NULL) || !ZdtStepper_IsResponseFrame(frame)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    if ((frame->dlc < 3U) ||
        (frame->data[0] != ZDT_CMD_READ_STATUS) ||
        !ZdtStepper_HasValidChecksum(frame)) {
        return ZDT_STEPPER_ERROR;
    }

    flags = frame->data[1];
    feedback->address = (uint8_t)(frame->id >> 8);
    feedback->flags = flags;
    feedback->enabled = ((flags & ZDT_STEPPER_STATUS_FLAG_ENABLED) != 0U) ? 1U : 0U;
    feedback->position_reached = ((flags & ZDT_STEPPER_STATUS_FLAG_POSITION_REACHED) != 0U) ? 1U : 0U;
    feedback->stalled = ((flags & ZDT_STEPPER_STATUS_FLAG_STALL) != 0U) ? 1U : 0U;
    feedback->stall_protection = ((flags & ZDT_STEPPER_STATUS_FLAG_STALL_PROTECTION) != 0U) ? 1U : 0U;
    feedback->left_limit = ((flags & ZDT_STEPPER_STATUS_FLAG_LEFT_LIMIT) != 0U) ? 1U : 0U;
    feedback->right_limit = ((flags & ZDT_STEPPER_STATUS_FLAG_RIGHT_LIMIT) != 0U) ? 1U : 0U;
    feedback->power_loss = ((flags & ZDT_STEPPER_STATUS_FLAG_POWER_LOSS) != 0U) ? 1U : 0U;

    return ZDT_STEPPER_OK;
}

static ZdtStepper_Status ZdtStepper_SendCommand(ZdtStepper_Handle *motor,
                                                const uint8_t *command,
                                                uint8_t length)
{
    return ZdtStepper_SendByAddress(motor->address, command, length, motor->timeout_ms);
}

static ZdtStepper_Status ZdtStepper_SendByAddress(uint8_t address,
                                                  const uint8_t *command,
                                                  uint8_t length,
                                                  uint32_t timeout_ms)
{
    CanDriver_Status can_status;
    uint8_t packet[ZDT_CAN_PACKET_BYTES];
    uint8_t command_index;
    uint8_t packet_index;
    uint8_t packet_len;

    if ((command == NULL) || (length == 0U)) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    if (length <= ZDT_CAN_PACKET_BYTES) {
        return ZdtStepper_MapCanStatus(
            CanDriver_SendExt(ZdtStepper_MakeCanExtId(address, 0U),
                              command,
                              length,
                              timeout_ms));
    }

    command_index = 0U;
    packet_index = 0U;
    while (command_index < length) {
        packet_len = 0U;
        packet[packet_len] = command[0];
        packet_len++;

        if (packet_index == 0U) {
            (void)memcpy(&packet[packet_len], &command[1], ZDT_CAN_PACKET_BYTES - 1U);
            packet_len = ZDT_CAN_PACKET_BYTES;
            command_index = ZDT_CAN_PACKET_BYTES;
        } else {
            while ((command_index < length) && (packet_len < ZDT_CAN_PACKET_BYTES)) {
                packet[packet_len] = command[command_index];
                packet_len++;
                command_index++;
            }
        }

        can_status = CanDriver_SendExt(ZdtStepper_MakeCanExtId(address, packet_index),
                                       packet,
                                       packet_len,
                                       timeout_ms);
        if (can_status != CAN_DRIVER_OK) {
            return ZdtStepper_MapCanStatus(can_status);
        }

        packet_index++;
    }

    return ZDT_STEPPER_OK;
}

static ZdtStepper_Status ZdtStepper_MapCanStatus(CanDriver_Status status)
{
    if (status == CAN_DRIVER_OK) {
        return ZDT_STEPPER_OK;
    }
    if (status == CAN_DRIVER_INVALID_ARG) {
        return ZDT_STEPPER_INVALID_ARG;
    }

    return ZDT_STEPPER_CAN_ERROR;
}

static uint8_t ZdtStepper_IsValidMotor(const ZdtStepper_Handle *motor)
{
    return (motor != NULL) ? 1U : 0U;
}

static uint8_t ZdtStepper_NormalizeFlag(uint8_t flag)
{
    return (flag != 0U) ? 1U : 0U;
}

static uint8_t ZdtStepper_HasValidChecksum(const CanDriver_Frame *frame)
{
    return ((frame != NULL) &&
            (frame->dlc > 0U) &&
            (frame->data[frame->dlc - 1U] == ZDT_STEPPER_CHECKSUM)) ? 1U : 0U;
}

static uint8_t ZdtStepper_IsReplyCode(uint8_t value)
{
    return ((value == ZDT_STEPPER_REPLY_OK) ||
            (value == ZDT_STEPPER_REPLY_AT_ZERO) ||
            (value == ZDT_STEPPER_REPLY_LIMIT_TRIGGERED) ||
            (value == ZDT_STEPPER_REPLY_CONDITION_NOT_MET) ||
            (value == ZDT_STEPPER_REPLY_COMMAND_ERROR) ||
            (value == ZDT_STEPPER_REPLY_COMPLETE)) ? 1U : 0U;
}
