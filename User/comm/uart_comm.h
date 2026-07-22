#ifndef __UART_COMM_H__
#define __UART_COMM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ========================================================================
 * Protocol constants
 * ======================================================================== */

#define UART_COMM_SOF               0xA5U
#define UART_COMM_MAX_DATA_LEN      251U
#define UART_COMM_CRC16_LEN         2U
#define UART_COMM_FRAME_OVERHEAD    3U   /* SOF(1) + Length(1) + Cmd(1) */
#define UART_COMM_MIN_FRAME_LEN     (UART_COMM_FRAME_OVERHEAD + UART_COMM_CRC16_LEN)
#define UART_COMM_MAX_FRAME_LEN     255U

/* ========================================================================
 * Command definitions (C → F401)
 * ======================================================================== */

#define UART_COMM_CMD_SET_WHEEL_SPEEDS   0x01U
#define UART_COMM_CMD_EMERGENCY_STOP     0x02U
#define UART_COMM_CMD_HEARTBEAT          0x03U

/* Command definitions (F401 → C) */
#define UART_COMM_CMD_WHEEL_FEEDBACK     0x81U
#define UART_COMM_CMD_MOTOR_STATUS       0x82U
#define UART_COMM_CMD_HEARTBEAT_ACK      0x83U

/* ========================================================================
 * Data structures
 * ======================================================================== */

typedef enum {
    UART_COMM_OK = 0,
    UART_COMM_ERROR,
    UART_COMM_CRC_ERROR,
    UART_COMM_FRAME_ERROR,
    UART_COMM_BUSY,
    UART_COMM_TIMEOUT
} UartComm_Status;

typedef struct {
    uint8_t  cmd;
    uint8_t  data_len;
    uint8_t  data[UART_COMM_MAX_DATA_LEN];
} UartComm_Frame;

typedef void (*UartComm_RxCallback)(const UartComm_Frame *frame);

/* ========================================================================
 * Public API
 * ======================================================================== */

UartComm_Status UartComm_Init(void);

UartComm_Status UartComm_SendFrame(uint8_t       cmd,
                                   const uint8_t *data,
                                   uint8_t       data_len);

UartComm_Status UartComm_SendWheelSpeeds(int16_t fl_rpm,
                                         int16_t fr_rpm,
                                         int16_t rl_rpm,
                                         int16_t rr_rpm);

UartComm_Status UartComm_SendEmergencyStop(void);
UartComm_Status UartComm_SendHeartbeat(void);

void UartComm_RegisterRxCallback(UartComm_RxCallback callback);

/*
 * Read the latest wheel-speed feedback received from the F401 lower board.
 * RPMs are signed: positive = forward, negative = reverse.
 * Returns true if feedback has been received at least once.
 */
bool UartComm_GetWheelFeedback(int16_t *fl_rpm,
                                int16_t *fr_rpm,
                                int16_t *rl_rpm,
                                int16_t *rr_rpm);

/* For testing / F401 side implementation */
uint16_t UartComm_CalcCRC16(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* __UART_COMM_H__ */
