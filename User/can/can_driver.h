#ifndef CAN_DRIVER_H
#define CAN_DRIVER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#ifndef CAN_DRIVER_RX_QUEUE_LENGTH
#define CAN_DRIVER_RX_QUEUE_LENGTH 16U
#endif

#ifndef CAN_DRIVER_TX_QUEUE_LENGTH
#define CAN_DRIVER_TX_QUEUE_LENGTH 16U
#endif

#define CAN_DRIVER_WAIT_FOREVER 0xFFFFFFFFUL

typedef enum {
    CAN_DRIVER_OK = 0,
    CAN_DRIVER_ERROR,
    CAN_DRIVER_BUSY,
    CAN_DRIVER_TIMEOUT,
    CAN_DRIVER_INVALID_ARG,
    CAN_DRIVER_NO_MEMORY,
    CAN_DRIVER_NOT_STARTED,
    CAN_DRIVER_QUEUE_EMPTY
} CanDriver_Status;

typedef enum {
    CAN_DRIVER_ID_STD = 0,
    CAN_DRIVER_ID_EXT
} CanDriver_IdType;

typedef enum {
    CAN_DRIVER_FRAME_DATA = 0,
    CAN_DRIVER_FRAME_REMOTE
} CanDriver_FrameType;

typedef enum {
    CAN_DRIVER_STATE_RESET = 0,
    CAN_DRIVER_STATE_READY,
    CAN_DRIVER_STATE_STARTED,
    CAN_DRIVER_STATE_ERROR
} CanDriver_State;

typedef struct {
    uint32_t id;
    CanDriver_IdType id_type;
    CanDriver_FrameType frame_type;
    uint8_t dlc;
    uint8_t data[8];
    uint32_t timestamp_ms;
} CanDriver_Frame;

typedef struct {
    uint32_t rx_count;
    uint32_t rx_dropped;
    uint32_t tx_count;
    uint32_t tx_completed;
    uint32_t tx_dropped;
    uint32_t tx_failed;
    uint32_t error_count;
    uint32_t bus_off_count;
    uint32_t last_hal_error;
} CanDriver_Stats;

typedef void (*CanDriver_RxCallback)(const CanDriver_Frame *frame);
typedef void (*CanDriver_TxCallback)(const CanDriver_Frame *frame, CanDriver_Status status);

/*
 * Call order:
 *   MX_CAN1_Init();
 *   CanDriver_Init();
 *   CanDriver_Start();
 *
 * CanDriver_Init configures the filter and creates the internal CMSIS-RTOS
 * queues/tasks. It should run after CubeMX has initialized CAN1.
 */
CanDriver_Status CanDriver_Init(void);
CanDriver_Status CanDriver_Start(void);
CanDriver_Status CanDriver_Stop(void);

CanDriver_Status CanDriver_ConfigAcceptAll(void);
CanDriver_Status CanDriver_ConfigStdMask(uint16_t std_id, uint16_t std_mask);

/*
 * Send APIs enqueue frames into the driver TX queue. Return OK means the frame
 * was accepted by the software queue, not necessarily completed on the CAN bus.
 */
CanDriver_Status CanDriver_Send(const CanDriver_Frame *frame, uint32_t timeout_ms);
CanDriver_Status CanDriver_SendStd(uint16_t std_id, const uint8_t *data, uint8_t dlc, uint32_t timeout_ms);
CanDriver_Status CanDriver_SendExt(uint32_t ext_id, const uint8_t *data, uint8_t dlc, uint32_t timeout_ms);

CanDriver_Status CanDriver_Receive(CanDriver_Frame *frame, uint32_t timeout_ms);

/*
 * Callbacks are dispatched from driver tasks, not directly from CAN IRQ.
 * They may use normal CMSIS-RTOS APIs, but should still stay reasonably short.
 */
void CanDriver_RegisterRxCallback(CanDriver_RxCallback callback);
void CanDriver_RegisterTxCallback(CanDriver_TxCallback callback);

CanDriver_State CanDriver_GetState(void);
uint32_t CanDriver_GetError(void);
void CanDriver_GetStats(CanDriver_Stats *stats);
void CanDriver_ResetStats(void);
CanDriver_Status CanDriver_RecoverBusOff(void);

#ifdef __cplusplus
}
#endif

#endif
