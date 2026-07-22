#include "can_driver.h"

#include <string.h>

#include "FreeRTOS.h"
#include "can.h"
#include "cmsis_os2.h"
#include "task.h"

#ifndef CAN_DRIVER_FILTER_BANK
#define CAN_DRIVER_FILTER_BANK 0U
#endif

#ifndef CAN_DRIVER_SLAVE_START_FILTER_BANK
#define CAN_DRIVER_SLAVE_START_FILTER_BANK 14U
#endif

#define CAN_DRIVER_STD_ID_MAX 0x7FFU
#define CAN_DRIVER_EXT_ID_MAX 0x1FFFFFFFU
#define CAN_DRIVER_MAX_DLC 8U
#define CAN_DRIVER_TX_MAILBOX_COUNT 3U
#define CAN_DRIVER_RX_WORKER_STACK_BYTES 1024U
#define CAN_DRIVER_TX_WORKER_STACK_BYTES 1024U
#define CAN_DRIVER_NOTIFY_WAIT_MS 2U
#define CAN_DRIVER_TX_NOTIFY_FLAG (1UL << 0)
#define CAN_DRIVER_TX_DONE_QUEUE_LENGTH CAN_DRIVER_TX_QUEUE_LENGTH

typedef struct {
    CanDriver_Frame frame;
    CanDriver_Status status;
} CanDriver_TxEvent;

static const osThreadAttr_t s_rx_task_attributes = {
    .name = "canRxTask",
    .stack_size = CAN_DRIVER_RX_WORKER_STACK_BYTES,
    .priority = osPriorityAboveNormal,
};
static const osThreadAttr_t s_tx_task_attributes = {
    .name = "canTxTask",
    .stack_size = CAN_DRIVER_TX_WORKER_STACK_BYTES,
    .priority = osPriorityAboveNormal,
};

static osMessageQueueId_t s_rx_irq_queue;
static osMessageQueueId_t s_rx_queue;
static osMessageQueueId_t s_tx_queue;
static osMessageQueueId_t s_tx_done_queue;
static osThreadId_t s_rx_task_handle;
static osThreadId_t s_tx_task_handle;
static CanDriver_RxCallback s_rx_callback;
static CanDriver_TxCallback s_tx_callback;
static volatile uint8_t s_initialized;
static volatile uint8_t s_started;
static volatile uint8_t s_error;
static CanDriver_Stats s_stats;
static CanDriver_Frame s_tx_mailbox_frames[CAN_DRIVER_TX_MAILBOX_COUNT];
static uint8_t s_tx_mailbox_valid[CAN_DRIVER_TX_MAILBOX_COUNT];
static CanDriver_Frame s_tx_retry_frame;
static uint8_t s_tx_retry_valid;

static uint32_t CanDriver_TimeoutToTicks(uint32_t timeout_ms);
static uint8_t CanDriver_IsSchedulerRunning(void);
static CanDriver_Status CanDriver_MapHalStatus(HAL_StatusTypeDef status);
static CanDriver_Status CanDriver_ValidateFrame(const CanDriver_Frame *frame);
static void CanDriver_CopyRxFrame(const CAN_RxHeaderTypeDef *rx_header,
                                  const uint8_t *data,
                                  CanDriver_Frame *frame);
static void CanDriver_RxTask(void *argument);
static void CanDriver_TxTask(void *argument);
static void CanDriver_TxDrainQueue(void);
static CanDriver_Status CanDriver_TxStartFrame(const CanDriver_Frame *frame);
static void CanDriver_TxDispatchDoneEvents(void);
static uint8_t CanDriver_MailboxToIndex(uint32_t mailbox, uint8_t *index);
static void CanDriver_HandleTxMailboxFromIsr(CAN_HandleTypeDef *hcan,
                                             uint32_t mailbox,
                                             CanDriver_Status status);
static uint32_t CanDriver_ActiveNotifications(void);
static void CanDriver_NotifyTxTaskFromTask(void);
static void CanDriver_NotifyTxTaskFromIsr(void);
static CanDriver_Status CanDriver_RegisterHalCallbacks(void);
static void can_rx_fifo0_msg_pending_callback(CAN_HandleTypeDef *hcan);
static void can_tx_mailbox0_complete_callback(CAN_HandleTypeDef *hcan);
static void can_tx_mailbox1_complete_callback(CAN_HandleTypeDef *hcan);
static void can_tx_mailbox2_complete_callback(CAN_HandleTypeDef *hcan);
static void can_tx_mailbox0_abort_callback(CAN_HandleTypeDef *hcan);
static void can_tx_mailbox1_abort_callback(CAN_HandleTypeDef *hcan);
static void can_tx_mailbox2_abort_callback(CAN_HandleTypeDef *hcan);
static void can_error_callback(CAN_HandleTypeDef *hcan);

static uint32_t CanDriver_TimeoutToTicks(uint32_t timeout_ms)
{
    if (timeout_ms == CAN_DRIVER_WAIT_FOREVER) {
        return osWaitForever;
    }

    return (uint32_t)((((uint64_t)timeout_ms * osKernelGetTickFreq()) + 999ULL) / 1000ULL);
}

static uint8_t CanDriver_IsSchedulerRunning(void)
{
    return (osKernelGetState() == osKernelRunning) ? 1U : 0U;
}

static CanDriver_Status CanDriver_MapHalStatus(HAL_StatusTypeDef status)
{
    if (status == HAL_OK) {
        return CAN_DRIVER_OK;
    }
    if (status == HAL_BUSY) {
        return CAN_DRIVER_BUSY;
    }
    if (status == HAL_TIMEOUT) {
        return CAN_DRIVER_TIMEOUT;
    }

    return CAN_DRIVER_ERROR;
}

static CanDriver_Status CanDriver_ValidateFrame(const CanDriver_Frame *frame)
{
    if (frame == NULL) {
        return CAN_DRIVER_INVALID_ARG;
    }

    if (frame->dlc > CAN_DRIVER_MAX_DLC) {
        return CAN_DRIVER_INVALID_ARG;
    }

    if ((frame->id_type == CAN_DRIVER_ID_STD) && (frame->id > CAN_DRIVER_STD_ID_MAX)) {
        return CAN_DRIVER_INVALID_ARG;
    }

    if ((frame->id_type == CAN_DRIVER_ID_EXT) && (frame->id > CAN_DRIVER_EXT_ID_MAX)) {
        return CAN_DRIVER_INVALID_ARG;
    }

    if ((frame->id_type != CAN_DRIVER_ID_STD) && (frame->id_type != CAN_DRIVER_ID_EXT)) {
        return CAN_DRIVER_INVALID_ARG;
    }

    if ((frame->frame_type != CAN_DRIVER_FRAME_DATA) &&
        (frame->frame_type != CAN_DRIVER_FRAME_REMOTE)) {
        return CAN_DRIVER_INVALID_ARG;
    }

    return CAN_DRIVER_OK;
}

static void CanDriver_CopyRxFrame(const CAN_RxHeaderTypeDef *rx_header,
                                  const uint8_t *data,
                                  CanDriver_Frame *frame)
{
    (void)memset(frame, 0, sizeof(*frame));

    if (rx_header->IDE == CAN_ID_EXT) {
        frame->id = rx_header->ExtId;
        frame->id_type = CAN_DRIVER_ID_EXT;
    } else {
        frame->id = rx_header->StdId;
        frame->id_type = CAN_DRIVER_ID_STD;
    }

    frame->frame_type = (rx_header->RTR == CAN_RTR_REMOTE) ?
                        CAN_DRIVER_FRAME_REMOTE :
                        CAN_DRIVER_FRAME_DATA;
    frame->dlc = rx_header->DLC;
    frame->timestamp_ms = HAL_GetTick();

    if ((data != NULL) && (frame->dlc <= CAN_DRIVER_MAX_DLC)) {
        (void)memcpy(frame->data, data, frame->dlc);
    }
}

static void CanDriver_RxTask(void *argument)
{
    CanDriver_Frame frame;
    CanDriver_RxCallback callback;

    (void)argument;

    for (;;) {
        if (osMessageQueueGet(s_rx_irq_queue, &frame, NULL, osWaitForever) == osOK) {
            taskENTER_CRITICAL();
            s_stats.rx_count++;
            taskEXIT_CRITICAL();

            if (s_rx_queue != NULL) {
                if (osMessageQueuePut(s_rx_queue, &frame, 0U, 0U) != osOK) {
                    taskENTER_CRITICAL();
                    s_stats.rx_dropped++;
                    taskEXIT_CRITICAL();
                }
            }

            callback = s_rx_callback;
            if (callback != NULL) {
                callback(&frame);
            }
        }
    }
}

static void CanDriver_TxTask(void *argument)
{
    (void)argument;

    for (;;) {
        CanDriver_TxDispatchDoneEvents();

        if (s_started) {
            CanDriver_TxDrainQueue();
        }

        CanDriver_TxDispatchDoneEvents();
        (void)osThreadFlagsWait(CAN_DRIVER_TX_NOTIFY_FLAG,
                                osFlagsWaitAny,
                                CanDriver_TimeoutToTicks(CAN_DRIVER_NOTIFY_WAIT_MS));
    }
}

static void CanDriver_TxDrainQueue(void)
{
    CanDriver_Frame frame;
    CanDriver_Status status;

    while (s_started && (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0U)) {
        if (s_tx_retry_valid) {
            taskENTER_CRITICAL();
            frame = s_tx_retry_frame;
            s_tx_retry_valid = 0U;
            taskEXIT_CRITICAL();
        } else {
            if (osMessageQueueGet(s_tx_queue, &frame, NULL, 0U) != osOK) {
                break;
            }
        }

        status = CanDriver_TxStartFrame(&frame);
        if (status == CAN_DRIVER_BUSY) {
            taskENTER_CRITICAL();
            s_tx_retry_frame = frame;
            s_tx_retry_valid = 1U;
            taskEXIT_CRITICAL();
            break;
        }

        if (status != CAN_DRIVER_OK) {
            CanDriver_TxEvent event;

            taskENTER_CRITICAL();
            s_stats.tx_failed++;
            taskEXIT_CRITICAL();

            event.frame = frame;
            event.status = status;
            (void)osMessageQueuePut(s_tx_done_queue, &event, 0U, 0U);
        }
    }
}

static CanDriver_Status CanDriver_TxStartFrame(const CanDriver_Frame *frame)
{
    CAN_TxHeaderTypeDef tx_header;
    HAL_StatusTypeDef hal_status;
    uint32_t mailbox = 0U;
    uint8_t mailbox_index = 0U;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U) {
        return CAN_DRIVER_BUSY;
    }

    (void)memset(&tx_header, 0, sizeof(tx_header));
    tx_header.IDE = (frame->id_type == CAN_DRIVER_ID_EXT) ? CAN_ID_EXT : CAN_ID_STD;
    tx_header.RTR = (frame->frame_type == CAN_DRIVER_FRAME_REMOTE) ? CAN_RTR_REMOTE : CAN_RTR_DATA;
    tx_header.DLC = frame->dlc;
    tx_header.TransmitGlobalTime = DISABLE;

    if (frame->id_type == CAN_DRIVER_ID_EXT) {
        tx_header.ExtId = frame->id;
    } else {
        tx_header.StdId = frame->id;
    }

    taskENTER_CRITICAL();
    hal_status = HAL_CAN_AddTxMessage(&hcan1, &tx_header, (uint8_t *)frame->data, &mailbox);
    if ((hal_status == HAL_OK) && CanDriver_MailboxToIndex(mailbox, &mailbox_index)) {
        s_tx_mailbox_frames[mailbox_index] = *frame;
        s_tx_mailbox_valid[mailbox_index] = 1U;
    }
    taskEXIT_CRITICAL();

    if (hal_status != HAL_OK) {
        s_stats.last_hal_error = HAL_CAN_GetError(&hcan1);
        return CanDriver_MapHalStatus(hal_status);
    }

    return CAN_DRIVER_OK;
}

static void CanDriver_TxDispatchDoneEvents(void)
{
    CanDriver_TxEvent event;
    CanDriver_TxCallback callback;

    while (osMessageQueueGet(s_tx_done_queue, &event, NULL, 0U) == osOK) {
        callback = s_tx_callback;
        if (callback != NULL) {
            callback(&event.frame, event.status);
        }
    }
}

static uint8_t CanDriver_MailboxToIndex(uint32_t mailbox, uint8_t *index)
{
    if (index == NULL) {
        return 0U;
    }

    if (mailbox == CAN_TX_MAILBOX0) {
        *index = 0U;
        return 1U;
    }
    if (mailbox == CAN_TX_MAILBOX1) {
        *index = 1U;
        return 1U;
    }
    if (mailbox == CAN_TX_MAILBOX2) {
        *index = 2U;
        return 1U;
    }

    return 0U;
}

static void CanDriver_HandleTxMailboxFromIsr(CAN_HandleTypeDef *hcan,
                                             uint32_t mailbox,
                                             CanDriver_Status status)
{
    CanDriver_TxEvent event;
    uint8_t mailbox_index = 0U;

    if (hcan != &hcan1) {
        return;
    }

    if (!CanDriver_MailboxToIndex(mailbox, &mailbox_index)) {
        return;
    }

    (void)memset(&event, 0, sizeof(event));
    event.status = status;

    if (s_tx_mailbox_valid[mailbox_index]) {
        event.frame = s_tx_mailbox_frames[mailbox_index];
        s_tx_mailbox_valid[mailbox_index] = 0U;
    }

    if (status == CAN_DRIVER_OK) {
        s_stats.tx_completed++;
    } else {
        s_stats.tx_failed++;
    }

    if (s_tx_done_queue != NULL) {
        if (osMessageQueuePut(s_tx_done_queue, &event, 0U, 0U) != osOK) {
            s_stats.tx_dropped++;
        }
    }

    CanDriver_NotifyTxTaskFromIsr();
}

static uint32_t CanDriver_ActiveNotifications(void)
{
    return CAN_IT_TX_MAILBOX_EMPTY |
           CAN_IT_RX_FIFO0_MSG_PENDING |
           CAN_IT_ERROR |
           CAN_IT_BUSOFF;
}

static void CanDriver_NotifyTxTaskFromTask(void)
{
    if ((s_tx_task_handle != NULL) && CanDriver_IsSchedulerRunning()) {
        (void)osThreadFlagsSet(s_tx_task_handle, CAN_DRIVER_TX_NOTIFY_FLAG);
    }
}

static void CanDriver_NotifyTxTaskFromIsr(void)
{
    if (s_tx_task_handle != NULL) {
        (void)osThreadFlagsSet(s_tx_task_handle, CAN_DRIVER_TX_NOTIFY_FLAG);
    }
}

static CanDriver_Status CanDriver_RegisterHalCallbacks(void)
{
    if (HAL_CAN_RegisterCallback(&hcan1,
                                 HAL_CAN_RX_FIFO0_MSG_PENDING_CB_ID,
                                 can_rx_fifo0_msg_pending_callback) != HAL_OK) {
        return CAN_DRIVER_ERROR;
    }

    if (HAL_CAN_RegisterCallback(&hcan1,
                                 HAL_CAN_TX_MAILBOX0_COMPLETE_CB_ID,
                                 can_tx_mailbox0_complete_callback) != HAL_OK) {
        return CAN_DRIVER_ERROR;
    }

    if (HAL_CAN_RegisterCallback(&hcan1,
                                 HAL_CAN_TX_MAILBOX1_COMPLETE_CB_ID,
                                 can_tx_mailbox1_complete_callback) != HAL_OK) {
        return CAN_DRIVER_ERROR;
    }

    if (HAL_CAN_RegisterCallback(&hcan1,
                                 HAL_CAN_TX_MAILBOX2_COMPLETE_CB_ID,
                                 can_tx_mailbox2_complete_callback) != HAL_OK) {
        return CAN_DRIVER_ERROR;
    }

    if (HAL_CAN_RegisterCallback(&hcan1,
                                 HAL_CAN_TX_MAILBOX0_ABORT_CB_ID,
                                 can_tx_mailbox0_abort_callback) != HAL_OK) {
        return CAN_DRIVER_ERROR;
    }

    if (HAL_CAN_RegisterCallback(&hcan1,
                                 HAL_CAN_TX_MAILBOX1_ABORT_CB_ID,
                                 can_tx_mailbox1_abort_callback) != HAL_OK) {
        return CAN_DRIVER_ERROR;
    }

    if (HAL_CAN_RegisterCallback(&hcan1,
                                 HAL_CAN_TX_MAILBOX2_ABORT_CB_ID,
                                 can_tx_mailbox2_abort_callback) != HAL_OK) {
        return CAN_DRIVER_ERROR;
    }

    if (HAL_CAN_RegisterCallback(&hcan1,
                                 HAL_CAN_ERROR_CB_ID,
                                 can_error_callback) != HAL_OK) {
        return CAN_DRIVER_ERROR;
    }

    return CAN_DRIVER_OK;
}

CanDriver_Status CanDriver_Init(void)
{
    CanDriver_Status status;

    if (s_rx_irq_queue == NULL) {
        s_rx_irq_queue = osMessageQueueNew(CAN_DRIVER_RX_QUEUE_LENGTH, sizeof(CanDriver_Frame), NULL);
        if (s_rx_irq_queue == NULL) {
            return CAN_DRIVER_NO_MEMORY;
        }
    }

    if (s_rx_queue == NULL) {
        s_rx_queue = osMessageQueueNew(CAN_DRIVER_RX_QUEUE_LENGTH, sizeof(CanDriver_Frame), NULL);
        if (s_rx_queue == NULL) {
            return CAN_DRIVER_NO_MEMORY;
        }
    }

    if (s_tx_queue == NULL) {
        s_tx_queue = osMessageQueueNew(CAN_DRIVER_TX_QUEUE_LENGTH, sizeof(CanDriver_Frame), NULL);
        if (s_tx_queue == NULL) {
            return CAN_DRIVER_NO_MEMORY;
        }
    }

    if (s_tx_done_queue == NULL) {
        s_tx_done_queue = osMessageQueueNew(CAN_DRIVER_TX_DONE_QUEUE_LENGTH,
                                            sizeof(CanDriver_TxEvent),
                                            NULL);
        if (s_tx_done_queue == NULL) {
            return CAN_DRIVER_NO_MEMORY;
        }
    }

    if (s_rx_task_handle == NULL) {
        s_rx_task_handle = osThreadNew(CanDriver_RxTask, NULL, &s_rx_task_attributes);
        if (s_rx_task_handle == NULL) {
            return CAN_DRIVER_NO_MEMORY;
        }
    }

    if (s_tx_task_handle == NULL) {
        s_tx_task_handle = osThreadNew(CanDriver_TxTask, NULL, &s_tx_task_attributes);
        if (s_tx_task_handle == NULL) {
            return CAN_DRIVER_NO_MEMORY;
        }
    }

    status = CanDriver_RegisterHalCallbacks();
    if (status != CAN_DRIVER_OK) {
        s_error = 1U;
        s_stats.last_hal_error = HAL_CAN_GetError(&hcan1);
        return status;
    }

    status = CanDriver_ConfigAcceptAll();
    if (status != CAN_DRIVER_OK) {
        return status;
    }

    CanDriver_ResetStats();
    s_initialized = 1U;
    s_error = 0U;

    return CAN_DRIVER_OK;
}

CanDriver_Status CanDriver_Start(void)
{
    HAL_StatusTypeDef hal_status;

    if (!s_initialized) {
        return CAN_DRIVER_NOT_STARTED;
    }

    if (s_started) {
        return CAN_DRIVER_OK;
    }

    hal_status = HAL_CAN_Start(&hcan1);
    if (hal_status != HAL_OK) {
        s_error = 1U;
        s_stats.last_hal_error = HAL_CAN_GetError(&hcan1);
        return CanDriver_MapHalStatus(hal_status);
    }

    hal_status = HAL_CAN_ActivateNotification(&hcan1, CanDriver_ActiveNotifications());
    if (hal_status != HAL_OK) {
        s_error = 1U;
        s_stats.last_hal_error = HAL_CAN_GetError(&hcan1);
        return CanDriver_MapHalStatus(hal_status);
    }

    s_started = 1U;
    s_error = 0U;
    (void)HAL_CAN_ResetError(&hcan1);
    CanDriver_NotifyTxTaskFromTask();

    return CAN_DRIVER_OK;
}

CanDriver_Status CanDriver_Stop(void)
{
    HAL_StatusTypeDef hal_status;

    if (!s_initialized) {
        return CAN_DRIVER_NOT_STARTED;
    }

    (void)HAL_CAN_DeactivateNotification(&hcan1, CanDriver_ActiveNotifications());
    hal_status = HAL_CAN_Stop(&hcan1);
    if (hal_status != HAL_OK) {
        s_error = 1U;
        s_stats.last_hal_error = HAL_CAN_GetError(&hcan1);
        return CanDriver_MapHalStatus(hal_status);
    }

    s_started = 0U;

    return CAN_DRIVER_OK;
}

CanDriver_Status CanDriver_ConfigAcceptAll(void)
{
    CAN_FilterTypeDef filter_config;

    (void)memset(&filter_config, 0, sizeof(filter_config));
    filter_config.FilterBank = CAN_DRIVER_FILTER_BANK;
    filter_config.FilterMode = CAN_FILTERMODE_IDMASK;
    filter_config.FilterScale = CAN_FILTERSCALE_32BIT;
    filter_config.FilterIdHigh = 0x0000U;
    filter_config.FilterIdLow = 0x0000U;
    filter_config.FilterMaskIdHigh = 0x0000U;
    filter_config.FilterMaskIdLow = 0x0000U;
    filter_config.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter_config.FilterActivation = ENABLE;
    filter_config.SlaveStartFilterBank = CAN_DRIVER_SLAVE_START_FILTER_BANK;

    return CanDriver_MapHalStatus(HAL_CAN_ConfigFilter(&hcan1, &filter_config));
}

CanDriver_Status CanDriver_ConfigStdMask(uint16_t std_id, uint16_t std_mask)
{
    CAN_FilterTypeDef filter_config;

    if ((std_id > CAN_DRIVER_STD_ID_MAX) || (std_mask > CAN_DRIVER_STD_ID_MAX)) {
        return CAN_DRIVER_INVALID_ARG;
    }

    (void)memset(&filter_config, 0, sizeof(filter_config));
    filter_config.FilterBank = CAN_DRIVER_FILTER_BANK;
    filter_config.FilterMode = CAN_FILTERMODE_IDMASK;
    filter_config.FilterScale = CAN_FILTERSCALE_32BIT;
    filter_config.FilterIdHigh = (uint16_t)(std_id << 5);
    filter_config.FilterIdLow = 0x0000U;
    filter_config.FilterMaskIdHigh = (uint16_t)(std_mask << 5);
    filter_config.FilterMaskIdLow = 0x0000U;
    filter_config.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter_config.FilterActivation = ENABLE;
    filter_config.SlaveStartFilterBank = CAN_DRIVER_SLAVE_START_FILTER_BANK;

    return CanDriver_MapHalStatus(HAL_CAN_ConfigFilter(&hcan1, &filter_config));
}

CanDriver_Status CanDriver_Send(const CanDriver_Frame *frame, uint32_t timeout_ms)
{
    uint32_t timeout_ticks;
    CanDriver_Status status;

    status = CanDriver_ValidateFrame(frame);
    if (status != CAN_DRIVER_OK) {
        return status;
    }

    if (!s_started) {
        return CAN_DRIVER_NOT_STARTED;
    }

    if (s_tx_queue == NULL) {
        return CAN_DRIVER_NO_MEMORY;
    }

    timeout_ticks = CanDriver_IsSchedulerRunning() ? CanDriver_TimeoutToTicks(timeout_ms) : 0U;
    if (osMessageQueuePut(s_tx_queue, frame, 0U, timeout_ticks) == osOK) {
        taskENTER_CRITICAL();
        s_stats.tx_count++;
        taskEXIT_CRITICAL();
        CanDriver_NotifyTxTaskFromTask();
        return CAN_DRIVER_OK;
    }

    taskENTER_CRITICAL();
    s_stats.tx_dropped++;
    taskEXIT_CRITICAL();

    return (timeout_ms == 0U) ? CAN_DRIVER_BUSY : CAN_DRIVER_TIMEOUT;
}

CanDriver_Status CanDriver_SendStd(uint16_t std_id, const uint8_t *data, uint8_t dlc, uint32_t timeout_ms)
{
    CanDriver_Frame frame;

    if ((dlc > CAN_DRIVER_MAX_DLC) || ((dlc > 0U) && (data == NULL))) {
        return CAN_DRIVER_INVALID_ARG;
    }

    (void)memset(&frame, 0, sizeof(frame));
    frame.id = std_id;
    frame.id_type = CAN_DRIVER_ID_STD;
    frame.frame_type = CAN_DRIVER_FRAME_DATA;
    frame.dlc = dlc;
    if (dlc > 0U) {
        (void)memcpy(frame.data, data, dlc);
    }

    return CanDriver_Send(&frame, timeout_ms);
}

CanDriver_Status CanDriver_SendExt(uint32_t ext_id, const uint8_t *data, uint8_t dlc, uint32_t timeout_ms)
{
    CanDriver_Frame frame;

    if ((dlc > CAN_DRIVER_MAX_DLC) || ((dlc > 0U) && (data == NULL))) {
        return CAN_DRIVER_INVALID_ARG;
    }

    (void)memset(&frame, 0, sizeof(frame));
    frame.id = ext_id;
    frame.id_type = CAN_DRIVER_ID_EXT;
    frame.frame_type = CAN_DRIVER_FRAME_DATA;
    frame.dlc = dlc;
    if (dlc > 0U) {
        (void)memcpy(frame.data, data, dlc);
    }

    return CanDriver_Send(&frame, timeout_ms);
}

CanDriver_Status CanDriver_Receive(CanDriver_Frame *frame, uint32_t timeout_ms)
{
    uint32_t timeout_ticks;

    if (frame == NULL) {
        return CAN_DRIVER_INVALID_ARG;
    }

    if (s_rx_queue == NULL) {
        return CAN_DRIVER_NO_MEMORY;
    }

    timeout_ticks = CanDriver_IsSchedulerRunning() ? CanDriver_TimeoutToTicks(timeout_ms) : 0U;
    if (osMessageQueueGet(s_rx_queue, frame, NULL, timeout_ticks) == osOK) {
        return CAN_DRIVER_OK;
    }

    return (timeout_ms == 0U) ? CAN_DRIVER_QUEUE_EMPTY : CAN_DRIVER_TIMEOUT;
}

void CanDriver_RegisterRxCallback(CanDriver_RxCallback callback)
{
    taskENTER_CRITICAL();
    s_rx_callback = callback;
    taskEXIT_CRITICAL();
}

void CanDriver_RegisterTxCallback(CanDriver_TxCallback callback)
{
    taskENTER_CRITICAL();
    s_tx_callback = callback;
    taskEXIT_CRITICAL();
}

CanDriver_State CanDriver_GetState(void)
{
    if (s_error) {
        return CAN_DRIVER_STATE_ERROR;
    }
    if (s_started) {
        return CAN_DRIVER_STATE_STARTED;
    }
    if (s_initialized) {
        return CAN_DRIVER_STATE_READY;
    }

    return CAN_DRIVER_STATE_RESET;
}

uint32_t CanDriver_GetError(void)
{
    return HAL_CAN_GetError(&hcan1);
}

void CanDriver_GetStats(CanDriver_Stats *stats)
{
    if (stats == NULL) {
        return;
    }

    taskENTER_CRITICAL();
    *stats = s_stats;
    taskEXIT_CRITICAL();
}

void CanDriver_ResetStats(void)
{
    taskENTER_CRITICAL();
    (void)memset(&s_stats, 0, sizeof(s_stats));
    (void)memset(s_tx_mailbox_valid, 0, sizeof(s_tx_mailbox_valid));
    s_tx_retry_valid = 0U;
    taskEXIT_CRITICAL();
}

CanDriver_Status CanDriver_RecoverBusOff(void)
{
    HAL_StatusTypeDef hal_status;

    if (!s_initialized) {
        return CAN_DRIVER_NOT_STARTED;
    }

    (void)HAL_CAN_DeactivateNotification(&hcan1, CanDriver_ActiveNotifications());
    (void)HAL_CAN_Stop(&hcan1);

    hal_status = HAL_CAN_Start(&hcan1);
    if (hal_status != HAL_OK) {
        s_error = 1U;
        s_stats.last_hal_error = HAL_CAN_GetError(&hcan1);
        return CanDriver_MapHalStatus(hal_status);
    }

    hal_status = HAL_CAN_ActivateNotification(&hcan1, CanDriver_ActiveNotifications());
    if (hal_status != HAL_OK) {
        s_error = 1U;
        s_stats.last_hal_error = HAL_CAN_GetError(&hcan1);
        return CanDriver_MapHalStatus(hal_status);
    }

    s_started = 1U;
    s_error = 0U;
    (void)HAL_CAN_ResetError(&hcan1);
    CanDriver_NotifyTxTaskFromTask();

    return CAN_DRIVER_OK;
}

static void can_rx_fifo0_msg_pending_callback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t data[CAN_DRIVER_MAX_DLC];
    CanDriver_Frame frame;

    if (hcan != &hcan1) {
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U) {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, data) != HAL_OK) {
            s_stats.rx_dropped++;
            s_stats.last_hal_error = HAL_CAN_GetError(hcan);
            break;
        }

        CanDriver_CopyRxFrame(&rx_header, data, &frame);
        if ((s_rx_irq_queue == NULL) ||
            (osMessageQueuePut(s_rx_irq_queue, &frame, 0U, 0U) != osOK)) {
            s_stats.rx_dropped++;
        }
    }
}

static void can_tx_mailbox0_complete_callback(CAN_HandleTypeDef *hcan)
{
    CanDriver_HandleTxMailboxFromIsr(hcan, CAN_TX_MAILBOX0, CAN_DRIVER_OK);
}

static void can_tx_mailbox1_complete_callback(CAN_HandleTypeDef *hcan)
{
    CanDriver_HandleTxMailboxFromIsr(hcan, CAN_TX_MAILBOX1, CAN_DRIVER_OK);
}

static void can_tx_mailbox2_complete_callback(CAN_HandleTypeDef *hcan)
{
    CanDriver_HandleTxMailboxFromIsr(hcan, CAN_TX_MAILBOX2, CAN_DRIVER_OK);
}

static void can_tx_mailbox0_abort_callback(CAN_HandleTypeDef *hcan)
{
    CanDriver_HandleTxMailboxFromIsr(hcan, CAN_TX_MAILBOX0, CAN_DRIVER_ERROR);
}

static void can_tx_mailbox1_abort_callback(CAN_HandleTypeDef *hcan)
{
    CanDriver_HandleTxMailboxFromIsr(hcan, CAN_TX_MAILBOX1, CAN_DRIVER_ERROR);
}

static void can_tx_mailbox2_abort_callback(CAN_HandleTypeDef *hcan)
{
    CanDriver_HandleTxMailboxFromIsr(hcan, CAN_TX_MAILBOX2, CAN_DRIVER_ERROR);
}

static void can_error_callback(CAN_HandleTypeDef *hcan)
{
    uint32_t error;

    if (hcan != &hcan1) {
        return;
    }

    error = HAL_CAN_GetError(hcan);
    s_error = 1U;
    s_stats.error_count++;
    s_stats.last_hal_error = error;

    if ((error & HAL_CAN_ERROR_BOF) != 0U) {
        s_stats.bus_off_count++;
    }

    CanDriver_NotifyTxTaskFromIsr();
}
