#include "uart_comm.h"

#include <stdbool.h>
#include <string.h>
#include "cmsis_os2.h"
#include "stm32f4xx_hal.h"
#include "usart.h"
#include "uart_rc.h"

/* DMA handle for USART6 RX (defined in dma.c, extern'd in stm32f4xx_it.c) */
extern DMA_HandleTypeDef hdma_usart6_rx;

/* ========================================================================
 * Configuration
 * ======================================================================== */

#define UART_COMM_RX_DMA_BUF_SIZE    256U
#define UART_COMM_RX_QUEUE_LENGTH    64U
#define UART_COMM_TX_QUEUE_LENGTH    8U
#define UART_COMM_RX_TASK_STACK      512U
#define UART_COMM_TX_TASK_STACK      512U

/* ========================================================================
 * Software CRC-16/XMODEM lookup table (polynomial 0x1021)
 * STM32F4 CRC peripheral only supports CRC-32 (fixed poly 0x4C11DB7),
 * so we use a lookup table for CRC-16.
 * ======================================================================== */

static const uint16_t s_crc16_table[256] = {
    0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U,
    0x8108U, 0x9129U, 0xA14AU, 0xB16BU, 0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU,
    0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52B5U, 0x4294U, 0x72F7U, 0x62D6U,
    0x9339U, 0x8318U, 0xB37BU, 0xA35AU, 0xD3BDU, 0xC39CU, 0xF3FFU, 0xE3DEU,
    0x2462U, 0x3443U, 0x0420U, 0x1401U, 0x64E6U, 0x74C7U, 0x44A4U, 0x5485U,
    0xA56AU, 0xB54BU, 0x8528U, 0x9509U, 0xE5EEU, 0xF5CFU, 0xC5ACU, 0xD58DU,
    0x3653U, 0x2672U, 0x1611U, 0x0630U, 0x76D7U, 0x66F6U, 0x5695U, 0x46B4U,
    0xB75BU, 0xA77AU, 0x9719U, 0x8738U, 0xF7DFU, 0xE7FEU, 0xD79DU, 0xC7BCU,
    0x48C4U, 0x58E5U, 0x6886U, 0x78A7U, 0x0840U, 0x1861U, 0x2802U, 0x3823U,
    0xC9CCU, 0xD9EDU, 0xE98EU, 0xF9AFU, 0x8948U, 0x9969U, 0xA90AU, 0xB92BU,
    0x5AF5U, 0x4AD4U, 0x7AB7U, 0x6A96U, 0x1A71U, 0x0A50U, 0x3A33U, 0x2A12U,
    0xDBFDU, 0xCBDCU, 0xFBBFU, 0xEB9EU, 0x9B79U, 0x8B58U, 0xBB3BU, 0xAB1AU,
    0x6CA6U, 0x7C87U, 0x4CE4U, 0x5CC5U, 0x2C22U, 0x3C03U, 0x0C60U, 0x1C41U,
    0xEDAEU, 0xFD8FU, 0xCDECU, 0xDDCDU, 0xAD2AU, 0xBD0BU, 0x8D68U, 0x9D49U,
    0x7E97U, 0x6EB6U, 0x5ED5U, 0x4EF4U, 0x3E13U, 0x2E32U, 0x1E51U, 0x0E70U,
    0xFF9FU, 0xEFBEU, 0xDFDDU, 0xCFFCU, 0xBF1BU, 0xAF3AU, 0x9F59U, 0x8F78U,
    0x9188U, 0x81A9U, 0xB1CAU, 0xA1EBU, 0xD10CU, 0xC12DU, 0xF14EU, 0xE16FU,
    0x1080U, 0x00A1U, 0x30C2U, 0x20E3U, 0x5004U, 0x4025U, 0x7046U, 0x6067U,
    0x83B9U, 0x9398U, 0xA3FBU, 0xB3DAU, 0xC33DU, 0xD31CU, 0xE37FU, 0xF35EU,
    0x02B1U, 0x1290U, 0x22F3U, 0x32D2U, 0x4235U, 0x5214U, 0x6277U, 0x7256U,
    0xB5EAU, 0xA5CBU, 0x95A8U, 0x8589U, 0xF56EU, 0xE54FU, 0xD52CU, 0xC50DU,
    0x34E2U, 0x24C3U, 0x14A0U, 0x0481U, 0x7466U, 0x6447U, 0x5424U, 0x4405U,
    0xA7DBU, 0xB7FAU, 0x8799U, 0x97B8U, 0xE75FU, 0xF77EU, 0xC71DU, 0xD73CU,
    0x26D3U, 0x36F2U, 0x0691U, 0x16B0U, 0x6657U, 0x7676U, 0x4615U, 0x5634U,
    0xD94CU, 0xC96DU, 0xF90EU, 0xE92FU, 0x99C8U, 0x89E9U, 0xB98AU, 0xA9ABU,
    0x5844U, 0x4865U, 0x7806U, 0x6827U, 0x18C0U, 0x08E1U, 0x3882U, 0x28A3U,
    0xCB7DU, 0xDB5CU, 0xEB3FU, 0xFB1EU, 0x8BF9U, 0x9BD8U, 0xABBBU, 0xBB9AU,
    0x4A75U, 0x5A54U, 0x6A37U, 0x7A16U, 0x0AF1U, 0x1AD0U, 0x2AB3U, 0x3A92U,
    0xFD2EU, 0xED0FU, 0xDD6CU, 0xCD4DU, 0xBDAAU, 0xAD8BU, 0x9DE8U, 0x8DC9U,
    0x7C26U, 0x6C07U, 0x5C64U, 0x4C45U, 0x3CA2U, 0x2C83U, 0x1CE0U, 0x0CC1U,
    0xEF1FU, 0xFF3EU, 0xCF5DU, 0xDF7CU, 0xAF9BU, 0xBFBAU, 0x8FD9U, 0x9FF8U,
    0x6E17U, 0x7E36U, 0x4E55U, 0x5E74U, 0x2E93U, 0x3EB2U, 0x0ED1U, 0x1EF0U
};

/* ========================================================================
 * Frame state machine states
 * ======================================================================== */

typedef enum {
    FRAME_STATE_SOF = 0,
    FRAME_STATE_LENGTH,
    FRAME_STATE_DATA,
    FRAME_STATE_DISPATCH
} FrameState;

/* ========================================================================
 * Static variables
 * ======================================================================== */

static const osThreadAttr_t s_rx_task_attributes = {
    .name       = "uartRxTask",
    .stack_size = UART_COMM_RX_TASK_STACK,
    .priority   = osPriorityNormal,
};
static const osThreadAttr_t s_tx_task_attributes = {
    .name       = "uartTxTask",
    .stack_size = UART_COMM_TX_TASK_STACK,
    .priority   = osPriorityNormal,
};

static osMessageQueueId_t s_rx_queue;
static osMessageQueueId_t s_tx_queue;
static osThreadId_t       s_rx_task_handle;
static osThreadId_t       s_tx_task_handle;
static UartComm_RxCallback s_rx_callback;
static uint8_t             s_initialized;

/* Latest wheel-speed feedback from F401 (UART_COMM_CMD_WHEEL_FEEDBACK) */
static volatile int16_t s_wheel_fb_fl_rpm;
static volatile int16_t s_wheel_fb_fr_rpm;
static volatile int16_t s_wheel_fb_rl_rpm;
static volatile int16_t s_wheel_fb_rr_rpm;
static volatile uint8_t s_wheel_fb_valid;

static uint8_t s_rx_dma_buf[UART_COMM_RX_DMA_BUF_SIZE];

/* TX buffer for frame assembly */
static uint8_t s_tx_frame_buf[UART_COMM_MAX_FRAME_LEN + 1U];

/* ========================================================================
 * CRC-16/XMODEM via software lookup table
 * ======================================================================== */

uint16_t UartComm_CalcCRC16(const uint8_t *data, uint16_t len)
{
    uint16_t crc;
    uint16_t i;

    if ((data == NULL) || (len == 0U)) {
        return 0U;
    }

    crc = 0x0000U;

    for (i = 0U; i < len; i++) {
        crc = (uint16_t)((crc << 8) ^
               s_crc16_table[(uint8_t)((crc >> 8) ^ data[i])]);
    }

    return crc;
}

/* ========================================================================
 * RX task — frame assembly state machine
 * ======================================================================== */

static void UartComm_RxTask(void *argument)
{
    uint8_t   byte;
    FrameState state;
    uint8_t   frame_buf[UART_COMM_MAX_FRAME_LEN];
    uint8_t   frame_idx;
    uint8_t   expected_len;
    uint16_t  crc_received;
    uint16_t  crc_calc;
    UartComm_Frame rx_frame;

    (void)argument;
    (void)memset(frame_buf, 0, sizeof(frame_buf));

    state = FRAME_STATE_SOF;

    for (;;) {
        if (osMessageQueueGet(s_rx_queue, &byte, NULL, osWaitForever) != osOK) {
            continue;
        }

        switch (state) {
        case FRAME_STATE_SOF:
            if (byte == UART_COMM_SOF) {
                state = FRAME_STATE_LENGTH;
            }
            break;

        case FRAME_STATE_LENGTH:
            if ((byte >= UART_COMM_MIN_FRAME_LEN) &&
                (byte <= UART_COMM_MAX_FRAME_LEN)) {
                expected_len = byte;
                frame_idx = 0U;
                state = FRAME_STATE_DATA;
            } else {
                state = FRAME_STATE_SOF;
            }
            break;

        case FRAME_STATE_DATA:
            frame_buf[frame_idx] = byte;
            frame_idx++;

            if (frame_idx >= expected_len) {
                /* Complete frame received.
                 * frame_buf[0] = Cmd
                 * frame_buf[1 .. expected_len-3] = Data
                 * frame_buf[expected_len-2] = CRC16 high
                 * frame_buf[expected_len-1] = CRC16 low
                 */
                crc_received = ((uint16_t)frame_buf[expected_len - 2U] << 8) |
                               (uint16_t)frame_buf[expected_len - 1U];

                crc_calc = UartComm_CalcCRC16(frame_buf, expected_len - 2U);

                if (crc_received == crc_calc) {
                    rx_frame.cmd      = frame_buf[0];
                    rx_frame.data_len = expected_len - UART_COMM_MIN_FRAME_LEN;
                    if (rx_frame.data_len > 0U) {
                        (void)memcpy(rx_frame.data,
                                     &frame_buf[1],
                                     rx_frame.data_len);
                    }

                    /* Capture wheel-speed feedback from F401 */
                    if (rx_frame.cmd == UART_COMM_CMD_WHEEL_FEEDBACK &&
                        rx_frame.data_len >= 8U) {
                        s_wheel_fb_fl_rpm = (int16_t)(((uint16_t)rx_frame.data[0] << 8) |
                                                       (uint16_t)rx_frame.data[1]);
                        s_wheel_fb_fr_rpm = (int16_t)(((uint16_t)rx_frame.data[2] << 8) |
                                                       (uint16_t)rx_frame.data[3]);
                        s_wheel_fb_rl_rpm = (int16_t)(((uint16_t)rx_frame.data[4] << 8) |
                                                       (uint16_t)rx_frame.data[5]);
                        s_wheel_fb_rr_rpm = (int16_t)(((uint16_t)rx_frame.data[6] << 8) |
                                                       (uint16_t)rx_frame.data[7]);
                        s_wheel_fb_valid = 1U;
                    }

                    if (s_rx_callback != NULL) {
                        s_rx_callback(&rx_frame);
                    }
                }

                state = FRAME_STATE_SOF;
            }
            break;

        default:
            state = FRAME_STATE_SOF;
            break;
        }
    }
}

/* ========================================================================
 * TX task
 * ======================================================================== */

static void UartComm_TxTask(void *argument)
{
    uint8_t frame[UART_COMM_MAX_FRAME_LEN + 1U];
    uint8_t frame_len;

    (void)argument;

    for (;;) {
        if (osMessageQueueGet(s_tx_queue, frame, NULL, osWaitForever) != osOK) {
            continue;
        }

        frame_len = frame[0];

        /* Wait until previous DMA TX is done */
        while (huart6.gState == HAL_UART_STATE_BUSY_TX) {
            osDelay(1);
        }

        HAL_UART_Transmit_DMA(&huart6, &frame[1], frame_len);
    }
}

/* ========================================================================
 * UART RX callback (IDLE line / DMA complete)
 * ======================================================================== */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t rx_size)
{
    uint16_t i;

    if (huart == &huart1) {
        UartRc_OnRxComplete(rx_size);
        return;
    }

    if (huart != &huart6) {
        return;
    }

    if (s_rx_queue != NULL) {
        for (i = 0U; i < rx_size; i++) {
            (void)osMessageQueuePut(s_rx_queue, &s_rx_dma_buf[i], 0U, 0U);
        }
    }

    /* Restart DMA reception */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart6, s_rx_dma_buf,
                                 UART_COMM_RX_DMA_BUF_SIZE);
    __HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT);
}

/* ========================================================================
 * Frame builder helper
 * ======================================================================== */

static uint8_t UartComm_BuildFrame(uint8_t       cmd,
                                   const uint8_t *data,
                                   uint8_t       data_len,
                                   uint8_t       *frame_out)
{
    uint16_t crc;
    uint8_t  total_len;

    if ((data_len > UART_COMM_MAX_DATA_LEN) ||
        ((data_len > 0U) && (data == NULL)) ||
        (frame_out == NULL)) {
        return 0U;
    }

    total_len = data_len + UART_COMM_MIN_FRAME_LEN;

    /* frame_out[0] = total length (stored as header for TX task) */
    /* frame_out[1] = SOF */
    /* frame_out[2] = Length (data_len + 3) */
    /* frame_out[3] = Cmd */
    /* frame_out[4 .. 4+data_len-1] = Data */
    /* frame_out[4+data_len .. 4+data_len+1] = CRC16 */

    frame_out[0] = total_len;  /* length byte count for TX task (excl. this header byte) */
    frame_out[1] = UART_COMM_SOF;
    frame_out[2] = (uint8_t)(data_len + 3U);  /* Cmd(1) + Data + CRC(2) */
    frame_out[3] = cmd;

    if (data_len > 0U) {
        (void)memcpy(&frame_out[4], data, data_len);
    }

    crc = UartComm_CalcCRC16(&frame_out[3], data_len + 1U);
    frame_out[4U + data_len]       = (uint8_t)(crc >> 8);
    frame_out[4U + data_len + 1U]  = (uint8_t)(crc & 0xFFU);

    return total_len;
}

/* ========================================================================
 * Public API
 * ======================================================================== */

UartComm_Status UartComm_Init(void)
{
    if (s_initialized) {
        return UART_COMM_OK;
    }

    s_rx_queue = osMessageQueueNew(UART_COMM_RX_QUEUE_LENGTH,
                                   sizeof(uint8_t),
                                   NULL);
    if (s_rx_queue == NULL) {
        return UART_COMM_ERROR;
    }

    s_tx_queue = osMessageQueueNew(UART_COMM_TX_QUEUE_LENGTH,
                                   UART_COMM_MAX_FRAME_LEN + 1U,
                                   NULL);
    if (s_tx_queue == NULL) {
        return UART_COMM_ERROR;
    }

    s_rx_task_handle = osThreadNew(UartComm_RxTask, NULL,
                                   &s_rx_task_attributes);
    if (s_rx_task_handle == NULL) {
        return UART_COMM_ERROR;
    }

    s_tx_task_handle = osThreadNew(UartComm_TxTask, NULL,
                                   &s_tx_task_attributes);
    if (s_tx_task_handle == NULL) {
        return UART_COMM_ERROR;
    }

    /* Start DMA reception */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart6, s_rx_dma_buf,
                                 UART_COMM_RX_DMA_BUF_SIZE);
    __HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT);

    s_initialized = 1U;

    return UART_COMM_OK;
}

UartComm_Status UartComm_SendFrame(uint8_t       cmd,
                                   const uint8_t *data,
                                   uint8_t       data_len)
{
    uint8_t frame_len;

    if (!s_initialized) {
        return UART_COMM_ERROR;
    }

    frame_len = UartComm_BuildFrame(cmd, data, data_len, s_tx_frame_buf);
    if (frame_len == 0U) {
        return UART_COMM_FRAME_ERROR;
    }

    if (osMessageQueuePut(s_tx_queue, s_tx_frame_buf, 0U, 0U) != osOK) {
        return UART_COMM_BUSY;
    }

    return UART_COMM_OK;
}

UartComm_Status UartComm_SendWheelSpeeds(int16_t fl_rpm,
                                         int16_t fr_rpm,
                                         int16_t rl_rpm,
                                         int16_t rr_rpm)
{
    uint8_t data[8];

    data[0] = (uint8_t)(fl_rpm >> 8);
    data[1] = (uint8_t)(fl_rpm & 0xFFU);
    data[2] = (uint8_t)(fr_rpm >> 8);
    data[3] = (uint8_t)(fr_rpm & 0xFFU);
    data[4] = (uint8_t)(rl_rpm >> 8);
    data[5] = (uint8_t)(rl_rpm & 0xFFU);
    data[6] = (uint8_t)(rr_rpm >> 8);
    data[7] = (uint8_t)(rr_rpm & 0xFFU);

    return UartComm_SendFrame(UART_COMM_CMD_SET_WHEEL_SPEEDS, data, 8U);
}

UartComm_Status UartComm_SendEmergencyStop(void)
{
    return UartComm_SendFrame(UART_COMM_CMD_EMERGENCY_STOP, NULL, 0U);
}

UartComm_Status UartComm_SendHeartbeat(void)
{
    return UartComm_SendFrame(UART_COMM_CMD_HEARTBEAT, NULL, 0U);
}

void UartComm_RegisterRxCallback(UartComm_RxCallback callback)
{
    s_rx_callback = callback;
}

bool UartComm_GetWheelFeedback(int16_t *fl_rpm,
                                int16_t *fr_rpm,
                                int16_t *rl_rpm,
                                int16_t *rr_rpm)
{
    if ((fl_rpm == NULL) || (fr_rpm == NULL) ||
        (rl_rpm == NULL) || (rr_rpm == NULL)) {
        return false;
    }

    if (!s_wheel_fb_valid) {
        return false;
    }

    *fl_rpm = s_wheel_fb_fl_rpm;
    *fr_rpm = s_wheel_fb_fr_rpm;
    *rl_rpm = s_wheel_fb_rl_rpm;
    *rr_rpm = s_wheel_fb_rr_rpm;

    return true;
}
