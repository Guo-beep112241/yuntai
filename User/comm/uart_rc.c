#include "uart_rc.h"

#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include "cmsis_os2.h"
#include "stm32f4xx_hal.h"
#include "usart.h"
#include "dma.h"

/* DMA handle for USART1 RX (extern'd in stm32f4xx_it.c) */
extern DMA_HandleTypeDef hdma_usart1_rx;

/* Module headers for command handling */
#include "chassis_control.h"
#include "gimbal_motor.h"
#include "chassis_controller.h"

/* ========================================================================
 * LED test pin — PE0 (free GPIO, currently unused/analog)
 *
 * Change this if your board has a different LED pin:
 *   STM32F4 Discovery: PD12 (LD3), PD13 (LD4), PD14 (LD5), PD15 (LD6)
 *   STM32F4 Nucleo:    PA5  (LD2)
 *   External LED:       any free GPIO + 220Ω resistor → GND
 * ======================================================================== */
#define LED_GPIO_PORT  GPIOE
#define LED_GPIO_PIN   GPIO_PIN_0
#define LED_ON_LEVEL   GPIO_PIN_SET    /* SET=high-active, RESET=low-active */

/* ========================================================================
 * Static variables
 * ======================================================================== */

static const osThreadAttr_t s_task_attr = {
    .name       = "uartRcTask",
    .stack_size = UART_RC_TASK_STACK,
    .priority   = osPriorityLow,
};

static osMessageQueueId_t s_rx_queue;
static osThreadId_t       s_task_handle;
static uint8_t            s_initialized;
static uint8_t            s_rx_dma_buf[UART_RC_RX_BUF_SIZE];
static char               s_line_buf[UART_RC_LINE_MAX];

/* ========================================================================
 * USART1 blocking-send helper (for debug replies, not performance-critical)
 * ======================================================================== */

static void UartRc_Reply(const char *str)
{
    uint16_t len = (uint16_t)strlen(str);

    if (len == 0U) {
        return;
    }

    /* Wait for any previous DMA TX to finish */
    while (huart1.gState == HAL_UART_STATE_BUSY_TX) {
        osDelay(1);
    }

    (void)HAL_UART_Transmit_DMA(&huart1, (const uint8_t *)str, len);
}

/* ========================================================================
 * Command parser
 * ======================================================================== */

static void UartRc_ParseLine(char *line)
{
    float vx, vy, omega, val;
    int   matched;

    /* ── PING ──────────────────────────────── */
    if (strcmp(line, "PING") == 0 || strcmp(line, "ping") == 0) {
        UartRc_Reply("PONG\n");
        return;
    }

    /* ── STOP ──────────────────────────────── */
    if (strcmp(line, "STOP") == 0 || strcmp(line, "stop") == 0) {
        (void)ChassisControl_EmergencyStop();
        UartRc_Reply("OK STOP\n");
        return;
    }

    /* ── M <vx> <vy> <omega> ───────────────── */
    matched = sscanf(line, "M %f %f %f", &vx, &vy, &omega);
    if (matched == 3) {
        (void)ChassisControl_SetMotion(vx, vy, omega);
        return;  /* silent ACK — telemetry shows effect */
    }

    /* ── VX <mps> (legacy) ──────────────────── */
    matched = sscanf(line, "VX %f", &vx);
    if (matched == 1) {
        (void)ChassisControl_SetMotion(vx, 0.0f, 0.0f);
        return;
    }

    /* ── GY <rpm> (gimbal yaw speed) ────────── */
    matched = sscanf(line, "GY %f", &val);
    if (matched == 1) {
        (void)GimbalMotor_SetYawSpeed(val);
        return;
    }

    /* ── GP <rpm> (gimbal pitch speed) ──────── */
    matched = sscanf(line, "GP %f", &val);
    if (matched == 1) {
        (void)GimbalMotor_SetPitchSpeed(val);
        return;
    }

    /* ── MS <rpm> (max wheel speed) ─────────── */
    matched = sscanf(line, "MS %f", &val);
    if (matched == 1) {
        (void)ChassisControl_SetMaxWheelSpeed(val);
        return;
    }

    /* ── IDLE mode ──────────────────────────── */
    if (strcmp(line, "IDLE") == 0 || strcmp(line, "idle") == 0) {
        ChassisController_SetMode(CHASSIS_CTRL_IDLE);
        UartRc_Reply("OK IDLE\n");
        return;
    }

    /* ── HOLD mode (heading hold) ───────────── */
    if (strcmp(line, "HOLD") == 0 || strcmp(line, "hold") == 0) {
        ChassisController_SetMode(CHASSIS_CTRL_HEADING_HOLD);
        UartRc_Reply("OK HOLD\n");
        return;
    }

    /* ── LED ON ─────────────────────────────── */
    if (strcmp(line, "LED ON") == 0 || strcmp(line, "led on") == 0) {
        HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, LED_ON_LEVEL);
        UartRc_Reply("OK LED ON\n");
        return;
    }

    /* ── LED OFF ────────────────────────────── */
    if (strcmp(line, "LED OFF") == 0 || strcmp(line, "led off") == 0) {
        HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN,
                          (LED_ON_LEVEL == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET);
        UartRc_Reply("OK LED OFF\n");
        return;
    }

    /* ── LED (toggle) ───────────────────────── */
    if (strcmp(line, "LED") == 0 || strcmp(line, "led") == 0) {
        HAL_GPIO_TogglePin(LED_GPIO_PORT, LED_GPIO_PIN);
        UartRc_Reply("OK LED TOGGLE\n");
        return;
    }

    /* ── Unknown command ────────────────────── */
    UartRc_Reply("ERR UNKNOWN\n");
}

/* ========================================================================
 * Parser task
 * ======================================================================== */

static void UartRc_Task(void *argument)
{
    uint8_t byte;
    uint8_t idx;

    (void)argument;
    idx = 0U;

    for (;;) {
        if (osMessageQueueGet(s_rx_queue, &byte, NULL, osWaitForever) != osOK) {
            continue;
        }

        /* Newline-terminated line protocol */
        if (byte == '\n' || byte == '\r') {
            if (idx > 0U) {
                s_line_buf[idx] = '\0';
                UartRc_ParseLine(s_line_buf);
                idx = 0U;
            }
        } else if (idx < (UART_RC_LINE_MAX - 1U)) {
            s_line_buf[idx] = (char)byte;
            idx++;
        } else {
            /* Line too long — discard */
            idx = 0U;
        }
    }
}

/* ========================================================================
 * Public API
 * ======================================================================== */

bool UartRc_Init(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    if (s_initialized) {
        return true;
    }

    /* ── Init LED GPIO (PE0, push-pull output) ── */
    gpio_init.Pin   = LED_GPIO_PIN;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_GPIO_PORT, &gpio_init);
    /* Start with LED off */
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN,
                      (LED_ON_LEVEL == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET);

    s_rx_queue = osMessageQueueNew(UART_RC_RX_BUF_SIZE, sizeof(uint8_t), NULL);
    if (s_rx_queue == NULL) {
        return false;
    }

    s_task_handle = osThreadNew(UartRc_Task, NULL, &s_task_attr);
    if (s_task_handle == NULL) {
        return false;
    }

    /* Start DMA-IDLE reception */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx_dma_buf, UART_RC_RX_BUF_SIZE);
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);

    s_initialized = 1U;

    return true;
}

void UartRc_OnRxComplete(uint16_t rx_size)
{
    uint16_t i;

    if ((s_rx_queue == NULL) || (rx_size == 0U)) {
        /* Restart DMA even on empty completion */
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx_dma_buf,
                                     UART_RC_RX_BUF_SIZE);
        __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
        return;
    }

    for (i = 0U; i < rx_size; i++) {
        (void)osMessageQueuePut(s_rx_queue, &s_rx_dma_buf[i], 0U, 0U);
    }

    /* Restart DMA-IDLE reception */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx_dma_buf,
                                 UART_RC_RX_BUF_SIZE);
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
}
