#ifndef __UART_RC_H__
#define __UART_RC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ========================================================================
 * USART1 remote-control / debug receiver
 *
 * Uses DMA-IDLE reception on USART1.  Received bytes are pushed into a
 * FreeRTOS queue and processed by a dedicated parser task.
 *
 * Frame format (simple newline-terminated lines):
 *   "CMD arg0 arg1 …\n"
 *
 * Supported commands (debug-only for now):
 *   "PING"         → reply "PONG\n"
 *   "STOP"         → emergency stop chassis
 *   "M <vx> <vy> <wz>" → full chassis motion (m/s, m/s, rad/s)
 *   "VX <mps>"     → set forward velocity (legacy)
 *   "GY <rpm>"     → gimbal yaw speed
 *   "GP <rpm>"     → gimbal pitch speed
 *   "MS <rpm>"     → set max wheel speed
 *   "IDLE"         → direct control mode
 *   "HOLD"         → heading hold mode (IMU yaw lock)
 *   "LED ON"       → turn test LED on
 *   "LED OFF"      → turn test LED off
 *   "LED"          → toggle test LED
 *
 * This module is designed to be extended with a binary protocol later.
 * ======================================================================== */

#define UART_RC_RX_BUF_SIZE     256U
#define UART_RC_LINE_MAX        128U
#define UART_RC_TASK_STACK      512U

/* ========================================================================
 * Public API
 * ======================================================================== */

/*
 * Create the RX queue and parser task, then start DMA-IDLE reception.
 * Must be called from a FreeRTOS task context (after scheduler start).
 */
bool UartRc_Init(void);

/*
 * Called from HAL_UARTEx_RxEventCallback (ISR context) when USART1
 * DMA-IDLE reception completes.  Pushes received bytes into the RX queue.
 */
void UartRc_OnRxComplete(uint16_t rx_size);

#ifdef __cplusplus
}
#endif

#endif /* __UART_RC_H__ */
