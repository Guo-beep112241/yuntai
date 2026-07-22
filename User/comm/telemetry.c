#include "telemetry.h"

#include <string.h>
#include "stm32f4xx_hal.h"
#include "usart.h"

/* ========================================================================
 * Static variables
 * ======================================================================== */

static uint8_t s_initialized;

/* ========================================================================
 * Checksum helper: XOR of bytes [1..TELEMETRY_PACKET_SIZE-2]
 * (skips sync byte 0 and checksum byte at end)
 * ======================================================================== */

static uint8_t Telemetry_CalcChecksum(const TelemetryPacket *pkt)
{
    const uint8_t *bytes;
    uint8_t csum;
    uint8_t i;

    bytes = (const uint8_t *)pkt;
    csum  = 0U;

    for (i = 1U; i < (uint8_t)(TELEMETRY_PACKET_SIZE - 1U); i++) {
        csum ^= bytes[i];
    }

    return csum;
}

/* ========================================================================
 * Public API
 * ======================================================================== */

bool Telemetry_Init(void)
{
    if (s_initialized) {
        return true;
    }

    /*
     * USART1 is already initialised by MX_USART1_UART_Init() called from
     * main().  We just mark the module as ready — the first Send() call
     * will fire a DMA transfer.
     */
    s_initialized = 1U;

    return true;
}

bool Telemetry_Send(const TelemetryPacket *pkt)
{
    TelemetryPacket tx_pkt;

    if ((pkt == NULL) || (!s_initialized)) {
        return false;
    }

    /* If a previous DMA transmission is still in flight, drop this frame */
    if (huart1.gState == HAL_UART_STATE_BUSY_TX) {
        return false;
    }

    /* Assemble the packet with sync and checksum */
    tx_pkt          = *pkt;
    tx_pkt.sync     = TELEMETRY_SYNC_BYTE;
    tx_pkt.checksum = Telemetry_CalcChecksum(&tx_pkt);

    if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&tx_pkt,
                              TELEMETRY_PACKET_SIZE) != HAL_OK) {
        return false;
    }

    return true;
}

bool Telemetry_IsBusy(void)
{
    if (!s_initialized) {
        return false;
    }

    return (huart1.gState == HAL_UART_STATE_BUSY_TX);
}
