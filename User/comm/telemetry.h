#ifndef __TELEMETRY_H__
#define __TELEMETRY_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ========================================================================
 * Binary telemetry packet (fixed-size, sent over USART1 DMA)
 *
 *   [0]     sync          0xAA
 *   [1]     seq           rolling sequence number
 *   [2..5]  roll          deg  (float32 LE)
 *   [6..9]  pitch         deg  (float32 LE)
 *   [10..13] yaw          deg  (float32 LE)
 *   [14..17] gyro_x       dps  (float32 LE)
 *   [18..21] gyro_y       dps  (float32 LE)
 *   [22..25] gyro_z       dps  (float32 LE)
 *   [26..29] accel_x      m/s² (float32 LE)
 *   [30..33] accel_y      m/s² (float32 LE)
 *   [34..37] accel_z      m/s² (float32 LE)
 *   [38..41] cmd_vx       m/s  (float32 LE)
 *   [42..45] cmd_vy       m/s  (float32 LE)
 *   [46..49] cmd_omega    rad/s(float32 LE)
 *   [50..51] wheel_fl_rpm RPM  (int16 LE)
 *   [52..53] wheel_fr_rpm RPM  (int16 LE)
 *   [54..55] wheel_rl_rpm RPM  (int16 LE)
 *   [56..57] wheel_rr_rpm RPM  (int16 LE)
 *   [58..61] gim_yaw_spd  RPM  (float32 LE)
 *   [62..65] gim_pit_spd  RPM  (float32 LE)
 *   [66..69] gim_yaw_ang  deg  (float32 LE)
 *   [70..73] gim_pit_ang  deg  (float32 LE)
 *   [74]     checksum     XOR of bytes [1..73]
 * ======================================================================== */

#define TELEMETRY_PACKET_SIZE  75U
#define TELEMETRY_SYNC_BYTE    0xAAU

#pragma pack(push, 1)
typedef struct {
    uint8_t  sync;
    uint8_t  seq;
    float    roll_deg;
    float    pitch_deg;
    float    yaw_deg;
    float    gyro_x_dps;
    float    gyro_y_dps;
    float    gyro_z_dps;
    float    accel_x_ms2;
    float    accel_y_ms2;
    float    accel_z_ms2;
    float    cmd_vx;
    float    cmd_vy;
    float    cmd_omega;
    int16_t  wheel_fl_rpm;
    int16_t  wheel_fr_rpm;
    int16_t  wheel_rl_rpm;
    int16_t  wheel_rr_rpm;
    float    gimbal_yaw_speed_rpm;
    float    gimbal_pitch_speed_rpm;
    float    gimbal_yaw_angle_deg;
    float    gimbal_pitch_angle_deg;
    uint8_t  checksum;
} TelemetryPacket;
#pragma pack(pop)

/* ========================================================================
 * Public API
 * ======================================================================== */

bool Telemetry_Init(void);

/*
 * Non-blocking send.  If DMA is idle the packet goes out immediately;
 * otherwise it is dropped (natural decimation under load).
 * Returns true if the packet was enqueued for transmission.
 */
bool Telemetry_Send(const TelemetryPacket *pkt);

bool Telemetry_IsBusy(void);

#ifdef __cplusplus
}
#endif

#endif /* __TELEMETRY_H__ */
