#ifndef __IMU_SENSOR_H__
#define __IMU_SENSOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ========================================================================
 * Output data structure
 * ======================================================================== */

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
    float accel_x_ms2;
    float accel_y_ms2;
    float accel_z_ms2;
    float mag_x_ut;
    float mag_y_ut;
    float mag_z_ut;
    uint8_t valid;
    uint32_t timestamp_ms;
} ImuSensor_Data;

/* ========================================================================
 * Public API
 * ======================================================================== */

typedef enum {
    IMU_SENSOR_OK = 0,
    IMU_SENSOR_ERROR,
    IMU_SENSOR_NOT_INITIALIZED
} ImuSensor_Status;

ImuSensor_Status ImuSensor_Init(void);
ImuSensor_Status ImuSensor_GetData(ImuSensor_Data *data);

/* ISR helpers — called from EXTI interrupt handlers in stm32f4xx_it.c */
void ImuSensor_AccelDrdyIsr(void);
void ImuSensor_GyroDrdyIsr(void);
void ImuSensor_MagDrdyIsr(void);

#ifdef __cplusplus
}
#endif

#endif /* __IMU_SENSOR_H__ */
