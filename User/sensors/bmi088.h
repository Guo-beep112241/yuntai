#ifndef __BMI088_H__
#define __BMI088_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32f4xx_hal.h"

/* ========================================================================
 * BMI088 register definitions
 * ======================================================================== */

/* Accelerometer registers */
#define BMI088_ACC_CHIP_ID_REG      0x00U
#define BMI088_ACC_CHIP_ID_VALUE    0x1EU
#define BMI088_ACC_DATA_REG         0x12U
#define BMI088_ACC_PWR_CTRL_REG     0x7DU
#define BMI088_ACC_PWR_CONF_REG     0x7CU
#define BMI088_ACC_CONF_REG         0x40U
#define BMI088_ACC_RANGE_REG        0x41U

/* Gyroscope registers */
#define BMI088_GYRO_CHIP_ID_REG     0x00U
#define BMI088_GYRO_CHIP_ID_VALUE   0x0FU
#define BMI088_GYRO_RATE_DATA_REG   0x02U
#define BMI088_GYRO_RANGE_REG       0x0FU
#define BMI088_GYRO_BANDWIDTH_REG   0x10U
#define BMI088_GYRO_LPM1_REG        0x11U

/* SPI read mask */
#define BMI088_SPI_READ_MASK        0x80U

/* ========================================================================
 * Enumerations
 * ======================================================================== */

typedef enum {
    BMI088_OK = 0,
    BMI088_ERROR,
    BMI088_INVALID_ARG,
    BMI088_ID_MISMATCH,
    BMI088_TIMEOUT
} Bmi088_Status;

typedef enum {
    BMI088_DEVICE_ACCEL = 0,
    BMI088_DEVICE_GYRO
} Bmi088_DeviceType;

typedef enum {
    BMI088_ACCEL_RANGE_3G  = 0x00,
    BMI088_ACCEL_RANGE_6G  = 0x01,
    BMI088_ACCEL_RANGE_12G = 0x02,
    BMI088_ACCEL_RANGE_24G = 0x03
} Bmi088_AccelRange;

typedef enum {
    BMI088_GYRO_RANGE_2000 = 0x00,
    BMI088_GYRO_RANGE_1000 = 0x01,
    BMI088_GYRO_RANGE_500  = 0x02,
    BMI088_GYRO_RANGE_250  = 0x03,
    BMI088_GYRO_RANGE_125  = 0x04
} Bmi088_GyroRange;

/* ========================================================================
 * Data structures
 * ======================================================================== */

typedef struct {
    float x;
    float y;
    float z;
} Bmi088_AccelData;

typedef struct {
    float x;
    float y;
    float z;
} Bmi088_GyroData;

typedef struct {
    GPIO_TypeDef *cs_port;
    uint16_t      cs_pin;
    float         resolution;
    uint8_t       initialized;
} Bmi088_Handle;

/* ========================================================================
 * Public API
 * ======================================================================== */

Bmi088_Status Bmi088_Init(Bmi088_Handle       *handle,
                          Bmi088_DeviceType    device_type,
                          GPIO_TypeDef         *cs_port,
                          uint16_t             cs_pin);

Bmi088_Status Bmi088_ReadAccel(Bmi088_Handle   *handle,
                               Bmi088_AccelData *data);

Bmi088_Status Bmi088_ReadGyro(Bmi088_Handle   *handle,
                              Bmi088_GyroData  *data);

Bmi088_Status Bmi088_SetAccelRange(Bmi088_Handle  *handle,
                                   Bmi088_AccelRange range);

Bmi088_Status Bmi088_SetGyroRange(Bmi088_Handle  *handle,
                                  Bmi088_GyroRange range);

#ifdef __cplusplus
}
#endif

#endif /* __BMI088_H__ */
