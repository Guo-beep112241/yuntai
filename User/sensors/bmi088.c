#include "bmi088.h"

#include <string.h>
#include "spi.h"
#include "gpio.h"

#define BMI088_ACC_PWR_CTRL_ENABLE     0x04U
#define BMI088_ACC_PWR_CONF_ACTIVE      0x00U
#define BMI088_ACC_CONF_BWP_NORMAL      0xA0U
#define BMI088_ACC_CONF_ODR_1600HZ      0x08U
#define BMI088_ACC_CONF_VALUE           (BMI088_ACC_CONF_BWP_NORMAL | \
                                         BMI088_ACC_CONF_ODR_1600HZ)
#define BMI088_GYRO_LPM1_NORMAL     0x00U
#define BMI088_GYRO_BANDWIDTH_200HZ 0x02U

#define BMI088_ACCEL_POWER_UP_DELAY_MS  10U
#define BMI088_SPI_TIMEOUT_MS            10U

/*
 * Sensitivity look-up tables.
 * Accel: +/-3G/6G/12G/24G  →  1 LSB = 9.80665 / (2^15 / range_g) m/s^2
 * Gyro:  +/-2000/1000/500/250/125 dps  →  1 LSB = range_dps / 32768.0  deg/s
 */
static const float s_accel_resolutions[] = {
    9.80665f / 16384.0f,
    9.80665f / 8192.0f,
    9.80665f / 4096.0f,
    9.80665f / 2048.0f
};

static const float s_gyro_resolutions[] = {
    2000.0f / 32768.0f,
    1000.0f / 32768.0f,
    500.0f  / 32768.0f,
    250.0f  / 32768.0f,
    125.0f  / 32768.0f
};

static Bmi088_Status Bmi088_SpiRead(GPIO_TypeDef   *cs_port,
                                    uint16_t        cs_pin,
                                    uint8_t         reg,
                                    uint8_t        *rx_data,
                                    uint8_t         rx_len)
{
    uint8_t tx_buf[16];
    uint8_t rx_buf[16];
    uint8_t total_len;

    if ((rx_data == NULL) || (rx_len == 0U) || (rx_len > 15U)) {
        return BMI088_INVALID_ARG;
    }

    total_len = rx_len + 1U;

    (void)memset(tx_buf, 0xFF, sizeof(tx_buf));
    (void)memset(rx_buf, 0x00, sizeof(rx_buf));

    tx_buf[0] = reg | BMI088_SPI_READ_MASK;

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);

    if (HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf,
                                total_len, BMI088_SPI_TIMEOUT_MS) != HAL_OK) {
        HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
        return BMI088_TIMEOUT;
    }

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);

    (void)memcpy(rx_data, &rx_buf[1], rx_len);

    return BMI088_OK;
}

static Bmi088_Status Bmi088_SpiWrite(GPIO_TypeDef *cs_port,
                                     uint16_t      cs_pin,
                                     uint8_t       reg,
                                     uint8_t       value)
{
    uint8_t tx_buf[2];

    tx_buf[0] = reg;
    tx_buf[1] = value;

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);

    if (HAL_SPI_Transmit(&hspi1, tx_buf, 2U, BMI088_SPI_TIMEOUT_MS) != HAL_OK) {
        HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
        return BMI088_TIMEOUT;
    }

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);

    return BMI088_OK;
}

static Bmi088_Status Bmi088_InitAccel(Bmi088_Handle *handle)
{
    uint8_t chip_id;

    if (Bmi088_SpiRead(handle->cs_port, handle->cs_pin,
                       BMI088_ACC_CHIP_ID_REG, &chip_id, 1U) != BMI088_OK) {
        return BMI088_ERROR;
    }

    if (chip_id != BMI088_ACC_CHIP_ID_VALUE) {
        return BMI088_ID_MISMATCH;
    }

    /* Soft reset: write 0xB6 to register 0x7E (reset command) */
    if (Bmi088_SpiWrite(handle->cs_port, handle->cs_pin,
                        0x7EU, 0xB6U) != BMI088_OK) {
        return BMI088_ERROR;
    }

    HAL_Delay(BMI088_ACCEL_POWER_UP_DELAY_MS);

    /* Power control: enable accelerometer */
    if (Bmi088_SpiWrite(handle->cs_port, handle->cs_pin,
                        BMI088_ACC_PWR_CTRL_REG,
                        BMI088_ACC_PWR_CTRL_ENABLE) != BMI088_OK) {
        return BMI088_ERROR;
    }

    HAL_Delay(5U);

    /* Power config: disable suspend mode */
    if (Bmi088_SpiWrite(handle->cs_port, handle->cs_pin,
                        BMI088_ACC_PWR_CONF_REG,
                        BMI088_ACC_PWR_CONF_ACTIVE) != BMI088_OK) {
        return BMI088_ERROR;
    }

    /* Configure bandwidth and ODR */
    if (Bmi088_SpiWrite(handle->cs_port, handle->cs_pin,
                        BMI088_ACC_CONF_REG,
                        BMI088_ACC_CONF_VALUE) != BMI088_OK) {
        return BMI088_ERROR;
    }

    /* Set default range: +/-6G */
    if (Bmi088_SetAccelRange(handle, BMI088_ACCEL_RANGE_6G) != BMI088_OK) {
        return BMI088_ERROR;
    }

    return BMI088_OK;
}

static Bmi088_Status Bmi088_InitGyro(Bmi088_Handle *handle)
{
    uint8_t chip_id;

    if (Bmi088_SpiRead(handle->cs_port, handle->cs_pin,
                       BMI088_GYRO_CHIP_ID_REG, &chip_id, 1U) != BMI088_OK) {
        return BMI088_ERROR;
    }

    if (chip_id != BMI088_GYRO_CHIP_ID_VALUE) {
        return BMI088_ID_MISMATCH;
    }

    /* Set default range: +/-1000 deg/s */
    if (Bmi088_SetGyroRange(handle, BMI088_GYRO_RANGE_1000) != BMI088_OK) {
        return BMI088_ERROR;
    }

    /* Set bandwidth: 200 Hz */
    if (Bmi088_SpiWrite(handle->cs_port, handle->cs_pin,
                        BMI088_GYRO_BANDWIDTH_REG,
                        BMI088_GYRO_BANDWIDTH_200HZ) != BMI088_OK) {
        return BMI088_ERROR;
    }

    /* Normal mode (not low-power) */
    if (Bmi088_SpiWrite(handle->cs_port, handle->cs_pin,
                        BMI088_GYRO_LPM1_REG,
                        BMI088_GYRO_LPM1_NORMAL) != BMI088_OK) {
        return BMI088_ERROR;
    }

    return BMI088_OK;
}

Bmi088_Status Bmi088_Init(Bmi088_Handle     *handle,
                          Bmi088_DeviceType  device_type,
                          GPIO_TypeDef      *cs_port,
                          uint16_t           cs_pin)
{
    Bmi088_Status status;

    if ((handle == NULL) || (cs_port == NULL)) {
        return BMI088_INVALID_ARG;
    }

    handle->cs_port = cs_port;
    handle->cs_pin  = cs_pin;
    handle->initialized = 0U;

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);

    if (device_type == BMI088_DEVICE_ACCEL) {
        status = Bmi088_InitAccel(handle);
    } else {
        status = Bmi088_InitGyro(handle);
    }

    if (status != BMI088_OK) {
        return status;
    }

    handle->initialized = 1U;

    return BMI088_OK;
}

Bmi088_Status Bmi088_ReadAccel(Bmi088_Handle   *handle,
                               Bmi088_AccelData *data)
{
    uint8_t raw[6];
    int16_t raw_x, raw_y, raw_z;

    if ((handle == NULL) || (data == NULL) || (!handle->initialized)) {
        return BMI088_INVALID_ARG;
    }

    if (Bmi088_SpiRead(handle->cs_port, handle->cs_pin,
                       BMI088_ACC_DATA_REG, raw, 6U) != BMI088_OK) {
        return BMI088_TIMEOUT;
    }

    raw_x = (int16_t)(((uint16_t)raw[1] << 8) | (uint16_t)raw[0]);
    raw_y = (int16_t)(((uint16_t)raw[3] << 8) | (uint16_t)raw[2]);
    raw_z = (int16_t)(((uint16_t)raw[5] << 8) | (uint16_t)raw[4]);

    data->x = (float)raw_x * handle->resolution;
    data->y = (float)raw_y * handle->resolution;
    data->z = (float)raw_z * handle->resolution;

    return BMI088_OK;
}

Bmi088_Status Bmi088_ReadGyro(Bmi088_Handle   *handle,
                              Bmi088_GyroData  *data)
{
    uint8_t raw[6];
    int16_t raw_x, raw_y, raw_z;

    if ((handle == NULL) || (data == NULL) || (!handle->initialized)) {
        return BMI088_INVALID_ARG;
    }

    if (Bmi088_SpiRead(handle->cs_port, handle->cs_pin,
                       BMI088_GYRO_RATE_DATA_REG, raw, 6U) != BMI088_OK) {
        return BMI088_TIMEOUT;
    }

    raw_x = (int16_t)(((uint16_t)raw[1] << 8) | (uint16_t)raw[0]);
    raw_y = (int16_t)(((uint16_t)raw[3] << 8) | (uint16_t)raw[2]);
    raw_z = (int16_t)(((uint16_t)raw[5] << 8) | (uint16_t)raw[4]);

    data->x = (float)raw_x * handle->resolution;
    data->y = (float)raw_y * handle->resolution;
    data->z = (float)raw_z * handle->resolution;

    return BMI088_OK;
}

Bmi088_Status Bmi088_SetAccelRange(Bmi088_Handle   *handle,
                                   Bmi088_AccelRange range)
{
    if ((handle == NULL) || (range > BMI088_ACCEL_RANGE_24G)) {
        return BMI088_INVALID_ARG;
    }

    if (Bmi088_SpiWrite(handle->cs_port, handle->cs_pin,
                        BMI088_ACC_RANGE_REG,
                        (uint8_t)range) != BMI088_OK) {
        return BMI088_ERROR;
    }

    handle->resolution = s_accel_resolutions[(uint8_t)range];

    return BMI088_OK;
}

Bmi088_Status Bmi088_SetGyroRange(Bmi088_Handle   *handle,
                                  Bmi088_GyroRange  range)
{
    if ((handle == NULL) || (range > BMI088_GYRO_RANGE_125)) {
        return BMI088_INVALID_ARG;
    }

    if (Bmi088_SpiWrite(handle->cs_port, handle->cs_pin,
                        BMI088_GYRO_RANGE_REG,
                        (uint8_t)range) != BMI088_OK) {
        return BMI088_ERROR;
    }

    handle->resolution = s_gyro_resolutions[(uint8_t)range];

    return BMI088_OK;
}
