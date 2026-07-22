#include "ist8310.h"

#include "gpio.h"
#include "i2c.h"

#define IST8310_I2C_HAL_ADDR     ((uint16_t)(IST8310_I2C_ADDR_7BIT << 1))
#define IST8310_I2C_TIMEOUT_MS   10U
#define IST8310_RESET_LOW_MS     1U
#define IST8310_RESET_STABLE_MS  10U

static uint8_t s_initialized;

Ist8310_Status Ist8310_Init(void)
{
    uint8_t who_am_i;

    if (s_initialized) {
        return IST8310_OK;
    }

    /* Hardware reset via RSTN pin */
    if (Ist8310_Reset() != IST8310_OK) {
        return IST8310_ERROR;
    }

    /* Verify chip ID */
    if (HAL_I2C_Mem_Read(&hi2c3, IST8310_I2C_HAL_ADDR,
                         IST8310_REG_WIA, I2C_MEMADD_SIZE_8BIT,
                         &who_am_i, 1U, IST8310_I2C_TIMEOUT_MS) != HAL_OK) {
        return IST8310_ERROR;
    }

    if (who_am_i != IST8310_WIA_VALUE) {
        return IST8310_ID_MISMATCH;
    }

    /* Configure CNTL1: single measurement mode, 200 Hz ODR */
    {
        uint8_t cntl1 = 0x0BU;
        if (HAL_I2C_Mem_Write(&hi2c3, IST8310_I2C_HAL_ADDR,
                              IST8310_REG_CNTL1, I2C_MEMADD_SIZE_8BIT,
                              &cntl1, 1U, IST8310_I2C_TIMEOUT_MS) != HAL_OK) {
            return IST8310_ERROR;
        }
    }

    /* Configure averaging: 4x averaging */
    {
        uint8_t avgcnt = 0x01U;
        if (HAL_I2C_Mem_Write(&hi2c3, IST8310_I2C_HAL_ADDR,
                              IST8310_REG_AVGCNT, I2C_MEMADD_SIZE_8BIT,
                              &avgcnt, 1U, IST8310_I2C_TIMEOUT_MS) != HAL_OK) {
            return IST8310_ERROR;
        }
    }

    s_initialized = 1U;

    return IST8310_OK;
}

Ist8310_Status Ist8310_Read(Ist8310_MagData *data)
{
    uint8_t raw[IST8310_DATA_LENGTH];
    int16_t raw_x, raw_y, raw_z;

    if ((data == NULL) || (!s_initialized)) {
        return IST8310_ERROR;
    }

    /* Read DATAXL through DATAZH (6 bytes) */
    if (HAL_I2C_Mem_Read(&hi2c3, IST8310_I2C_HAL_ADDR,
                         IST8310_REG_DATAXL, I2C_MEMADD_SIZE_8BIT,
                         raw, IST8310_DATA_LENGTH,
                         IST8310_I2C_TIMEOUT_MS) != HAL_OK) {
        return IST8310_TIMEOUT;
    }

    /* IST8310 data order: X_L, X_H, Y_L, Y_H, Z_L, Z_H.
     * The Y/Z axes may need swapping depending on board mounting.
     * Default mapping: raw[0:1]=X, raw[2:3]=Y, raw[4:5]=Z.
     */
    raw_x = (int16_t)(((uint16_t)raw[1] << 8) | (uint16_t)raw[0]);
    raw_y = (int16_t)(((uint16_t)raw[3] << 8) | (uint16_t)raw[2]);
    raw_z = (int16_t)(((uint16_t)raw[5] << 8) | (uint16_t)raw[4]);

    data->x = (float)raw_x * IST8310_SENSITIVITY_UT_LSB;
    data->y = (float)raw_y * IST8310_SENSITIVITY_UT_LSB;
    data->z = (float)raw_z * IST8310_SENSITIVITY_UT_LSB;

    return IST8310_OK;
}

Ist8310_Status Ist8310_Reset(void)
{
    HAL_GPIO_WritePin(Mag_RSTN_GPIO_Port, Mag_RSTN_Pin, GPIO_PIN_RESET);
    HAL_Delay(IST8310_RESET_LOW_MS);
    HAL_GPIO_WritePin(Mag_RSTN_GPIO_Port, Mag_RSTN_Pin, GPIO_PIN_SET);
    HAL_Delay(IST8310_RESET_STABLE_MS);

    return IST8310_OK;
}
