#include "imu_sensor.h"

#include <string.h>
#include "cmsis_os2.h"
#include "stm32f4xx_hal.h"
#include "bmi088.h"
#include "ist8310.h"
#include "madgwick.h"
#include "gpio.h"

/* ========================================================================
 * Configuration
 * ======================================================================== */

#define IMU_SENSOR_TASK_STACK_BYTES   1024U
#define IMU_SENSOR_SAMPLE_FREQ_HZ     200.0f
#define IMU_SENSOR_MADGWICK_BETA      0.1f
#define IMU_SENSOR_DATA_TIMEOUT_MS    200U

#define IMU_FLAG_ACCEL_DRDY  (1UL << 0)
#define IMU_FLAG_GYRO_DRDY   (1UL << 1)
#define IMU_FLAG_MAG_DRDY    (1UL << 2)

/* ========================================================================
 * Static variables
 * ======================================================================== */

static const osThreadAttr_t s_task_attributes = {
    .name       = "imuTask",
    .stack_size = IMU_SENSOR_TASK_STACK_BYTES,
    .priority   = osPriorityAboveNormal,
};

static osThreadId_t  s_task_handle;
static osMutexId_t   s_data_mutex;
static ImuSensor_Data s_imu_data;
static Madgwick_Filter s_filter;
static Bmi088_Handle  s_accel_handle;
static Bmi088_Handle  s_gyro_handle;
static uint8_t        s_initialized;

/* ========================================================================
 * ISR helpers — called from EXTI handlers in stm32f4xx_it.c
 * ======================================================================== */

void ImuSensor_AccelDrdyIsr(void)
{
    if (s_task_handle != NULL) {
        (void)osThreadFlagsSet(s_task_handle, IMU_FLAG_ACCEL_DRDY);
    }
}

void ImuSensor_GyroDrdyIsr(void)
{
    if (s_task_handle != NULL) {
        (void)osThreadFlagsSet(s_task_handle, IMU_FLAG_GYRO_DRDY);
    }
}

void ImuSensor_MagDrdyIsr(void)
{
    if (s_task_handle != NULL) {
        (void)osThreadFlagsSet(s_task_handle, IMU_FLAG_MAG_DRDY);
    }
}

/* ========================================================================
 * IMU task
 * ======================================================================== */

static void ImuSensor_Task(void *argument)
{
    Bmi088_AccelData accel;
    Bmi088_GyroData  gyro;
    Ist8310_MagData   mag;
    float roll_rad, pitch_rad, yaw_rad;
    uint32_t last_update_ms;
    uint32_t now_ms;
    float    dt;
    uint32_t flags;
    uint8_t  accel_ok;
    uint8_t  gyro_ok;
    uint8_t  mag_ok;

    (void)argument;

    last_update_ms = HAL_GetTick();

    for (;;) {
        flags = osThreadFlagsWait(IMU_FLAG_ACCEL_DRDY |
                                  IMU_FLAG_GYRO_DRDY  |
                                  IMU_FLAG_MAG_DRDY,
                                  osFlagsWaitAny,
                                  osWaitForever);

        if (flags & IMU_FLAG_GYRO_DRDY) {
            gyro_ok = (Bmi088_ReadGyro(&s_gyro_handle, &gyro) == BMI088_OK) ? 1U : 0U;
        } else {
            gyro_ok = (Bmi088_ReadGyro(&s_gyro_handle, &gyro) == BMI088_OK) ? 1U : 0U;
        }

        accel_ok = (Bmi088_ReadAccel(&s_accel_handle, &accel) == BMI088_OK) ? 1U : 0U;

        mag_ok = 0U;
        if (flags & IMU_FLAG_MAG_DRDY) {
            mag_ok = (Ist8310_Read(&mag) == IST8310_OK) ? 1U : 0U;
        }

        if ((!accel_ok) && (!gyro_ok)) {
            continue;
        }

        now_ms = HAL_GetTick();
        dt = (float)(now_ms - last_update_ms) * 0.001f;
        if ((dt <= 0.0f) || (dt > 0.1f)) {
            dt = 1.0f / IMU_SENSOR_SAMPLE_FREQ_HZ;
        }
        last_update_ms = now_ms;

        /*
         * Gyroscope: deg/s → rad/s (Madgwick expects rad/s).
         * BMI088 Y-axis is along the pitch axis, Z-axis is yaw.
         * The axis mapping used here is the standard drone convention:
         *   x = roll (forward), y = pitch (left), z = yaw (up).
         */
        if (mag_ok) {
            Madgwick_Update(&s_filter,
                            gyro.x * 0.0174533f,
                            gyro.y * 0.0174533f,
                            gyro.z * 0.0174533f,
                            accel.x, accel.y, accel.z,
                            mag.x,   mag.y,   mag.z,
                            dt);
        } else {
            Madgwick_UpdateIMU(&s_filter,
                               gyro.x * 0.0174533f,
                               gyro.y * 0.0174533f,
                               gyro.z * 0.0174533f,
                               accel.x, accel.y, accel.z,
                               dt);
        }

        Madgwick_ToEuler(&s_filter, &roll_rad, &pitch_rad, &yaw_rad);

        osMutexAcquire(s_data_mutex, osWaitForever);
        s_imu_data.roll_deg     = roll_rad  * 57.29578f;
        s_imu_data.pitch_deg    = pitch_rad * 57.29578f;
        s_imu_data.yaw_deg      = yaw_rad   * 57.29578f;
        s_imu_data.gyro_x_dps   = gyro.x;
        s_imu_data.gyro_y_dps   = gyro.y;
        s_imu_data.gyro_z_dps   = gyro.z;
        s_imu_data.accel_x_ms2  = accel.x;
        s_imu_data.accel_y_ms2  = accel.y;
        s_imu_data.accel_z_ms2  = accel.z;
        s_imu_data.mag_x_ut     = mag.x;
        s_imu_data.mag_y_ut     = mag.y;
        s_imu_data.mag_z_ut     = mag.z;
        s_imu_data.valid        = 1U;
        s_imu_data.timestamp_ms = now_ms;
        osMutexRelease(s_data_mutex);
    }
}

/* ========================================================================
 * Public API
 * ======================================================================== */

ImuSensor_Status ImuSensor_Init(void)
{
    if (s_initialized) {
        return IMU_SENSOR_OK;
    }

    (void)memset(&s_imu_data, 0, sizeof(s_imu_data));
    (void)memset(&s_accel_handle, 0, sizeof(s_accel_handle));
    (void)memset(&s_gyro_handle, 0, sizeof(s_gyro_handle));

    if (Bmi088_Init(&s_accel_handle, BMI088_DEVICE_ACCEL,
                    Accel_SPI1_CS_GPIO_Port, Accel_SPI1_CS_Pin) != BMI088_OK) {
        return IMU_SENSOR_ERROR;
    }

    if (Bmi088_Init(&s_gyro_handle, BMI088_DEVICE_GYRO,
                    Gyro_SPI1_CS_GPIO_Port, Gyro_SPI1_CS_Pin) != BMI088_OK) {
        return IMU_SENSOR_ERROR;
    }

    if (Ist8310_Init() != IST8310_OK) {
        return IMU_SENSOR_ERROR;
    }

    Madgwick_Init(&s_filter, IMU_SENSOR_SAMPLE_FREQ_HZ, IMU_SENSOR_MADGWICK_BETA);

    s_data_mutex = osMutexNew(NULL);
    if (s_data_mutex == NULL) {
        return IMU_SENSOR_ERROR;
    }

    s_task_handle = osThreadNew(ImuSensor_Task, NULL, &s_task_attributes);
    if (s_task_handle == NULL) {
        return IMU_SENSOR_ERROR;
    }

    s_initialized = 1U;

    return IMU_SENSOR_OK;
}

ImuSensor_Status ImuSensor_GetData(ImuSensor_Data *data)
{
    uint32_t now_ms;

    if ((data == NULL) || (!s_initialized)) {
        return IMU_SENSOR_NOT_INITIALIZED;
    }

    osMutexAcquire(s_data_mutex, osWaitForever);
    *data = s_imu_data;
    osMutexRelease(s_data_mutex);

    now_ms = HAL_GetTick();
    if ((uint32_t)(now_ms - data->timestamp_ms) > IMU_SENSOR_DATA_TIMEOUT_MS) {
        data->valid = 0U;
    }

    return data->valid ? IMU_SENSOR_OK : IMU_SENSOR_ERROR;
}
