#include "chassis_controller.h"

#include <math.h>
#include <string.h>
#include "cmsis_os2.h"
#include "stm32f4xx_hal.h"
#include "imu_sensor.h"
#include "chassis_control.h"
#include "gimbal_motor.h"
#include "uart_comm.h"
#include "telemetry.h"

/* ========================================================================
 * Configuration
 * ======================================================================== */

#define CTRL_TASK_STACK_BYTES   1024U
#define CTRL_TASK_PERIOD_MS     5U          /* 200 Hz */
#define CTRL_HEADING_DEADBAND   2.0f        /* deg — ignore tiny errors */

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* ========================================================================
 * Embedded PID
 * ======================================================================== */

typedef struct {
    float kp, ki, kd;
    float max_output;
    float integral_limit;
    float integral;
    float last_error;
    float output;
} PID;

static void pid_init(PID *p, float kp, float ki, float kd,
                     float max_out, float int_limit)
{
    (void)memset(p, 0, sizeof(*p));
    p->kp             = kp;
    p->ki             = ki;
    p->kd             = kd;
    p->max_output     = max_out;
    p->integral_limit = int_limit;
}

static float pid_calc(PID *p, float error, float dt)
{
    float derivative;

    /* Integral with clamping */
    p->integral += error * dt;
    if (p->integral > p->integral_limit) {
        p->integral = p->integral_limit;
    } else if (p->integral < -p->integral_limit) {
        p->integral = -p->integral_limit;
    }

    /* Derivative on error */
    if (dt > 1e-6f) {
        derivative = (error - p->last_error) / dt;
    } else {
        derivative = 0.0f;
    }

    p->last_error = error;

    p->output = p->kp * error
              + p->ki * p->integral
              + p->kd * derivative;

    if (p->output > p->max_output) {
        p->output = p->max_output;
    } else if (p->output < -p->max_output) {
        p->output = -p->max_output;
    }

    return p->output;
}

static void pid_reset(PID *p)
{
    p->integral   = 0.0f;
    p->last_error = 0.0f;
    p->output     = 0.0f;
}

/* ========================================================================
 * Angle helpers
 * ======================================================================== */

static float wrap_180(float deg)
{
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg < -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

/* ========================================================================
 * Static variables
 * ======================================================================== */

static const osThreadAttr_t s_task_attr = {
    .name       = "ctrlTask",
    .stack_size = CTRL_TASK_STACK_BYTES,
    .priority   = osPriorityNormal,
};

static osThreadId_t     s_task_handle;
static ChassisCtrlMode  s_mode;
static PID              s_heading_pid;
static volatile float   s_target_yaw_deg;
static volatile float   s_cmd_vx;
static volatile float   s_cmd_vy;
static volatile float   s_cmd_omega;
static uint8_t          s_initialized;
static uint8_t          s_telemetry_seq;

/* PID parameter set exposed for debugger tuning */
static ChassisCtrlPID s_pid_params = {
    .kp             = 1.0f,
    .ki             = 0.0f,
    .kd             = 0.0f,
    .max_output     = 3.14f,      /* ±π rad/s */
    .integral_limit = 3.14f,
};

/* ========================================================================
 * Controller task
 * ======================================================================== */

static void ChassisController_Task(void *argument)
{
    ImuSensor_Data  imu;
    TelemetryPacket pkt;
    float           yaw_error_deg;
    float           omega;
    uint32_t        tick;
    uint8_t         heading_locked;
    uint8_t         imu_valid;

    (void)argument;

    heading_locked = 0U;

    for (;;) {
        tick = osKernelGetTickCount();

        /* ── Read IMU (non-blocking — telemetry always runs) ── */
        (void)memset(&imu, 0, sizeof(imu));
        imu_valid = (ImuSensor_GetData(&imu) == IMU_SENSOR_OK) ? 1U : 0U;

        /* ── Control logic (IMU-dependent) ───────────── */
        s_cmd_vx    = 0.0f;
        s_cmd_vy    = 0.0f;
        s_cmd_omega = 0.0f;

        if (imu_valid) {
            switch (s_mode) {

            case CHASSIS_CTRL_HEADING_HOLD:
                /* Lock current yaw on first valid sample */
                if (!heading_locked) {
                    s_target_yaw_deg = imu.yaw_deg;
                    heading_locked   = 1U;
                    pid_reset(&s_heading_pid);
                }

                /* Compute yaw error with wrap-around */
                yaw_error_deg = wrap_180(s_target_yaw_deg - imu.yaw_deg);

                /* Deadband: don't fight sensor noise */
                if (fabsf(yaw_error_deg) < CTRL_HEADING_DEADBAND) {
                    yaw_error_deg = 0.0f;
                }

                /* PID: error(deg) → omega(rad/s) */
                omega = pid_calc(&s_heading_pid, yaw_error_deg,
                                 0.001f * (float)CTRL_TASK_PERIOD_MS);

                s_cmd_omega = omega;

                /* Send to lower board */
                (void)ChassisControl_SetMotion(s_cmd_vx, s_cmd_vy, s_cmd_omega);
                break;

            case CHASSIS_CTRL_STOP:
                heading_locked = 0U;
                pid_reset(&s_heading_pid);
                (void)ChassisControl_EmergencyStop();
                break;

            case CHASSIS_CTRL_IDLE:
            default:
                heading_locked = 0U;
                pid_reset(&s_heading_pid);
                break;
            }

            /* Sync PID params from volatile struct each cycle */
            s_heading_pid.kp             = s_pid_params.kp;
            s_heading_pid.ki             = s_pid_params.ki;
            s_heading_pid.kd             = s_pid_params.kd;
            s_heading_pid.max_output     = s_pid_params.max_output;
            s_heading_pid.integral_limit = s_pid_params.integral_limit;
        }

        /* ── Assemble telemetry packet (ALWAYS runs) ─── */
        (void)memset(&pkt, 0, sizeof(pkt));
        pkt.seq         = s_telemetry_seq++;

        if (imu_valid) {
            pkt.roll_deg    = imu.roll_deg;
            pkt.pitch_deg   = imu.pitch_deg;
            pkt.yaw_deg     = imu.yaw_deg;
            pkt.gyro_x_dps  = imu.gyro_x_dps;
            pkt.gyro_y_dps  = imu.gyro_y_dps;
            pkt.gyro_z_dps  = imu.gyro_z_dps;
            pkt.accel_x_ms2 = imu.accel_x_ms2;
            pkt.accel_y_ms2 = imu.accel_y_ms2;
            pkt.accel_z_ms2 = imu.accel_z_ms2;
        }
        /* else: IMU fields remain 0 (valid indicator to web UI) */

        pkt.cmd_vx      = s_cmd_vx;
        pkt.cmd_vy      = s_cmd_vy;
        pkt.cmd_omega   = s_cmd_omega;

        /* Wheel feedback from F401 */
        (void)UartComm_GetWheelFeedback(&pkt.wheel_fl_rpm,
                                         &pkt.wheel_fr_rpm,
                                         &pkt.wheel_rl_rpm,
                                         &pkt.wheel_rr_rpm);

        /* Gimbal motor speeds (commanded) and angles */
        {
            float s;

            if (!GimbalMotor_GetYawSpeed(&s)) { s = 0.0f; }
            pkt.gimbal_yaw_speed_rpm = s;

            if (!GimbalMotor_GetPitchSpeed(&s)) { s = 0.0f; }
            pkt.gimbal_pitch_speed_rpm = s;

            if (!GimbalMotor_GetYawAngle(&s)) { s = 0.0f; }
            pkt.gimbal_yaw_angle_deg = s;

            if (!GimbalMotor_GetPitchAngle(&s)) { s = 0.0f; }
            pkt.gimbal_pitch_angle_deg = s;
        }

        (void)Telemetry_Send(&pkt);

        /* ── Heartbeat to F401 (every 200ms / 40 cycles) ─ */
        {
            static uint8_t hb_cnt;
            if (++hb_cnt >= 40U) {
                hb_cnt = 0U;
                (void)UartComm_SendHeartbeat();
            }
        }

        /* ── Maintain fixed period ────────────────────── */
        osDelayUntil(tick + CTRL_TASK_PERIOD_MS);
    }
}

/* ========================================================================
 * Public API
 * ======================================================================== */

bool ChassisController_Init(void)
{
    if (s_initialized) {
        return true;
    }

    (void)memset(&s_heading_pid, 0, sizeof(s_heading_pid));

    pid_init(&s_heading_pid,
             s_pid_params.kp,
             s_pid_params.ki,
             s_pid_params.kd,
             s_pid_params.max_output,
             s_pid_params.integral_limit);

    s_mode          = CHASSIS_CTRL_HEADING_HOLD;
    s_target_yaw_deg = 0.0f;
    s_cmd_vx         = 0.0f;
    s_cmd_vy         = 0.0f;
    s_cmd_omega      = 0.0f;
    s_telemetry_seq  = 0U;

    s_task_handle = osThreadNew(ChassisController_Task, NULL, &s_task_attr);
    if (s_task_handle == NULL) {
        return false;
    }

    s_initialized = 1U;

    return true;
}

void ChassisController_SetMode(ChassisCtrlMode mode)
{
    s_mode = mode;
}

ChassisCtrlMode ChassisController_GetMode(void)
{
    return s_mode;
}

const ChassisCtrlPID *ChassisController_GetPID(void)
{
    return &s_pid_params;
}
