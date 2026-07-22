#include "app_test.h"
#include "can_driver.h"
#include "gimbal_motor.h"
#include "chassis_control.h"
#include "chassis_controller.h"
#include "imu_sensor.h"
#include "uart_comm.h"
#include "uart_rc.h"
#include "telemetry.h"
#include "bsp_buzzer.h"
#include "cmsis_os2.h"


void App_Init(void)
{
    CanDriver_Init();          // 初始化CAN驱动的RTOS队列和任务
    CanDriver_Start();         // 启动CAN硬件 + 激活中断通知
    GimbalMotor_Init();        // 注册电机RX回调 + 开启位置反馈

    ImuSensor_Init();          // 初始化BMI088+IST8310，创建IMU融合任务
    UartComm_Init();           // 初始化UART6 DMA收发和帧解析任务
    ChassisControl_Init();     // 初始化麦轮底盘运动学
    Telemetry_Init();          // 初始化USART1遥测输出
    UartRc_Init();             // 初始化USART1 DMA-IDLE接收和解析任务
    ChassisController_Init();  // 创建底盘闭环控制任务（航向锁定）

    /* 初始化完成：三短声确认所有子系统就绪 */
    BSP_Buzzer_PlayInitDone();
}

/**
 * @brief 电机运动测试：使能并驱动 Yaw/Pitch 电机持续转动
 * @note  必须在 FreeRTOS 调度器启动后的任务中调用
 */
void App_MotorTest(void)
{
    // 等待 CAN 驱动和电机反馈初始化完成
    osDelay(50);

    // 使能两个电机
    GimbalMotor_EnableAll();
    osDelay(10);

    // Yaw 电机以 500 RPM 持续转动
    GimbalMotor_SetYawSpeed(200);
    // Pitch 电机以 300 RPM 持续转动
    GimbalMotor_SetPitchSpeed(200);


}

/**
 * @brief 电机摆动测试：Yaw/Pitch 双轴 ±90° 极慢速摆动
 * @note  调用前需先执行 App_Init() 初始化所有子系统
 */
void App_MotorSwingTest(void)
{
    /* 极慢速：5 RPM，便于观察运动轨迹 */
#define SWING_SPEED_RPM  5U
    /* 90° 耗时：(90/360)*(60/5)=3.0s，加加速余量取 5.0s */
#define SWING_WAIT_MS    5000U

    // 等待 CAN 驱动和电机反馈初始化完成
    osDelay(50);

    // 使能两个电机
    GimbalMotor_EnableAll();
    osDelay(10);

    /* ====== Yaw: +90° | Pitch: +90° ====== */
    GimbalMotor_MoveYawRelative(180.0f, SWING_SPEED_RPM);
    GimbalMotor_MovePitchRelative(90.0f, SWING_SPEED_RPM);
    osDelay(SWING_WAIT_MS);

    /* ====== Yaw: -90° | Pitch: -90°（归位）====== */
    GimbalMotor_MoveYawRelative(-180.0f, SWING_SPEED_RPM);
    GimbalMotor_MovePitchRelative(-90.0f, SWING_SPEED_RPM);
    osDelay(SWING_WAIT_MS);

#undef SWING_SPEED_RPM
#undef SWING_WAIT_MS
}

/* ========================================================================
 * 整车联动测试：云台电机使能 + 底盘从静止直线加速到匀速
 * ======================================================================== */

/* 测试参数 */
#define TEST_TARGET_SPEED_MPS   0.3f    /* 目标前向速度 (m/s) */
#define TEST_RAMP_TIME_MS       3000U   /* 加速斜坡时长 (ms) */
#define TEST_RAMP_STEP_MS       100U    /* 每步间隔 (ms) */
#define TEST_RAMP_STEPS         (TEST_RAMP_TIME_MS / TEST_RAMP_STEP_MS)
#define TEST_HOLD_TIME_MS       5000U   /* 匀速保持时长 (ms) */
#define TEST_GIMBAL_YAW_SPEED   30.0f   /* Yaw 云台电机演示转速 (RPM) */
#define TEST_GIMBAL_PIT_SPEED   20.0f   /* Pitch 云台电机演示转速 (RPM) */

/**
 * @brief 整车联动测试：云台 + 底盘直线运动
 *
 * 测试流程：
 *   1. 等待各子系统初始化完成（共约 100ms）
 *   2. 使能云台 Yaw/Pitch 电机并以低速持续转动
 *   3. 切换底盘控制器到 IDLE 模式（避免航向锁与测试冲突）
 *   4. 底盘以斜坡从 0 → TEST_TARGET_SPEED_MPS 加速
 *   5. 保持匀速行驶 TEST_HOLD_TIME_MS 毫秒
 *   6. 减速停车 + 停止云台电机
 *   7. 蜂鸣器提示完成
 *
 * 全程遥测数据通过 USART1 DMA → ESP32 → PC 实时输出。
 *
 * @note  必须在 FreeRTOS 调度器启动后的任务中调用
 */
void App_TestStraightDrive(void)
{
    uint32_t i;
    float    vx;

    /* ── 1. 等待子系统就绪 ───────────────────── */
    osDelay(200);

    /* ── 2. 使能云台电机，双轴低速演示 ────────── */
    GimbalMotor_EnableAll();
    osDelay(10);
    GimbalMotor_SetYawSpeed(TEST_GIMBAL_YAW_SPEED);
    // GimbalMotor_SetPitchSpeed(TEST_GIMBAL_PIT_SPEED);
    BSP_Buzzer_PlayMotorEnabled();
    osDelay(100);

    /* ── 3. 切换底盘到 IDLE（测试自行控制底盘）── */
    ChassisController_SetMode(CHASSIS_CTRL_IDLE);
    osDelay(10);

    /* ── 4. 斜坡加速：0 → TEST_TARGET_SPEED_MPS ── */
    for (i = 0U; i <= TEST_RAMP_STEPS; i++) {
        vx = TEST_TARGET_SPEED_MPS * (float)i / (float)TEST_RAMP_STEPS;
        (void)ChassisControl_SetMotion(vx, 0.0f, 0.0f);
        osDelay(TEST_RAMP_STEP_MS);
    }

    /* ── 5. 匀速保持 ──────────────────────────── */
    for (i = 0U; i < (TEST_HOLD_TIME_MS / TEST_RAMP_STEP_MS); i++) {
        (void)ChassisControl_SetMotion(TEST_TARGET_SPEED_MPS, 0.0f, 0.0f);
        osDelay(TEST_RAMP_STEP_MS);
    }

    /* ── 6. 减速停车 ──────────────────────────── */
    for (i = 0U; i <= TEST_RAMP_STEPS; i++) {
        vx = TEST_TARGET_SPEED_MPS
           * (float)(TEST_RAMP_STEPS - i) / (float)TEST_RAMP_STEPS;
        (void)ChassisControl_SetMotion(vx, 0.0f, 0.0f);
        osDelay(TEST_RAMP_STEP_MS);
    }

    // (void)ChassisControl_EmergencyStop();

    /* 停止云台电机 */
    // GimbalMotor_StopAll();
    // BSP_Buzzer_PlayMotorDisabled();

    // /* ── 7. 测试完成 ──────────────────────────── */
    // BSP_Buzzer_PlayConfirm();

    /* 挂起，遥测继续在后台发送 */
    for (;;) {
        osDelay(1000);
    }
}

#undef TEST_TARGET_SPEED_MPS
#undef TEST_RAMP_TIME_MS
#undef TEST_RAMP_STEP_MS
#undef TEST_RAMP_STEPS
#undef TEST_HOLD_TIME_MS
#undef TEST_GIMBAL_YAW_SPEED
#undef TEST_GIMBAL_PIT_SPEED
