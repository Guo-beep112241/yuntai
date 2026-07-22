/**
 * @file    bsp_buzzer.c
 * @brief   C板 蜂鸣器驱动实现：通过 TIM4 CH3 PWM 驱动无源蜂鸣器。
 *
 * 频率计算：
 *   TIM4_CLK = 84MHz / (167 + 1) = 500kHz
 *   target_freq = TIM4_CLK / (ARR + 1)
 *   → ARR = TIM4_CLK / target_freq - 1
 *
 * 占空比控制音量：50% 最大音量。
 */

#include "bsp_buzzer.h"

#include "cmsis_os2.h"
#include "tim.h"

/* ========================================================================
 * Note frequencies (Hz)
 * ======================================================================== */

#define BUZZER_NOTE_C4     262U    /* 低沉 — 拒绝/失能 */
#define BUZZER_NOTE_C5     523U    /* 中音 — 确认/使能 */
#define BUZZER_NOTE_E5     659U    /* 升调中间 */
#define BUZZER_NOTE_G5     784U    /* 升调最高 */
#define BUZZER_NOTE_A5     880U    /* 高频 — 告警 */
#define BUZZER_NOTE_C6    1047U    /* 特高频 — 通用提示 */

#define BUZZER_DUTY_FULL     50U   /* 50% 占空比 */
#define BUZZER_TIM_CLK_HZ 500000U  /* TIM4 计数频率 */

/* ========================================================================
 * Low-level control
 * ======================================================================== */

void BSP_Buzzer_Init(void)
{
    /* Start PWM with default ~2kHz, then stop (silent) */
    uint32_t arr = BUZZER_TIM_CLK_HZ / 2000U - 1U;

    __HAL_TIM_SET_AUTORELOAD(&htim4, arr);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, arr / 2U);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
    /* Immediately stop — ready for later use */
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
}

void BSP_Buzzer_Beep(uint16_t freq_hz, uint8_t duty_percent, uint32_t duration_ms)
{
    uint32_t arr;
    uint32_t pulse;

    if ((freq_hz == 0U) || (freq_hz > 20000U)) {
        return;
    }

    arr = BUZZER_TIM_CLK_HZ / (uint32_t)freq_hz;
    if (arr == 0U) {
        arr = 1U;
    }
    arr -= 1U;

    pulse = (arr + 1U) * (uint32_t)duty_percent / 100U;
    if (pulse > arr) {
        pulse = arr;
    }

    __HAL_TIM_SET_AUTORELOAD(&htim4, arr);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, pulse);

    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);

    if (duration_ms > 0U) {
        osDelay(duration_ms);
        BSP_Buzzer_Stop();
    }
}

void BSP_Buzzer_Stop(void)
{
    /* Set duty to 0 to silence (keeps PWM running so restart is instant) */
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
}

/* ========================================================================
 * Scenario patterns — see bsp_buzzer.h header comment for full description
 * ======================================================================== */

void BSP_Buzzer_PlayBootUp(void)
{
    /* Three ascending tones: C5 → E5 → G5, 80ms each */
    BSP_Buzzer_Beep(BUZZER_NOTE_C5, BUZZER_DUTY_FULL, 80U);
    osDelay(40U);
    BSP_Buzzer_Beep(BUZZER_NOTE_E5, BUZZER_DUTY_FULL, 80U);
    osDelay(40U);
    BSP_Buzzer_Beep(BUZZER_NOTE_G5, BUZZER_DUTY_FULL, 80U);
}

void BSP_Buzzer_PlayInitDone(void)
{
    /* Three short C5 beeps: 100ms on, 80ms off */
    for (uint8_t i = 0U; i < 3U; i++) {
        BSP_Buzzer_Beep(BUZZER_NOTE_C5, BUZZER_DUTY_FULL, 100U);
        osDelay(80U);
    }
}

void BSP_Buzzer_PlayMotorEnabled(void)
{
    /* Single short high-pitched beep */
    BSP_Buzzer_Beep(BUZZER_NOTE_E5, BUZZER_DUTY_FULL, 120U);
}

void BSP_Buzzer_PlayMotorDisabled(void)
{
    /* Two short low-pitched beeps */
    BSP_Buzzer_Beep(BUZZER_NOTE_C4, BUZZER_DUTY_FULL, 100U);
    osDelay(60U);
    BSP_Buzzer_Beep(BUZZER_NOTE_C4, BUZZER_DUTY_FULL, 100U);
}

void BSP_Buzzer_PlayFaultAlert(void)
{
    /* 8 rapid high-frequency beeps: 50ms on / 50ms off */
    for (uint8_t i = 0U; i < 8U; i++) {
        BSP_Buzzer_Beep(BUZZER_NOTE_A5, BUZZER_DUTY_FULL, 50U);
        osDelay(50U);
    }
}

void BSP_Buzzer_PlayEmergStop(void)
{
    /* Continuous long beep 1 second */
    BSP_Buzzer_Beep(BUZZER_NOTE_A5, BUZZER_DUTY_FULL, 1000U);
}

void BSP_Buzzer_PlayConfirm(void)
{
    /* Single medium-pitch short beep */
    BSP_Buzzer_Beep(BUZZER_NOTE_C5, BUZZER_DUTY_FULL, 100U);
}

void BSP_Buzzer_PlayReject(void)
{
    /* Two low-pitched short beeps */
    BSP_Buzzer_Beep(BUZZER_NOTE_C4, BUZZER_DUTY_FULL, 80U);
    osDelay(60U);
    BSP_Buzzer_Beep(BUZZER_NOTE_C4, BUZZER_DUTY_FULL, 80U);
}
