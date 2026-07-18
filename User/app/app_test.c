#include "app_test.h"
#include "can.h"

void App_Init(void)
{
    // 启动 CAN1（仅配置寄存器，不需要中断）
    HAL_CAN_Start(&hcan1);

    // 开启 CAN 接收中断（后续可读取电机回传角度/状态）
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}