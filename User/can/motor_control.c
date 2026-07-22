// #include "can.h"

// // 计算校验和：累加指定长度字节，取低8位
// static uint8_t CalcChecksum(uint8_t *data, uint8_t len) {
//     uint8_t sum = 0;
//     for (uint8_t i = 0; i < len; i++) {
//         sum += data[i];
//     }
//     return sum;
// }

// // 电机控制结构体（以手册P57 Emm固件位置模式为例）
// void ZDT_Motor_Send_CAN1(uint16_t id, uint8_t *data, uint8_t len) {
//     CAN_TxHeaderTypeDef tx_header;
//     uint32_t tx_mailbox;
    
//     tx_header.ExtId = (id << 8); // 扩展帧ID：ID左移8位
//     tx_header.IDE = CAN_ID_EXT;
//     tx_header.RTR = CAN_RTR_DATA;
//     tx_header.DLC = len;
//     tx_header.TransmitGlobalTime = DISABLE;

//     HAL_CAN_AddTxMessage(&hcan1, &tx_header, data, &tx_mailbox);
// }

// void Motor_Enable(uint8_t id) {
//     uint8_t buf[5];
//     buf[0] = 0xF3;
//     buf[1] = 0xAB;
//     buf[2] = 0x01;  // 0x01使能
//     buf[3] = 0x00;  // 不缓存立即执行
//     buf[4] = CalcChecksum(buf, 4);
//     ZDT_Motor_Send_CAN1(id, buf, 5);
// }

// /**
//  * @param speed 速度 (0-3000RPM)
//  * @param acc 加速度 (0-255)
//  * @param pulse 脉冲数 (对应角度，16细分下3200脉冲=360度)
//  */
// void Motor_Set_Position(uint8_t id, uint16_t speed, uint8_t acc, int32_t pulse) {
//     uint8_t buf[13];
//     buf[0] = 0xFD; // 功能码
//     buf[1] = (pulse >= 0) ? 0x00 : 0x01; // 方向位
//     buf[2] = (speed >> 8) & 0xFF;        // 速度高8位
//     buf[3] = speed & 0xFF;               // 速度低8位
//     buf[4] = acc;                        // 加速度
    
//     uint32_t abs_pulse = abs(pulse);
//     buf[5] = (abs_pulse >> 24) & 0xFF;   // 脉冲数
//     buf[6] = (abs_pulse >> 16) & 0xFF;
//     buf[7] = (abs_pulse >> 8) & 0xFF;
//     buf[8] = abs_pulse & 0xFF;
    
//     buf[9] = 0x01;   // 绝对位置模式
//     buf[10] = 0x00;  // 立即执行
//     buf[11] = CalcChecksum(buf, 11);
    
//     ZDT_Motor_Send_CAN1(id, buf, 12);
// }