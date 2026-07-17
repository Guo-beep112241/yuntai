这是stm32f407板用cubeMX自动生成的工作区，可在User文件夹中编写程序。
目前配置的引脚和cubeMX里面设置的功能如下，（我们使用的电机ZDT42步进电机）
  1. USART1负责与上位机的遥控通信。配置DMA。
  2. USART6负责与401板的uart通信，配置DMA。
  3. can1负责控制两个步进电机。NVIC setting中勾选TX/RX0/SCE interrupt
  4. freertos调度开启，可用于电机任务分配。
  5. RCC选用HSE：crystal
  6. 系统时钟选用TIM6（HAL 时基，1ms tick）
  7. TIM4——CH3用于蜂鸣器PWM
  8. 开启CRC用于数据校验。
  9. I2C3用于IST8310磁力计信号传输
  10. SPI1用于BMI088加速度计 + 陀螺仪信号传输。

项目文件夹里有一个md文件是AI写的项目实现步骤，咱们量力而为：）
