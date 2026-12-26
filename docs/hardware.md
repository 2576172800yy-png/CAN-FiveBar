# 控制板与执行机构

![双路驱动、CAN 收发器和主控最小系统](../hardware/设计-控制板-原理图.png)

[控制板原理图](../hardware/设计-控制板-原理图.png)中，U4 TJA1050 连接 CAN 总线与 PB8/PB9，U7 TB6612FNG 驱动两台 12 V GA25-370 减速电机。PC5 控制两路共用的待机输入。对照[早期固件](../prototypes/can-service/stm32/src/can_motor.c)和[后期控制循环](../software/stm32/src/stlink_motor.c)，两版引脚分配一致。

| 轴 | 方向与驱动 | 编码器回读 |
| --- | --- | --- |
| A | PB0、PB1 定方向，PA8 由 TIM1_CH1 产生硬件 PWM | U8 → PA0、PA1，读 TIM2 的 32 位计数 |
| B | PG0、PE7 定方向，主循环按 TIM1 计数翻转 PE9 产生软件 PWM | U10 → PD12、PD13，将 TIM4 的 16 位计数差累加 |

## 从实物定位接口

![实物供电与两路电机排线](../assets/images/联调-控制板-供电与排线.jpg)

在 [PCB 正面](../hardware/设计-PCB-正面.png)左边找 U10、U8 两组插座，再对照[背面走线](../hardware/设计-PCB-背面.png)。两组排线包含电机输出和编码器回读。左下的 12 V 入口、蓝色 CAN 接线端子与上沿调试排针用途不同，可对照 [ST-Link 接线照片](../assets/images/装配-控制板-STLink接线.jpg)。照片中两束排线的方向不足以确定机构的左右，分轴对应关系需用实际回读核实。

## 从引脚追到固件

- [arm_can_init](../software/stm32/src/arm_can_transport.inc) 将 PB8、PB9 配置为 AF9，使用 CAN1。收发器负责总线物理层，数据帧由片内控制器处理。
- [tim1_init 与主循环](../software/stm32/src/stlink_motor.c) 让 A 轴比较输出由硬件产生。B 轴在周期开始读取同一个定时器的计数，高电平保持到比较阈值后拉低。两路使用同一时间基准，B 轴边沿还受主循环执行时机影响。
- 课程报告把编码器处理概括为中断计数。两版源码均使用定时器编码器模式并轮询寄存器。TIM4 读数跨过 65535 回到 0 时，有符号 16 位差仍为 +1。该算法要求相邻读取间的变化小于半个计数周期。

## 平面模型以外的装配条件

![减速电机与纸面高度](../assets/images/成品-减速电机-安装侧视.jpg)

看电机轴上的短杆和长杆交点下方的笔杆。底座固定两个轴的位置，[垫高的纸面](../assets/images/成品-分层底座-笔尖高度.jpg)决定笔尖能否接触纸张。模型只计算平面坐标，无法据此推算接触压力。照片说明实际装配，精确几何参数以[运动学代码](kinematics.md)中的配置为准。

[闭环控制与保护](control.md) · [装配图集](gallery.md)

[系统架构](architecture.md) · [工程对照](versions.md) · [返回首页](../README.md)
