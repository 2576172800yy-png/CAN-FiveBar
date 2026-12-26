# 读哪一套程序？

复核 11 月的点动、标定和图形实验，从 **prototypes/can-service** 进入。追踪三角形示例怎样装进从站，从 **software** 进入。两套主控与固件应按同一列配对。只换界面补丁不会切换控制协议。

| 入口 | 早期系统与回传界面 | 后期 FiveBar |
| --- | --- | --- |
| 触屏 | [Qt 客户端](../prototypes/can-service/qt-ui/servicejointcontroller.cpp) 用本机 TCP 47800 交换逐行 JSON | [Qt 程序](../software/linux/main.cpp) 直接使用 [SocketCAN](../software/linux/transport.h) |
| 规划 | [Python 服务](../prototypes/can-service/can-linux/canlink/ui_service.py) 调度，[模型](../prototypes/can-service/can-linux/canlink/kinematics.py)默认轴距 8 cm | [C++ 规划器](../software/linux/geometry.h)固定轴距 10 cm |
| 从站 | [can_motor.c](../prototypes/can-service/stm32/src/can_motor.c) | [can_arm_motor.c](../software/stm32/src/can_arm_motor.c) 启用 CAN 分支 |
| 帧 ID | [0x100–0x107 下发](../prototypes/can-service/can-linux/canlink/frames.py)，0x201、0x202 回传 | [0x110–0x114 下发，0x210–0x212 回传](../software/stm32/src/arm_can_protocol.h) |

## 一项任务怎样从主控移到从站？

**保留。** 两版都读双轴编码器，都可以同时改变两轴目标。早期 0x101、0x102 分别管 A、B 的方向、占空比与时长，0x103、0x104 分别发位置，0x105 在一帧里装入两个有符号 32 位目标。早期固件的 debug_position_command 还可以启动调试内存里的路径表，最多 256 点，按设定间隔切换目标。不能把早期某次逐轴实验当成固件能力的上限。

**改变。** 早期[图形规划](../prototypes/can-service/can-linux/canlink/shape_plan.py)和下发调度由板端服务承担，可以独立测试服务。后期把界面、规划、收发放进同一个 Qt 进程，少维护一个服务和一条本地连接。原先直接连接 47800 的调试工具也就无法再控制 FiveBar。

**新增。** 后期用 [CAN 上传协议](../software/stm32/src/arm_can_transport.inc)把任务号、点数、间隔和各点送入从站，确认收齐后才启动。运动中由[固件](../software/stm32/src/stlink_motor.c)每 1 ms 插值并检查跟踪误差。这样两点之间的执行节奏由从站掌握，代价是启动前必须等逐点应答，任务不能超过 512 点，运动中仍需要主控心跳。

**未见等价实现。** 早期服务有[断电前后编码器续接](../prototypes/can-service/can-linux/canlink/enc_continuity.py)、[持久标定](../prototypes/can-service/can-linux/canlink/calib_base.py)，还有 B 轴点动按下时默认 120 ms 的起步补偿。后期程序在反馈中断或从站运行时间回退时改变连接代次，界面随之清除标定与路径，需要重新对照实物。速度菜单给出 0.5–2.0 cm/s 的轨迹速度，固件按位置误差调节驱动。旧点动的占空比档位不能直接换成这些速度。

## 哪些改动只动了界面？

11 月 22 日交接材料与回传包按相同相对根核对，各 11,060 个文件中有 11,058 个逐字节相同。差异只有 [mainwindow.cpp](../prototypes/can-service/qt-ui/mainwindow.cpp) 和 [mainwindow.h](../prototypes/can-service/qt-ui/mainwindow.h)。回传界面展开姿态画布、增加底部浮动工具条，把角度预设、直线、矩形和基准设置移到“目标与设置”。协议、服务与固件保持原样。

要复原回传界面，在独立副本的 `prototypes/can-service/` 目录运行以下命令。第一条检查[补丁](../prototypes/can-service/returned-ui.patch)，第二条改动两个文件。历史回放结果已与回传原件逐字节核对。

```sh
git -c core.autocrlf=false apply --check returned-ui.patch
git -c core.autocrlf=false apply returned-ui.patch
```

在同一副本中可用 `git -c core.autocrlf=false apply -R returned-ui.patch` 撤回。

## 11 月 28 日的界面能证明什么？

[板端截图](../assets/images/后期-FiveBar-等待电机板.png)右上角显示“等待电机板”。当天 Qt 5.12.9 交叉编译出的 ARM 程序为 129,100 字节，板端回读的 SHA-256 与构建产物一致，前八位为 `5a8329eb`。当时 CAN 没有对端应答，只验证到 1024 × 600 界面启动。

后来提供的 20 个源码文件中，18 个与 11 月 28 日原件一致，包括全部 16 个 STM32 文件。另两项均在 Linux 侧。

- main.cpp 的可达区域由 `#d4eddd` 改为 `#76ce96`。这能帮助辨认画面，无法唯一识别现场程序。
- transport.h 接收掩码由 `0xE00007FF` 改为 `CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_SFF_MASK`，移除错误帧标志位。注释指向 Linux 4.1 的过滤行为，未在目标内核复测。

两份原始 main.cpp 都把 QPointF 的 y 成员函数写成了 `.tip.y<0`。本目录沿用当天构建副本的 `.tip.y()<0` 修正，保留后期配色与过滤逻辑。当天产物的哈希只对应当时的编译副本。

答辩稿和报告主要描述带 canlink 服务的方案。后期[实机视频](../assets/videos/成品-绘图全过程.mp4)能看见连杆运动和纸面成图，缺少同场可执行文件、从站固件和总线记录，无法确定具体构建。

[构建与离线测试](build.md) · [从触屏到画笔](architecture.md) · [返回首页](../README.md)
