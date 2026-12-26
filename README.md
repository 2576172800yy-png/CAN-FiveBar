<p align="right"><strong>简体中文</strong> · <a href="README.en.md">English</a></p>

# CAN-FiveBar · 双电机五杆绘图系统

两台固定在底座上的电机，通过四根活动连杆带动画笔。我们在触屏上选点，由 i.MX6ULL 规划笔尖路径，经 CAN 把两轴目标送到 STM32F407，再用编码器反馈重建运动轨迹。

<p align="center">
  <a href="https://2576172800yy-png.github.io/CAN-FiveBar/first-run.mp4"><img src="https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/preview.gif" width="47%" alt="双电机驱动五杆机构在纸上画出三角形"></a>
  <img src="https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/成品-首轮落笔.jpg" width="41%" alt="同一轮实机绘图的纸面结果">
</p>

<p align="center">
  <a href="https://2576172800yy-png.github.io/CAN-FiveBar/"><strong>在线互动仿真</strong></a> · <a href="assets/videos/成品-首轮绘图.mp4"><strong>实机绘图 · 33 秒</strong></a>　·　<a href="assets/videos/成品-绘图全过程.mp4">完整录像 · 2 分 24 秒</a>　·　<a href="docs/gallery.md">实物图集</a>
</p>

动图未加载时，可[直接播放 33 秒实拍](https://2576172800yy-png.github.io/CAN-FiveBar/first-run.mp4)。左图为两倍速实拍，右图为同一轮的纸面笔迹。完整录像 **01:20** 起可见手动选点。

**重庆工商大学 · 人工智能学院**  
测控技术与仪器 · 2023 级测控二班 · 《嵌入式系统设计与应用》课程设计

`Embedded Linux` · `Qt 5 / C++` · `SocketCAN` · `STM32F407 / C` · `Python 3`

[系统架构](docs/architecture.md) · [运动学](docs/kinematics.md) · [通信协议](docs/protocol.md) · [硬件设计](docs/hardware.md) · [实验验证](docs/experiments.md) · [构建指南](docs/build.md)

## 系统架构

![从触屏规划、CAN 传输到双轴执行与编码器回传](hardware/总体-控制与反馈.svg)

| 层级 | 实现 | 核心源码 |
| --- | --- | --- |
| 交互 | 触屏标定、示例图形、手动选点、目标与反馈轨迹叠加 | [main.cpp](software/linux/main.cpp) |
| 规划 | 装配分支选择、正逆运动学、圆角处理、弧长采样 | [geometry.h](software/linux/geometry.h) |
| 通信 | 任务号、点序号、应答校验与超时重传 | [主控](software/linux/transport.h) · [协议定义](software/stm32/src/arm_can_protocol.h) · [从站](software/stm32/src/arm_can_transport.inc) |
| 执行 | 双轴插值、位置跟踪、PWM 输出、到位判定与失联保护 | [stlink_motor.c](software/stm32/src/stlink_motor.c) |

[触屏界面](docs/interface.md)上的虚线是目标，绿色实线由两轴角度回算。纸上的线还受笔尖高度、机构间隙和纸张移动影响。录像记录了实际绘制，未能锁定现场烧录的具体构建。下文参数取自 [FiveBar 源码](software)。

## 机构与控制板

[![触屏、两台电机、五杆机构及控制板](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/成品-触屏与双轴-整机斜视.jpg)](assets/images/成品-触屏与双轴-整机斜视.jpg)

| 机械装配 | 控制板接线 |
| --- | --- |
| [![笔尖、纸面与分层底座](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/成品-分层底座-笔尖高度.jpg)](assets/images/成品-分层底座-笔尖高度.jpg) | [![控制板供电、排线与 CAN 端子](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/联调-控制板-供电与排线.jpg)](assets/images/联调-控制板-供电与排线.jpg) |
| 两根短杆连接电机输出轴。两根长杆在笔尖处相交，固定底座构成第五杆。 | TJA1050 收发 CAN 报文，TB6612FNG 驱动两台 GA25-370 减速电机。 |

模型中两固定轴相距 **100 mm**，主动杆长 **40 mm**，从动杆长 **70 mm**。两路编码器分别接入 TIM2 和 TIM4，每圈按 **3432 个计数**换算。A 轴使用 PA8 硬件 PWM，B 轴使用 PE9 软件 PWM。

[原理图](hardware/设计-控制板-原理图.png) · [PCB 正面](hardware/设计-PCB-正面.png) · [PCB 背面](hardware/设计-PCB-背面.png) · [姿态标定](docs/calibration.md)

## 轨迹规划与双轴执行

### 从平面坐标到关节目标

[规划器](software/linux/geometry.h)从当前编码器读数求出笔尖起点。保留折角时，每条边独立加减速。启用圆角时，程序先修圆，再沿整段折线采样。设区段长度为 $L$，归一化时间为 $u$，沿路径走过的距离为

$$s(u) = L(10u^3 - 15u^4 + 6u^5), \qquad 0 \le u \le 1$$

这个时间函数使每段起止处的速度与加速度都为零。每个采样点都要通过逆解、装配分支和计数步长检查。主控依次试算 40、60、80、100 ms 四档，选用首个满足 **2–512 点**且每轴相邻目标差不超过 **20 个计数**的方案。

### 从 CAN 帧到电机控制循环

主控发送 `0x111` 声明任务，逐点发送 `0x112` 并核对 `0x212` 应答。全部点确认后才发 `0x113` 启动。从站的 [control_tick()](software/stm32/src/stlink_motor.c) 让两轴共用轨迹索引和段内时钟，每约 1 ms 更新一次目标。

```c
point_t target = path[arm.index];
if (arm.state == RUNNING) {
    point_t next = path[arm.index + 1u];
    target.a += (next.a - target.a) * (int32_t)segment_ms / (int32_t)arm.step_ms;
    target.b += (next.b - target.b) * (int32_t)segment_ms / (int32_t)arm.step_ms;
    ++segment_ms;
}
```

| 控制环节 | 源码配置 |
| --- | --- |
| 编码器与运行状态 | 每 50 ms 尝试发送 `0x210` 和 `0x211` |
| 心跳与断联 | 主控每 150 ms 发心跳，反馈超时阈值 450 ms，从站心跳超时阈值 750 ms |
| 跟踪与到位 | 任一轴误差超过 85 个计数时停止。末点两轴误差均在 ±25 个计数内连续保持 100 ms 才判定到位 |

[轨迹采样](docs/trajectory.md) · [报文与时序](docs/protocol.md) · [电机控制与保护](docs/control.md)

## 快速开始与验证

下载并解压完整仓库，双击 [simulation/index.html](simulation/index.html) 即可播放录像、拖动五杆模型。GitHub 文件页显示 HTML 源码。命令行复现只需 Python 3 标准库，在仓库根目录执行以下命令。

```sh
python3 experiments/scripts/verify.py
python3 simulation/geometry_demo.py
```

Windows 下可将 `python3` 换成 `py -3 -X utf8`。

- **台架记录复算**　第一条命令从原始摘录核对分轴点动、直线和多边形、反馈频率及路径结束原因。早期实验采用 80 mm 轴距模型，数据详见[实验报告](docs/experiments.md)。
- **五杆仿真**　第二条命令按 100 mm 轴距规划三角形，生成 374 个点，间隔 60 ms。第 65 号点的目标为 −238 和 −134 个计数，可在滑块上核对。模拟与录像各自独立。
- **构建与测试**　早期 Python 服务的 412 项测试通过，两套固件均已编译链接。历史 Qt 静态检查有 4 项未通过，详见[构建记录](docs/build.md)。

主工程位于 [software/](software)，早期 Qt 客户端、Python 服务和配套固件位于 [prototypes/can-service/](prototypes/can-service)。两套 CAN 协议不兼容，请按[工程对照表](docs/versions.md)配对。[研发历程](docs/history.md)记录了从分轴点动到整条轨迹下发的过程。

## 团队与致谢

| 成员 | 主要贡献 |
| --- | --- |
| 高波（组长） | 总体方案与团队协调，参与焊接联调，负责后期开发与整机优化 |
| 陈柏宇 | 控制板原理图与 PCB 设计、硬件调试，负责课程设计报告编写 |
| 刘训韬 | 触屏界面与交互设计、实物拼装，负责答辩演示文稿设计制作 |
| 段松余 | 前期软件开发与主控适配、底层排障，负责端到端集成与联调 |

感谢 **李昔华老师及测控系各位老师** 的指导，感谢 **重庆工商大学、人工智能学院** 为课程学习、实验联调和作品展示提供支持。

**仓库整理与上传负责人 · 段松余**

<sub>© 2026 CAN-FiveBar Team · <a href="LICENSE.md">License &amp; Attribution</a></sub>
