<p align="right"><a href="README.md">简体中文</a> · <strong>English</strong></p>

# CAN-FiveBar · A Two-Motor Five-Bar Plotter

Two fixed motors move a pen through four articulated links. The i.MX6ULL host plans a path from touchscreen input and sends joint targets to an STM32F407 over CAN. Encoder feedback lets the host reconstruct the pen’s motion.

<p align="center">
  <a href="https://2576172800yy-png.github.io/CAN-FiveBar/first-run.mp4"><img src="https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/preview.gif" width="47%" alt="Two motors drive the linkage to draw a triangle"></a>
  <img src="https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/成品-首轮落笔.jpg" width="41%" alt="Pen strokes from the same run">
</p>

<p align="center">
  <a href="https://2576172800yy-png.github.io/CAN-FiveBar/"><strong>Interactive simulator</strong></a> · <a href="assets/videos/成品-首轮绘图.mp4"><strong>First run · 33 s</strong></a>　·　<a href="assets/videos/成品-绘图全过程.mp4">Full demo · 2 min 24 s</a>　·　<a href="docs/gallery.md">Photo tour</a>
</p>

If the GIF does not load, [play the 33-second video](https://2576172800yy-png.github.io/CAN-FiveBar/first-run.mp4). The clip on the left runs at twice the recorded speed. The still on the right shows the same run. Manual point selection starts around **01:20** in the full recording.

**Chongqing Technology and Business University · School of Artificial Intelligence**  
Measurement and Control Technology and Instrumentation · Class 2, 2023 cohort · Embedded System Design and Applications

`Embedded Linux` · `Qt 5 / C++` · `SocketCAN` · `STM32F407 / C` · `Python 3`

[Architecture](docs/architecture.md) · [Kinematics](docs/kinematics.md) · [CAN protocol](docs/protocol.md) · [Hardware](docs/hardware.md) · [Experiments](docs/experiments.md) · [Build guide](docs/build.md)

## System architecture

![Host planning, CAN transport, dual-axis control and encoder feedback](hardware/总体-控制与反馈.svg)

| Layer | Implementation | Source |
| --- | --- | --- |
| Interface | Calibration, preset shapes, point selection and path overlays | [main.cpp](software/linux/main.cpp) |
| Planning | Assembly branch selection, forward and inverse kinematics, corner rounding and arc-length sampling | [geometry.h](software/linux/geometry.h) |
| Transport | Task IDs, point indices, acknowledgments and retries | [Host](software/linux/transport.h) · [Protocol](software/stm32/src/arm_can_protocol.h) · [Controller](software/stm32/src/arm_can_transport.inc) |
| Execution | Joint interpolation, position tracking, PWM, settling and link-loss detection | [stlink_motor.c](software/stm32/src/stlink_motor.c) |

The [touchscreen](docs/interface.md) overlays a dashed target path and a green trace reconstructed from joint angles. Pen height, mechanical play and paper movement can change the physical result. The footage shows the plotter in operation. The exact firmware build in the recording is unknown. All settings below come from the [FiveBar source tree](software).

## Mechanism and electronics

[![Touchscreen, dual motors, linkage and control board](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/成品-触屏与双轴-整机斜视.jpg)](assets/images/成品-触屏与双轴-整机斜视.jpg)

| Mechanical assembly | Controller wiring |
| --- | --- |
| [![Pen height and layered base](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/成品-分层底座-笔尖高度.jpg)](assets/images/成品-分层底座-笔尖高度.jpg) | [![Power supply, ribbon cables and CAN terminal](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/联调-控制板-供电与排线.jpg)](assets/images/联调-控制板-供电与排线.jpg) |
| Each short link attaches to a motor shaft. The long links meet at the pen. The fixed base is the fifth link. | A TJA1050 handles CAN signaling. A TB6612FNG drives two GA25-370 geared motors. |

The model uses **100 mm** between motor shafts, **40 mm** driven links and **70 mm** passive links. TIM2 and TIM4 count the two encoder inputs at **3,432 counts per revolution**. Axis A uses hardware PWM on PA8 and axis B uses software PWM on PE9.

[Schematic](hardware/设计-控制板-原理图.png) · [PCB front](hardware/设计-PCB-正面.png) · [PCB back](hardware/设计-PCB-背面.png) · [Calibration](docs/calibration.md)

## Motion planning and dual-axis control

### Cartesian path to joint targets

The [planner](software/linux/geometry.h) computes the starting pen position from the current encoder readings. With sharp corners, each edge has a separate velocity profile. With rounding enabled, the planner smooths the corners and samples the resulting polyline as a single section. Given section length $L$ and normalized time $u$, the distance along the path is

$$s(u) = L(10u^3 - 15u^4 + 6u^5), \qquad 0 \le u \le 1$$

This profile gives zero velocity and acceleration at both ends of each section. Each sample must satisfy inverse kinematics, assembly branch and count constraints. The host tries 40, 60, 80 and 100 ms in order, selecting the first valid plan with **2–512 points** and no more than **20 counts** per axis between adjacent targets.

### CAN frames to motor commands

The host declares a task with `0x111`, sends each point with `0x112` and checks the corresponding `0x212` acknowledgment. It issues `0x113` only once the entire path is confirmed. On the controller, [control_tick()](software/stm32/src/stlink_motor.c) updates both targets about once per millisecond using a shared point index and elapsed segment time.

```c
point_t target = path[arm.index];
if (arm.state == RUNNING) {
    point_t next = path[arm.index + 1u];
    target.a += (next.a - target.a) * (int32_t)segment_ms / (int32_t)arm.step_ms;
    target.b += (next.b - target.b) * (int32_t)segment_ms / (int32_t)arm.step_ms;
    ++segment_ms;
}
```

| Control function | Settings in source |
| --- | --- |
| Encoder and status feedback | The controller attempts to send `0x210` and `0x211` every 50 ms. |
| Heartbeat and link loss | 150 ms heartbeat period, 450 ms host feedback timeout, 750 ms controller heartbeat timeout. |
| Tracking and settling | An error above 85 counts on either axis stops motion. At the final point, both axes must remain within ±25 counts for 100 ms. |

[Trajectory sampling](docs/trajectory.md) · [Frames and timing](docs/protocol.md) · [Motor control and protection](docs/control.md)

## Quick start and validation

Download and extract the entire repository, then open [simulation/index.html](simulation/index.html) in a browser to watch the footage and scrub through the linkage model. GitHub displays the HTML source in its file viewer. The detailed notes and interactive controls are in Chinese. The commands below run from the repository root using only the Python 3 standard library.

```sh
python3 experiments/scripts/verify.py
python3 simulation/geometry_demo.py
```

On Windows, replace `python3` with `py -3 -X utf8`.

- **Bench data** — The first command checks individual axis movements, lines, polygons, feedback frequency and termination reasons against recorded samples. The [early experiments](docs/experiments.md) used an 80 mm base.
- **Simulation** — The second command plans a triangle with a 100 mm base, producing 374 points at 60 ms intervals. Move the slider to zero-based index 65 to see targets of −238 and −134 counts. The simulation runs independently of the video.
- **Builds and tests** — All 412 tests for the early Python service passed. Both firmware trees compiled and linked. Four historical Qt static checks remain unresolved. See the [build notes](docs/build.md).

The main implementation lives in [software/](software). The earlier Qt client, Python service and matching firmware live in [prototypes/can-service/](prototypes/can-service). The two trees use incompatible CAN protocols. Consult the [compatibility guide](docs/versions.md) before pairing binaries. The [engineering history](docs/history.md) follows the progression from single-axis jogging to full trajectory uploads.

## Team and acknowledgments

| Member | Contribution |
| --- | --- |
| Gao Bo · 高波 (lead) | System design, coordination, soldering, integration and later system improvements |
| Chen Baiyu · 陈柏宇 | Schematics, PCB layout, hardware debugging and the course project report |
| Liu Xuntao · 刘训韬 | Touchscreen interaction, mechanical assembly and the project presentation |
| Duan Songyu · 段松余 | Early software, host adaptation, low-level debugging and end-to-end integration |

We thank **Li Xihua (李昔华) and the faculty of the Department of Measurement and Control** for their guidance, and **Chongqing Technology and Business University and its School of Artificial Intelligence** for supporting our lab work and exhibition.

**Repository preparation and upload · Duan Songyu (段松余)**

<sub>© 2026 CAN-FiveBar Team · <a href="LICENSE.md">License &amp; Attribution</a></sub>
