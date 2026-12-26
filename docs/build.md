# 构建、离线复现与已知限制

以下命令从仓库根目录开始，各代码块独立执行。构建仅产生本地文件，不包含刷写操作。控制程序默认面向真实硬件，桌面预览请显式指定模拟模式。

## 无设备时先复算

下载解压后，双击[互动展示](../simulation/index.html)，视频、关节模拟和实验图都在本地。若浏览器不支持 H.264，请用本地播放器打开 [MP4](../assets/videos/成品-首轮绘图.mp4)。滑块对应的是后期程序的模拟采样点，与录像时间独立。

Windows 本次使用 Python 3.14。以下两条命令只依赖标准库，Linux 使用 `python3` 替换 `py -3`。

```powershell
py -3 -X utf8 experiments/scripts/verify.py
py -3 -X utf8 simulation/geometry_demo.py
```

第一条应输出两轮直线、两个多边形、四次点动、20.0567 Hz 及 133 条结束记录的分类。脚本还会比对 SVG 与原始点。若对照图不一致，先查两份直线文件的停稳行、单位和模型，确认数据改动后才用 `--plot` 重绘。第二条只模拟 10 cm 模型，预期为 374 点、60 ms，首个顶点在第 65 号点。

## FiveBar 界面

需要 Qt 5 Widgets、qmake、支持 C++11 的编译器及 make。Linux 上需要 SocketCAN 头文件。编译器从相邻的 stm32/src 读取公共协议头，保留目录关系。

```sh
cd software/linux
mkdir -p build && cd build
qmake ../FiveBar.pro
make
./FiveBar --demo --windowed
```

模拟模式只生成模拟反馈。交叉构建时需先加载对应 i.MX6ULL SDK 的环境，使用目标 Qt 的 qmake。历史平台为 32 位 ARM Linux、Qt 5.12.9 和 1024 × 600 的 linuxfb 屏幕。桌面程序和 ARM 产物不可混用。

## 交接版控制台与服务

```sh
cd prototypes/can-service/qt-ui
mkdir -p build && cd build
qmake ../joint-motor-console-can.pro
make
```

指定带 can 后缀的工程会启用服务后端。历史板端启动和守护脚本保存在 [board-deploy-v2](../prototypes/can-service/board-deploy-v2)，依赖当时板端的运行目录、服务和二进制，其中 /root/s16b18 是历史开发板上的运行目录，桌面复现无需创建。脚本只用于理解部署，不能作为新机器的一键安装脚本。

```sh
cd prototypes/can-service/can-linux
TZ=Asia/Shanghai python3 -B -m unittest discover -s tests
```

历史编码器续接测试按台架所在的 UTC+8 时区检查时间戳。Linux 命令中的 TZ 仅对该次测试生效。

### 检查本机服务是否能应答

终端一保持运行。Windows 用 `py -3`，Linux 用 `python3`。

```sh
cd prototypes/can-service/can-linux
python3 -B -m canlink.ui_service --dry-run --host 127.0.0.1 --port 47800
```

终端二在根目录运行。PowerShell 和常见 Linux shell 可直接使用下列单引号命令，Windows 替换解释器即可。

```sh
python3 -c 'import socket,json; s=socket.create_connection(("127.0.0.1",47800),3); s.sendall(json.dumps(dict(id=1,type="status",payload={})).encode()+bytes([10])); r=json.loads(s.makefile("rb").readline()); print(r["ok"],r["payload"]["feedback_fresh"]); s.close()'
```

预期输出 `True False`。前者表示服务已接受请求，后者表示没有新鲜编码器读数。收到 `E_NOT_READY` 时先确认 JSON 含 id、type、payload 三项且以换行结尾。连接失败先看终端一是否仍运行，端口被占用时两端一起换端口。

若已经编译旧控制台，可在终端二从根目录启动它（Linux）。

```sh
JOINT_BACKEND=can_service JOINT_SERVICE_URL=tcp://127.0.0.1:47800 ./prototypes/can-service/qt-ui/build/JointMotorConsole
```

离线模式下运动控制可能保持禁用。看模拟运动请用上面的 FiveBar 桌面模式。退出界面后用 Ctrl+C 停止服务。若找不到 qmake，确认 Qt 5 开发工具在当前终端可用。若 Qt 提示无法连接显示器，换到图形桌面终端，仍可单独运行命令行复算。

## 两套固件

需安装 Arm GNU Toolchain 并让 arm-none-eabi-gcc 与 arm-none-eabi-size 可从命令行调用。

```sh
sh prototypes/can-service/stm32/build.sh
sh software/stm32/build.sh
```

固件以 Cortex-M4、Thumb、软浮点 ABI 构建，ELF 输出到相应的 build 目录。交接版编译 src/can_motor.c。FiveBar 编译 src/can_arm_motor.c，该入口定义 ARM_USE_CAN 后包含 stlink_motor.c，重复编译两个 C 文件会造成符号冲突。两版都需各自的启动汇编和链接脚本。

## 生成互动站点

在仓库根目录执行 `python3 simulation/build_site.py`。输出目录 `_site/` 须尚不存在，或在命令末尾指定另一个新目录。打开生成的 index.html 可以核对演示。站点只打包正在使用的影像和图表，源码与工程文档通过链接回到对应的 GitHub 提交。离线使用时直接打开仓库中的 [simulation/index.html](../simulation/index.html)。

[站点工作流](../.github/workflows/pages.yml)仅允许从 main 手动触发。部署前在仓库 Settings → Pages 中选择 GitHub Actions，然后在 Actions 中运行 Publish interactive demo。普通推送只运行[离线验证](../.github/workflows/verify.yml)。

## 验证记录

| 检查 | 结果 |
| --- | --- |
| 交接版 Python 服务与模拟测试 | Windows、Python 3.14，412 项通过 |
| 两版固件 | Arm GCC 15.2.1，按脚本参数直接编译和链接成功，text 分别为 8400、3548 字节 |
| 本机回环请求 | 临时端口 dry-run 收到 True False，无硬件参与 |
| 回传界面补丁（此前核对） | 两文件复原后 SHA-256 与回传件一致 |
| 历史 Qt 静态脚本 | 18/22 通过，以下四项保留原判据 |
| Qt 实际构建与板端运动 | 整理环境未找到 qmake，未重新编译 Qt 或连接台架 |

在 prototypes/can-service/qt-ui 目录运行 `python3 tests/check_stop_message.py` 可查看历史静态检查。仅调整其输入路径和报告输出位置。C9 与 C10 的旧白名单不包含后续的角度、图形、标定及唤醒消息。C21 要求旧深色主题的按钮选择器和灰色值。C22 查找 readyEnablesAllSixKeys，现有用例名为 readyEnablesAxisAndTaskButtons。现有 Qt 运行测试中也保留部分旧色值要求，实际交互尚未复验。静态脚本失败不等于现场急停失效，离线服务测试也无法证明实机急停可靠。

[返回首页](../README.md)
