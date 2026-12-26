# 授权范围 · Licensing scope

© 2026 高波、陈柏宇、刘训韬、段松余 · CAN-FiveBar

| 内容 / Material | 范围 / Scope | 许可 / Terms |
| --- | --- | --- |
| 团队自研代码 / Original team code | `prototypes/can-service/`、`software/` 的自研部分，含补丁、构建与测试脚本，`experiments/scripts/*.py`、`simulation/*.py`、页面中的自研程序和样式、CI 配置 / Original sources, patches, scripts, tests, page logic, styles and CI | [MIT](licenses/MIT.txt) |
| 原创文字 / Original prose | 两份 README、`docs/` 与展示页中的原创说明文字 / Original text in both READMEs, engineering notes and the interactive page | [CC BY 4.0](licenses/CC-BY-4.0.txt) |
| 图纸、影像与数据 / Drawings, media and data | `hardware/`、`assets/`、`experiments/data/` 下非代码材料及页面内嵌数据 / All hardware and media assets, non-code evidence and embedded datasets | 保留权利，另行授权 / All rights reserved. Separate permission required for reuse. |
| 第三方内容 / Third-party content | 两套固件的 CMSIS、ST 设备文件与启动汇编 / CMSIS, ST device files and startup assembly in both firmware trees | 沿用原许可 / Upstream terms below |

转载原创文字请注明四位作者、项目名、[仓库](https://github.com/2576172800yy-png/CAN-FiveBar)、[许可](https://creativecommons.org/licenses/by/4.0/)和修改情况。配图、照片、视频和实验数据不随文字一并授权。

For original text, credit the four authors and CAN-FiveBar, link to the [repository](https://github.com/2576172800yy-png/CAN-FiveBar) and [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), and indicate changes. Embedded assets are excluded from that grant.

## 第三方声明 · Third-party notices

- ARM CMSIS — [early tree](prototypes/can-service/stm32/Drivers/CMSIS/LICENSE.txt) · [FiveBar](software/stm32/Drivers/CMSIS/LICENSE.txt)
- ST STM32F4 device files — [early tree](prototypes/can-service/stm32/Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt) · [FiveBar](software/stm32/Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt)
- STMicroelectronics, 2017 — [startup template reference](https://github.com/STMicroelectronics/cmsis-device-f4/blob/8c79dcf2f1d866d139a5d66240083ae6194b6dd1/Source/Templates/gcc/startup_stm32f407xx.s) · [upstream Apache 2.0 terms](licenses/ST-CMSIS.md). Both copies of `startup_stm32f407xx.s` omit calls to SystemInit and __libc_init_array for the bare-metal builds. 两份启动汇编均调整了初始化流程，保留原版权声明。
