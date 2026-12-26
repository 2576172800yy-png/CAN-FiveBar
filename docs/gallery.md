# 从电机轴到笔尖

[在线播放 33 秒实拍](https://2576172800yy-png.github.io/CAN-FiveBar/first-run.mp4) · [笔尖动图](../assets/images/preview.gif) · [原版 GIF](../assets/images/成品-笔尖运动.gif) · [首轮实拍](../assets/videos/成品-首轮绘图.mp4) · [完整时长录像](../assets/videos/成品-绘图全过程.mp4) · [返回首页](../README.md)

## 从上面看，哪五根杆？

[![转正后的整机俯视](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/成品-触屏与笔迹-俯视.jpg)](../assets/images/成品-触屏与笔迹-俯视.jpg)

沿屏幕上沿找两处固定轴。两轴之间的底座算一杆，两根开槽的短杆各带动一根长杆，合起来就是五杆。纸上有多道线，这张照片适合看布局。

[![五杆关节近景](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/成品-五杆机构-关节近景.jpg)](../assets/images/成品-五杆机构-关节近景.jpg)

两枚肘部螺钉连接长短杆。长杆在笔杆上端相交，笔尖在交点下方。对照[模型与引脚](../hardware/总体-控制与反馈.svg)看两侧如何配合。

## 侧面多看到了什么？

[![早期笔架](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/试验-五杆机构-早期笔架.jpg)](../assets/images/试验-五杆机构-早期笔架.jpg)

早期试验中，长笔杆穿过交点，纸上有反复试走的痕迹。照片不能确定每道痕迹对应哪一条日志。

[![成品底座与纸面](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/成品-分层底座-笔尖高度.jpg)](../assets/images/成品-分层底座-笔尖高度.jpg)

从侧面看，瓦楞板之间用瓶盖隔开，书本垫高了绘图区。纸面高度决定笔尖能否接触纸张，无法从俯视的两轴角度读出。

[![另一侧的减速电机](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/成品-减速电机-安装侧视.jpg)](../assets/images/成品-减速电机-安装侧视.jpg)

从另一侧能看到电机固定在上层板，短杆套在输出轴上。沿笔杆向下看，尖端正好落到纸面附近。

## 两束排线带回什么？

[![减速电机标识与排线](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/装配-减速电机-型号与排线.jpg)](../assets/images/装配-减速电机-型号与排线.jpg)

看机身的 GA25-370 标识与尾部排线。驱动给电机供电，编码器回传脉冲。每圈计数以程序配置为准。

[![调试器与供电](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/装配-控制板-STLink接线.jpg)](../assets/images/装配-控制板-STLink接线.jpg)

红色 ST-Link 接上方调试排针，左下是 12 V 输入，左上蓝色端子旁标有 CAN。这里展示装配位置。

[![两组白色插座](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/联调-控制板-供电与排线.jpg)](../assets/images/联调-控制板-供电与排线.jpg)

通电后两束排线接入两组插座。板上丝印沿用早期设计。按[原理图](../hardware/设计-控制板-原理图.png)左上角的电机驱动和上排中间的 CAN 电路核对，再看 [PCB 正面](../hardware/设计-PCB-正面.png)左边的 U10、U8 和 [PCB 背面](../hardware/设计-PCB-背面.png)的走线。深色实块遮住个人编号。

## 为什么界面会变？

[![B 轴正转结束](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/联调-B轴正转-板端反馈.png)](../assets/images/联调-B轴正转-板端反馈.png)

11 月 18 日，右上 B 轴为 18.9°，A 轴仍为 0.0°。界面保留一位小数，[总线计数换算](experiments.md)可保留更多位。

[![百分比速度档](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/试验-触屏标定-百分比档位.png)](../assets/images/试验-触屏标定-百分比档位.png)

11 月 21 日，姿态图已经进入中栏，左侧仍有 10%、15%、25% 三档。这一帧早于带载调速。

[![恢复后的机构姿态](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/联调-越限恢复-姿态重现.png)](../assets/images/联调-越限恢复-姿态重现.png)

11 月 22 日，B 轴从越限位置退出后，姿态图重新出现。看[故障记录](history.md)区分越限退出和后来偏移量引起的误判。

[![等待电机板](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/后期-FiveBar-等待电机板.png)](../assets/images/后期-FiveBar-等待电机板.png)

11 月 28 日，画面上已经有五杆，右上角仍提示等待电机板。仅凭这张图无法判断电机是否动作。

## 最后看纸

[![答辩材料中的三角形](https://2576172800yy-png.github.io/CAN-FiveBar/assets/images/答辩-三角形-纸面笔迹.png)](../assets/images/答辩-三角形-纸面笔迹.png)

答辩页的局部照片可见三条边。没有标尺，不能据图认定边长。对照[首轮落笔](../assets/images/成品-首轮落笔.jpg)和[四人展示现场](../assets/images/展示-四人合影-作品现场.jpg)，可分别看到落笔过程和成品摆放。
