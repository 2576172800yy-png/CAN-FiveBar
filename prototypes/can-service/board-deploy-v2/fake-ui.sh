#!/bin/sh
# 离线替身：模拟 v2 界面进程。仅用于 watchdog-v2.sh 的宿主验证，禁止部署。
# 命令行里含 fake-ui.sh，看门狗据此确认身份（对应板上 JointMotorConsole）。
while :; do
    sleep 1
done