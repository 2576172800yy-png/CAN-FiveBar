#!/bin/sh
# 离线替身：模拟 v2 服务进程。仅用于 watchdog-v2.sh 的宿主验证，禁止部署。
# 命令行里含 fake-service.sh，看门狗据此确认身份（对应板上 canlink.ui_service）。
while :; do
    sleep 1
done