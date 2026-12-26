#!/bin/sh
# 离线替身：假装是唤醒心跳守护进程（长跑、不做任何 I/O）。
# 仅宿主验证 heartbeat-v2.sh 与 watchdog-v2.sh 的起停/守护状态机用，禁止部署到板端。
while :; do
    sleep 0.05
done