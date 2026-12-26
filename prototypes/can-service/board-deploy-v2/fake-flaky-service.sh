#!/bin/sh
# 离线替身：模拟「连续秒退」的服务进程。仅用于 watchdog-v2.sh 的宿主验证，禁止部署。
# 前 5 次启动立即退出（每次把计数加 1），第 6 次开始长驻，用来验证
# 5/10/20/30/30 退避、以及「第 6 次成功存活 ≥60 s 后退避计数清零」。
COUNT=${FAKE_COUNT:-/tmp/s16-wd-flaky.count}
n=0
[ -r "$COUNT" ] && n=$(cat "$COUNT")
n=$((n + 1))
printf '%s\n' "$n" > "$COUNT"
if [ "$n" -le 5 ]; then
    exit 1
fi
while :; do
    sleep 1
done