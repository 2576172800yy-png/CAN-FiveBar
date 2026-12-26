#!/bin/sh
# 停 v2 起的进程（心跳守护 + 服务 + 界面；不自动恢复现役栈；要恢复跑 rollback.sh）
set -u
PATH=/usr/sbin:/usr/bin:/sbin:/bin
export PATH
S=/var/run/s16ui-v2
D=/root/s16b18/ui-v2

# 心跳守护先停：它是独立进程，日志与 pid 由 heartbeat-v2.sh 自己清理。
if [ -x "$D/heartbeat-v2.sh" ]; then
    sh "$D/heartbeat-v2.sh" stop >/dev/null 2>&1 || :
fi
rm -f "$S/heartbeat.pid"

stop_one() {
    f=$1
    pat=$2
    [ -r "$f" ] || return 0
    p=$(cat "$f")
    case "$p" in ''|*[!0-9]*) return 0 ;; esac
    if [ -r "/proc/$p/cmdline" ] && tr '\000' ' ' < "/proc/$p/cmdline" | grep -F -q -- "$pat"; then
        kill "$p" 2>/dev/null
    fi
    return 0
}

stop_one "$S/qt.pid" JointMotorConsole
stop_one "$S/service.pid" canlink.ui_service
sleep 1
rm -f "$S/qt.pid" "$S/service.pid"
if timeout 1 netstat -lnt 2>/dev/null | grep -E '[.:]47800[[:space:]]' >/dev/null; then
    echo 'WARN 47800 仍在监听，可能有别的实例；用 ps 确认后再动'
    exit 2
fi
echo 'v2 已停止（现役栈没有自动恢复；要恢复跑 rollback.sh）'
