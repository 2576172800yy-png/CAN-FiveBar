#!/bin/sh
# 板端 v2 运行脚本：停现役 S16 栈 → 起 v2（服务带位置调度开关 + 新界面）
# 用法：sh /root/s16b18/ui-v2/run-v2.sh
#
# 设计前提（照现役 /root/s16b18/start-all.sh 与 watchdog.sh 的实际行为）：
#   现役栈 = start-all.sh → watchdog.sh（每 5 s 守护）→ ui_service（--live/--dry-run，端口 47800）
#            + JointMotorConsole（JOINT_BACKEND=can_service，linuxfb）
#   v2 不覆盖现役文件：本脚本只把现役 watchdog 停掉（它会连带停掉它的 service 与 UI），
#   然后从本目录起同名两个进程，端口仍用 47800。
set -u
PATH=/usr/sbin:/usr/bin:/sbin:/bin
export PATH
D=/root/s16b18/ui-v2
S=/var/run/s16ui-v2
S1=/var/run/s16ui
mkdir -p "$S" || exit 1
log() { printf '%s %s\n' "$(date '+%F %T')" "$*" >> "$D/run-v2.log"; }

port_open() { timeout 1 netstat -lnt 2>/dev/null | grep -E '[.:]47800[[:space:]]' >/dev/null; }

# 1) 停现役 watchdog（TERM 会触发它自己的 cleanup：先停 UI 再停 service）
if [ -r "$S1/watchdog.pid" ]; then
    p=$(cat "$S1/watchdog.pid")
    case "$p" in
        ''|*[!0-9]*) : ;;
        *)
            if [ -r "/proc/$p/cmdline" ] && tr '\000' ' ' < "/proc/$p/cmdline" | grep -F -q "/root/s16b18/watchdog.sh"; then
                log "stopping v1 watchdog pid=$p"
                kill "$p" 2>/dev/null
            fi
            ;;
    esac
fi

# 2) 等端口释放（最多 5 s）
i=0
while [ "$i" -lt 50 ]; do
    port_open || break
    sleep 0.1
    i=$((i + 1))
done
if port_open; then
    log 'ERROR port 47800 still busy'
    echo 'ERROR 端口 47800 还被占用，v2 没启动。先跑 stop-v2.sh，或 rollback.sh 回到现役。' >&2
    exit 3
fi

# 3) can0（与现役 start-all.sh 同参数）
timeout 1 ip link set can0 down
timeout 1 ip link set can0 type can bitrate 500000 restart-ms 100
if ! timeout 1 ip link set can0 up; then
    log 'ERROR can0 up failed'
    echo 'ERROR can0 起不来，检查接线/从站供电' >&2
    exit 4
fi

# 3.5) 唤醒心跳守护（b35-c01）：#2 唤醒版固件上电默认休眠，>200 ms 没有 107#01
# 就 all_stop()；服务帧泵的 100 ms 心跳是 0x100#00，位置任务组间还会整段静默。
# 所以 107 必须由独立进程发，且要在服务之前就位。
if [ -x "$D/heartbeat-v2.sh" ]; then
    if ! sh "$D/heartbeat-v2.sh" start; then
        log 'ERROR heartbeat start failed'
        echo 'ERROR 心跳守护没起来（看 /root/s16b18/ui-v2/v2-heartbeat.log）；板上 #2 固件会在 200 ms 后休眠，v2 不启动。' >&2
        exit 8
    fi
else
    log 'WARN heartbeat-v2.sh missing'
    echo 'WARN 没找到 heartbeat-v2.sh：板上若是 #2 唤醒版固件，服务起来后板子会休眠。' >&2
fi

# 4) 服务（v2 才带的 --enable-position-path；没有它就画不了图形）
cd "$D" || exit 5
python3 -B -m canlink.ui_service --live --port 47800 --enable-position-path >> "$D/v2-service.log" 2>&1 < /dev/null &
echo $! > "$S/service.pid"
i=0
while [ "$i" -lt 30 ]; do
    port_open && break
    sleep 0.1
    i=$((i + 1))
done
if ! port_open; then
    log 'ERROR service did not listen'
    echo 'ERROR 服务 3 秒内没监听 47800，看 /root/s16b18/ui-v2/v2-service.log' >&2
    exit 6
fi

# 5) 界面
JOINT_BACKEND=can_service "$D/JointMotorConsole" -platform linuxfb >> "$D/v2-ui.log" 2>&1 < /dev/null &
echo $! > "$S/qt.pid"
sleep 1
if ! kill -0 "$(cat "$S/qt.pid")" 2>/dev/null; then
    log 'ERROR UI exited'
    echo 'ERROR 界面进程退出了，看 /root/s16b18/ui-v2/v2-ui.log' >&2
    exit 7
fi

log 'v2 started'
echo 'OK v2 已启动：心跳 107#01@50ms + 服务 47800（--enable-position-path）+ 界面 linuxfb'
echo '回退到现役：sh /root/s16b18/ui-v2/rollback.sh'
echo '注意：心跳守护已起（heartbeat-v2.sh status 可查）；watchdog-v2.sh 需另行 start 才有自动拉起。'
