#!/bin/sh
# S16 v2 唤醒心跳守护：独立发送 0x107#01，不碰服务帧泵、不配 can0、不发任何其它帧。
#
# 用法（板端：/root/s16b18/ui-v2/heartbeat-v2.sh）：
#   sh heartbeat-v2.sh start    后台启动心跳（已有一个实例时拒绝并记日志，退出码 3）
#   sh heartbeat-v2.sh stop     停掉心跳（只发过 107 的这一个人进程）
#   sh heartbeat-v2.sh status   打印状态；运行中退出码 0，未运行退出码 1
#   sh heartbeat-v2.sh run      前台运行（调试用；start 内部就用它）
#
# 为什么必须有它（b33-c01 / C-111）：
#   板上切到 #2 唤醒版固件后，超过 200 ms 没有 0x107#01 就会休眠并 all_stop()。
#   现役服务 100 ms 心跳是 0x100#00（广播停/刹），不是 0x107；位置任务组间静默
#   历史实测可达 1.311 s。所以 107 必须由独立进程按 50 ms 发，不能挂在服务帧泵上。
#
# 设计约束（b35-c01）：
#   - 只发 0x107#01；不打开别的命令、不自动停电机、不代替安全措施。
#   - 周期默认 50 ms（板端 Python 3.5 与 busybox ash 兼容），合法范围 1..199 ms；
#     固件门限是 >200 ms 休眠，这里留 4 倍余量给调度抖动。
#   - 进程身份 = pid 文件 + /proc/<pid>/cmdline 特征串，pid 被复用不会误判。
#   - 日志 /root/s16b18/ui-v2/v2-heartbeat.log，每行含事件与周期；>1 MB 截断保留后 500 KB。
#   - 单实例：/var/run/s16ui-v2/heartbeat.pid；重复 start 退出码 3 并记 already-running。
#
# b35-c07 增量（抗抖动）：
#   - 发帧主体改为同目录 heartbeat-send.py：它自己起 cansend 发 107#01，周期用单调钟校正。
#   - 单次/短时发送失败只记数并继续；连续失败 >=30 帧或首败后 >=1.5 s 才退出交给看门狗。
#   - 一次发送超过 100 ms 就 kill 并记失败，避免 cansend 卡死拖住心跳。
#   - 启动前置检查 /sys/class/net/can0（不存在/down 直接失败），不让 start 拿到假成功。
#     旧实现直接跑 canlink heartbeat（SocketCAN），一次异常就退出；失败根因见
#     evidence/flash-backup-20261121-001/board-recovery.txt（reason=crash ×3，backoff 5/10/20）。
#   - 周期与日志格式不变；b36-c06 起 --mark 与看门狗（watchdog-v2.sh 的
#     HB_MARK=heartbeat-send.py）对齐成同一个字符串，看门狗拉起的心跳
#     `status` 认得出来、`stop` 停得掉；此前两边口径不同（这里 canlink
#     heartbeat、看门狗 heartbeat-send.py），stop 会报 not running 却留下进程。
#
# 板上验证：b35-c07 上板 + 失败注入，见 evidence/heartbeat-harden-20261121-001/。
# 离线验证：test-heartbeat-v2.sh（宿主 dash + Python 3，失败计数/阈值/节奏）。
set -u
PATH=${S16_HB_PATH:-/usr/sbin:/usr/bin:/sbin:/bin}
export PATH

V2=${S16_HB_DIR:-/root/s16b18/ui-v2}
RUN=${S16_HB_RUN:-/var/run/s16ui-v2}
LOG=${S16_HB_LOG:-$V2/v2-heartbeat.log}
PIDFILE=${S16_HB_PID:-$RUN/heartbeat.pid}
PERIOD_MS=${S16_HB_PERIOD_MS:-50}
INTERFACE=${S16_HB_INTERFACE:-can0}
PY=${S16_HB_PY:-python3}
# b36-c06：与 watchdog-v2.sh 的 HB_MARK 对齐成 heartbeat-send.py。这个字符串
# 同时出现在 --mark 参数和脚本路径里，所以本脚本拉起的心跳与看门狗拉起的心跳
# 用同一口径都能被 status/stop 认出；--mark 只用于进程自检与日志，不改变发送内容。
MARK=${S16_HB_MARK:-heartbeat-send.py}
SENDER=${S16_HB_SENDER:-$V2/heartbeat-send.py}
CANSEND=${S16_HB_CANSEND:-cansend}

# 周期先校验：非法值绝不带着发帧（107 周期 >=200 ms 等于让板子睡着）。
case "$PERIOD_MS" in
    ''|*[!0-9]*) echo "heartbeat: invalid period_ms=$PERIOD_MS" >&2; exit 2 ;;
esac
if [ "$PERIOD_MS" -lt 1 ] || [ "$PERIOD_MS" -gt 199 ]; then
    echo "heartbeat: period_ms must be 1..199 (firmware sleeps after 200 ms)" >&2
    exit 2
fi

# 替身测试可整条覆盖命令；默认就是板端真实通道（heartbeat-send.py 起 cansend 发 107#01）。
if [ -n "${S16_HB_CMD:-}" ]; then
    CMD=$S16_HB_CMD
else
    CMD="$PY -B '$SENDER' --interface $INTERFACE --period-ms $PERIOD_MS --mark '$MARK' --cansend '$CANSEND' --log '$LOG'"
fi

# 以 `sh heartbeat-v2.sh start` 调用时 $0 不含目录，重新拉起自己必须用绝对路径。
case "$0" in
    */*) SELF_PATH=$0 ;;
    *) SELF_PATH=$V2/heartbeat-v2.sh ;;
esac

log_event() {
    # log_event <event> [reason]
    mkdir -p "$RUN" 2>/dev/null
    if [ -n "${2:-}" ]; then
        printf '%s event=%s target=heartbeat pid=%s period_ms=%s reason=%s\n' \
            "$(date '+%F %T')" "$1" "${3:-0}" "$PERIOD_MS" "$2" >> "$LOG" 2>/dev/null
    else
        printf '%s event=%s target=heartbeat pid=%s period_ms=%s\n' \
            "$(date '+%F %T')" "$1" "${3:-0}" "$PERIOD_MS" >> "$LOG" 2>/dev/null
    fi
    rotate_log
}

rotate_log() {
    [ -f "$LOG" ] || return 0
    size=$(wc -c < "$LOG" 2>/dev/null | tr -d ' \t\r\n')
    case "$size" in ''|*[!0-9]*) return 0 ;; esac
    if [ "$size" -gt 1048576 ]; then
        tail -c 512000 "$LOG" > "$LOG.tmp.$$" 2>/dev/null && mv "$LOG.tmp.$$" "$LOG"
    fi
}

read_pid() {
    [ -r "$1" ] || return 0
    head -n 1 "$1" 2>/dev/null | tr -d ' \t\r\n'
}

# 存活且身份匹配时输出 pid，否则输出空行。
alive_pid() {
    f=$1
    mark=$2
    p=$(read_pid "$f")
    case "$p" in ''|*[!0-9]*) return 1 ;; esac
    [ -r "/proc/$p/cmdline" ] || return 1
    # 僵尸进程（已退出、还未被回收）的 cmdline 仍可读，绝不能当成「心跳在跑」。
    st=$(awk '{print $3}' "/proc/$p/stat" 2>/dev/null)
    case "$st" in Z|z) return 1 ;; esac
    cmd=$(tr '\000' ' ' < "/proc/$p/cmdline" 2>/dev/null)
    case "$cmd" in *"$mark"*) printf '%s\n' "$p"; return 0 ;; esac
    return 1
}

spawn_heartbeat() {
    ( cd "$V2" 2>/dev/null || cd / || exit 1
      exec sh -c "exec $CMD" >> "$LOG" 2>&1 < /dev/null ) &
    printf '%s\n' "$!"
}

start_self() {
    mkdir -p "$RUN" || exit 1
    other=$(alive_pid "$PIDFILE" "$MARK")
    if [ -n "$other" ]; then
        log_event exit already-running "$other"
        echo "heartbeat: already running pid=$other" >&2
        exit 3
    fi
    pid=$(spawn_heartbeat)
    case "$pid" in ''|*[!0-9]*) pid=0 ;; esac
    printf '%s\n' "$pid" > "$PIDFILE"
    i=0
    while [ "$i" -lt 30 ]; do
        if alive_pid "$PIDFILE" "$MARK" >/dev/null 2>&1; then
            # 启动即崩（can0 未起、canlink 不在目录、Python 版本不兼容）时，cmdline
            # 在进程死前的一瞬仍匹配特征串。留 1.0 s 暴露窗口再宣告成功，避免假 RUNNING。
            sleep 1
            if alive_pid "$PIDFILE" "$MARK" >/dev/null 2>&1; then
                log_event start "" "$pid"
                echo "heartbeat: started pid=$pid period=${PERIOD_MS}ms"
                exit 0
            fi
            break
        fi
        sleep 0.1
        i=$((i + 1))
    done
    # 3 s 内没看到进程：多半是 can0 没起、canlink 不在目录或 python 语法不兼容。
    # 清掉 pid 文件，别留一个「看起来在跑」的假状态。
    rm -f "$PIDFILE"
    log_event exit start-failed "$pid"
    echo "heartbeat: failed to start (see $LOG)" >&2
    exit 1
}

stop_self() {
    p=$(alive_pid "$PIDFILE" "$MARK")
    if [ -z "$p" ]; then
        rm -f "$PIDFILE"
        echo 'heartbeat: not running'
        exit 0
    fi
    kill "$p" 2>/dev/null
    i=0
    while [ "$i" -lt 60 ]; do
        [ -r "/proc/$p/cmdline" ] || break
        sleep 0.1
        i=$((i + 1))
    done
    if [ -r "/proc/$p/cmdline" ]; then
        kill -9 "$p" 2>/dev/null
        log_event exit forced "$p"
    fi
    rm -f "$PIDFILE"
    log_event stop "" "$p"
    echo "heartbeat: stopped pid=$p"
}

status_self() {
    p=$(alive_pid "$PIDFILE" "$MARK")
    if [ -n "$p" ]; then
        printf 'heartbeat=%s period_ms=%s pid=%s log=%s\n' \
            "$p" "$PERIOD_MS" "$PIDFILE" "$LOG"
        exit 0
    fi
    printf 'heartbeat=no period_ms=%s pid=%s log=%s\n' \
        "$PERIOD_MS" "$PIDFILE" "$LOG"
    exit 1
}

run_self() {
    mkdir -p "$RUN" || exit 1
    other=$(alive_pid "$PIDFILE" "$MARK")
    if [ -n "$other" ]; then
        echo "heartbeat: already running pid=$other" >&2
        exit 3
    fi
    printf '%s\n' "$$" > "$PIDFILE"
    trap 'rm -f "$PIDFILE"; log_event exit signal "$$"; exit 0' TERM INT
    log_event start "" "$$"
    exec sh -c "exec $CMD"
}

case "${1:-}" in
    start) start_self ;;
    run) run_self ;;
    stop) stop_self ;;
    status) status_self ;;
    *)
        echo 'usage: heartbeat-v2.sh start|run|stop|status' >&2
        exit 2
        ;;
esac