#!/bin/sh
# S16 v2 看门狗：独立看护 ui_service、JointMotorConsole 与唤醒心跳，异常退出自动拉起。
#
# 用法（板端：/root/s16b18/ui-v2/watchdog-v2.sh）：
#   sh watchdog-v2.sh start    后台启动看门狗（已有一个实例时拒绝并记日志、退出码 3）
#   sh watchdog-v2.sh run      前台运行看门狗主循环（调试用；start 内部就用它）
#   sh watchdog-v2.sh stop     停掉看门狗自身（不碰服务与界面）
#   sh watchdog-v2.sh pause    暂停拉起（touch 暂停文件；服务/界面可被人工停）
#   sh watchdog-v2.sh resume   恢复看护（删暂停文件）
#   sh watchdog-v2.sh status   打印当前状态
#
# 设计约束（b33-c03）：
#   - 只起停进程，不配 can0、不发任何 CAN 帧；can0 仍由 run-v2.sh 负责。
#   - 进程身份 = pid 文件 + /proc/<pid>/cmdline 里的命令行标志，pid 被复用不会误判。
#   - 不在 → 最迟 3 s 内拉起（主循环 sleep 2）；连续秒退退避 5/10/20/30/30 s；
#     连续存活 ≥60 s 后退避计数清零。
#   - 暂停文件存在时只监视、不拉起（人工停止/回退期间不会被自动拉起）。
#   - 自身单实例（pid 文件 + cmdline 确认）；支持 sh 语法（dash/BusyBox ash 兼容）。
#   - 日志 /root/s16b18/ui-v2/v2-watchdog.log；>1 MB 截断保留后 500 KB。
#
# b35-c01 增量（第三目标 heartbeat）：
#   - 心跳守护是独立进程（b36-c01 起默认 = 同目录 heartbeat-send.py，50 ms 发 107#01；
#     b35-c07 之前是 python3 -B -m canlink heartbeat），
#     看门狗只负责「不在就拉起、kill 后 8 s 内回来」，不替它发帧、不配 can0。
#   - 日志 target=heartbeat；身份 = /var/run/s16ui-v2/heartbeat.pid + cmdline 特征串。
#   - 独立起停/三态仍由 heartbeat-v2.sh 负责；本脚本不接管它的 stop/status。
#   - b36-c01：HB_MARK/HB_CMD 默认值从旧实现改为 heartbeat-send.py（授权 §七 D12），
#     否则心跳退出后会被旧实现拉回、b35-c07 的加固静默失效；只改这两个默认值。
#
# 本脚本未在板上运行过：离线替身验证见 evidence/watchdog-v2-20261121-001/。
set -u
PATH=/usr/sbin:/usr/bin:/sbin:/bin
export PATH

V2=${S16_WD_DIR:-/root/s16b18/ui-v2}
RUN=${S16_WD_RUN:-/var/run/s16ui-v2}
LOG=${S16_WD_LOG:-$V2/v2-watchdog.log}
PAUSE=${S16_WD_PAUSE:-$RUN/watchdog.pause}
SELF_PIDFILE=${S16_WD_PID:-$RUN/watchdog.pid}

SVC_PIDFILE=${S16_WD_SERVICE_PID:-$RUN/service.pid}
UI_PIDFILE=${S16_WD_UI_PID:-$RUN/qt.pid}
SVC_MARK=${S16_WD_SERVICE_MARK:-canlink.ui_service}
UI_MARK=${S16_WD_UI_MARK:-JointMotorConsole}
SVC_CMD=${S16_WD_SERVICE_CMD:-python3 -B -m canlink.ui_service --live --port 47800 --enable-position-path}
UI_CMD=${S16_WD_UI_CMD:-./JointMotorConsole -platform linuxfb}
UI_EXPORT=${S16_WD_UI_EXPORT:-JOINT_BACKEND=can_service}
SVC_LOG=${S16_WD_SERVICE_LOG:-$V2/v2-service.log}
UI_LOG=${S16_WD_UI_LOG:-$V2/v2-ui.log}

HB_PIDFILE=${S16_WD_HEARTBEAT_PID:-$RUN/heartbeat.pid}
HB_MARK=${S16_WD_HEARTBEAT_MARK:-heartbeat-send.py}
HB_CMD=${S16_WD_HEARTBEAT_CMD:-python3 -B $V2/heartbeat-send.py --interface can0 --period-ms 50 --mark heartbeat-send.py --cansend cansend}
HB_LOG=${S16_WD_HEARTBEAT_LOG:-$V2/v2-heartbeat.log}

# b36-c05：服务侧休眠/唤醒的 hold 文件。服务进入 SLEEPING 前先写它再停心跳，
# 看门狗见到它就跳过「心跳拉起」（服务/界面守护照常）；服务唤醒时删它，下一轮恢复拉起。
HOLD=${S16_WD_SLEEP_HOLD:-$RUN/sleep.hold}

LOOP_SLEEP=${S16_WD_SLEEP:-2}
HEALTHY_SECS=${S16_WD_HEALTHY:-60}
SELF_MARK=watchdog-v2.sh

# 自路径：以 `sh watchdog-v2.sh start` 调用时 $0 不含目录，重新拉起自己必须用绝对路径
# （b33 板端实测：`"$0" run` 在 $0 无路径时找不到脚本，start 报 failed to start）
case "$0" in
    */*) SELF_PATH=$0 ;;
    *) SELF_PATH=$V2/watchdog-v2.sh ;;
esac

log_event() {
    # log_event <event> <target> <pid> <backoff> [reason]
    reason=${5:-}
    mkdir -p "$RUN" 2>/dev/null
    if [ -n "$reason" ]; then
        printf '%s event=%s target=%s pid=%s backoff=%s reason=%s\n' \
            "$(date '+%F %T')" "$1" "$2" "${3:-0}" "${4:-0}" "$reason" >> "$LOG" 2>/dev/null
    else
        printf '%s event=%s target=%s pid=%s backoff=%s\n' \
            "$(date '+%F %T')" "$1" "$2" "${3:-0}" "${4:-0}" >> "$LOG" 2>/dev/null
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
    case "$p" in ''|*[!0-9]*) return 0 ;; esac
    [ -r "/proc/$p/cmdline" ] || return 0
    cmd=$(tr '\000' ' ' < "/proc/$p/cmdline" 2>/dev/null)
    case "$cmd" in *"$mark"*) printf '%s\n' "$p" ;; esac
}

alive_self() {
    f=$1
    p=$(read_pid "$f")
    case "$p" in
        ''|*[!0-9]*) return 0 ;;
        "$$") return 0 ;;
    esac
    [ -r "/proc/$p/cmdline" ] || return 0
    cmd=$(tr '\000' ' ' < "/proc/$p/cmdline" 2>/dev/null)
    case "$cmd" in *"$SELF_MARK"*) printf '%s\n' "$p" ;; esac
}

start_service() {
    ( cd "$V2" 2>/dev/null || exit 1
      exec sh -c "exec $SVC_CMD" >> "$SVC_LOG" 2>&1 < /dev/null ) &
    pid=$!
    printf '%s\n' "$pid" > "$SVC_PIDFILE"
    printf '%s\n' "$pid"
}

start_ui() {
    ( cd "$V2" 2>/dev/null || exit 1
      export "$UI_EXPORT" 2>/dev/null || :
      exec sh -c "exec $UI_CMD" >> "$UI_LOG" 2>&1 < /dev/null ) &
    pid=$!
    printf '%s\n' "$pid" > "$UI_PIDFILE"
    printf '%s\n' "$pid"
}

start_heartbeat() {
    ( cd "$V2" 2>/dev/null || exit 1
      exec sh -c "exec $HB_CMD" >> "$HB_LOG" 2>&1 < /dev/null ) &
    pid=$!
    printf '%s\n' "$pid" > "$HB_PIDFILE"
    printf '%s\n' "$pid"
}

backoff_for() {
    case "$1" in
        2) echo 10 ;;
        3) echo 20 ;;
        4) echo 30 ;;
        5) echo 30 ;;
        *) echo 5 ;;
    esac
}

run_loop() {
    mkdir -p "$RUN" || { echo "watchdog: cannot create $RUN" >&2; exit 1; }
    other=$(alive_self "$SELF_PIDFILE")
    if [ -n "$other" ]; then
        log_event exit watchdog "$other" 0 already-running
        echo "watchdog: already running pid=$other" >&2
        exit 3
    fi
    printf '%s\n' "$$" > "$SELF_PIDFILE"
    trap 'log_event exit watchdog "$$" 0 signal; rm -f "$SELF_PIDFILE"; exit 0' TERM INT
    log_event start watchdog "$$" 0

    svc_fail=0; svc_delay=0; svc_next=0; svc_started=0; svc_seen=0; svc_lastpid=0; svc_observed=0
    ui_fail=0;  ui_delay=0;  ui_next=0;  ui_started=0;  ui_seen=0;  ui_lastpid=0;  ui_observed=0
    hb_fail=0;  hb_delay=0;  hb_next=0;  hb_started=0;  hb_seen=0;  hb_lastpid=0;  hb_observed=0
    hb_hold=0
    paused=0

    while :; do
        if [ -f "$PAUSE" ]; then
            if [ "$paused" -eq 0 ]; then
                paused=1
                log_event pause all "$$" 0 stop-file
            fi
            sleep "$LOOP_SLEEP"
            continue
        fi
        if [ "$paused" -eq 1 ]; then
            paused=0
            svc_fail=0; svc_delay=0; svc_next=0; svc_observed=1
            ui_fail=0;  ui_delay=0;  ui_next=0;  ui_observed=1
            hb_fail=0;  hb_delay=0;  hb_next=0;  hb_observed=1
            log_event resume all "$$" 0
        fi

        now=$(date +%s)

        # ---- 服务 ----
        sp=$(alive_pid "$SVC_PIDFILE" "$SVC_MARK")
        if [ -n "$sp" ]; then
            svc_observed=1
            if [ "$svc_fail" -gt 0 ] && [ "$svc_started" -gt 0 ] &&
               [ $((now - svc_started)) -ge "$HEALTHY_SECS" ]; then
                svc_fail=0; svc_delay=0; svc_next=0
                log_event clear service "$sp" 0 healthy
            fi
        elif [ "$svc_next" -le "$now" ]; then
            if [ "$svc_started" -gt 0 ]; then
                # 从未在主循环里被看到 ⇒ 启动后立刻退出（秒退）⇒ 退避；
                # 曾被看到 ⇒ 视为普通退出（人工 kill / 运行一段后崩溃）⇒ 立即拉起。
                if [ "$svc_observed" -eq 0 ]; then
                    svc_fail=$((svc_fail + 1))
                    [ "$svc_fail" -gt 5 ] && svc_fail=5
                    svc_delay=$(backoff_for "$svc_fail")
                    svc_next=$((now + svc_delay))
                    log_event exit service "$svc_lastpid" "$svc_delay" crash
                else
                    svc_fail=0; svc_delay=0; svc_next=0
                    log_event exit service "$svc_lastpid" 0 stopped
                fi
                [ -n "$svc_lastpid" ] && wait "$svc_lastpid" 2>/dev/null
                svc_started=0; svc_observed=0
            fi
            if [ "$svc_next" -le "$now" ]; then
                svc_pid=$(start_service)
                [ -n "$svc_pid" ] || svc_pid=0
                svc_started=$now; svc_lastpid=$svc_pid; svc_observed=0
                if [ "$svc_seen" -eq 1 ]; then
                    log_event restart service "$svc_pid" "$svc_delay"
                else
                    log_event start service "$svc_pid" 0
                fi
                svc_seen=1; svc_delay=0
            fi
        fi

        # ---- 界面 ----
        up=$(alive_pid "$UI_PIDFILE" "$UI_MARK")
        if [ -n "$up" ]; then
            ui_observed=1
            if [ "$ui_fail" -gt 0 ] && [ "$ui_started" -gt 0 ] &&
               [ $((now - ui_started)) -ge "$HEALTHY_SECS" ]; then
                ui_fail=0; ui_delay=0; ui_next=0
                log_event clear ui "$up" 0 healthy
            fi
        elif [ "$ui_next" -le "$now" ]; then
            if [ "$ui_started" -gt 0 ]; then
                if [ "$ui_observed" -eq 0 ]; then
                    ui_fail=$((ui_fail + 1))
                    [ "$ui_fail" -gt 5 ] && ui_fail=5
                    ui_delay=$(backoff_for "$ui_fail")
                    ui_next=$((now + ui_delay))
                    log_event exit ui "$ui_lastpid" "$ui_delay" crash
                else
                    ui_fail=0; ui_delay=0; ui_next=0
                    log_event exit ui "$ui_lastpid" 0 stopped
                fi
                [ -n "$ui_lastpid" ] && wait "$ui_lastpid" 2>/dev/null
                ui_started=0; ui_observed=0
            fi
            if [ "$ui_next" -le "$now" ]; then
                ui_pid=$(start_ui)
                [ -n "$ui_pid" ] || ui_pid=0
                ui_started=$now; ui_lastpid=$ui_pid; ui_observed=0
                if [ "$ui_seen" -eq 1 ]; then
                    log_event restart ui "$ui_pid" "$ui_delay"
                else
                    log_event start ui "$ui_pid" 0
                fi
                ui_seen=1; ui_delay=0
            fi
        fi

        # ---- 唤醒心跳（107#01；独立于服务帧泵）----
        # b36-c05：hold 存在 = 服务侧主动休眠中，跳过心跳拉起（只跳心跳，服务/界面照常守护）。
        # hold 删除后 hb_next 仍是旧值（未被推迟），下一轮循环（≤2 s）立即恢复拉起。
        if [ -f "$HOLD" ]; then
            if [ "$hb_hold" -eq 0 ]; then
                hb_hold=1
                printf '%s watchdog: sleep-hold, heartbeat skipped\n' "$(date '+%F %T')" >> "$LOG" 2>/dev/null
            fi
        else
            hb_hold=0
        fi
        hp=$(alive_pid "$HB_PIDFILE" "$HB_MARK")
        if [ -n "$hp" ]; then
            hb_observed=1
            if [ "$hb_fail" -gt 0 ] && [ "$hb_started" -gt 0 ] &&
               [ $((now - hb_started)) -ge "$HEALTHY_SECS" ]; then
                hb_fail=0; hb_delay=0; hb_next=0
                log_event clear heartbeat "$hp" 0 healthy
            fi
        elif [ -f "$HOLD" ]; then
            # 休眠 hold：心跳不在也不拉起（服务侧正在让它保持静默）。
            :
        elif [ "$hb_next" -le "$now" ]; then
            if [ "$hb_started" -gt 0 ]; then
                if [ "$hb_observed" -eq 0 ]; then
                    hb_fail=$((hb_fail + 1))
                    [ "$hb_fail" -gt 5 ] && hb_fail=5
                    hb_delay=$(backoff_for "$hb_fail")
                    hb_next=$((now + hb_delay))
                    log_event exit heartbeat "$hb_lastpid" "$hb_delay" crash
                else
                    hb_fail=0; hb_delay=0; hb_next=0
                    log_event exit heartbeat "$hb_lastpid" 0 stopped
                fi
                [ -n "$hb_lastpid" ] && wait "$hb_lastpid" 2>/dev/null
                hb_started=0; hb_observed=0
            fi
            if [ "$hb_next" -le "$now" ]; then
                hb_pid=$(start_heartbeat)
                [ -n "$hb_pid" ] || hb_pid=0
                hb_started=$now; hb_lastpid=$hb_pid; hb_observed=0
                if [ "$hb_seen" -eq 1 ]; then
                    log_event restart heartbeat "$hb_pid" "$hb_delay"
                else
                    log_event start heartbeat "$hb_pid" 0
                fi
                hb_seen=1; hb_delay=0
            fi
        fi

        sleep "$LOOP_SLEEP"
    done
}

status() {
    sp=$(alive_pid "$SVC_PIDFILE" "$SVC_MARK")
    up=$(alive_pid "$UI_PIDFILE" "$UI_MARK")
    wp=$(alive_self "$SELF_PIDFILE")
    hp=$(alive_pid "$HB_PIDFILE" "$HB_MARK")
    if [ -f "$PAUSE" ]; then paused=yes; else paused=no; fi
    printf 'watchdog=%s pause=%s service=%s ui=%s heartbeat=%s run=%s log=%s\n' \
        "${wp:-no}" "$paused" "${sp:-no}" "${up:-no}" "${hp:-no}" "$RUN" "$LOG"
}

stop_self() {
    p=$(alive_self "$SELF_PIDFILE")
    if [ -z "$p" ]; then
        rm -f "$SELF_PIDFILE"
        echo 'watchdog: not running'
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
        log_event exit watchdog "$p" 0 forced
    fi
    rm -f "$SELF_PIDFILE"
    echo "watchdog: stopped pid=$p"
}

start_self() {
    mkdir -p "$RUN" || exit 1
    other=$(alive_self "$SELF_PIDFILE")
    if [ -n "$other" ]; then
        log_event exit watchdog "$other" 0 already-running
        echo "watchdog: already running pid=$other" >&2
        exit 3
    fi
    sh "$SELF_PATH" run < /dev/null >> "$LOG" 2>&1 &
    i=0
    while [ "$i" -lt 30 ]; do
        [ -s "$SELF_PIDFILE" ] && break
        sleep 0.1
        i=$((i + 1))
    done
    if [ -s "$SELF_PIDFILE" ]; then
        echo "watchdog: started pid=$(cat "$SELF_PIDFILE")"
        exit 0
    fi
    echo 'watchdog: failed to start' >&2
    exit 1
}

pause_self() {
    mkdir -p "$RUN" || exit 1
    : > "$PAUSE"
    echo "watchdog: paused ($PAUSE)"
}

resume_self() {
    rm -f "$PAUSE"
    echo 'watchdog: resumed'
}

case "${1:-}" in
    start) start_self ;;
    run) run_loop ;;
    stop) stop_self ;;
    pause) pause_self ;;
    resume) resume_self ;;
    status) status ;;
    *)
        echo 'usage: watchdog-v2.sh start|run|stop|pause|resume|status' >&2
        exit 2
        ;;
esac