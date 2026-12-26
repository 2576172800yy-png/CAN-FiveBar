#!/bin/sh
# 看门狗离线场景验证（宿主，dash；不接板）。仅显示与断言，不改板端。
# 用法：dash test-watchdog-v2.sh 2>&1 | tee scenarios-raw.txt
set -u
B=$(cd "$(dirname "$0")" && pwd)
WD="$B/watchdog-v2.sh"
TROOT=${TMPDIR:-/tmp}/s16-wd-scenes
PASS=0
FAIL=0
CUR_T=
S16_WD_DIR=
S16_WD_RUN=
S16_WD_LOG=

say() { printf '%s\n' "$*"; }
ok() { PASS=$((PASS + 1)); printf 'CHECK %s: PASS%s\n' "$1" "${2:+ ($2)}"; }
bad() { FAIL=$((FAIL + 1)); printf 'CHECK %s: FAIL%s\n' "$1" "${2:+ ($2)}"; }

count_events() {
    # count_events <event> <target>
    grep -c "event=$1 target=$2 " "$S16_WD_LOG" 2>/dev/null || true
}

wait_log() {
    # wait_log <fixed text> <ticks of 0.2s>
    i=0
    while [ "$i" -lt "$2" ]; do
        grep -F -q -- "$1" "$S16_WD_LOG" 2>/dev/null && return 0
        sleep 0.2
        i=$((i + 1))
    done
    return 1
}

pid_alive() {
    # pid_alive <pidfile> <marker>
    [ -r "$1" ] || return 1
    p=$(head -n 1 "$1" 2>/dev/null | tr -d ' \r\n')
    case "$p" in ''|*[!0-9]*) return 1 ;; esac
    [ -r "/proc/$p/cmdline" ] || return 1
    c=$(tr '\000' ' ' < "/proc/$p/cmdline" 2>/dev/null)
    case "$c" in *"$2"*) return 0 ;; esac
    return 1
}

wait_alive() {
    # wait_alive <pidfile> <marker> <ticks of 0.1s>
    i=0
    while [ "$i" -lt "$3" ]; do
        pid_alive "$1" "$2" && return 0
        sleep 0.1
        i=$((i + 1))
    done
    return 1
}

setup_env() {
    # setup_env <name> <service_cmd> <ui_cmd> <service_mark> <ui_mark>
    CUR_T=$TROOT/$1
    rm -rf "$CUR_T"
    mkdir -p "$CUR_T/v2" "$CUR_T/run" || exit 1
    export S16_WD_DIR="$CUR_T/v2"
    export S16_WD_RUN="$CUR_T/run"
    export S16_WD_LOG="$CUR_T/v2/v2-watchdog.log"
    export S16_WD_SERVICE_CMD="$2"
    export S16_WD_UI_CMD="$3"
    export S16_WD_SERVICE_MARK="$4"
    export S16_WD_UI_MARK="$5"
    export S16_WD_UI_EXPORT=STUB=1
    export FAKE_COUNT="$CUR_T/flaky.count"
    # b35-c01：第三目标 heartbeat（替身进程，长跑）
    export S16_WD_HEARTBEAT_CMD="dash \"$B/fake-heartbeat.sh\""
    export S16_WD_HEARTBEAT_MARK=fake-heartbeat.sh
    export S16_WD_HEARTBEAT_PID="$CUR_T/run/heartbeat.pid"
    export S16_WD_HEARTBEAT_LOG="$CUR_T/v2/v2-heartbeat.log"
    rm -f "$CUR_T/flaky.count"
}

stop_wd() {
    dash "$WD" stop >/dev/null 2>&1 || true
}

kill_leftovers() {
    for f in "$S16_WD_RUN/service.pid" "$S16_WD_RUN/qt.pid" "$S16_WD_RUN/heartbeat.pid"; do
        [ -r "$f" ] || continue
        p=$(head -n 1 "$f" 2>/dev/null | tr -d ' \r\n')
        case "$p" in ''|*[!0-9]*) : ;; *) kill "$p" 2>/dev/null || : ;; esac
        rm -f "$f"
    done
    sleep 1
}

cleanup() {
    [ -n "$S16_WD_RUN" ] && stop_wd
    [ -n "$S16_WD_RUN" ] && kill_leftovers
}
trap 'cleanup' EXIT INT TERM

start_wd() {
    dash "$WD" start >/dev/null 2>&1
    wait_alive "$S16_WD_RUN/watchdog.pid" watchdog-v2.sh 30
}

print_log() {
    say '--- v2-watchdog.log（最多 60 行）---'
    head -n 60 "$S16_WD_LOG" 2>/dev/null || say '(missing)'
    say '--- end log ---'
}

print_log_tail() {
    say '--- v2-watchdog.log（末尾 8 行）---'
    tail -n 8 "$S16_WD_LOG" 2>/dev/null || say '(missing)'
    say '--- end log ---'
}

wait_restart_since_mark() {
    # wait_restart_since_mark <target> <marker text> <ticks>
    i=0
    while [ "$i" -lt "$3" ]; do
        [ "$(count_events restart "$1")" -gt "$2" ] && return 0
        sleep 0.1
        i=$((i + 1))
    done
    return 1
}

# ================= 场景 1：kill 假服务 =================
say ''
say '=== 场景 1：kill 掉假服务 -> 3 秒内拉起 ==='
mkdir -p "$TROOT"
setup_env scene1 "dash \"$B/fake-service.sh\"" "dash \"$B/fake-ui.sh\"" fake-service.sh fake-ui.sh
say "命令：dash $WD start"
start_wd || { bad scene1_start; print_log; }
pid_alive "$S16_WD_RUN/service.pid" fake-service.sh && ok scene1_service_up
say '等待 5 s（让进程进入稳定期）后 kill 服务'
sleep 5
old=$(head -n 1 "$S16_WD_RUN/service.pid" 2>/dev/null | tr -d ' \r\n')
before=$(count_events restart service)
t0=$(date +%s)
kill "$old" 2>/dev/null
if wait_restart_since_mark service "$before" 50 && pid_alive "$S16_WD_RUN/service.pid" fake-service.sh; then
    t1=$(date +%s)
    el=$((t1 - t0))
    new=$(head -n 1 "$S16_WD_RUN/service.pid" | tr -d ' \r\n')
    if [ "$el" -le 3 ]; then ok scene1_restart_within_3s "${el}s"; else bad scene1_restart_within_3s "${el}s"; fi
    if [ "$new" != "$old" ]; then ok scene1_new_pid "old=$old new=$new"; else bad scene1_new_pid; fi
else
    bad scene1_restart_within_3s 'no restart observed'
fi
print_log
stop_wd
kill_leftovers

# ================= 场景 2：kill 假界面 =================
say ''
say '=== 场景 2：kill 掉假界面 -> 3 秒内拉起 ==='
setup_env scene2 "dash \"$B/fake-service.sh\"" "dash \"$B/fake-ui.sh\"" fake-service.sh fake-ui.sh
say "命令：dash $WD start"
start_wd || bad scene2_start
pid_alive "$S16_WD_RUN/qt.pid" fake-ui.sh && ok scene2_ui_up
say '等待 5 s 后 kill 界面'
sleep 5
old=$(head -n 1 "$S16_WD_RUN/qt.pid" 2>/dev/null | tr -d ' \r\n')
before=$(count_events restart ui)
t0=$(date +%s)
kill "$old" 2>/dev/null
if wait_restart_since_mark ui "$before" 50 && pid_alive "$S16_WD_RUN/qt.pid" fake-ui.sh; then
    t1=$(date +%s)
    el=$((t1 - t0))
    new=$(head -n 1 "$S16_WD_RUN/qt.pid" | tr -d ' \r\n')
    if [ "$el" -le 3 ]; then ok scene2_restart_within_3s "${el}s"; else bad scene2_restart_within_3s "${el}s"; fi
    if [ "$new" != "$old" ]; then ok scene2_new_pid "old=$old new=$new"; else bad scene2_new_pid; fi
else
    bad scene2_restart_within_3s 'no restart observed'
fi
print_log
stop_wd
kill_leftovers

# ================= 场景 3：连续秒退退避 =================
say ''
say '=== 场景 3：假服务连续秒退 5 次 -> 退避 5/10/20/30/30，第 6 次存活 60 s 后清零 ==='
setup_env scene3 "dash \"$B/fake-flaky-service.sh\"" "dash \"$B/fake-ui.sh\"" fake-flaky-service.sh fake-ui.sh
say "命令：dash $WD start（$S16_WD_SERVICE_CMD）"
start_wd || bad scene3_start
say '等待第 6 次服务启动（最长 130 s）...'
i=0
while [ "$i" -lt 650 ]; do
    [ "$(count_events restart service)" -ge 5 ] && break
    sleep 0.2
    i=$((i + 1))
done
if [ "$(count_events restart service)" -ge 5 ]; then ok scene3_five_restarts; else bad scene3_five_restarts; fi
seq=$(grep 'event=restart target=service ' "$S16_WD_LOG" 2>/dev/null |
      sed -n 's/.* backoff=\([0-9]*\).*/\1/p' | tr '\n' ' ' | sed 's/ *$//')
say "restart 退避序列：$seq"
if [ "$seq" = '5 10 20 30 30' ]; then ok scene3_backoff_sequence "$seq"; else bad scene3_backoff_sequence "$seq"; fi
starts=$(grep -c 'event=\(start\|restart\) target=service ' "$S16_WD_LOG" 2>/dev/null || true)
say "服务启动次数（含首次）：$starts"
if [ "$starts" = '6' ]; then ok scene3_six_start_attempts; else bad scene3_six_start_attempts "$starts"; fi
say '等待第 6 次存活满 60 s（最长 90 s）...'
if wait_log 'event=clear target=service' 500; then ok scene3_backoff_cleared; else bad scene3_backoff_cleared; fi
print_log
stop_wd
kill_leftovers

# ================= 场景 4：暂停看护（stop 流程） =================
say ''
say '=== 场景 4：pause -> 停进程 -> 不拉起；删 pause 后恢复 ==='
setup_env scene4 "dash \"$B/fake-service.sh\"" "dash \"$B/fake-ui.sh\"" fake-service.sh fake-ui.sh
say "命令：dash $WD start; dash $WD pause; kill 界面"
start_wd || bad scene4_start
pid_alive "$S16_WD_RUN/qt.pid" fake-ui.sh && ok scene4_ui_up
dash "$WD" pause >/dev/null
wait_log 'event=pause target=all' 30 && ok scene4_pause_logged || bad scene4_pause_logged
sleep 2
old=$(head -n 1 "$S16_WD_RUN/qt.pid" 2>/dev/null | tr -d ' \r\n')
before=$(count_events restart ui)
kill "$old" 2>/dev/null
sleep 5
if pid_alive "$S16_WD_RUN/qt.pid" fake-ui.sh; then bad scene4_no_restart_while_paused 'still alive?'; else ok scene4_no_restart_while_paused; fi
if [ "$(count_events restart ui)" -eq "$before" ]; then ok scene4_no_restart_event; else bad scene4_no_restart_event; fi
say '删除 pause，等待恢复看护'
dash "$WD" resume >/dev/null
wait_log 'event=resume target=all' 20 && ok scene4_resume_logged || bad scene4_resume_logged
if wait_alive "$S16_WD_RUN/qt.pid" fake-ui.sh 50; then ok scene4_ui_restarted_after_resume; else bad scene4_ui_restarted_after_resume; fi
print_log
stop_wd
kill_leftovers

# ================= 场景 5：重复启动 =================
say ''
say '=== 场景 5：重复启动看门狗 -> 第二个实例拒绝并记日志 ==='
setup_env scene5 "dash \"$B/fake-service.sh\"" "dash \"$B/fake-ui.sh\"" fake-service.sh fake-ui.sh
say "命令：dash $WD start（第一次）"
start_wd || bad scene5_first_start
say "命令：dash $WD start（第二次）"
out=$(dash "$WD" start 2>&1)
rc=$?
say "第二实例输出：$out（rc=$rc）"
if [ "$rc" -eq 3 ]; then ok scene5_second_refused "rc=$rc"; else bad scene5_second_refused "rc=$rc"; fi
if wait_log 'event=exit target=watchdog' 20 && grep -F -q 'already-running' "$S16_WD_LOG"; then ok scene5_refusal_logged; else bad scene5_refusal_logged; fi
wdstarts=$(count_events start watchdog)
if [ "$wdstarts" -eq 1 ]; then ok scene5_single_instance; else bad scene5_single_instance "$wdstarts"; fi
print_log
stop_wd
kill_leftovers

# ================= 场景 6（附加）：日志截断 =================
say ''
say '=== 场景 6（附加）：日志 >1 MB 截断保留后 500 KB ==='
setup_env scene6 "dash \"$B/fake-service.sh\"" "dash \"$B/fake-ui.sh\"" fake-service.sh fake-ui.sh
dd if=/dev/zero bs=1024 count=1100 2>/dev/null | tr '\000' 'x' | fold -w 1000 > "$S16_WD_LOG"
before_size=$(wc -c < "$S16_WD_LOG" | tr -d ' \r\n')
say "初始日志大小：$before_size B"
start_wd || bad scene6_start
sleep 1
after_size=$(wc -c < "$S16_WD_LOG" 2>/dev/null | tr -d ' \r\n')
say "启动一次事件后大小：$after_size B"
if [ "$after_size" -lt 600000 ] && [ "$after_size" -gt 500000 ]; then ok scene6_rotate_size "$after_size"; else bad scene6_rotate_size "$after_size"; fi
if grep -F -q 'event=start target=watchdog' "$S16_WD_LOG"; then ok scene6_rotate_keeps_tail; else bad scene6_rotate_keeps_tail; fi
print_log_tail
stop_wd
kill_leftovers

# ================= 场景 7（b35-c01）：第三目标 heartbeat =================
say ''
say '=== 场景 7（b35-c01）：kill 心跳 -> 8 s 内拉起；pause 期间不拉起；resume 补拉 ==='
setup_env scene7 "dash \"$B/fake-service.sh\"" "dash \"$B/fake-ui.sh\"" fake-service.sh fake-ui.sh
say "命令：dash $WD start（第三目标 heartbeat=$S16_WD_HEARTBEAT_CMD）"
start_wd || { bad scene7_start; print_log; }
if wait_alive "$S16_WD_RUN/heartbeat.pid" fake-heartbeat.sh 50; then ok scene7_heartbeat_up; else bad scene7_heartbeat_up; fi
say '等待 5 s（让心跳进入稳定期，主循环至少采样到一次）后 kill'
sleep 5
old=$(head -n 1 "$S16_WD_RUN/heartbeat.pid" 2>/dev/null | tr -d ' \r\n')
before=$(count_events restart heartbeat)
say "kill 心跳 pid=$old"
t0=$(date +%s)
kill "$old" 2>/dev/null
i=0
while [ "$i" -lt 80 ]; do
    new=$(head -n 1 "$S16_WD_RUN/heartbeat.pid" 2>/dev/null | tr -d ' \r\n')
    if [ -n "$new" ] && [ "$new" != "$old" ] && pid_alive "$S16_WD_RUN/heartbeat.pid" fake-heartbeat.sh; then
        break
    fi
    sleep 0.1
    i=$((i + 1))
done
t1=$(date +%s)
el=$((t1 - t0))
if [ "$i" -lt 80 ]; then ok scene7_heartbeat_restarted "old=$old new=$new"; else bad scene7_heartbeat_restarted 'no restart observed'; fi
if [ "$el" -le 8 ]; then ok scene7_restart_within_8s "${el}s"; else bad scene7_restart_within_8s "${el}s"; fi
if [ "$(count_events restart heartbeat)" -gt "$before" ]; then ok scene7_restart_logged; else bad scene7_restart_logged; fi
if grep -F -q 'target=heartbeat' "$S16_WD_LOG" 2>/dev/null; then ok scene7_log_target_heartbeat; else bad scene7_log_target_heartbeat; fi
say 'pause 后 kill 心跳，5 s 内不应拉起'
dash "$WD" pause >/dev/null
wait_log 'event=pause target=all' 30 && ok scene7_pause_logged || bad scene7_pause_logged
sleep 1
old=$(head -n 1 "$S16_WD_RUN/heartbeat.pid" 2>/dev/null | tr -d ' \r\n')
before=$(count_events restart heartbeat)
kill "$old" 2>/dev/null
sleep 5
if pid_alive "$S16_WD_RUN/heartbeat.pid" fake-heartbeat.sh; then bad scene7_no_restart_while_paused 'still alive'; else ok scene7_no_restart_while_paused; fi
if [ "$(count_events restart heartbeat)" -eq "$before" ]; then ok scene7_no_restart_event_while_paused; else bad scene7_no_restart_event_while_paused; fi
say 'resume 后应补拉心跳'
dash "$WD" resume >/dev/null
wait_log 'event=resume target=all' 20 && ok scene7_resume_logged || bad scene7_resume_logged
if wait_alive "$S16_WD_RUN/heartbeat.pid" fake-heartbeat.sh 60; then ok scene7_heartbeat_restarted_after_resume; else bad scene7_heartbeat_restarted_after_resume; fi
print_log_tail
stop_wd
kill_leftovers

# ================= 汇总 =================
say ''
say "RESULT pass=$PASS fail=$FAIL"
[ "$FAIL" -eq 0 ] || exit 1
exit 0