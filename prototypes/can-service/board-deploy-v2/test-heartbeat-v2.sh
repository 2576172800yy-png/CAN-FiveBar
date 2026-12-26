#!/bin/sh
# heartbeat-v2.sh 离线验证（宿主，dash；不接板）。仅显示与断言，不改板端。
# 用法：dash test-heartbeat-v2.sh 2>&1 | tee unit-raw.txt
#
# 覆盖：
#   b35-c01 验收 1：start/stop/status 三态自洽；pid 文件；周期 50；日志字段；重复 start 拒绝；
#                   非法周期拒绝；真实通道起不来时必须报失败且不留假 pid 文件。
#   b35-c07 验收 1：发送器 heartbeat-send.py 在瞬时失败时不退出、记失败计数、放回后恢复；
#                   连续失败 >=30 帧退出码 4 且日志给 reason=send-fail；周期用单调钟校正，
#                   子进程慢（假 cansend 每次约 20–30 ms）也不累积漂移。
#
# 平台：Windows Git Bash（dash + py -3）或 Linux（dash + python3）。假 cansend 在 Windows
# 用 cmd.exe 批处理，在 Linux 用 sh 脚本；交给 Python 的路径在 Windows 侧统一转 cygpath -m。
set -u
B=$(cd "$(dirname "$0")" && pwd)
HB="$B/heartbeat-v2.sh"
SENDER="$B/heartbeat-send.py"
TROOT=${TMPDIR:-/tmp}/s16-hb-scenes
PASS=0
FAIL=0

say() { printf '%s\n' "$*"; }
ok() { PASS=$((PASS + 1)); printf 'CHECK %s: PASS%s\n' "$1" "${2:+ ($2)}"; }
bad() { FAIL=$((FAIL + 1)); printf 'CHECK %s: FAIL%s\n' "$1" "${2:+ ($2)}"; }

case "$(uname -s 2>/dev/null)" in
    MINGW*|MSYS*|CYGWIN*) WIN=1 ;;
    *) WIN=0 ;;
esac

PYBIN=""
if python3 -c 'pass' >/dev/null 2>&1; then
    PYBIN="python3"
elif py -3 -c 'pass' >/dev/null 2>&1; then
    PYBIN="py -3"
fi

# 交给 Python 子进程的路径：Windows Python 不认 MSYS 的 /tmp，统一给 cygpath -m 形式。
wpath() {
    if [ "$WIN" -eq 1 ] && command -v cygpath >/dev/null 2>&1; then
        cygpath -m "$1"
    else
        printf '%s\n' "$1"
    fi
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
    # setup_env <name> [period]
    CUR_T=$TROOT/$1
    rm -rf "$CUR_T"
    mkdir -p "$CUR_T/v2" "$CUR_T/run" || exit 1
    export S16_HB_DIR="$CUR_T/v2"
    export S16_HB_RUN="$CUR_T/run"
    export S16_HB_LOG="$CUR_T/v2/v2-heartbeat.log"
    export S16_HB_PID="$CUR_T/run/heartbeat.pid"
    export S16_HB_PERIOD_MS=${2:-50}
    export S16_HB_CMD="dash \"$B/fake-heartbeat.sh\""
    export S16_HB_MARK=fake-heartbeat.sh
}

setup_real_env() {
    # setup_real_env <name> <period> <sysnet_dir>
    CUR_T=$TROOT/$1
    rm -rf "$CUR_T"
    mkdir -p "$CUR_T/v2" "$CUR_T/run" "$CUR_T/sysnet" || exit 1
    [ -d "$3/can0" ] && cp -R "$3/can0" "$CUR_T/sysnet/" 2>/dev/null
    export S16_HB_DIR="$CUR_T/v2"
    export S16_HB_RUN="$CUR_T/run"
    export S16_HB_LOG=$(wpath "$CUR_T/v2/v2-heartbeat.log")
    export S16_HB_PID="$CUR_T/run/heartbeat.pid"
    export S16_HB_PERIOD_MS=$2
    export S16_HB_CMD=""
    export S16_HB_MARK="canlink heartbeat"
    export S16_HB_PY="$PYBIN"
    export S16_HB_PATH="$PATH"   # heartbeat-v2.sh 默认 PATH 不含 MSYS/py 目录
    export S16_HB_SENDER=$(wpath "$SENDER")
    export S16_HB_SYSNET=$(wpath "$CUR_T/sysnet")
}

cleanup() {
    [ -n "${S16_HB_RUN:-}" ] && dash "$HB" stop >/dev/null 2>&1 || :
}
trap 'cleanup' EXIT INT TERM

run() {
    # run <args...> -> sets $OUT and $RC
    OUT=$(dash "$HB" "$@" 2>&1)
    RC=$?
}

print_log() {
    say '--- v2-heartbeat.log ---'
    cat "$S16_HB_LOG" 2>/dev/null || say '(missing)'
    say '--- end log ---'
}

# 假 cansend：同目录有 fail.flag 时返回 1 并把 ENOBUFS 写到 stderr；否则记一次调用（calls.log）并返回 0。
make_fake() {
    # make_fake <dir> -> 打印可直接给 --cansend 的命令串
    mkdir -p "$1"
    if [ "$WIN" -eq 1 ]; then
        wfail=$(cygpath -w "$1/fail.flag")
        wcalls=$(cygpath -w "$1/calls.log")
        printf '@echo off\r\nif exist "%s" (\r\n echo write: No buffer space available 1>&2\r\n exit /b 1\r\n)\r\necho .>> "%s"\r\nexit /b 0\r\n' \
            "$wfail" "$wcalls" > "$1/fake.cmd"
        printf 'cmd.exe /c %s\n' "$(cygpath -m "$1/fake.cmd")"
    else
        printf '#!/bin/sh\n[ -f "%s" ] && { echo "write: No buffer space available" >&2; exit 1; }\necho . >> "%s"\nexit 0\n' \
            "$1/fail.flag" "$1/calls.log" > "$1/fake.sh"
        chmod +x "$1/fake.sh"
        printf 'sh %s\n' "$1/fake.sh"
    fi
}

# ================= 场景 1：start -> status -> stop -> status =================
say ''
say '=== 场景 1：start 后 status=运行中，stop 后 status=未运行 ==='
mkdir -p "$TROOT"
setup_env scene1 50
run start
say "start 输出：$OUT（rc=$RC）"
if [ "$RC" -eq 0 ]; then ok hb_start_rc0; else bad hb_start_rc0 "rc=$RC"; fi
if wait_alive "$S16_HB_PID" fake-heartbeat.sh 30; then ok hb_pid_alive; else bad hb_pid_alive; fi
if grep -F -q 'event=start target=heartbeat' "$S16_HB_LOG" 2>/dev/null; then ok hb_start_logged; else bad hb_start_logged; fi
if grep -F -q 'period_ms=50' "$S16_HB_LOG" 2>/dev/null; then ok hb_start_log_has_period; else bad hb_start_log_has_period; fi
run status
say "status 输出：$OUT（rc=$RC）"
if [ "$RC" -eq 0 ]; then ok hb_status_running_rc0; else bad hb_status_running_rc0 "rc=$RC"; fi
case "$OUT" in
    heartbeat=*[0-9]*' period_ms=50 '*) ok hb_status_shape ;;
    *) bad hb_status_shape "$OUT" ;;
esac
pid1=$(head -n 1 "$S16_HB_PID" 2>/dev/null | tr -d ' \r\n')
run stop
say "stop 输出：$OUT（rc=$RC）"
if [ "$RC" -eq 0 ]; then ok hb_stop_rc0; else bad hb_stop_rc0 "rc=$RC"; fi
if [ -r "/proc/$pid1/cmdline" ]; then bad hb_stopped_process_gone "pid=$pid1"; else ok hb_stopped_process_gone "pid=$pid1"; fi
if [ -e "$S16_HB_PID" ]; then bad hb_pidfile_gone; else ok hb_pidfile_gone; fi
run status
say "status 输出：$OUT（rc=$RC）"
if [ "$RC" -eq 1 ]; then ok hb_status_stopped_rc1; else bad hb_status_stopped_rc1 "rc=$RC"; fi
case "$OUT" in heartbeat=no*) ok hb_status_stopped_shape ;; *) bad hb_status_stopped_shape "$OUT" ;; esac
if grep -F -q 'event=stop target=heartbeat' "$S16_HB_LOG" 2>/dev/null; then ok hb_stop_logged; else bad hb_stop_logged; fi
say "被停掉的 pid=$pid1"
print_log

# ================= 场景 2：重复 start 拒绝 =================
say ''
say '=== 场景 2：重复 start -> 第二实例退出码 3 且记 already-running ==='
setup_env scene2 50
run start
say "第一次 start：$OUT（rc=$RC）"
[ "$RC" -eq 0 ] && ok hb2_first_start || bad hb2_first_start "rc=$RC"
before=$(grep -c 'event=start target=heartbeat' "$S16_HB_LOG" 2>/dev/null || true)
run start
say "第二次 start：$OUT（rc=$RC）"
if [ "$RC" -eq 3 ]; then ok hb2_second_refused; else bad hb2_second_refused "rc=$RC"; fi
if grep -F -q 'already-running' "$S16_HB_LOG" 2>/dev/null; then ok hb2_refusal_logged; else bad hb2_refusal_logged; fi
after=$(grep -c 'event=start target=heartbeat' "$S16_HB_LOG" 2>/dev/null || true)
if [ "$before" = "$after" ]; then ok hb2_single_instance; else bad hb2_single_instance "before=$before after=$after"; fi
run stop
[ "$RC" -eq 0 ] && ok hb2_stop || bad hb2_stop "rc=$RC"
run stop
say "重复 stop：$OUT（rc=$RC）"
if [ "$RC" -eq 0 ] && printf '%s' "$OUT" | grep -F -q 'not running'; then ok hb2_double_stop; else bad hb2_double_stop "rc=$RC"; fi
print_log

# ================= 场景 3：非法周期拒绝 =================
say ''
say '=== 场景 3：周期 0 / 200 / 非数字 -> 退出码 2，且不起进程 ==='
setup_env scene3 50
for value in 0 200 abc; do
    export S16_HB_PERIOD_MS=$value
    run start
    say "周期 $value：$OUT（rc=$RC）"
    if [ "$RC" -eq 2 ]; then ok "hb3_reject_$value"; else bad "hb3_reject_$value" "rc=$RC"; fi
done
if [ -e "$S16_HB_PID" ]; then bad hb3_no_pidfile_written; else ok hb3_no_pidfile_written; fi

# ================= 场景 4：真实通道在本机起不来 -> 报失败、不留假 pid =================
say ''
say '=== 场景 4：can0 不存在（前置检查）-> start 报失败、不留 pid 文件、日志 reason=iface-missing ==='
: > "$TROOT/.sysnet-empty-marker"
mkdir -p "$TROOT/sysnet-empty"
setup_real_env scene4 50 "$TROOT/sysnet-empty"
run start
say "start 输出：$OUT（rc=$RC）"
if [ "$RC" -eq 1 ]; then ok hb4_fail_rc1; else bad hb4_fail_rc1 "rc=$RC"; fi
if [ -e "$S16_HB_PID" ]; then bad hb4_no_stale_pidfile; else ok hb4_no_stale_pidfile; fi
if grep -F -q 'reason=iface-missing' "$S16_HB_LOG" 2>/dev/null; then ok hb4_failure_logged; else bad hb4_failure_logged; fi
print_log

# ================= 场景 5：瞬时失败不退出、记数、恢复（b35-c07）=================
say ''
say '=== 场景 5（b35-c07）：假 cansend 连续失败 0.8 s -> 不退出、日志有 consec；放回后 send-ok 恢复 ==='
if [ -z "$PYBIN" ]; then
    bad hb5_python_missing
else
    CUR_T=$TROOT/scene5
    rm -rf "$CUR_T"
    mkdir -p "$CUR_T/bin" "$CUR_T/sysnet/can0" || exit 1
    printf 'up\n' > "$CUR_T/sysnet/can0/operstate"
    LOG5=$(wpath "$CUR_T/hb.log")
    SYSNET5=$(wpath "$CUR_T/sysnet")
    FAKE5=$(make_fake "$CUR_T/bin")
    : > "$CUR_T/bin/fail.flag"
    $PYBIN -B "$SENDER" --interface can0 --period-ms 50 --send-timeout-ms 500 --cansend "$FAKE5" \
        --log "$LOG5" --mark 'canlink heartbeat' --sysnet "$SYSNET5" \
        > "$CUR_T/sender.err" 2>&1 &
    P5=$!
    sleep 0.8
    if kill -0 "$P5" 2>/dev/null; then ok hb5_alive_during_fail; else bad hb5_alive_during_fail; fi
    if grep -F -q 'event=send-fail target=heartbeat' "$CUR_T/hb.log" 2>/dev/null &&
       grep -F -q 'consec=' "$CUR_T/hb.log" 2>/dev/null &&
       grep -F -q 'err="write: No buffer space available"' "$CUR_T/hb.log" 2>/dev/null; then
        ok hb5_fail_counted
    else
        bad hb5_fail_counted
    fi
    if grep -F -q 'reason=send-fail' "$CUR_T/hb.log" 2>/dev/null; then bad hb5_no_early_exit; else ok hb5_no_early_exit; fi
    uniq_pids=$(grep -o 'pid=[0-9]*' "$CUR_T/hb.log" 2>/dev/null | sort -u | wc -l | tr -d ' ')
    if [ "$uniq_pids" = "1" ]; then ok hb5_pid_unchanged "$P5"; else bad hb5_pid_unchanged "uniq_pids=$uniq_pids"; fi
    rm -f "$CUR_T/bin/fail.flag"
    sleep 0.6
    if grep -F -q 'event=send-ok target=heartbeat' "$CUR_T/hb.log" 2>/dev/null &&
       grep -F -q 'recovered=' "$CUR_T/hb.log" 2>/dev/null; then
        ok hb5_recovered_logged
    else
        bad hb5_recovered_logged
    fi
    if kill -0 "$P5" 2>/dev/null; then ok hb5_alive_after_recover; else bad hb5_alive_after_recover; fi
    calls=$(wc -l < "$CUR_T/bin/calls.log" 2>/dev/null | tr -d ' ')
    say "恢复后成功发送次数（假 cansend 调用行）=$calls"
    say '--- scene5 hb.log ---'
    cat "$CUR_T/hb.log" 2>/dev/null || say '(missing)'
    say '--- end scene5 log ---'
    kill "$P5" 2>/dev/null
    wait "$P5" 2>/dev/null
fi

# ================= 场景 6：连续失败 >=30 帧 -> 退出码 4（b35-c07）=================
say ''
say '=== 场景 6（b35-c07）：假 cansend 一直失败 -> 连续 30 帧后退出码 4 + reason=send-fail ==='
if [ -z "$PYBIN" ]; then
    bad hb6_python_missing
else
    CUR_T=$TROOT/scene6
    rm -rf "$CUR_T"
    mkdir -p "$CUR_T/sysnet/can0" || exit 1
    printf 'up\n' > "$CUR_T/sysnet/can0/operstate"
    LOG6=$(wpath "$CUR_T/hb.log")
    SYSNET6=$(wpath "$CUR_T/sysnet")
    if [ "$WIN" -eq 1 ]; then FAKE_FAIL="cmd.exe /c exit 1"; else FAKE_FAIL="false"; fi
    $PYBIN -B "$SENDER" --interface can0 --period-ms 10 --send-timeout-ms 500 --cansend "$FAKE_FAIL" \
        --log "$LOG6" --mark 'canlink heartbeat' --sysnet "$SYSNET6" \
        > "$CUR_T/sender.err" 2>&1
    RC6=$?
    say "发送器退出码=$RC6（期望 4）"
    if [ "$RC6" -eq 4 ]; then ok hb6_exit_rc4; else bad hb6_exit_rc4 "rc=$RC6"; fi
    if grep -F -q 'event=exit target=heartbeat' "$CUR_T/hb.log" 2>/dev/null &&
       grep -F -q 'reason=send-fail consec=30' "$CUR_T/hb.log" 2>/dev/null; then
        ok hb6_exit_logged
    else
        bad hb6_exit_logged
    fi
    if grep -F -q 'elapsed_ms=' "$CUR_T/hb.log" 2>/dev/null; then ok hb6_elapsed_logged; else bad hb6_elapsed_logged; fi
    say '--- scene6 hb.log ---'
    cat "$CUR_T/hb.log" 2>/dev/null || say '(missing)'
    say '--- end scene6 log ---'
fi

# ================= 场景 7：节奏由单调钟校正，慢的假 cansend 不累积漂移（b35-c07）=================
say ''
say '=== 场景 7（b35-c07）：周期 100 ms + 每次约 20–30 ms 的假 cansend -> 1.2 s 内约 12 次，且无失败 ==='
if [ -z "$PYBIN" ]; then
    bad hb7_python_missing
else
    CUR_T=$TROOT/scene7
    rm -rf "$CUR_T"
    mkdir -p "$CUR_T/bin" "$CUR_T/sysnet/can0" || exit 1
    printf 'up\n' > "$CUR_T/sysnet/can0/operstate"
    LOG7=$(wpath "$CUR_T/hb.log")
    SYSNET7=$(wpath "$CUR_T/sysnet")
    FAKE7=$(make_fake "$CUR_T/bin")
    $PYBIN -B "$SENDER" --interface can0 --period-ms 100 --send-timeout-ms 500 --cansend "$FAKE7" \
        --log "$LOG7" --mark 'canlink heartbeat' --sysnet "$SYSNET7" \
        > "$CUR_T/sender.err" 2>&1 &
    P7=$!
    sleep 1.2
    kill "$P7" 2>/dev/null
    wait "$P7" 2>/dev/null
    calls7=$(wc -l < "$CUR_T/bin/calls.log" 2>/dev/null | tr -d ' ')
    say "1.2 s 内 send 次数=$calls7（期望 9–16）"
    if [ -n "$calls7" ] && [ "$calls7" -ge 9 ] && [ "$calls7" -le 16 ]; then ok hb7_cadence_kept; else bad hb7_cadence_kept "calls=$calls7"; fi
    if grep -F -q 'event=send-fail' "$CUR_T/hb.log" 2>/dev/null; then bad hb7_no_failures; else ok hb7_no_failures; fi
    if grep -F -q 'event=exit' "$CUR_T/hb.log" 2>/dev/null; then bad hb7_no_exit; else ok hb7_no_exit; fi
fi

say ''
say "RESULT pass=$PASS fail=$FAIL"
[ "$FAIL" -eq 0 ] || exit 1
exit 0