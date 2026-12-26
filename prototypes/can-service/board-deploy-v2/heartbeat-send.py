#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""S16 v2 唤醒心跳发送器（b35-c07）：按固定周期发 0x107#01，只容忍瞬时发送失败。

背景（b35-c03 现场）：心跳断供 >200 ms，从站就会休眠并 all_stop()。旧实现把发帧放在
canlink（SocketCAN）里，一次 OSError 就让进程退出，看门狗只能按 5/10/20 s 退避重拉；
瞬时发送失败（发送队列满、接口短暂不可用、cansend 被临时移走）本该只影响一两帧。

规则（本卡验收口径）：
  - 每 --period-ms 发一帧；周期用单调钟校正，子进程耗时不累积漂移。
  - 单次失败：记数、写日志、继续下一周期，不退出。
  - 连续失败 >= 30 帧，或首败后已过 >= 1.5 s：写 reason=send-fail 后退出码 4，交给看门狗。
  - 启动前置检查：/sys/class/net/<iface> 不存在或 operstate 为 down 类 → 立即退出码 5，
    避免 run-v2.sh / 看门狗拿到「已启动」的假成功。检查目录不存在时（宿主测试）跳过。
  - 单次发送超过 --send-timeout-ms（默认 100 ms）就 kill 并记一次失败，防止 cansend 卡死
    把整个心跳拖住。
  - SIGTERM / SIGINT：写 reason=signal 后退出 0。

与看门狗的身份契约（watchdog-v2.sh 不改）：
  看门狗按 /proc/<pid>/cmdline 子串匹配 HB_MARK（默认 canlink heartbeat）。本进程命令行
  必须带 --mark 的那个字符串；--mark 只用于启动自检，不匹配会先记一条 warn。

日志：与 heartbeat-v2.sh 共用同一文件（--log 或 $S16_HB_LOG），ASCII 单行，便于 grep：
  <date> event=send-fail target=heartbeat pid=N period_ms=50 consec=K total=M rc=R err="..."
  <date> event=send-ok   target=heartbeat pid=N period_ms=50 recovered=K total_fail=M
  <date> event=exit      target=heartbeat pid=N period_ms=50 reason=send-fail consec=K elapsed_ms=E total=M

退出码：0 正常/信号；2 参数非法；4 连续发送失败；5 前置检查失败。
仅使用 Python 3.5 可用语法（板端 Python 3.5.1）。
"""
from __future__ import print_function

import argparse
import os
import shlex
import signal
import subprocess
import sys
import time

FRAME = '107#01'
FAIL_LIMIT = 30
FAIL_WINDOW_SEC = 1.5
LOG_MAX_BYTES = 1048576
LOG_KEEP_BYTES = 512000
EXIT_BAD_ARG = 2
EXIT_SEND_FAIL = 4
EXIT_PREFLIGHT = 5


def stamp():
    return time.strftime('%Y-%m-%d %H:%M:%S')


def clean_err(raw):
    """把 cansend 的 stderr 压成一行短文本（日志是空格分隔的单行格式）。"""
    if raw is None:
        return ''
    if isinstance(raw, bytes):
        text = raw.decode('utf-8', 'replace')
    else:
        text = str(raw)
    text = text.strip()
    if not text:
        return ''
    line = text.splitlines()[0].strip()
    return line[:80].replace('"', "'")


class HeartbeatLog(object):
    """追加一行日志；超过 1 MB 时保留后 500 KB（与 heartbeat-v2.sh 的 rotate_log 同口径）。"""

    def __init__(self, path):
        self.path = path

    def write(self, line):
        text = '%s %s\n' % (stamp(), line)
        try:
            with open(self.path, 'a') as handle:
                handle.write(text)
        except Exception:
            return
        self.check_size()

    def check_size(self):
        try:
            if os.path.getsize(self.path) > LOG_MAX_BYTES:
                self.rotate()
        except (OSError, AttributeError):
            return

    def rotate(self):
        try:
            with open(self.path, 'rb') as handle:
                try:
                    handle.seek(-LOG_KEEP_BYTES, os.SEEK_END)
                except OSError:
                    return
                tail = handle.read()
            with open(self.path, 'wb') as handle:
                handle.write(tail)
        except Exception:
            return


def preflight(interface, sysnet):
    """返回失败原因字符串；None 表示通过或无法检查（非 Linux 宿主）。"""
    if not os.path.isdir(sysnet):
        return None
    node = os.path.join(sysnet, interface)
    if not os.path.isdir(node):
        return 'iface-missing'
    try:
        with open(os.path.join(node, 'operstate')) as handle:
            state = handle.read().strip()
    except (OSError, IOError):
        return None
    if state in ('down', 'lowerlayerdown', 'notpresent'):
        return 'iface-' + state
    return None


def run_send(argv, timeout_sec):
    """执行一次 cansend；返回 (rc, 一行错误文本)。rc=0 视为成功。"""
    try:
        proc = subprocess.Popen(argv, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    except OSError as exc:
        return 127, clean_err(getattr(exc, 'strerror', None) or str(exc))
    except Exception as exc:  # pragma: no cover - 极少数平台异常
        return 126, clean_err(str(exc))
    try:
        _, err = proc.communicate(timeout=timeout_sec)
    except subprocess.TimeoutExpired:
        try:
            proc.kill()
        except OSError:
            pass
        try:
            proc.communicate()
        except Exception:
            pass
        return 124, 'send-timeout'
    rc = proc.returncode
    if rc is None:
        rc = 126
    return rc, clean_err(err)


def build_parser():
    parser = argparse.ArgumentParser(
        description='S16 v2 heartbeat sender: 0x107#01 every period, tolerant of transient send failures')
    parser.add_argument('--interface', default='can0')
    parser.add_argument('--period-ms', type=float, default=50.0)
    parser.add_argument('--send-timeout-ms', type=float, default=100.0)
    parser.add_argument('--cansend', default='cansend',
                        help='发送命令；可带参数，按 shell 词法切分（板端默认 cansend）')
    parser.add_argument('--mark', default='canlink heartbeat',
                        help='进程身份串（watchdog-v2.sh 的 HB_MARK 子串），只用于自检')
    parser.add_argument('--log', default=os.environ.get('S16_HB_LOG', '/root/s16b18/ui-v2/v2-heartbeat.log'))
    parser.add_argument('--sysnet', default=os.environ.get('S16_HB_SYSNET', '/sys/class/net'))
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    period_ms = args.period_ms
    if period_ms != period_ms or not (1.0 <= period_ms <= 199.0):
        sys.stderr.write('heartbeat-send: period_ms must be 1..199 (got %r)\n' % (period_ms,))
        return EXIT_BAD_ARG
    timeout_ms = args.send_timeout_ms
    if timeout_ms != timeout_ms or timeout_ms <= 0:
        sys.stderr.write('heartbeat-send: send_timeout_ms must be positive\n')
        return EXIT_BAD_ARG

    log = HeartbeatLog(args.log)
    pid = os.getpid()
    period = period_ms / 1000.0

    if args.mark:
        if args.mark not in ' '.join(sys.argv):
            log.write('event=warn target=heartbeat pid=%d period_ms=%g reason=mark-mismatch mark="%s"'
                      % (pid, period_ms, args.mark))
            sys.stderr.write('heartbeat-send: argv lacks mark "%s"; watchdog would miss this pid\n'
                             % args.mark)

    reason = preflight(args.interface, args.sysnet)
    if reason:
        log.write('event=exit target=heartbeat pid=%d period_ms=%g reason=%s'
                  % (pid, period_ms, reason))
        sys.stderr.write('heartbeat-send: %s (%s)\n' % (reason, args.interface))
        return EXIT_PREFLIGHT

    def on_signal(signum, frame):
        log.write('event=exit target=heartbeat pid=%d period_ms=%g reason=signal'
                  % (pid, period_ms))
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)

    try:
        # --cansend 按 shell 词法切分；Windows 宿主上的反斜杠路径先换成正斜杠，
        # 否则 shlex 会把 \U、\A 之类当转义吃掉（板端路径不含反斜杠，不受影响）。
        raw = args.cansend
        if os.name == 'nt':
            raw = raw.replace('\\', '/')
        cmd = shlex.split(raw) + [args.interface, FRAME]
    except ValueError as exc:
        sys.stderr.write('heartbeat-send: bad --cansend: %s\n' % exc)
        return EXIT_BAD_ARG

    sent = 0
    total_fail = 0
    consec = 0
    first_fail = None
    deadline = time.monotonic()
    while True:
        delay = deadline - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        rc, err = run_send(cmd, timeout_ms / 1000.0)
        now = time.monotonic()
        if rc == 0:
            if consec:
                log.write('event=send-ok target=heartbeat pid=%d period_ms=%g recovered=%d total_fail=%d'
                          % (pid, period_ms, consec, total_fail))
                consec = 0
                first_fail = None
            sent += 1
            if sent % 400 == 0:
                log.check_size()
        else:
            total_fail += 1
            consec += 1
            if first_fail is None:
                first_fail = now
            if consec == 1 or consec % 10 == 0:
                log.write('event=send-fail target=heartbeat pid=%d period_ms=%g consec=%d total=%d rc=%d err="%s"'
                          % (pid, period_ms, consec, total_fail, rc, err))
            if consec >= FAIL_LIMIT or (now - first_fail) >= FAIL_WINDOW_SEC:
                elapsed_ms = int((now - first_fail) * 1000)
                log.write('event=exit target=heartbeat pid=%d period_ms=%g reason=send-fail consec=%d elapsed_ms=%d total=%d'
                          % (pid, period_ms, consec, elapsed_ms, total_fail))
                sys.stderr.write('heartbeat-send: %d consecutive send failures in %d ms; exiting for watchdog\n'
                                 % (consec, elapsed_ms))
                return EXIT_SEND_FAIL
        deadline += period
        if deadline <= now:
            deadline = now + period


if __name__ == '__main__':
    sys.exit(main())