"""Standard-library offline acceptance tests."""

import atexit
import sys
import time

if sys.platform == 'win32':
    # Windows rounds wait timeouts that are not high-resolution timers up to the
    # default ~15.6 ms system tick. threading.Condition.wait() then turns the
    # 100 ms frame pump into ~108 ms on the Windows host, although the Linux
    # target keeps 100 ms. Raise the process timer resolution for the test run
    # only (restored at exit); this measures the cadence instead of weakening
    # the assertions.
    import ctypes

    try:
        _winmm = ctypes.WinDLL('winmm')
        if _winmm.timeBeginPeriod(1) == 0:
            atexit.register(_winmm.timeEndPeriod, 1)
    except (AttributeError, OSError):
        pass

    # 本机 bundled CPython 3.12 的 time.monotonic() 仍停在约 15.6 ms 的 tick 上
    # （perf_counter 是纳秒级）。用它算节拍会把 100 ms 的帧泵量成约 109 ms，也会让
    # 「回读时间戳须晚于已受理帧」在同一个 tick 内相等而卡死。这里只在时钟确实很粗
    # 时把 monotonic 换成 perf_counter（同样是单调时钟，只提高分辨率）。
    _start = time.monotonic()
    _limit = time.perf_counter() + .05
    while time.monotonic() == _start and time.perf_counter() < _limit:
        pass
    if time.monotonic() - _start > .002:
        time.monotonic = time.perf_counter