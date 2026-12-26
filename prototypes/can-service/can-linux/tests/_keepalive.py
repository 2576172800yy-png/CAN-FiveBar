"""b36-c04 测试辅助：把保活重发帧折叠回「一组两帧」的原序列。

服务在“本组已发、等回读”的窗口里按 5 Hz 重发该组已受理的 0x103/0x104（b36-c04），
于是总线序列变成「A B A B A B ...」。判定组推进、组数、每组的首帧时刻时都要先把
这些逐字节相同的重复帧折叠掉，否则会把保活算成新组。
"""

POSITION_IDS = (0x103, 0x104)


def collapse_repeats(frames):
    """去掉保活重发的位置帧：与**同一 can_id 上一帧**逐字节相同的帧视为重发。

    保活是「A B A B …」交替重发，所以不能只看“前一帧”：要按 can_id 各记上一次
    的帧再比。非位置帧（0x100/0x107 等）原样保留，不参与折叠。
    """
    collapsed = []
    last_by_id = {}
    for frame in frames:
        if frame.can_id in POSITION_IDS:
            if last_by_id.get(frame.can_id) == frame:
                continue
            last_by_id[frame.can_id] = frame
        collapsed.append(frame)
    return collapsed


def collapse_position(frames):
    """去掉与前一帧完全相同的位置帧，只返回位置帧。"""
    return [frame for frame in collapse_repeats(frames) if frame.can_id in POSITION_IDS]