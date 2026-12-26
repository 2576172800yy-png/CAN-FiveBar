"""从早期历史数据复算。默认只读，加 --plot 可重绘两轮直线对照图。"""
import argparse
from collections import Counter
import json
from math import cos, sin, hypot, sqrt, radians
from pathlib import Path
import re
import struct

ROOT = Path(__file__).resolve().parents[1] / "data"
GRAPH = ROOT.parents[1] / "assets/diagrams/直线-两轮停稳点对照.svg"
CPR = 3432
ZERO = (-642, -338)


def read(name):
    return (ROOT / name).read_text(encoding="utf-8-sig")


def check(condition, message):
    if not condition:
        raise SystemExit("核对失败：" + message)


def tip(a, b):
    """8 cm 台架正解。输入为相对计数，取两圆交点中 y 较大的一支。"""
    left = radians(-39.877067179866955 + a * 360 / CPR)
    right = radians(-131.44327396440744 + b * 360 / CPR)
    x, y = -4 + 4 * cos(left), 4 * sin(left)
    dx, dy = 4 + 4 * cos(right) - x, 4 * sin(right) - y
    gap = hypot(dx, dy)
    check(0 < gap <= 14, "两肘间距超出正解范围")
    k = sqrt(49 - gap * gap / 4) / gap
    if dx < 0:
        k = -k
    return x + dx / 2 - dy * k, y + dy / 2 + dx * k


def distance(p, q):
    return hypot(p[0] - q[0], p[1] - q[1])


def straight(name, expected):
    pts = []
    labels = []
    for row in read(name).splitlines():
        m = re.match(r"^(?:P\d+\s+)?(start|[AB][123] stop(?:/final)?)\s+(.+)$", row)
        if not m:
            continue
        labels.append(m[1].split()[0])
        fields = m[2].split()
        p = tip(*map(int, fields[:2]))
        check(distance(p, tuple(map(float, fields[4:6]))) < .00008, row)
        pts.append(p)
        if m[1].endswith("/final"):
            break
    check(labels == "start A1 B1 A2 B2 A3 B3".split(), name)
    chord = distance(pts[0], pts[-1])
    deviation = max(abs(y - 4) * 10 for x, y in pts)
    check((round(chord, 4), round(deviation, 2)) == expected, name)
    x, y = pts[-1]
    print(f"{name} 终点 ({x:.4f}, {y:.4f}) cm，弦长 {chord:.4f} cm，最大横向偏离 {deviation:.2f} mm")
    return pts, chord, deviation


def chart(results):
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="960" height="790" viewBox="0 0 960 790">',
           '<title>两轮 3 cm 直线试验，从右向左，编码器停稳点回算</title>',
           '<rect width="960" height="790" fill="#f6f9fc"/>',
           '<g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif">']

    def label(x, y, text, size=18, color="#23364d", anchor="start", weight=400):
        svg.append(f'<text x="{x}" y="{y}" fill="{color}" font-size="{size}" '
                   f'text-anchor="{anchor}" font-weight="{weight}">{text}</text>')

    def line(x, y, u, v, color="#dce5ed", width=1, dash="none"):
        svg.append(f'<path d="M{x:.2f} {y:.2f} L{u:.2f} {v:.2f}" stroke="{color}" '
                   f'stroke-width="{width}" stroke-dasharray="{dash}"/>')

    label(42, 51, "同一条 3 cm 直线，六次停稳后走到了哪里？", 32, weight=700)
    label(42, 90, "8 cm 台架   /   坐标单位 cm   /   从右向左运行   /   每格 0.5 cm", 20)
    for i, (pts, chord, dev) in enumerate(results):
        c = ["#b54424", "#00776e"][i]
        y0 = 260 + i * 290
        label(42, y0-105, ["01   第一轮", "02   分轴标定后"][i], 25, c, weight=700)
        label(911, y0-105, f"弦长 {chord:.4f} cm     最大横向偏离 {dev:.2f} mm", 22, c, "end", 600)
        for j in range(11):
            x = 105 + 80 * j
            line(x, y0-80, x, y0+80)
            label(x, y0+110, f"{j/2-3:g}", 17, anchor="middle")
        for j in [-1, 0, 1]:
            y = y0 + j * 80
            line(105, y, 905, y)
            label(86, y+6, f"{4-j/2:.1f}", 17, anchor="end")
        line(345, y0, 825, y0, "#304765", 4)
        line(345, y0-13, 345, y0+13, "#304765", 4)
        label(345, y0-45, "目标", 18, anchor="middle")
        label(825, y0-45, "起点", 18, anchor="middle")
        # 仅在生成 SVG 时统一像素精度，避免不同平台三角函数的末位差异影响标签。
        points = [(round(585+x*160, 2), round(y0+(4-y)*160, 2)) for x, y in pts]
        for a, b in zip(points, points[1:]):
            line(*a, *b, c, 3, "8 6")
        for j, (x, y) in enumerate(points):
            r = 9 if j == 6 else 7
            svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r}" fill="{c}" stroke="white" stroke-width="2"/>')
            if j:
                label(x, round(y + (-16 if j in [2, 4] or (j == 6 and i == 0) else 31), 2), "A1 B1 A2 B2 A3 B3".split()[j-1],
                      18, c, "middle", 600)
    line(42, 706, 90, 706, "#304765", 4)
    label(105, 713, "目标线段", 20)
    line(240, 706, 295, 706, "#00776e", 3, "8 6")
    label(310, 713, "虚线仅示采样顺序，圆点为编码器回算位置", 20)
    label(42, 757, "横向偏离按到 y = 4 的垂距计算。两轮条件不同，数据不代表纸面精度。", 20)
    return "\n".join(svg + ["</g></svg>", ""])


def segment_distance(point, left, right):
    x, y = left
    dx, dy = right[0] - x, right[1] - y
    t = ((point[0] - x) * dx + (point[1] - y) * dy) / (dx * dx + dy * dy)
    t = min(1, max(0, t))
    return distance(point, (x + t * dx, y + t * dy))


def polygon(name, n, reference):
    data = json.loads(read("polygons.json"))[name]
    counts, plan, start = data["counts"], data["corners"][:n], data["start"]
    check(len(counts) == 6*n and len(plan) == n, name)
    segments = list(zip(plan, plan[1:] + plan[:1]))
    poses = [tip(a - ZERO[0], b - ZERO[1]) for a, b in [start] + counts]
    completed = poses[2::2]
    dev = max(min(segment_distance(p, *s) for s in segments) for p in completed) * 10
    corners = poses[::6]
    lengths = [round(distance(a, b), 4) for a, b in zip(corners, corners[1:])]
    closure = tuple(abs(a-b) for a, b in zip(counts[-1], start))
    gap = 10 * distance(corners[0], corners[-1])
    print(f"{name} 边长 {lengths} cm，闭合差 {closure} 计数 / {gap:.2f} mm，最大偏离 {dev:.2f} mm")
    check((lengths, closure, round(gap, 2), round(dev, 2)) == reference, name)


def jog():
    feedback = []
    for row in read("feedback.log").splitlines():
        match = re.fullmatch(r"\(([\d.]+)\)\s+can0\s+201\s+\[8\]\s+(.+)", row)
        check(match, row)
        feedback.append((float(match[1]), struct.unpack("<ii", bytes.fromhex(match[2]))))
    times = [t for t, pair in feedback]
    check(all(a < b for a, b in zip(times, times[1:])), "时间戳")
    hz = (len(times) - 1) / (times[-1] - times[0])
    print(f"{len(times)} 帧，平均 {hz:.4f} Hz")
    check(len(times) == 3468 and round(hz, 4) == 20.0567, "反馈频率")
    results = {}
    for row in read("commands.txt").splitlines()[:4]:
        label, ts, bus, identifier, dlc, raw = row.split(maxsplit=5)
        direction, duty, duration = struct.unpack("<BHH", bytes.fromhex(raw))
        axis = int(identifier, 16) - 0x101
        check(axis in (0, 1) and direction in (1, 2) and bus == "can0" and dlc == "[5]", row)
        check(label == "AB"[axis] + "正反"[direction-1], row)
        t0 = float(ts.strip("()"))
        before = [p for t, p in feedback if t < t0][-3:]
        after = [p for t, p in feedback if t >= t0 + 1][:3]
        check(len(before) == len(after) == 3 and len(set(before)) == len(set(after)) == 1, label)
        delta = tuple(b-a for a, b in zip(before[0], after[0]))
        check(all(p[1-axis] == before[0][1-axis] for t, p in feedback if t0 <= t < t0+1), label)
        results[label] = delta
        print(f"{label} {duty/10:g}% / {duration} ms，增量 {delta}，选中轴变化 {delta[axis]*360/CPR:+.2f}°")
    check(results == {"B正": (0, 180), "B反": (0, -198), "A正": (-161, 0), "A反": (164, 0)}, "分轴点动")


def endings():
    paths = read("paths.log").splitlines()
    counts = Counter(re.search(r"reason=(\w+)", row)[1] for row in paths)
    print(len(paths), dict(counts))
    check(counts == Counter(reached=103, feedback_stale=11, group_timeout=11,
                            disconnected=3, position_step_limit=3, stopped=2), "路径结束原因")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plot", action="store_true", help="覆盖重绘直线对照 SVG")
    args = parser.parse_args()
    runs = [straight("line-first.txt", (4.4097, 4.77)), straight("line.txt", (2.9189, 1.26))]
    if args.plot:
        GRAPH.write_bytes(chart(runs).encode("utf-8"))
    check(GRAPH.read_text(encoding="utf-8") == chart(runs), "对照图与数据不一致")
    polygon("rectangle", 4, ([2.6746, 1.4918, 2.5718, 1.3867], (1, 9), .40, 2.71))
    polygon("triangle", 3, ([1.9487, 2.0463, 2.5290], (2, 6), .15, 5.96))
    jog()
    endings()

