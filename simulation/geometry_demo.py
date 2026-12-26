"""按 FiveBar 的默认草稿姿态离线规划三角形。只计算，不打开总线。"""
import math as m
import struct

BASE = (-5 + 0j, 5 + 0j)
ANGLE = (100, 80)
SIDE = 0
ORIGIN = (0, 0)
TRIANGLE = (-1.5-.8j, 1j, 1.5-.8j, -1.5-.8j)


def circles(a, ra, b, rb):
    """用复数表示平面点，乘以 i 得到垂线方向。"""
    d = abs(b - a)
    if not (d > 0 and abs(ra - rb) <= d <= ra + rb):
        raise ValueError("无确定交点")
    u = (b - a) / d
    x = (ra**2 - rb**2 + d**2) / (2*d)
    h = m.sqrt(max(0, ra**2 - x**2))
    return a + u*(x + h*1j), a + u*(x - h*1j)


def forward(pair):
    elbows = []
    for base, deg, n, zero in zip(BASE, ANGLE, pair, ORIGIN):
        t = m.radians(deg - (n-zero)*360/3432)
        elbows.append(base + 4*complex(m.cos(t), m.sin(t)))
    return elbows, circles(elbows[0], 7, elbows[1], 7)[SIDE]


REFERENCE, ANCHOR = forward(ORIGIN)
BRANCH = tuple(min(range(2), key=lambda i: abs(circles(base, 4, ANCHOR, 7)[i]-joint))
               for base, joint in zip(BASE, REFERENCE))


def inverse(tip):
    elbows, angles = [], []
    for base, branch in zip(BASE, BRANCH):
        if not 3.15 <= abs(base-tip) <= 10.85:
            raise ValueError("超出轴距允许范围")
        elbow = circles(base, 4, tip, 7)[branch]
        elbows.append(elbow)
        v = elbow - base
        angles.append(m.degrees(m.atan2(v.imag, v.real)))
    if not .35 <= abs(elbows[1]-elbows[0]) <= 13.7:
        raise ValueError("肘间距越界")
    if abs(circles(elbows[0], 7, elbows[1], 7)[SIDE]-tip) > .001:
        raise ValueError("装配分支不符")
    return angles


def counts(angles, near):
    result = []
    for a, ref, zero, prev in zip(angles, ANGLE, ORIGIN, near):
        delta = (ref-a)*3432/360
        n = (zero + m.trunc(delta + m.copysign(.5, delta)) + 1716) % 3432 - 1716
        result.append(1716 if n == -1716 and prev > 0 else n)
    return tuple(result)


def rounded(points):
    for _ in range(3):
        inside = [a+(b-a)*f for a, b in zip(points, points[1:]) for f in (.25, .75)]
        points = [points[0], *inside, points[-1]]
    return points


def sample(sections, speed, step):
    pairs = [ORIGIN]
    for section in sections:
        arc = [0.]
        for a, b in zip(section, section[1:]):
            arc.append(arc[-1] + abs(b-a))
        if arc[-1] < .001:
            continue
        n = max(2, m.ceil(1875*arc[-1]/speed/step))
        if len(pairs) + n + 1 > 512:
            raise ValueError("轨迹过长")
        k = 1
        for j in range(n+1):
            t = j/n
            s = arc[-1]*t**3*(10+t*(-15+6*t))
            while k+1 < len(arc) and arc[k] < s:
                k += 1
            span = arc[k]-arc[k-1]
            f = (s-arc[k-1])/span if span else 0
            p = section[k-1] + (section[k]-section[k-1])*f
            target = counts(inverse(p), pairs[-1])
            if any(abs(a-b) > 20 for a, b in zip(target, pairs[-1])):
                raise ValueError("相邻点跨步过大")
            pairs.append(target)
    return pairs


def plan(points, smooth=False, speed=.8):
    # 本例假定发送时仍在标定点。
    sections = [[ANCHOR, points[0]]] if abs(ANCHOR-points[0]) > .001 else []
    sections.extend([rounded(points)] if smooth else zip(points, points[1:]))
    for step in (40, 60, 80, 100):
        try:
            return step, sample(sections, speed, step)
        except ValueError:
            continue
    raise ValueError("没有可用的采样间隔")


def example():
    for scale in (1., .8, .6, .4):
        for shift in (0, -.5, .5, -1, 1, -1.5, 1.5):
            points = [ANCHOR+scale*p+shift*1j for p in TRIANGLE]
            try:
                plan(points)
                plan(points, True)
            except ValueError:
                continue
            return scale, shift, points
    raise ValueError("无法载入三角形")


if __name__ == "__main__":
    scale, shift, vertices = example()
    step, path = plan(vertices)
    print(f"模拟 | 标定点 ({ANCHOR.real:.5f}, {ANCHOR.imag:.5f}) cm，肘分支 {BRANCH}，缩放 {scale}，纵移 {shift} cm")
    print(f"保留线段 | {len(path)} 点，每 {step} ms 一点，名义时长 {(len(path)-1)*step} ms")
    print("以下十六进制载荷按任务号 1 构造，并非抓包。")
    print("111#" + struct.pack("<HHH", 1, len(path), step).hex().upper())
    index = -1
    for p in vertices:
        angles = inverse(p)
        pair = counts(angles, ORIGIN)
        _, back = forward(pair)
        index = path.index(pair, index+1)
        print(f"目标 ({p.real:.5f}, {p.imag:.5f}) cm，角度 {angles[0]:.4f} / {angles[1]:.4f} 度，计数 {pair}，回算 ({back.real:.5f}, {back.imag:.5f}) cm")
        print(f"第 {index} 号点 112#" + struct.pack("<HHhh", 1, index, *pair).hex().upper())
        assert abs(back-p) < .01
    assert 2 <= len(path) <= 512 and path[-1] == counts(inverse(vertices[0]), ORIGIN)
    assert all(abs(v) <= 1716 for pair in path for v in pair)

