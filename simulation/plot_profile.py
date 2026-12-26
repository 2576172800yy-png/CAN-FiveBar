"""生成五次时间函数及其一阶、二阶导数的归一化曲线。"""
from pathlib import Path

svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 550" width="960" height="550">',
       '<rect width="960" height="550" fill="#f4f7f7"/>',
       '<g font-family="Microsoft YaHei,sans-serif" font-size="20" fill="#193949">',
       '<text x="32" y="43" font-size="27" font-weight="bold">五次时间规划　/　Quintic time scaling</text>']
for i, (name, color, lo, hi, fn) in enumerate([
    ("位移  s", "#165573", 0, 1, lambda t: t**3*(10-15*t+6*t*t)),
    ("速度  ds/dt", "#00776e", 0, 2, lambda t: 30*t*t*(1-t)**2),
    ("加速度  d²s/dt²", "#ad4824", -6, 6, lambda t: 60*t*(1-t)*(1-2*t)),
]):
    top = 78 + 145*i
    def y(value):
        return top + (hi-value)*105/(hi-lo)
    svg.append(f'<text x="32" y="{top+56}">{name}</text>')
    for v in sorted({lo, 0, hi}):
        svg.append(f'<path d="M216 {y(v)}H918" stroke="#b7c9cf"/><text x="199" y="{y(v)+6}" text-anchor="end">{v}</text>')
    for j in range(5):
        x = 216 + 175.5*j
        svg.append(f'<path d="M{x} {top}v105" stroke="#d2dee0"/>')
        if i == 2:
            svg.append(f'<text x="{x}" y="506" text-anchor="middle">{j/4:g}</text>')
    points = " ".join(f"{216+702*j/200:.2f},{y(fn(j/200)):.2f}" for j in range(201))
    svg.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="4"/>')
svg.append('<text x="568" y="538" text-anchor="middle">归一化时间 t　/　Normalized time</text></g></svg>')
(Path(__file__).resolve().parents[1] / "assets/diagrams/quintic.svg").write_text("\n".join(svg), encoding="utf-8")

