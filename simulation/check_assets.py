"""检查仓库引用、展示资源、模拟数据和 Pages 导出。"""
from html.parser import HTMLParser
import json
from pathlib import Path
import re
import sys
from tempfile import TemporaryDirectory
from urllib.parse import unquote

import geometry_demo as geometry
from build_site import ROOT, build


class Links(HTMLParser):
    def __init__(self):
        super().__init__()
        self.targets = []

    def handle_starttag(self, tag, attrs):
        self.targets.extend(v for k, v in attrs if k in ("href", "src", "poster"))


def references(file, base, published=None):
    text = file.read_text("utf-8")
    parser = Links()
    parser.feed(text)
    if file.suffix == ".md":
        parser.targets.extend(re.findall(r"\]\(([^)]+)\)", text))
    result = []
    for url in parser.targets:
        prefix = "https://2576172800yy-png.github.io/CAN-FiveBar/"
        if published is not None and url.startswith(prefix):
            resource = unquote(url[len(prefix):].split("#")[0]) or "index.html"
            target = (published / resource).resolve()
            if not target.is_relative_to(published) or not target.is_file():
                sys.exit(f"站点缺少资源 {file.name} → {url}")
        if url.startswith(("https://", "#")):
            continue
        path = (file.parent / unquote(url.split("#")[0])).resolve()
        if not path.exists() or not path.is_relative_to(base):
            sys.exit(f"引用无效 {file.name} → {url}")
        relative = path.relative_to(base)
        current = base
        for part in relative.parts:
            if part not in {item.name for item in current.iterdir()}:
                sys.exit(f"路径大小写错误 {file.name} → {url}")
            current = current / part
        result.append(relative.as_posix())
    return result


def main():
    demo = ROOT / "simulation/index.html"
    docs = [*ROOT.glob("*.md"), *(ROOT / "docs").glob("*.md"), demo]
    targets = [target for file in docs for target in references(file, ROOT)]
    for directory in ("assets", "hardware"):
        for file in (ROOT / directory).rglob("*"):
            if file.is_file() and file.relative_to(ROOT).as_posix() not in targets:
                sys.exit(f"未引用素材 {file.name}")
    rows = json.loads(re.search(r"const pathData=(.*?);", demo.read_text("utf-8"))[1])
    step, pairs = geometry.plan(geometry.example()[2])
    if step != 60 or len(rows) != len(pairs):
        sys.exit("模拟时间轴与规划器不一致")
    for i, pair in enumerate(pairs):
        (left, right), pen = geometry.forward(pair)
        expected = [*pair, *(round(v, 6) for p in (left, pen, right) for v in (p.real, p.imag))]
        if rows[i] != expected:
            sys.exit(f"第 {i} 点与模型不一致")
    with TemporaryDirectory() as tmp:
        site = Path(tmp).resolve() / "site"
        build(site)
        references(site / "index.html", site)
        for file in docs:
            references(file, ROOT, site)
    print(f"{len(targets)} 处相对引用，{len(rows)} 个模拟点，站点打包通过")


if __name__ == "__main__":
    main()

