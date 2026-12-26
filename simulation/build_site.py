"""将互动演示与必要的资源打包成独立的 GitHub Pages 站点。"""
from pathlib import Path
from urllib.parse import quote
import os
import re
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]


def build(output):
    output.mkdir(parents=True, exist_ok=False)
    source = ROOT / "simulation/index.html"
    repo = os.getenv("GITHUB_REPOSITORY", "2576172800yy-png/CAN-FiveBar")
    ref = os.getenv("GITHUB_SHA", "main")

    # 同步仓库首页和实物图集的展示素材。
    for local in (ROOT / "assets/images").iterdir():
        if local.suffix.lower() in {".jpg", ".png", ".gif"}:
            target = output / "assets/images" / local.name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(local, target)
    shutil.copyfile(ROOT / "assets/videos/成品-首轮绘图.mp4", output / "first-run.mp4")

    def resolve(match):
        path = match[2]
        if path.startswith("#"):
            return match[0]
        local = (source.parent / path).resolve()
        relative = local.relative_to(ROOT).as_posix()
        if not local.is_file():
            raise FileNotFoundError(relative)
        if relative.startswith("assets/"):
            target = output / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(local, target)
            url = quote(relative)
        else:
            url = f"https://github.com/{repo}/blob/{ref}/{quote(relative)}"
        return f'{match[1]}="{url}"'

    page = re.sub(r'(href|src|poster)="([^"]+)"', resolve, source.read_text("utf-8"))
    (output / "index.html").write_text(page, encoding="utf-8")


if __name__ == "__main__":
    build(Path(sys.argv[1] if len(sys.argv) > 1 else "_site"))

