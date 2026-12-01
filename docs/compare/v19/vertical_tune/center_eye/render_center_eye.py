"""새 목표(화면 중심 = 눈 높이) 보기용 그림.

- seated_old_vs_new.png: 앉기를 옆에서 — V1 예전 목표(상단 기준) · V1 새 목표 · V3 새 목표. 눈 높이선(빨강)과 화면 중심선(파랑).
- grid_wall.png · grid_nowall.png: V3 5자세(3/4 앞, 모니터 반투명).
- video/motion_nowall.mp4 · video/keyframes.png · video/ref_vs_ours.png: V3로 영상 동작(대기 → 다가옴 → 복귀) 다시.

실행: uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python docs/compare/v19/vertical_tune/center_eye/render_center_eye.py
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent.parent))
sys.path.insert(0, str(HERE.parent.parent / "vertical_vs_b"))
sys.argv = [sys.argv[0], "wall"]
import render_tune as RT  # noqa: E402
import render_video as RVID  # noqa: E402
import render_v19 as R  # noqa: E402

CEN = json.load(open(HERE / "center_results.json", encoding="utf-8"))
OLD = json.load(open(HERE.parent / "picks.json", encoding="utf-8"))
V3 = CEN["수직 다관절 V3(새 목표 최근접)"]
V3["name"] = "수직 다관절 V3"
if not V3["wall"].get("lean_forward", {}).get("q"):  # 벽 있음: 이동 되는 앉기 해는 여유 2.8 mm라 숙이기를 시작하자마자 경고 정지
    V3["wall"]["lean_forward"] = dict(V3["wall"]["seated"], margin=-1.0, frac=0.0,
                                      why="앉기 여유 2.8 mm(추종 몫 3 mm 안)라 숙이기 시작 즉시 거북목 경고 정지(0%)")
W, H = R.W, R.H
EYE_Z = 1.20


def side(o, title, sub):
    p = o["params"]
    m = RT.cand_model(p, True)
    d = mujoco.MjData(m)
    RT.set_pose(m, d, o["wall"]["seated"]["q"], "seated")
    img, pj = R.render(m, d, R.cam([-0.15, -0.05, 1.05], dist=2.2, az=180, el=-4))
    img = img.convert("RGB")
    dr = ImageDraw.Draw(img)
    c = d.site_xpos[m.site("monitor_center").id].copy()
    for z, col, t, dy in ((EYE_Z, (210, 30, 30), f"눈 높이 {EYE_Z:.2f} m", -28), (c[2], (30, 90, 220), f"화면 중심 {c[2]:.3f} m", 6)):
        a, b = pj(np.array([0, -0.9, z])), pj(np.array([0, 0.45, z]))
        dr.line([a, b], fill=col, width=3)
        dr.text((min(a[0], b[0]) + 10, a[1] + dy), t, font=R.font(20), fill=col)
    dr.rectangle((0, 0, W, 44), fill=(255, 255, 255))
    dr.text((14, 8), title, font=R.font(24), fill=(20, 20, 20))
    dr.rectangle((0, H - 40, W, H), fill=(255, 255, 255))
    dr.text((14, H - 34), sub, font=R.font(20), fill=(40, 40, 40))
    return img


def main():
    v1_old, v1_new = OLD["수직 다관절 V1(사진형)"], CEN["수직 다관절 V1(사진형)"]
    R.grid([side(v1_old, "V1 · 예전 목표(상단 = 눈 높이 쪽)", "앉기 화면 중심 1.024 m, 눈–화면 614 mm"),
            side(v1_new, "V1 · 새 목표(화면 중심 = 눈 높이)", "앉기 화면 중심 1.200 m(+176 mm), 눈–화면 614 mm"),
            side(V3, "V3 · 새 목표(최근접 후보)", "L1 450 · L2 300 · 어깨 180 · 띄움 100(중심 위 80) mm · 어깨 ±110°")], 3).save(HERE / "seated_old_vs_new.png", optimize=True)
    print("saved seated_old_vs_new")
    RT.TR = V3
    for mode in ("wall", "nowall"):
        RT.MODE = mode
        panels = [RT.cand_panel(k) for k, _ in RT.POSES]
        g = R.grid(panels, 3)
        g.resize((g.width * 2 // 3, g.height * 2 // 3)).save(HERE / f"grid_{mode}.png", optimize=True)
        print("saved grid", mode)
    RVID.TR = V3
    RVID.RT.TR = V3
    RVID.HERE = HERE
    RVID.main()


if __name__ == "__main__":
    main()
