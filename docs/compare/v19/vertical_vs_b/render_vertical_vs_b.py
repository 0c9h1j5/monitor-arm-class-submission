"""수직 다관절(CyboPal형) vs 데스커형 후보 B 보기용 그림. vertical_vs_b.json(solve_vertical.py) 관절각으로 MuJoCo 오프스크린 렌더.

자세마다 두 구조를 나란히(3/4 앞, 모니터 반투명): pose_seated.png · pose_lean.png · pose_reclined.png · pose_standing.png · pose_portrait.png,
모두 한 장 all_poses.png, 옆에서 본 앉기 compare_side_seated.png.
색: 수직 다관절 L1 파랑 · L2 주황 / B 아래팔 파랑 · 윗팔 주황 · 머리 팔 초록. 빨간 라벨 = 클램프(x -250 mm, 책상 뒤 끝).

실행: uv run --with mujoco==4.0.1 --with numpy --with pillow python docs/compare/v19/vertical_vs_b/render_vertical_vs_b.py
"""
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import render_v19 as R  # noqa: E402
import solve_vertical as S  # noqa: E402

RES = json.load(open(HERE / "vertical_vs_b.json", encoding="utf-8"))
V, B = RES["vertical"], RES["B"]
PB = R.P.CANDS["후보 B"]
W, H = R.W, R.H
POSES = [("seated", "앉기"), ("lean_forward", "숙이기(거북목 경고 정지)"), ("reclined", "기대기"), ("standing", "서기"), ("portrait", "세로 피벗")]
CAM = {"34": dict(lookat=[-0.15, 0.18, 1.02], dist=2.0, az=62, el=-30), "side": dict(lookat=[-0.25, 0.0, 1.05], dist=2.2, az=0, el=-4)}


def vbuild(dz):
    m = S.vmodel(dz, W=W, H=H)
    for n, col in (("upper_link", R.LINK_COL["lower"]), ("forearm_link", R.LINK_COL["upper"])):
        g = m.geom(n).id
        m.geom_matid[g] = -1
        m.geom_rgba[g] = [*(np.array(col) / 255), 1]
    for n, a in (("monitor_panel", 0.30), ("monitor_screen", 0.18)):
        g = m.geom(n).id
        if m.geom_matid[g] >= 0:
            m.geom_rgba[g] = m.mat_rgba[m.geom_matid[g]]
            m.geom_matid[g] = -1
        m.geom_rgba[g][3] = a
    return m


def vpose(key):
    v = V.get(key) or V.get(key + "_no_desk")
    if key == "standing" and "standing" not in V:
        v = V["standing_no_desk"]
    return v


def status(v, extra=""):
    if v is None:
        return "해 없음", False
    ok = v["margin"] >= 0 and not v.get("ref_only")
    t = "통과" if ok else ("참고(앉기부터 실패)" if v.get("ref_only") else "실패: " + v["why"])
    return t + extra, ok


def annotate(img, proj, m, d, labels, title, st, ok, dz=0.0, wall=True):
    img = img.convert("RGBA")
    ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
    dr = ImageDraw.Draw(ov)
    f = R.font(22)
    for i, (P_, t, col) in enumerate(labels):
        a = proj(P_)
        R.tag(dr, a, t, col, f, anchor_xy=a, at=(30, 80 + 50 * i))
    e0, e1 = proj(np.array([-0.6, 0.35, 0.72 + dz])), proj(np.array([0.6, 0.35, 0.72 + dz]))
    dr.line([e0, e1], fill=(210, 30, 30), width=3)
    dr.rectangle((0, 0, W, 44), fill=(255, 255, 255, 220))
    dr.text((14, 8), title, font=R.font(24), fill=(20, 20, 20))
    dr.rectangle((0, H - 40, W, H), fill=(255, 255, 255, 220))
    dr.text((14, H - 34), st, font=R.font(20), fill=(20, 110, 40) if ok else (190, 30, 30))
    return Image.alpha_composite(img, ov).convert("RGB")


def render_vertical(key, view):
    v = vpose(key)
    dz = v.get("dz", 0.0)
    m = vbuild(dz)
    import mujoco
    d = mujoco.MjData(m)
    d.qpos[:] = v["q"]
    S.set_mocap(m, d, key, dz)
    mujoco.mj_forward(m, d)
    img, pj = R.render(m, d, R.cam(**{**CAM[view], "lookat": np.array(CAM[view]["lookat"]) + [0, 0, dz]}))
    x = lambda b: d.xpos[m.body(b).id].copy()
    labels = [((x("arm_upper") + x("arm_forearm")) / 2, "L1 400 mm", R.LINK_COL["lower"]),
              ((x("arm_forearm") + x("wrist_yaw_body")) / 2, "L2 360 mm", R.LINK_COL["upper"]),
              (x("arm_base"), "클램프 x -250 mm", (180, 30, 30))]
    extra = ""
    if key == "standing":
        extra = " · 모션데스크 없음" if "standing" not in V else f" · 모션데스크 +{v['rise_mm']:.0f} mm"
    if key == "lean_forward" and "frac" in v:
        extra = f" · 목표의 {v['frac'] * 100:.0f}%"
    st, ok = status(v, extra + (f" · 벽 {v['wall']:.0f} mm" if "wall" in v and v["margin"] >= 0 else ""))
    return annotate(img, pj, m, d, labels, f"수직 다관절 6축 · {dict(POSES)[key]}", st, ok, dz)


def render_b(key, view):
    v = B[key]
    dz = v.get("dz", 0.0)
    m = R.build(PB, dz)
    d = R.pose(m, v["q"], key)
    img, pj = R.render(m, d, R.cam(**{**CAM[view], "lookat": np.array(CAM[view]["lookat"]) + [0, 0, dz]}))
    x = lambda b: d.xpos[m.body(b).id].copy()
    low = np.array([0, 0, -0.07])
    labels = [((x("j1_link") + low + x("j2_link") + low) / 2, "아래팔 340 mm", R.LINK_COL["lower"]),
              ((x("j2_link") + x("head_post")) / 2, "윗팔 380 mm", R.LINK_COL["upper"]),
              ((x("j4_swivel") + x("j5_tilt")) / 2, "머리 팔 300 mm", R.LINK_COL["head"]),
              (x("arm_base"), "클램프 x -250 mm", (180, 30, 30))]
    extra = f" · 모션데스크 +{v['rise_mm']:.0f} mm" if key == "standing" else (f" · 목표의 {v['frac'] * 100:.0f}%" if key == "lean_forward" else "")
    st, ok = status(v, extra + f" · 벽 {v['wall']:.0f} mm")
    return annotate(img, pj, m, d, labels, f"데스커형 후보 B · {dict(POSES)[key]}", st, ok, dz)


def main():
    rows = []
    for key, _ in POSES:
        pair = R.grid([render_vertical(key, "34"), render_b(key, "34")], 2)
        pair.save(HERE / f"pose_{key.replace('_forward', '')}.png", optimize=True)
        rows.append(pair)
        print("saved", key, flush=True)
    all_ = Image.new("RGB", (2 * W, len(rows) * H), (255, 255, 255))
    for i, r in enumerate(rows):
        all_.paste(r, (0, i * H))
    all_.resize((W, len(rows) * H // 2)).save(HERE / "all_poses.png", optimize=True)
    R.grid([render_vertical("seated", "side"), render_b("seated", "side")], 2).save(HERE / "compare_side_seated.png", optimize=True)
    print("saved side")


if __name__ == "__main__":
    main()
