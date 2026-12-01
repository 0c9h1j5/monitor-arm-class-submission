"""뒷벽 없음: 수직 다관절 vs 후보 B 보기용 그림(vertical_vs_b_nowall.json). 지난번(vertical_vs_b)과 같은 형식·파일 이름.

pose_seated · pose_lean · pose_reclined · pose_standing · pose_portrait.png(두 구조 나란히, 3/4 앞, 모니터 반투명), all_poses.png, compare_side_seated.png.
빨간 선 = 책상 뒤 끝, 보라 라벨 = 뒤 돌출 mm, 빨간 라벨 = 클램프 x −250 mm.

실행: uv run --with mujoco==4.0.1 --with numpy --with pillow python docs/compare/v19/vertical_vs_b_nowall/render_nowall.py
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "vertical_vs_b"))
import solve_nowall as SN  # noqa: E402  (뒷벽·케이블 치운 장면으로 바꿔 둔다)
import render_vertical_vs_b as RV  # noqa: E402

R, S, CV = RV.R, SN.S, SN.CV
RES = json.load(open(HERE / "vertical_vs_b_nowall.json", encoding="utf-8"))
V, B = RES["vertical"], RES["B"]
PB = dict(R.P.CANDS["후보 B"])
PURPLE = (130, 40, 170)
NAMES = dict(RV.POSES)


def status(v, extra):
    if v.get("ref_only"):
        return "참고(앉기부터 기준 밖) · " + v["why"] + extra, False
    ok = v["margin"] >= 0
    return ("통과" if ok else "실패: " + v["why"]) + extra, ok


def cam(view, dz):
    c = RV.CAM[view]
    return R.cam(**{**c, "lookat": np.array(c["lookat"]) + [0, 0, dz]})


def vertical(key, view="34"):
    v = V["standing"] if key == "standing" and "standing" in V else V.get(key) or V["standing_no_desk"]
    dz = v.get("dz", 0.0)
    m = RV.vbuild(dz)
    d = mujoco.MjData(m)
    d.qpos[:] = v["q"]
    S.set_mocap(m, d, key, dz)
    mujoco.mj_forward(m, d)
    img, pj = R.render(m, d, cam(view, dz))
    x = lambda b: d.xpos[m.body(b).id].copy()
    _, info = SN.judge(m, d, np.array(v["q"]), key, dz)
    d.qpos[:] = v["q"]
    mujoco.mj_forward(m, d)
    labels = [((x("arm_upper") + x("arm_forearm")) / 2, "L1 400 mm", R.LINK_COL["lower"]),
              ((x("arm_forearm") + x("wrist_yaw_body")) / 2, "L2 360 mm", R.LINK_COL["upper"]),
              (x("arm_base"), "클램프 x -250 mm", (180, 30, 30)),
              (np.array(info["protr_pt"]), f"뒤 돌출 {info['protr']:+.0f} mm", PURPLE)]
    extra = ""
    if key == "standing":
        extra = " · 모션데스크 없이" if v.get("rise_mm", 0) == 0 else f" · 모션데스크 +{v['rise_mm']:.0f} mm"
    if key == "lean_forward":
        extra = f" · 목표의 {v['frac'] * 100:.0f}% · 눈–화면 {v['eye_mm']:.0f} mm"
    if key == "portrait":
        extra = f" · 피벗 0→90° {'통과' if V['pivot']['margin'] >= 0 else '실패: ' + V['pivot']['why']}"
    st, ok = status(v, extra)
    return RV.annotate(img, pj, m, d, labels, f"수직 다관절 6축 · {NAMES[key]} (뒷벽 없음)", st, ok, dz)


def bside(key, view="34"):
    v = B[key]
    dz = v.get("dz", 0.0)
    m = R.build(PB, dz)
    d = R.pose(m, v["q"], key)
    img, pj = R.render(m, d, cam(view, dz))
    x = lambda b: d.xpos[m.body(b).id].copy()
    pr, _, pt = CV.protrusion(m, d)
    low = np.array([0, 0, -0.07])
    labels = [((x("j1_link") + low + x("j2_link") + low) / 2, "아래팔 340 mm", R.LINK_COL["lower"]),
              ((x("j2_link") + x("head_post")) / 2, "윗팔 380 mm", R.LINK_COL["upper"]),
              ((x("j4_swivel") + x("j5_tilt")) / 2, "머리 팔 300 mm", R.LINK_COL["head"]),
              (x("arm_base"), "클램프 x -250 mm", (180, 30, 30)),
              (pt, f"뒤 돌출 {pr:+.0f} mm", PURPLE)]
    extra = ""
    if key == "standing":
        extra = f" · 모션데스크 +{v['rise_mm']:.0f} mm"
    if key == "lean_forward":
        extra = f" · 목표의 {v['frac'] * 100:.0f}% · 눈–화면 {v['eye_mm']:.0f} mm"
    if key == "portrait":
        extra = f" · 피벗 0→90° {'통과' if B['pivot']['margin'] >= 0 else '실패: ' + B['pivot']['why']}"
    st, ok = status(v, extra)
    return RV.annotate(img, pj, m, d, labels, f"데스커형 후보 B · {NAMES[key]} (뒷벽 없음)", st, ok, dz)


def main():
    rows = []
    for key, _ in RV.POSES:
        pair = R.grid([vertical(key), bside(key)], 2)
        pair.save(HERE / f"pose_{key.replace('_forward', '')}.png", optimize=True)
        rows.append(pair)
        print("saved", key, flush=True)
    W, H = R.W, R.H
    all_ = Image.new("RGB", (2 * W, len(rows) * H), (255, 255, 255))
    for i, r in enumerate(rows):
        all_.paste(r, (0, i * H))
    all_.resize((W, len(rows) * H // 2)).save(HERE / "all_poses.png", optimize=True)
    R.grid([vertical("seated", "side"), bside("seated", "side")], 2).save(HERE / "compare_side_seated.png", optimize=True)
    print("saved side")


if __name__ == "__main__":
    main()
