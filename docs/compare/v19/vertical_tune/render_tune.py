"""다듬은 수직 다관절 후보 vs 데스커형 B 보기용 그림(판정 아님, tune_results.json 관절각).

실행(벽 있음·없음은 장면이 달라 따로 돈다):
  uv run --with mujoco==4.0.1 --with numpy --with pillow python docs/compare/v19/vertical_tune/render_tune.py wall
  uv run --with mujoco==4.0.1 --with numpy --with pillow python docs/compare/v19/vertical_tune/render_tune.py nowall
  uv run --with mujoco==4.0.1 --with numpy --with pillow python docs/compare/v19/vertical_tune/render_tune.py home
나오는 것: {wall,nowall}/pose_*.png(후보 vs B 나란히 3/4 앞) · {wall,nowall}/all_poses.png · {wall,nowall}/compare_side_seated.png · home_pose.png
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "vertical_vs_b"))
MODE = sys.argv[1] if len(sys.argv) > 1 else "wall"
if MODE == "nowall":
    sys.path.insert(0, str(HERE.parent / "center_nowall"))
    import center_v19 as CV  # noqa: E402,F401  (B 장면에서 뒷벽·케이블을 치운다)
import render_v19 as R  # noqa: E402
import render_vertical_vs_b as RV  # noqa: E402
import tune as TU  # noqa: E402

TR = json.load(open(HERE / "tune_results.json", encoding="utf-8"))
W, H = R.W, R.H
PURPLE = (130, 40, 170)
POSES = [("seated", "앉기"), ("lean_forward", "숙이기(거북목 경고 정지)"), ("reclined", "기대기"), ("standing", "서기"), ("portrait", "세로 피벗")]
CAM = RV.CAM


def cand_model(p, wall):
    m = mujoco.MjModel.from_xml_string(TU.xml(p, W, H, wall))
    for n, col in (("upper_link", R.LINK_COL["lower"]), ("forearm_link", R.LINK_COL["upper"]), ("wrist_stem", R.LINK_COL["head"])):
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


def set_pose(m, d, q, key, dz=0.0):
    d.qpos[:] = q
    kid = TU.CUR.key(key).id
    mp = TU.CUR.key_mpos[kid].reshape(-1, 3).copy()
    mp[:, 2] -= dz
    d.mocap_pos[:] = mp
    d.mocap_quat[:] = TU.CUR.key_mquat[kid].reshape(-1, 4)
    mujoco.mj_forward(m, d)


def camera(view, dz):
    c = CAM[view]
    return R.cam(**{**c, "lookat": np.array(c["lookat"]) + [0, 0, -dz]})


def status(v, extra=""):
    if v is None:
        return "해 없음", False
    ok = v["margin"] >= 0
    return ("통과" if ok else "실패: " + v["why"]) + extra, ok


def cand_panel(key, view="34"):
    name = TR["name"]
    p = TR["params"]
    r = TR[MODE]
    v = r.get(key) if key != "standing" or r["standing"]["margin"] >= 0 else r.get("standing_no_desk", r["standing"])
    dz = v.get("dz", 0.0) if v else 0.0
    m = cand_model(p, MODE == "wall")
    d = mujoco.MjData(m)
    set_pose(m, d, v["q"], key, dz)
    # 모션데스크: 그림에서는 화면을 dz만큼 내린 것 = 책상을 dz 올린 것과 같다(사람도 같이 내림)
    img, pj = R.render(m, d, camera(view, dz))
    x = lambda b: d.xpos[m.body(b).id].copy()
    labels = [((x("arm_upper") + x("arm_forearm")) / 2, f"L1 {p['L1'] * 1000:.0f} mm", R.LINK_COL["lower"]),
              ((x("arm_forearm") + x("wrist_yaw_body")) / 2, f"L2 {p['L2'] * 1000:.0f} mm", R.LINK_COL["upper"]),
              ((x("wrist_pitch_body") + x("monitor_mount")) / 2, f"손목 오프셋 {p['w'] * 1000:.0f} mm", R.LINK_COL["head"]),
              (x("arm_base"), f"클램프 x -250 · 어깨 높이 {p['hs'] * 1000:.0f} mm", (180, 30, 30))]
    extra = ""
    if key == "standing":
        extra = " · 모션데스크 없이" if v.get("rise_mm", -1) == 0 else (f" · 모션데스크 +{v['rise_mm']:.0f} mm" if "rise_mm" in v else "")
    if key == "lean_forward" and "frac" in v:
        extra = f" · 목표의 {v['frac'] * 100:.0f}% · 눈–화면 {v.get('eye_mm', 0):.0f} mm"
    if key == "portrait":
        pv = r.get("pivot", {})
        extra = f" · 피벗 0→90° {'통과' if pv.get('margin', -1) >= 0 else '실패: ' + str(pv.get('why'))}"
    extra += f" · 벽 {v['wall']:.0f} mm" if MODE == "wall" and v.get("wall") is not None else f" · 뒤 돌출 {v.get('protr', 0):+.0f} mm"
    st, ok = status(v, extra)
    return RV.annotate(img, pj, m, d, labels, f"{name} · {dict(POSES)[key]} ({'벽 있음' if MODE == 'wall' else '벽 없음'})", st, ok, 0.0)


def b_panel(key, view="34"):
    if MODE == "wall":
        Bp = json.load(open(HERE.parent / "candidates.json", encoding="utf-8"))["후보 B"]["poses"]
    else:
        Bp = json.load(open(HERE.parent / "vertical_vs_b_nowall" / "vertical_vs_b_nowall.json", encoding="utf-8"))["B"]
    v = Bp[key]
    dz = v.get("dz", 0.0)
    PB = dict(R.P.CANDS["후보 B"])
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
    extra += f" · 벽 {v['wall']:.0f} mm" if MODE == "wall" else f" · 뒤 돌출 {v.get('protr', 0):+.0f} mm"
    st, ok = status(v, extra)
    return RV.annotate(img, pj, m, d, labels, f"데스커형 후보 B · {dict(POSES)[key]} ({'벽 있음' if MODE == 'wall' else '벽 없음'})", st, ok, dz)


def main():
    out = HERE / MODE
    if MODE == "home":
        p = TR["params"]
        m = cand_model(p, True)
        d = mujoco.MjData(m)
        set_pose(m, d, np.zeros(6), "seated")
        img, pj = R.render(m, d, R.cam([-0.25, 0.25, 1.05], dist=2.0, az=62, el=-20))
        x = lambda b: d.xpos[m.body(b).id].copy()
        labels = [((x("arm_upper") + x("arm_forearm")) / 2, f"L1 {p['L1'] * 1000:.0f} mm", R.LINK_COL["lower"]),
                  ((x("arm_forearm") + x("wrist_yaw_body")) / 2, f"L2 {p['L2'] * 1000:.0f} mm", R.LINK_COL["upper"]),
                  ((x("wrist_pitch_body") + x("monitor_mount")) / 2, f"손목 오프셋 {p['w'] * 1000:.0f} mm", R.LINK_COL["head"]),
                  (x("arm_base"), f"어깨 높이 {p['hs'] * 1000:.0f} mm · 팔꿈치 옆 오프셋 {p['ox'] * 1000:.0f} mm", (180, 30, 30))]
        RV.annotate(img, pj, m, d, labels, f"{TR['name']} · 홈 자세(6관절 모두 0°)", "보기용: 관절 0점 확인", True).save(HERE / "home_pose.png", optimize=True)
        print("saved home")
        return
    out.mkdir(exist_ok=True)
    rows = []
    for key, _ in POSES:
        pair = R.grid([cand_panel(key), b_panel(key)], 2)
        pair.save(out / f"pose_{key.replace('_forward', '')}.png", optimize=True)
        rows.append(pair)
        print("saved", MODE, key, flush=True)
    all_ = Image.new("RGB", (2 * W, len(rows) * H), (255, 255, 255))
    for i, r in enumerate(rows):
        all_.paste(r, (0, i * H))
    all_.resize((W, len(rows) * H // 2)).save(out / "all_poses.png", optimize=True)
    R.grid([cand_panel("seated", "side"), b_panel("seated", "side")], 2).save(out / "compare_side_seated.png", optimize=True)
    print("saved side")


if __name__ == "__main__":
    main()
