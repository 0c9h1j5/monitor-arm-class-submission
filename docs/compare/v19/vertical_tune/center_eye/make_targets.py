"""새 화면 목표(주인 결정): 모든 자세에서 화면 정중앙 높이 = 눈 높이, 화면이 눈을 정면으로 봄. 눈–화면 거리는 예전 목표 그대로.

예전 목표(scenes/monitor_targets.json)는 상단(웹캠) 높이 기준이라 중심이 눈보다 낮았다. 자세마다
- 눈 = 지금 장면 키프레임의 eye_center 사이트(사람 자세 그대로)
- 거리 d = |예전 화면 중심 − 눈|, 방향 = 눈에서 예전 화면 중심 쪽 수평 방향
- 새 중심 = 눈 + d · 수평 방향(높이는 눈과 같음), 화면 법선은 눈을 향함(수평이라 기울기 0)
- 세로(portrait)는 같은 자리에서 화면 법선 둘레 90°(예전 목표와 같은 쪽).
결과: targets_center.json (monitor_targets.json과 같은 꼴).

실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/vertical_tune/center_eye/make_targets.py
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]
sys.path.insert(0, str(ROOT / "scripts"))
import armlib as A  # noqa: E402

OLD = json.load(open(ROOT / "scenes" / "monitor_targets.json", encoding="utf-8"))["targets"]


def eye_of(m, key):
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    mujoco.mj_forward(m, d)
    return d.site_xpos[m.site("eye_center").id].copy()


def main():
    m = A.load_model()
    out, rows = {}, []
    for key, t in OLD.items():
        c0, R0 = np.array(t["center"]), np.array(t["R"])
        eye = eye_of(m, key)
        dist = float(np.linalg.norm(c0 - eye))
        h = c0 - eye
        h[2] = 0.0
        h /= np.linalg.norm(h)
        c = eye + dist * h
        y = h.copy()  # 화면 로컬 +y = 눈에서 멀어지는 쪽(화면 앞 −y가 눈을 봄)
        x = np.cross(y, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        if x[0] < 0:
            x = -x
        z = np.cross(x, y)
        R = np.stack([x, y, z], 1)
        if key == "portrait":
            ang = np.pi / 2 if np.abs(A.roll_about_normal(np.eye(3), np.pi / 2)[2, 0] - R0[2, 0]) < 0.5 else -np.pi / 2
            R = A.roll_about_normal(R, ang)
        out[key] = {"center": c.round(6).tolist(), "R": R.round(6).tolist()}
        rows.append((key, eye.round(3).tolist(), c0.round(3).tolist(), c.round(3).tolist(), dist))
        print(f"{key:13s} 눈 {np.round(eye, 3).tolist()} 예전 중심 {np.round(c0, 3).tolist()} → 새 중심 {np.round(c, 3).tolist()} "
              f"(높이 {(c[2] - c0[2]) * 1000:+.0f} mm, 거리 {dist * 1000:.0f} mm)")
    json.dump({"note": "화면 정중앙 높이 = 눈 높이, 화면이 눈을 정면으로 봄, 눈–화면 거리는 monitor_targets.json 그대로(v1.9 탐색용, 확정 아님)",
               "targets": out}, open(HERE.parent / "targets_center.json", "w"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
