"""v2.1 화면 목표: 화면 법선 = 얼굴(머리) 정면 방향, 화면 중심 = 시선선(눈에서 얼굴 정면으로 뻗은 선) 위.

주인 결정(v2.1): 기대기처럼 머리가 뒤로 기울면 화면도 그만큼 기울인다(숙이기·서기도 같은 규칙). 눈–화면 거리는 v2.0 목표 그대로.
자세마다 (키프레임 사람 자세 그대로)
  - 눈 = eye_center 사이트, 얼굴 정면 f = user_head 몸체의 +y(머리 피치만큼 위·아래로 기움)
  - 화면 중심 = 눈 + 거리 · f, 화면 로컬 +y = f(화면 앞 −y가 얼굴을 봄), 로컬 x = 수평, z = x × y
  - 세로(portrait)는 같은 자리에서 화면 법선 둘레 90°(v2.0과 같은 쪽)
머리 피치 0이면 v2.0(화면 중심 = 눈 높이, 기울기 0)과 같다. v2.0 목표는 scenes/history/monitor_targets_v20_level.json.

실행: uv run --with mujoco==4.0.1 --with numpy python scripts/make_targets.py
"""
import json
import math

import mujoco
import numpy as np

import armlib as A

SRC = A.ROOT / "scenes" / "history" / "monitor_targets_v20_level.json"


def main():
    old = json.load(open(SRC, encoding="utf-8"))["targets"]
    m = A.load_model()
    d = mujoco.MjData(m)
    out = {}
    print("| 자세 | 머리 피치(+ 위) | 눈 (y, z) m | 거리 mm | 화면 중심 z v2.0 → v2.1 | 화면 틸트 v2.0 → v2.1 |\n|---|---|---|---|---|---|")
    for key, t in old.items():
        A.reset_to_key(m, d, key)
        eye = d.site_xpos[m.site("eye_center").id].copy()
        f = d.xmat[m.body("user_head").id].reshape(3, 3)[:, 1].copy()
        f /= np.linalg.norm(f)
        c0, R0 = np.array(t["center"]), np.array(t["R"])
        dist = float(np.linalg.norm(c0 - eye))
        c = eye + dist * f
        x = np.cross(f, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        if x[0] < 0:
            x = -x
        R = np.stack([x, f, np.cross(x, f)], 1)
        if key == "portrait":
            ang = math.pi / 2 if abs(A.roll_about_normal(np.eye(3), math.pi / 2)[2, 0] - R0[2, 0]) < 0.5 else -math.pi / 2
            R = A.roll_about_normal(R, ang)
        out[key] = {"center": c.round(6).tolist(), "R": R.round(6).tolist()}
        pitch = math.degrees(math.atan2(f[2], math.hypot(f[0], f[1])))
        print(f"| {key} | {pitch:+.1f}° | {eye[1]:.3f}, {eye[2]:.3f} | {dist * 1000:.0f} | {c0[2]:.3f} → {c[2]:.3f} | 0° → {pitch:+.1f}° |")
    json.dump({"note": "v2.1: 화면 법선 = 얼굴 정면, 화면 중심 = 시선선 위(거리는 v2.0 그대로). make_targets.py",
               "targets": out}, open(A.ROOT / "scenes" / "monitor_targets.json", "w"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
