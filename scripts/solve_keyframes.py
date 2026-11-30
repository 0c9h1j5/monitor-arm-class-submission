"""데스커형 전동 6관절: scenes/monitor_targets.json의 5개 화면 목표를 역기구학으로 풀어 키프레임에 넣는다.

자세마다 임의 시작점에서 역기구학을 여러 번 풀고, 벽 80 mm·책상 50 mm·자기 여유 5 mm·접촉 0 여유가
가장 큰 해를 고른다. 세로 피벗이 J6(360도)만으로 되도록 seated와 portrait는 J1~J5가 가까운 해를 짝지어 고른다.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy python scripts/solve_keyframes.py
"""
from __future__ import annotations

import json
import re

import mujoco
import numpy as np

import armlib as A
import desker_kin as K

TARGETS = json.load(open(A.ROOT / "scenes" / "monitor_targets.json", encoding="utf-8"))["targets"]


def margin(m, d, q, key):
    kid = m.key(key).id
    d.qpos[:] = A.q7(q)
    d.mocap_pos[:] = m.key_mpos[kid].reshape(-1, 3)
    d.mocap_quat[:] = m.key_mquat[kid].reshape(-1, 4)
    mujoco.mj_forward(m, d)
    cl = A.clearances(m, d)
    sc = A.self_clearance(m, d) * 1000
    mg = min(cl["wall_mm"] - 80, cl["desk_mm"] - 50, sc - 5) if d.ncon == 0 else -999.0
    return mg, cl, sc


def slerp_target(a: str, b: str, s: float):
    """두 화면 목표 사이: 중심은 직선, 자세는 쿼터니언 slerp."""
    pa, pb = np.array(TARGETS[a]["center"]), np.array(TARGETS[b]["center"])
    qa, qb = np.zeros(4), np.zeros(4)
    mujoco.mju_mat2Quat(qa, np.array(TARGETS[a]["R"]).flatten())
    mujoco.mju_mat2Quat(qb, np.array(TARGETS[b]["R"]).flatten())
    if qa @ qb < 0:
        qb = -qb
    w = np.arccos(np.clip(qa @ qb, -1, 1))
    q = qa if w < 1e-9 else (np.sin((1 - s) * w) * qa + np.sin(s * w) * qb) / np.sin(w)
    Rm = np.zeros(9)
    mujoco.mju_quat2Mat(Rm, q / np.linalg.norm(q))
    return (1 - s) * pa + s * pb, Rm.reshape(3, 3)


def lean_hold(m, sign: float, step: float = 0.01, keep: float = 3.0):
    """숙이기(v1.3, 거북목 경고): 앉기 화면 목표에서 숙이기 목표 쪽으로 따라가다
    벽 80 mm·책상 50 mm·자기 여유 5 mm·관절 한도를 (추종 오차 몫 keep mm를 더해) 처음 못 지키는 점 바로 앞에서 멈춘 자세. (s, q, 판정)"""
    last = None
    s = 0.0
    while s <= 1.0 + 1e-9:
        p, Rm = slerp_target("seated", "lean_forward", s)
        out = [o for o in solutions(m, "lean_forward", p, Rm) if np.sign(o[0][1]) == sign and o[1] >= keep]  # 추종 오차 몫 3 mm 더
        if not out:
            break
        last = (s, out[0])
        s += step
    return last


def solutions(m, key, p=None, R=None):
    """닫힌 해 역기구학(팔꿈치 두 해)을 장면에서 판정해 여유 순으로. p·R을 주면 그 화면 목표로."""
    d = mujoco.MjData(m)
    g = K.geometry(m)
    p = np.array(TARGETS[key]["center"]) if p is None else p
    R = np.array(TARGETS[key]["R"]) if R is None else R
    sols, H = K.ik(g, p, R)
    out = []
    lo, hi = A.act_range(m)[:, 0], A.act_range(m)[:, 1]
    for q in sols:
        inside = bool(np.all(q >= lo - 1e-9) and np.all(q <= hi + 1e-9))
        mg, cl, sc = margin(m, d, q, key)
        out.append((q, mg if inside else -998.0, cl["wall_mm"], cl["desk_mm"], sc, cl["wall_geom"], inside))
    return sorted(out, key=lambda o: -o[1])


def main():
    m = A.load_model()
    sols = {k: solutions(m, k) for k in A.POSES}
    for k, v in sols.items():
        for o in v:
            print(f"{k:12s} 여유 {o[1]:6.0f} | 벽 {o[2]:5.0f} mm({o[5]}) · 책상 {o[3]:4.0f} · 자기 {o[4]:4.0f} · 한도 안 {o[6]} | q {np.round(o[0], 2).tolist()}")
    sols = {k: [o for o in v if o[1] >= -0.5] for k, v in sols.items()}
    pick = {k: v[0][0] for k, v in sols.items() if v}
    # 팔꿈치 접힘 방향(J2 부호)을 seated와 같은 해로 맞춘다: 자세를 오갈 때 팔꿈치가 반대로 뒤집히지 않게
    if "seated" in pick:
        sg = np.sign(pick["seated"][1])
        for k, v in sols.items():
            same = [o for o in v if np.sign(o[0][1]) == sg]
            if same:
                pick[k] = same[0][0]
    # 숙이기: 목표까지 못 가면(벽·자기 충돌·한도) 갈 수 있는 끝에서 멈추고 거북목 경고(R-18)
    if "seated" in pick:
        hold = lean_hold(m, np.sign(pick["seated"][1]))
        if hold and (hold[0] < 1.0 - 1e-9 or "lean_forward" not in pick):
            pick["lean_forward"] = hold[1][0]
            print(f"숙이기: 목표의 {hold[0] * 100:.0f}% 지점에서 멈춤(여유 {hold[1][1]:.0f} mm), 나머지는 거북목 경고")
            json.dump({"lean_hold_fraction": round(hold[0], 3)}, open(A.ROOT / "scenes" / "lean_hold.json", "w"))
    # 세로 피벗: portrait 해 중 seated와 J1~J5가 가장 가까운 것
    if sols["portrait"] and "seated" in pick:
        qs = pick["seated"]
        best = min(sols["portrait"], key=lambda o: np.max(np.abs(o[0][:5] - qs[:5])) - 0.001 * o[1])
        pick["portrait"] = best[0]
    s = open(A.SCENE, encoding="utf-8").read()
    for k, q in pick.items():
        q7_ = " ".join(f"{x:.4f}" for x in A.q7(q))
        q6_ = " ".join(f"{x:.4f}" for x in q)
        s = re.sub(rf'(<key name="{k}"\s+qpos=")[^"]*("\s+ctrl=")[^"]*(")', rf"\g<1>{q7_}\g<2>{q6_}\g<3>", s)
        print(k, "q =", np.round(q, 3).tolist())
    open(A.SCENE, "w", encoding="utf-8").write(s)


if __name__ == "__main__":
    main()
