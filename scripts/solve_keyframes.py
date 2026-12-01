"""v2.0 사진형 수직 다관절: scenes/monitor_targets.json(화면 중심 = 눈 높이)의 5개 화면 목표를 수치 역기구학으로 풀어 키프레임에 넣는다.

판정(뒷벽 있는 장면 = 더 엄격한 쪽으로 고른다, 벽 없으면 벽 조건만 빠지므로 그대로 통과):
  벽 80 mm · 책상 50 mm · 팔–모니터 자기 여유 5 mm · 접촉 0 · 관절 한도.
고르는 법:
  - 앉기: 통과하는 서로 다른 해 중 앉기 → 기대기 직선 이동(40등분, 연속 해)이 끝까지 되고, 그다음 숙이기를 가장 많이 따라가는 해.
  - 숙이기(거북목 경고, R-18): 앉기에서 숙이기 목표로 1 %씩 따라가다 여유(추종 몫 3 mm 더)를 못 지키는 점 바로 앞에서 멈춘 자세.
  - 기대기: 앉기 → 기대기 이동의 끝 자세. 서기: 서기 → 앉기 이동이 앉기 키프레임으로 이어지는 해 중 여유 최대(R-05는 앉기 화면을 거쳐 기대기로). 세로: J1~J5가 앉기와 가장 가까운 해.
결과: 키프레임 qpos·ctrl, scenes/lean_hold.json.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy python scripts/solve_keyframes.py
"""
from __future__ import annotations

import json
import re

import mujoco
import numpy as np

import armlib as A
import vertical_kin as VK

TARGETS = json.load(open(A.ROOT / "scenes" / "monitor_targets.json", encoding="utf-8"))["targets"]


def margin(m, d, q, key, keep=0.0):
    kid = m.key(key).id
    d.qpos[:] = A.q7(q)
    d.mocap_pos[:] = m.key_mpos[kid].reshape(-1, 3)
    d.mocap_quat[:] = m.key_mquat[kid].reshape(-1, 4)
    mujoco.mj_forward(m, d)
    lo, hi = A.act_range(m)[:, 0], A.act_range(m)[:, 1]
    cl = A.clearances(m, d)
    sc = A.self_clearance(m, d) * 1000
    if np.any(q < lo - 1e-9) or np.any(q > hi + 1e-9):
        return -998.0, cl, sc
    if d.ncon:
        return -999.0, cl, sc
    return min(cl["wall_mm"] - 80, cl["desk_mm"] - 50, sc - 5) - keep, cl, sc


def T(key):
    return np.array(TARGETS[key]["center"]), np.array(TARGETS[key]["R"])


def slerp_target(a, b, s):
    pa, Ra = (T(a) if isinstance(a, str) else a)
    pb, Rb = (T(b) if isinstance(b, str) else b)
    return (1 - s) * pa + s * pb, A.slerp_R(Ra, Rb, s)


def chain(m, d, key, targets, q0, keep=0.0, stop=True):
    """연속 역기구학으로 따라가기. (마지막 통과 인덱스, 관절 열)"""
    q, qs = np.asarray(q0, float), []
    for j, (p, R) in enumerate(targets):
        q2, err = A.ik(m, d, q, p, R, iters=300)
        if err > 1e-4 or np.abs(q2 - q).max() > 0.35:
            return j - 1, qs
        mg = margin(m, d, q2, key, keep)[0]
        if mg < 0 and stop:
            return j - 1, qs
        qs.append(q2)
        q = q2
    return len(targets) - 1, qs


def solutions(m, key, p=None, R=None, n=80):
    d = mujoco.MjData(m)
    p, R = (T(key) if p is None else (p, R))
    sols = VK.ik_multi(m, p, R, VK.default_seeds(m, n=n))
    out = [(q, margin(m, d, q, key)[0]) for q in sols]
    return sorted(out, key=lambda o: -o[1])


def main():
    m = A.load_model(no_wall=False)
    d = mujoco.MjData(m)
    seat = [o for o in solutions(m, "seated") if o[1] >= 0]
    assert seat, "앉기 해 없음"
    to_recl = [slerp_target("seated", "reclined", k / 40) for k in range(41)]
    to_lean = [slerp_target("seated", "lean_forward", k / 100) for k in range(101)]
    best = None
    for q, mg in seat:
        jp, path = chain(m, d, "reclined", to_recl, q)
        jl, lean = chain(m, d, "lean_forward", to_lean, q, keep=3.0)
        sc = (jp == 40, jl)
        print(f"앉기 해 여유 {mg:5.1f} mm · 기대기 이동 {'통과' if jp == 40 else f'{jp / 40 * 100:.0f}%에서 막힘'} · 숙이기 {max(jl, 0)}%")
        if best is None or sc > best[0]:
            best = (sc, q, path, lean, jl)
    _, q_seat, path, lean, jl = best
    pick = {"seated": q_seat, "reclined": path[-1] if len(path) == 41 else max(solutions(m, "reclined"), key=lambda o: o[1])[0]}
    pick["lean_forward"] = lean[-1] if lean else q_seat
    frac = max(jl, 0) / 100
    # 서기: 서기 → 앉기 화면 직선 이동이 끝까지 되고 그 끝이 앉기 키프레임과 같은 해(같은 갈래) 중 여유가 가장 큰 것.
    # R-05(서기 → 기대기)는 서기 → 앉기 화면 → 기대기 두 구간으로 간다(서기 → 기대기 직선은 두 갈래 모두 책상·벽 1 mm 모자람)
    stand = [o for o in solutions(m, "standing") if o[1] >= 0]
    to_seat = [slerp_target("standing", "seated", k / 40) for k in range(41)]
    good = []
    for o in stand:
        j, qs = chain(m, d, "seated", to_seat, o[0])
        if j == 40 and np.abs(qs[-1] - q_seat).max() < 0.05:
            good.append(o)
    print(f"서기 해 {len(stand)}개 중 서기 → 앉기 이동이 앉기 키프레임으로 이어지는 해 {len(good)}개")
    pick["standing"] = (good or stand or solutions(m, "standing"))[0][0]
    port = [o for o in solutions(m, "portrait") if o[1] >= 0] or solutions(m, "portrait")
    pick["portrait"] = min(port, key=lambda o: np.abs(o[0][:5] - q_seat[:5]).max() - 0.001 * o[1])[0]
    s = open(A.SCENE, encoding="utf-8").read()
    for k, q in pick.items():
        mg, cl, sc = margin(m, d, q, k)
        print(f"{k:13s} 여유 {mg:6.1f} mm · 벽 {cl['wall_mm']:.0f} · 책상 {cl['desk_mm']:.0f} · 자기 {sc:.1f} · q(°) {np.round(np.degrees(q)).tolist()}")
        q_ = " ".join(f"{x:.4f}" for x in q)
        s = re.sub(rf'(<key name="{k}"\s+qpos=")[^"]*("\s+ctrl=")[^"]*(")', rf"\g<1>{q_}\g<2>{q_}\g<3>", s)
    open(A.SCENE, "w", encoding="utf-8").write(s)
    json.dump({"lean_hold_fraction": round(frac, 3)}, open(A.ROOT / "scenes" / "lean_hold.json", "w"))
    print(f"숙이기: 목표의 {frac * 100:.0f}% 지점에서 멈춤(거북목 경고)")


if __name__ == "__main__":
    main()
