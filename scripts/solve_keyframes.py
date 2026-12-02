"""v2.0 사진형 수직 다관절: scenes/monitor_targets.json(화면 중심 = 눈 높이)의 5개 화면 목표를 수치 역기구학으로 풀어 키프레임에 넣는다.

판정(뒷벽 있는 장면 = 더 엄격한 쪽으로 고른다, 벽 없으면 벽 조건만 빠지므로 그대로 통과):
  벽 80 mm · 책상 50 mm · 팔–모니터 자기 여유 5 mm · 접촉 0 · 관절 한도.
고르는 법:
  - 앉기·기대기·서기(v2.1): 자세 바꿈 이동은 관절 공간 직선. 앉기 → 기대기, 서기 → 앉기, 서기 → 기대기 관절 직선이 모두 여유를 지키는
    조합 중 숙이기를 가장 많이 따라가는 앉기 해.
  - 숙이기(거북목 경고, R-18): 앉기에서 숙이기 목표로 1 %씩 따라가다 여유(추종 몫 3 mm 더)를 못 지키는 점 바로 앞에서 멈춘 자세.
  - 세로: J1~J5가 앉기와 가장 가까운 해.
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


def jpath(m, d, qa, qb, key, n=60):
    """관절 공간 직선 이동(v2.1 자세 바꿈 이동)의 최소 여유. 사람은 도착 자세(key)."""
    return min(margin(m, d, (1 - u) * qa + u * qb, key)[0] for u in np.linspace(0, 1, n + 1))


def main():
    m = A.load_model(no_wall=False)
    d = mujoco.MjData(m)
    # v2.1: 자세 바꿈 이동(앉기 ↔ 기대 눕기 ↔ 서기)은 관절 공간 직선으로 간다. 화면 목표가 얼굴 기울기를 따라가면서
    # 앉기 → 기대기 화면 직선은 팔꿈치 쿠션이 벽 78 mm로 막히지만(20 %), 관절 직선은 모두 20 mm 넘게 남는다
    def ok_or_best(key):
        """여유를 지키는 해. 없으면(v2.5 EV2720S 두께 59.7 mm로 벽 여유가 모자람) 접촉·한도 없는 해 중 여유가 큰 4개를 쓰고 알린다."""
        sols = solutions(m, key)
        good = [o for o in sols if o[1] >= 0]
        if not good:
            good = [o for o in sols if o[1] > -900][:4]
            print(f"경고: {key} 여유를 지키는 해 없음 → 가장 나은 해 여유 {good[0][1]:.1f} mm")
        return good

    seat, recl, stand = ok_or_best("seated"), ok_or_best("reclined"), ok_or_best("standing")
    assert seat and recl and stand, "자세 해 없음"
    to_lean = [slerp_target("seated", "lean_forward", k / 100) for k in range(101)]
    best = None
    for q, mg in seat:
        jl, lean = chain(m, d, "lean_forward", to_lean, q, keep=3.0)
        rr = max(((jpath(m, d, q, r[0], "reclined"), r) for r in recl), key=lambda t: t[0])
        ss = max(((min(jpath(m, d, t[0], q, "seated"), jpath(m, d, t[0], rr[1][0], "reclined")), t) for t in stand), key=lambda t: t[0])
        ok = rr[0] >= min(0, mg) and ss[0] >= min(0, mg)
        print(f"앉기 해 여유 {mg:5.1f} mm · 기대기 관절 이동 여유 {rr[0]:.1f} · 서기 관절 이동 여유 {ss[0]:.1f} · 숙이기 {max(jl, 0)}%")
        sc = (ok, abs(q[1]) <= np.radians(60), jl, min(rr[0], ss[0]))  # 사진형: 윗팔이 서 있는 해(어깨 |J2| ≤ 60°)를 먼저
        if best is None or sc > best[0]:
            best = (sc, q, lean, jl, rr[1][0], ss[1][0])
    _, q_seat, lean, jl, q_recl, q_stand = best
    pick = {"seated": q_seat, "reclined": q_recl, "standing": q_stand}
    pick["lean_forward"] = lean[-1] if lean else q_seat
    frac = max(jl, 0) / 100
    port = [o for o in solutions(m, "portrait") if o[1] >= 0] or [o for o in solutions(m, "portrait") if o[1] > -900]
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
