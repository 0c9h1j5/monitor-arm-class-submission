"""v1.9 설계 1단계: 아래팔(La) ≈ 윗팔(Lp) 후보를 같은 기준으로 빠르게 본다 (확정 장면은 바꾸지 않는다).

- 장면 scenes/monitor_arm.xml을 글자 치환으로 La·Lp·머리 팔 c만 바꾼 변형 장면을 메모리에서 만든다
  (모듈·하우징·쿠션·관절 한도·5개 화면 목표는 그대로).
- 자세마다 닫힌 해 역기구학(팔꿈치 두 해, desker_kin.ik)으로 풀고 solve_keyframes와 같은 여유 기준을 본다:
  벽 80 mm, 책상 50 mm, 팔–모니터 자기 여유 5 mm, 접촉 0, 관절 한도. 팔꿈치 접힘 방향(J2 부호)은 앉기와 같게.
- 서기: 모션데스크가 Δ 올라간다고 보고(책상·물품·베이스·사람이 같이 Δ), 화면 목표를 책상 기준으로 Δ 내려 푼다.
  Δ는 5 mm 단위로 가장 작은 값.
- 숙이기: 앉기 → 숙이기 목표로 1 %씩 따라가다 여유(추종 몫 3 mm 더)를 못 지키는 점 앞에서 멈춤(거북목 경고, R-18). 그 자리 눈–화면 거리.
- 세로 피벗: 앉기 화면을 피벗 높이(1.254 + 0.006 m)로 올린 뒤 화면 법선 둘레 0 → 90°를 5°마다 풀어 최소 여유.
- 모듈: 모니터 10 kg 변형 장면에서 관절 관성 M_jj(5개 자세 최대)와 J3 스프링 1 kg 오차 토크(= 9.81 × Lp).

실행: uv run --with mujoco==4.0.1 --with numpy --with matplotlib python docs/compare/v19/design_v19.py
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "scripts" / "history"))  # v2.0: desker_kin은 이력 폴더로 옮김
import armlib as A  # noqa: E402
import desker_kin as K  # noqa: E402

TARGETS = json.load(open(ROOT / "scenes" / "monitor_targets.json", encoding="utf-8"))["targets"]
BASE = A.SCENE.read_text(encoding="utf-8")
EYE_KEY = {"seated": "seated", "lean_forward": "lean_forward", "reclined": "reclined", "standing": "standing", "portrait": "portrait"}


def _rep(s: str, a: str, b: str) -> str:
    assert s.count(a) == 1, (a, s.count(a))
    return s.replace(a, b)


def variant_xml(La: float, Lp: float, c: float, monitor_kg: float = 6.0, b: float = 0.095, bx: float = 0.0) -> str:
    s = BASE
    s = _rep(s, '<body name="arm_base" pos="0 0.32 0.72">', f'<body name="arm_base" pos="{bx:.4f} 0.32 0.72">')  # 클램프 옆 위치
    k = Lp / 0.57
    s = _rep(s, '<body name="j2_link" pos="0.21 0 0"', f'<body name="j2_link" pos="{La:.4f} 0 0"')
    s = _rep(s, 'name="lower_arm" type="box" pos="0.105 0 -0.070" size="0.065 0.022 0.012" mass="0.55"',
             f'name="lower_arm" type="box" pos="{La / 2:.4f} 0 -0.070" size="{La / 2 - 0.04:.4f} 0.022 0.012" mass="{0.55 * La / 0.21:.3f}"')
    s = _rep(s, 'fromto="0.090 0 0.010 0.480 0 0.010" size="0.012" mass="0.22"',
             f'fromto="0.090 0 0.010 {Lp - 0.09:.4f} 0 0.010" size="0.012" mass="{0.22 * k:.3f}"')
    s = _rep(s, 'fromto="0.480 0 0.010 0.540 0 0.020"', f'fromto="{Lp - 0.09:.4f} 0 0.010 {Lp - 0.03:.4f} 0 0.020"')
    s = _rep(s, 'fromto="0.05 0 -0.020 0.540 0 -0.020" size="0.012" mass="0.30"',
             f'fromto="0.05 0 -0.020 {Lp - 0.03:.4f} 0 -0.020" size="0.012" mass="{0.30 * k:.3f}"')
    s = _rep(s, 'fromto="0.07 0.026 -0.005 0.330 0.026 -0.005"', f'fromto="0.07 0.026 -0.005 {0.07 + 0.26 * k:.4f} 0.026 -0.005"')
    s = _rep(s, '<body name="head_post" pos="0.57 0 0"', f'<body name="head_post" pos="{Lp:.4f} 0 0"')
    sg, cc = (1.0 if c >= 0 else -1.0), abs(c)  # c < 0: 머리 팔을 반대쪽(화면 +x 쪽)으로
    if cc >= 0.20:  # 지금 배치: 머리 팔 끝 안쪽에 J5 모터(틸트 축과 같은 축)
        ha = (cc - 0.136) / 2
        j5x = cc - 0.10
    else:  # 짧은 머리(v1.9 후보): J5 모터를 틸트 요크 바깥쪽에 두고 머리 팔은 J4 허브 → 요크까지만
        ha = max(cc / 2, 0.012)
        j5x = cc + 0.062
    s = _rep(s, 'name="head_arm" type="box" pos="0.112 0 0" size="0.112 0.016 0.010" mass="0.30"',
             f'name="head_arm" type="box" pos="{sg * ha:.4f} 0 0" size="{ha:.4f} 0.016 0.010" mass="{0.30 * ha / 0.112:.3f}"')
    s = _rep(s, 'name="j5_housing" type="cylinder" pos="0.260 0 0"', f'name="j5_housing" type="cylinder" pos="{sg * j5x:.4f} 0 0"')
    s = _rep(s, '<body name="monitor_mount" pos="0 -0.095 0"', f'<body name="monitor_mount" pos="0 {-b:.4f} 0"')
    s = _rep(s, '<body name="j5_tilt" pos="0.36 -0.0 0"', f'<body name="j5_tilt" pos="{c:.4f} -0.0 0"')
    if cc < 0.20:  # 짧은 머리는 접힘이 J1·J2·J4 ±180° 근처에 온다. 0점은 설계 때 옮기므로 여기선 열어 두고 쓰는 범위를 표에 적는다
        for jn, old in (("j1_base_yaw", "-3.05 3.05"), ("j2_elbow_yaw", "-3.05 3.05"), ("j4_swivel_yaw", "-1.5708 1.5708")):
            s = _rep(s, f'name="{jn}" type="hinge" axis="0 0 1" range="{old}"', f'name="{jn}" type="hinge" axis="0 0 1" range="-3.1416 3.1416"')
    if abs(monitor_kg - 6.0) > 1e-9:
        s = _rep(s, 'size="0.305 0.015 0.18"\n                            mass="5.7"',
                 f'size="0.305 0.015 0.18"\n                            mass="{monitor_kg - 0.3:.3f}"')
    return s


def model(La, Lp, c, kg=6.0, b=0.095, bx=0.0) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(variant_xml(La, Lp, c, kg, b, bx).replace('file="', f'file="{A.SCENE.parent}/'))


def set_pose(m, d, q, key, dz=0.0):
    kid = m.key(key).id
    d.qpos[:] = A.q7(q)
    mp = m.key_mpos[kid].reshape(-1, 3).copy()
    mp[:, 2] -= dz
    d.mocap_pos[:] = mp
    d.mocap_quat[:] = m.key_mquat[kid].reshape(-1, 4)
    mujoco.mj_forward(m, d)


def judge(m, d, q, key, dz=0.0, keep=0.0):
    """여유(mm, 음수면 모자람)와 세부. 한도 밖이면 -998, 접촉이면 -999."""
    lo, hi = A.act_range(m)[:, 0], A.act_range(m)[:, 1]
    inside = bool(np.all(q >= lo - 1e-9) and np.all(q <= hi + 1e-9))
    set_pose(m, d, q, key, dz)
    cl = A.clearances(m, d)
    sc, pair = A.self_clearance(m, d, detail=True)
    sc *= 1000
    if not inside:
        over = float(np.max(np.maximum(lo - q, q - hi)))
        return -998.0, dict(wall=cl["wall_mm"], desk=cl["desk_mm"], self=sc, pair=pair, why=f"관절 한도 {math.degrees(over):+.0f}°")
    if d.ncon:
        return -999.0, dict(wall=cl["wall_mm"], desk=cl["desk_mm"], self=sc, pair=pair, why="접촉")
    terms = {"벽": cl["wall_mm"] - 80 - keep, "책상": cl["desk_mm"] - 50 - keep, "자기": sc - 5 - keep}
    why = min(terms, key=terms.get)
    return terms[why], dict(wall=cl["wall_mm"], desk=cl["desk_mm"], self=sc, pair=pair, why=why, wall_geom=cl["wall_geom"])


def solve(m, d, g, key, p, R, sign=None, dz=0.0, keep=0.0, q_near=None):
    sols, _ = K.ik(g, p - np.array([0, 0, dz]), R)
    out = []
    for q in sols:
        if sign is not None and np.sign(q[1]) != sign:
            continue
        mg, info = judge(m, d, q, key, dz, keep)
        out.append((mg, q, info))
    if not out:
        return None
    if q_near is not None:  # 연속 경로: 가까운 해
        return min(out, key=lambda o: np.max(np.abs(o[1][:5] - q_near[:5])))
    return max(out, key=lambda o: o[0])


def slerp(pa, Ra, pb, Rb, s):
    qa, qb = np.zeros(4), np.zeros(4)
    mujoco.mju_mat2Quat(qa, Ra.flatten())
    mujoco.mju_mat2Quat(qb, Rb.flatten())
    if qa @ qb < 0:
        qb = -qb
    w = np.arccos(np.clip(qa @ qb, -1, 1))
    q = qa if w < 1e-9 else (np.sin((1 - s) * w) * qa + np.sin(s * w) * qb) / np.sin(w)
    Rm = np.zeros(9)
    mujoco.mju_quat2Mat(Rm, q / np.linalg.norm(q))
    return (1 - s) * pa + s * pb, Rm.reshape(3, 3)


def T(key):
    return np.array(TARGETS[key]["center"]), np.array(TARGETS[key]["R"])


def evaluate(La, Lp, c, full=True, b=0.095, bx=0.0) -> dict:
    m = model(La, Lp, c, b=b, bx=bx)
    d = mujoco.MjData(m)
    g = K.geometry(m)
    res = {"La": La, "Lp": Lp, "c": c, "b": b, "bx": bx, "ratio": La / Lp, "total": La + Lp + c}
    # 앉기: 두 해 중 여유 큰 쪽 → 팔꿈치 방향 고정
    best = solve(m, d, g, "seated", *T("seated"))
    if best is None:
        res["seated"] = None
        res["ok"] = False
        return res
    sign = float(np.sign(best[1][1]))
    res["sign"] = sign
    poses = {}
    for key in ("seated", "reclined", "portrait"):
        o = solve(m, d, g, key, *T(key), sign=sign)
        poses[key] = None if o is None else dict(margin=o[0], q=o[1].tolist(), **o[2])
    # 서기: 모션데스크 상승 Δ
    stand = None
    for i in range(0, 81):
        dz = 0.005 * i
        o = solve(m, d, g, "standing", *T("standing"), sign=sign, dz=dz)
        if o is not None and o[0] >= 0:
            stand = dict(rise_mm=dz * 1000, margin=o[0], q=o[1].tolist(), dz=dz, **o[2])
            break
    poses["standing"] = stand
    # 숙이기: 거북목 경고 정지 위치
    ps, Rs = T("seated")
    pl, Rl = T("lean_forward")
    hold = None
    s = 0.0
    while s <= 1.0 + 1e-9:
        p, R = slerp(ps, Rs, pl, Rl, s)
        o = solve(m, d, g, "lean_forward", p, R, sign=sign, keep=3.0)
        if o is None or o[0] < 0:
            break
        hold = (s, o)
        s += 0.01
    if hold:
        set_pose(m, d, hold[1][1], "lean_forward")
        pm = A.pose_metrics(m, d)
        poses["lean_forward"] = dict(frac=hold[0], margin=hold[1][0], q=hold[1][1].tolist(), eye_mm=pm["dist_m"] * 1000, **hold[1][2])
        # 멈춘 다음 점이 왜 막혔나
        p, R = slerp(ps, Rs, pl, Rl, min(1.0, hold[0] + 0.01))
        o = solve(m, d, g, "lean_forward", p, R, sign=sign, keep=3.0)
        poses["lean_forward"]["stop_why"] = "목표 도달" if hold[0] >= 1.0 - 1e-9 else ("해 없음" if o is None else o[2]["why"])
    else:
        poses["lean_forward"] = None
    # 세로 피벗: 앉기 화면을 피벗 높이로 올리고 0 → 90°
    pp = ps.copy()
    pp[2] = A.PIVOT_CENTER_Z + 0.006
    _, Rp = T("portrait")
    ang = 1.0 if np.abs(A.roll_about_normal(Rs, math.pi / 2) - Rp).max() < np.abs(A.roll_about_normal(Rs, -math.pi / 2) - Rp).max() else -1.0
    worst, qn = (1e9, None), None
    for k in range(19):
        R = A.roll_about_normal(Rs, ang * math.radians(5 * k))
        o = solve(m, d, g, "portrait", pp, R, sign=sign, q_near=qn)
        if o is None:
            worst = (-997.0, f"{5 * k}° 해 없음")
            break
        qn = o[1]
        if o[0] < worst[0]:
            worst = (o[0], f"{5 * k}° {o[2]['why']} ({o[2]['pair'] if o[2]['why'] == '자기' else ''})")
    poses["pivot"] = dict(margin=worst[0], where=worst[1])
    res["poses"] = poses
    res["ok"] = all(poses[k] is not None and poses[k]["margin"] >= 0 for k in ("seated", "reclined", "portrait", "pivot")) and stand is not None
    if full and res["ok"]:
        res["torque"] = torque(La, Lp, c, poses, b, bx)
    return res


def torque(La, Lp, c, poses, b=0.095, bx=0.0) -> dict:
    """모니터 10 kg: 5개 자세(숙이기는 정지 자세, 서기는 Δ 내린 자세) 관절 관성 대각 최대, J3 스프링 1 kg 오차 토크."""
    m = model(La, Lp, c, 10.0, b, bx)
    d = mujoco.MjData(m)
    M = np.zeros((m.nv, m.nv))
    mjj = np.zeros(6)
    for key in ("seated", "lean_forward", "reclined", "standing", "portrait"):
        q = np.array(poses[key]["q"])
        set_pose(m, d, q, key)
        mujoco.mj_fullM(m, d, M)
        Mr = A.JC.T @ M @ A.JC
        mjj = np.maximum(mjj, np.diag(Mr))
    return {"Mjj": mjj.tolist(), "j3_spring_err_Nm": 9.81 * Lp, "brake_need_Nm": (mjj * 0.5 / np.array([0.035, 0.028, 0.028, 0.028, 0.028, 0.055])).tolist()}


def main():
    out = {"current": evaluate(0.21, 0.57, 0.36)}
    grid = []
    for La in np.arange(0.26, 0.4401, 0.02):
        for Lp in np.arange(0.30, 0.4801, 0.02):
            if not 0.8 - 1e-9 <= La / Lp <= 1.25 + 1e-9:
                continue
            for c in (0.25, 0.30, 0.36):
                for dbx in (-0.05, 0.0, 0.05):
                    r = evaluate(round(La, 3), round(Lp, 3), c, full=False, bx=round(-c + dbx, 3))
                    grid.append(r)
                    P = r.get("poses") or {}
                    st, lf = P.get("standing"), P.get("lean_forward")
                    print(f"La {La:.2f} Lp {Lp:.2f} c {c:.2f} bx {-c + dbx:+.2f} ok {r['ok']} Δ {st['rise_mm'] if st else None} "
                          f"lean {lf['frac'] if lf else None} piv {P.get('pivot', {}).get('margin')}", flush=True)
    out["grid"] = grid
    json.dump(out, open(HERE / "grid.json", "w"), ensure_ascii=False, indent=1, default=float)


if __name__ == "__main__":
    main()
