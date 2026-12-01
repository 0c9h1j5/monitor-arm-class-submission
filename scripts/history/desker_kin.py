"""[이력 v1.8 데스커형 장면용] v2.0 사진형 수직 다관절 장면·armlib과는 맞지 않는다. 지금 판정은 vertical_kin.py · module_sizing_v2.py.

데스커형 전동 6관절 기구학: 표준 DH 표, 정기구학, 닫힌 해 역기구학, MuJoCo 장면과 대조.

관절: J1 베이스 yaw, J2 팔꿈치 yaw, J3 평행사변형 pitch(+ 끝판 종속 관절 -J3), J4 스위블 yaw, J5 틸트 pitch, J6 피벗 roll.
치수는 장면(scenes/monitor_arm.xml)에서 읽는다.

실행 예 (장면과 DH 끝점 대조):
    uv run --with mujoco==4.0.1 --with numpy python scripts/desker_kin.py
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

import armlib as A


def geometry(m: mujoco.MjModel) -> dict:
    base = m.body_pos[m.body("arm_base").id]
    return {
        "B": np.array([base[0], base[1], base[2] + m.body_pos[m.body("j1_link").id][2]]),  # J1 축 위 아래팔 높이 점
        "La": float(m.body_pos[m.body("j2_link").id][0]),
        "Lp": float(m.body_pos[m.body("head_post").id][0]),
        "h": float(m.body_pos[m.body("j4_swivel").id][2]),  # 끝판 축 → 머리 팔(J4 출력 플랜지 위) 높이(v1.4)
        "c": float(m.body_pos[m.body("j5_tilt").id][0]),
        "a5": float(-m.body_pos[m.body("j5_tilt").id][1]),
        "b": float(-m.body_pos[m.body("monitor_mount").id][1]),
        "e": 0.049,  # 롤 축 위 VESA 판 → 화면 중심
    }


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def dh(theta, d, a, alpha):
    """표준 DH 변환 Rz(θ)·Tz(d)·Tx(a)·Rx(α)."""
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1]])


def dh_table(g: dict) -> list[tuple]:
    """(이름, θ 식, d, a, α, θ 오프셋) — θ_i = q_i + 오프셋."""
    return [
        ("J1 베이스 yaw", "q1", 0.0, g["La"], 0.0, 0.0),
        ("J2 팔꿈치 yaw", "q2", 0.0, 0.0, math.pi / 2, 0.0),
        ("J3 평행사변형 pitch", "q3", 0.0, g["Lp"], 0.0, 0.0),
        ("J3' 끝판(종속, = −q3)", "−q3", 0.0, 0.0, -math.pi / 2, 0.0),
        ("J4 스위블 yaw", "q4", g["h"], 0.0, math.pi / 2, -math.pi / 2),
        ("J5 틸트 pitch", "q5", g["c"], 0.0, math.pi / 2, math.pi / 2),
        ("J6 피벗 roll", "q6", -g["b"], 0.0, 0.0, 0.0),
    ]


def fk_dh(g: dict, q) -> tuple[np.ndarray, np.ndarray]:
    """DH로 화면 중심 위치와 자세(장면의 monitor_center 사이트와 같은 축)를 낸다."""
    q1, q2, q3, q4, q5, q6 = q
    th = [q1, q2, q3, -q3, q4, q5, q6]
    T = np.eye(4)
    T[:3, 3] = g["B"]
    for (name, _, d, a, al, off), t in zip(dh_table(g), th):
        T = T @ dh(t + off, d, a, al)
    # DH 끝 좌표계 {6} → 장면 모니터 좌표계(화면이 로컬 -Y)로 바꾸는 고정 회전과 화면 중심 오프셋
    Rtool = T[:3, :3] @ np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]])  # 모니터 x = y6, y = z6, z = x6
    p = T[:3, 3] + Rtool @ np.array([0, -g["e"], 0])
    return p, Rtool


def ik(g: dict, p: np.ndarray, R: np.ndarray):
    """닫힌 해. 화면 자세 R = Rz(ψ)·Rx(t)·Ry(r) 로 나눠 J4~J6, 스위블 점 H로 J1~J3. 팔꿈치 두 해를 돌려준다."""
    t = math.asin(max(-1.0, min(1.0, R[2, 1])))
    psi = math.atan2(-R[0, 1], R[1, 1])
    Ryr = (Rz(psi) @ Rx(t)).T @ R
    r = math.atan2(Ryr[0, 2], Ryr[0, 0])
    O = p - R @ np.array([0, -g["e"], 0])
    T5 = O - Rz(psi) @ Rx(t) @ np.array([0, -g["b"], 0])
    H = T5 - Rz(psi) @ np.array([g["c"], -g["a5"], 0]) - np.array([0.0, 0.0, g["h"]])  # 평행사변형 끝 핀
    dz = H[2] - g["B"][2]
    if abs(dz) > g["Lp"]:
        return [], H
    q3 = math.asin(dz / g["Lp"])
    Lh = g["Lp"] * math.cos(q3)
    D = H[:2] - g["B"][:2]
    rho = float(np.linalg.norm(D))
    La = g["La"]
    cos2 = (rho * rho - La * La - Lh * Lh) / (2 * La * Lh)
    if abs(cos2) > 1:
        return [], H
    sols = []
    for sgn in (1, -1):
        q2 = sgn * math.acos(cos2)
        q1 = math.atan2(D[1], D[0]) - math.atan2(Lh * math.sin(q2), La + Lh * math.cos(q2))
        q4 = psi - q1 - q2 - math.pi  # 머리 0점이 평행사변형 방향과 180도 반대
        wrap = lambda x: (x + math.pi) % (2 * math.pi) - math.pi
        sols.append(np.array([wrap(q1), wrap(q2), q3, wrap(q4), t, wrap(r)]))
    return sols, H


def main():
    m = A.load_model()
    d = mujoco.MjData(m)
    g = geometry(m)
    print("치수", {k: (np.round(v, 3).tolist() if isinstance(v, np.ndarray) else round(v, 3)) for k, v in g.items()})
    print("\n표준 DH (θ_i = q_i + 오프셋, 단위 m·rad)")
    print("| 관절 | θ | d | a | α | θ 오프셋 |")
    for name, th, dd, a, al, off in dh_table(g):
        print(f"| {name} | {th} | {dd:.3f} | {a:.3f} | {math.degrees(al):.0f}° | {math.degrees(off):.0f}° |")
    rng = np.random.default_rng(0)
    lo, hi = A.act_range(m)[:, 0], A.act_range(m)[:, 1]
    ep, er = 0.0, 0.0
    for _ in range(1000):
        q = rng.uniform(lo, hi)
        A.fk(m, d, q)
        p_mj, R_mj = A.site_pose(m, d)
        p_dh, R_dh = fk_dh(g, q)
        ep = max(ep, float(np.linalg.norm(p_mj - p_dh)))
        er = max(er, float(np.abs(R_mj - R_dh).max()))
    print(f"\n임의 자세 1000개: DH 끝점 - MuJoCo 화면 중심 위치 차 최대 {ep * 1000:.4f} mm, 자세 행렬 차 최대 {er:.2e}")
    # 닫힌 해 역기구학 → 정기구학 왕복
    eik = 0.0
    for _ in range(300):
        q = rng.uniform(lo, hi)
        q[4] = rng.uniform(-1.2, 1.2)
        A.fk(m, d, q)
        p, R = A.site_pose(m, d)
        sols, _ = ik(g, p, R)
        for s_ in sols:
            A.fk(m, d, s_)
            p2, R2 = A.site_pose(m, d)
            eik = max(eik, float(np.linalg.norm(p2 - p)))
    print(f"닫힌 해 역기구학 → 장면 정기구학 왕복 위치 차 최대 {eik * 1000:.4f} mm")


if __name__ == "__main__":
    main()
