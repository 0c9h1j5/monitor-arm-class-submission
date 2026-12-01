"""v2.0 사진형 수직 다관절 6축 기구학: 표준 DH 표(장면 관절축에서 자동 유도), DH 정기구학, 수치 역기구학(여러 시작점), MuJoCo와 대조.

관절: J1 베이스 요(수직) · J2 어깨 피치 · J3 팔꿈치 피치 · J4 손목 요(앞팔 축) · J5 손목 피치 · J6 피벗 롤(화면 법선, VESA 중심).
DH 표는 홈 자세(6관절 0°)의 관절축 직선에서 표준 DH 규칙(z_i = 관절 i+1 축, x_i = 공통 수선)으로 뽑고, 끝에 고정 변환(J6 → 화면 중심)을 붙인다.
desker_kin.py(데스커형 닫힌 해)는 v1.8 이력이다.

실행 예 (DH 표, 1,000 자세 정기구학 대조, 300 자세 역기구학 왕복):
    uv run --with mujoco==4.0.1 --with numpy python scripts/vertical_kin.py
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

import armlib as A

JOINTS = A.JOINT_NAMES


def _axes_at_home(m):
    d = mujoco.MjData(m)
    d.qpos[:] = 0
    mujoco.mj_kinematics(m, d)
    pts, dirs = [], []
    for jn in JOINTS:
        j = m.joint(jn).id
        pts.append(d.xanchor[j].copy())
        dirs.append(d.xaxis[j].copy() / np.linalg.norm(d.xaxis[j]))
    sid = m.site("monitor_center").id
    T_site = np.eye(4)
    T_site[:3, :3] = d.site_xmat[sid].reshape(3, 3)
    T_site[:3, 3] = d.site_xpos[sid]
    return pts, dirs, T_site


def _common_normal(p0, z0, p1, z1):
    """두 직선(점, 방향)의 공통 수선: (x 방향, 직선 0 위 발, 직선 1 위 발)."""
    c = np.cross(z0, z1)
    if np.linalg.norm(c) < 1e-9:  # 평행: 직선 1의 점에서 직선 0으로 내린 수선
        t = (p1 - p0) @ z0
        f0 = p0 + t * z0
        v = p1 - f0
        if np.linalg.norm(v) < 1e-9:
            return None, f0, f0
        return v / np.linalg.norm(v), f0, p1
    c /= np.linalg.norm(c)
    # 두 직선 최근접점
    w = p0 - p1
    a, b, cc, dd, e = z0 @ z0, z0 @ z1, z1 @ z1, z0 @ w, z1 @ w
    den = a * cc - b * b
    s = (b * e - cc * dd) / den
    t = (a * e - b * dd) / den
    f0, f1 = p0 + s * z0, p1 + t * z1
    v = f1 - f0
    x = v / np.linalg.norm(v) if np.linalg.norm(v) > 1e-9 else c
    return x, f0, f1


def dh_table(m):
    """[(이름, d, a, α, θ 오프셋)] 6행 + 끝 고정 변환 T6_tool(4x4)과 바닥 변환 T_base."""
    pts, dirs, T_site = _axes_at_home(m)
    # 바닥 좌표계 {0}: 원점 = J1 축 위 J2 축 높이 아닌 J1 앵커, z0 = J1 축, x0 = 월드 x
    z = [dirs[0]] + dirs[1:]
    O = [pts[0]]
    X = [np.array([1.0, 0, 0]) - (np.array([1.0, 0, 0]) @ dirs[0]) * dirs[0]]
    X[0] /= np.linalg.norm(X[0])
    rows = []
    for i in range(1, 6):  # 프레임 i: z_i = 관절 i+1 축
        x, f0, f1 = _common_normal(O[i - 1], z[i - 1], pts[i], z[i])
        if x is None:
            x = X[i - 1]
        # x_i는 z_{i-1}·z_i 모두에 수직이어야 한다
        x = x - (x @ z[i]) * z[i]
        x /= np.linalg.norm(x)
        Oi = f1
        d_i = float((f0 - O[i - 1]) @ z[i - 1])
        a_i = float((Oi - f0) @ x)
        alpha = math.atan2(float(np.cross(z[i - 1], z[i]) @ x), float(z[i - 1] @ z[i]))
        theta0 = math.atan2(float(np.cross(X[i - 1], x) @ z[i - 1]), float(X[i - 1] @ x))
        rows.append((f"J{i} {JOINTS[i - 1]}", d_i, a_i, alpha, theta0))
        O.append(Oi)
        X.append(x)
    # J6: 끝 프레임 {6}은 z6 = J6 축, x6 = x5를 J6 축에 수직으로 둔 것, 원점은 J6 축 위 x5 발
    x, f0, f1 = _common_normal(O[5], z[5], pts[5], dirs[5])
    x6 = X[5] - (X[5] @ dirs[5]) * dirs[5]
    x6 /= np.linalg.norm(x6)
    d6 = float((pts[5] - O[5]) @ z[5])
    rows.append((f"J6 {JOINTS[5]}", d6, 0.0, 0.0, 0.0))
    # 홈에서 {6}의 위치를 DH로 다시 계산해 끝 고정 변환을 맞춘다
    T_base = np.eye(4)
    T_base[:3, :3] = np.stack([X[0], np.cross(z[0], X[0]), z[0]], 1)
    T_base[:3, 3] = O[0]
    T6 = fk_frames(rows, T_base, np.zeros(6))[-1]
    T6_tool = np.linalg.inv(T6) @ T_site
    return rows, T_base, T6_tool


def dh(theta, d, a, alpha):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1]])


def fk_frames(rows, T_base, q):
    T = T_base.copy()
    out = [T.copy()]
    for (name, d_, a_, al, th0), qi in zip(rows, q):
        T = T @ dh(qi + th0, d_, a_, al)
        out.append(T.copy())
    return out


def fk_dh(model_dh, q):
    rows, T_base, T6_tool = model_dh
    T = fk_frames(rows, T_base, q)[-1] @ T6_tool
    return T[:3, 3], T[:3, :3]


def ik_multi(m, p_t, R_t, seeds, d=None, tol=1e-6):
    """여러 시작점에서 감쇠 최소자승 역기구학(armlib.ik). 수렴한 해들(관절 0.2 rad 넘게 다른 것만)."""
    d = d or mujoco.MjData(m)
    out = []
    for q0 in seeds:
        q, err = A.ik(m, d, np.asarray(q0, float), p_t, R_t, iters=300, tol=tol)
        if err < 1e-4 and all(np.abs(q - o).max() > 0.2 for o in out):
            out.append(q)
    return out


def default_seeds(m, n=60, seed=0):
    r = A.act_range(m)
    rng = np.random.default_rng(seed)
    base = [m.key_qpos[i][A.ACT_DOF].copy() for i in range(m.nkey) if np.any(m.key_qpos[i])]
    return base + [r[:, 0] + (r[:, 1] - r[:, 0]) * rng.random(6) for _ in range(n)]


def main():
    m = A.load_model()
    d = mujoco.MjData(m)
    model_dh = dh_table(m)
    rows, T_base, T6_tool = model_dh
    print("표준 DH (θ_i = q_i + 오프셋, 단위 m · deg). 바닥 {0} 원점", np.round(T_base[:3, 3], 4).tolist())
    print("| 관절 | d | a | α | θ 오프셋 |\n|---|---|---|---|---|")
    for name, d_, a_, al, th0 in rows:
        print(f"| {name} | {d_:.4f} | {a_:.4f} | {math.degrees(al):.0f}° | {math.degrees(th0):.0f}° |")
    print("끝 고정 변환 {6} → 화면 중심 위치", np.round(T6_tool[:3, 3], 4).tolist())
    rng = np.random.default_rng(0)
    lo, hi = A.act_range(m)[:, 0], A.act_range(m)[:, 1]
    ep = er = 0.0
    for _ in range(1000):
        q = rng.uniform(lo, hi)
        A.fk(m, d, q)
        p, R = A.site_pose(m, d)
        p2, R2 = fk_dh(model_dh, q)
        ep, er = max(ep, float(np.linalg.norm(p - p2))), max(er, float(np.abs(R - R2).max()))
    print(f"임의 자세 1000개: DH 끝점 − MuJoCo 화면 중심 위치 차 최대 {ep * 1000:.4f} mm, 자세 행렬 차 최대 {er:.2e}")
    eik, nsol = 0.0, 0
    for _ in range(300):
        q = rng.uniform(lo, hi)
        A.fk(m, d, q)
        p, R = A.site_pose(m, d)
        sols = ik_multi(m, p, R, [q + rng.normal(0, 0.3, 6)] + [rng.uniform(lo, hi) for _ in range(4)])
        nsol += bool(sols)
        for s in sols:
            p2, _ = fk_dh(model_dh, s)
            eik = max(eik, float(np.linalg.norm(p2 - p)))
    print(f"역기구학 왕복 300개: 해 찾음 {nsol}/300, DH로 다시 계산한 위치 차 최대 {eik * 1000:.4f} mm")


if __name__ == "__main__":
    main()
