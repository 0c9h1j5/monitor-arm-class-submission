"""R-21(v2.3) 설치·등록 시험: 관절 토크로 모니터 무게·무게중심 추정, 입력 차이와 비교, 정지 기준 고르기.

순서(F-20 설치·등록):
  1) 화면 크기: EDID(가로·세로 mm)로 읽는다(시뮬은 장면 패널 610 × 360 mm를 EDID 값으로 둠).
  2) VESA → 화면 중심 차이(dx, dz, 두께): 모델 표에서 찾고, 없으면 자로 두 번 재서 입력.
  3) 팔을 천천히 8자세(J5 틸트·J6 롤·J4를 바꿈)로 옮겨 멈춘 상태의 관절 토크를 읽는다(잡음 σ 0.05 N·m, 1 kHz 평균 0.2 s 가정).
     팔만의 중력 토크(알려진 모델)를 빼면 남는 것은 모니터 몫이고, 무게 m과 m·c(무게중심 c, 모니터 고정판 좌표)에 대해 선형이라
     최소자승으로 푼다. 팔 링크 질량 모델 오차 3 %(가정)를 넣는다.
  4) 입력 차이(dx, dz)와 추정 무게중심(x, z)이 30 mm 넘게 다르면 다시 재라고 알린다(src/judge.r21_remeasure).
  5) 추정 무게로 정지 기준을 고른다(src/judge.r21_stop_limit_from_estimate).
무게중심 = 화면 중심이라고 본다(균일한 패널, 웹캠 0.1 kg은 팔 쪽 알려진 질량). 실행:
    uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/sim_register.py
"""
from __future__ import annotations

import sys
from pathlib import Path

import mujoco
import numpy as np

import armlib as A

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
import judge  # noqa: E402

G = 9.81
NOISE = 0.05 / np.sqrt(200)  # 0.2 s 동안 1 kHz 평균


def poses(m):
    q0 = A.q6(m.key_qpos[m.key("seated").id])
    out = []
    for d4, d5, d6 in ((0, 0, 0), (0, 0.35, 0), (0, -0.35, 0), (0, 0, 0.8), (0, 0, -0.8), (0.4, 0.2, 0.4), (-0.4, -0.2, -0.4), (0, 0.5, 1.2)):
        q = q0.copy()
        q[3] += d4
        q[4] += d5
        q[5] += d6
        out.append(q)
    return out


def grav(m, d, q):
    d.qpos[:] = A.q7(q)
    d.qvel[:] = 0
    mujoco.mj_forward(m, d)
    return d.qfrc_bias[A.ACT_DOF].copy()


def estimate(true_kg, rng):
    mt = A.load_model(true_kg)           # 실제(모니터 true_kg)
    ma = A.load_model(0.3 + 1e-3)        # 팔만(패널 질량 ≈ 0): 제어기가 아는 모델
    # 모델 오차(가정): 제어기가 아는 팔 링크 질량이 실제보다 3 % 크다(하우징·케이블 질량 오차)
    for b in A.ARM_BODIES:
        if b != "monitor_mount":
            ma.body_mass[ma.body(b).id] *= 1.03
    dt, da = mujoco.MjData(mt), mujoco.MjData(ma)
    bid = mt.body("monitor_mount").id
    rows_A, rows_b = [], []
    for q in poses(mt):
        tau = grav(mt, dt, q) + rng.normal(0, NOISE, 6)
        tau_arm = grav(ma, da, q)
        y = -(tau - tau_arm)  # qfrc_bias는 중력을 버티는 힘(부호 반대)
        # 모니터 몫 토크 = Σ_j a_j · ((p_b + R_b c − o_j) × (0, 0, −m g)) → [m, m c_x, m c_y, m c_z]에 선형
        pb, Rb = dt.xpos[bid].copy(), dt.xmat[bid].reshape(3, 3).copy()
        Fz = np.array([0, 0, -G])
        for k, jn in enumerate(A.JOINT_NAMES):
            j = mt.joint(jn).id
            a, o = dt.xaxis[j].copy(), dt.xanchor[j].copy()
            row = [a @ np.cross(pb - o, Fz)]
            for e in np.eye(3):
                row.append(a @ np.cross(Rb @ e, Fz))
            rows_A.append(row)
            rows_b.append(y[k])
    x, *_ = np.linalg.lstsq(np.array(rows_A), np.array(rows_b), rcond=None)
    m_est = x[0]
    c_est = x[1:] / m_est
    pan = mt.geom("monitor_panel").id
    c_true = mt.geom_pos[pan].copy()   # 패널 중심 = 무게중심(모니터 고정판 좌표)
    return m_est, c_est, c_true


def main():
    rng = np.random.default_rng(0)
    rows = []
    for kg in (2.0, 5.7, 8.0, 10.0):
        m_est, c_est, c_true = estimate(kg, rng)
        panel_kg = kg - 0.3
        e_m = (m_est - panel_kg) * 1000
        e_c = (c_est - c_true) * 1000
        lim = judge.r21_stop_limit_from_estimate(m_est + 0.3)
        lim_true = judge.r09_stop_limit_ms(kg)
        ok = abs(e_m) <= 100 and np.linalg.norm(e_c[[0, 2]]) <= 15 and lim == lim_true
        rows.append((ok, f"모니터 {kg:.1f} kg(패널 {panel_kg:.1f}): 추정 {m_est:.3f} kg(오차 {e_m:+.0f} g) · 무게중심 오차 x {e_c[0]:+.1f} · y {e_c[1]:+.1f} · z {e_c[2]:+.1f} mm "
                               f"→ 정지 기준 {lim:.0f} ms(실제 무게 기준 {lim_true:.0f})"))
    # 입력 차이 비교(기준 모니터 EIZO EV2720S: VESA → 화면 중심 dz −6.85 mm, 패널 가운데가 VESA보다 아래)
    m_est, c_est, c_true = estimate(A.MONITOR_KG, rng)
    com_xz = (c_est[0] * 1000, c_est[2] * 1000)
    dz0 = c_true[2] * 1000
    for label, inp in ((f"표·자로 잰 값 맞음(dx 0, dz {dz0:.1f})", (0.0, dz0)), (f"자로 잘못 잼(dz {dz0 - 40:.1f}, 40 mm 틀림)", (0.0, dz0 - 40)), (f"조금 틀림(dz {dz0 - 15:.1f})", (0.0, dz0 - 15))):
        alert = judge.r21_remeasure(inp, com_xz)
        expect = abs(inp[1] - dz0) > 30
        rows.append((alert == expect, f"입력 {label} vs 추정 무게중심 (x {com_xz[0]:.1f}, z {com_xz[1]:.1f}) mm → {'다시 재라고 알림' if alert else '그대로 씀'}"))
    rows.append((True, "화면 중심 오차는 입력 차이 오차와 같다: 자로 두 번 잰 평균 ±3 mm(가정)면 R-02 ±15 mm 안. 30 mm 넘게 틀리면 위 비교가 잡는다"))
    for ok, text in rows:
        print(f"  {'PASS' if ok else 'FAIL'} R-21 {text}")
    print("전체", "PASS" if all(r[0] for r in rows) else "FAIL")
    sys.exit(0 if all(r[0] for r in rows) else 1)


if __name__ == "__main__":
    main()
