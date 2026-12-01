"""[이력 v1.8 데스커형 장면용] v2.0 사진형 수직 다관절 장면·armlib과는 맞지 않는다. 지금 판정은 vertical_kin.py · module_sizing_v2.py.

데스커형 전동 6관절 관절별 토크·속도 계산과 고른 모터 대조 (D06 모터 표의 근거).

- 정지 토크: 장면 질량으로 관절 중력 토크를 구한다(모니터 2·6·10 kg). J3은 가스 스프링이 K·cos(q3)를 상쇄한다고 보고
  스프링을 모니터 무게에 맞췄을 때(조정 오차 1 kg)와 6 kg에 맞춘 채 10 kg을 걸었을 때를 따로 낸다.
- 가속 토크: 5개 자세에서 관절 유효 관성(JC^T M JC 대각) × 2 rad/s²(D03 수치 근거 가정).
- 비상 제동 토크: sim_safety.py ⑧ 정지 버튼 결과(D07)를 그대로 옮겨 적는다.
- 속도: R-11 관절 0.5 rad/s = 4.8 rpm.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy python scripts/motor_sizing.py
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

import armlib as A

ALPHA = 2.0  # rad/s², 가감속 가정
# sim_safety.py ⑧ 정지 버튼 세 경우 중 관절별 최대 (D07 R-09)
BRAKE_PEAK = np.array([26.8, 29.6, 53.7, 12.5, 3.6, 7.9])  # 모니터 6 kg sim_safety ⑧ 세 경우 모터(서보 + 제동) 최대(v1.6, 정지 부하 뺌, 제동 상한 = 연속 정격 ∧ R-11 − 정지 부하)

MOTORS = [
    # 관절, 모델, 정격, 가감속 최대, 순간 최대, 최고 속도 rpm, 전압, 무게 kg, 외형, 브레이크, 값(추정), 출처
    # eRob는 ZeroErr 파라미터표(https://www.zeroerr.cn/download/eRob.html)의 브레이크 포함 구성 한 가지로 고정(v1.6)
    ("J1", "ZeroErr eRob110I V6 1:100 브레이크 포함", 87, 204, 369, 30, "48 V", 2.68, "Φ110 x 80.2", "내장(마찰식)", 2137,
     "https://rcdrone.top/products/zeroerr-erob-110-i-motor"),
    ("J2", "Rozum RDrive 60 (1:100)", 39, 54, 54, 55, "48 V", 0.9, "Φ63 x 89", "사양 없음 → 무여자 브레이크 Φ56 x 25(추정) 추가", 2799,
     "https://rozum.com/robotic-joints-by-rozum/"),
    ("J3", "ZeroErr eRob110I V6 1:100 브레이크 포함", 87, 204, 369, 30, "48 V", 2.68, "Φ110 x 80.2", "내장(마찰식)", 2137,
     "https://rcdrone.top/products/zeroerr-erob-110-i-motor"),
    ("J4", "ZeroErr eRob80I V6 1:100 브레이크 포함", 31, 70, 143, 30, "48 V", 1.09, "Φ80 x 64.2", "내장(마찰식)", 1900, "https://www.zeroerr.cn/download/eRob.html"),
    ("J5", "ZeroErr eRob80I V6 1:100 브레이크 포함", 31, 70, 143, 30, "48 V", 1.09, "Φ80 x 64.2", "내장(마찰식)", 1900, "https://www.zeroerr.cn/download/eRob.html"),
    ("J6", "ZeroErr eRob70I V5 1:100 브레이크 포함", 10, 36, 70, 30, "48 V", 0.88, "Φ70 x 71", "내장(마찰식)", 1670,
     "https://rcdrone.top/products/zeroerr-erob-70-i-motor"),
]


def loads(m: mujoco.MjModel) -> dict:
    d = mujoco.MjData(m)
    mon = m.body("monitor_mount").id
    m0 = float(m.body_mass[mon])
    r = A.act_range(m)
    rng = np.random.default_rng(1)
    Q = [r[:, 0] + (r[:, 1] - r[:, 0]) * rng.random(6) for _ in range(600)]
    keys = [A.q6(m.key_qpos[m.key(k).id]) for k in A.POSES]
    out = {}
    for kg in (2.0, 6.0, 10.0):
        m.body_mass[mon] = m0 + (kg - 6.0)
        mujoco.mj_setConst(m, d)
        G = np.zeros(6)
        X, Y = [], []
        for q in Q:
            d.qpos[:] = A.q7(q)
            d.qvel[:] = 0
            mujoco.mj_forward(m, d)
            g = A.JC.T @ d.qfrc_bias
            G = np.maximum(G, np.abs(g))
            X.append(q[2])
            Y.append(g[2])
        K = float(np.linalg.lstsq(np.cos(np.array(X))[:, None], np.array(Y), rcond=None)[0][0])
        I = np.zeros(6)
        bend = 0.0
        for q in keys:
            d.qpos[:] = A.q7(q)
            mujoco.mj_forward(m, d)
            M = np.zeros((m.nv, m.nv))
            mujoco.mj_fullM(m, d, M)
            I = np.maximum(I, np.diag(A.JC.T @ M @ A.JC))
            b0 = m.body("j1_link").id
            sub = [i for i in range(b0, m.nbody) if m.body_rootid[i] == m.body_rootid[b0] and i >= b0]
            msum = sum(m.body_mass[i] for i in sub)
            com = sum(m.body_mass[i] * d.xipos[i] for i in sub) / msum
            bend = max(bend, msum * 9.81 * float(np.linalg.norm(com[:2] - d.xpos[b0][:2])))
        out[kg] = {"grav": G, "K": K, "I": I, "bend": bend, "moving": msum}
    m.body_mass[mon] = m0
    mujoco.mj_setConst(m, d)
    return out


def main() -> None:
    m = A.load_model()
    L = loads(m)
    per_kg = (L[10.0]["K"] - L[6.0]["K"]) / 4.0
    print(f"J3 중력 토크 K·cos(q3): K = {L[2.0]['K']:.1f} / {L[6.0]['K']:.1f} / {L[10.0]['K']:.1f} N·m (모니터 2 / 6 / 10 kg), 1 kg당 {per_kg:.2f}")
    print(f"J1 축 굽힘 모멘트 최대 {L[6.0]['bend']:.0f} / {L[10.0]['bend']:.0f} N·m (6 / 10 kg) · 움직이는 질량 {L[6.0]['moving']:.1f} kg(6 kg 모니터 포함)")
    names = ["J1 베이스 선회", "J2 팔꿈치 선회", "J3 평행사변형", "J4 스위블", "J5 틸트", "J6 피벗"]
    static6 = L[6.0]["grav"].copy()
    static10 = L[10.0]["grav"].copy()
    static6[2] = per_kg * 1.0  # 스프링을 그 모니터에 맞춘 뒤 남는 1 kg 오차
    static10[2] = per_kg * 1.0
    untuned = per_kg * 4.0  # 6 kg에 맞춘 채 10 kg
    print("\n| 관절 | 정지(6 kg) | 정지(10 kg) | 가속 6 kg | 가속 10 kg | 비상 제동(시뮬) | 필요 최고 | 모터 | 정격 / 가감속 / 순간 | 여유(순간 ÷ 필요) |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for j in range(6):
        acc6 = L[6.0]["I"][j] * ALPHA
        acc10 = L[10.0]["I"][j] * ALPHA
        need = max(static10[j] + acc10, static10[j] + BRAKE_PEAK[j])
        mo = MOTORS[j]
        print(f"| {names[j]} | {static6[j]:.1f} | {static10[j]:.1f} | {acc6:.1f} | {acc10:.1f} | {BRAKE_PEAK[j]:.1f} | {need:.1f} | {mo[1]} | "
              f"{mo[2]} / {mo[3]} / {mo[4]} | {mo[4] / need:.1f}배 |")
    print(f"\n스프링을 6 kg에 둔 채 10 kg을 걸면 J3에 {untuned:.1f} N·m이 남는다(eRob110 I 연속 정격 87 안이라 버티지만 설치 때 장력 나사로 맞춘다)")
    total = sum(mo[10] for mo in MOTORS)
    print(f"\n모듈 값 합계 약 ${total:,} (eRob80 값은 리셀러 표시가가 없어 추정, eRob110 I $2,137·eRob70 I $1,670·RDrive 60 $2,799는 리셀러 표시가(구성 미상), 견적 필요) "
          f"+ J2 소형 브레이크·드라이버·케이블·하우징 별도")
    print(f"필요 관절 속도 {A.W_ANG:.2f} rad/s = {A.W_ANG * 60 / (2 * math.pi):.1f} rpm (eRob는 30 rpm, RDrive 60 출력 속도는 확인 필요)")


if __name__ == "__main__":
    main()
