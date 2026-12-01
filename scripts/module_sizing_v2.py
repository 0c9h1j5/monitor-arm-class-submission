"""v2.0 관절 모듈 고르기(사진형 수직 다관절 6축): 중력 보상 두 안 × 모니터 2~10 kg.

관절마다 작업 공간(키프레임 + 관절 범위 중 화면이 책상 위 작업 공간인 자세, armlib.workspace_samples)에서
  - 정지 부하: 중력 보상 안별 남는 정지 토크(armlib.static_reserve). 모터만 안 = 중력 전부, 균형 스프링 안 = 균형 잔차 + 장력 설정 오차 1 kg
  - 제동: 정지 버튼 동적 제동 M_jj · ω / τ_b (ω = 0.48 rad/s, τ_b = sim_safety.BRAKE, M_jj는 작업 공간 최대)
  - 필요 연속 = 정지 부하 + 제동. 모듈은 연속 정격 ≥ 필요이고 가장 가벼운 것. R-11 한도(45/60/45/20/20/20 N·m) 안인지도 본다.
후보: ZeroErr eRob 1:100 브레이크 포함(파라미터표): eRob70I V5 · eRob80I V6 · eRob90I · eRob110I V6.

실행: uv run --with mujoco==4.0.1 --with numpy python scripts/module_sizing_v2.py
"""
from __future__ import annotations

import mujoco
import numpy as np

import armlib as A
import sim_safety as S

MODULES = [  # (이름, 연속, 가감속, 순간 N·m, 질량 kg, 외형)
    ("eRob70I V5", 10.0, 36.0, 70.0, 0.88, "Φ70 × 71"),
    ("eRob80I V6", 31.0, 70.0, 143.0, 1.09, "Φ80 × 64.2"),
    ("eRob90I", 52.0, 107.0, 191.0, 1.87, "Φ90 × 98.9"),
    ("eRob110I V6", 87.0, 204.0, 369.0, 2.68, "Φ110 × 80.2"),
]
JN = ["J1 베이스 요", "J2 어깨 피치", "J3 팔꿈치 피치", "J4 손목 요", "J5 손목 피치", "J6 피벗 롤"]
W = 0.48


def need(kg: float, mode: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    m = A.load_model(kg)
    d = mujoco.MjData(m)
    res = A.static_reserve(m, mode)
    M = np.zeros((m.nv, m.nv))
    mjj = np.zeros(6)
    for q in A.workspace_samples(m):
        d.qpos[:] = A.q7(q)
        mujoco.mj_forward(m, d)
        mujoco.mj_fullM(m, d, M)
        mjj = np.maximum(mjj, np.diag(M)[A.ACT_DOF])
    brake = mjj * W / S.BRAKE["tau_b"]
    return res, brake, res + brake


def pick(req: float) -> tuple:
    for mod in MODULES:
        if mod[1] >= req:
            return mod
    return ("없음(연속 87 N·m 넘음)", 0, 0, 0, 0, "")


SCENE_MODULES = ["eRob110I V6", "eRob110I V6", "eRob80I V6", "eRob80I V6", "eRob80I V6", "eRob80I V6"]  # v2.3: J6 eRob80I  # 장면(균형 스프링 안)


def main():
    print(f"R-11 한도 {A.R11_TAU.astype(int).tolist()} N·m. 정지 부하 = 작업 자세(키프레임·키프레임 사이·그 둘레)에서 최대.")
    print("고르는 규칙(J2·J3): 연속 정격 ≥ min(R-11 한도, 10 kg 정지 부하 + 제동에 쓸 몫 20 N·m). J1·손목은 두 안 같은 모듈(장면).")
    print("'이상 제동'은 정지 버튼 동적 제동을 상한 없이 걸 때(M_jj·ω/τ_b) 참고값이다. 실제 제동은 R-11 한도 − 정지 부하로 묶고, 정지 시간은 sim_safety·estop_sweep이 잰다.\n")
    data = {mode: {kg: need(kg, mode) for kg in (2.0, 6.0, 10.0)} for mode in ("none", "balancer")}
    print("| 관절 | R-11 | 모터만: 정지 부하 2 / 6 / 10 kg | 모터만: 10 kg 제동 여유 | 모터만 모듈 | 균형 스프링: 정지 부하 2 / 6 / 10 kg | 균형: 10 kg 제동 여유 | 균형 안 모듈(장면) | 이상 제동 10 kg(참고) |")
    print("|---|---|---|---|---|---|---|---|---|")
    mass = {"none": 0.0, "balancer": 0.0}
    for i in range(6):
        cells = []
        for mode in ("none", "balancer"):
            r = [data[mode][kg][0][i] for kg in (2.0, 6.0, 10.0)]
            room = A.R11_TAU[i] - r[2]
            req = min(A.R11_TAU[i], r[2] + 20.0) if i < 3 else A.R11_TAU[i]
            # 두 안이 다른 건 J2·J3뿐(손목·베이스 부하는 같다). J1은 R-16 충돌 강성 때문에 eRob110I(v1.6부터)
            mod = pick(max(req, r[2] + 1.0)) if (mode == "none" and i in (1, 2)) else next(mm for mm in MODULES if mm[0] == SCENE_MODULES[i])
            mass[mode] += mod[4]
            cells += [f"{r[0]:.1f} / {r[1]:.1f} / {r[2]:.1f}", f"{room:.1f}" if room > 0 else f"**{room:.1f}(넘음)**", f"{mod[0]} 연속 {mod[1]:.0f}"]
        print(f"| {JN[i]} | {A.R11_TAU[i]:.0f} | {cells[0]} | {cells[1]} | {cells[2]} | {cells[3]} | {cells[4]} | {cells[5]} | {data['balancer'][10.0][1][i]:.0f} |")
    print(f"\n모듈 질량 합: 모터만 {mass['none']:.2f} kg · 균형 스프링 안 {mass['balancer']:.2f} kg (균형 장치: 영길이 스프링 2개 + 평행 링크, 추정 0.8~1.2 kg 따로)")


if __name__ == "__main__":
    main()
