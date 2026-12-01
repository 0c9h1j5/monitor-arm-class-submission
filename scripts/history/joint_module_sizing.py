"""[이력 v1.8 데스커형 장면용] v2.0 사진형 수직 다관절 장면·armlib과는 맞지 않는다. 지금 판정은 vertical_kin.py · module_sizing_v2.py.

코봇 관절 모듈 기준 관절별 필요 토크를 두 팔 길이로 다시 계산하고 등급별 후보에서 추천을 고른다 (D06 1-5절).

v1.4 주의: 이 스크립트는 v0.10 모듈 고르기 단계의 **어림 계산**이다(관절 하나씩 대각 관성 × 속도 ÷ 제동 시정수, 임의 자세 2,000개).
관절끼리의 관성 결합·코리올리·동시 제동을 넣지 않아 실제 상한을 보장하지 않는다. D06 1-5절 표는 v0.10 이력으로 고정했고,
지금 모듈 판정은 scripts/load_sweep.py(전 관절이 함께 움직이는 장면에서 정지 버튼 동적 제동을 그대로 돌린 값, 2~10 kg)를 쓴다.

- 경우 A: 지금 장면(아래팔 0.21 + 윗팔 0.57 + 머리 팔 0.36 = 1.14 m)
- 경우 B: 데스커 길이(아래팔 0.20 + 윗팔 0.18 + 머리 팔 0.063 = 0.443 m) + 서기 때 모션데스크 210 mm 상승.
  모션데스크는 책상과 팔을 같이 올리므로 관절 토크에는 영향이 없다. 링크·모터 질량은 A와 같게 두었다(보수적).
  B는 5개 자세 해를 다시 풀지 않았으므로 두 경우 모두 관절 범위 안 임의 자세 2,000개의 최대값으로 비교한다.

관절별 필요 토크: 정격은 정지 + max(가속, 5개 자세 사이 경로의 비상 제동), 순간 최대는 정지 + 작업 공간 최악 제동과 비교한다.
- 정지: 모니터 10 kg. J3은 가스 스프링을 그 모니터에 맞춘 뒤 남는 1 kg 오차만.
- 가속: M_jj × α, α = min(2 rad/s², 0.5 m/s² ÷ r_j). r_j는 관절축에서 화면 중심까지 거리(속도 야코비안 열 크기).
- 비상 제동: M_jj × ω / τ_b, ω = min(0.5 rad/s, 0.15 m/s ÷ r_j), τ_b = 20 ms(J6 30 ms). 정지 버튼 동적 제동과 같은 식이다.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy python scripts/joint_module_sizing.py
"""
from __future__ import annotations

import re

import mujoco
import numpy as np

import armlib as A

TAU_B = np.array([0.020, 0.020, 0.020, 0.020, 0.020, 0.030])
SIM_BRAKE_A = np.array([29.5, 27.3, 44.1, 13.8, 3.6, 8.7])  # sim_safety.py ⑧ (6 kg, 경우 A, v1.3 확정 모듈·제동 시정수) 참고값

# 등급별 코봇 관절 모듈 후보: (등급, 모델, 정격, 순간 최대, 외경 mm, 길이 mm, 무게 kg, 브레이크, 토크 감지, 값, 출처)
# 길이·무게·값의 "추정"은 데이터시트에서 못 찾은 값이다.
MODULES = [
    (10, "ZeroErr eRob70 I 1:100", 10, 70, 70, 71, 0.88, "마찰식 내장", "전류 기반(가상 토크 센서)", "$1,670",
     "https://rcdrone.top/products/zeroerr-erob-70-i-motor"),
    (10, "Rozum RDrive 50", 11, 28, 50, "추정 80", "추정 0.5", "확인 필요", "전류 기반", "$2,399(리셀러)", "https://rozum.com/tpl/pdf/RDrive_50-85.pdf"),
    (30, "ZeroErr eRob80 I 1:100", 31, 143, 80, 64.2, 1.09, "마찰식 내장", "전류 기반(가상 토크 센서)", "약 $1,900(추정)",
     "https://en.zeroerr.cn/rotary_actuators/erob80i"),
    (30, "ZeroErr eRob90 T 1:50", 33, 127, 90, "약 99(추정, I형 99)", 2.6, "마찰식 내장", "관절 토크 센서 선택", "견적",
     "https://rcdrone.top/products/zeroerr-erob-90-t-motor"),
    (50, "ZeroErr eRob90 I 1:100", 52, 191, 90, 75.9, 1.639, "마찰식 내장", "전류 기반(가상 토크 센서)", "견적",
     "https://en.zeroerr.cn/rotary_actuators/erob90i"),
    (50, "Rozum RDrive 70", 49, 82, 70, "추정 110", "추정 1.5", "확인 필요", "전류 기반", "견적", "https://rozum.com/servomotors"),
    (80, "ZeroErr eRob110 I 1:100", 87, 369, 110, 80.2, 2.68, "마찰식 내장", "전류 기반(가상 토크 센서)", "$2,137(리셀러)",
     "https://www.zeroerr.cn/download/eRob.html"),
    (80, "ZeroErr eRob110 T 1:100", 87, 408, 116, "추정 120", 4.64, "마찰식 내장", "관절 토크 센서 선택", "견적",
     "https://rcdrone.top/sv/products/zeroerr-erob-110-t-motor"),
    (80, "Rozum RDrive 85", 108, 157, 85, "추정 130", "추정 2.5", "확인 필요", "전류 기반", "$3,399(리셀러)", "https://rozum.com/tpl/pdf/RDrive_50-85.pdf"),
]
PICK = ["ZeroErr eRob70 I 1:100", "ZeroErr eRob80 I 1:100", "ZeroErr eRob90 I 1:100", "ZeroErr eRob110 I 1:100"]  # 등급별 기본 추천


def desker_xml() -> str:
    """경우 B: 데스커 길이(La 0.20, Lp 0.18, c 0.063). 질량은 그대로."""
    s = open(A.SCENE, encoding="utf-8").read()
    La, Lp, c = 0.20, 0.18, 0.063
    s = re.sub(r'<body name="j2_link" pos="[0-9.]+ 0 0"', f'<body name="j2_link" pos="{La} 0 0"', s)
    s = re.sub(r'(name="lower_arm" type="box" pos=")[0-9.]+( 0 -[0-9.]+" size=")[0-9.]+', rf"\g<1>{La / 2:.3f}\g<2>{La / 2 - 0.04:.3f}", s)
    s = re.sub(r'<body name="head_post" pos="[0-9.]+ 0 0"', f'<body name="head_post" pos="{Lp} 0 0"', s)
    s = s.replace('fromto="0.05 0 0.020 0.540 0 0.020"', f'fromto="0.05 0 0.020 {Lp - 0.03:.3f} 0 0.020"')
    s = s.replace('fromto="0.05 0 -0.020 0.540 0 -0.020"', f'fromto="0.05 0 -0.020 {Lp - 0.03:.3f} 0 -0.020"')
    s = s.replace('fromto="0.07 0 0 0.330 0 0"', f'fromto="0.06 0 0 {Lp * 0.6:.3f} 0 0"')
    s = re.sub(r'<body name="j5_tilt" pos="[0-9.]+ -0.0 0"', f'<body name="j5_tilt" pos="{c} -0.0 0"', s)
    s = s.replace('name="head_arm" type="box" pos="0.145 0 0" size="0.105 0.016 0.014"', f'name="head_arm" type="box" pos="{c / 2:.4f} 0 0" size="{c / 2:.4f} 0.016 0.014"')
    s = s.replace('name="j5_housing" type="cylinder" pos="0.285 0 0"', f'name="j5_housing" type="cylinder" pos="{c:.3f} 0.05 0"')
    return s


def need(m: mujoco.MjModel, n: int = 2000) -> dict:
    d = mujoco.MjData(m)
    mon = m.body("monitor_mount").id
    m0 = float(m.body_mass[mon])
    r = A.act_range(m)
    rng = np.random.default_rng(7)
    Q = [r[:, 0] + (r[:, 1] - r[:, 0]) * rng.random(6) for _ in range(n)]
    out = {}
    for kg in (6.0, 10.0):
        m.body_mass[mon] = m0 + (kg - 6.0)
        mujoco.mj_setConst(m, d)
        G = np.zeros(6)
        acc = np.zeros(6)
        brk = np.zeros(6)
        X, Y = [], []
        sid = m.site("monitor_center").id
        for q in Q:
            d.qpos[:] = A.q7(q)
            d.qvel[:] = 0
            mujoco.mj_forward(m, d)
            g = A.JC.T @ d.qfrc_bias
            G = np.maximum(G, np.abs(g))
            X.append(q[2])
            Y.append(g[2])
            M = np.zeros((m.nv, m.nv))
            mujoco.mj_fullM(m, d, M)
            Mj = np.diag(A.JC.T @ M @ A.JC)
            jp = np.zeros((3, m.nv))
            mujoco.mj_jacSite(m, d, jp, None, sid)
            rj = np.maximum(np.linalg.norm(jp @ A.JC, axis=0), 1e-3)
            acc = np.maximum(acc, Mj * np.minimum(2.0, 0.5 / rj))
            brk = np.maximum(brk, Mj * np.minimum(0.5, A.V_LIN / rj) / TAU_B)
        K = float(np.linalg.lstsq(np.cos(np.array(X))[:, None], np.array(Y), rcond=None)[0][0])
        out[kg] = {"grav": G, "K": K, "acc": acc, "brk": brk}
    m.body_mass[mon] = m0
    mujoco.mj_setConst(m, d)
    per_kg = (out[10.0]["K"] - out[6.0]["K"]) / 4.0
    static = out[10.0]["grav"].copy()
    static[2] = per_kg  # 스프링을 맞춘 뒤 1 kg 오차
    tot = static + np.maximum(out[10.0]["acc"], out[10.0]["brk"])
    return {"static": static, "acc": out[10.0]["acc"], "brk": out[10.0]["brk"], "need": tot,
            "K6": out[6.0]["K"], "per_kg": per_kg}


def pick(tq: float, tq_max: float) -> tuple:
    """정격 ≥ 정격 필요, 순간 최대 ≥ 순간 필요를 둘 다 만족하는 가장 작은 등급(v1.4: 순간 필요도 본다)."""
    for name in PICK:
        mo = next(x for x in MODULES if x[1] == name)
        if mo[2] >= tq and mo[3] >= tq_max:
            return mo
    return MODULES[-1]


def main() -> None:
    names = ["J1 베이스 선회", "J2 팔꿈치 선회", "J3 평행사변형", "J4 스위블", "J5 틸트", "J6 피벗"]
    print("## 등급별 코봇 관절 모듈 후보 (프레임리스 BLDC + 하모닉 + 브레이크 + 이중 엔코더)\n")
    print("| 등급 | 모델 | 정격 / 순간 N·m | 외경 × 길이 mm | 무게 kg | 브레이크 | 토크 감지 | 값 | 출처 |")
    print("|---|---|---|---|---|---|---|---|---|")
    for g, nm, rt, mx, od, ln, kg, br, ts, pr, url in MODULES:
        print(f"| {g} | {nm} | {rt} / {mx} | {od} × {ln} | {kg} | {br} | {ts} | {pr} | [링크]({url}) |")
    rA = need(A.load_model())
    rB = need(mujoco.MjModel.from_xml_string(desker_xml()))
    # 실제 경로(5개 자세 사이) 제동: A는 시뮬 실측, B는 A 실측 × (B 최악 ÷ A 최악) 관성 비로 추정
    path = {"A": SIM_BRAKE_A, "B": SIM_BRAKE_A * rB["brk"] / rA["brk"]}
    for key, title, r in (("A", "A 지금 1,140 mm", rA), ("B", "B 데스커 443 mm + 모션데스크 210 mm", rB)):
        print(f"\n## 경우 {title} (모니터 10 kg, 스프링 K = {r['K6']:.1f} N·m@6 kg, {r['per_kg']:.2f} N·m/kg)\n")
        print("고르는 규칙: 정격 ≥ 정지 + 경로 제동, 순간 최대 ≥ 정지 + 작업 공간 최악 제동\n")
        print("| 관절 | 정지 | 가속 | 경로 제동 | 최악 제동 | 정격 필요 | 추천 모듈 | 정격 / 순간 | 정격 여유 | 순간 여유 |")
        print("|---|---|---|---|---|---|---|---|---|---|")
        for j in range(6):
            pb = path[key][j]
            nr = r["static"][j] + max(r["acc"][j], pb)
            nm = r["need"][j]
            mo = pick(nr, nm)
            est = "(추정)" if key == "B" else ""
            print(f"| {names[j]} | {r['static'][j]:.1f} | {r['acc'][j]:.1f} | {pb:.1f}{est} | {r['brk'][j]:.1f} | {nr:.1f} | {mo[1]} | "
                  f"{mo[2]} / {mo[3]} | {mo[2] / nr:.1f}배 | {mo[3] / nm:.1f}배 |")
    print(f"\n참고: 경우 A 시뮬 정지 버튼 실측 제동 토크(6 kg) {SIM_BRAKE_A.tolist()} N·m")


if __name__ == "__main__":
    main()
