"""모니터 무게(2~10 kg)별 R-09 정지 버튼·R-16 토크 이상 정지와 모듈 토크 한도 판정 (D07 4-1절).

- 모니터 패널 질량을 바꾸면 관성도 같이 바뀐다(610 x 360 x 30 mm 균일판, armlib.load_model(monitor_kg)).
- 무게별 J3 속도 상한(armlib.J3_CAP_KG): 6 kg 넘으면 J3를 늦춰 제동 토크를 줄인다. R-05·R-06 시간도 같이 본다.
- 정지 판정: 모니터 모든 점(패널 꼭짓점 8개) 5 mm/s 이하(R-09), R-16도 같은 기준으로 20 ms 이어진 시각.
- 제동 토크 판정은 두 가지로 적는다:
  ① 엄격(지금 D06 규칙): 비상 제동 토크 + 남는 정지 부하 ≤ 모듈 연속 정격
  ② 가감속 한도: 비상 제동 토크 + 남는 정지 부하 ≤ 모듈 가감속(시작·정지) 최대 — 제조사가 시작·정지 때 허용하는 값
- 남는 정지 부하: J3 스프링 조정 오차 1 kg(5.6 N·m), J5 틸트 중력(모니터 무게에 비례), J6 0.2 N·m.
- 정전(브레이크만으로 버티기)과 수동 입력(손으로 밀기)은 장면이 gravcomp·위치 서보라 시뮬로 판정할 수 없다.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/load_sweep.py [2,4,6,7,8,10]
"""
from __future__ import annotations

import sys

import mujoco
import numpy as np

import armlib as A
import sim_safety as S


def static_reserve(m: mujoco.MjModel) -> np.ndarray:
    """그 모델(모니터 무게)에서 남는 정지 부하: J3 스프링 1 kg 오차, J5 틸트 중력 최대, J6."""
    d = mujoco.MjData(m)
    r = A.act_range(m)
    rng = np.random.default_rng(3)
    j5 = 0.0
    for _ in range(400):
        q = r[:, 0] + (r[:, 1] - r[:, 0]) * rng.random(6)
        d.qpos[:] = A.q7(q)
        mujoco.mj_forward(m, d)
        j5 = max(j5, abs(float((A.JC.T @ d.qfrc_bias)[4])))
    return np.array([0.0, 0.0, A.SPRING_K_PER_KG * 1.0, 0.0, j5, 0.2])


def run(kg: float) -> dict:
    sim = S.Sim(False, kg)
    _, rows9 = S.sc_stop(sim)
    stops, brk = [], np.zeros(6)
    for r in rows9:
        if r[0] == "R-09" and "5 mm/s 아래까지" in r[1]:
            stops.append(float(r[1].split("5 mm/s 아래까지 ")[1].split(" ms")[0]))
        if r[0] == "R-09" and "제동 토크 최대" in r[1]:
            v = r[1].split("제동 토크 최대 [")[1].split("]")[0]
            brk = np.maximum(brk, np.array([float(x) for x in v.split(",")]))
    sim2 = S.Sim(False, kg)
    _, rows16 = S._torque_case(sim2, "default")
    r16 = rows16[1][1]
    stop16 = float(r16.split("속도 0 ")[1].split(" ms")[0])
    back = float(rows16[2][1].split("되돌린 거리 ")[1].split(" mm")[0])
    sim3 = S.Sim(False, kg)
    _, rows5 = S.sc_stand2rec(sim3)
    r05 = [r for r in rows5 if r[0] == "R-05"][0]
    t05 = float(r05[1].split("도달 ")[1].split(" s")[0])
    sim4 = S.Sim(False, kg)
    _, rows6 = S.sc_pivot(sim4)
    r06 = [r for r in rows6 if r[0] == "R-06"][0]
    t06 = float(r06[1].split("피벗 전체 ")[1].split(" s")[0])
    # R-11: 피벗·서기→기대 눕기(속도·관절 토크·접촉력)와 책 더미 충돌(접촉력) 행 전부
    r11 = [r for r in rows6 + rows5 + rows16 if r[0] == "R-11"]
    tau11 = np.zeros(6)
    for r in r11:
        if "관절 토크 최대" in r[1]:
            v = r[1].split("부하) [")[1].split("]")[0]
            tau11 = np.maximum(tau11, np.array([float(x) for x in v.split(",")]))
    fc11 = max(float(r[1].split("접촉력 최대 ")[1].split(" N")[0]) for r in r11 if "접촉력 최대" in r[1])
    v11 = max(float(r[1].split("속도 최대 ")[1].split(" mm/s")[0]) for r in r11 if "속도 최대" in r[1])
    res = static_reserve(sim.m)
    need = brk + res
    return {"kg": kg, "stops": stops, "brk": brk, "reserve": res, "need": need,
            "strict_ok": bool(np.all(need <= A.RATED + 1e-9)), "peak_ok": bool(np.all(need <= A.PEAK + 1e-9)),
            "mom_ok": bool(np.all(need <= A.MOMENTARY + 1e-9)),
            "r11_ok": all(r[2] for r in r11), "tau11": tau11, "fc11": fc11, "v11": v11,
            "time_ok": max(stops) <= 100.0, "r16_stop": stop16, "r16_back": back, "r16_ok": all(r[2] for r in rows16 if r[0] == "R-16"),
            "t05": t05, "ok05": r05[2], "t06": t06, "ok06": r06[2]}


def main():
    kgs = [float(x) for x in (sys.argv[1] if len(sys.argv) > 1 else "2,4,6,8,10").split(",")]
    names = ["J1", "J2", "J3", "J4", "J5", "J6"]
    print(f"제동 시정수 τ_b {np.round(S.BRAKE['tau_b'] * 1000).astype(int).tolist()} ms · 연속 정격 {A.RATED.tolist()} · 가감속 최대 {A.PEAK.tolist()} N·m")
    print("| 모니터 | J3 속도 상한 rad/s | R-09 정지 ms(앉기→서기·서기→기대·피벗) | 제동 + 남는 정지 부하 N·m (J1~J6) | ① 연속 정격 안 | ② 가감속 최대 안 | ③ 순간 최대 안 | R-16 정지 ms · 되돌림 mm | R-05 s (기준 5) | R-06 s (기준 8) | R-11 속도 mm/s · 관절 토크 최대 N·m · 접촉력 N |")
    print("|---|---|---|---|---|---|---|---|---|---|---|")
    for kg in kgs:
        r = run(kg)
        over = [f"{names[i]} {r['need'][i]:.1f}>{A.RATED[i]:.0f}" for i in range(6) if r["need"][i] > A.RATED[i]]
        print(f"| {kg:.0f} kg | {A.j3_cap(kg):.2f} | {' · '.join(f'{x:.0f}' for x in r['stops'])} {'PASS' if r['time_ok'] else 'FAIL'} | "
              f"{np.round(r['need'], 1).tolist()} | {'PASS' if r['strict_ok'] else 'FAIL ' + ', '.join(over)} | "
              f"{'PASS' if r['peak_ok'] else 'FAIL'} | {'PASS' if r['mom_ok'] else 'FAIL'} | {r['r16_stop']:.0f} · {r['r16_back']:.1f} {'PASS' if r['r16_ok'] else 'FAIL'} | "
              f"{r['t05']:.2f} {'PASS' if r['ok05'] else 'FAIL'} | {r['t06']:.2f} {'PASS' if r['ok06'] else 'FAIL'} | "
              f"{r['v11']:.0f} · {np.round(r['tau11'], 1).tolist()} · {r['fc11']:.1f} {'PASS' if r['r11_ok'] else 'FAIL'} |")


if __name__ == "__main__":
    main()
