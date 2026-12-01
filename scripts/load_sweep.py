"""모니터 무게(2~10 kg)별 안전·성능 판정 (D07 4-1절, v1.8: R-16 정지 기준 2~7 kg 100 ms·8~10 kg 110 ms).

무게마다 아래 시나리오를 그대로 돌리고, 각 시나리오가 내는 **원래 판정 행 전부**(통과/실패 값)를 요구사항별로 모은다.
표의 숫자는 보기용이고, PASS/FAIL은 행의 판정 값으로만 정한다. 하나라도 실패하면 종료 코드 1.

- R-09: sc_stop 세 누름 시점(앉기 → 서기 1.001 s, 서기 → 기대 눕기 2.001 s, 피벗 회전 3.501 s)의 정지 시간·제동 토크(연속 정격 ∧ R-11)·
  접촉·체결 뒤 흐름. 궤적 전 구간 누름 시점(10 ms 간격)은 scripts/estop_sweep.py가 따로 본다.
- R-16·R-11: 쿠션 충돌 두 곳(손목 J5 하우징, 팔꿈치 J3 하우징, v2.0), 쿠션 재료 대표값. 재료 범위 양 끝은 scripts/cushion_check.py.
- R-05·R-10/R-15·R-11·R-14: 서기 → 기대 눕기.  R-06·R-13·R-14·R-10/R-15·R-11·R-16: 세로 피벗.
- 장면은 gravcomp(제어기 중력 보상)로 무게를 정확히 빼는 '이상 보상' 상태다. 스프링 ±1 kg 오차가 동역학에 들어간 경우는
  scripts/spring_check.py에서 따로 본다.
- 정전(브레이크만으로 버티기)과 수동 입력(손으로 밀기)은 시뮬로 판정할 수 없다.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/load_sweep.py [2,4,6,8,10]
"""
from __future__ import annotations

import re
import sys

import numpy as np

import armlib as A
import sim_safety as S


def num(text: str, pat: str, default=float("nan")) -> float:
    mm = re.search(pat, text)
    return float(mm.group(1)) if mm else default


def run(kg: float) -> dict:
    rows = []
    sim = S.Sim(False, kg)
    _, r9 = S.sc_stop(sim)
    rows += [("R-09",) + r[1:] for r in r9 if r[0] == "R-09"]
    stops9 = [(num(r[1], r"아래 시작 ([0-9.]+) ms"), num(r[1], r"확인\(정지\) ([0-9.]+) ms")) for r in r9 if "확인(정지)" in r[1]]
    r16 = {}
    for case in ("wrist", "elbow"):
        sim = S.Sim(False, kg)
        _, rr = S._torque_case(sim, "default", case)
        rows += rr
        r16[case] = (num(rr[1][1], r"확인\(정지\) ([0-9.]+) ms"), num(rr[1][1], r"아래 시작 ([0-9.]+) ms"), num(rr[2][1], r"되돌린 거리 ([0-9.]+) mm"),
                     num(rr[5][1], r"접촉력 최대 ([0-9.]+) N"))
    sim = S.Sim(False, kg)
    _, r5 = S.sc_stand2rec(sim)
    rows += r5
    t05 = num([r for r in r5 if r[0] == "R-05"][0][1], r"도달 ([0-9.]+) s")
    sim = S.Sim(False, kg)
    _, r6 = S.sc_pivot(sim)
    rows += r6
    t06 = num([r for r in r6 if r[0] == "R-06"][0][1], r"피벗 전체 ([0-9.]+) s")
    tau11 = np.zeros(6)
    for r in rows:
        if r[0] == "R-11" and "관절 토크 최대" in r[1]:
            v = r[1].split("부하) [")[1].split("]")[0]
            tau11 = np.maximum(tau11, np.array([float(x) for x in v.split(",")]))
    by = {}
    for r in rows:
        by.setdefault(r[0], []).append(bool(r[2]))
    return {"kg": kg, "rows": rows, "by": by, "stops9": stops9, "r16": r16, "t05": t05, "t06": t06, "tau11": tau11,
            "cap": A.j1_cap(kg)}


def main():
    kgs = [float(x) for x in (sys.argv[1] if len(sys.argv) > 1 else "2,4,6,8,10").split(",")]
    print(f"제동 시정수 τ_b {np.round(S.BRAKE['tau_b'] * 1000).astype(int).tolist()} ms · 연속 정격 {A.RATED.tolist()} · R-11 한도 {A.R11_TAU.tolist()} N·m")
    print("| 모니터 | J1·J2 속도 상한 rad/s | R-09 정지 시작/20 ms 확인 ms (세 시점) | R-16 정지 시작/확인 ms · 되돌림 mm · 접촉력 N (손목 / 팔꿈치) | R-05 s | R-06 s | "
          "R-11 관절 토크 최대 N·m (J1~J6) | 요구사항별 |")
    print("|---|---|---|---|---|---|---|---|")
    fails = []
    for kg in kgs:
        r = run(kg)
        req = " ".join(f"{k} {'✓' if all(v) else '✗'}{sum(v)}/{len(v)}" for k, v in sorted(r["by"].items()) if k != "참고")
        a, b = r["r16"]["wrist"], r["r16"]["elbow"]
        print(f"| {kg:.0f} kg | {r['cap']:.2f} | {' · '.join(f'{a:.0f}/{b:.0f}' for a, b in r['stops9'])} | {a[1]:.0f}/{a[0]:.0f} · {a[2]:.1f} · {a[3]:.1f} / "
              f"{b[1]:.0f}/{b[0]:.0f} · {b[2]:.1f} · {b[3]:.1f} | {r['t05']:.2f} | {r['t06']:.2f} | {np.round(r['tau11'], 1).tolist()} | {req} |", flush=True)
        fails += [(kg,) + x for x in r["rows"] if x[0] != "참고" and not x[2]]
    if fails:
        print("\n실패 행")
        for f in fails:
            print(f"  {f[0]:.0f} kg {f[1]}: {f[2]}")
    print("전체", "PASS" if not fails else "FAIL")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
