"""균형 스프링 장력 설정 오차를 동역학에 넣은 시험(v2.0).

다른 시험은 장면이 gravcomp로 모니터 무게를 정확히 빼는 '이상 보상'이고, 설정 오차 1 kg 몫은 남는 정지 부하로 숫자로만 더한다.
여기서는 어깨 균형 스프링 장력 설정 오차 ±1 kg을 모니터 무게 중심에 ±1 kg·g 힘으로 실제로 건다(어깨·팔꿈치·손목 모두).
제어기는 멈춘 상태의 토크 잔차로 오차를 한 번 찾아(설치 보정) 그만큼의 토크를 보탠다(동역학 모델 자체는 오차를 모른다). 모니터 2·10 kg × 오차 ±1 kg에서
R-09(세 누름 시점, 정지·제동 토크·체결 뒤 흐름), R-16·R-11(손목 쿠션 충돌, 정지 기준 2 kg 100 ms·10 kg 110 ms), R-05, R-06을 다시 돌린다. 실패가 있으면 종료 코드 1.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/spring_check.py
"""
from __future__ import annotations

import sys

import armlib as A
import sim_safety as S


def main():
    print("| 모니터 | 스프링 오차 | R-09 | R-16·R-11 (손목) | R-05 | R-06 | 판정 |")
    print("|---|---|---|---|---|---|---|")
    fails = []
    for kg in (2.0, 10.0):
        for err in (+1.0, -1.0):
            out = {}
            for name, fn in (("R-09", S.sc_stop), ("R-16", lambda s: S._torque_case(s, "default", "wrist")),
                             ("R-05", S.sc_stand2rec), ("R-06", S.sc_pivot)):
                sim = S.Sim(False, kg)
                sim.set_spring(err)  # 동역학 오차 + 멈춘 상태에서 찾은 보상(토크 잡음 0.05 N·m는 무시할 크기)
                _, rows = fn(sim)
                rows = [r for r in rows if r[0] != "참고"]
                ok = all(r[2] for r in rows)
                out[name] = (ok, rows)
                fails += [(kg, err, r) for r in rows if not r[2]]
            st = [r[1].split("확인(정지) ")[1].split(" ms")[0] for r in out["R-09"][1] if "확인(정지)" in r[1]]
            drift = [r[1].split("흐름 ")[1].split(" mm")[0] for r in out["R-09"][1] if "흐름" in r[1]]
            r16 = out["R-16"][1]
            t05 = [r[1].split("도달 ")[1].split(" s")[0] for r in out["R-05"][1] if r[0] == "R-05" and "도달 " in r[1]][0]
            t06 = [r[1].split("피벗 전체 ")[1].split(" s")[0] for r in out["R-06"][1] if r[0] == "R-06" and "피벗 전체 " in r[1]][0]
            ok_all = all(v[0] for v in out.values())
            print(f"| {kg:.0f} kg | {err:+.0f} kg | 정지 {'·'.join(st)} ms, 흐름 {'·'.join(drift)} mm {'PASS' if out['R-09'][0] else 'FAIL'} | "
                  f"정지 {r16[1][1].split('확인(정지) ')[1].split(' ms')[0]} ms(기준 ≤ {S.r16_stop_limit(kg):.0f}) · {r16[5][1].split('·')[0].split(') ')[-1].strip()} {'PASS' if out['R-16'][0] else 'FAIL'} | "
                  f"{t05} s {'PASS' if out['R-05'][0] else 'FAIL'} | {t06} s {'PASS' if out['R-06'][0] else 'FAIL'} | {'PASS' if ok_all else 'FAIL'} |", flush=True)
    for kg, err, r in fails:
        print(f"  FAIL {kg:.0f} kg {err:+.0f} kg {r[0]}: {r[1]}")
    print("전체", "PASS" if not fails else "FAIL")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
