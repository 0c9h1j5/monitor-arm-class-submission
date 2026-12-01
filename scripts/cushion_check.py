"""쿠션 충돌 판정(v1.6, 재검수 높음 2): 접점 2곳(손목(J5) 하우징, 팔꿈치(J3) 하우징) × 모니터 2·4·6·8·10 kg ×
쿠션 재료 범위 양 끝(PORON 4701-50-15 CFD 55~97 kPa → 할선 탄성률 220·388 kPa × 반발 계수 0.1·0.6)에서 R-11 접촉력 80 N·관절 토크 한도와 R-16(감지 40 ms·정지 100 ms, 8~10 kg은 110 ms·
되돌림 15 ± 3 mm)을 함께 본다. 쿠션 재료와 모델은 sim_safety.CUSHION. 실패가 하나라도 있으면 종료 코드 1.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/cushion_check.py
"""
from __future__ import annotations

import sys

import armlib as A
import sim_safety as S


def main():
    kgs = (2.0, 4.0, 6.0, 8.0, 10.0)
    Es = (S.CUSHION["E"][0], S.CUSHION["E"][2])
    es = (S.CUSHION["e"][0], S.CUSHION["e"][2])
    m0 = A.load_model()
    print(f"쿠션 PORON 4701-50 240 kg/m³ 두께 손목 {S.cush_t(m0, 'cush_wrist') * 1000:.2f} mm · 팔꿈치 {S.cush_t(m0, 'cush_elbow') * 1000:.2f} mm · E {Es[0] / 1e3:.0f}~{Es[1] / 1e3:.0f} kPa · 반발 계수 {es[0]}~{es[1]}")
    print("| 접점 | 모니터 | E kPa | e | 접촉력 최대 N | 쿠션 변형률 | 감지 → 시작 / 20 ms 확인 ms | 되돌림 mm | 관절 토크 최대 N·m | 판정 |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    ok_all = True
    worst = {}
    for case in ("wrist", "elbow"):
        for kg in kgs:
            for E in Es:
                for e in es:
                    sim = S.Sim(False, kg)
                    sim.set_cushion(E, e)
                    res, rows = S._torque_case(sim, "default", case)
                    ok = all(r[2] for r in rows)
                    ok_all &= ok
                    M = res.metrics
                    ev = res.events[0] if res.events else None
                    stop = (M["t_v0"] - ev["t"]) * 1000 if ev and M.get("t_v0") else float("nan")
                    stop_s = (M["t_v0_start"] - ev["t"]) * 1000 if ev and M.get("t_v0_start") else float("nan")
                    back = float(((M["p_final"] - M["p_stop"]) ** 2).sum() ** 0.5 * 1000) if M.get("p_stop") is not None else float("nan")
                    tj = M.get("tau_peak") + M.get("reserve")
                    print(f"| {S.COLLISION_CASES[case]['label']} | {kg:.0f} kg | {E / 1e3:.0f} | {e} | {M.get('fc_peak', 0):.1f} | "
                          f"{M.get('cush_strain', 0) * 100:.0f}% | {stop_s:.0f} / {stop:.0f} | {back:.1f} | {' · '.join(f'{x:.1f}' for x in tj)} | {'PASS' if ok else 'FAIL'} |",
                          flush=True)
                    if not ok:
                        for r in rows:
                            if not r[2]:
                                print("   FAIL:", r[0], r[1])
                    w = worst.setdefault(case, [0.0, 0.0])
                    w[0] = max(w[0], M.get("fc_peak", 0))
                    w[1] = max(w[1], stop)
    for case, (f, st) in worst.items():
        print(f"최악 {S.COLLISION_CASES[case]['label']}: 접촉력 {f:.1f} N, 정지 {st:.0f} ms")
    print("전체", "PASS" if ok_all else "FAIL")
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
