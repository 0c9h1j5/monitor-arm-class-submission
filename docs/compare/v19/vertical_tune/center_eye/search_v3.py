"""V3 주변 ±50 mm 짧은 탐색(새 목표, 어깨 ±110°): 벽 있음·없음 전체 판정 + 벽 있음 앉기 → 기대기 시간(R-11 속도 한도, R-05 5 s).

어깨 높이는 고정 기둥이 R-19 150 mm 안(어깨 ≤ 195 mm)인 범위만.
실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/vertical_tune/center_eye/search_v3.py   (약 4분)
"""
import itertools
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import eval_center as EC  # noqa: E402
import plan_path as PP  # noqa: E402
import search_center as SC  # noqa: E402
import tune as TU  # noqa: E402

GRID = dict(L1=(0.40, 0.45, 0.50), L2=(0.25, 0.30, 0.35), hs=(0.15, 0.18, 0.195), w=(0.10, 0.13), v=(0.05, 0.08, 0.11))


def path_time(o, wall):
    qs = o["wall" if wall else "nowall"]["path_sr"].get("q_path")
    if not qs:
        return None
    arm = TU.Arm(o["params"])
    return PP.check(arm, qs)[2]


def main():
    EC.use_new_targets()
    t0 = time.time()
    res = []
    for vals in itertools.product(*GRID.values()):
        p = dict(zip(GRID, vals), ox=0.0, sh_deg=110)
        o = TU.evaluate(p, n_seed=40, full=True)
        o["n_fail_all"] = SC.full_fails(o)
        o["t_path_wall"] = path_time(o, True)
        o["t_path_nowall"] = path_time(o, False)
        res.append(o)
        print(f"{len(res):3d} 실패 {o['n_fail_all']} 숙이기(벽) {o['wall'].get('lean_forward', {}).get('frac')} 이동 {o['t_path_wall'] and round(o['t_path_wall'], 2)} s | {TU.summary(o)}", flush=True)
    res.sort(key=lambda o: (o["n_fail_all"], -(o["wall"].get("lean_forward", {}).get("frac") or 0)))
    json.dump([dict(params=o["params"], n_fail_all=o["n_fail_all"], lean_wall=o["wall"].get("lean_forward", {}).get("frac"),
                    t_path_wall=o["t_path_wall"], summary=TU.summary(o)) for o in res], open(HERE / "search_v3_results.json", "w"), ensure_ascii=False, indent=1, default=float)
    print(f"끝 {time.time() - t0:.0f}s")


if __name__ == "__main__":
    main()
