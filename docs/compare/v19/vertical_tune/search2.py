"""사진·영상 출발 치수 격자(CyboPal 사진 비율 추정: 어깨 120~150 mm, 손목 띄움 100~200 mm, 손목이 화면 중심 위를 잡음) +
1단계(search_log.txt, 손목 오프셋 0~100 mm 격자) 상위 → 전체 판정(숙이기·피벗·앉기→기대기·영상 동작).

실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/vertical_tune/search2.py   (이 맥에서 약 6분)
"""
import ast
import itertools
import json
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import search as S1  # noqa: E402
import tune as TU  # noqa: E402

GRID = dict(L1=(0.35, 0.40, 0.45, 0.50), L2=(0.30, 0.35, 0.40, 0.45), hs=(0.12, 0.15), ox=(0.0, 0.06), w=(0.10, 0.15, 0.20), v=(0.0, 0.08))


def stage1_from_log():
    rows = []
    for line in open(HERE / "search_log.txt", encoding="utf-8"):
        mm = re.match(r"\s*\d+ L1 ([\d.]+) L2 ([\d.]+) hs ([\d.]+) ox ([\d.]+) w ([\d.]+) \|.*점수 \(np\.float64\(([\d.]+)\), (?:np\.float64\()?(-?[\d.]+)", line)
        if mm:
            L1, L2, hs, ox, w, f, nw = map(float, mm.groups())
            rows.append((f, nw, dict(L1=L1, L2=L2, hs=hs, ox=ox, w=w, v=0.0)))
    return sorted(rows, key=lambda r: (r[0], r[1]))


def main():
    t0 = time.time()
    rows = []
    for vals in itertools.product(*GRID.values()):
        p = dict(zip(GRID, vals))
        o = TU.evaluate(p, n_seed=30, full=False)
        rows.append((*S1.score(o), p))
        print(f"{len(rows):3d} {TU.summary(o)} 점수 {S1.score(o)}", flush=True)
    rows.sort(key=lambda r: (r[0], r[1]))
    print(f"사진 격자 1단계 {time.time() - t0:.0f}s", flush=True)
    old = stage1_from_log()
    picks = [r[2] for r in rows[:10]] + [r[2] for r in old[:8]] + [TU.BASE_P]
    full = []
    for p in picks:
        f = TU.evaluate(p, n_seed=40, full=True)
        full.append(f)
        print("전체", TU.summary(f), "| 토크", {k: round(v, 1) for k, v in f.get("torque", {}).items() if isinstance(v, float)}, flush=True)
    json.dump(dict(stage1_photo=[dict(params=r[2], score=[r[0], r[1]]) for r in rows], stage1_old_top=[dict(params=r[2], score=[r[0], r[1]]) for r in old[:20]],
                   full=full), open(HERE / "search_results.json", "w"), ensure_ascii=False, indent=1, default=float)
    print(f"끝 {time.time() - t0:.0f}s")


if __name__ == "__main__":
    main()
