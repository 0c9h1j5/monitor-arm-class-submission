"""새 목표(화면 중심 = 눈 높이)로 V1 주변 짧은 탐색: 정지 자세 1단계 → 상위 25개 전체 판정(벽 있음·없음, 영상 동작 포함).

실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/vertical_tune/center_eye/search_center.py   (약 5분)
"""
import itertools
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import eval_center as EC  # noqa: E402
import search as S1  # noqa: E402
import tune as TU  # noqa: E402

GRID = dict(L1=(0.45, 0.50, 0.55), L2=(0.30, 0.35, 0.40, 0.45), hs=(0.12, 0.15, 0.18), ox=(0.0, 0.06), w=(0.10, 0.15, 0.20), v=(0.0, 0.08, 0.15))
SH_DEG = 110  # 어깨 피치 ±110°(예전 ±86°는 새 목표 앉기 → 기대기에서 한도에 닿음)


def full_fails(o):
    f = sum(1 for t in ("wall", "nowall") for k in ("seated", "reclined", "portrait", "standing", "lean_forward", "pivot", "path_sr")
            if k not in o[t] or o[t][k]["margin"] < 0)
    f += sum(1 for t in ("wall", "nowall") if o["video"][t]["margin"] < 0)
    return f


def main():
    EC.use_new_targets()
    t0 = time.time()
    rows = []
    for vals in itertools.product(*GRID.values()):
        p = dict(zip(GRID, vals), sh_deg=SH_DEG)
        o = TU.evaluate(p, n_seed=30, full=False)
        rows.append((*S1.score(o), p))
        print(f"{len(rows):3d} {TU.summary(o)} 점수 {S1.score(o)}", flush=True)
    rows.sort(key=lambda r: (r[0], r[1]))
    print(f"1단계 {time.time() - t0:.0f}s", flush=True)
    full = []
    for r in rows[:25]:
        o = TU.evaluate(r[2], n_seed=40, full=True)
        o["n_fail_all"] = full_fails(o)
        full.append(o)
        print("전체", o["n_fail_all"], TU.summary(o), "| 토크", {k: round(v, 1) for k, v in o.get("torque", {}).items() if isinstance(v, float)}, flush=True)
    json.dump(dict(stage1=[dict(params=r[2], score=[r[0], r[1]]) for r in rows], full=full),
              open(HERE / "search_center_results.json", "w"), ensure_ascii=False, indent=1, default=float)
    print(f"끝 {time.time() - t0:.0f}s")


if __name__ == "__main__":
    main()
