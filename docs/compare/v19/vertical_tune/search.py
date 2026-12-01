"""수직 다관절 치수 격자: 1단계 정지 자세만(앉기·기대기·세로·서기 모션데스크 없이) 벽 있음·없음 → 2단계 상위 20개 전체(숙이기·피벗·이동·서기 상승).

실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/vertical_tune/search.py   (이 맥에서 약 5분)
"""
import itertools
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import tune as TU  # noqa: E402

GRID = dict(L1=(0.30, 0.35, 0.40, 0.45, 0.50), L2=(0.30, 0.35, 0.40, 0.45), hs=(0.10, 0.15, 0.20), ox=(0.0, 0.06), w=(0.0, 0.05, 0.10))


def score(o):
    """두 판정의 정지 자세 실패 수, 그다음 최악 여유(클수록 좋음)."""
    f, worst = 0, 1e9
    for tag in ("wall", "nowall"):
        r = o[tag]
        for k in ("seated", "reclined", "portrait"):
            f += r[k]["margin"] < 0
            worst = min(worst, r[k]["margin"])
        st = r.get("standing_no_desk") or r["standing"]
        f += 0.5 * (st["margin"] < 0)  # 서기는 모션데스크로 풀 수 있어 반만
        worst = min(worst, st["margin"])
    return f, -worst


def main():
    t0 = time.time()
    rows = []
    for vals in itertools.product(*GRID.values()):
        p = dict(zip(GRID, vals))
        o = TU.evaluate(p, n_seed=30, full=False)
        o["score"] = score(o)
        rows.append(o)
        print(f"{len(rows):3d} {TU.summary(o)} 점수 {o['score']}", flush=True)
    rows.sort(key=lambda o: o["score"])
    print(f"1단계 {time.time() - t0:.0f}s", flush=True)
    full = []
    for o in rows[:20]:
        f = TU.evaluate(o["params"], n_seed=40, full=True)
        full.append(f)
        print("전체", TU.summary(f), "| 토크", {k: round(v, 1) for k, v in f.get("torque", {}).items() if isinstance(v, float)}, flush=True)
    json.dump(dict(stage1=[dict(params=o["params"], score=o["score"],
                                fails={t: [k for k in ("seated", "reclined", "portrait", "standing") if o[t][k]["margin"] < 0] for t in ("wall", "nowall")})
                           for o in rows], full=full),
              open(HERE / "search_results.json", "w"), ensure_ascii=False, indent=1, default=float)
    print(f"끝 {time.time() - t0:.0f}s")


if __name__ == "__main__":
    main()
