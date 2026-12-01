"""탐색 결과에서 고른 후보 V1(사진형)·V2와 예전 치수를 전체 판정해 tune_results.json(그림용, V1) · picks.json(표용)으로 남긴다.

실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/vertical_tune/pick.py
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import tune as TU  # noqa: E402

PICKS = {
    "수직 다관절 V1(사진형)": dict(L1=0.50, L2=0.35, hs=0.12, ox=0.0, w=0.10, v=0.08),
    "수직 다관절 V2": dict(L1=0.50, L2=0.30, hs=0.10, ox=0.06, w=0.05, v=0.0),
    "예전 수직 다관절(L1 400·L2 360)": TU.BASE_P,
}


def main():
    res = {}
    for name, p in PICKS.items():
        o = TU.evaluate(p, n_seed=60, full=True)
        o["name"] = name
        res[name] = o
        print("==", name, TU.summary(o))
        for tag in ("wall", "nowall"):
            for k, v in o[tag].items():
                if isinstance(v, dict):
                    print(f"  {tag:6s} {k:16s} {v.get('margin', 0):7.1f} {v.get('why')} 벽 {v.get('wall')} 돌출 {v.get('protr')}"
                          + (f" 상승 {v['rise_mm']:.0f}" if 'rise_mm' in v else "") + (f" {v['frac'] * 100:.0f}% 눈 {v.get('eye_mm', 0):.0f} {v.get('stop_why')}" if 'frac' in v else ""))
        print("  영상", {k: (round(v['margin'], 1), v['why'], v.get('protr'), v.get('wall')) for k, v in o["video"].items() if k != "targets"})
        print("  토크", {k: v for k, v in o.get("torque", {}).items() if k != "spring_coef"})
    json.dump(res, open(HERE / "picks.json", "w"), ensure_ascii=False, indent=1, default=float)
    v1 = dict(res["수직 다관절 V1(사진형)"])
    json.dump(v1, open(HERE / "tune_results.json", "w"), ensure_ascii=False, indent=1, default=float)


if __name__ == "__main__":
    main()
