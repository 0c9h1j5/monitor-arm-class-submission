"""새 목표(targets_center.json: 화면 중심 = 눈 높이)로 V1·V2·예전 치수를 다시 판정(벽 있음·없음, 5자세·피벗·앉기→기대기·영상 동작).

design_v19.TARGETS를 새 목표로 바꿔 끼워 tune.evaluate를 그대로 쓴다. 결과: center_results.json(그림용 V3은 tune_results_center.json에도).
실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/vertical_tune/center_eye/eval_center.py
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import tune as TU  # noqa: E402

NEW = json.load(open(HERE.parent / "targets_center.json", encoding="utf-8"))["targets"]


def use_new_targets():
    TU.D.TARGETS.clear()
    TU.D.TARGETS.update(NEW)


PICKS = {
    "수직 다관절 V3(새 목표 최근접)": dict(L1=0.45, L2=0.30, hs=0.18, ox=0.0, w=0.10, v=0.08, sh_deg=110),
    "수직 다관절 V1 + 어깨 ±110°": dict(L1=0.50, L2=0.35, hs=0.12, ox=0.0, w=0.10, v=0.08, sh_deg=110),
    "수직 다관절 V1(사진형)": dict(L1=0.50, L2=0.35, hs=0.12, ox=0.0, w=0.10, v=0.08),
    "수직 다관절 V2": dict(L1=0.50, L2=0.30, hs=0.10, ox=0.06, w=0.05, v=0.0),
    "예전 수직 다관절(L1 400·L2 360)": TU.BASE_P,
}


def show(name, o):
    print("==", name, TU.summary(o))
    for tag in ("wall", "nowall"):
        for k, v in o[tag].items():
            if isinstance(v, dict):
                print(f"  {tag:6s} {k:16s} {v.get('margin', 0):7.1f} {v.get('why')} 벽 {v.get('wall')} 돌출 {v.get('protr')}"
                      + (f" 상승 {v['rise_mm']:.0f}" if 'rise_mm' in v else "") + (f" {v['frac'] * 100:.0f}% 눈 {v.get('eye_mm', 0):.0f} {v.get('stop_why')}" if 'frac' in v else ""))
    if "video" in o:
        print("  영상", {k: (round(v['margin'], 1), v['why']) for k, v in o["video"].items() if k != "targets"})
    print("  토크", {k: round(v, 1) for k, v in o.get("torque", {}).items() if isinstance(v, float)})


def main():
    use_new_targets()
    res = {}
    for name, p in PICKS.items():
        o = TU.evaluate(p, n_seed=60, full=True)
        o["name"] = name
        res[name] = o
        show(name, o)
    json.dump(res, open(HERE / "center_results.json", "w"), ensure_ascii=False, indent=1, default=float)
    json.dump(res["수직 다관절 V3(새 목표 최근접)"], open(HERE / "tune_results_center.json", "w"), ensure_ascii=False, indent=1, default=float)


if __name__ == "__main__":
    main()
