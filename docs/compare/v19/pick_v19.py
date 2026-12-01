"""v1.9 후보 3개 + 지금 팔의 세부 값(design_v19.evaluate)을 candidates.json으로 남긴다.

실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/pick_v19.py
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import design_v19 as D  # noqa: E402

CANDS = {
    "지금 (v1.8)": dict(La=0.21, Lp=0.57, c=0.36, bx=0.0),
    "후보 A": dict(La=0.32, Lp=0.36, c=0.25, bx=-0.20),
    "후보 B": dict(La=0.34, Lp=0.38, c=0.30, bx=-0.25),
    "후보 C": dict(La=0.38, Lp=0.42, c=0.36, bx=-0.31),
}

if __name__ == "__main__":
    out = {}
    for name, p in CANDS.items():
        r = D.evaluate(p["La"], p["Lp"], p["c"], full=True, bx=p["bx"])
        P = r["poses"]
        qs = np.array([P[k]["q"] for k in ("seated", "lean_forward", "reclined", "standing", "portrait")])
        r["q_range_deg"] = [[round(float(np.degrees(qs[:, i].min()))), round(float(np.degrees(qs[:, i].max())))] for i in range(6)]
        out[name] = r
        print(name, r["ok"], "Δ", P["standing"]["rise_mm"], "lean", round(P["lean_forward"]["frac"], 2), round(P["lean_forward"]["eye_mm"]),
              "wall min", round(min(P[k]["wall"] for k in ("seated", "lean_forward", "reclined", "standing", "portrait"))),
              "self min", round(min(P[k]["self"] for k in ("seated", "lean_forward", "reclined", "standing", "portrait")), 1),
              "pivot", round(P["pivot"]["margin"], 1), "q3 stand", round(float(np.degrees(P["standing"]["q"][2]))),
              "Mjj", np.round(r["torque"]["Mjj"], 2).tolist(), "J3err", round(r["torque"]["j3_spring_err_Nm"], 2), "ranges", r["q_range_deg"])
    json.dump(out, open(HERE / "candidates.json", "w"), ensure_ascii=False, indent=1, default=float)
