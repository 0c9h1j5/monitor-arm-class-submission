"""클램프를 책상 뒤 끝에서 사용자 쪽으로 0·50·100·150·200 mm 옮겨 V1·V3·V4를 벽 있음·없음으로 다시 판정(새 목표, 보기용).

각 경우 기록: 전체 판정, 벽 있음 앉기 → 기대기 통과·시간(R-11 속도 한도), 같은 앉기 해에서 숙이기 따라가는 정도,
5자세(벽 있음) 최소 벽 여유·책상 여유·팔–모니터 자기 여유, 팔(링크)–사용자(머리·몸통·팔) 최소 거리, 책상 위 점유 깊이(책상 뒤 끝 → 베이스 앞면).
결과: clamp_forward.json
실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/vertical_tune/center_eye/clamp_forward.py   (약 2분)
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import eval_center as EC  # noqa: E402
import plan_path as PP  # noqa: E402
import search_center as SC  # noqa: E402
import tune as TU  # noqa: E402

ARMS = {
    "V1": dict(L1=0.50, L2=0.35, hs=0.12, ox=0.0, w=0.10, v=0.08),
    "V3": dict(L1=0.45, L2=0.30, hs=0.18, ox=0.0, w=0.10, v=0.08, sh_deg=110),
    "V4": dict(L1=0.40, L2=0.25, hs=0.15, ox=0.0, w=0.10, v=0.08, sh_deg=110),
}
FWDS = (0.0, 0.05, 0.10, 0.15, 0.20)
USER = ("head_geom", "torso_geom", "arm_left_geom", "arm_right_geom")


def user_dist(arm, o):
    m, d = arm.m, arm.d
    names = [m.geom(g).name for g in range(m.ngeom)]
    ug = [m.geom(n).id for n in USER if n in names]
    ft = np.zeros(6)
    best = 1e9
    for k in ("seated", "reclined", "portrait", "standing", "lean_forward"):
        q = o["wall"].get(k, {}).get("q")
        if not q:
            continue
        arm.judge(np.array(q), k, o["wall"][k].get("dz", 0.0))
        for a in arm.links + [m.geom("monitor_panel").id]:
            for b in ug:
                best = min(best, mujoco.mj_geomDistance(m, d, a, b, 0.5, ft))
    return best * 1000


def main():
    EC.use_new_targets()
    res = []
    for name, base in ARMS.items():
        for fwd in FWDS:
            p = dict(base, fwd=fwd)
            o = TU.evaluate(p, n_seed=40, full=True)
            arm = TU.Arm(p)
            w = o["wall"]
            w.setdefault("path_sr", dict(margin=-997.0, why="앉기부터 실패"))
            keys = ("seated", "reclined", "portrait", "standing", "lean_forward")
            row = dict(arm=name, fwd_mm=fwd * 1000, n_fail_all=SC.full_fails(o), summary=TU.summary(o),
                       path_wall=w["path_sr"]["margin"] >= 0, path_why=w["path_sr"]["why"],
                       t_path_wall=PP.check(arm, w["path_sr"]["q_path"])[2] if w["path_sr"].get("q_path") else None,
                       lean_wall=w.get("lean_forward", {}).get("frac"), lean_nowall=o["nowall"].get("lean_forward", {}).get("frac"),
                       wall_min=min(w[k]["wall"] for k in keys if w.get(k, {}).get("wall") is not None),
                       desk_min=min(w[k]["desk"] for k in keys if w.get(k, {}).get("desk") is not None),
                       self_min=min(w[k]["self"] for k in keys if w.get(k, {}).get("self") is not None),
                       user_min=user_dist(arm, o), occupy_mm=(0.35 - (0.32 - fwd - 0.065)) * 1000,
                       torque=o.get("torque"), result=o)
            res.append(row)
            print(f"{name} 앞 {fwd * 1000:3.0f} mm | 실패 {row['n_fail_all']} | 벽 있음 이동 {'통과' if row['path_wall'] else '실패(' + row['path_why'] + ')'} "
                  f"{row['t_path_wall'] and round(row['t_path_wall'], 2)} s · 숙이기 {row['lean_wall']} / 벽 없음 {row['lean_nowall']} | 벽 최소 {row['wall_min']:.0f} · 책상 {row['desk_min']:.0f} · 자기 {row['self_min']:.1f} · "
                  f"사용자 {row['user_min']:.0f} mm · 점유 {row['occupy_mm']:.0f} mm | {row['summary']}", flush=True)
    json.dump(res, open(HERE / "clamp_forward.json", "w"), ensure_ascii=False, indent=1, default=float)


if __name__ == "__main__":
    main()
