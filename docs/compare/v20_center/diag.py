"""각 자세 목표에서 모든 IK 해(시작점 300)의 여유와 막는 것. 벽 있음 기준."""
import json, sys
import mujoco, numpy as np
import armlib as A, vertical_kin as VK, solve_keyframes as SK
m = A.load_model(no_wall=False); d = mujoco.MjData(m)
lo, hi = A.act_range(m)[:, 0], A.act_range(m)[:, 1]
out = {}
for key in ("seated", "lean_forward", "reclined", "standing", "portrait"):
    p, R = SK.T(key)
    sols = VK.ik_multi(m, p, R, VK.default_seeds(m, n=300, seed=1))
    rows = []
    for q in sols:
        kid = m.key(key).id
        d.qpos[:] = A.q7(q); d.mocap_pos[:] = m.key_mpos[kid].reshape(-1, 3); d.mocap_quat[:] = m.key_mquat[kid].reshape(-1, 4)
        mujoco.mj_forward(m, d)
        cl = A.clearances(m, d); sc, pair = A.self_clearance(m, d, detail=True)
        lim = bool(np.any(q < lo - 1e-9) or np.any(q > hi + 1e-9))
        cons = [(m.geom(d.contact[i].geom1).name, m.geom(d.contact[i].geom2).name) for i in range(d.ncon)]
        terms = {"벽": cl["wall_mm"] - 80, "책상": cl["desk_mm"] - 50, "자기": sc * 1000 - 5}
        worst = min(terms, key=terms.get)
        mg = -999 if (cons or lim) else terms[worst]
        rows.append(dict(q_deg=np.round(np.degrees(q)).tolist(), margin=round(float(mg), 1), wall_mm=round(cl["wall_mm"], 1), wall_geom=cl["wall_geom"],
                         desk_mm=round(cl["desk_mm"], 1), self_mm=round(sc * 1000, 1), self_pair=pair, contacts=cons[:3], joint_limit=lim, limiting=worst))
    rows.sort(key=lambda r: -r["margin"])
    out[key] = rows
    b = rows[0] if rows else None
    print(key, len(rows), "해 · 최선:", b and {k: b[k] for k in ("margin", "limiting", "wall_mm", "wall_geom", "desk_mm", "self_mm", "self_pair", "contacts")})
json.dump(out, open(sys.argv[1], "w"), ensure_ascii=False, indent=1)
