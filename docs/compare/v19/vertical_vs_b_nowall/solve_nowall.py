"""수직 다관절 6축(ba82bc0) vs 데스커형 후보 B — 뒷벽 없음(벽·벽 앞 케이블 제거), 같은 옆 클램프 x −250 mm · 책상 뒤 끝. 보기용.

- 판정: 책상 50 mm · 팔–모니터 자기 여유 5 mm · 접촉 0 · 관절 한도(그대로). 벽 대신 뒤 돌출 = 팔·모니터(제자리 회전 베이스 부품 포함) 최대 y − 책상 뒤 끝 0.35 m.
- 해 고르기: 통과하는 해 중 뒤 돌출이 가장 작은 해(없으면 여유가 가장 큰 해). B는 팔꿈치 두 방향을 다 풀어 실패가 적고 돌출이 작은 쪽.
- 자세: 앉기, 숙이기(목표까지 1 %씩, 추종 몫 3 mm), 기대기, 서기(모션데스크 없이 먼저, 안 되면 최소 상승), 세로 자세, 피벗(1.26 m에서 0 → 90°), 앉기 → 기대기 이동(40등분, 연속 해) 최대 뒤 돌출.
- 어깨 정지 중력 토크(모니터 6 kg, 스프링·보상 없이): 수직 다관절 어깨 피치, B J3.

실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/vertical_vs_b_nowall/solve_nowall.py
"""
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "vertical_vs_b"))
sys.path.insert(0, str(HERE.parent / "center_nowall"))
sys.path.insert(0, str(HERE.parent))
import solve_vertical as S  # noqa: E402
import center_v19 as CV  # noqa: E402  (불러오면 design_v19 변형 장면에서 뒷벽·케이블을 치운다)

D, A = S.D, S.A
_vx = S.vert_xml


def vert_xml_nowall(*a, **k):
    s = _vx(*a, **k)
    s = S.rep(s, '<body name="wall" pos="0 0.44 1.0">', '<body name="wall" pos="0 9.0 1.0">')
    return S.rep(s, '<body name="cable_rod" pos="0.316 0.408 0">', '<body name="cable_rod" pos="0.316 9.0 0">')


S.vert_xml = vert_xml_nowall


def judge(m, d, q, key, dz=0.0, keep=0.0):
    d.qpos[:] = q
    S.set_mocap(m, d, key, dz)
    mujoco.mj_forward(m, d)
    moving = S.subtree_geoms(m, "arm_turret")
    up, back = np.array([0, 0, 1.0]), np.array([0, 1.0, 0])
    desk = (min(-A.geom_extent(m, d, g, -up) for g in moving) - (0.72 + dz)) * 1000
    gy = max(moving, key=lambda g: A.geom_extent(m, d, g, back))
    maxy = A.geom_extent(m, d, gy, back)
    pt = d.geom_xpos[gy].copy()
    pt[1] = maxy
    mon = [g for g in range(m.ngeom) if m.geom_bodyid[g] in (m.body("monitor_mount").id, m.body("webcam_unit").id)]
    ft = np.zeros(6)
    sc, pair = 1e9, ""
    for a in S.LINKS + S.FOREARM:
        for b in mon:
            if a in S.FOREARM and m.geom(b).name == "vesa_plate":
                continue
            r = mujoco.mj_geomDistance(m, d, m.geom(a).id, b, 0.3, ft)
            if r < sc:
                sc, pair = r, f"{a}–{m.geom(b).name}"
    sc *= 1000
    info = dict(desk=desk, self=sc, pair=pair, protr=(maxy - CV.DESK_BACK) * 1000, protr_geom=m.geom(gy).name, protr_pt=pt.tolist())
    lo, hi = m.jnt_range[:, 0], m.jnt_range[:, 1]
    over = np.maximum(lo - q, q - hi)
    if over.max() > 1e-9:
        return -998.0, dict(info, why=f"{m.joint(int(np.argmax(over))).name} 한도 {math.degrees(over.max()):+.0f}°")
    if d.ncon:
        c = d.contact[0]
        return -999.0, dict(info, why=f"접촉 {m.geom(c.geom1).name}–{m.geom(c.geom2).name}")
    terms = {f"책상 {desk:.0f} mm(기준 50)": desk - 50 - keep, f"자기 {sc:.1f} mm(기준 5, {pair})": sc - 5 - keep}
    why = min(terms, key=terms.get)
    return terms[why], dict(info, why=why)


def solve(m, key, p, R, dz=0.0, keep=0.0, q_near=None, rng=None):
    d = mujoco.MjData(m)
    starts = [q_near] if q_near is not None else S.seeds(m, rng)
    out = []
    for q0 in starts:
        q, ok = S.ik(m, p, R, q0, dz)
        if ok:
            out.append((*judge(m, d, q, key, dz, keep), q))
    if not out:
        return None
    if q_near is not None:
        return out[0]
    good = [o for o in out if o[0] >= 0]
    return min(good, key=lambda o: o[1]["protr"]) if good else max(out, key=lambda o: o[0])


def rec(o, **k):
    return dict(margin=o[0], q=o[2].tolist(), **o[1], **k)


def eye_dist(m, q, key):
    d = mujoco.MjData(m)
    d.qpos[:] = q
    S.set_mocap(m, d, key)
    mujoco.mj_forward(m, d)
    return float(np.linalg.norm(d.site_xpos[m.site("eye_center").id] - d.site_xpos[m.site("monitor_center").id])) * 1000


def vertical():
    rng = np.random.default_rng(0)
    m = S.vmodel()
    T = D.T
    V = {}
    for key in ("seated", "reclined", "portrait"):
        o = solve(m, key, *T(key), rng=rng)
        V[key] = rec(o) if o else dict(margin=-997.0, why="역기구학 해 없음")
    o = solve(m, "standing", *T("standing"), rng=rng)
    V["standing_no_desk"] = rec(o, rise_mm=0.0, dz=0.0) if o else dict(margin=-997.0, why="역기구학 해 없음")
    if o is not None and o[0] >= 0:
        V["standing"] = V["standing_no_desk"]
    else:
        for i in range(1, 41):
            dz = 0.010 * i
            o2 = solve(S.vmodel(dz), "standing", *T("standing"), dz=dz, rng=rng)
            if o2 is not None and o2[0] >= 0:
                V["standing"] = rec(o2, rise_mm=dz * 1000, dz=dz)
                break
    ps, Rs = T("seated")
    pl, Rl = T("lean_forward")
    ref = V["seated"]["margin"] < 0  # 앉기부터 기준 밖이면 참고: 앉기 여유보다 나빠지기 전까지(정식 판정 아님)
    floor_, keep = (V["seated"]["margin"] - 0.5, 0.0) if ref else (0.0, 3.0)
    if True:
        qn, hold, s, nxt = np.array(V["seated"]["q"]), None, 0.0, None
        while s <= 1.0 + 1e-9:
            pp, R = D.slerp(ps, Rs, pl, Rl, s)
            o = solve(m, "lean_forward", pp, R, keep=keep, q_near=qn)
            if o is None or o[0] < floor_:
                nxt = o
                break
            hold, qn = (s, o), o[2]
            s += 0.01
        if hold:
            V["lean_forward"] = rec(hold[1], frac=hold[0], eye_mm=eye_dist(m, hold[1][2], "lean_forward"), ref_only=ref,
                                    stop_why="목표 도달" if hold[0] >= 1 - 1e-9 else ("연속 해 끊김" if nxt is None else nxt[1]["why"]))
    pp = ps.copy()
    pp[2] = A.PIVOT_CENTER_Z + 0.006
    _, Rp = T("portrait")
    ang = 1.0 if np.abs(A.roll_about_normal(Rs, math.pi / 2) - Rp).max() < np.abs(A.roll_about_normal(Rs, -math.pi / 2) - Rp).max() else -1.0
    o0 = solve(m, "portrait", pp, Rs, rng=rng)
    qn, worst, pmax = (o0[2] if o0 else None), (1e9, ""), -1e9
    for k in range(19):
        o = solve(m, "portrait", pp, A.roll_about_normal(Rs, ang * math.radians(5 * k)), q_near=qn) if qn is not None else None
        if o is None:
            worst = (-997.0, f"{5 * k}°에서 해 없음(연속 해 끊김)")
            break
        qn, pmax = o[2], max(pmax, o[1]["protr"])
        if o[0] < worst[0]:
            worst = (o[0], f"{5 * k}° {o[1]['why']}")
    V["pivot"] = dict(margin=worst[0], why=worst[1], protr=pmax)
    pr_, Rr = T("reclined")
    qn, worst, pmax = np.array(V["seated"]["q"]), (1e9, ""), -1e9
    for k in range(41):
        pp, R = D.slerp(ps, Rs, pr_, Rr, k / 40)
        o = solve(m, "reclined", pp, R, q_near=qn)
        if o is None:
            worst = (-997.0, f"{k / 40 * 100:.0f}%에서 해 없음(연속 해 끊김)")
            break
        qn, pmax = o[2], max(pmax, o[1]["protr"])
        if o[0] < worst[0]:
            worst = (o[0], f"{k / 40 * 100:.0f}% {o[1]['why']}")
    V["path_sr"] = dict(margin=worst[0], why=worst[1], protr=pmax)
    for key in ("seated", "reclined", "standing", "portrait", "lean_forward", "standing_no_desk"):
        if V.get(key, {}).get("q"):
            kk = "standing" if key.startswith("standing") else key
            V[key]["tau_shoulder"], V[key]["tau_elbow"] = S.torque_vertical(S.vmodel(V[key].get("dz", 0.0)), np.array(V[key]["q"]), kk)
    return V


def b_side():
    orig = D.model
    D.model = lambda La, Lp, c, kg=6.0, b=0.095, bx=0.0: orig(La, Lp, c, kg, b, -0.25)  # CV.run은 bx=0을 넣으므로 옆 클램프로 바꿔 끼움
    try:
        pb = dict(S.P.CANDS["후보 B"])
        rs = [CV.run(pb, s) for s in (1.0, -1.0)]
    finally:
        D.model = orig
    best = min(rs, key=lambda r: (r["nfail"], r["max_protr"]))
    for key, v in best["poses"].items():
        if v.get("q"):
            v["tau_j3"] = S.torque_b(v["q"], key)
    return best


def main():
    V = vertical()
    Bb = b_side()
    json.dump(dict(vertical=V, B=Bb["poses"], B_sign=Bb["sign"]), open(HERE / "vertical_vs_b_nowall.json", "w"), ensure_ascii=False, indent=1, default=float)
    for name, R_ in (("수직 다관절", V), (f"후보 B (팔꿈치 {Bb['sign']:+.0f})", Bb["poses"])):
        print("==", name)
        for k, v in R_.items():
            print(f"  {k:16s} 여유 {v.get('margin', float('nan')):7.1f} 뒤 돌출 {v.get('protr', float('nan')):6.0f} ({v.get('protr_geom', '')}) {v.get('why', '')}"
                  + (f" 상승 {v['rise_mm']:.0f}" if 'rise_mm' in v else "")
                  + (f" 숙이기 {v['frac'] * 100:.0f}% 눈 {v['eye_mm']:.0f} ({v['stop_why']})" if 'frac' in v else "")
                  + (f" 어깨 {v['tau_shoulder']:.1f}" if 'tau_shoulder' in v else "") + (f" J3 {v['tau_j3']:.1f}" if 'tau_j3' in v else ""))


if __name__ == "__main__":
    main()
