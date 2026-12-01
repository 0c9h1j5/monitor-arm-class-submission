"""v1.9 후보를 '책상 뒤 가운데 클램프(x = 0) + 뒷벽 없음'으로 다시 푼다(보기용, 확정 장면은 그대로).

- 장면: design_v19 변형 장면에서 뒷벽·벽 앞 케이블 막대를 치우고 클램프를 x = 0에 둔다.
- 판정: 책상 50 mm · 팔–모니터 자기 여유 5 mm · 접촉 0 · 관절 한도(지금 값). 벽 판정 대신
  '책상 뒤 끝(y = 0.35 m)에서 팔·모니터가 뒤로 튀어나간 거리(mm)'를 잰다(움직이는 부품 + J1 칼라).
- 팔꿈치 방향(J2 부호)은 두 방향을 다 풀어, 다섯 자세가 되고 최대 뒤 돌출이 작은 쪽을 고른다.
- 자세: 앉기, 숙이기(거북목 경고 정지: 따라가다 추종 몫 3 mm를 더한 여유를 못 지키는 점 앞), 기대기,
  서기(모션데스크 최소 상승), 세로 피벗(1.26 m에서 0 → 90°), 앉기 → 기대기 이동(목표 직선·자세 slerp 40등분, 연속 해).

실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/center_nowall/center_v19.py
"""
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import design_v19 as D  # noqa: E402
import pick_v19 as P  # noqa: E402

A = D.A
K = D.K
DESK_BACK = 0.35
_orig = D.variant_xml


J4_WIDE = False  # True: 참고용으로 J4 한도를 ±120°로 넓혀 본다


def variant_nowall(*a, **k):
    s = _orig(*a, **k)
    if J4_WIDE:
        s = D._rep(s, 'name="j4_swivel_yaw" type="hinge" axis="0 0 1" range="-1.5708 1.5708"',
                   'name="j4_swivel_yaw" type="hinge" axis="0 0 1" range="-2.0944 2.0944"')
    s = D._rep(s, '<body name="wall" pos="0 0.44 1.0">', '<body name="wall" pos="0 9.0 1.0">')  # 뒷벽 치움
    s = D._rep(s, '<body name="cable_rod" pos="0.45 0.408 0">', '<body name="cable_rod" pos="0.45 9.0 0">')
    return s


D.variant_xml = variant_nowall
CANDS = {n: dict(p, bx=0.0) for n, p in P.CANDS.items()}
BACK = np.array([0.0, 1.0, 0.0])


def protrusion(m, d):
    """책상 뒤 끝에서 뒤로 나간 최대 거리 mm와 그 부품."""
    best, nm, pt = -1e9, "", None
    for g in A.arm_geoms(m, include_fixed_rotating=True) + [m.geom("monitor_panel").id]:
        y = A.geom_extent(m, d, g, BACK)
        if y > best:
            best, nm = y, m.geom(g).name
            pt = d.geom_xpos[g].copy()
            pt[1] = y
    return (best - DESK_BACK) * 1000, nm, pt


def judge(m, d, q, key, dz=0.0, keep=0.0):
    lo, hi = A.act_range(m)[:, 0], A.act_range(m)[:, 1]
    D.set_pose(m, d, q, key, dz)
    pr, pn, pt = protrusion(m, d)
    cl = A.clearances(m, d)
    sc, pair = A.self_clearance(m, d, detail=True)
    sc *= 1000
    info = dict(protr=pr, protr_geom=pn, desk=cl["desk_mm"], self=sc, pair=pair)
    over = np.maximum(lo - q, q - hi)
    if over.max() > 1e-9:
        j = int(np.argmax(over))
        return -998.0, dict(info, why=f"J{j + 1} 한도 {math.degrees(over[j]):+.0f}° 넘음")
    if d.ncon:
        c = d.contact[0]
        return -999.0, dict(info, why=f"접촉 {m.geom(c.geom1).name}–{m.geom(c.geom2).name} (깊이 {-c.dist * 1000:.0f} mm)")
    terms = {f"책상 {cl['desk_mm']:.0f} mm(기준 50)": cl["desk_mm"] - 50 - keep, f"자기 {sc:.1f} mm(기준 5, {pair})": sc - 5 - keep}
    why = min(terms, key=terms.get)
    return terms[why], dict(info, why=why)


def solve(m, d, g, key, p, R, sign, dz=0.0, keep=0.0, q_near=None):
    sols, _ = K.ik(g, p - np.array([0, 0, dz]), R)
    out = [(*judge(m, d, q, key, dz, keep), q) for q in sols if np.sign(q[1]) == sign]
    if not out:
        return None
    if q_near is not None:
        return min(out, key=lambda o: np.max(np.abs(o[2][:5] - q_near[:5])))
    ok = [o for o in out if o[0] >= 0]
    return min(ok, key=lambda o: o[1]["protr"]) if ok else max(out, key=lambda o: o[0])


def rec(o, **extra):
    return dict(margin=o[0], q=o[2].tolist(), **o[1], **extra)


def run(p, sign):
    m = D.model(p["La"], p["Lp"], p["c"], bx=0.0)
    d = mujoco.MjData(m)
    g = K.geometry(m)
    out = {}
    for key in ("seated", "reclined", "portrait"):
        o = solve(m, d, g, key, *D.T(key), sign)
        out[key] = None if o is None else rec(o)
        if o is None:
            out[key] = dict(margin=-997.0, why="역기구학 해 없음(팔 길이 밖)")
    st = None
    for i in range(0, 121):
        dz = 0.005 * i
        o = solve(m, d, g, "standing", *D.T("standing"), sign, dz=dz)
        if o is not None and o[0] >= 0:
            st = rec(o, rise_mm=dz * 1000, dz=dz)
            break
    out["standing"] = st or dict(margin=-997.0, why="모션데스크 0~600 mm에서 해 없음")
    ps, Rs = D.T("seated")
    pl, Rl = D.T("lean_forward")
    hold, s, nxt = None, 0.0, None
    while s <= 1.0 + 1e-9:
        pp, R = D.slerp(ps, Rs, pl, Rl, s)
        o = solve(m, d, g, "lean_forward", pp, R, sign, keep=3.0)
        if o is None or o[0] < 0:
            nxt = o
            break
        hold = (s, o)
        s += 0.01
    if hold:
        D.set_pose(m, d, hold[1][2], "lean_forward")
        eye = A.pose_metrics(m, d)["dist_m"] * 1000
        out["lean_forward"] = rec(hold[1], frac=hold[0], eye_mm=eye,
                                  stop_why="목표 도달" if hold[0] >= 1 - 1e-9 else ("해 없음" if nxt is None else nxt[1]["why"]))
    else:
        out["lean_forward"] = dict(margin=-997.0, why="앉기부터 안 됨")
    # 세로 피벗
    pp = ps.copy()
    pp[2] = A.PIVOT_CENTER_Z + 0.006
    _, Rp = D.T("portrait")
    ang = 1.0 if np.abs(A.roll_about_normal(Rs, math.pi / 2) - Rp).max() < np.abs(A.roll_about_normal(Rs, -math.pi / 2) - Rp).max() else -1.0
    worst, qn, pmax = (1e9, ""), None, -1e9
    for k in range(19):
        o = solve(m, d, g, "portrait", pp, A.roll_about_normal(Rs, ang * math.radians(5 * k)), sign, q_near=qn)
        if o is None:
            worst = (-997.0, f"{5 * k}°에서 해 없음")
            break
        qn = o[2]
        pmax = max(pmax, o[1]["protr"])
        if o[0] < worst[0]:
            worst = (o[0], f"{5 * k}° {o[1]['why']}")
    out["pivot"] = dict(margin=worst[0], why=worst[1], protr=pmax)
    # 앉기 → 기대기 이동
    pr_, Rr = D.T("reclined")
    qn = np.array(out["seated"]["q"]) if out["seated"].get("q") else None
    worst, pmax, wq = (1e9, ""), -1e9, None
    for k in range(41):
        pp, R = D.slerp(ps, Rs, pr_, Rr, k / 40)
        o = solve(m, d, g, "reclined", pp, R, sign, q_near=qn)
        if o is None:
            worst = (-997.0, f"{k / 40 * 100:.0f}%에서 해 없음")
            break
        qn = o[2]
        if o[1]["protr"] > pmax:
            pmax, wq = o[1]["protr"], (k / 40, o[2].tolist())
        if o[0] < worst[0]:
            worst = (o[0], f"{k / 40 * 100:.0f}% {o[1]['why']}")
    out["path_sr"] = dict(margin=worst[0], why=worst[1], protr=pmax, at=wq)
    keys = ("seated", "lean_forward", "reclined", "standing", "portrait", "pivot", "path_sr")
    ok = all(out[k] is not None and out[k]["margin"] >= 0 for k in keys)
    mx = max(out[k].get("protr", -1e9) for k in keys if out[k].get("protr") is not None)
    nfail = sum(1 for k in keys if out[k]["margin"] < 0)
    j4 = max((abs(out[k]["q"][3]) for k in keys if out[k].get("q")), default=0.0)
    return dict(ok=ok, sign=sign, max_protr=mx, nfail=nfail, j4_max_deg=math.degrees(j4), poses=out)


def main():
    global J4_WIDE
    res = {}
    for name, p in CANDS.items():
        rs = [run(p, s) for s in (1.0, -1.0)]
        best = min(rs, key=lambda r: (r["nfail"], r["max_protr"]))
        res[name] = dict(params=p, best=best, other=[r for r in rs if r is not best][0])
        P_ = best["poses"]
        print(f"\n== {name} (팔꿈치 부호 {best['sign']:+.0f}) 전체 {'통과' if best['ok'] else '실패'} · 최대 뒤 돌출 {best['max_protr']:.0f} mm")
        for k, v in P_.items():
            print(f"  {k:13s} 여유 {v['margin']:7.1f} · 뒤 돌출 {v.get('protr', float('nan')):6.0f} mm({v.get('protr_geom', '')}) · {v.get('why', '')}"
                  + (f" · 상승 {v['rise_mm']:.0f}" if 'rise_mm' in v else "")
                  + (f" · {v['frac'] * 100:.0f}% 눈 {v['eye_mm']:.0f} 멈춘 까닭 {v['stop_why']}" if 'frac' in v else ""))
        o = res[name]["other"]
        print(f"  (반대 팔꿈치: {'통과' if o['ok'] else '실패'}, 최대 돌출 {o['max_protr']:.0f} mm)")
    J4_WIDE = True
    for name, p in CANDS.items():
        rs = [run(p, s) for s in (1.0, -1.0)]
        w = min(rs, key=lambda r: (r["nfail"], r["max_protr"]))
        res[name]["j4_wide"] = w
        print(f"[참고 J4 ±120°] {name}: {'통과' if w['ok'] else '실패'} · 최대 돌출 {w['max_protr']:.0f} mm · J4 최대 {w['j4_max_deg']:.0f}°"
              + ("" if w["ok"] else " · " + "; ".join(f"{k} {v['why']}" for k, v in w["poses"].items() if v["margin"] < 0)))
    J4_WIDE = False
    json.dump(res, open(HERE / "center_results.json", "w"), ensure_ascii=False, indent=1, default=float)


if __name__ == "__main__":
    main()
