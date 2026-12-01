"""예전 수직 다관절 6축(CyboPal형, 커밋 ba82bc0 장면: 어깨 책상 위 100 mm, L1 0.40 · L2 0.36 m, 손목 3축이 VESA 판 바로 뒤)을
데스커형 후보 B와 같은 조건(옆 클램프 x −250 mm · 책상 뒤 끝, 같은 화면 목표·사람, 모니터 6 kg)으로 풀어 비교한다. 보기용.

- 수직 다관절: 수치 역기구학(감쇠 최소제곱, 시작점 = 예전 키프레임 5개 + 임의 300개), 수렴한 해 중 여유가 가장 큰 해.
- 판정(두 구조 같음): 벽 80 mm · 책상 50 mm · 팔–모니터 자기 여유 5 mm · 접촉 0 · 관절 한도. 뒤 돌출 = 팔·모니터 최대 y − 책상 뒤 끝 0.35 m.
- 숙이기: 앉기 → 숙이기 목표를 1 %씩 따라가다 여유(추종 몫 3 mm 더)를 못 지키면 멈춤(거북목 경고). 세로 피벗: 앉기 화면을 1.26 m로 올려 0 → 90°.
- 어깨 토크: 스프링·중력 보상 없이 정지 중력 토크(모니터 6 kg). B는 J3(평행사변형), 수직 다관절은 어깨 피치.
- B 값은 ../candidates.json(design_v19, 같은 기준)을 그대로 쓰고 토크·뒤 돌출만 여기서 다시 잰다.

실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/vertical_vs_b/solve_vertical.py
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
BX = -0.25
DESK_BACK = 0.35
OLD = (HERE / "vertical_ba82bc0.xml").read_text(encoding="utf-8")
CUR = A.load_model()  # 사람·의자 자세(mocap)는 지금 장면 키프레임을 두 구조에 똑같이 쓴다
LINKS = ("turret_geom", "shoulder_hub", "upper_link", "elbow_hub")
FOREARM = ("forearm_link",)


def rep(s, a, b):
    assert s.count(a) == 1, a
    return s.replace(a, b)


def vert_xml(dz=0.0, W=1600, H=1000):
    s = rep(OLD, '<body name="arm_base" pos="0.38 0.32 0.72">', f'<body name="arm_base" pos="{BX:.4f} 0.32 {0.72 + dz:.4f}">')
    s = rep(s, 'size="0.305 0.015 0.18"\n                        mass="4.5"', 'size="0.305 0.015 0.18"\n                        mass="5.7"')  # 모니터 6 kg(판 0.3 포함)
    s = rep(s, 'offwidth="1600" offheight="1000"', f'offwidth="{W}" offheight="{H}"')
    if dz:
        s = rep(s, '<body name="desk" pos="0 0 0">', f'<body name="desk" pos="0 0 {dz:.4f}">')
        for leg in ("fl", "fr", "bl", "br"):
            a = f'name="desk_leg_{leg}" type="box" pos="'
            i = s.index(a) + len(a)
            j = s.index('"', i)
            x, y, _ = s[i:j].split()
            s = s[:i] + f"{x} {y} {0.345 - dz / 2:.4f}" + s[j:]
            k = s.index('size="0.02 0.02 0.345"', j)
            s = s[:k] + f'size="0.02 0.02 {0.345 + dz / 2:.4f}"' + s[k + len('size="0.02 0.02 0.345"'):]
        for b, xy in (("item_laptop", "0.12 0.12"), ("item_mug", "-0.40 -0.10"), ("item_speaker", "-0.52 -0.15")):
            s = rep(s, f'<body name="{b}" pos="{xy} 0.72">', f'<body name="{b}" pos="{xy} {0.72 + dz:.4f}">')
    return s


def vmodel(dz=0.0, **k):
    return mujoco.MjModel.from_xml_string(vert_xml(dz, **k))


def set_mocap(m, d, key, dz=0.0):
    kid = CUR.key(key).id
    mp = CUR.key_mpos[kid].reshape(-1, 3).copy()
    mp[:, 2] -= dz
    d.mocap_pos[:] = mp
    d.mocap_quat[:] = CUR.key_mquat[kid].reshape(-1, 4)


def subtree_geoms(m, root):
    rid = m.body(root).id
    out = []
    for g in range(m.ngeom):
        b = m.geom_bodyid[g]
        while b not in (0, rid):
            b = m.body_parentid[b]
        if b == rid:
            out.append(g)
    return out


def judge(m, d, q, key, dz=0.0, keep=0.0):
    d.qpos[:] = q
    set_mocap(m, d, key, dz)
    mujoco.mj_forward(m, d)
    moving = subtree_geoms(m, "arm_turret")
    up, back = np.array([0, 0, 1.0]), np.array([0, 1.0, 0])
    desk = (min(-A.geom_extent(m, d, g, -up) for g in moving) - (0.72 + dz)) * 1000
    # B(A.clearances)와 같은 규칙: 제자리에서만 도는 베이스 부품(턴테이블·어깨 허브)은 경로 벽 판정에서 빼고 따로 적는다
    inplace = {m.geom(n).id for n in ("turret_geom", "shoulder_hub")}
    maxy = max(A.geom_extent(m, d, g, back) for g in moving if g not in inplace)
    wall = (A.WALL_Y - maxy) * 1000
    base_wall = (A.WALL_Y - max(A.geom_extent(m, d, g, back) for g in inplace)) * 1000
    mon = [g for g in range(m.ngeom) if m.geom_bodyid[g] in (m.body("monitor_mount").id, m.body("webcam_unit").id)]
    ft = np.zeros(6)
    sc, pair = 1e9, ""
    for a in LINKS + FOREARM:
        for b in mon:
            if a in FOREARM and m.geom(b).name == "vesa_plate":
                continue  # 손목이 VESA 판에 붙어 있다
            r = mujoco.mj_geomDistance(m, d, m.geom(a).id, b, 0.3, ft)
            if r < sc:
                sc, pair = r, f"{a}–{m.geom(b).name}"
    sc *= 1000
    info = dict(wall=wall, base_wall=base_wall, desk=desk, self=sc, pair=pair, protr=(maxy - DESK_BACK) * 1000)
    lo, hi = m.jnt_range[:, 0], m.jnt_range[:, 1]
    over = np.maximum(lo - q, q - hi)
    if over.max() > 1e-9:
        return -998.0, dict(info, why=f"{m.joint(int(np.argmax(over))).name} 한도 {math.degrees(over.max()):+.0f}°")
    if d.ncon:
        c = d.contact[0]
        return -999.0, dict(info, why=f"접촉 {m.geom(c.geom1).name}–{m.geom(c.geom2).name}")
    terms = {f"벽 {wall:.0f} mm(기준 80)": wall - 80 - keep, f"책상 {desk:.0f} mm(기준 50)": desk - 50 - keep,
             f"자기 {sc:.1f} mm(기준 5, {pair})": sc - 5 - keep}
    why = min(terms, key=terms.get)
    return terms[why], dict(info, why=why)


def ik(m, p_t, R_t, q0, dz=0.0, iters=300):
    d = mujoco.MjData(m)
    q = q0.copy()
    sid = m.site("monitor_center").id
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    lo, hi = m.jnt_range[:, 0], m.jnt_range[:, 1]
    p_t = p_t - np.array([0, 0, dz])
    for _ in range(iters):
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        e = np.concatenate([p_t - d.site_xpos[sid], A.rot_err(R_t, d.site_xmat[sid].reshape(3, 3))])
        if np.linalg.norm(e[:3]) < 2e-4 and np.linalg.norm(e[3:]) < 2e-3:
            return q, True
        mujoco.mj_jacSite(m, d, jp, jr, sid)
        J = np.vstack([jp, jr])
        q = q + J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
        q = np.clip(q, lo, hi)
    return q, False


OLD_KEYS = None


def seeds(m, rng, n=300):
    global OLD_KEYS
    if OLD_KEYS is None:
        OLD_KEYS = [m.key_qpos[i].copy() for i in range(m.nkey)]
    lo, hi = m.jnt_range[:, 0], m.jnt_range[:, 1]
    return OLD_KEYS + [rng.uniform(lo, hi) for _ in range(n)]


def solve(m, key, p, R, dz=0.0, keep=0.0, q_near=None, rng=None):
    d = mujoco.MjData(m)
    starts = [q_near] if q_near is not None else seeds(m, rng)
    out = []
    for q0 in starts:
        q, ok = ik(m, p, R, q0, dz)
        if ok:
            mg, info = judge(m, d, q, key, dz, keep)
            out.append((mg, info, q))
    if not out:
        return None
    return max(out, key=lambda o: o[0])


def rec(o, **k):
    return dict(margin=o[0], q=o[2].tolist(), **o[1], **k)


def torque_vertical(m, q, key):
    d = mujoco.MjData(m)
    d.qpos[:] = q
    set_mocap(m, d, key)
    mujoco.mj_forward(m, d)
    return float(abs(d.qfrc_bias[1])), float(abs(d.qfrc_bias[2]))  # 어깨 피치, 팔꿈치 피치


def torque_b(q, key):
    pb = P.CANDS["후보 B"]
    m = D.model(pb["La"], pb["Lp"], pb["c"], bx=pb["bx"])
    d = mujoco.MjData(m)
    D.set_pose(m, d, np.array(q), key)
    return float(abs((A.JC.T @ d.qfrc_bias)[2]))


def main():
    rng = np.random.default_rng(0)
    m = vmodel()
    T = D.T
    V = {}
    for key in ("seated", "reclined", "portrait"):
        o = solve(m, key, *T(key), rng=rng)
        V[key] = rec(o) if o else dict(margin=-997.0, why="역기구학 해 없음")
    # 서기: 모션데스크 없이 먼저
    o = solve(m, "standing", *T("standing"), rng=rng)
    if o is not None and o[0] >= 0:
        V["standing"] = rec(o, rise_mm=0.0, dz=0.0)
    else:
        V["standing_no_desk"] = rec(o) if o else dict(margin=-997.0, why="역기구학 해 없음(팔 길이 밖)")
        for i in range(1, 41):
            dz = 0.010 * i
            mz = vmodel(dz)
            o2 = solve(mz, "standing", *T("standing"), dz=dz, rng=rng)
            if o2 is not None and o2[0] >= 0:
                V["standing"] = rec(o2, rise_mm=dz * 1000, dz=dz)
                break
    # 숙이기
    ps, Rs = T("seated")
    pl, Rl = T("lean_forward")
    qn = np.array(V["seated"]["q"])
    hold, s, nxt = None, 0.0, None
    while s <= 1.0 + 1e-9:
        pp, R = D.slerp(ps, Rs, pl, Rl, s)
        o = solve(m, "lean_forward", pp, R, keep=3.0, q_near=qn)
        if o is None or o[0] < 0:
            nxt = o
            break
        hold, qn = (s, o), o[2]
        s += 0.01
    if hold:
        d = mujoco.MjData(m)
        d.qpos[:] = hold[1][2]
        set_mocap(m, d, "lean_forward")
        mujoco.mj_forward(m, d)
        eye = float(np.linalg.norm(d.site_xpos[m.site("eye_center").id] - d.site_xpos[m.site("monitor_center").id])) * 1000
        V["lean_forward"] = rec(hold[1], frac=hold[0], eye_mm=eye,
                                stop_why="목표 도달" if hold[0] >= 1 - 1e-9 else ("해 없음" if nxt is None else nxt[1]["why"]))
    if not hold:  # 참고: 앉기부터 기준을 못 지키면, 앉기 여유보다 나빠지기 전까지 따라간 자리(정식 판정 아님)
        base_m = V["seated"]["margin"]
        qn, s, ref = np.array(V["seated"]["q"]), 0.0, None
        while s <= 1.0 + 1e-9:
            pp, R = D.slerp(ps, Rs, pl, Rl, s)
            o = solve(m, "lean_forward", pp, R, keep=0.0, q_near=qn)
            if o is None or o[0] < base_m - 0.5:
                nxt = o
                break
            ref, qn = (s, o), o[2]
            s += 0.01
        if ref:
            d = mujoco.MjData(m)
            d.qpos[:] = ref[1][2]
            set_mocap(m, d, "lean_forward")
            mujoco.mj_forward(m, d)
            eye = float(np.linalg.norm(d.site_xpos[m.site("eye_center").id] - d.site_xpos[m.site("monitor_center").id])) * 1000
            V["lean_forward"] = rec(ref[1], frac=ref[0], eye_mm=eye, ref_only=True,
                                    stop_why="목표 도달" if ref[0] >= 1 - 1e-9 else ("해 없음" if nxt is None else nxt[1]["why"]))
    # 세로 피벗
    pp = ps.copy()
    pp[2] = A.PIVOT_CENTER_Z + 0.006
    _, Rp = T("portrait")
    ang = 1.0 if np.abs(A.roll_about_normal(Rs, math.pi / 2) - Rp).max() < np.abs(A.roll_about_normal(Rs, -math.pi / 2) - Rp).max() else -1.0
    o0 = solve(m, "portrait", pp, Rs, rng=rng)
    qn, worst = (o0[2] if o0 else None), (1e9, "")
    for k in range(19):
        o = solve(m, "portrait", pp, A.roll_about_normal(Rs, ang * math.radians(5 * k)), q_near=qn) if qn is not None else None
        if o is None:
            worst = (-997.0, f"{5 * k}°에서 해 없음")
            break
        qn = o[2]
        if o[0] < worst[0]:
            worst = (o[0], f"{5 * k}° {o[1]['why']}")
    V["pivot"] = dict(margin=worst[0], why=worst[1])
    for key in ("seated", "reclined", "standing", "portrait", "lean_forward"):
        if V.get(key, {}).get("q"):
            mz = vmodel(V[key].get("dz", 0.0))
            V[key]["tau_shoulder"], V[key]["tau_elbow"] = torque_vertical(mz, np.array(V[key]["q"]), key)
    # B (candidates.json, 같은 기준)
    B = json.load(open(HERE.parent / "candidates.json", encoding="utf-8"))["후보 B"]["poses"]
    for key, v in B.items():
        if v and v.get("q"):
            v["tau_j3"] = torque_b(v["q"], key)
            v["protr"] = 80.0 - v["wall"]
    json.dump(dict(vertical=V, B=B), open(HERE / "vertical_vs_b.json", "w"), ensure_ascii=False, indent=1, default=float)
    for name, R_ in (("수직 다관절", V), ("후보 B", B)):
        print("==", name)
        for k, v in R_.items():
            print(f"  {k:16s} 여유 {v.get('margin', float('nan')):7.1f} 벽 {v.get('wall', float('nan')):6.0f} 뒤 돌출 {v.get('protr', float('nan')):5.0f} "
                  f"{v.get('why', '')} {('상승 ' + str(v['rise_mm'])) if 'rise_mm' in v else ''} {('숙이기 %.0f%% 눈 %.0f %s' % (v['frac'] * 100, v['eye_mm'], v['stop_why'])) if 'frac' in v else ''} "
                  f"{('어깨 %.1f N·m' % v['tau_shoulder']) if 'tau_shoulder' in v else ''}{('J3 %.1f N·m' % v['tau_j3']) if 'tau_j3' in v else ''}")


if __name__ == "__main__":
    main()
