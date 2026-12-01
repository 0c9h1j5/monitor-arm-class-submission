"""수직 다관절 6축(CyboPal형) 다듬기: 치수 탐색(보기용, 확정 장면 그대로).

바탕: ../vertical_vs_b/vertical_ba82bc0.xml(예전 장면). 바꾸는 치수:
  L1(아래 링크) · L2(위 링크) · hs(어깨 높이 = 책상 위 턴테이블 축 높이) · ox(팔꿈치 옆 오프셋: 위 링크를 어깨 링크 옆으로)
  · w(손목 오프셋: 손목 3축 중심 → VESA 판 거리, 손목 줄기로 잇는다).
같은 조건: 클램프 x −250 mm · 책상 뒤 끝(y 0.32), 같은 화면 목표·사람(지금 장면 키프레임), 모니터 6 kg.
판정(지난 비교와 같음): 벽 있음 = 벽 80 mm · 책상 50 · 자기 5 · 접촉 0 · 관절 한도(제자리 회전 베이스 부품은 벽 판정 밖),
  벽 없음 = 벽 대신 뒤 돌출(책상 뒤 끝 y 0.35 밖으로 나간 mm, 베이스 포함)만 재고 나머지 같음.
자세: 앉기 · 기대기 · 세로 · 서기(모션데스크 없이, 안 되면 20 mm씩 최소 상승) · 숙이기(앉기 → 목표 1 %씩, 추종 몫 3 mm, 거북목 경고 정지)
  · 피벗(앉기 화면을 1.26 m로 올려 0 → 90°, 5°마다 연속 해) · 앉기 → 기대기 이동(40등분, 연속 해).
토크: 모니터 6 kg 정지 중력 토크(어깨·팔꿈치). 어깨 스프링: 영길이 스프링 τs = a·sin q2 + b·cos q2를 모든 자세·경로 점에 최소제곱으로 맞춘 뒤 남는 최대.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import design_v19 as D  # noqa: E402

A = D.A
OLD = (HERE.parent / "vertical_vs_b" / "vertical_ba82bc0.xml").read_text(encoding="utf-8")
CUR = A.load_model()
BX = -0.25
DESK_BACK = 0.35
LINKS = ("upper_link", "elbow_hub", "forearm_link", "wrist_yaw_hub", "wrist_stem")
INPLACE = ("turret_geom", "shoulder_hub")
IGNORE_NOWALL = ("wall_geom", "cable_rod_geom")
BASE_P = dict(L1=0.40, L2=0.36, hs=0.10, ox=0.0, w=0.0, v=0.0, wrist_deg=180)


def rep(s, a, b):
    assert s.count(a) == 1, a
    return s.replace(a, b)


def xml(p, W=1600, H=1000, wall=True):
    L1, L2, hs, ox, w = (p[k] for k in ("L1", "L2", "hs", "ox", "w"))
    v = p.get("v", 0.0)  # 손목이 화면 중심보다 v 위를 잡는다(CyboPal 사진처럼 중심 위쪽 뒤)
    fwd = p.get("fwd", 0.0)  # 클램프를 책상 뒤 끝에서 사용자 쪽으로 fwd m(0이면 뒤 끝 C 클램프)
    s = rep(OLD, '<body name="arm_base" pos="0.38 0.32 0.72">', f'<body name="arm_base" pos="{BX} {0.32 - fwd:.4f} 0.72">')
    s = rep(s, 'size="0.305 0.015 0.18"\n                        mass="4.5"', 'size="0.305 0.015 0.18"\n                        mass="5.7"')
    s = rep(s, 'offwidth="1600" offheight="1000"', f'offwidth="{W}" offheight="{H}"')
    col = max(hs - 0.06, 0.02)  # 고정 기둥(턴테이블 아래) 반높이 계산용
    s = rep(s, 'name="base_pedestal" type="cylinder" pos="0 0 0.045" size="0.048 0.03"',
            f'name="base_pedestal" type="cylinder" pos="0 0 {0.015 + col / 2:.4f}" size="0.048 {col / 2:.4f}"')
    s = rep(s, '<body name="arm_turret" pos="0 0 0.10"', f'<body name="arm_turret" pos="0 0 {hs:.4f}"')
    s = rep(s, 'name="upper_link" type="capsule" fromto="0 0 0.03 0 0 0.37"', f'name="upper_link" type="capsule" fromto="0 0 0.03 0 0 {L1 - 0.03:.4f}"')
    s = rep(s, '<body name="arm_forearm" pos="0 0 0.40"', f'<body name="arm_forearm" pos="{ox:.4f} 0 {L1:.4f}"')
    s = rep(s, 'name="forearm_link" type="capsule" fromto="0 0 0.03 0 0 0.33"', f'name="forearm_link" type="capsule" fromto="0 0 0.03 0 0 {L2 - 0.03:.4f}"')
    s = rep(s, '<body name="wrist_yaw_body" pos="0 0 0.36"', f'<body name="wrist_yaw_body" pos="0 0 {L2:.4f}"')
    # 손목 오프셋: 손목 3축 중심에서 VESA 판까지 줄기(지름 36 mm)
    s = rep(s, '<body name="monitor_mount" pos="0 0 0" gravcomp="1">',
            f'<geom name="wrist_stem" type="capsule" fromto="0 -0.012 0 0 {-max(w, 0.013):.4f} 0" size="0.018" contype="0" conaffinity="0" mass="0.15" material="mat_arm"/>\n'
            f'                <body name="monitor_mount" pos="0 {-w:.4f} {-v:.4f}" gravcomp="1">')
    # 손목 3축 범위 ±210°(케이블 여유 둔 손목, v1.9 다듬기). 예전 장면은 ±180°라 앉기 해가 끝에 붙으면 숙이기·이동이 막혔다
    if p.get("wrist_deg", 210) != 180:
        r = math.radians(p.get("wrist_deg", 210))
        for jn in ("wrist_yaw", "wrist_pitch", "wrist_roll"):
            a_ = f'name="{jn}" type="hinge"'
            i = s.index(a_)
            k = s.index('range="-3.1416 3.1416"', i)
            s = s[:k] + f'range="{-r:.4f} {r:.4f}"' + s[k + len('range="-3.1416 3.1416"'):]
    if "sh_deg" in p:  # 어깨 피치 범위(기본 예전 ±86°)
        r = math.radians(p["sh_deg"])
        s = rep(s, 'name="shoulder_pitch" type="hinge" axis="1 0 0" range="-1.50 1.50"',
                f'name="shoulder_pitch" type="hinge" axis="1 0 0" range="{-r:.4f} {r:.4f}"')
    if not wall:
        s = rep(s, '<body name="wall" pos="0 0.44 1.0">', '<body name="wall" pos="0 9.0 1.0">')
        s = rep(s, '<body name="cable_rod" pos="0.316 0.408 0">', '<body name="cable_rod" pos="0.316 9.0 0">')
    return s


class Arm:
    def __init__(self, p):
        self.p = p
        self.m = mujoco.MjModel.from_xml_string(xml(p))
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.sid = m.site("monitor_center").id
        rid = m.body("arm_turret").id
        self.moving = [g for g in range(m.ngeom) if self._under(m.geom_bodyid[g], rid)]
        self.inplace = {m.geom(n).id for n in INPLACE}
        mb = {m.body("monitor_mount").id, m.body("webcam_unit").id}
        self.mon = [g for g in range(m.ngeom) if m.geom_bodyid[g] in mb and m.geom(g).name != "vesa_plate"]
        self.links = [m.geom(n).id for n in LINKS]
        self.ign = {m.geom(n).id for n in IGNORE_NOWALL}
        self.lo, self.hi = m.jnt_range[:, 0], m.jnt_range[:, 1]
        self.keys = [m.key_qpos[i].copy() for i in range(m.nkey)]
        self.jp, self.jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))

    def _under(self, b, rid):
        while b not in (0, rid):
            b = self.m.body_parentid[b]
        return b == rid

    # ---------------------------------------------------------------- 역기구학
    def ik(self, p_t, R_t, q0, iters=120):
        m, d = self.m, self.d
        q = q0.copy()
        for _ in range(iters):
            d.qpos[:] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            e = np.concatenate([p_t - d.site_xpos[self.sid], A.rot_err(R_t, d.site_xmat[self.sid].reshape(3, 3))])
            if np.linalg.norm(e[:3]) < 3e-4 and np.linalg.norm(e[3:]) < 3e-3:
                return q, True
            mujoco.mj_jacSite(m, d, self.jp, self.jr, self.sid)
            J = np.vstack([self.jp, self.jr])
            q = np.clip(q + J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e), self.lo, self.hi)
        return q, False

    def seeds(self, rng, n):
        return self.keys + [rng.uniform(self.lo, self.hi) for _ in range(n)]

    # ---------------------------------------------------------------- 판정
    def judge(self, q, key, dz=0.0, keep=0.0):
        """벽 있음·없음 두 판정을 한 번에. (여유_벽, 여유_무벽, 정보)"""
        m, d = self.m, self.d
        d.qpos[:] = q
        kid = CUR.key(key).id
        mp = CUR.key_mpos[kid].reshape(-1, 3).copy()
        mp[:, 2] -= dz
        d.mocap_pos[:] = mp
        d.mocap_quat[:] = CUR.key_mquat[kid].reshape(-1, 4)
        mujoco.mj_forward(m, d)
        up, back = np.array([0, 0, 1.0]), np.array([0, 1.0, 0])
        desk = (min(-A.geom_extent(m, d, g, -up) for g in self.moving) - 0.72) * 1000
        ys = {g: A.geom_extent(m, d, g, back) for g in self.moving}
        gw = max((g for g in ys if g not in self.inplace), key=ys.get)
        wall = (A.WALL_Y - ys[gw]) * 1000
        gp = max(ys, key=ys.get)
        protr = (ys[gp] - DESK_BACK) * 1000
        ft = np.zeros(6)
        sc, pair = 1e9, ""
        for a in self.links:
            for b in self.mon:
                if m.geom(a).name == "wrist_stem" or (m.geom(a).name == "wrist_yaw_hub" and self.p["w"] < 0.03):
                    continue  # 줄기(와 w < 30 mm면 손목 허브)는 VESA 판에 붙어 있다
                r = mujoco.mj_geomDistance(m, d, a, b, 0.3, ft)
                if r < sc:
                    sc, pair = r, f"{m.geom(a).name}–{m.geom(b).name}"
        sc *= 1000
        info = dict(wall=wall, wall_geom=m.geom(gw).name, protr=protr, protr_geom=m.geom(gp).name, desk=desk, self=sc, pair=pair)
        over = np.maximum(self.lo - q, q - self.hi)
        if over.max() > 1e-9:
            why = f"{m.joint(int(np.argmax(over))).name} 한도 {math.degrees(over.max()):+.0f}°"
            return -998.0, -998.0, dict(info, why_w=why, why_n=why)
        cw = [c for c in d.contact[:d.ncon]]
        cn = [c for c in cw if c.geom1 not in self.ign and c.geom2 not in self.ign]
        tn = {f"책상 {desk:.0f} mm(기준 50)": desk - 50 - keep, f"자기 {sc:.1f} mm(기준 5, {pair})": sc - 5 - keep}
        tw = dict(tn, **{f"벽 {wall:.0f} mm(기준 80, {m.geom(gw).name})": wall - 80 - keep})
        if cw:
            c = cw[0]
            mw, ww = -999.0, f"접촉 {m.geom(c.geom1).name}–{m.geom(c.geom2).name}"
        else:
            ww = min(tw, key=tw.get)
            mw = tw[ww]
        if cn:
            c = cn[0]
            mn, wn = -999.0, f"접촉 {m.geom(c.geom1).name}–{m.geom(c.geom2).name}"
        else:
            wn = min(tn, key=tn.get)
            mn = tn[wn]
        return mw, mn, dict(info, why_w=ww, why_n=wn)

    def solutions(self, key, p, R, dz=0.0, rng=None, n=40):
        out = []
        for q0 in self.seeds(rng, n):
            q, ok = self.ik(p - np.array([0, 0, dz]), R, q0)
            if ok:
                out.append((q, *self.judge(q, key, dz)))
        return out

    def torques(self, q, key, dz=0.0):
        self.judge(q, key, dz)
        return float(self.d.qfrc_bias[1]), float(self.d.qfrc_bias[2])


WRIST_ROOM = math.radians(30)


def room(q, lim=math.radians(210)):
    """손목 3축이 한도까지 남은 각(끝에 붙은 해는 이어 움직일 때 막힌다)."""
    return float(np.min(lim - np.abs(np.asarray(q)[3:])))


def pick(sols, wall):
    """통과하는 해 중 손목 여유 30° 이상인 해를 먼저. 벽 있음: 여유 최대, 벽 없음: 뒤 돌출 최소. 통과 해가 없으면 여유 최대."""
    if not sols:
        return None
    i = 1 if wall else 2
    good = [s for s in sols if s[i] >= 0]
    if good:
        roomy = [s for s in good if room(s[0]) >= WRIST_ROOM] or good
        return max(roomy, key=lambda s: s[i]) if wall else min(roomy, key=lambda s: s[3]["protr"])
    return max(sols, key=lambda s: s[i])


def rec(s, wall, **k):
    q, mw, mn, info = s
    return dict(margin=mw if wall else mn, why=info["why_w" if wall else "why_n"], q=q.tolist(),
                **{x: info[x] for x in ("wall", "protr", "desk", "self", "pair", "wall_geom", "protr_geom")}, **k)


def chain(arm, key, targets, q_start, wall, keep=0.0, stop_at_fail=True):
    """연속 해로 따라가기. (마지막 통과 인덱스, 기록들)"""
    i = 1 if wall else 2
    q, recs = q_start, []
    for j, (p, R) in enumerate(targets):
        q2, ok = arm.ik(p, R, q, iters=200)
        if not ok:  # 가까운 시작점 여러 개로 다시 풀고, 관절이 0.35 rad 넘게 튀지 않는 가장 가까운 해를 쓴다
            rng = np.random.default_rng(j)
            best = None
            for _ in range(24):
                qq, ok2 = arm.ik(p, R, np.clip(q + rng.normal(0, 0.25, 6), arm.lo, arm.hi), iters=200)
                if ok2:
                    jump = float(np.abs(qq - q).max())
                    if best is None or jump < best[1]:
                        best = (qq, jump)
            if best is None or best[1] > 0.35:
                near = [arm.m.joint(k).name for k in range(6) if min(q[k] - arm.lo[k], arm.hi[k] - q[k]) < math.radians(1.5)]
                lim = f"{', '.join(near)} 관절 한도에 닿음" if near else "역기구학 끊김"
                return j - 1, recs, f"{lim}({j / (len(targets) - 1) * 100:.0f}% 지점)"
            q2 = best[0]
        s = (q2, *arm.judge(q2, key, 0.0, keep))
        recs.append(s)
        q = q2
        if s[i] < 0 and stop_at_fail:
            return j - 1, recs, s[3]["why_w" if wall else "why_n"]
    return len(targets) - 1, recs, "끝까지"


def evaluate(p, n_seed=40, full=True):
    rng = np.random.default_rng(0)
    arm = Arm(p)
    T = D.T
    sols = {k: arm.solutions(k, *T(k), rng=rng, n=n_seed) for k in ("seated", "reclined", "portrait", "standing")}
    out = {"params": p}
    for wall in (True, False):
        tag = "wall" if wall else "nowall"
        r = {}
        for k in ("seated", "reclined", "portrait"):
            s = pick(sols[k], wall)
            r[k] = rec(s, wall) if s else dict(margin=-997.0, why="역기구학 해 없음")
        s = pick(sols["standing"], wall)
        if s is not None and (s[1] if wall else s[2]) >= 0:
            r["standing"] = rec(s, wall, rise_mm=0.0, dz=0.0)
        else:
            r["standing_no_desk"] = rec(s, wall) if s else dict(margin=-997.0, why="역기구학 해 없음")
            r["standing"] = dict(margin=-997.0, why="모션데스크 0~400 mm 해 없음")
            if full:
                for i in range(1, 21):
                    dz = 0.02 * i
                    ss = arm.solutions("standing", *T("standing"), dz=dz, rng=rng, n=20)
                    s2 = pick(ss, wall)
                    if s2 is not None and (s2[1] if wall else s2[2]) >= 0:
                        r["standing"] = rec(s2, wall, rise_mm=dz * 1000, dz=dz)
                        break
        if full and r["seated"]["margin"] >= 0:
            # 앉기 시작 자세 고르기: 통과하는 서로 다른 해(관절 0.2 rad 넘게 다른 것) 최대 6개로 앉기 → 기대기 이동과 숙이기를 해 보고
            # 이동이 끝까지 되는 해, 그다음 숙이기를 많이 따라가는 해를 쓴다(제어기가 앉기 자세를 고를 수 있으므로).
            ii = 1 if wall else 2
            cands = []
            for s_ in sorted([s_ for s_ in sols["seated"] if s_[ii] >= 0], key=lambda s_: -s_[ii]):
                if all(np.abs(s_[0] - c[0]).max() > 0.2 for c in cands):
                    cands.append(s_)
                if len(cands) >= 12:
                    break
            ps0, Rs0 = T("seated")
            pr0, Rr0 = T("reclined")
            pl0, Rl0 = T("lean_forward")
            best_c, best_sc, tried = None, None, []
            for c in cands:
                jp, _, _ = chain(arm, "reclined", [D.slerp(ps0, Rs0, pr0, Rr0, k / 40) for k in range(41)], c[0], wall)
                jl, _, _ = chain(arm, "lean_forward", [D.slerp(ps0, Rs0, pl0, Rl0, k / 100) for k in range(101)], c[0], wall, keep=3.0)
                sc_ = (jp == 40, jl)
                tried.append(dict(path_ok=jp == 40, path_upto=jp / 40, lean_frac=max(jl, 0) / 100, margin=float(c[ii])))
                if best_sc is None or sc_ > best_sc:
                    best_c, best_sc = c, sc_
            r["seated_branches"] = tried
            if best_c is not None:
                r["seated"] = rec(best_c, wall, n_start_tried=len(cands))
            ps, Rs = T("seated")
            pl, Rl = T("lean_forward")
            tg = [D.slerp(ps, Rs, pl, Rl, j / 100) for j in range(101)]
            j, recs, why = chain(arm, "lean_forward", tg, np.array(r["seated"]["q"]), wall, keep=3.0)
            if j >= 0:
                q = recs[j][0]
                arm.judge(q, "lean_forward")
                eye = float(np.linalg.norm(arm.d.site_xpos[arm.m.site("eye_center").id] - arm.d.site_xpos[arm.sid])) * 1000
                r["lean_forward"] = rec(recs[j], wall, frac=j / 100, eye_mm=eye, stop_why="목표 도달" if j == 100 else why)
            else:
                r["lean_forward"] = dict(margin=-1.0, why=why, frac=0.0)
            # 피벗
            pp = ps.copy()
            pp[2] = A.PIVOT_CENTER_Z + 0.006
            _, Rp = T("portrait")
            ang = 1.0 if np.abs(A.roll_about_normal(Rs, math.pi / 2) - Rp).max() < np.abs(A.roll_about_normal(Rs, -math.pi / 2) - Rp).max() else -1.0
            st = pick(arm.solutions("portrait", pp, Rs, rng=rng, n=n_seed), wall)
            if st is None:
                r["pivot"] = dict(margin=-997.0, why="피벗 높이에서 해 없음")
            else:
                tg = [(pp, A.roll_about_normal(Rs, ang * math.radians(5 * k))) for k in range(19)]
                j, recs, why = chain(arm, "portrait", tg, st[0], wall, stop_at_fail=False)
                i = 1 if wall else 2
                worst = min(recs, key=lambda s: s[i]) if recs else None
                r["pivot"] = dict(margin=(worst[i] if j == 18 else -997.0) if worst else -997.0,
                                  why=(worst[3]["why_w" if wall else "why_n"] if j == 18 else why) if worst else why,
                                  protr=max(s[3]["protr"] for s in recs) if recs else None,
                                  wall=min(s[3]["wall"] for s in recs) if recs else None,
                                  at_deg=5 * min(range(len(recs)), key=lambda k: recs[k][i]) if worst else None, q_path=[s[0].tolist() for s in recs])
            # 앉기 → 기대기
            pr, Rr = T("reclined")
            tg = [D.slerp(ps, Rs, pr, Rr, k / 40) for k in range(41)]
            j, recs, why = chain(arm, "reclined", tg, np.array(r["seated"]["q"]), wall, stop_at_fail=False)
            i = 1 if wall else 2
            worst = min(recs, key=lambda s: s[i]) if recs else None
            r["path_sr"] = dict(margin=(worst[i] if j == 40 else -997.0) if worst else -997.0,
                                why=(worst[3]["why_w" if wall else "why_n"] if j == 40 else why) if worst else why,
                                protr=max(s[3]["protr"] for s in recs) if recs else None,
                                wall=min(s[3]["wall"] for s in recs) if recs else None, q_path=[s[0].tolist() for s in recs])
        keys = ("seated", "reclined", "portrait", "standing", "lean_forward", "pivot", "path_sr")
        r["n_fail"] = sum(1 for k in keys if k not in r or r[k]["margin"] < 0)
        r["worst"] = min((r[k]["margin"] for k in keys if k in r), default=-997)
        out[tag] = r
    if full:
        out["video"] = video_motion(arm, rng)
    # 토크(벽 있음 해 기준, 없으면 벽 없음)
    tq = []
    for tag in ("wall", "nowall"):
        rr = out[tag]
        for k in ("seated", "reclined", "portrait", "standing", "lean_forward"):
            if rr.get(k, {}).get("q"):
                q = np.array(rr[k]["q"])
                tq.append((q, *arm.torques(q, k if k != "lean_forward" else "lean_forward", rr[k].get("dz", 0.0))))
        for k in ("path_sr", "pivot"):
            for q in (rr.get(k, {}).get("q_path") or [])[::4]:
                q = np.array(q)
                tq.append((q, *arm.torques(q, "reclined" if k == "path_sr" else "portrait")))
    if tq:
        q2 = np.array([t[0][1] for t in tq])
        ts = np.array([t[1] for t in tq])
        te = np.array([t[2] for t in tq])
        X = np.stack([np.sin(q2), np.cos(q2)], 1)
        coef, *_ = np.linalg.lstsq(X, ts, rcond=None)
        res = ts - X @ coef
        out["torque"] = dict(shoulder_max=float(np.abs(ts).max()), elbow_max=float(np.abs(te).max()),
                             shoulder_spring_residual_max=float(np.abs(res).max()), spring_coef=coef.tolist(), n=len(tq))
    return out


def look_at_R(center, eye):
    """화면 앞(로컬 −y)이 eye를 보도록, 화면 가로(로컬 x)는 수평인 자세."""
    n = (eye - center) / np.linalg.norm(eye - center)
    y = -n
    x = np.cross(y, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    if x[0] < 0:
        x = -x
    z = np.cross(x, y)
    return np.stack([x, y, z], 1)


# 참고 영상(CyboPal류 6.8초)을 우리 사람·책상 기준으로 옮긴 두 키프레임(추정):
#  대기 = 앉기 화면 위치(2 cm 위)에서 화면을 세움(기울기 0), 다가옴 = 사용자 쪽으로 0.30 m · 눈높이 +0.03 m, 화면이 눈을 봄(아래로 숙임)
EYE_SEATED = np.array([0.0, -0.486, 1.20])  # 앉기 키프레임 eye_center 사이트


def video_targets():
    ps, _ = D.T("seated")
    stand_c = np.array([ps[0], ps[1], ps[2] + 0.02])
    stand_R = np.eye(3)
    appr_c = np.array([0.0, ps[1] - 0.30, EYE_SEATED[2] + 0.03])
    appr_R = look_at_R(appr_c, EYE_SEATED)
    return (stand_c, stand_R), (appr_c, appr_R)


def video_motion(arm, rng):
    """대기 → 다가옴 → 복귀를 40등분 연속 해로. 벽 있음·없음 둘 다."""
    (sc, sR), (ac, aR) = video_targets()
    sols = arm.solutions("seated", sc, sR, rng=rng, n=40)
    res = {}
    for wall in (True, False):
        st = pick(sols, wall)
        if st is None:
            res["wall" if wall else "nowall"] = dict(margin=-997.0, why="대기 자세 해 없음")
            continue
        go = [D.slerp(sc, sR, ac, aR, k / 40) for k in range(41)]
        path = go + go[::-1][1:]
        i = 1 if wall else 2
        # 대기 자세도 통과하는 서로 다른 해 최대 6개를 해 보고 왕복이 가장 잘 되는 해를 쓴다
        cands = []
        for s_ in sorted([s_ for s_ in sols if s_[i] >= 0], key=lambda s_: -s_[i]) or [st]:
            if all(np.abs(s_[0] - c[0]).max() > 0.2 for c in cands):
                cands.append(s_)
            if len(cands) >= 6:
                break
        best = None
        for c in cands:
            j, recs, why = chain(arm, "seated", path, c[0], wall, stop_at_fail=False)
            wm = min((s_[i] for s_ in recs), default=-997)
            sc_ = (j == len(path) - 1, wm if j == len(path) - 1 else j)
            if best is None or sc_ > best[0]:
                best = (sc_, j, recs, why)
        _, j, recs, why = best
        worst = min(recs, key=lambda s: s[i]) if recs else None
        done = j == len(path) - 1
        res["wall" if wall else "nowall"] = dict(
            margin=(worst[i] if done else -997.0) if worst else -997.0,
            why=(worst[3]["why_w" if wall else "why_n"] if done else why) if worst else why,
            protr=max(s[3]["protr"] for s in recs) if recs else None, wall=min(s[3]["wall"] for s in recs) if recs else None,
            q_path=[s[0].tolist() for s in recs])
    res["targets"] = dict(standby=[sc.tolist(), sR.tolist()], approach=[ac.tolist(), aR.tolist()],
                          eye_dist_mm=float(np.linalg.norm(ac - EYE_SEATED) * 1000))
    return res


def summary(o):
    def s(tag):
        r = o[tag]
        f = [k for k in ("seated", "reclined", "portrait", "standing", "lean_forward", "pivot", "path_sr") if k not in r or r[k]["margin"] < 0]
        return f"{tag}: 실패 {len(f)} {f}"
    p = o["params"]
    vid = o.get("video")
    vs = "" if not vid else f" | 영상 동작 벽 {'통과' if vid['wall']['margin'] >= 0 else '실패'} 무벽 {'통과' if vid['nowall']['margin'] >= 0 else '실패'}"
    return (f"L1 {p['L1']:.2f} L2 {p['L2']:.2f} hs {p['hs']:.2f} ox {p['ox']:.2f} w {p['w']:.2f} v {p.get('v', 0):.2f} | "
            + s("wall") + " | " + s("nowall") + vs)


if __name__ == "__main__":
    import time
    t = time.time()
    o = evaluate(BASE_P)
    print(summary(o), f"{time.time() - t:.1f}s")
    for tag in ("wall", "nowall"):
        for k, v in o[tag].items():
            if isinstance(v, dict):
                print(tag, k, round(v.get("margin", 0), 1), v.get("why"), v.get("rise_mm", ""), v.get("frac", ""))
    print(o.get("torque"))
