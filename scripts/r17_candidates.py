"""v2.5 R-17(서기에서 모니터 하단 모서리 감시) 후보 비교. 모니터 몸체·모니터 아래 센서 바는 쓰지 않는다.

표본: 5 키프레임 + 서기 → 앉기(화면 직선) + 서기 → 기대 눕기(관절 직선) 경로 각 41점(사람은 도착 자세).
판정(표본마다):
  - 카메라: 하단 모서리 5점 중 3점 이상 보임 + 그 아래 책상·물품 3점 이상 보임(armlib.clamp_visibility, R-17 기준)
  - ToF: 원뿔(반각 13.5°)이 하단 모서리 밑 책상 띠(패널 폭 × 뒷면 ~ 화면 앞 50 mm, 책상 + 30 mm)의 50 % 이상을
    가리지 않고 덮으면 '하단 모서리 감시'로 친다(아래 영역은 카메라가 봐야 함)
후보:
  A 베이스 카메라만(추가 부품 0, v2.3 VESA 판 아래 ToF는 VESA 가운데 모니터에서 패널에 막혀 뺌)
  B A + VESA 판 아래 ToF 3개를 실제 치수에 맞춰 다시 각도(앞 0°·옆 ±15°): 판 아래 끝이 모니터 아래 끝 위 134 mm라 패널 뒤 아래만 봄
  C A + 앞팔 끝(J4 하우징 아래) ToF 1개, 서기 키프레임에서 하단 모서리 띠 가운데를 보게 고정
  D A + 베이스 두 번째 카메라(L자 받침 앞 오른쪽 끝, 서기 하단 모서리 가운데를 봄)
실행: uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/r17_candidates.py
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

import armlib as A
import sim_safety as S

HALF = math.radians(13.5)


def look_xyaxes(f):
    f = np.asarray(f, float) / np.linalg.norm(f)
    x = np.cross(f, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(x, f)
    return " ".join(f"{v:.4f}" for v in (*x, *y))


def strip_points(m, d):
    pan = m.geom("monitor_panel").id
    Rp, pp = d.geom_xmat[pan].reshape(3, 3), d.geom_xpos[pan]
    hx, hy, hz = m.geom_size[pan]
    pts = []
    for u in np.linspace(-hx * 0.95, hx * 0.95, 15):
        for w in np.linspace(-hy - 0.05, hy, 5):
            P = pp + Rp @ np.array([u, w, 0.0])
            P[2] = A.DESK_Z + 0.030
            pts.append(P)
    return pts


def tof_cover(m, d, sites):
    pan = m.geom("monitor_panel").id
    pp, Rp = d.geom_xpos[pan], d.geom_xmat[pan]
    arm = A.arm_body_ids(m)
    pts = strip_points(m, d)
    hit = 0
    gid = np.array([-1], dtype=np.int32)
    for P in pts:
        for s in sites:
            sid = m.site(s).id
            s0 = d.site_xpos[sid]
            ax = d.site_xmat[sid].reshape(3, 3)[:, 2]
            r = P - s0
            L = np.linalg.norm(r)
            r = r / L
            if L > 1.3 or math.acos(np.clip(r @ ax, -1, 1)) > HALF:
                continue
            dist = mujoco.mju_rayGeom(pp, Rp, m.geom_size[pan], s0, r, mujoco.mjtGeom.mjGEOM_BOX)
            if 0 <= dist < L:
                continue
            # 다른 물체(사람·책상 물품·팔)에 막히는지
            rr = mujoco.mj_ray(m, d, s0, r, None, 1, m.site_bodyid[sid], gid)
            if 0 <= rr < L - 0.01 and m.geom_bodyid[gid[0]] not in arm:
                continue
            hit += 1
            break
    return hit / len(pts)


def model_for(cand, base_xml, q_stand=None, info=None):
    s = base_xml
    if cand == "B":
        import re
        for nm, ps in (("l", -15), ("c", 0), ("r", 15)):
            v = np.array([math.tan(math.radians(ps)), 0.0, -1.0])
            v /= np.linalg.norm(v)
            s = re.sub(rf'(<site name="tof_vesa_bot_{nm}"[^>]*zaxis=")[^"]*(")', rf"\g<1>{v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\g<2>", s)
    if cand == "C":
        s = s.replace('<geom name="j4_housing"', f'<site name="tof_forearm" pos="0 0 -0.080" zaxis="{info}" size="0.007" rgba="0.95 0.20 0.70 1"/>\n              <geom name="j4_housing"', 1)
    if cand == "D":
        s = s.replace('<body name="clamp_cam_unit"', f'<body name="clamp_cam2_unit" pos="0.0600 -0.0950 0.0150" xyaxes="{info}">\n        <camera name="clamp_cam2" pos="0 0 0" xyaxes="1 0 0 0 1 0" fovy="75"/>\n      </body>\n      <body name="clamp_cam_unit"', 1)
    return mujoco.MjModel.from_xml_string(s.replace('file="', f'file="{A.SCENE.parent}/'))


def samples(sim):
    m = sim.m
    out = [(k, A.q6(m.key_qpos[m.key(k).id])) for k in ("seated", "lean_forward", "reclined", "standing", "portrait")]
    qt = sim.keyq("standing")
    for nm, tr, user in (("서기→앉기", S.concat([sim.line(qt, *sim.key_pose("seated"), "m", fast=True)]), "seated"),
                         ("서기→기대", S.concat([sim.jline(qt, sim.keyq("reclined"), "m")]), "reclined")):
        for q in tr.Q[::6]:
            out.append((user, q, nm))
    return out


def evaluate(m, cand, sams, tof_sites=()):
    d = mujoco.MjData(m)
    res = {"key": [], "path": []}
    for smp in sams:
        key, q = smp[0], smp[1]
        A.reset_to_key(m, d, key)
        d.qpos[:] = A.q7(q)
        mujoco.mj_forward(m, d)
        v = A.clamp_visibility(m, d)
        bottom, below = v["bottom"], v["below"]
        if cand == "D":
            v2 = A.clamp_visibility(m, d, cam="clamp_cam2")
            bottom, below = max(bottom, v2["bottom"]), max(below, v2["below"])
        ok = bottom >= 3 and below >= 3
        if not ok and tof_sites and below >= 3:
            ok = tof_cover(m, d, tof_sites) >= 0.5
        (res["key"] if len(smp) == 2 else res["path"]).append((key if len(smp) == 2 else smp[2], ok, bottom, below))
    return res


def main():
    sim = S.Sim(False, A.MONITOR_KG)
    base_xml = A.SCENE.read_text(encoding="utf-8")
    sams = samples(sim)
    m0 = sim.m
    d0 = mujoco.MjData(m0)
    A.reset_to_key(m0, d0, "standing")
    pts = strip_points(m0, d0)
    tgt = np.mean(pts, axis=0)
    # C: 서기에서 J4 하우징 아래 -80 mm 점 → 띠 가운데 방향을 j4_wrist 몸체 좌표로
    b4 = m0.body("j4_wrist").id
    R4, p4 = d0.xmat[b4].reshape(3, 3), d0.xpos[b4]
    s_c = p4 + R4 @ np.array([0, 0, -0.080])
    zc = R4.T @ ((tgt - s_c) / np.linalg.norm(tgt - s_c))
    # D: 두 번째 카메라(받침 앞 오른쪽) → 서기 하단 모서리 가운데
    bb = m0.body("arm_base").id
    cam2 = d0.xpos[bb] + d0.xmat[bb].reshape(3, 3) @ np.array([0.06, -0.095, 0.015])
    f = A.monitor_bottom_points(m0, d0).mean(axis=0) - cam2
    print("| 후보 | 추가 부품 | 키프레임 R-17 | 서기→앉기 경로 | 서기→기대 눕기 경로 | 서기 하단/아래 점 |")
    print("|---|---|---|---|---|---|")
    rows = []
    for cand, parts, tof, info in (("A", "없음", (), None), ("B", "ToF 3(VESA 판 아래, 각도만 바꿈)", ("tof_vesa_bot_l", "tof_vesa_bot_c", "tof_vesa_bot_r"), None),
                                   ("C", "ToF 1(J4 하우징 아래)", ("tof_forearm",), f"{zc[0]:.4f} {zc[1]:.4f} {zc[2]:.4f}"),
                                   ("D", "카메라 1(받침 앞 오른쪽)", (), look_xyaxes(f))):
        m = model_for(cand, base_xml, info=info)
        r = evaluate(m, cand, sams, tof)
        kok = sum(o[1] for o in r["key"])
        p1 = [o for o in r["path"] if o[0] == "서기→앉기"]
        p2 = [o for o in r["path"] if o[0] == "서기→기대"]
        st = next(o for o in r["key"] if o[0] == "standing")
        print(f"| {cand} | {parts} | {kok}/5 | {sum(o[1] for o in p1)}/{len(p1)} | {sum(o[1] for o in p2)}/{len(p2)} | {st[2]}/5 · {st[3]}/5 |")
        rows.append((cand, kok, sum(o[1] for o in p1) / len(p1), sum(o[1] for o in p2) / len(p2)))
    print("R-05·R-10은 센서만 바꾸는 후보라 모두 같다(경로·속도 그대로).")


if __name__ == "__main__":
    main()


def tof_report():
    """B·C ToF가 하단 모서리 밑 띠를 얼마나 덮는지(서기, 앉기 낮춤 0.85 m)."""
    sim = S.Sim(False, A.MONITOR_KG)
    base_xml = A.SCENE.read_text(encoding="utf-8")
    m0 = sim.m
    d0 = mujoco.MjData(m0)
    A.reset_to_key(m0, d0, "standing")
    tgt = np.mean(strip_points(m0, d0), axis=0)
    b4 = m0.body("j4_wrist").id
    R4, p4 = d0.xmat[b4].reshape(3, 3), d0.xpos[b4]
    s_c = p4 + R4 @ np.array([0, 0, -0.080])
    zc = R4.T @ ((tgt - s_c) / np.linalg.norm(tgt - s_c))
    q_low, _, _ = S.lowered_seated(sim, 0.85)
    for cand, sites, info in (("B", ("tof_vesa_bot_l", "tof_vesa_bot_c", "tof_vesa_bot_r"), None), ("C", ("tof_forearm",), f"{zc[0]:.4f} {zc[1]:.4f} {zc[2]:.4f}")):
        m = model_for(cand, base_xml, info=info)
        d = mujoco.MjData(m)
        out = []
        for key, q in (("standing", A.q6(m.key_qpos[m.key("standing").id])), ("seated", q_low)):
            A.reset_to_key(m, d, key)
            d.qpos[:] = A.q7(q)
            mujoco.mj_forward(m, d)
            out.append(f"{'서기' if key == 'standing' else '앉기 낮춤 0.85 m'} {tof_cover(m, d, sites) * 100:.0f} %")
        print(f"{cand} ToF 하단 모서리 밑 띠 덮음: " + " · ".join(out))


if __name__ == "__main__":
    tof_report()
