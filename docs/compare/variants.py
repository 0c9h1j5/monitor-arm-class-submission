"""팔 길이 네 가지 안 비교용 장면 생성·역기구학·판정 (docs/compare 전용, 확정 장면 scenes/monitor_arm.xml은 건드리지 않음).

- scene_base.xml: 모션데스크(mocap desk)와 <!-- ARM BEGIN/END --> 표시가 있는 장면. 팔 블록은 arm_block()이 치수로 만든다.
- ik(): 닫힌 해(팔꿈치 두 해). 틸트 축 ↔ J6 축 사이 깊이 b·높이 dz, 머리 옆 오프셋 c 포함.
- judge(): 자세마다 벽(기본 80 mm)·책상 50 mm·자기 여유 5 mm·접촉·관절 한도를 같은 기준으로 본다.
"""
from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import armlib as A  # noqa: E402  (q7, JC, geom_extent, arm_geoms, self_clearance, pose_metrics 등 공통 함수)

BASE_XML = (HERE / "scene_base.xml").read_text(encoding="utf-8")
TARGETS = json.load(open(ROOT / "scenes" / "monitor_targets.json", encoding="utf-8"))["targets"]
POSES = ("seated", "lean_forward", "reclined", "standing", "portrait")
LOW_Z = 0.105
E = 0.049  # J6 축(VESA 뒤) → 화면 중심

# 모듈 하우징 반지름(모듈 + 벽 6 mm): eRob80 → 0.046, eRob70 → 0.040, RMD-X4(Ø55) → 0.031
MOD = {"eRob80": (0.046, 0.040), "eRob70": (0.040, 0.030), "RMD-X4": (0.031, 0.031)}  # (반지름, 반 길이)

DEFAULT = dict(BY=0.30, H3=0.25, LA=0.22, LP=0.22, C=0.0, B=0.06, DZ=0.09, J5X=-0.10, J4C=0.0,
               J2="eRob80", J3="eRob80", J4="eRob70", J5="eRob80", J6="eRob70", J3_AT_ELBOW=False)


def arm_block(p: dict) -> str:
    BY, H3, LA, LP, C, B, DZ, J5X, J4C = (p[k] for k in ("BY", "H3", "LA", "LP", "C", "B", "DZ", "J5X", "J4C"))
    r2 = MOD[p["J2"]][0]
    r3, h3l = MOD[p["J3"]]
    r4, h4 = MOD[p["J4"]]
    r5, h5 = MOD[p["J5"]]
    r6, h6 = MOD[p["J6"]]
    hub_lo, hub_hi = 0.085, H3 + 0.020
    hub_c, hub_h = (hub_lo + hub_hi) / 2 - H3, (hub_hi - hub_lo) / 2
    bar = max(LP - 0.03, 0.06)
    if p["J3_AT_ELBOW"]:   # J3 모듈을 팔꿈치 위(평행사변형 뿌리 핀)에, 끝판은 얇은 핀만
        elbow_j3 = f'<geom name="j3_elbow_housing" type="cylinder" pos="0 0 0" euler="1.5708 0 0" size="{r3} {h3l}" mass="1.25" material="mat_joint"/>'
        post = f'<geom name="j3_housing" type="cylinder" pos="0 0 0" euler="1.5708 0 0" size="0.025 0.025" mass="0.2" material="mat_joint"/>'
        cap_z = 0.025 + h4
    else:
        elbow_j3 = ""
        post = f'<geom name="j3_housing" type="cylinder" pos="0 0 0" euler="1.5708 0 0" size="{r3} 0.030" mass="1.25" material="mat_joint"/>'
        cap_z = r3 + h4
    lo4, hi4 = J4C - math.pi / 2, J4C + math.pi / 2
    return f'''      <body name="arm_base" pos="0 {BY} 0.72">
        <geom name="arm_clamp" type="box" pos="0 {(0.35 - BY - 0.02) / 2:.3f} 0.015" size="0.06 {(0.35 - BY + 0.08) / 2:.3f} 0.015" contype="0" conaffinity="0" material="mat_arm"/>
        <geom name="base_pedestal" type="cylinder" pos="0 0 0.045" size="0.048 0.045" contype="0" conaffinity="0" material="mat_metal"/>
        <geom name="base_housing" type="box" pos="0 -0.022 0.040" size="0.050 0.032 0.040" contype="0" conaffinity="0" material="mat_metal"/>
        <geom name="base_cam_panel" type="box" pos="0 -0.055 0.038" size="0.042 0.002 0.030" contype="0" conaffinity="0" rgba="0.05 0.05 0.06 1"/>
        <body name="clamp_cam_unit" pos="0 -0.059 0.035" xyaxes="-0.9397 0.3420 0 0.1710 0.4698 0.8660">
          <camera name="clamp_cam" pos="0 0 0" xyaxes="1 0 0 0 1 0" fovy="75"/>
        </body>
        <body name="j1_link" pos="0 0 {H3}" gravcomp="1">
          <joint name="j1_base_yaw" type="hinge" axis="0 0 1" range="-3.05 3.05" damping="2.0"/>
          <geom name="j1_hub" type="cylinder" pos="0 0 {LOW_Z - H3:.4f}" size="0.048 0.015" contype="0" conaffinity="0" mass="0.30" material="mat_joint"/>
          <geom name="lower_arm" type="box" pos="{LA / 2:.4f} 0 {LOW_Z - H3:.4f}" size="{max(LA / 2 - 0.045, 0.01):.4f} 0.025 0.012" mass="0.45" material="mat_arm"/>
          <body name="j2_link" pos="{LA} 0 0" gravcomp="1">
            <joint name="j2_elbow_yaw" type="hinge" axis="0 0 1" range="-3.05 3.05" damping="2.0"/>
            <geom name="j2_hub" type="cylinder" pos="0 0 {hub_c:.4f}" size="{r2} {hub_h:.4f}" mass="1.25" material="mat_joint"/>
            {elbow_j3}
            <body name="j3_lift" pos="0 0 0" gravcomp="1">
              <joint name="j3_lift_pitch" type="hinge" axis="0 -1 0" range="-0.35 1.40" damping="3.0"/>
              <geom name="lift_bar_top" type="capsule" fromto="0.05 0 0.020 {bar:.3f} 0 0.020" size="0.012" mass="0.15" material="mat_arm"/>
              <geom name="lift_bar_bottom" type="capsule" fromto="0.05 0 -0.020 {bar:.3f} 0 -0.020" size="0.012" mass="0.15" material="mat_arm"/>
              <geom name="lift_actuator" type="capsule" fromto="0.06 0 0 {max(LP * 0.6, 0.08):.3f} 0 0" size="0.009" contype="0" conaffinity="0" mass="0.15" material="mat_metal"/>
              <body name="head_post" pos="{LP} 0 0" gravcomp="1">
                <joint name="j3b_follow" type="hinge" axis="0 -1 0" range="-1.40 0.35" damping="0.5"/>
                {post}
                <geom name="head_post_geom" type="cylinder" pos="0 0 {cap_z:.3f}" size="{r4} {h4}" mass="0.92" material="mat_joint"/>
                <body name="j4_swivel" pos="0 0 0" euler="0 0 3.14159265" gravcomp="1">
                  <joint name="j4_swivel_yaw" type="hinge" axis="0 0 1" range="{lo4:.4f} {hi4:.4f}" damping="1.5"/>
                  <site name="tof_head_rear" pos="0 {max(r3, r4) + 0.002:.3f} 0" zaxis="0 1 0" size="0.007" rgba="0.95 0.20 0.70 1"/>
                  <geom name="head_arm" type="box" pos="{(C + J5X) / 2:.3f} 0 0" size="{max(abs(C + J5X) / 2 - 0.02, 0.01):.3f} 0.016 0.014" mass="0.15" material="mat_arm"/>
                  <geom name="j5_housing" type="cylinder" pos="{C + J5X:.3f} 0 0" euler="0 1.5708 0" size="{r5} {h5}" contype="0" conaffinity="0" mass="1.25" material="mat_joint"/>
                  <body name="j5_tilt" pos="{C} 0 0" gravcomp="1">
                    <joint name="j5_tilt_pitch" type="hinge" axis="1 0 0" range="-1.22 1.22" damping="1.5"/>
                    <geom name="j5_hub" type="box" pos="0 {-B + 2 * h6 + 0.004:.3f} {-DZ / 2:.3f}" size="0.030 0.004 {max(DZ / 2, 0.03):.3f}" contype="0" conaffinity="0" mass="0.20" material="mat_joint"/>
                    <body name="monitor_mount" pos="0 {-B} {-DZ}" gravcomp="1">
                      <joint name="j6_pivot_roll" type="hinge" axis="0 1 0" range="-3.1416 3.1416" damping="1.5"/>
                      <geom name="j6_housing" type="cylinder" pos="0 {h6:.3f} 0" euler="1.5708 0 0" size="{r6} {h6}" contype="0" conaffinity="0" mass="0.92" material="mat_joint"/>
                      <geom name="vesa_plate" type="box" pos="0 -0.012 0" size="0.055 0.008 0.055" contype="0" conaffinity="0" mass="0.3" material="mat_metal"/>
                      <geom name="monitor_panel" type="box" pos="0 -0.032 0" size="0.305 0.015 0.18" mass="5.7" material="mat_arm"/>
                      <geom name="monitor_screen" type="box" pos="0 -0.0475 0" size="0.293 0.001 0.168" contype="0" conaffinity="0" mass="0.0" material="mat_screen"/>
                      <site name="monitor_center" pos="0 -0.049 0" size="0.009" rgba="0.95 0.85 0.15 1"/>
                      <site name="monitor_top" pos="0 -0.049 0.18" size="0.012" rgba="0.12 0.78 0.36 1"/>
                      <site name="monitor_bottom" pos="0 -0.049 -0.18" size="0.010" rgba="0.95 0.55 0.12 1"/>
                      <site name="monitor_top_portrait" pos="-0.305 -0.049 0" size="0.010" rgba="0.12 0.78 0.36 0.7"/>
                      <site name="monitor_back" pos="0 -0.017 0" size="0.008" rgba="0.6 0.6 0.6 0.6"/>
                      <site name="wrist_ft" pos="0 0 0" size="0.006" rgba="0.6 0.6 0.6 0"/>
                      <site name="tof_bottom_l" pos="-0.1525 -0.032 -0.182" zaxis="0 0 -1" size="0.007" rgba="0.95 0.20 0.70 1"/>
                      <site name="tof_bottom_r" pos="0.1525 -0.032 -0.182" zaxis="0 0 -1" size="0.007" rgba="0.95 0.20 0.70 1"/>
                      <site name="tof_bottom_portrait" pos="0.307 -0.032 0" zaxis="1 0 0" size="0.007" rgba="0.95 0.20 0.70 1"/>
                      <site name="tof_monitor_rear" pos="0 {2 * h6 + 0.002:.3f} -0.025" zaxis="0 1 0" size="0.007" rgba="0.95 0.20 0.70 1"/>
                      <body name="webcam_unit" pos="0 -0.032 0.195" gravcomp="1">
                        <geom name="webcam_body" type="box" pos="0 0 0" size="0.04 0.015 0.015" contype="0" conaffinity="0" mass="0.1" material="mat_metal"/>
                        <camera name="webcam" pos="0 -0.022 0" xyaxes="-1 0 0 0 0 1" fovy="75"/>
                        <site name="webcam_lens" pos="0 -0.021 0" size="0.006" rgba="0.20 0.62 0.98 1"/>
                      </body>
                    </body>
                  </body>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
'''


VIEW_CAMS = '''    <camera name="cmp_top" pos="0 0.05 3.4" xyaxes="1 0 0 0 1 0" fovy="19"/>
    <camera name="cmp_side" pos="2.9 -0.15 1.05" xyaxes="0 1 0 0 0 1" fovy="30"/>
    <camera name="cmp_rear" pos="-1.25 1.35 1.75" xyaxes="-0.7071 -0.7071 0 0.32 -0.32 0.89" fovy="38"/>
'''


def build_xml(p: dict, lifts: dict | None = None) -> str:
    s = BASE_XML
    a = s.index("<!-- ARM BEGIN -->") + len("<!-- ARM BEGIN -->\n")
    b = s.index("  <!-- ARM END -->")
    s = s[:a] + arm_block(p) + s[b:]
    s = s.replace("  <worldbody>\n", "  <worldbody>\n" + VIEW_CAMS, 1)
    s = re.sub(r'\s*<exclude body1="[^"]+" body2="[^"]+"/>', "", s)
    s = s.replace("</contact>", '''    <exclude body1="j3_lift" body2="j4_swivel"/>
    <exclude body1="head_post" body2="j5_tilt"/>
    <exclude body1="j4_swivel" body2="monitor_mount"/>
  </contact>''') if "</contact>" in s else s
    for key, lift in (lifts or {}).items():
        s = re.sub(rf'(<key name="{key}"\s+qpos="[^"]*"\s+ctrl="[^"]*"\s+mpos=")0 0 [-0-9.]+', rf"\g<1>0 0 {lift:.4f}", s)
    return s


def model(p: dict, lifts: dict | None = None) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(build_xml(p, lifts))


# ------------------------------------------------------------------ 역기구학
def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def head_point(p: dict, center, R):
    t = math.asin(max(-1.0, min(1.0, R[2, 1])))
    psi = math.atan2(-R[0, 1], R[1, 1])
    Ryr = (Rz(psi) @ Rx(t)).T @ R
    r = math.atan2(Ryr[0, 2], Ryr[0, 0])
    O = np.asarray(center) - R @ np.array([0, -E, 0])
    T5 = O - Rz(psi) @ Rx(t) @ np.array([0, -p["B"], -p["DZ"]])
    H = T5 - Rz(psi) @ np.array([p["C"], 0, 0])
    return H, psi, t, r


def ik(p: dict, center, R, lift: float = 0.0):
    """팔꿈치 두 해. 관절 한도는 여기서 보지 않는다(judge가 초과량을 잰다)."""
    H, psi, t, r = head_point(p, center, R)
    B = np.array([0.0, p["BY"], 0.72 + lift + p["H3"]])
    dz = H[2] - B[2]
    if abs(dz) > p["LP"]:
        return []
    q3 = math.asin(dz / p["LP"])
    Lh = p["LP"] * math.cos(q3)
    D = H[:2] - B[:2]
    rho = float(np.linalg.norm(D))
    c2 = (rho * rho - p["LA"] ** 2 - Lh * Lh) / (2 * p["LA"] * Lh)
    if abs(c2) > 1:
        return []
    out = []
    wrap = lambda x: (x + math.pi) % (2 * math.pi) - math.pi  # noqa: E731
    for sg in (1, -1):
        q2 = sg * math.acos(c2)
        q1 = math.atan2(D[1], D[0]) - math.atan2(Lh * math.sin(q2), p["LA"] + Lh * math.cos(q2))
        q4 = psi - q1 - q2 - math.pi
        out.append(np.array([wrap(q1), wrap(q2), q3, wrap(q4), t, wrap(r)]))
    return out


def standing_lift(p: dict, q3s_deg: float) -> float:
    """서기 화면 목표에서 J3가 q3s가 되도록 모션데스크 상승량(5 mm 단위)."""
    H, *_ = head_point(p, TARGETS["standing"]["center"], np.array(TARGETS["standing"]["R"]))
    return round((H[2] - (0.72 + p["H3"] + p["LP"] * math.sin(math.radians(q3s_deg)))) / 0.005) * 0.005


# ------------------------------------------------------------------ 판정
LIMITS = {"j1": 175.0, "j2": 175.0, "j3": (-20.0, 80.0), "j5": 70.0}


def judge_q(m, d, q, key, wall_thr=80.0, j4c=0.0):
    """한 자세 한 해: 벽·책상·자기·접촉·관절 한도. score < 0이면 실패, 얼마나 모자란지 mm(관절은 도×2)."""
    kid = m.key(key).id
    d.qpos[:] = A.q7(q)
    d.mocap_pos[:] = m.key_mpos[kid].reshape(-1, 3)
    d.mocap_quat[:] = m.key_mquat[kid].reshape(-1, 4)
    mujoco.mj_forward(m, d)
    desk = 0.72 + float(d.xpos[m.body("desk").id][2])
    back, up = np.array([0, 1.0, 0]), np.array([0, 0, 1.0])
    geoms = A.arm_geoms(m)
    wall = {m.geom(g).name: (A.WALL_Y - A.geom_extent(m, d, g, back)) * 1000 for g in geoms}
    deskc = {m.geom(g).name: (-A.geom_extent(m, d, g, -up) - desk) * 1000 for g in geoms}
    selfc = A.self_clearance(m, d) * 1000
    cons = [(m.geom(c.geom1).name, m.geom(c.geom2).name, c.dist * 1000) for c in d.contact[: d.ncon]]
    qd = np.degrees(q)
    jex = {"J1": max(0, abs(qd[0]) - 175), "J2": max(0, abs(qd[1]) - 175), "J3": max(0, -20 - qd[2], qd[2] - 80),
           "J4": max(0, abs(((qd[3] - math.degrees(j4c)) + 180) % 360 - 180) - 90), "J5": max(0, abs(qd[4]) - 70)}
    wmin = min(wall.values())
    dmin = min(deskc.values())
    cmin = min([c[2] for c in cons], default=50.0)
    score = min(wmin - wall_thr, dmin - 50, selfc - 5, cmin if cons else 50.0, -2 * max(jex.values()) if max(jex.values()) > 0 else 50.0)
    return {"score": score, "wall": wmin, "wall_geom": min(wall, key=wall.get), "wall_all": wall, "desk": dmin,
            "desk_geom": min(deskc, key=deskc.get), "self": selfc, "contacts": cons, "jex": jex, "q": q, "wall_thr": wall_thr}


def evaluate(p: dict, q3s: float = 45.0, wall_thr: dict | None = None, targets: dict | None = None, lift: float | None = None):
    """5개 자세를 J2 부호를 맞춰 푼다. J4 한도 중심은 필요한 J4 각의 가운데로 잡는다."""
    targets = targets or TARGETS
    lift = standing_lift(p, q3s) if lift is None else lift
    m = model(p, {"standing": lift})
    d = mujoco.MjData(m)
    best = None
    for sg in (-1, 1):
        sols = {}
        for k in POSES:
            lk = lift if k == "standing" else 0.0
            cand = [q for q in ik(p, targets[k]["center"], np.array(targets[k]["R"]), lk) if np.sign(q[1]) == sg]
            sols[k] = cand[0] if cand else None
        if any(v is None for v in sols.values()):
            continue
        j4 = [math.degrees(v[3]) for v in sols.values()]
        j4c = math.radians(round((max(j4) + min(j4)) / 2 / 5) * 5)
        res = {k: judge_q(m, d, sols[k], k, (wall_thr or {}).get(k, 80.0), j4c) for k in POSES}
        sc = min(r["score"] for r in res.values())
        if best is None or sc > best[0]:
            best = (sc, sg, j4c, res)
    if best is None:
        return None
    return {"score": best[0], "j2sign": best[1], "J4C": best[2], "lift": lift, "res": best[3], "p": dict(p, J4C=best[2]), "q3s": q3s}
