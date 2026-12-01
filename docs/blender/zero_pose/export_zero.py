"""홈 자세(모든 관절 0°) 로봇 모니터암만 내보낸다: v1.9 후보 B와 지금 v1.8.

형상은 docs/compare/v19/design_v19.py의 variant_xml(확정 장면 scenes/monitor_arm.xml을 링크 길이만 바꾼 변형)을
그대로 써서 MuJoCo 정기구학으로 푼다. 모듈·하우징·쿠션 치수는 v1.7 장면 그대로(J3만 eRob90 I 후보를 함께 적음).
책상·벽·사람·물품은 빼고 클램프 베이스 + 팔 + 모니터(VESA에 달린 상태)만 남긴다.

좌표: 베이스 좌표 {B}. 원점 = 클램프가 놓인 책상 윗면 위 J1 축(장면 arm_base 원점), z 위, x = 홈 자세 아래팔 방향,
y = 장면 y(벽 쪽 +). 장면 월드로 되돌리려면 scene_offset_m을 더한다.

실행: uv run --with mujoco==4.0.1 --with numpy python docs/blender/zero_pose/export_zero.py
→ docs/blender/zero_pose/zero_pose.json
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "docs" / "compare" / "v19"))
import armlib as A  # noqa: E402
import design_v19 as V  # noqa: E402

CANDS = json.load(open(ROOT / "docs" / "compare" / "v19" / "candidates.json", encoding="utf-8"))
KEEP_BODIES = ("arm_base", "clamp_cam_unit") + tuple(A.ARM_BODIES)
MODULE = {
    "base_pedestal": ("J1", "ZeroErr eRob110 I 1:100 (V6, 브레이크 포함)", "Φ110 × 80.2"),
    "j2_hub": ("J2", "Rozum RDrive 60 + 무여자 브레이크", "Φ63 × 89 + Φ56 × 25(추정)"),
    "j3_housing": ("J3", "ZeroErr eRob110 I 1:100 (V6, 브레이크 포함) · 후보 eRob90 I", "Φ110 × 80.2 (eRob90 I Φ90 × 98.9)"),
    "head_post_geom": ("J4", "ZeroErr eRob80 I 1:100 (V6, 브레이크 포함)", "Φ80 × 64.2"),
    "j5_housing": ("J5", "ZeroErr eRob80 I 1:100 (V6, 브레이크 포함)", "Φ80 × 64.2"),
    "j6_housing": ("J6", "ZeroErr eRob70 I 1:100 (V5, 브레이크 포함)", "Φ70 × 71"),
    "cush_j3": ("쿠션", "PORON 4701-50-15 240 kg/m³ 4.78 mm (J3 하우징 겉)", ""),
    "cush_j2": ("쿠션", "PORON 4701-50-15 240 kg/m³ 4.78 mm (팔꿈치 하우징 겉)", ""),
    "lift_actuator": ("스프링", "가스 스프링(기계식, 장력 나사 2~10 kg)", ""),
}
JOINT_KO = {"j1_base_yaw": "J1 베이스 선회", "j2_elbow_yaw": "J2 팔꿈치 선회", "j3_lift_pitch": "J3 평행사변형 승강",
            "j4_swivel_yaw": "J4 머리 스위블", "j5_tilt_pitch": "J5 틸트", "j6_pivot_roll": "J6 피벗"}


def quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R).flatten())
    return q


def build(name):
    c = CANDS[name]
    xml = V.variant_xml(c["La"], c["Lp"], c["c"], b=c["b"], bx=c["bx"])
    m = mujoco.MjModel.from_xml_string(xml.replace('file="', f'file="{A.SCENE.parent}/'))
    d = mujoco.MjData(m)
    d.qpos[:] = 0.0  # 홈 자세: 구동 6 + 끝판 종속(= −J3 = 0)
    mujoco.mj_forward(m, d)
    base = d.xpos[m.body("arm_base").id].copy()
    keep = {m.body(b).id for b in KEEP_BODIES}
    parts = {}
    for g in range(m.ngeom):
        nm = m.geom(g).name
        if not nm or m.geom_bodyid[g] not in keep:
            continue
        t = mujoco.mjtGeom(int(m.geom_type[g])).name.replace("mjGEOM_", "").lower()
        if t not in ("box", "cylinder", "capsule", "sphere", "ellipsoid"):
            continue
        R = d.geom_xmat[g].reshape(3, 3)
        mat = m.geom_matid[g]
        rgba = (m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]).tolist()
        parts[nm] = {"body": m.body(int(m.geom_bodyid[g])).name, "type": t, "size_m": np.round(m.geom_size[g], 5).tolist(),
                     "pos": np.round(d.geom_xpos[g] - base, 5).tolist(), "quat_wxyz": np.round(quat(R), 6).tolist(),
                     "rgba": np.round(rgba, 3).tolist()}
        if nm in MODULE:
            parts[nm]["module"] = MODULE[nm][1]
    joints = {}
    for jn in A.JOINT_NAMES:
        jid = m.joint(jn).id
        body = int(m.jnt_bodyid[jid])
        axis = d.xmat[body].reshape(3, 3) @ m.jnt_axis[jid]
        joints[jn] = {"name": JOINT_KO[jn], "origin_m": np.round(d.xanchor[jid] - base, 5).tolist(),
                      "axis": np.round(axis, 5).tolist(), "range_deg": np.round(np.degrees(m.jnt_range[jid]), 1).tolist(),
                      "q_deg": 0.0}
    jf = m.joint("j3b_follow").id
    joints["j3b_follow"] = {"name": "J3' 끝판(종속 = −J3, 평행사변형 핀)", "origin_m": np.round(d.xanchor[jf] - base, 5).tolist(),
                            "axis": np.round(d.xmat[int(m.jnt_bodyid[jf])].reshape(3, 3) @ m.jnt_axis[jf], 5).tolist(), "q_deg": 0.0}
    # 관절 간 거리
    J = {k: np.array(v["origin_m"]) for k, v in joints.items()}
    dist = {"J1→J2 (아래팔, 수평)": float(np.linalg.norm((J["j2_elbow_yaw"] - J["j1_base_yaw"])[:2])),
            "J2→J3' (윗팔 평행사변형 핀 간)": float(np.linalg.norm(J["j3b_follow"] - J["j2_elbow_yaw"])),
            "J4 축→J5 축 (머리 팔, 수평)": float(np.linalg.norm((J["j5_tilt_pitch"] - J["j4_swivel_yaw"])[:2])),
            "J5→J6 (틸트 → 피벗)": float(np.linalg.norm(J["j6_pivot_roll"] - J["j5_tilt_pitch"]))}
    # 외곽(모든 부품 꼭짓점 근사: 상자 8점 + 원통·캡슐 축 끝 ± 반지름)
    pts = []
    for p in parts.values():
        R = np.array(quat_to_m(p["quat_wxyz"]))
        c0 = np.array(p["pos"])
        s = p["size_m"]
        if p["type"] == "box":
            for sx in (-1, 1):
                for sy in (-1, 1):
                    for sz in (-1, 1):
                        pts.append(c0 + R @ np.array([sx * s[0], sy * s[1], sz * s[2]]))
        else:
            r, h = s[0], (s[1] + (s[0] if p["type"] == "capsule" else 0))
            for zz in (-h, h):
                for a in np.linspace(0, 2 * math.pi, 16, endpoint=False):
                    pts.append(c0 + R @ np.array([r * math.cos(a), r * math.sin(a), zz]))
    P = np.array(pts)
    lo, hi = P.min(0), P.max(0)
    mon = d.site_xpos[m.site("monitor_center").id] - base
    mods = {v[0]: {"housing_geom": k, "module": v[1], "module_size_mm": v[2], "center_m": parts[k]["pos"],
                   "housing_size_m": parts[k]["size_m"]} for k, v in MODULE.items() if k in parts and v[0].startswith("J")}
    return {
        "candidate": name,
        "link_mm": {"lower_arm_La": round(c["La"] * 1000), "upper_parallelogram_Lp": round(c["Lp"] * 1000),
                    "head_arm_c": round(c["c"] * 1000), "ratio_La_Lp": round(c["ratio"], 3), "total": round(c["total"] * 1000)},
        "scene_offset_m": np.round(base, 4).tolist(),
        "clamp_x_in_scene_m": c["bx"],
        "joints": joints,
        "joint_distance_mm": {k: round(v * 1000, 1) for k, v in dist.items()},
        "monitor_center_m": np.round(mon, 4).tolist(),
        "bbox_m": {"min": np.round(lo, 4).tolist(), "max": np.round(hi, 4).tolist()},
        "overall_mm": {"length_x": round((hi[0] - lo[0]) * 1000), "depth_y": round((hi[1] - lo[1]) * 1000),
                       "height_z_from_desk": round(hi[2] * 1000), "arm_only_length_x": None},
        "modules": mods,
        "parts": parts,
    }


def quat_to_m(q):
    w, x, y, z = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def main():
    out = {"note": "홈 자세 = 6관절 모두 0°(끝판 종속 J3' = 0). 단위 m(치수는 mm 표기 키). 좌표 {B}: 원점 = 클램프 아래 책상 윗면 J1 축, z 위.",
           "source": "docs/compare/v19/design_v19.py variant_xml + candidates.json, D06 DH 표, 모듈·하우징·쿠션 v1.7",
           "candidates": {}}
    for key, nm in (("B", "후보 B"), ("v1.8", "지금 (v1.8)")):
        r = build(nm)
        arm = [p for n, p in r["parts"].items() if not n.startswith(("monitor", "vesa", "webcam"))]
        xs = [p["pos"][0] for p in arm]
        r["overall_mm"]["arm_only_length_x"] = None if not xs else round((max(xs) - min(xs)) * 1000)
        out["candidates"][key] = r
        print(key, r["link_mm"], r["overall_mm"], r["joint_distance_mm"])
        for jn, j in r["joints"].items():
            print("  ", jn, j["origin_m"], j["axis"])
    (HERE / "zero_pose.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
