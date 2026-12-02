"""확정 형상(링크·관절 하우징·모듈 위치·치수)과 5개 자세 관절각을 Blender가 읽을 수 있게 docs/blender/ 아래로 내보낸다.

만드는 것 (단위 m, Z 위, 장면 월드 좌표 그대로):
- parts/<geom>.obj      부품 하나씩, 그 부품 자기 좌표(원점 = 부품 중심). 박스·원통·캡슐을 삼각형 메시로
- poses/<자세>.obj      그 자세의 팔 + 모니터 + 클램프 베이스 + 책상 상판을 월드 좌표로 합친 것(부품마다 object 이름)
- geometry.json         부품별 종류·치수·질량·색·모듈 이름, 자세별 월드 위치·쿼터니언(w, x, y, z)
- poses.json            자세별 관절각(도·라디안), 관절축 위치·방향(월드), 모니터 중심·화면 법선
- README.md             Blender에서 여는 방법

실행 예:
    uv run --with mujoco==4.0.1 --with numpy python scripts/export_blender.py
"""
from __future__ import annotations

import json
import math

import mujoco
import numpy as np

import armlib as A

OUT = A.ROOT / "docs" / "blender"
BODIES = ("arm_base",) + A.ARM_BODIES + ("desk",)
MODULE = {  # 하우징 geom → 들어 있는 관절 모듈 (v2.0 사진형 수직 다관절)
    "base_pedestal": "J1 ZeroErr eRob110I V6 1:100 브레이크 포함 (Φ110 x 80.2), 고정 기둥 안",
    "j2_housing": "J2 어깨 ZeroErr eRob110I V6 1:100 브레이크 포함 (Φ110 x 80.2)",
    "j3_housing": "J3 팔꿈치 ZeroErr eRob80I V6 1:100 브레이크 포함 (Φ80 x 64.2)",
    "j4_housing": "J4 손목 요 ZeroErr eRob80I V6 1:100 브레이크 포함 (Φ80 x 64.2)",
    "j5_housing": "J5 손목 피치 ZeroErr eRob80I V6 1:100 브레이크 포함 (Φ80 x 64.2)",
    "j6_housing": "J6 피벗 롤 ZeroErr eRob80I V6 1:100 브레이크 포함 (Φ80 x 64.2, v2.3)",
    "cush_elbow": "충돌 쿠션 PORON 4701-50-15 240 kg/m³ 4.78 mm (팔꿈치 하우징 겉)",
    "cush_wrist": "충돌 쿠션 PORON 4701-50 240 kg/m³ 9.53 mm (J5 손목 하우징 겉, v2.1)",
    "arm_clamp": "L자 받침 + 책상 뒤 끝 C 클램프(책상 위 점유 145 mm)",
}
SEG = 48


def mesh(t: int, size: np.ndarray):
    """부품 자기 좌표 메시 (verts, faces). 원통·캡슐 축은 +Z."""
    t = int(t)
    if t == int(mujoco.mjtGeom.mjGEOM_BOX):
        sx, sy, sz = size
        v = np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])
        f = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        return v, f
    if t in (int(mujoco.mjtGeom.mjGEOM_CYLINDER), int(mujoco.mjtGeom.mjGEOM_CAPSULE)):
        r, h = size[0], size[1]
        ang = np.linspace(0, 2 * math.pi, SEG, endpoint=False)
        ring = np.stack([r * np.cos(ang), r * np.sin(ang)], 1)
        if t == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
            v = np.vstack([np.c_[ring, np.full(SEG, -h)], np.c_[ring, np.full(SEG, h)], [[0, 0, -h], [0, 0, h]]])
            f = [(i, (i + 1) % SEG, SEG + (i + 1) % SEG, SEG + i) for i in range(SEG)]
            f += [(2 * SEG, (i + 1) % SEG, i) for i in range(SEG)] + [(2 * SEG + 1, SEG + i, SEG + (i + 1) % SEG) for i in range(SEG)]
            return v, f
        # 캡슐: 반구 위아래 각 8단
        rings = []
        for k in range(9):
            a = -math.pi / 2 + k * (math.pi / 2) / 8
            rings.append((r * math.cos(a), -h + r * math.sin(a)))
        for k in range(9):
            a = k * (math.pi / 2) / 8
            rings.append((r * math.cos(a), h + r * math.sin(a)))
        v, f = [], []
        for rr, z in rings:
            for a in ang:
                v.append((rr * math.cos(a), rr * math.sin(a), z))
        n = len(rings)
        for j in range(n - 1):
            for i in range(SEG):
                a0, a1 = j * SEG + i, j * SEG + (i + 1) % SEG
                f.append((a0, a1, a1 + SEG, a0 + SEG))
        return np.array(v), f
    if t == int(mujoco.mjtGeom.mjGEOM_SPHERE):
        size = np.array([size[0]] * 3)
    if t in (int(mujoco.mjtGeom.mjGEOM_SPHERE), int(mujoco.mjtGeom.mjGEOM_ELLIPSOID)):
        if t == int(mujoco.mjtGeom.mjGEOM_SPHERE):
            size = np.array([size[0]] * 3)  # 구는 반지름 하나(size[1:]은 0)
        v, f = [], []
        for j in range(13):
            th = math.pi * j / 12
            for i in range(SEG):
                ph = 2 * math.pi * i / SEG
                v.append((size[0] * math.sin(th) * math.cos(ph), size[1] * math.sin(th) * math.sin(ph), size[2] * math.cos(th)))
        for j in range(12):
            for i in range(SEG):
                a0, a1 = j * SEG + i, j * SEG + (i + 1) % SEG
                f.append((a0, a1, a1 + SEG, a0 + SEG))
        return np.array(v), f
    raise ValueError(t)


def write_obj(path, objs):
    """objs: [(이름, verts(n,3), faces)] → 한 OBJ 파일(object마다 o 줄)."""
    lines, base = ["# monitor arm export (m, Z up)"], 1
    for name, v, f in objs:
        lines.append(f"o {name}")
        lines += [f"v {x:.5f} {y:.5f} {z:.5f}" for x, y, z in v]
        lines += ["f " + " ".join(str(base + i) for i in face) for face in f]
        base += len(v)
    path.write_text("\n".join(lines) + "\n")


def quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R).flatten())
    return q


def main():
    m = A.load_model()
    d = mujoco.MjData(m)
    (OUT / "parts").mkdir(parents=True, exist_ok=True)
    (OUT / "poses").mkdir(parents=True, exist_ok=True)
    bodies = {m.body(b).id for b in BODIES}
    geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] in bodies and m.geom(g).name
             and int(m.geom_type[g]) in {int(t) for t in (mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_CAPSULE,
                                                          mujoco.mjtGeom.mjGEOM_SPHERE, mujoco.mjtGeom.mjGEOM_ELLIPSOID)}
             and not m.geom(g).name.startswith("desk_col")]
    # v2.6: 사람 대역·의자(mocap)도 자세 OBJ에 넣는다(Blender 렌더용, 부품 목록 parts/에는 안 넣음)
    people = {m.body(b).id for b in ("user_head", "user_torso", "user_thighs", "user_shins", "office_chair", "chair_backrest")}
    pgeoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] in people and m.geom(g).name
              and int(m.geom_type[g]) in {int(t) for t in (mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_CAPSULE,
                                                           mujoco.mjtGeom.mjGEOM_SPHERE, mujoco.mjtGeom.mjGEOM_ELLIPSOID)}]
    geo = {"units": "m", "up": "+Z", "user_side": "-Y", "wall": "+Y (y = 0.43)", "parts": {}}
    for g in geoms:
        name = m.geom(g).name
        v, f = mesh(int(m.geom_type[g]), m.geom_size[g])
        write_obj(OUT / "parts" / f"{name}.obj", [(name, v, f)])
        mat = m.geom_matid[g]
        rgba = (m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]).tolist()
        geo["parts"][name] = {"body": m.body(int(m.geom_bodyid[g])).name, "type": mujoco.mjtGeom(int(m.geom_type[g])).name.replace("mjGEOM_", "").lower(),
                              "size_m": np.round(m.geom_size[g], 4).tolist(), "size_note": "box=반 길이 xyz, cylinder/capsule=반지름·반 높이(축 +Z)",
                              "rgba": np.round(rgba, 3).tolist(), "module": MODULE.get(name, ""), "obj": f"parts/{name}.obj", "poses": {}}
    poses = {}
    for key in A.POSES:
        A.reset_to_key(m, d, key)
        objs = []
        for g in geoms:
            name = m.geom(g).name
            p, R = d.geom_xpos[g].copy(), d.geom_xmat[g].reshape(3, 3).copy()
            v, f = mesh(int(m.geom_type[g]), m.geom_size[g])
            objs.append((name, v @ R.T + p, f))
            geo["parts"][name]["poses"][key] = {"pos": np.round(p, 5).tolist(), "quat_wxyz": np.round(quat(R), 6).tolist()}
        for g in pgeoms:
            v, f = mesh(int(m.geom_type[g]), m.geom_size[g])
            R = d.geom_xmat[g].reshape(3, 3)
            objs.append(("person_" + m.geom(g).name, v @ R.T + d.geom_xpos[g], f))
        write_obj(OUT / "poses" / f"{key}.obj", objs)
        # v2.7: 사람 대역 geom 자리·방향·치수(Blender에서 사람 모양 메시를 이 치수에 맞춰 만든다)
        person = {m.geom(g).name: {"type": mujoco.mjtGeom(int(m.geom_type[g])).name.replace("mjGEOM_", "").lower(),
                                   "size": np.round(m.geom_size[g], 4).tolist(), "pos": np.round(d.geom_xpos[g], 5).tolist(),
                                   "R": np.round(d.geom_xmat[g].reshape(3, 3), 5).tolist()}
                  for g in pgeoms if m.body(int(m.geom_bodyid[g])).name.startswith("user_")}
        joints = {}
        for i, jn in enumerate(A.JOINT_NAMES):
            jid = m.joint(jn).id
            q = float(d.qpos[m.jnt_qposadr[jid]])
            body = int(m.jnt_bodyid[jid])
            axis = d.xmat[body].reshape(3, 3) @ m.jnt_axis[jid]
            joints[jn] = {"deg": round(math.degrees(q), 2), "rad": round(q, 5), "axis_world": np.round(axis, 5).tolist(),
                          "anchor_world": np.round(d.xanchor[jid], 5).tolist(),
                          "range_deg": np.round(np.degrees(m.jnt_range[jid]), 1).tolist()}
        c = d.site_xpos[m.site("monitor_center").id]
        n = -d.site_xmat[m.site("monitor_center").id].reshape(3, 3)[:, 1]
        poses[key] = {"joints": joints,
                      "monitor_center": np.round(c, 4).tolist(), "screen_normal": np.round(n, 4).tolist(),
                      "eye_center": np.round(d.site_xpos[m.site("eye_center").id], 4).tolist(), "obj": f"poses/{key}.obj",
                      # v2.5: 센서 자리(그림용). ToF는 사이트 위치와 보는 방향(+z), 카메라는 위치와 보는 방향(−z)
                      "sensors": {**{sn: {"pos": np.round(d.site_xpos[m.site(sn).id], 4).tolist(),
                                          "dir": np.round(d.site_xmat[m.site(sn).id].reshape(3, 3)[:, 2], 4).tolist()}
                                     for sn in A.BOTTOM_TOFS + A.REAR_TOFS},
                                  "clamp_cam": {"pos": np.round(d.cam_xpos[m.camera("clamp_cam").id], 4).tolist(),
                                                "dir": np.round(-d.cam_xmat[m.camera("clamp_cam").id].reshape(3, 3)[:, 2], 4).tolist()}},
                      "head_forward": np.round(d.xmat[m.body("user_head").id].reshape(3, 3)[:, 1], 4).tolist(),
                      "person": person}
    poses["_note"] = ("v2.0 사진형 수직 다관절 6축(J1 베이스 요 · J2 어깨 · J3 팔꿈치 · J4 손목 요 · J5 손목 피치 · J6 피벗 롤). "
                      "lean_forward는 숙이기(거북목) 목표까지 가지 않고 벽·자기 여유 한계에서 멈춘 자세다(R-18).")
    (OUT / "geometry.json").write_text(json.dumps(geo, ensure_ascii=False, indent=1))
    (OUT / "poses.json").write_text(json.dumps(poses, ensure_ascii=False, indent=1))
    print("parts", len(geoms), "→", OUT / "parts", "| poses", list(A.POSES))


if __name__ == "__main__":
    main()
