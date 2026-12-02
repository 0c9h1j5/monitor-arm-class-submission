"""v2.7 Blender 렌더(병합 판단용): docs/blender/poses/*.obj + poses.json → docs/blender/v27/*.png

v2.6과 같은 그림 범위·카메라. 사람만 바꿨다: MuJoCo 사람 대역 geom(poses.json "person")의 자리·방향·치수에 맞춰
사람 모양 메시를 이 스크립트가 직접 만든다(둥근 머리·목·어깨·팔꿈치·무릎·손·신발·몸통 굴곡, 티셔츠·바지, 눈·코·귀·머리카락).
외부 메시는 쓰지 않았다(출처·라이선스는 docs/blender/README.md). 장면 판정과 무관한 그림 전용이다.
아래팔·손은 MuJoCo 대역에 없어 그림에만 붙였다(앉은 자세는 손을 허벅지 위, 서기는 아래로).

- pose_<자세>.png : 다섯 자세, 같은 3/4 뒤쪽 옆 시점(어깨·팔꿈치·손목이 모니터에 안 가림, 뒷벽은 그리지 않음)
- side_<자세>.png : 다섯 자세, 같은 옆 시점(팔 쪽 −x에서)
- sensors_closeup.png : 서기에서 모니터 아래 뒤쪽 근접(VESA 판 아래 ToF 3개·뒤 ToF 2개의 빛 원뿔, 베이스 앞면 카메라)
- recline_side.png : 기대 눕기 옆 시점(머리 기울기 +14°와 화면 기울기가 나란한지)
scripts/blender_render.py(데스커형 v1.x)와 docs/blender/renders/는 건드리지 않는다.

실행(먼저 export_blender.py로 poses·json을 만든다):
    blender -b -P scripts/blender_render_v27.py
"""
import json
import math
from pathlib import Path

import bpy
import bmesh
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parent.parent
BL = ROOT / "docs" / "blender"
OUT = BL / "v27"
OUT.mkdir(exist_ok=True)
POSES = json.load(open(BL / "poses.json", encoding="utf-8"))
NAMES = {"seated": "앉기", "lean_forward": "숙이기(거북목 정지)", "reclined": "기대 눕기", "standing": "서기", "portrait": "세로"}


def mat(name, rgb, rough=0.5, metal=0.0, alpha=1.0, emit=None):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    try:
        m.use_nodes = True
    except Exception:
        pass
    nt = m.node_tree
    b = next((n for n in nt.nodes if n.type == "BSDF_PRINCIPLED"), None)
    if b is None:
        b = nt.nodes.new("ShaderNodeBsdfPrincipled")
        out = next((n for n in nt.nodes if n.type == "OUTPUT_MATERIAL"), None) or nt.nodes.new("ShaderNodeOutputMaterial")
        nt.links.new(b.outputs["BSDF"], out.inputs["Surface"])
    b.inputs["Base Color"].default_value = (*rgb, 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    b.inputs["Alpha"].default_value = alpha
    if emit:
        b.inputs["Emission Color"].default_value = (*emit, 1)
        b.inputs["Emission Strength"].default_value = 2.0
    if alpha < 1:
        m.surface_render_method = "BLENDED"
    return m


M = {
    "wood": mat("wood", (0.62, 0.42, 0.25), 0.6),
    "metal": mat("metal", (0.55, 0.56, 0.58), 0.35, 0.8),
    "alu": mat("alu", (0.80, 0.81, 0.83), 0.3, 0.7),
    "joint": mat("joint", (0.16, 0.17, 0.19), 0.45, 0.3),
    "cushion": mat("cushion", (0.93, 0.93, 0.92), 0.9),
    "panel": mat("panel", (0.12, 0.12, 0.13), 0.5),
    "screen": mat("screen", (0.02, 0.03, 0.05), 0.15),
    "lens": mat("lens", (0.15, 0.45, 0.95), 0.2, emit=(0.15, 0.45, 0.95)),
    "tof": mat("tof", (0.95, 0.20, 0.70), 0.3, emit=(0.95, 0.20, 0.70)),
    "beam": mat("beam", (0.95, 0.20, 0.70), 0.5, alpha=0.18),
    "cambeam": mat("cambeam", (0.15, 0.45, 0.95), 0.5, alpha=0.10),
    "skin": mat("skin", (0.93, 0.80, 0.68), 0.6),
    "gaze": mat("gaze", (0.85, 0.12, 0.12), 0.4, emit=(0.85, 0.12, 0.12)),
    "floor": mat("floor", (0.85, 0.85, 0.86), 0.8),
    "wall": mat("wall", (0.92, 0.92, 0.90), 0.9),
}


def pick(name):
    if name.startswith("person_"):
        n = name[7:]
        if n in ("head_geom", "neck_geom", "nose_geom"):
            return M["skin"]
        if n.startswith("eye"):
            return M["eye"]
        if n in ("torso_geom", "hip_geom", "arm_left_geom", "arm_right_geom"):
            return M["shirt"]
        if n.startswith("thigh") or n.startswith("shin"):
            return M["pants"]
        if n.startswith("shoe"):
            return M["shoe"]
        return M["chair"]
    if name.startswith("desk"):
        return M["wood"]
    if name in ("monitor_panel",):
        return M["panel"]
    if name == "monitor_screen":
        return M["screen"]
    if name.startswith("cush"):
        return M["cushion"]
    if name in ("upper_link", "forearm_link", "wrist_block"):
        return M["alu"]
    if "lens" in name:
        return M["lens"]
    if name in ("arm_clamp", "clamp_jaw", "clamp_screw", "vesa_plate", "webcam_body", "base_cam_panel"):
        return M["metal"]
    return M["joint"]


def setup_world():
    sc = bpy.context.scene
    sc.render.engine = "BLENDER_EEVEE"
    sc.render.resolution_x, sc.render.resolution_y = 1600, 1000
    sc.render.film_transparent = False
    w = bpy.data.worlds.new("w")
    sc.world = w
    try:
        w.use_nodes = True
    except Exception:
        pass
    nt = w.node_tree
    bg = next((n for n in nt.nodes if n.type == "BACKGROUND"), None)
    if bg is None:
        bg = nt.nodes.new("ShaderNodeBackground")
        out = next((n for n in nt.nodes if n.type == "OUTPUT_WORLD"), None) or nt.nodes.new("ShaderNodeOutputWorld")
        nt.links.new(bg.outputs["Background"], out.inputs["Surface"])
    bg.inputs[0].default_value = (0.93, 0.94, 0.96, 1)
    bg.inputs[1].default_value = 0.9
    sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
    sun.data.energy = 3.0
    sun.rotation_euler = (math.radians(50), math.radians(10), math.radians(-30))
    sc.collection.objects.link(sun)
    area = bpy.data.objects.new("area", bpy.data.lights.new("area", "AREA"))
    area.data.energy = 400
    area.data.size = 2.0
    area.location = (1.5, -1.8, 2.4)
    area.rotation_euler = (math.radians(55), 0, math.radians(40))
    sc.collection.objects.link(area)


def plane(name, loc, size, rot, m):
    bpy.ops.mesh.primitive_plane_add(size=1, location=loc, rotation=rot)
    o = bpy.context.object
    o.name = name
    o.scale = (*size, 1)
    o.data.materials.append(m)
    return o


def cone(p, d, length, radius, m, name):
    p, d = Vector(p), Vector(d).normalized()
    bpy.ops.mesh.primitive_cone_add(vertices=24, radius1=radius, radius2=0.0015, depth=length, location=p + d * (length / 2))
    o = bpy.context.object
    o.name = name
    o.rotation_mode = "QUATERNION"
    o.rotation_quaternion = Vector((0, 0, -1)).rotation_difference(d)
    o.data.materials.append(m)
    return o


def sphere(p, r, m, name):
    bpy.ops.mesh.primitive_uv_sphere_add(radius=r, location=p, segments=24, ring_count=12)
    o = bpy.context.object
    o.name = name
    o.data.materials.append(m)
    return o


def cylinder_between(a, b, r, m, name):
    a, b = Vector(a), Vector(b)
    d = b - a
    bpy.ops.mesh.primitive_cylinder_add(radius=r, depth=d.length, location=(a + b) / 2)
    o = bpy.context.object
    o.name = name
    o.rotation_mode = "QUATERNION"
    o.rotation_quaternion = Vector((0, 0, 1)).rotation_difference(d)
    o.data.materials.append(m)
    return o


# ---------------- v2.7 사람 모양 메시 ----------------
def _frame(g):
    R = Matrix(g["R"])
    return Vector(g["pos"]), Vector(R.col[0]), Vector(R.col[1]), Vector(R.col[2])


def _ends(g):
    c, _, _, z = _frame(g)
    h = g["size"][1]
    return c + z * h, c - z * h


def _perp(t):
    a = Vector((0, 0, 1)) if abs(t.z) < 0.9 else Vector((1, 0, 0))
    u = t.cross(a).normalized()
    return u, t.cross(u).normalized()


def loft(name, sections, m, ring=24, cap=True, sub=2):
    """sections: (중심, 가로축, 세로축, 가로 반지름, 세로 반지름) 차례. 링을 이어 붙이고 끝을 막는다."""
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    rings = []
    for c, ax, ay, rx, ry in sections:
        rings.append([bm.verts.new(c + ax * (rx * math.cos(2 * math.pi * i / ring)) + ay * (ry * math.sin(2 * math.pi * i / ring)))
                      for i in range(ring)])
    for a, b in zip(rings, rings[1:]):
        for i in range(ring):
            bm.faces.new((a[i], a[(i + 1) % ring], b[(i + 1) % ring], b[i]))
    if cap:
        for r, rev in ((rings[0], True), (rings[-1], False)):
            c0 = sum((v.co for v in r), Vector()) / ring
            cv = bm.verts.new(c0)
            for i in range(ring):
                f = (r[i], r[(i + 1) % ring], cv)
                bm.faces.new(f[::-1] if rev else f)
    bm.normal_update()
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()
    o = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(o)
    me.materials.append(m)
    for p in me.polygons:
        p.use_smooth = True
    if sub:
        o.modifiers.new("sub", "SUBSURF").levels = sub
        o.modifiers["sub"].render_levels = sub
    return o


def tube(name, pts, radii, m, ring=20, cap=True, sub=2, flat=None):
    """점 목록을 따라가는 둥근 관(평행 이동 틀). flat: 각 점의 세로/가로 비(납작하게)."""
    pts = [Vector(p) for p in pts]
    tans = []
    for i in range(len(pts)):
        a = pts[max(i - 1, 0)]
        b = pts[min(i + 1, len(pts) - 1)]
        tans.append((b - a).normalized())
    u, _ = _perp(tans[0])
    secs = []
    for i, (p, t) in enumerate(zip(pts, tans)):
        u = (u - t * u.dot(t)).normalized()
        v = t.cross(u).normalized()
        k = flat[i] if flat else 1.0
        secs.append((p, u, v, radii[i], radii[i] * k))
    return loft(name, secs, m, ring, cap, sub)


def ellipsoid(name, c, R, abc, m, seg=32, jaw=0.0):
    bpy.ops.mesh.primitive_uv_sphere_add(radius=1, location=(0, 0, 0), segments=seg, ring_count=seg // 2)
    o = bpy.context.object
    o.name = name
    if jaw:   # 아래쪽(턱)을 좁히고 앞으로 조금: 둥근 머리 → 얼굴 윤곽
        for v in o.data.vertices:
            if v.co.z < 0:
                k = -v.co.z
                v.co.x *= 1 - jaw * k * k
                v.co.y = v.co.y * (1 - 0.5 * jaw * k * k) + 0.12 * jaw * k
    M4 = Matrix.Translation(c) @ R.to_4x4() @ Matrix.Diagonal((*abc, 1.0))
    o.data.transform(M4)
    o.data.materials.append(m)
    for p in o.data.polygons:
        p.use_smooth = True
    return o


def build_person(G):
    ct, xt, yt, zt = _frame(G["torso_geom"])      # 몸통 틀: x 옆, y 앞(화면 쪽), z 위
    tw, td, th = G["torso_geom"]["size"]           # 0.17, 0.09, 0.22 (반 치수)
    ch, xh, yh, zh = _frame(G["hip_geom"])
    hw, hd, hh = G["hip_geom"]["size"]

    def T(x, y, z):
        return ct + xt * x + yt * y + zt * z

    # 몸통(티셔츠): 허리 → 가슴 → 어깨 기울기 → 목 밑. 반 치수는 MuJoCo 상자(0.17 × 0.09 × 0.22)에 맞춤
    shirt = [(-th + 0.005, 0.150, 0.088, 0.000), (-0.13, 0.142, 0.082, 0.000), (-0.04, 0.150, 0.086, 0.004),
             (0.06, 0.163, 0.092, 0.010), (0.14, 0.172, 0.088, 0.006), (0.185, 0.172, 0.078, 0.000),
             (0.212, 0.135, 0.064, -0.005), (0.232, 0.060, 0.048, -0.008)]
    loft("shirt_torso", [(T(0, dy, z), xt, yt, rx, ry) for z, rx, ry, dy in shirt], M["shirt"], ring=28)
    # 골반(바지): 상자 hip_geom(0.16 × 0.09 × 0.06) 범위
    def H(x, y, z):
        return ch + xh * x + yh * y + zh * z
    pelvis = [(-hh - 0.010, 0.120, 0.075), (-hh + 0.010, 0.155, 0.090), (0.0, 0.158, 0.092), (hh + 0.03, 0.148, 0.086)]
    loft("pants_pelvis", [(H(0, 0, z), xh, yh, rx, ry) for z, rx, ry in pelvis], M["pants"], ring=28)

    # 다리(바지): 엉덩이 → 무릎 → 발목. 축은 MuJoCo 허벅지·정강이 캡슐 그대로
    for s in ("left", "right"):
        a, b = _ends(G[f"thigh_{s}"])
        hip, knee = (a, b) if (a - ch).length < (b - ch).length else (b, a)
        c, e = _ends(G[f"shin_{s}"])
        top, ankle = (c, e) if (c - knee).length < (e - knee).length else (e, c)
        knee = (knee + top) / 2
        rt = G[f"thigh_{s}"]["size"][0]
        rs = G[f"shin_{s}"]["size"][0]
        hip_in = hip + (hip - ch).normalized() * 0.0 + (ch - hip) * 0.15
        pts = [hip_in, hip.lerp(knee, 0.35), hip.lerp(knee, 0.75), knee, knee.lerp(ankle, 0.3), knee.lerp(ankle, 0.75), ankle]
        rad = [rt + 0.012, rt + 0.006, rt - 0.004, rs + 0.006, rs + 0.006, rs - 0.004, rs - 0.006]
        tube(f"pants_leg_{s}", pts, rad, M["pants"], ring=22)
        # 신발: MuJoCo 상자(0.048 × 0.105 × 0.03) 안에 둥근 신발
        cs, xs, ys, zs = _frame(G[f"shoe_{s}"])
        sw, sl, sh = G[f"shoe_{s}"]["size"]
        S = lambda x, y, z: cs + xs * x + ys * y + zs * z
        prof = [(-sl, 0.030, 0.026, 0.004), (-sl + 0.02, 0.042, 0.030, 0.006), (-0.01, 0.046, 0.030, 0.004),
                (sl - 0.045, 0.048, 0.024, -0.004), (sl - 0.012, 0.036, 0.016, -0.010), (sl, 0.018, 0.010, -0.012)]
        loft(f"shoe_{s}", [(S(0, y, dz), xs, zs, rx, rz) for y, rx, rz, dz in prof], M["shoe"], ring=20)
        tube(f"sock_{s}", [ankle + (ankle - knee).normalized() * -0.01, S(0, -sl + 0.035, 0.012)], [rs - 0.008, 0.036], M["shoe"], ring=16)

    # 팔: 어깨(캡슐 위끝) → 팔꿈치(캡슐 아래끝). 아래팔·손은 그림용
    thighs_flat = abs(_frame(G["thigh_left"])[3].z) < 0.7
    for s, sx in (("left", -1), ("right", 1)):
        a, b = _ends(G[f"arm_{s}_geom"])
        sh, el = (a, b) if (a - T(0, 0, th)).length < (b - T(0, 0, th)).length else (b, a)
        ra = G[f"arm_{s}_geom"]["size"][0]
        if thighs_flat:
            ta, tb = _ends(G[f"thigh_{s}"])
            hip, knee = (ta, tb) if (ta - ch).length < (tb - ch).length else (tb, ta)
            target = hip.lerp(knee, 0.62) + Vector((0, 0, G[f"thigh_{s}"]["size"][0] + 0.03)) - xt * sx * 0.01
            d = (target - el).normalized()
        else:
            d = (-zt + yt * 0.25).normalized()
        wrist = el + d * 0.25
        tube(f"arm_{s}", [sh, sh.lerp(el, 0.5), el, el + d * 0.10, wrist], [ra + 0.002, ra - 0.003, ra - 0.006, ra - 0.008, 0.026], M["skin"], ring=18)
        tube(f"sleeve_{s}", [sh.lerp(T(0, 0, 0.17), 0.3), sh, sh.lerp(el, 0.25), sh.lerp(el, 0.45)], [ra + 0.004, ra + 0.006, ra + 0.006, ra + 0.005],
             M["shirt"], ring=20, cap=False, sub=1)
        # 손: 손바닥(납작) + 엄지
        up = zt if not thighs_flat else Vector((0, 0, 1))
        w = d.cross(up).normalized()
        n = w.cross(d).normalized()
        hc = wrist + d * 0.045
        ellipsoid(f"hand_{s}", hc, Matrix((w, d, n)).transposed(), (0.040, 0.055, 0.016), M["skin"])
        tube(f"thumb_{s}", [wrist + d * 0.015 - w * sx * 0.03, hc + d * 0.015 - w * sx * 0.048], [0.011, 0.009], M["skin"], ring=12, sub=1)

    # 목·머리(머리 틀: MuJoCo 머리 타원체 0.085 × 0.095 × 0.11, 눈은 대역 눈 자리 그대로)
    cn, _, _, zn = _frame(G["neck_geom"])
    hn = G["neck_geom"]["size"][1]
    rn = G["neck_geom"]["size"][0]
    tube("neck", [T(0, -0.005, th + 0.005), cn, cn + zn * (hn + 0.02)], [rn + 0.014, rn + 0.004, rn + 0.002], M["skin"], ring=18)
    chd, xhd, yhd, zhd = _frame(G["head_geom"])
    a, b, c = G["head_geom"]["size"]
    Rh = Matrix((xhd, yhd, zhd)).transposed()
    Hd = lambda x, y, z: chd + xhd * x + yhd * y + zhd * z
    ellipsoid("head", Hd(0, 0, 0.0), Rh, (a, b, c), M["skin"], seg=48, jaw=0.35)
    for sx in (-1, 1):
        ellipsoid(f"ear_{sx}", Hd(sx * (a - 0.003), -0.005, -0.005), Rh, (0.012, 0.022, 0.030), M["skin"])
    # 머리카락: 머리보다 조금 큰 껍데기에서 얼굴·아래 쪽을 지움
    hair = ellipsoid("hair", Hd(0, -0.006, 0.016), Rh, (a + 0.007, b + 0.008, c + 0.004), M["hair"], seg=48)
    bm = bmesh.new()
    bm.from_mesh(hair.data)
    # 평면 두 장으로 깔끔하게 자름: 옆·뒤 머리선(뒤는 목덜미, 앞으로 갈수록 올라감), 이마 머리선
    for n_l, p_l in (((0.0, 0.9, -1.0), (0.0, 0.0, -0.01)), ((0.0, 1.0, -0.8), (0.0, 0.045, 0.075))):
        n_w = (Rh @ Vector(n_l)).normalized()
        bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], dist=1e-6,
                               plane_co=Hd(*p_l), plane_no=n_w, clear_outer=True)
    bm.to_mesh(hair.data)
    bm.free()
    so = hair.modifiers.new("sol", "SOLIDIFY")
    so.thickness = 0.006
    # 눈: 대역 눈 구 자리(흰자 + 검은자), 코
    for nm in ("eye_left", "eye_right"):
        g = G[nm]
        p, r = Vector(g["pos"]), g["size"][0]
        ellipsoid(nm + "_w", p - yhd * 0.004, Rh, (r, r * 0.7, r * 0.75), M["sclera"])
        ellipsoid(nm + "_p", p + yhd * (r * 0.55), Rh, (r * 0.48, r * 0.3, r * 0.48), M["eye"])
    gn = G["nose_geom"]
    pn = Vector(gn["pos"])
    bpy.ops.mesh.primitive_cone_add(vertices=16, radius1=0.014, radius2=0.004, depth=0.028)
    o = bpy.context.object
    o.name = "nose"
    o.data.transform(Matrix.Translation(pn - yhd * 0.006) @ Rh.to_4x4() @ Matrix.Rotation(-math.pi / 2, 4, "X")
                     @ Matrix.Translation((0, 0, 0.012)))
    o.data.materials.append(M["skin"])
    for p in o.data.polygons:
        p.use_smooth = True
    o.modifiers.new("sub", "SUBSURF").levels = 1


def load_pose(key, sensors=True, person=True, wall=False):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    global M
    M = {k: mat(k, *v) for k, v in {
        "wood": ((0.62, 0.42, 0.25), 0.6), "metal": ((0.55, 0.56, 0.58), 0.35, 0.8), "alu": ((0.80, 0.81, 0.83), 0.3, 0.7),
        "joint": ((0.16, 0.17, 0.19), 0.45, 0.3), "cushion": ((0.93, 0.93, 0.92), 0.9), "panel": ((0.12, 0.12, 0.13), 0.5),
        "screen": ((0.02, 0.03, 0.05), 0.15), "floor": ((0.85, 0.85, 0.86), 0.8), "wall": ((0.92, 0.92, 0.90), 0.9),
        "skin": ((0.93, 0.80, 0.68), 0.6)}.items()}
    M["shirt"] = mat("shirt", (0.25, 0.42, 0.62), 0.7)
    M["pants"] = mat("pants", (0.20, 0.22, 0.27), 0.8)
    M["shoe"] = mat("shoe", (0.08, 0.08, 0.09), 0.6)
    M["chair"] = mat("chair", (0.22, 0.23, 0.25), 0.6)
    M["eye"] = mat("eye", (0.05, 0.06, 0.08), 0.3)
    M["sclera"] = mat("sclera", (0.95, 0.95, 0.93), 0.3)
    M["hair"] = mat("hair", (0.12, 0.08, 0.06), 0.7)
    M["skin"] = mat("skin2", (0.90, 0.72, 0.60), 0.55)
    M["lens"] = mat("lens", (0.15, 0.45, 0.95), 0.2, emit=(0.15, 0.45, 0.95))
    M["tof"] = mat("tof", (0.95, 0.20, 0.70), 0.3, emit=(0.95, 0.20, 0.70))
    M["beam"] = mat("beam", (0.95, 0.20, 0.70), 0.5, alpha=0.20)
    M["cambeam"] = mat("cambeam", (0.15, 0.45, 0.95), 0.5, alpha=0.06)
    M["gaze"] = mat("gaze", (0.85, 0.12, 0.12), 0.4, emit=(0.85, 0.12, 0.12))
    setup_world()
    P = POSES[key]
    bpy.ops.wm.obj_import(filepath=str(BL / P["obj"]), forward_axis="Y", up_axis="Z")
    for o in bpy.context.selected_objects:
        o.data.materials.clear()
        o.data.materials.append(pick(o.name.split(".")[0]))
        for poly in o.data.polygons:
            poly.use_smooth = o.name.split(".")[0] not in ("desk_top", "arm_clamp", "monitor_panel", "monitor_screen", "vesa_plate") and "box" not in o.name
        nm = o.name.split(".")[0]
        if nm.startswith("person_") and (not person or not nm.startswith("person_chair")):
            o.hide_render = True   # v2.7: 사람은 build_person()이 새로 만든다(의자만 OBJ 그대로)
        if nm.startswith("person_chair"):
            bev = o.modifiers.new("bev", "BEVEL"); bev.width = 0.012; bev.segments = 3
            for poly in o.data.polygons:
                poly.use_smooth = False
    plane("floor", (0, 0, 0), (6, 6), (0, 0, 0), M["floor"])
    if wall:
        plane("wall", (0, 0.45, 1.0), (6, 2), (math.radians(90), 0, 0), M["wall"])
    if sensors:
        for sn, s in P["sensors"].items():
            if sn == "clamp_cam":
                cone(s["pos"], s["dir"], 0.22, 0.08, M["cambeam"], "cam_beam")
                continue
            sphere(s["pos"], 0.008, M["tof"], sn)
            cone(s["pos"], s["dir"], 0.30, 0.30 * math.tan(math.radians(13.5)), M["beam"], sn + "_beam")
    if person:
        e, f = Vector(P["eye_center"]), Vector(P["head_forward"]).normalized()
        build_person(P["person"])
        cylinder_between(e, e + f * (Vector(P["monitor_center"]) - e).length, 0.003, M["gaze"], "gaze")  # 시선선(머리 정면, 눈 가운데에서)
    return P


def camera(loc, look, lens=35):
    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    cam.data.lens = lens
    cam.location = loc
    d = Vector(look) - Vector(loc)
    cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    bpy.context.scene.collection.objects.link(cam)
    bpy.context.scene.camera = cam


def render(path):
    bpy.context.scene.render.filepath = str(path)
    bpy.ops.render.render(write_still=True)
    print("saved", path)


def main():
    look = Vector((-0.12, 0.0, 1.12))
    for key in ("seated", "lean_forward", "reclined", "standing", "portrait"):
        load_pose(key)
        camera((-1.75, 1.75, 2.15), look, lens=28)   # 3/4 뒤쪽 왼옆(팔 쪽)에서 비스듬히
        render(OUT / f"pose_{key}.png")
        camera((-2.9, -0.20, 1.15), (0.0, -0.20, 1.05), lens=30)  # 옆(팔 쪽 −x)
        render(OUT / f"side_{key}.png")
    # 센서 근접: 서기, 모니터 아래 뒤쪽에서(사람 보이게 조금 멀리)
    P = load_pose("standing")
    c = Vector(P["monitor_center"])
    camera((c.x + 0.85, c.y + 0.75, c.z - 0.45), (c.x, c.y - 0.05, c.z - 0.25), lens=35)
    render(OUT / "sensors_closeup.png")
    # 기대 눕기 옆 시점(+x에서 −x를 봄, 사람 쪽)
    P = load_pose("reclined")
    e, c = Vector(P["eye_center"]), Vector(P["monitor_center"])
    mid = (e + c) / 2
    camera((mid.x + 2.2, mid.y, mid.z - 0.05), (mid.x, mid.y, mid.z - 0.15), lens=38)
    render(OUT / "recline_side.png")


main()
