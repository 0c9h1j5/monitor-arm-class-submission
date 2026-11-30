"""데스커형 전동 6관절 모니터암 렌더 (Blender 5.x, EEVEE).

docs/blender/geometry.json · poses.json(scripts/export_blender.py 결과)만 읽어서
부품을 같은 치수의 원시 형상(상자·원통·캡슐)으로 다시 만들고, 재질·조명·사람
마네킹·라벨을 붙여 docs/blender/renders/ 에 그림과 영상을 쓴다.

    /opt/homebrew/bin/blender -b --factory-startup -P scripts/blender_render.py -- [옵션]

옵션
    --only a,b,...   check,product,joints,internal,poses,grid,anim_recline,anim_pivot 중 일부만
    --quick          해상도 1/2·샘플 적게(확인용)
    --scale N        해상도 배율 % (기본 100)
    --out DIR        출력 폴더(기본 docs/blender/renders)

장면 좌표는 내보내기 그대로다(m, Z 위, 사용자 −Y, 벽 +Y). 애니메이션은 자세 두 개의
부품 위치를 그냥 섞지 않고, 몸통(body) 사슬을 따라 부모 기준 상대 변환을 "고정점
둘레 회전"(회전 관절)으로 보간해 관절 공간 직선 보간과 같게 만든다.
"""

import json
import math
import os
import sys
import time

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

# ---------------------------------------------------------------- 인자·경로
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []


def _arg(name, default=None):
    if name in argv:
        i = argv.index(name)
        return argv[i + 1] if i + 1 < len(argv) and not argv[i + 1].startswith("--") else True
    return default


QUICK = bool(_arg("--quick", False))
SCALE = int(_arg("--scale", 50 if QUICK else 100))
OUT = os.path.abspath(_arg("--out", os.path.join(ROOT, "docs", "blender", "renders")))
ALL_JOBS = ["check", "product", "joints", "internal", "poses", "grid", "anim_recline", "anim_pivot"]
ONLY = _arg("--only", None)
JOBS = ONLY.split(",") if isinstance(ONLY, str) else ALL_JOBS
os.makedirs(OUT, exist_ok=True)

GEO = json.load(open(os.path.join(ROOT, "docs", "blender", "geometry.json")))
POSES = json.load(open(os.path.join(ROOT, "docs", "blender", "poses.json")))
PARTS = GEO["parts"]
POSE_NAMES = ["seated", "lean_forward", "reclined", "standing", "portrait"]
POSE_KO = {
    "seated": "앉기",
    "lean_forward": "숙이기 — 목표의 42%에서 정지 · 거북목 경고",
    "reclined": "기대 눕기",
    "standing": "서기 (모션데스크 없음)",
    "portrait": "세로 피벗 90°",
}
JOINTS = [  # (관절 키, 표시 이름, 하우징 부품)
    ("j1_base_yaw", "J1 베이스 선회", "base_pedestal"),
    ("j2_elbow_yaw", "J2 팔꿈치 선회", "j2_hub"),
    ("j3_lift_pitch", "J3 평행사변형 승강", "j3_housing"),
    ("j4_swivel_yaw", "J4 머리 스위블", "head_post_geom"),
    ("j5_tilt_pitch", "J5 틸트", "j5_housing"),
    ("j6_pivot_roll", "J6 피벗(가로↔세로)", "j6_housing"),
]
JOINT_COL = [(0.90, 0.30, 0.20), (0.95, 0.60, 0.10), (0.20, 0.65, 0.30),
             (0.15, 0.55, 0.90), (0.55, 0.35, 0.85), (0.90, 0.25, 0.60)]
BODY_PARENT = {  # 몸통 사슬(평행사변형: 끝판 head_post는 위 막대 j3_lift에 매달림)
    "j1_link": "arm_base", "j2_link": "j1_link", "j3_lift": "j2_link",
    "head_post": "j3_lift", "j4_swivel": "head_post", "j5_tilt": "j4_swivel",
    "monitor_mount": "j5_tilt", "webcam_unit": "monitor_mount",
}
BODY_ORDER = ["arm_base", "j1_link", "j2_link", "j3_lift", "head_post", "j4_swivel",
              "j5_tilt", "monitor_mount", "webcam_unit"]
FONT_PATH = "/System/Library/Fonts/AppleSDGothicNeo.ttc"
TIMES = {}

# ---------------------------------------------------------------- 장면 초기화
scene = bpy.context.scene
for o in list(bpy.data.objects):
    bpy.data.objects.remove(o, do_unlink=True)
scene.render.engine = "BLENDER_EEVEE"
ee = scene.eevee
ee.taa_render_samples = 16 if QUICK else 64
for k, v in (("use_raytracing", True), ("use_shadows", True), ("shadow_ray_count", 2),
             ("shadow_step_count", 8), ("use_fast_gi", True)):
    if hasattr(ee, k):
        setattr(ee, k, v)
scene.view_settings.view_transform = "Standard"
scene.view_settings.look = "None"
scene.render.film_transparent = False
world = bpy.data.worlds.new("studio")
scene.world = world
world.use_nodes = True
bg = world.node_tree.nodes["Background"]
bg.inputs[0].default_value = (0.92, 0.93, 0.94, 1)
bg.inputs[1].default_value = 0.30
FONT = bpy.data.fonts.load(FONT_PATH)


def coll(name):
    c = bpy.data.collections.get(name) or bpy.data.collections.new(name)
    if c.name not in scene.collection.children:
        scene.collection.children.link(c)
    return c


# ---------------------------------------------------------------- 재질
def mat(name, color, rough=0.5, metal=0.0, emit=None, emit_s=1.0, alpha=1.0, coat=0.0):
    m = bpy.data.materials.get(name)
    if m:
        return m
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    p = nt.nodes["Principled BSDF"]
    p.inputs["Base Color"].default_value = (*color, 1)
    p.inputs["Roughness"].default_value = rough
    p.inputs["Metallic"].default_value = metal
    if coat:
        p.inputs["Coat Weight"].default_value = coat
    if emit is not None:
        p.inputs["Emission Color"].default_value = (*emit, 1)
        p.inputs["Emission Strength"].default_value = emit_s
    if alpha < 1:
        p.inputs["Alpha"].default_value = alpha
        m.surface_render_method = "BLENDED"
        m.use_transparency_overlap = True
    m.diffuse_color = (*color, alpha)
    return m


def flat(name, color, alpha=1.0):
    """빛과 상관없이 그 색 그대로 나오는 재질(라벨·화살표·화면)."""
    m = bpy.data.materials.get(name)
    if m:
        return m
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs[0].default_value = (*color, 1)
    if alpha < 1:
        tr = nt.nodes.new("ShaderNodeBsdfTransparent")
        mix = nt.nodes.new("ShaderNodeMixShader")
        mix.inputs[0].default_value = alpha
        nt.links.new(tr.outputs[0], mix.inputs[1])
        nt.links.new(em.outputs[0], mix.inputs[2])
        nt.links.new(mix.outputs[0], out.inputs[0])
        m.surface_render_method = "BLENDED"
    else:
        nt.links.new(em.outputs[0], out.inputs[0])
    return m


M = {
    "white": mat("matte_white", (0.88, 0.88, 0.87), rough=0.72),
    "alu": mat("aluminum", (0.80, 0.81, 0.82), rough=0.36, metal=1.0),
    "alu_dark": mat("aluminum_dark", (0.42, 0.43, 0.45), rough=0.35, metal=1.0),
    "black": mat("black_panel", (0.03, 0.03, 0.035), rough=0.35),
    "monitor": mat("monitor_back", (0.07, 0.07, 0.075), rough=0.45),
    "screen": mat("screen", (0.01, 0.012, 0.02), rough=0.08, emit=(0.16, 0.24, 0.36), emit_s=0.6),
    "screen_warn": mat("screen_warn", (0.02, 0.01, 0.0), rough=0.08, emit=(0.95, 0.45, 0.08), emit_s=1.2),
    "lens": mat("lens", (0.02, 0.03, 0.06), rough=0.05),
    "desk": mat("desk_oak", (0.74, 0.62, 0.48), rough=0.5),
    "desk_leg": mat("desk_leg", (0.90, 0.90, 0.89), rough=0.45),
    "floor": mat("studio_floor", (0.83, 0.84, 0.85), rough=0.9),
    "person": mat("mannequin", (0.60, 0.64, 0.70), rough=0.6),
    "chair": mat("chair", (0.30, 0.31, 0.33), rough=0.6),
    "ghost": mat("ghost_shell", (0.95, 0.95, 0.96), rough=0.3, alpha=0.16),
    "ghost_bar": mat("ghost_bar", (0.75, 0.80, 0.86), rough=0.3, metal=0.3, alpha=0.30),
    "cushion": mat("poron_cushion", (0.87, 0.87, 0.86), rough=0.82),  # 제품 컷: 하우징과 같은 무광 흰색 계열
    "ghost_cush": mat("ghost_cushion", (0.55, 0.35, 0.80), rough=0.9, alpha=0.22),
    "motor": mat("module_motor", (0.78, 0.45, 0.18), rough=0.35, metal=0.8),
    "reducer": mat("module_harmonic", (0.20, 0.52, 0.68), rough=0.35, metal=0.6),
    "brake": mat("module_brake", (0.70, 0.10, 0.12), rough=0.45),
    "spring": mat("gas_spring", (0.20, 0.72, 0.35), rough=0.3, metal=0.4),
    "cable": mat("cable", (0.98, 0.55, 0.05), rough=0.5, emit=(0.98, 0.55, 0.05), emit_s=0.25),
}


def part_material(name):
    if name.startswith("desk_leg"):
        return M["desk_leg"]
    if name == "desk_top":
        return M["desk"]
    if name.startswith("cush_"):
        return M["cushion"]
    if name in ("lower_arm", "head_arm", "lift_bar_top", "lift_bar_top_a", "lift_bar_top_b",
                "lift_bar_bottom", "arm_clamp"):
        return M["alu"]
    if name == "lift_actuator":
        return M["alu_dark"]
    if name in ("base_cam_panel",):
        return M["black"]
    if name in ("clamp_cam_lens", "webcam_lens_geom"):
        return M["lens"]
    if name == "monitor_panel":
        return M["monitor"]
    if name == "monitor_screen":
        return M["screen"]
    if name in ("webcam_body",):
        return M["monitor"]
    if name == "vesa_plate":
        return M["alu_dark"]
    return M["white"]  # 허브·하우징·기둥·베이스


# ---------------------------------------------------------------- 형상 도우미
def link(obj, c=None):
    (c or scene.collection).objects.link(obj)
    return obj


def mesh_obj(name, verts, faces, material=None, c=None, smooth=False):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], faces)
    me.update()
    if smooth:
        me.shade_smooth()
    o = bpy.data.objects.new(name, me)
    if material:
        me.materials.append(material)
    return link(o, c)


def box_mesh(name, hx, hy, hz, material=None, c=None, bevel=0.0, cap=0.45, seg=4):
    v = [(sx * hx, sy * hy, sz * hz) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    f = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    o = mesh_obj(name, v, f, material, c)
    if bevel > 0:
        b = o.modifiers.new("bevel", "BEVEL")
        b.width = min(bevel, cap * min(hx, hy, hz))
        b.segments = seg
        b.limit_method = "NONE"
        o.data.shade_smooth()
        o.modifiers.new("wn", "WEIGHTED_NORMAL").keep_sharp = True
    return o


def cyl_mesh(name, r, hz, material=None, c=None, n=48, bevel=0.0, z0=None, z1=None):
    z0 = -hz if z0 is None else z0
    z1 = hz if z1 is None else z1
    v = []
    for z in (z0, z1):
        for i in range(n):
            a = 2 * math.pi * i / n
            v.append((r * math.cos(a), r * math.sin(a), z))
    f = [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n))]
    f += [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
    o = mesh_obj(name, v, f, material, c)
    if bevel > 0:
        b = o.modifiers.new("bevel", "BEVEL")
        b.width = min(bevel, 0.45 * r, 0.45 * (z1 - z0))
        b.segments = 6
        b.limit_method = "ANGLE"
        b.angle_limit = math.radians(50)
    o.data.shade_smooth()
    if bevel > 0:
        o.modifiers.new("wn", "WEIGHTED_NORMAL").keep_sharp = True
    else:
        o.data.shade_smooth_by_angle(angle=math.radians(40)) if hasattr(o.data, "shade_smooth_by_angle") else None
    return o


def capsule_mesh(name, r, hz, material=None, c=None, n=32, rings=8):
    v, f = [], []
    profile = []  # (z, radius)
    for i in range(rings + 1):
        a = -math.pi / 2 + (math.pi / 2) * i / rings
        profile.append((-hz + r * math.sin(a), r * math.cos(a)))
    for i in range(rings + 1):
        a = (math.pi / 2) * i / rings
        profile.append((hz + r * math.sin(a), r * math.cos(a)))
    for z, rr in profile:
        for j in range(n):
            t = 2 * math.pi * j / n
            v.append((rr * math.cos(t), rr * math.sin(t), z))
    for i in range(len(profile) - 1):
        for j in range(n):
            a, b = i * n + j, i * n + (j + 1) % n
            f.append((a, b, b + n, a + n))
    o = mesh_obj(name, v, f, material, c, smooth=True)
    return o


def sphere_mesh(name, r, material=None, c=None, n=32, rings=16):
    v, f = [], []
    for i in range(rings + 1):
        th = math.pi * i / rings
        for j in range(n):
            ph = 2 * math.pi * j / n
            v.append((r * math.sin(th) * math.cos(ph), r * math.sin(th) * math.sin(ph), r * math.cos(th)))
    for i in range(rings):
        for j in range(n):
            a, b = i * n + j, i * n + (j + 1) % n
            f.append((a, a + n, b + n, b))
    return mesh_obj(name, v, f, material, c, smooth=True)


def cone_mesh(name, r, h, material=None, c=None, n=24):
    v = [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n), 0) for i in range(n)]
    v.append((0, 0, h))
    f = [tuple(range(n - 1, -1, -1))] + [(i, (i + 1) % n, n) for i in range(n)]
    o = mesh_obj(name, v, f, material, c)
    return o


def frame_from_z(z, x_hint=Vector((1, 0, 0))):
    z = z.normalized()
    if abs(z.dot(x_hint)) > 0.95:
        x_hint = Vector((0, 1, 0))
    x = (x_hint - z * z.dot(x_hint)).normalized()
    y = z.cross(x)
    return Matrix((x, y, z)).transposed()


def place_between(o, a, b, x_hint=Vector((1, 0, 0)), sx=1.0, sy=1.0):
    """원점 가운데 Z축 길이 1짜리 형상을 a→b 사이에 놓는다."""
    a, b = Vector(a), Vector(b)
    d = b - a
    R = frame_from_z(d, x_hint)
    o.matrix_world = Matrix.Translation((a + b) / 2) @ R.to_4x4() @ Matrix.Diagonal((sx, sy, d.length, 1))


def text_obj(name, body, size, color, c=None, align="LEFT"):
    cu = bpy.data.curves.new(name, "FONT")
    cu.body = body
    cu.font = FONT
    cu.size = size
    cu.align_x = align
    cu.align_y = "CENTER"
    o = bpy.data.objects.new(name, cu)
    cu.materials.append(flat("txt_%s" % name, color))
    o.visible_shadow = False
    return link(o, c)


# ---------------------------------------------------------------- 팔·책상 부품
C_ARM = coll("arm_desk")
PART_OBJ = {}
for name, p in PARTS.items():
    s = p["size_m"]
    m = part_material(name)
    if p["type"] == "box":
        bev = 0.0015 if name.startswith("desk") else min(0.006, 0.4 * min(s))
        if name in ("monitor_screen", "base_cam_panel"):
            bev = 0.0
        if name in ("lower_arm", "head_arm"):  # 데스커식 납작한 알루미늄 압출: 긴 모서리를 크게 굴림
            o = box_mesh(name, s[0], s[1], s[2], m, C_ARM, bevel=0.6 * min(s), cap=0.95, seg=8)
        elif name == "base_housing":
            o = box_mesh(name, s[0], s[1], s[2], m, C_ARM, bevel=0.012, seg=6)
        else:
            o = box_mesh(name, s[0], s[1], s[2], m, C_ARM, bevel=bev)
    elif p["type"] == "cylinder":
        bev = 0.0 if name in ("clamp_cam_lens", "webcam_lens_geom") else min(0.014, 0.3 * s[0], 0.35 * s[1])
        o = cyl_mesh(name, s[0], s[1], m, C_ARM, bevel=bev)
    else:
        o = capsule_mesh(name, s[0], s[1], m, C_ARM)
    o.rotation_mode = "QUATERNION"
    PART_OBJ[name] = o


def part_matrix(name, pose):
    q = PARTS[name]["poses"][pose]
    return Matrix.Translation(q["pos"]) @ Quaternion(q["quat_wxyz"]).to_matrix().to_4x4()


def set_arm_pose(pose):
    for name, o in PART_OBJ.items():
        o.matrix_world = part_matrix(name, pose)
    set_screen(pose)


# ---------------------------------------------------------------- 관절 공간 보간
BODY_PARTS = {}
for name, p in PARTS.items():
    BODY_PARTS.setdefault(p["body"], []).append(name)


def body_frame(body, pose):
    return part_matrix(BODY_PARTS[body][0], pose)


def _np(m):
    return np.array([[m[i][j] for j in range(4)] for i in range(4)])


def make_interp(p0, p1):
    """자세 p0→p1 몸통별 상대 회전(고정점 a 둘레)을 미리 구해 둔다."""
    info = {}
    for body in BODY_ORDER[1:]:
        par = BODY_PARENT[body]
        rel0 = body_frame(par, p0).inverted() @ body_frame(body, p0)
        rel1 = body_frame(par, p1).inverted() @ body_frame(body, p1)
        D = rel1 @ rel0.inverted()
        q = D.to_quaternion()
        axis, ang = q.to_axis_angle()
        Q = _np(D)[:3, :3]
        t = _np(D)[:3, 3]
        a, res, *_ = np.linalg.lstsq(np.eye(3) - Q, t, rcond=None)
        resid = float(np.linalg.norm((np.eye(3) - Q) @ a - t))
        info[body] = (rel0, Vector(axis), ang, Vector(a), resid)
    return info


def interp_frames(p0, p1, s, info):
    B = {"arm_base": body_frame("arm_base", p0), "desk": body_frame("desk", p0)}
    for body in BODY_ORDER[1:]:
        rel0, axis, ang, a, _ = info[body]
        R = Matrix.Rotation(ang * s, 4, axis)
        Ds = Matrix.Translation(a) @ R @ Matrix.Translation(-a)
        B[body] = B[BODY_PARENT[body]] @ Ds @ rel0
    out = {}
    for name, p in PARTS.items():
        b = p["body"]
        out[name] = B[b] @ body_frame(b, p0).inverted() @ part_matrix(name, p0)
    return out


# ---------------------------------------------------------------- 화면 글자(경고)
# 숙이기: 화면 위쪽에 주황 경고 배너(모니터 화면 좌표, 화면은 −Y를 봄)
BANNER = box_mesh("warn_banner", 0.285, 0.0005, 0.062, flat("banner", (0.98, 0.55, 0.08)), C_ARM)
BANNER.parent = PART_OBJ["monitor_screen"]
BANNER.matrix_parent_inverse = Matrix.Identity(4)
BANNER.location = (0, -0.0016, 0.098)
BANNER.visible_shadow = False
SCREEN_TXT = text_obj("screen_warning", "거북목 경고\n조금 물러나 앉으세요", 0.046, (0.12, 0.06, 0.0), C_ARM, align="CENTER")
SCREEN_TXT.parent = PART_OBJ["monitor_screen"]
SCREEN_TXT.matrix_parent_inverse = Matrix.Identity(4)
SCREEN_TXT.location = (0, -0.0025, 0.104)
SCREEN_TXT.rotation_euler = (math.radians(90), 0, 0)
SCREEN_TXT.data.align_y = "CENTER"


def set_screen(pose):
    warn = pose == "lean_forward"
    SCREEN_TXT.hide_render = not warn
    BANNER.hide_render = not warn


# ---------------------------------------------------------------- 스튜디오(배경·조명)
C_STUDIO = coll("studio")


def build_cyc():
    prof = [(-6.0, 0.0)]
    R, wall = 1.2, 3.2
    for i in range(13):
        a = (math.pi / 2) * i / 12
        prof.append((wall - R + R * math.sin(a), R - R * math.cos(a)))
    prof.append((wall, 6.0))
    W = 8.0
    v, f = [], []
    for (y, z) in prof:
        v += [(-W, y, z), (W, y, z)]
    for i in range(len(prof) - 1):
        f.append((2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2))
    o = mesh_obj("cyc", v, f, M["floor"], C_STUDIO, smooth=True)
    return o


CYC = build_cyc()
RIG = bpy.data.objects.new("light_rig", None)
link(RIG, C_STUDIO)


def area(name, loc, size, power, color=(1, 1, 1)):
    ld = bpy.data.lights.new(name, "AREA")
    ld.shape = "DISK"
    ld.size = size
    ld.energy = power
    ld.color = color
    o = bpy.data.objects.new(name, ld)
    link(o, C_STUDIO)
    o.parent = RIG
    o.location = loc
    d = Vector((0, 0, 1.0)) - Vector(loc)
    o.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    return o


# 리그 기준: 카메라가 −Y 쪽에서 +Y를 본다고 두고 놓은 빛(키·필·림·위)
area("key", (-2.2, -2.4, 3.0), 2.4, 140, (1.0, 0.98, 0.95))
area("fill", (2.6, -1.6, 1.6), 3.0, 45, (0.95, 0.97, 1.0))
area("rim", (0.8, 2.6, 2.8), 1.6, 80)
area("top", (0.0, 0.0, 3.6), 3.0, 50)


def aim_studio(cam_loc, target):
    d = Vector(target) - Vector(cam_loc)
    yaw = math.atan2(d.y, d.x) - math.pi / 2
    CYC.rotation_euler = (0, 0, yaw)
    CYC.location = (target[0], target[1], 0)
    RIG.rotation_euler = (0, 0, yaw)
    RIG.location = (target[0], target[1], 0)


# ---------------------------------------------------------------- 카메라
CAM = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
link(CAM, C_STUDIO)
scene.camera = CAM
CAM.data.clip_start = 0.01
CAM.data.clip_end = 50


def set_camera(loc, target, lens=50, res=(1920, 1200)):
    CAM.location = loc
    CAM.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    CAM.data.lens = lens
    CAM.data.sensor_fit = "HORIZONTAL"
    CAM.data.sensor_width = 36
    scene.render.resolution_x, scene.render.resolution_y = res
    scene.render.resolution_percentage = SCALE
    aim_studio(loc, target)
    bpy.context.view_layer.update()


# ---------------------------------------------------------------- 사람 마네킹·의자
C_HUMAN = coll("human")


def human_points(pose):
    e = Vector(POSES[pose]["eye_center"])
    P = {}
    if pose in ("seated", "portrait"):
        P.update(head=e + Vector((0, -0.08, 0.03)), neck=(0, -0.585, 1.13), sh=(0, -0.61, 1.06),
                 hip=(0, -0.66, 0.53), el=(0.22, -0.55, 0.81), ha=(0.17, -0.30, 0.75),
                 kn=(0.10, -0.24, 0.53), an=(0.10, -0.22, 0.09), to=(0.10, -0.10, 0.03))
        ch = dict(seat=(0, -0.68, 0.45), back0=(0, -0.92, 0.52), back1=(0, -0.95, 1.02))
    elif pose == "lean_forward":
        P.update(head=e + Vector((0, -0.075, 0.02)), neck=(0, -0.42, 1.10), sh=(0, -0.50, 1.03),
                 hip=(0, -0.66, 0.53), el=(0.22, -0.38, 0.81), ha=(0.17, -0.20, 0.75),
                 kn=(0.10, -0.24, 0.53), an=(0.10, -0.22, 0.09), to=(0.10, -0.10, 0.03))
        ch = dict(seat=(0, -0.68, 0.45), back0=(0, -0.92, 0.52), back1=(0, -0.95, 1.02))
    elif pose == "reclined":
        P.update(head=e + Vector((0, -0.075, 0.02)), neck=(0, -0.845, 0.945), sh=(0, -0.87, 0.875),
                 hip=(0, -0.58, 0.50), el=(0.23, -0.76, 0.68), ha=(0.15, -0.55, 0.60),
                 kn=(0.10, -0.18, 0.48), an=(0.10, -0.02, 0.10), to=(0.10, 0.09, 0.05))
        ch = dict(seat=(0, -0.64, 0.43), back0=(0, -0.85, 0.50), back1=(0, -1.12, 0.98))
    else:  # standing
        P.update(head=e + Vector((0, -0.075, 0.025)), neck=(0, -0.595, 1.49), sh=(0, -0.61, 1.42),
                 hip=(0, -0.62, 0.93), el=(0.24, -0.58, 1.13), ha=(0.24, -0.50, 0.88),
                 kn=(0.10, -0.60, 0.50), an=(0.10, -0.62, 0.08), to=(0.10, -0.50, 0.03))
        ch = dict(seat=(0, -1.45, 0.45), back0=(0, -1.69, 0.52), back1=(0, -1.72, 1.02))
    P = {k: Vector(v) for k, v in P.items()}
    for side, sg in (("l", -1), ("r", 1)):
        P["sh_" + side] = P["sh"] + Vector((0.19 * sg, 0, -0.02))
        P["hp_" + side] = P["hip"] + Vector((0.09 * sg, 0, 0))
        for k in ("el", "ha", "kn", "an", "to"):
            P[k + "_" + side] = Vector((P[k].x * sg, P[k].y, P[k].z))
    P.update({k: Vector(v) for k, v in ch.items()})
    return P


SEGS = [("torso", "hip", "sh", 0.115, 1.4), ("neck_s", "sh", "neck", 0.042, 1.0)]
for sd in ("l", "r"):
    SEGS += [("uarm_" + sd, "sh_" + sd, "el_" + sd, 0.042, 1), ("farm_" + sd, "el_" + sd, "ha_" + sd, 0.034, 1),
             ("thigh_" + sd, "hp_" + sd, "kn_" + sd, 0.066, 1), ("shin_" + sd, "kn_" + sd, "an_" + sd, 0.048, 1),
             ("foot_" + sd, "an_" + sd, "to_" + sd, 0.036, 1)]
BALLS = [("head", "head", 0.098), ("pelvis", "hip", 0.12)] + [
    (k + "_" + sd + "_b", k + "_" + sd, r) for sd in ("l", "r")
    for k, r in (("sh", 0.05), ("el", 0.04), ("ha", 0.038), ("kn", 0.062), ("an", 0.046), ("hp", 0.066))]
HUMAN = {}
for nm, a, b, r, xs in SEGS:
    o = cyl_mesh("h_" + nm, 1.0, 0.5, M["person"], C_HUMAN, n=24)
    HUMAN[nm] = (o, "seg", a, b, r, xs)
for nm, k, r in BALLS:
    o = sphere_mesh("h_" + nm, r, M["person"], C_HUMAN)
    HUMAN[nm] = (o, "ball", k, None, r, 1)
CHAIR = {
    "seat": box_mesh("chair_seat", 0.5, 0.5, 0.5, M["chair"], C_HUMAN, bevel=0.0),
    "back": box_mesh("chair_back", 0.5, 0.5, 0.5, M["chair"], C_HUMAN, bevel=0.0),
    "post": cyl_mesh("chair_post", 1.0, 0.5, M["alu_dark"], C_HUMAN, n=16),
    "base": cyl_mesh("chair_base", 0.30, 0.015, M["alu_dark"], C_HUMAN, n=40),
}


def apply_human(P, frame=None):
    for nm, (o, kind, a, b, r, xs) in HUMAN.items():
        o.rotation_mode = "QUATERNION"
        if kind == "seg":
            place_between(o, P[a], P[b], sx=r * xs, sy=r)
        else:
            o.matrix_world = Matrix.Translation(P[a]) @ (Matrix.Diagonal((1, 1, 1.12, 1)) if nm == "head" else Matrix.Identity(4))
        if frame is not None:
            o.keyframe_insert("location", frame=frame)
            o.keyframe_insert("rotation_quaternion", frame=frame)
            o.keyframe_insert("scale", frame=frame)
    seat = P["seat"]
    sb = seat + Vector((0, -0.23, 0))
    sf = seat + Vector((0, 0.23, 0))
    place_between(CHAIR["seat"], sb, sf, sx=0.48, sy=0.06)
    place_between(CHAIR["back"], P["back0"], P["back1"], sx=0.44, sy=0.05)
    place_between(CHAIR["post"], Vector((seat.x, seat.y, 0.03)), seat - Vector((0, 0, 0.03)), sx=0.025, sy=0.025)
    CHAIR["base"].matrix_world = Matrix.Translation((seat.x, seat.y, 0.03))
    for o in CHAIR.values():
        o.rotation_mode = "QUATERNION"
        if frame is not None:
            for k in ("location", "rotation_quaternion", "scale"):
                o.keyframe_insert(k, frame=frame)


def show(c, visible):
    for o in c.objects:
        o.hide_render = not visible
    c.hide_render = not visible


def chair_visible(v):
    for o in CHAIR.values():
        o.hide_render = not v


# ---------------------------------------------------------------- 화면 위 라벨(HUD)
C_HUD = coll("hud")
HUD_D = 0.1  # 카메라 앞 깊이(m)


def hud_clear():
    for o in list(C_HUD.objects):
        bpy.data.objects.remove(o, do_unlink=True)


def hud_frame():
    fr = CAM.data.view_frame(scene=scene)  # 카메라 좌표, z<0
    xs = [v.x for v in fr]
    ys = [v.y for v in fr]
    z = fr[0].z
    k = HUD_D / -z
    return min(xs) * k, max(xs) * k, min(ys) * k, max(ys) * k


def hud_uv(u, v):
    x0, x1, y0, y1 = hud_frame()
    return Vector((x0 + (x1 - x0) * u, y0 + (y1 - y0) * v, -HUD_D))


def hud_project(p_world):
    pc = CAM.matrix_world.inverted() @ Vector(p_world)
    return pc * (HUD_D / -pc.z)


def hud_unit():
    x0, x1, y0, y1 = hud_frame()
    return (y1 - y0)  # 화면 높이 = 1


def hud_add(o, local, dz=0.0):
    o.parent = CAM
    o.matrix_parent_inverse = Matrix.Identity(4)
    o.location = local + Vector((0, 0, dz))
    o.visible_shadow = False
    if o.name not in C_HUD.objects:
        for c in o.users_collection:
            c.objects.unlink(o)
        C_HUD.objects.link(o)
    return o


def hud_text(body, u, v, size, color, align="LEFT"):
    t = text_obj("hud_t", body, size * hud_unit(), color, C_HUD, align)
    return hud_add(t, hud_uv(u, v))


def hud_rect(local_center, w, h, color, dz=-0.0004, name="hud_r"):
    o = box_mesh(name, w / 2, h / 2, 1e-6, flat("rect_%s" % str(color), color), C_HUD)
    return hud_add(o, local_center, dz)


def hud_line(a, b, width, color, dz=-0.0002):
    d = (b - a)
    n = Vector((-d.y, d.x, 0)).normalized() * width / 2
    v = [a - n, a + n, b + n, b - n]
    o = mesh_obj("hud_l", [(p.x, p.y, 0) for p in v], [(0, 1, 2, 3)], flat("line_%s" % str(color), color), C_HUD)
    return hud_add(o, Vector((0, 0, -HUD_D)), dz)


def hud_dot(p, r, color, dz=-0.0001):
    n = 24
    v = [(p.x + r * math.cos(2 * math.pi * i / n), p.y + r * math.sin(2 * math.pi * i / n), 0) for i in range(n)]
    o = mesh_obj("hud_d", v, [tuple(range(n))], flat("line_%s" % str(color), color), C_HUD)
    return hud_add(o, Vector((0, 0, -HUD_D)), dz)


def text_size(o):
    bpy.context.view_layer.update()
    return o.dimensions.x, o.dimensions.y


def hud_title(title, sub=None):
    U = hud_unit()
    t = hud_text(title, 0.025, 0.955, 0.036, (0.12, 0.13, 0.15))
    if sub:
        hud_text(sub, 0.025, 0.912, 0.024, (0.30, 0.32, 0.36))
    return t


def callouts(items, umargin=0.02, label_w=0.25, top=0.84, bottom=0.08):
    """items: (제목, 부제, 앵커 월드좌표, 색). 앵커 화면 위치로 왼/오른쪽을 나누고 세로 순서대로 겹치지 않게 늘어놓는다."""
    U = hud_unit()
    x0, x1, y0, y1 = hud_frame()
    W = x1 - x0
    proj = [(it, hud_project(it[2])) for it in items]
    cx = (x0 + x1) / 2
    side_of = lambda it, pa: (it[4] if len(it) > 4 else ("L" if pa.x < cx else "R"))
    left = sorted([(it[:4], pa) for it, pa in proj if side_of(it, pa) == "L"], key=lambda p: -p[1].y)
    right = sorted([(it[:4], pa) for it, pa in proj if side_of(it, pa) == "R"], key=lambda p: -p[1].y)
    for side, group in (("L", left), ("R", right)):
        n = len(group)
        if not n:
            continue
        for i, ((title, sub, anchor, col), pa) in enumerate(group):
            # 앵커 높이 근처에 두되 서로 0.11 이상 떨어지게
            want = (pa.y - y0) / U
            group[i] = (title, sub, anchor, col, pa, want)
        slots = []
        gap = 0.115
        for g in group:
            v = min(top, g[5]) if not slots else min(slots[-1] - gap, g[5] + 0.0)
            slots.append(v)
        # 아래로 넘치면 위로 밀어 올림
        if slots and slots[-1] < bottom:
            shift = bottom - slots[-1]
            slots = [min(top, s + shift) for s in slots]
            for j in range(1, len(slots)):
                slots[j] = min(slots[j], slots[j - 1] - gap)
        for (title, sub, anchor, col, pa, want), v in zip(group, slots):
            u = umargin if side == "L" else 1 - umargin - label_w
            p_title = hud_uv(u + 0.012, v + 0.018)
            t1 = hud_add(text_obj("hud_t", title, 0.026 * U, (0.10, 0.11, 0.13), C_HUD), p_title)
            t2 = hud_add(text_obj("hud_s", sub, 0.019 * U, (0.30, 0.32, 0.36), C_HUD), hud_uv(u + 0.012, v - 0.022))
            w = max(text_size(t1)[0], text_size(t2)[0]) + 0.024 * U
            box_l = hud_uv(u, v).x
            if side == "R":
                box_l = hud_uv(1 - umargin, v).x - w
                t1.location.x = box_l + 0.012 * U
                t2.location.x = box_l + 0.012 * U
            h = 0.085 * U
            c = Vector((box_l + w / 2, hud_uv(0, v).y, -HUD_D))
            hud_rect(c, w, h, (1, 1, 1), name="hud_box")
            hud_rect(Vector((box_l + 0.003 * U, c.y, -HUD_D)), 0.006 * U, h, col, dz=-0.0003)
            edge = Vector((box_l + w if side == "L" else box_l, c.y, 0))
            pa2 = Vector((pa.x, pa.y, 0))
            hud_line(edge, pa2, 0.0022 * U, col)
            hud_dot(pa2, 0.007 * U, col)


def legend(entries, u=0.025, v=0.08, size=0.021):
    U = hud_unit()
    for i, (txt, col) in enumerate(entries):
        vv = v + i * 0.045
        p = hud_uv(u, vv)
        hud_rect(Vector((p.x + 0.012 * U, p.y, -HUD_D)), 0.024 * U, 0.024 * U, col)
        hud_add(text_obj("hud_lg", txt, size * U, (0.15, 0.16, 0.18), C_HUD), hud_uv(u + 0.034, vv))


# ---------------------------------------------------------------- 관절 축 화살표
C_AX = coll("axes")


def housing_axis(name):
    m = PART_OBJ[name].matrix_world
    return m.translation.copy(), (m.to_3x3() @ Vector((0, 0, 1))).normalized(), PARTS[name]["size_m"]


def axis_arrows(cam_loc):
    for (jk, label, hous), col in zip(JOINTS, JOINT_COL):
        c, ax, s = housing_axis(hous)
        if ax.dot(Vector(cam_loc) - c) < 0:
            ax = -ax
        r, h = s[0], s[1]
        m = flat("ax_%s" % jk, col)
        a = c - ax * (h + 0.02)
        b = c + ax * (h + 0.075)
        sh = cyl_mesh("ax_shaft_" + jk, 1, 0.5, m, C_AX, n=12)
        place_between(sh, a, b, sx=0.0035, sy=0.0035)
        tip = cone_mesh("ax_tip_" + jk, 0.011, 0.03, m, C_AX)
        tip.matrix_world = Matrix.Translation(b) @ frame_from_z(ax).to_4x4()
        # 회전 방향 원호(300°) + 화살촉
        R = frame_from_z(ax)
        rr = r + 0.022
        cen = c + ax * (h + 0.03)
        pts = []
        N = 40
        for i in range(N + 1):
            t = math.radians(300) * i / N
            pts.append(cen + R @ Vector((rr * math.cos(t), rr * math.sin(t), 0)))
        cu = bpy.data.curves.new("arc_" + jk, "CURVE")
        cu.dimensions = "3D"
        cu.bevel_depth = 0.003
        cu.bevel_resolution = 3
        sp = cu.splines.new("POLY")
        sp.points.add(len(pts) - 1)
        for p, q in zip(sp.points, pts):
            p.co = (*q, 1)
        arc = bpy.data.objects.new("arc_" + jk, cu)
        cu.materials.append(m)
        link(arc, C_AX)
        t = math.radians(300)
        tang = (R @ Vector((-math.sin(t), math.cos(t), 0))).normalized()
        tip2 = cone_mesh("arc_tip_" + jk, 0.009, 0.024, m, C_AX)
        tip2.matrix_world = Matrix.Translation(pts[-1]) @ frame_from_z(tang).to_4x4()
    for o in C_AX.objects:
        o.visible_shadow = False


def clear(c):
    for o in list(c.objects):
        bpy.data.objects.remove(o, do_unlink=True)


# ---------------------------------------------------------------- 내부(모듈·케이블)
C_IN = coll("internals")
MODULE_SPEC = {  # 하우징 → (관절, 모듈 OD mm)
    "base_pedestal": ("J1", 110), "j2_hub": ("J2", 63), "j3_housing": ("J3", 110),
    "head_post_geom": ("J4", 80), "j5_housing": ("J5", 80), "j6_housing": ("J6", 70),
}


def build_internals():
    for hous, (j, od) in MODULE_SPEC.items():
        hm = PART_OBJ[hous].matrix_world
        r, h = PARTS[hous]["size_m"][0], PARTS[hous]["size_m"][1]
        rm = min(od / 2000, r - 0.004)
        layers = [("brake", -0.92, -0.55, 0.78), ("motor", -0.50, 0.18, 1.0), ("reducer", 0.24, 0.90, 0.95)]
        for kind, a, b, rs in layers:
            o = cyl_mesh("%s_%s" % (j, kind), rm * rs, 0, M[kind], C_IN, n=40, z0=a * h, z1=b * h)
            o.matrix_world = hm
        # 속빈 축(케이블 통로)
        o = cyl_mesh("%s_hollow" % j, 0.009, 0, M["black"], C_IN, n=16, z0=-0.97 * h, z1=0.97 * h)
        o.matrix_world = hm
    # 케이블 경로(앉기 자세, 월드)
    def ends(name):
        m = PART_OBJ[name].matrix_world
        ax = m.to_3x3() @ Vector((0, 0, 1))
        hz = PARTS[name]["size_m"][1]
        return m.translation + ax * hz, m.translation - ax * hz

    t0, t1 = ends("lift_bar_top")
    b0, b1 = ends("lift_bar_bottom")
    j2 = PART_OBJ["j2_hub"].matrix_world.translation
    j3 = PART_OBJ["j3_housing"].matrix_world.translation
    near2 = lambda p, q: p if (p - j2).length < (q - j2).length else q
    s2a, s2b = near2(t0, t1), near2(b0, b1)
    far_t = t1 if s2a is t0 else t0
    far_b = b1 if s2b is b0 else b0
    mid0 = (s2a + s2b) / 2
    mid1 = (far_t + far_b) / 2
    W = lambda n: PART_OBJ[n].matrix_world.translation.copy()
    pts = [W("base_housing") + Vector((0, 0.0, -0.02)), W("base_pedestal"), W("j1_hub"), W("lower_arm"),
           j2 - Vector((0, 0, 0.03)), j2 + Vector((0, 0, 0.03)), mid0 + (mid1 - mid0) * 0.12,
           mid0 + (mid1 - mid0) * 0.5, mid0 + (mid1 - mid0) * 0.88, j3, W("head_post_geom"),
           W("head_arm") + Vector((0, 0, 0.0)), W("j5_housing"), W("j5_hub"), W("j6_housing"),
           W("vesa_plate") + Vector((0, 0, -0.03))]
    cu = bpy.data.curves.new("cable", "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = 0.0045
    cu.bevel_resolution = 3
    sp = cu.splines.new("NURBS")
    sp.points.add(len(pts) - 1)
    for p, q in zip(sp.points, pts):
        p.co = (*q, 1)
    sp.order_u = 3
    sp.use_endpoint_u = True
    o = bpy.data.objects.new("cable", cu)
    cu.materials.append(M["cable"])
    link(o, C_IN)
    return (mid0 + mid1) / 2


SHELL_PARTS = ["base_pedestal", "base_housing", "j1_hub", "lower_arm", "j2_hub", "j3_housing",
               "j4_post", "head_hub", "head_post_geom", "head_arm", "j5_housing", "j5_hub", "j6_housing"]
CUSHIONS = [n for n in PARTS if n.startswith("cush_")]
TOP_BARS = [n for n in PARTS if n.startswith("lift_bar")]
# 관절 라벨에 쓰는 모듈 이름(geometry.json module 문자열을 사람이 읽기 좋게)
MOD_LABEL = {
    "base_pedestal": ("ZeroErr eRob110 I · 1:100 · 브레이크 포함", "eRob110 I"),
    "j2_hub": ("Rozum RDrive 60 + 무여자 브레이크", "RDrive 60 + 브레이크"),
    "j3_housing": ("ZeroErr eRob110 I · 1:100 · 브레이크 포함", "eRob110 I"),
    "head_post_geom": ("ZeroErr eRob80 I · 1:100 · 브레이크 포함", "eRob80 I"),
    "j5_housing": ("ZeroErr eRob80 I · 1:100 · 브레이크 포함", "eRob80 I"),
    "j6_housing": ("ZeroErr eRob70 I · 1:100 · 브레이크 포함", "eRob70 I"),
}


def set_ghost(on):
    for n in SHELL_PARTS:
        PART_OBJ[n].data.materials[0] = M["ghost"] if on else part_material(n)
    for n in CUSHIONS:
        PART_OBJ[n].data.materials[0] = M["ghost_cush"] if on else part_material(n)
    for n in TOP_BARS:
        PART_OBJ[n].data.materials[0] = M["ghost_bar"] if on else part_material(n)
    PART_OBJ["lift_actuator"].data.materials[0] = M["spring"] if on else part_material("lift_actuator")


# ---------------------------------------------------------------- 렌더 도우미
def render(path, key=None):
    scene.render.image_settings.media_type = "IMAGE"
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.filepath = path
    t = time.time()
    bpy.ops.render.render(write_still=True)
    dt = time.time() - t
    TIMES[key or os.path.basename(path)] = round(dt, 1)
    print("RENDERED %s %.1fs" % (path, dt), flush=True)


def joint_line(pose):
    js = POSES[pose]["joints"]
    return "   ".join("J%d %+.1f°" % (i + 1, js[k]["deg"]) for i, (k, _, _) in enumerate(JOINTS))


# 0. 겹침 검사(--only check): 이웃하지 않은 몸통 사이 부품 메시가 서로 파고드는지 자세마다 본다
if "check" in JOBS:
    from mathutils.bvhtree import BVHTree
    near = lambda a, b: a == b or BODY_PARENT.get(a) == b or BODY_PARENT.get(b) == a
    report = {}
    for pose in POSE_NAMES:
        set_arm_pose(pose)
        bpy.context.view_layer.update()
        dg = bpy.context.evaluated_depsgraph_get()
        trees = {}
        for n, o in PART_OBJ.items():
            me = o.data  # 모서리 라운드(모디파이어) 전 json 치수 그대로의 메시
            mw = o.matrix_world
            trees[n] = BVHTree.FromPolygons([mw @ v.co for v in me.vertices], [tuple(p.vertices) for p in me.polygons])
        hits = []
        names = list(PART_OBJ)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                ba, bb = PARTS[a]["body"], PARTS[b]["body"]
                if near(ba, bb) or {ba, bb} <= {"desk", "arm_base"}:
                    continue
                if trees[a].overlap(trees[b]):
                    hits.append("%s(%s)–%s(%s)" % (a, ba, b, bb))
        report[pose] = hits
        print("OVERLAP", pose, hits if hits else "없음", flush=True)
    json.dump(report, open(os.path.join(OUT, "overlap_check.json"), "w"), ensure_ascii=False, indent=1)

# 기본 자세
set_arm_pose("seated")
apply_human(human_points("seated"))
T0 = time.time()

# 1. 제품 컷 -------------------------------------------------------------
PRODUCT_CAMS = {
    "product_34_front": ((-2.45, -1.35, 1.78), (-0.10, 0.12, 0.98), 62),
    "product_back": ((0.55, 2.35, 1.42), (-0.05, 0.18, 0.93), 50),
    "product_side": ((2.75, 0.10, 1.10), (0.0, 0.05, 0.86), 50),
}
PRODUCT_PERSON_CAM = ((-2.75, -1.95, 1.85), (-0.08, -0.22, 0.80), 36)
if "product" in JOBS:
    show(C_HUMAN, False)
    set_arm_pose("seated")
    for nm, (loc, tgt, lens) in PRODUCT_CAMS.items():
        set_camera(loc, tgt, lens)
        render(os.path.join(OUT, nm + ".png"))
    # 사람이 앉아 쓰는 장면(제품 컷 조명 그대로)
    show(C_HUMAN, True)
    apply_human(human_points("seated"))
    chair_visible(True)
    set_camera(*PRODUCT_PERSON_CAM)
    render(os.path.join(OUT, "product_in_use.png"))
    show(C_HUMAN, False)

# 2. 관절 설명 컷 ---------------------------------------------------------
if "joints" in JOBS:
    show(C_HUMAN, False)
    set_arm_pose("seated")
    loc, tgt = (-1.05, 1.55, 1.55), (-0.08, 0.24, 0.93)
    set_camera(loc, tgt, 40)
    axis_arrows(loc)
    items = []
    for (jk, label, hous), col in zip(JOINTS, JOINT_COL):
        mod = MOD_LABEL[hous][0]
        it = (label, mod, PART_OBJ[hous].matrix_world.translation, col)
        items.append(it + ("L",) if hous == "j5_housing" else it)
    callouts(items, label_w=0.24)
    hud_title("관절 6개와 회전축 · 들어간 모듈", "앉기 자세, 뒤 위에서 본 모습 · 화살표 = 회전축(오른손 방향), 원호 = 도는 방향")
    render(os.path.join(OUT, "joints_labeled.png"))
    hud_clear()
    clear(C_AX)

# 3. 내부 컷 -------------------------------------------------------------
if "internal" in JOBS:
    show(C_HUMAN, False)
    set_arm_pose("seated")
    bar_mid = build_internals()
    set_ghost(True)
    loc, tgt = (-0.95, 1.30, 1.42), (-0.08, 0.25, 0.93)
    set_camera(loc, tgt, 42)
    items = []
    for (jk, label, hous), col in zip(JOINTS, JOINT_COL):
        items.append((label, MOD_LABEL[hous][1], PART_OBJ[hous].matrix_world.translation, col))
    items.append(("스프링 평행사변형", "Ø24 막대 둘(위 막대 3토막 굽음) · 가스 스프링", PART_OBJ["lift_actuator"].matrix_world.translation, (0.20, 0.62, 0.32)))
    cm = PART_OBJ["cush_j3"].matrix_world
    items.append(("충돌 쿠션 PORON 4701-50-15", "4.78 mm · J3·팔꿈치(J2) 하우징 겉", cm @ Vector((0, -PARTS["cush_j3"]["size_m"][0], 0)), (0.55, 0.35, 0.80)))
    callouts(items, label_w=0.22)
    hud_title("내부 — 하우징 반투명", "모듈 = 모터 + 하모닉 감속기 + 무여자 브레이크(속빈 축으로 케이블 통과)")
    legend([("케이블 경로", (0.98, 0.55, 0.05)), ("PORON 쿠션 층", (0.55, 0.35, 0.80)), ("가스 스프링", (0.20, 0.72, 0.35)),
            ("무여자 브레이크", (0.70, 0.10, 0.12)), ("하모닉 감속기", (0.20, 0.52, 0.68)),
            ("프레임리스 모터", (0.78, 0.45, 0.18))], u=0.47, v=0.03)
    render(os.path.join(OUT, "internal_cutaway.png"))
    hud_clear()
    clear(C_IN)
    set_ghost(False)

# 4. 다섯 자세 ------------------------------------------------------------
POSE_CAM = ((-2.95, -1.15, 1.22), (0.0, -0.30, 0.86), 35)
if "poses" in JOBS:
    show(C_HUMAN, True)
    for i, pose in enumerate(POSE_NAMES):
        set_arm_pose(pose)
        apply_human(human_points(pose))
        chair_visible(pose != "standing")
        set_camera(*POSE_CAM[:2], POSE_CAM[2], res=(1600, 1000))
        hud_title("%d. %s" % (i + 1, POSE_KO[pose]), joint_line(pose))
        render(os.path.join(OUT, "pose_%d_%s.png" % (i + 1, pose)))
        hud_clear()
    set_arm_pose("seated")
    apply_human(human_points("seated"))
    chair_visible(True)

# 4b. 격자 ---------------------------------------------------------------
if "grid" in JOBS:
    t = time.time()
    imgs = []
    for i, pose in enumerate(POSE_NAMES):
        im = bpy.data.images.load(os.path.join(OUT, "pose_%d_%s.png" % (i + 1, pose)))
        w, h = im.size
        a = np.array(im.pixels[:], dtype=np.float32).reshape(h, w, 4)
        a = a[: h // 2 * 2, : w // 2 * 2]
        a = a.reshape(h // 2, 2, w // 2, 2, 4).mean(axis=(1, 3))
        imgs.append(a)
        bpy.data.images.remove(im)
    ch, cw = imgs[0].shape[:2]
    pad = 12
    G = np.ones((2 * ch + 3 * pad, 3 * cw + 4 * pad, 4), dtype=np.float32)
    G[..., :3] = 0.96
    # numpy 배열 0행 = 그림 아래쪽(Blender 픽셀 순서)
    for i, a in enumerate(imgs):
        row = 0 if i < 3 else 1
        col = i if i < 3 else i - 3
        x = pad + col * (cw + pad) + (0 if row == 0 else (cw + pad) // 2)
        y = G.shape[0] - (pad + (row + 1) * ch + row * pad)
        G[y:y + ch, x:x + cw] = a
    gi = bpy.data.images.new("grid", G.shape[1], G.shape[0], alpha=False)
    gi.pixels[:] = G.ravel()
    gi.filepath_raw = os.path.join(OUT, "poses_grid.png")
    gi.file_format = "PNG"
    gi.save()
    TIMES["poses_grid.png"] = round(time.time() - t, 1)


# 5. 애니메이션 -----------------------------------------------------------
def ease(s):
    return s * s * (3 - 2 * s)


def animate(p0, p1, path, cam, seconds=6.0, hold=1.0, human=True):
    fps = 24
    n = int(seconds * fps)
    nh = int(hold * fps)
    scene.frame_start, scene.frame_end = 1, n
    scene.render.fps = fps
    info = make_interp(p0, p1)
    for b, (_, _, ang, _, res) in info.items():
        print("INTERP %s→%s %-14s %7.2f°  resid %.2e" % (p0, p1, b, math.degrees(ang), res))
    H0, H1 = human_points(p0), human_points(p1)
    for f in range(1, n + 1):
        s = ease(min(1.0, max(0.0, (f - 1 - nh) / max(1, n - 2 * nh))))
        mats = interp_frames(p0, p1, s, info)
        for name, o in PART_OBJ.items():
            o.matrix_world = mats[name]
            o.keyframe_insert("location", frame=f)
            o.keyframe_insert("rotation_quaternion", frame=f)
        if human:
            apply_human({k: H0[k].lerp(H1[k], s) for k in H0}, frame=f)
    set_camera(*cam[:2], cam[2], res=(1280, 720))
    ee.taa_render_samples = 8 if QUICK else 24
    r = scene.render
    r.image_settings.media_type = "VIDEO"
    r.image_settings.file_format = "FFMPEG"
    r.ffmpeg.format = "MPEG4"
    r.ffmpeg.codec = "H264"
    r.ffmpeg.constant_rate_factor = "HIGH"
    r.ffmpeg.ffmpeg_preset = "GOOD"
    r.filepath = path
    t = time.time()
    bpy.ops.render.render(animation=True)
    TIMES[os.path.basename(path)] = round(time.time() - t, 1)
    print("RENDERED %s %.1fs" % (path, time.time() - t), flush=True)
    ee.taa_render_samples = 16 if QUICK else 64
    for o in list(PART_OBJ.values()) + [v[0] for v in HUMAN.values()] + list(CHAIR.values()):
        o.animation_data_clear()


if "anim_recline" in JOBS:
    show(C_HUMAN, True)
    chair_visible(True)
    set_screen("seated")
    set_camera(*POSE_CAM[:2], POSE_CAM[2], res=(1280, 720))
    hud_title("앉기 → 기대 눕기", "관절 공간 직선 보간(시작·끝 1초 정지)")
    animate("seated", "reclined", os.path.join(OUT, "anim_seated_to_reclined.mp4"), POSE_CAM)
    hud_clear()

if "anim_pivot" in JOBS:
    show(C_HUMAN, True)
    chair_visible(True)
    set_screen("seated")
    cam = ((-2.05, -0.62, 1.48), (-0.06, 0.05, 1.02), 40)
    set_camera(*cam[:2], cam[2], res=(1280, 720))
    hud_title("가로 → 세로 피벗", "J6 90° + 높이 맞춤(J1·J2·J3·J5 함께)")
    animate("seated", "portrait", os.path.join(OUT, "anim_landscape_to_portrait.mp4"), cam)
    hud_clear()

TIMES["_total_s"] = round(time.time() - T0, 1)
TIMES["_resolution_percent"] = SCALE
log = os.path.join(OUT, "render_times.json")
old = json.load(open(log)) if os.path.exists(log) else {}
old.update(TIMES)
json.dump(old, open(log, "w"), ensure_ascii=False, indent=1)
print("TIMES", json.dumps(TIMES, ensure_ascii=False))
