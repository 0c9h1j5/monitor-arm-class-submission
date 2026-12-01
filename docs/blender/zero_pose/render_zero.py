"""홈 자세(모든 관절 0°) 로봇 모니터암만 그린다 (Blender 5.x, EEVEE). zero_pose.json(export_zero.py 결과)을 읽는다.

    /opt/homebrew/bin/blender -b --factory-startup -P docs/blender/zero_pose/render_zero.py [-- --quick]

출력(이 폴더): zero_34_front.png(화면 쪽), zero_34_rear.png(팔 쪽), zero_side.png, zero_top.png, zero_dim_side.png, zero_dim_top.png,
zero_joints.png, compare_zero_side.png
"""
import json
import math
import os
import sys

import bpy
from mathutils import Matrix, Quaternion, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
QUICK = "--quick" in argv
OUT = HERE if "--out" not in argv else argv[argv.index("--out") + 1]
os.makedirs(OUT, exist_ok=True)
DATA = json.load(open(os.path.join(HERE, "zero_pose.json"), encoding="utf-8"))
FONT_PATH = "/System/Library/Fonts/AppleSDGothicNeo.ttc"

sc = bpy.context.scene
for o in list(bpy.data.objects):
    bpy.data.objects.remove(o, do_unlink=True)
sc.render.engine = "BLENDER_EEVEE"
sc.eevee.taa_render_samples = 16 if QUICK else 64
for k in ("use_raytracing", "use_shadows", "use_fast_gi"):
    if hasattr(sc.eevee, k):
        setattr(sc.eevee, k, True)
sc.view_settings.view_transform = "Standard"
sc.render.resolution_percentage = 50 if QUICK else 100
world = bpy.data.worlds.new("w")
sc.world = world
world.use_nodes = True
world.node_tree.nodes["Background"].inputs[0].default_value = (0.62, 0.63, 0.65, 1)
world.node_tree.nodes["Background"].inputs[1].default_value = 0.45
FONT = bpy.data.fonts.load(FONT_PATH)


# ---------------------------------------------------------------- 재질
def mat(name, color, rough=0.5, metal=0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    p = m.node_tree.nodes["Principled BSDF"]
    p.inputs["Base Color"].default_value = (*color, 1)
    p.inputs["Roughness"].default_value = rough
    p.inputs["Metallic"].default_value = metal
    return m


def flat(color, _cache={}):
    key = tuple(round(c, 3) for c in color)
    if key in _cache:
        return _cache[key]
    m = bpy.data.materials.new("flat")
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs[0].default_value = (*color, 1)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(em.outputs[0], out.inputs[0])
    _cache[key] = m
    return m


M = dict(white=mat("white", (0.88, 0.88, 0.87), 0.72), alu=mat("alu", (0.80, 0.81, 0.82), 0.36, 1.0),
         alu_dark=mat("alu_dark", (0.42, 0.43, 0.45), 0.35, 1.0), black=mat("black", (0.03, 0.03, 0.035), 0.35),
         monitor=mat("monitor", (0.07, 0.07, 0.075), 0.45), lens=mat("lens", (0.02, 0.03, 0.06), 0.05),
         screen=mat("screen", (0.05, 0.07, 0.10), 0.1), floor=mat("floor", (0.62, 0.63, 0.65), 0.9))


def part_mat(n):
    if n in ("lower_arm", "head_arm", "arm_clamp") or n.startswith("lift_bar"):
        return M["alu"]
    if n in ("lift_actuator", "vesa_plate"):
        return M["alu_dark"]
    if n in ("base_cam_panel",):
        return M["black"]
    if "lens" in n:
        return M["lens"]
    if n in ("monitor_panel", "webcam_body") or n.startswith("clamp_cam") and "lens" not in n:
        return M["monitor"]
    if n == "monitor_screen":
        return M["screen"]
    return M["white"]  # 하우징·허브·쿠션(같은 무광 흰색)


# ---------------------------------------------------------------- 형상
def mesh_obj(name, verts, faces, m=None, smooth=False):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], faces)
    if smooth:
        me.shade_smooth()
    o = bpy.data.objects.new(name, me)
    if m:
        me.materials.append(m)
    sc.collection.objects.link(o)
    return o


def bevel(o, w, seg=6, angle=None):
    b = o.modifiers.new("bevel", "BEVEL")
    b.width = w
    b.segments = seg
    if angle:
        b.limit_method = "ANGLE"
        b.angle_limit = math.radians(angle)
    else:
        b.limit_method = "NONE"
    o.data.shade_smooth()
    o.modifiers.new("wn", "WEIGHTED_NORMAL").keep_sharp = True


def box(name, s, m, bev=0.0, cap=0.45, seg=4):
    v = [(a * s[0], b * s[1], c * s[2]) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]
    f = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    o = mesh_obj(name, v, f, m)
    if bev > 0:
        bevel(o, min(bev, cap * min(s)), seg)
    return o


def cyl(name, r, h, m, bev=0.0, n=64, z0=None, z1=None):
    z0 = -h if z0 is None else z0
    z1 = h if z1 is None else z1
    v = [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n), z) for z in (z0, z1) for i in range(n)]
    f = [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n))] + [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
    o = mesh_obj(name, v, f, m)
    if bev > 0:
        bevel(o, min(bev, 0.45 * r, 0.45 * (z1 - z0)), 6, angle=50)
    else:
        o.data.shade_smooth()
    return o


def capsule(name, r, h, m, n=40, rings=10):
    prof = [(-h + r * math.sin(-math.pi / 2 + math.pi / 2 * i / rings), r * math.cos(-math.pi / 2 + math.pi / 2 * i / rings)) for i in range(rings + 1)]
    prof += [(h + r * math.sin(math.pi / 2 * i / rings), r * math.cos(math.pi / 2 * i / rings)) for i in range(rings + 1)]
    v = [(rr * math.cos(2 * math.pi * j / n), rr * math.sin(2 * math.pi * j / n), z) for z, rr in prof for j in range(n)]
    f = [(i * n + j, i * n + (j + 1) % n, (i + 1) * n + (j + 1) % n, (i + 1) * n + j) for i in range(len(prof) - 1) for j in range(n)]
    return mesh_obj(name, v, f, m, smooth=True)


def cone(name, r, h, m, n=24):
    v = [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n), 0) for i in range(n)] + [(0, 0, h)]
    f = [tuple(range(n - 1, -1, -1))] + [(i, (i + 1) % n, n) for i in range(n)]
    return mesh_obj(name, v, f, m)


def frame_z(z, hint=Vector((1, 0, 0))):
    z = z.normalized()
    if abs(z.dot(hint)) > 0.95:
        hint = Vector((0, 1, 0))
    x = (hint - z * z.dot(hint)).normalized()
    return Matrix((x, z.cross(x), z)).transposed()


def text(body, size, color, loc, rot, align="CENTER"):
    cu = bpy.data.curves.new("t", "FONT")
    cu.body = body
    cu.font = FONT
    cu.size = size
    cu.align_x = align
    cu.align_y = "CENTER"
    o = bpy.data.objects.new("t", cu)
    cu.materials.append(flat(color))
    o.location = loc
    o.rotation_euler = rot
    o.visible_shadow = False
    sc.collection.objects.link(o)
    return o


def build_arm(cand, offset=Vector((0, 0, 0)), tag=""):
    objs = {}
    for n, p in cand["parts"].items():
        s = p["size_m"]
        m = part_mat(n)
        if p["type"] == "box":
            if n in ("lower_arm", "head_arm"):  # 납작한 알루미늄 압출: 긴 모서리 굴림
                o = box(tag + n, s, m, 0.6 * min(s), 0.95, 8)
            elif n.startswith("monitor_screen") or n == "base_cam_panel":
                o = box(tag + n, s, m)
            else:
                o = box(tag + n, s, m, min(0.008, 0.4 * min(s)), seg=5)
        elif p["type"] == "cylinder":
            o = cyl(tag + n, s[0], s[1], m, 0.0 if "lens" in n else min(0.014, 0.3 * s[0], 0.35 * s[1]))
        else:
            o = capsule(tag + n, s[0], s[1], m)
        o.matrix_world = Matrix.Translation(Vector(p["pos"]) + offset) @ Quaternion(p["quat_wxyz"]).to_matrix().to_4x4()
        objs[n] = o
    return objs


# ---------------------------------------------------------------- 배경·조명·카메라
def build_cyc():
    prof = [(-8.0, 0.0)] + [(3.0 - 1.5 + 1.5 * math.sin(math.pi / 2 * i / 16), 1.5 - 1.5 * math.cos(math.pi / 2 * i / 16)) for i in range(17)] + [(3.0, 8.0)]
    v, f = [], []
    for y, z in prof:
        v += [(-10, y, z), (10, y, z)]
    f = [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(len(prof) - 1)]
    return mesh_obj("cyc", v, f, M["floor"], smooth=True)


CYC = build_cyc()
RIG = bpy.data.objects.new("rig", None)
sc.collection.objects.link(RIG)


def area(loc, size, power):
    ld = bpy.data.lights.new("a", "AREA")
    ld.shape = "DISK"
    ld.size = size
    ld.energy = power
    o = bpy.data.objects.new("a", ld)
    sc.collection.objects.link(o)
    o.parent = RIG
    o.location = loc
    o.rotation_euler = (Vector((0, 0, 0.3)) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()


area((-2.0, -2.2, 2.6), 2.4, 140)
area((2.4, -1.4, 1.4), 3.0, 45)
area((0.6, 2.4, 2.4), 1.6, 70)
area((0, 0, 3.2), 3.0, 50)
CAM = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
sc.collection.objects.link(CAM)
sc.camera = CAM
CAM.data.clip_start = 0.01


def camera(loc, tgt, lens=50, ortho=None, res=(1920, 1200), up="Y"):
    CAM.location = loc
    CAM.rotation_euler = (Vector(tgt) - Vector(loc)).to_track_quat("-Z", up).to_euler()
    if ortho:
        CAM.data.type = "ORTHO"
        CAM.data.ortho_scale = ortho
    else:
        CAM.data.type = "PERSP"
        CAM.data.lens = lens
    sc.render.resolution_x, sc.render.resolution_y = res
    d = Vector(tgt) - Vector(loc)
    yaw = math.atan2(d.y, d.x) - math.pi / 2 if abs(d.x) + abs(d.y) > 1e-6 else 0.0
    CYC.rotation_euler = RIG.rotation_euler = (0, 0, yaw)
    CYC.location = RIG.location = (tgt[0], tgt[1], 0)
    bpy.context.view_layer.update()


def render(name):
    sc.render.filepath = os.path.join(OUT, name)
    sc.render.image_settings.file_format = "PNG"
    bpy.ops.render.render(write_still=True)
    print("RENDERED", name, flush=True)


TEMP = []


def temp(o):
    TEMP.append(o)
    return o


def clear_temp():
    for o in TEMP:
        if o.name in bpy.data.objects:
            bpy.data.objects.remove(o, do_unlink=True)
    TEMP.clear()


# ---------------------------------------------------------------- 치수선(평면 안 2D)
INK = (0.10, 0.11, 0.13)


def seg2(a, b, w, color, plane):
    """plane: 'xz'(정면도, y 고정) 또는 'xy'(평면도, z 고정). a, b는 3D 점."""
    a, b = Vector(a), Vector(b)
    d = (b - a)
    nrm = Vector((0, -1, 0)) if plane == "xz" else Vector((0, 0, 1))
    side = d.cross(nrm).normalized() * w / 2
    o = mesh_obj("ln", [a - side, a + side, b + side, b - side], [(0, 1, 2, 3)], flat(color))
    o.visible_shadow = False
    return temp(o)


def arrow_head(p, dirv, size, color, plane):
    dirv = Vector(dirv).normalized()
    nrm = Vector((0, -1, 0)) if plane == "xz" else Vector((0, 0, 1))
    side = dirv.cross(nrm).normalized() * size * 0.35
    tip = Vector(p)
    base = tip - dirv * size
    o = mesh_obj("ah", [tip, base + side, base - side], [(0, 1, 2)], flat(color))
    o.visible_shadow = False
    return temp(o)


def dim(a, b, off, label, plane, color=INK, ts=0.022, w=0.0016, ext=True):
    """a→b 치수선을 off(평면 안 벡터)만큼 띄워 그린다."""
    a, b, off = Vector(a), Vector(b), Vector(off)
    pa, pb = a + off, b + off
    if ext:
        u = off.normalized() if off.length > 0 else Vector((0, 0, 0))
        seg2(a + u * 0.01, pa + u * 0.012, w * 0.7, color, plane)
        seg2(b + u * 0.01, pb + u * 0.012, w * 0.7, color, plane)
    seg2(pa, pb, w, color, plane)
    dv = (pb - pa).normalized()
    arrow_head(pa, -dv, 0.016, color, plane)
    arrow_head(pb, dv, 0.016, color, plane)
    mid = (pa + pb) / 2
    if plane == "xz":
        rot = (math.radians(90), 0, 0)
        perp = Vector((0, 0, 1)) if abs(dv.z) < 0.5 else Vector((-1, 0, 0))
        if abs(dv.z) >= 0.5:
            rot = (math.radians(90), math.radians(-90), 0)
            perp = Vector((-1, 0, 0))
        loc = mid + perp * (ts * 0.8) + Vector((0, -0.002, 0))
    else:
        rot = (0, 0, 0)
        perp = Vector((0, 1, 0)) if abs(dv.y) < 0.5 else Vector((-1, 0, 0))
        if abs(dv.y) >= 0.5:
            rot = (0, 0, math.radians(90))
        loc = mid + perp * (ts * (0.8 if abs(dv.y) < 0.5 else 1.1)) + Vector((0, 0, 0.002))
    temp(text(label, ts, color, loc, rot))


def note(body, loc, plane, ts=0.02, color=INK, align="CENTER"):
    rot = (math.radians(90), 0, 0) if plane == "xz" else (0, 0, 0)
    return temp(text(body, ts, color, Vector(loc), rot, align))


def dot(p, r, color, plane):
    n = 24
    p = Vector(p)
    if plane == "xz":
        v = [p + Vector((r * math.cos(2 * math.pi * i / n), 0, r * math.sin(2 * math.pi * i / n))) for i in range(n)]
    else:
        v = [p + Vector((r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n), 0)) for i in range(n)]
    o = mesh_obj("dot", v, [tuple(range(n))], flat(color))
    o.visible_shadow = False
    return temp(o)


# ---------------------------------------------------------------- 장면
B = DATA["candidates"]["B"]
V18 = DATA["candidates"]["v1.8"]
ARM = build_arm(B)
J = {k: Vector(v["origin_m"]) for k, v in B["joints"].items()}
lo, hi = Vector(B["bbox_m"]["min"]), Vector(B["bbox_m"]["max"])
ctr = (lo + hi) / 2
print("BBOX", lo, hi, "monitor", B["monitor_center_m"])

# 1. 제품 컷
# 홈 자세에서 화면은 +y를 본다 → 3/4 앞 = 화면 쪽(+y), 3/4 뒤 = 팔이 보이는 쪽(−y)
camera((ctr.x - 1.15, 1.85, 1.15), (ctr.x, ctr.y, 0.20), 55)
render("zero_34_front.png")
camera((ctr.x - 1.15, -1.75, 1.0), (ctr.x, ctr.y, 0.20), 58)
render("zero_34_rear.png")
camera((ctr.x, -4.0, 0.25), (ctr.x, 0.0, 0.25), ortho=1.25)
render("zero_side.png")
sc.view_settings.exposure = -0.8
camera((ctr.x, ctr.y, 4.0), (ctr.x, ctr.y, 0.0), ortho=1.25, up="Y")
render("zero_top.png")
sc.view_settings.exposure = 0.0

# 2. 치수 도면풍
Y0 = lo.y - 0.04  # 정면도 치수 평면(팔 앞)
H = {k: Vector((v.x, Y0, v.z)) for k, v in J.items()}
camera((ctr.x, -4.0, 0.27), (ctr.x, 0.0, 0.27), ortho=1.45)
zline = hi.z + 0.06
dim(Vector((J["j1_base_yaw"].x, Y0, zline)), Vector((J["j2_elbow_yaw"].x, Y0, zline)), Vector((0, 0, 0.0)),
    "아래팔 La %d" % B["link_mm"]["lower_arm_La"], "xz", ext=False)
dim(Vector((J["j2_elbow_yaw"].x, Y0, zline)), Vector((J["j3b_follow"].x, Y0, zline)), Vector((0, 0, 0)),
    "윗팔 평행사변형 Lp %d" % B["link_mm"]["upper_parallelogram_Lp"], "xz", ext=False)
dim(Vector((J["j5_tilt_pitch"].x, Y0, zline + 0.075)), Vector((J["j4_swivel_yaw"].x, Y0, zline + 0.075)), Vector((0, 0, 0)),
    "머리 팔 c %d (홈 자세에서 J4 → J5는 뒤로 접힘)" % B["link_mm"]["head_arm_c"], "xz", ext=False)
for k in ("j1_base_yaw", "j2_elbow_yaw", "j3b_follow", "j4_swivel_yaw", "j5_tilt_pitch"):  # 관절 축 세로 보조선
    seg2(Vector((J[k].x, Y0, J[k].z)), Vector((J[k].x, Y0, zline + (0.09 if k in ("j4_swivel_yaw", "j5_tilt_pitch") else 0.015))), 0.0008, (0.35, 0.37, 0.40), "xz")
    dot(Vector((J[k].x, Y0 - 0.001, J[k].z)), 0.006, (0.85, 0.25, 0.2), "xz")
dim(Vector((lo.x, Y0, -0.045)), Vector((hi.x, Y0, -0.045)), Vector((0, 0, 0)), "전체 길이 %d" % B["overall_mm"]["length_x"], "xz", ext=False)
dim(Vector((lo.x - 0.06, Y0, 0.0)), Vector((lo.x - 0.06, Y0, hi.z)), Vector((0, 0, 0)), "전체 높이 %d" % B["overall_mm"]["height_z_from_desk"], "xz", ext=False)
dim(Vector((hi.x + 0.05, Y0, 0.0)), Vector((hi.x + 0.05, Y0, J["j1_base_yaw"].z)), Vector((0, 0, 0)), "J2·J3 축 %d" % round(J["j2_elbow_yaw"].z * 1000), "xz", ext=False)
dim(Vector((hi.x + 0.12, Y0, 0.0)), Vector((hi.x + 0.12, Y0, J["j4_swivel_yaw"].z)), Vector((0, 0, 0)), "J4 출력·J5 축 %d" % round(J["j5_tilt_pitch"].z * 1000), "xz", ext=False)
seg2(Vector((lo.x - 0.1, Y0, 0)), Vector((hi.x + 0.16, Y0, 0)), 0.0012, (0.35, 0.37, 0.40), "xz")
note("책상 윗면(클램프 자리) z = 0", Vector((lo.x - 0.09, Y0 - 0.003, -0.02)), "xz", 0.016, align="LEFT")
note("후보 B 홈 자세(6관절 0°) — 정면도(팔 쪽 -y에서), 단위 mm · 빨간 점 = 관절 원점", Vector((ctr.x, Y0 - 0.003, hi.z + 0.20)), "xz", 0.026)
render("zero_dim_side.png")
clear_temp()

Z0 = hi.z + 0.05  # 평면도 치수 평면(팔 위)
sc.view_settings.exposure = -0.8
camera((ctr.x, ctr.y, 4.0), (ctr.x, ctr.y, 0.0), ortho=1.32)
yl = lo.y - 0.05
dim(Vector((J["j1_base_yaw"].x, yl, Z0)), Vector((J["j2_elbow_yaw"].x, yl, Z0)), Vector((0, 0, 0)), "La %d" % B["link_mm"]["lower_arm_La"], "xy", ext=False)
dim(Vector((J["j2_elbow_yaw"].x, yl, Z0)), Vector((J["j3b_follow"].x, yl, Z0)), Vector((0, 0, 0)), "Lp %d" % B["link_mm"]["upper_parallelogram_Lp"], "xy", ext=False)
dim(Vector((J["j5_tilt_pitch"].x, yl - 0.07, Z0)), Vector((J["j4_swivel_yaw"].x, yl - 0.07, Z0)), Vector((0, 0, 0)), "머리 팔 c %d" % B["link_mm"]["head_arm_c"], "xy", ext=False)
dim(Vector((lo.x, yl - 0.14, Z0)), Vector((hi.x, yl - 0.14, Z0)), Vector((0, 0, 0)), "전체 길이 %d" % B["overall_mm"]["length_x"], "xy", ext=False)
dim(Vector((hi.x + 0.05, lo.y, Z0)), Vector((hi.x + 0.05, hi.y, Z0)), Vector((0, 0, 0)), "깊이 %d" % B["overall_mm"]["depth_y"], "xy", ext=False)
dim(Vector((J["j5_tilt_pitch"].x - 0.13, J["j5_tilt_pitch"].y, Z0)), Vector((J["j5_tilt_pitch"].x - 0.13, J["j6_pivot_roll"].y, Z0)), Vector((0, 0, 0)),
    "J5→J6 %d" % round(B["joint_distance_mm"]["J5→J6 (틸트 → 피벗)"]), "xy", ext=False)
for k in ("j1_base_yaw", "j2_elbow_yaw", "j3b_follow", "j4_swivel_yaw", "j5_tilt_pitch", "j6_pivot_roll"):
    seg2(Vector((J[k].x, J[k].y, Z0)), Vector((J[k].x, yl - (0.07 if k in ("j4_swivel_yaw", "j5_tilt_pitch") else 0.0) - 0.01, Z0)), 0.0008, (0.35, 0.37, 0.40), "xy")
    dot(Vector((J[k].x, J[k].y, Z0 + 0.001)), 0.006, (0.85, 0.25, 0.2), "xy")
note("후보 B 홈 자세 — 평면도(위에서), 단위 mm · 빨간 점 = 관절 원점", Vector((ctr.x, hi.y + 0.17, Z0)), "xy", 0.028)
note("+y(장면 벽 쪽)", Vector((hi.x + 0.05, hi.y + 0.05, Z0)), "xy", 0.016)
render("zero_dim_top.png")
sc.view_settings.exposure = 0.0
clear_temp()

# 3. 관절 라벨(3/4 뒤 위, 화면 위 2D 라벨)
LAB = [("j1_base_yaw", "base_pedestal", "J1 베이스 선회", "ZeroErr eRob110 I · 1:100", (0.90, 0.30, 0.20)),
       ("j2_elbow_yaw", "j2_hub", "J2 팔꿈치 선회", "Rozum RDrive 60 + 무여자 브레이크", (0.95, 0.60, 0.10)),
       ("j3_lift_pitch", "j3_housing", "J3 평행사변형 승강", "ZeroErr eRob110 I (후보 eRob90 I)", (0.20, 0.65, 0.30)),
       ("j4_swivel_yaw", "head_post_geom", "J4 머리 스위블", "ZeroErr eRob80 I · 1:100", (0.15, 0.55, 0.90)),
       ("j5_tilt_pitch", "j5_housing", "J5 틸트", "ZeroErr eRob80 I · 1:100", (0.55, 0.35, 0.85)),
       ("j6_pivot_roll", "j6_housing", "J6 피벗(가로↔세로)", "ZeroErr eRob70 I · 1:100", (0.90, 0.25, 0.60))]
cam_loc = Vector((ctr.x - 0.75, -1.45, 1.05))
camera(cam_loc, (ctr.x, 0.02, 0.20), 42)
for jk, hous, _, _, col in LAB:  # 축 화살표 + 도는 방향 원호(하우징 축 = 관절 축)
    o = ARM[hous]
    c = o.matrix_world.translation.copy()
    ax = (o.matrix_world.to_3x3() @ Vector((0, 0, 1))).normalized()
    if ax.dot(cam_loc - c) < 0:
        ax = -ax
    r, h = B["parts"][hous]["size_m"][0], B["parts"][hous]["size_m"][1]
    m = flat(col)
    a, b = c - ax * (h + 0.02), c + ax * (h + 0.075)
    sh = temp(cyl("sh", 0.0035, 0.5, m, n=12))
    sh.matrix_world = Matrix.Translation((a + b) / 2) @ frame_z(b - a).to_4x4() @ Matrix.Diagonal((1, 1, (b - a).length, 1))
    tp = temp(cone("tp", 0.011, 0.03, m))
    tp.matrix_world = Matrix.Translation(b) @ frame_z(ax).to_4x4()
    R = frame_z(ax)
    rr, cen = r + 0.02, c + ax * (h + 0.03)
    pts = [cen + R @ Vector((rr * math.cos(t), rr * math.sin(t), 0)) for t in [math.radians(300) * i / 40 for i in range(41)]]
    cu = bpy.data.curves.new("arc", "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = 0.003
    sp = cu.splines.new("POLY")
    sp.points.add(len(pts) - 1)
    for p, q in zip(sp.points, pts):
        p.co = (*q, 1)
    cu.materials.append(m)
    arc = temp(bpy.data.objects.new("arc", cu))
    sc.collection.objects.link(arc)
    t = math.radians(300)
    tp2 = temp(cone("tp2", 0.009, 0.024, m))
    tp2.matrix_world = Matrix.Translation(pts[-1]) @ frame_z(R @ Vector((-math.sin(t), math.cos(t), 0))).to_4x4()
    for x in (sh, tp, arc, tp2):
        x.visible_shadow = False

# 화면 위 라벨: 카메라 앞 평면(깊이 D)에 놓는다
D = 0.1
fr = CAM.data.view_frame(scene=sc)
k = D / -fr[0].z
X0, X1 = min(v.x for v in fr) * k, max(v.x for v in fr) * k
Y0f, Y1f = min(v.y for v in fr) * k, max(v.y for v in fr) * k
U = Y1f - Y0f


def hud(o, local):
    o.parent = CAM
    o.matrix_parent_inverse = Matrix.Identity(4)
    o.location = local
    o.rotation_euler = (0, 0, 0)
    o.visible_shadow = False
    return temp(o)


def proj(p):
    pc = CAM.matrix_world.inverted() @ Vector(p)
    return pc * (D / -pc.z)


anchors = [(lab, proj(ARM[h].matrix_world.translation)) for lab in LAB for h in [lab[1]]]
FORCE = {"j5_tilt_pitch": "L", "j6_pivot_roll": "L"}  # 오른쪽 선이 엇갈리지 않게
sideof = lambda a: FORCE.get(a[0][0], "L" if a[1].x < (X0 + X1) / 2 else "R")
left = sorted([a for a in anchors if sideof(a) == "L"], key=lambda a: -a[1].y)
right = sorted([a for a in anchors if sideof(a) == "R"], key=lambda a: -a[1].y)
for side, group in (("L", left), ("R", right)):
    prev = None
    for (jk, hous, title, sub, col), pa in group:
        v = (pa.y - Y0f) / U
        v = min(0.84, v) if prev is None else min(prev - 0.12, v)
        v = max(v, 0.08)
        prev = v
        yc = Y0f + U * v
        t1 = text(title, 0.026 * U, (0.1, 0.11, 0.13), (0, 0, 0), (0, 0, 0), "LEFT")
        t2 = text(sub, 0.019 * U, (0.3, 0.32, 0.36), (0, 0, 0), (0, 0, 0), "LEFT")
        bpy.context.view_layer.update()
        w = max(t1.dimensions.x, t2.dimensions.x) + 0.03 * U
        xl = X0 + 0.02 * (X1 - X0) if side == "L" else X1 - 0.02 * (X1 - X0) - w
        hud(t1, Vector((xl + 0.015 * U, yc + 0.018 * U, -D)))
        hud(t2, Vector((xl + 0.015 * U, yc - 0.022 * U, -D)))
        bx = hud(box("bx", (w / 2, 0.0425 * U, 1e-6), flat((1, 1, 1))), Vector((xl + w / 2, yc, -D - 0.0004)))
        hud(box("bar", (0.003 * U, 0.0425 * U, 1e-6), flat(col)), Vector((xl + 0.003 * U, yc, -D - 0.0003)))
        e = Vector((xl + w if side == "L" else xl, yc, 0))
        a2 = Vector((pa.x, pa.y, 0))
        dvec = a2 - e
        nn = Vector((-dvec.y, dvec.x, 0)).normalized() * 0.0011 * U
        hud(mesh_obj("ld", [e - nn, e + nn, a2 + nn, a2 - nn], [(0, 1, 2, 3)], flat(col)), Vector((0, 0, -D - 0.0002)))
        n = 20
        hud(mesh_obj("dt", [a2 + Vector((0.007 * U * math.cos(2 * math.pi * i / n), 0.007 * U * math.sin(2 * math.pi * i / n), 0)) for i in range(n)],
                     [tuple(range(n))], flat(col)), Vector((0, 0, -D - 0.0001)))
t = text("후보 B 홈 자세(6관절 0°) — 관절 번호·회전축·모듈", 0.034 * U, (0.1, 0.11, 0.13), (0, 0, 0), (0, 0, 0), "LEFT")
hud(t, Vector((X0 + 0.025 * (X1 - X0), Y1f - 0.05 * U, -D)))
t = text("화살표 = 회전축(오른손 방향), 원호 = 도는 방향 · 하우징·쿠션 v1.7", 0.021 * U, (0.25, 0.27, 0.3), (0, 0, 0), (0, 0, 0), "LEFT")
hud(t, Vector((X0 + 0.025 * (X1 - X0), Y1f - 0.095 * U, -D)))
render("zero_joints.png")
clear_temp()

# 4. v1.8과 나란히(정면도, 같은 축척): 위 B, 아래 v1.8
DZ = -0.75
ARM18 = build_arm(V18, Vector((0, 0, DZ)), tag="v18_")
lo18, hi18 = Vector(V18["bbox_m"]["min"]), Vector(V18["bbox_m"]["max"])
xmid = (min(lo.x, lo18.x) + max(hi.x, hi18.x)) / 2
camera((xmid, -4.0, (hi.z + DZ) / 2 + 0.05), (xmid, 0.0, (hi.z + DZ) / 2 + 0.05), ortho=1.55, res=(1600, 1600))
CYC.hide_render = True
yN = min(lo.y, lo18.y) - 0.05
for cand, dz, title in ((B, 0.0, "v1.9 후보 B · 아래팔 340 · 윗팔 380 · 머리 팔 300 mm (비율 0.89)"),
                        (V18, DZ, "지금 v1.8 · 아래팔 210 · 윗팔 570 · 머리 팔 360 mm (비율 0.37)")):
    JJ = {k: Vector(v["origin_m"]) + Vector((0, 0, dz)) for k, v in cand["joints"].items()}
    lb, hb = Vector(cand["bbox_m"]["min"]), Vector(cand["bbox_m"]["max"])
    note(title, Vector((xmid, yN, hb.z + dz + 0.07)), "xz", 0.03)
    seg2(Vector((xmid - 0.7, yN, dz)), Vector((xmid + 0.7, yN, dz)), 0.0012, (0.3, 0.32, 0.35), "xz")
    zl = dz - 0.04
    dim(Vector((JJ["j1_base_yaw"].x, yN, zl)), Vector((JJ["j2_elbow_yaw"].x, yN, zl)), Vector((0, 0, 0)), "아래팔 %d" % cand["link_mm"]["lower_arm_La"], "xz", ext=False, ts=0.024)
    dim(Vector((JJ["j2_elbow_yaw"].x, yN, zl)), Vector((JJ["j3b_follow"].x, yN, zl)), Vector((0, 0, 0)), "윗팔 %d" % cand["link_mm"]["upper_parallelogram_Lp"], "xz", ext=False, ts=0.024)
    dim(Vector((lb.x, yN, zl - 0.06)), Vector((hb.x, yN, zl - 0.06)), Vector((0, 0, 0)), "전체 길이 %d · 높이 %d" % (cand["overall_mm"]["length_x"], cand["overall_mm"]["height_z_from_desk"]), "xz", ext=False, ts=0.024)
    for k in ("j1_base_yaw", "j2_elbow_yaw", "j3b_follow", "j4_swivel_yaw", "j5_tilt_pitch"):
        dot(Vector((JJ[k].x, yN, JJ[k].z)), 0.006, (0.85, 0.25, 0.2), "xz")
world.node_tree.nodes["Background"].inputs[0].default_value = (0.80, 0.81, 0.83, 1)
render("compare_zero_side.png")
print("DONE")
