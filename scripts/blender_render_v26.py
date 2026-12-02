"""v2.6 Blender 렌더(병합 판단용): docs/blender/poses/*.obj(사람 대역·의자 포함) + poses.json → docs/blender/v26/*.png

- pose_<자세>.png : 다섯 자세, 같은 3/4 뒤쪽 옆 시점(어깨·팔꿈치·손목이 모니터에 안 가림, 뒷벽은 그리지 않음)
- side_<자세>.png : 다섯 자세, 같은 옆 시점(팔 쪽 −x에서)
- sensors_closeup.png : 서기에서 모니터 아래 뒤쪽 근접(VESA 판 아래 ToF 3개·뒤 ToF 2개의 빛 원뿔, 베이스 앞면 카메라)
- recline_side.png : 기대 눕기 옆 시점(머리 기울기 +14°와 화면 기울기가 나란한지)
scripts/blender_render.py(데스커형 v1.x)와 docs/blender/renders/는 건드리지 않는다.

실행(먼저 export_blender.py로 poses·json을 만든다):
    blender -b -P scripts/blender_render_v25.py
"""
import json
import math
from pathlib import Path

import bpy
from mathutils import Vector

ROOT = Path(__file__).resolve().parent.parent
BL = ROOT / "docs" / "blender"
OUT = BL / "v26"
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
        if not person and o.name.startswith("person_"):
            o.hide_render = True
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
        cylinder_between(e, e + f * (Vector(P["monitor_center"]) - e).length, 0.003, M["gaze"], "gaze")  # 시선선(머리 정면), 사람 몸은 OBJ의 person_*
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
