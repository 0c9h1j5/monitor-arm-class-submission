"""D07 장면(v2.0 사진형 수직 다관절 6축) 5자세 스크린샷 렌더 스크립트.

자세마다 측면 시점 + 웹캠 + 베이스 앞면 카메라(clamp_cam) 세 화면과 판정 값을 한 장에 넣는다.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/render_scene.py
"""
from pathlib import Path
import math
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont

import armlib as A

ROOT = Path(__file__).resolve().parent.parent
SCENE = ROOT / "scenes" / "monitor_arm.xml"
OUT = ROOT / "docs" / "img"
FONT_PATHS = [
    "/System/Library/Fonts/AppleSDGothicNeo.ttc",
    "/System/Library/Fonts/Supplemental/AppleGothic.ttf",
]


def load_font(size: int):
    for p in FONT_PATHS:
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def free_cam(lookat, dist: float, az: float, el: float) -> mujoco.MjvCamera:
    cam = mujoco.MjvCamera()
    cam.lookat[:] = lookat
    cam.distance = dist
    cam.azimuth = az
    cam.elevation = el
    return cam


def draw_tag(dr: ImageDraw.ImageDraw, xy, text: str, fnt) -> None:
    bb = dr.textbbox(xy, text, font=fnt)
    dr.rounded_rectangle(
        (bb[0] - 8, bb[1] - 5, bb[2] + 8, bb[3] + 5),
        radius=6,
        fill=(20, 24, 30, 185),
    )
    dr.text(xy, text, font=fnt, fill=(255, 255, 255))


def render_pose(m: mujoco.MjModel, key_name: str, label: str, out_name: str) -> None:
    d = mujoco.MjData(m)
    key_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, key_name)
    mujoco.mj_resetDataKeyframe(m, d, key_id)
    mujoco.mj_forward(m, d)
    for _ in range(200):
        mujoco.mj_step(m, d)

    pm = A.pose_metrics(m, d)
    cl = A.clearances(m, d)
    site_mat = d.site_xmat[m.site("monitor_center").id].reshape(3, 3)
    normal = -site_mat[:, 1]
    pitch_deg = -math.degrees(math.asin(float(np.clip(normal[2], -1.0, 1.0))))
    roll_deg = pm["roll_deg"]
    is_portrait = roll_deg > 45.0

    opt = mujoco.MjvOption()
    opt.sitegroup[:] = 1
    opt.frame = mujoco.mjtFrame.mjFRAME_NONE

    # 위 왼쪽: 3D 측면 대각선 시점
    w_main, h_main = 1040, 720
    r_main = mujoco.Renderer(m, h_main, w_main)
    r_main.update_scene(d, free_cam([0.06, -0.18, 0.90], 2.58, 154, -15), opt)
    im_main = Image.fromarray(r_main.render())
    r_main.close()

    # 위 오른쪽: 모니터 웹캠 시점 (세로형일 때는 90도 영상 보정)
    w_cam, h_cam = 560, 720
    if is_portrait:
        r_cam = mujoco.Renderer(m, w_cam, h_cam)
        r_cam.update_scene(d, "webcam", opt)
        im_cam = Image.fromarray(np.rot90(r_cam.render(), k=1))
        cam_label = "웹캠 (세로형 90° 보정, fovy 75°)"
    else:
        r_cam = mujoco.Renderer(m, h_cam, w_cam)
        r_cam.update_scene(d, "webcam", opt)
        im_cam = Image.fromarray(r_cam.render())
        cam_label = "웹캠 (webcam, fovy 75°)"
    r_cam.close()

    # 아래 왼쪽: 클램프 카메라 (1280x720 비율, fovy 62°)
    w_cl, h_cl = 960, 540
    r_cl = mujoco.Renderer(m, h_cl, w_cl)
    r_cl.update_scene(d, "clamp_cam", opt)
    im_cl = Image.fromarray(r_cl.render())
    r_cl.close()

    W, H = w_main + w_cam, h_main + h_cl
    canvas = Image.new("RGB", (W, H), (246, 247, 249))
    canvas.paste(im_main, (0, 0))
    canvas.paste(im_cam, (w_main, 0))
    canvas.paste(im_cl, (0, h_main))

    dr = ImageDraw.Draw(canvas, "RGBA")
    dr.line([(w_main, 0), (w_main, h_main)], fill=(210, 214, 220, 255), width=3)
    dr.line([(0, h_main), (W, h_main)], fill=(210, 214, 220, 255), width=3)
    dr.line([(w_cl, h_main), (w_cl, H)], fill=(210, 214, 220, 255), width=3)
    f_title = load_font(20)
    f_sub = load_font(17)
    f_info = load_font(19)

    # 클램프 카메라 영상 위에 눈·모니터 하단 투영점 표시 (R-17)
    sx = w_cl / 1280.0
    vis = A.clamp_visibility(m, d)
    for s, key in (("eye_left_site", "eye_left_site"), ("eye_right_site", "eye_right_site"), ("neck_right", "neck")):
        px = A.project(m, d, "clamp_cam", d.site_xpos[m.site(s).id])
        if A.in_frame(px):
            x, y = px * sx + np.array([0, h_main])
            if vis[key]:
                dr.ellipse((x - 8, y - 8, x + 8, y + 8), outline=(40, 210, 90, 255), width=3)
            else:  # 다른 물체에 가려 안 보이는 자리
                dr.line([(x - 8, y - 8), (x + 8, y + 8)], fill=(230, 40, 40, 255), width=4)
                dr.line([(x - 8, y + 8), (x + 8, y - 8)], fill=(230, 40, 40, 255), width=4)
    for P in A.monitor_bottom_points(m, d):
        px = A.project(m, d, "clamp_cam", P)
        if A.in_frame(px):
            x, y = px * sx + np.array([0, h_main])
            dr.rectangle((x - 5, y - 5, x + 5, y + 5), outline=(255, 140, 20, 255), width=3)

    draw_tag(
        dr, (18, 16),
        f"{label} — 거리 {pm['dist_m'] * 100:.0f} cm · 기울기 {pitch_deg:+.0f}° · 피벗 {roll_deg:.0f}°",
        f_title,
    )
    draw_tag(dr, (18, h_main - 40),
             "빨간 점: 눈 · 노란 점: 화면 중심 · 분홍 점: ToF 6개 · 주황 반투명 면: 가상 벽 80 mm", f_sub)
    draw_tag(dr, (w_main + 18, 16), cam_label, f_title)
    draw_tag(dr, (18, h_main + 14), f"베이스 앞면 카메라 (clamp_cam, fovy 75°) — 초록 원: 보임 · 빨간 X: 가림 (눈·목) · 주황 네모: 모니터 하단 · 눈 {int(vis['eye_left_site']) + int(vis['eye_right_site'])}/2 목 {'O' if vis['neck'] else 'X'}", f_sub)

    arm = A.arm_body_ids(m)
    tof = {s: A.tof_cone(m, d, s, arm) for s in A.BOTTOM_TOFS + A.REAR_TOFS}

    def mm(v):
        return "-" if not np.isfinite(v) else f"{v * 1000:.0f} mm"

    lines = [
        ("이 자세의 값", True),
        (f"눈–화면 거리 {pm['dist_m']:.3f} m (R-01)", False),
        (f"{pm['ref_label']} 높이 오차 {pm['height_err_mm']:.1f} mm (R-02)", False),
        (f"화면 법선–시선 {pm['angle_deg']:.1f}° (R-03)", False),
        (f"책상 여유 {cl['desk_mm']:.0f} mm (R-10)", False),
        (f"가상 벽 여유 {cl['wall_mm']:.0f} mm (R-15, {cl['wall_geom']})", False),
        ("ToF (원뿔 27°)", True),
        (f"하단 좌 {mm(tof['tof_bottom_l'])} · 우 {mm(tof['tof_bottom_r'])} · 세로 {mm(tof['tof_bottom_portrait'])}", False),
        (f"뒤: 팔꿈치 {mm(tof['tof_elbow_rear'])} · 손목 {mm(tof['tof_wrist_rear'])} · 모니터 {mm(tof['tof_monitor_rear'])}", False),
    ]
    y = h_main + 24
    for text, head in lines:
        dr.text((w_cl + 28, y), text, font=f_title if head else f_info,
                fill=(30, 34, 40) if head else (70, 76, 86))
        y += 40 if head else 34
        if head:
            y += 2

    OUT.mkdir(parents=True, exist_ok=True)
    canvas.save(OUT / out_name)


def render_overview(m: mujoco.MjModel) -> None:
    """앉은 자세에서 책상 위 물품·케이블 막대·베이스 앞면 카메라·가상 벽이 같이 보이는 한 장."""
    d = mujoco.MjData(m)
    A.reset_to_key(m, d, "seated")
    opt = mujoco.MjvOption()
    opt.sitegroup[:] = 1
    r = mujoco.Renderer(m, 900, 1600)
    r.update_scene(d, free_cam([0.10, 0.10, 0.95], 1.75, 125, -28), opt)
    im = Image.fromarray(r.render())
    r.close()
    dr = ImageDraw.Draw(im, "RGBA")
    draw_tag(dr, (18, 16), "장면 v2.0 수직 다관절 V3 — 책상 물품 3개 · 케이블 막대 · 베이스 앞면 카메라 · ToF 6개 · 가상 벽 80 mm", load_font(22))
    im.save(OUT / "scene_overview.png")


def main() -> None:
    m = A.load_model()
    poses = [
        ("seated", "똑바로 앉기 (seated)", "scene_seated.png"),
        ("lean_forward", "앞으로 숙이기 (lean_forward)", "scene_lean_forward.png"),
        ("reclined", "의자에 기대 눕기 (reclined)", "scene_reclined.png"),
        ("standing", "서기 (standing)", "scene_standing.png"),
        ("portrait", "세로형 피벗 (portrait, 90°)", "scene_portrait.png"),
    ]
    for key, label, fname in poses:
        render_pose(m, key, label, fname)
    render_overview(m)
    print("saved:", *[OUT / f for _, _, f in poses], OUT / "scene_overview.png")


if __name__ == "__main__":
    main()
