"""v2.1 옆 시점: 5자세에서 화면이 얼굴(머리) 정면과 나란히 기우는지 보인다(docs/img/scene_side_tilt.png).

빨간 선 = 시선선(눈 → 얼굴 정면), 파란 선 = 화면 법선(화면 중심 → 앞). 위에 머리 피치·화면 틸트·R-02·R-03 값.
실행: uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/render_side.py
"""
import mujoco
import numpy as np
from PIL import Image, ImageDraw

import armlib as A
from render_scene import load_font

W, H = 720, 600
KEYS = [("seated", "앉기"), ("lean_forward", "숙이기(거북목 정지)"), ("reclined", "기대 눕기"), ("standing", "서기"), ("portrait", "세로")]


def main():
    m = A.load_model()
    for g in range(m.ngeom):
        if m.geom(g).name in ("monitor_panel", "monitor_screen", "vesa_plate"):
            m.geom_rgba[g, 3] = 0.45
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, H, W)
    font, font2 = load_font(24), load_font(20)
    tiles = []
    for key, label in KEYS:
        A.reset_to_key(m, d, key)
        pm = A.pose_metrics(m, d)
        eye = d.site_xpos[m.site("eye_center").id].copy()
        cen = d.site_xpos[m.site("monitor_center").id].copy()
        f = d.xmat[m.body("user_head").id].reshape(3, 3)[:, 1]
        nrm = -d.site_xmat[m.site("monitor_center").id].reshape(3, 3)[:, 1]
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [0.0, 0.5 * (eye[1] + cen[1]), 0.5 * (eye[2] + cen[2])]
        cam.distance, cam.azimuth, cam.elevation = 1.9, 0.0, 0.0  # +x 쪽에서 −x를 봄(옆)
        r.update_scene(d, cam)
        img = Image.fromarray(r.render())
        dr = ImageDraw.Draw(img)
        # 투영
        fovy = m.vis.global_.fovy
        cp = np.array(cam.lookat) + cam.distance * np.array([1.0, 0, 0])

        def pj(p):
            v = p - cp
            fy = H / 2 / np.tan(np.radians(fovy) / 2)
            return (W / 2 + fy * (-v[1]) / (-v[0]) * -1 * -1, H / 2 - fy * v[2] / (-v[0]))
        dr.line([pj(eye), pj(eye + 0.75 * pm["dist_m"] * f)], fill=(220, 30, 30), width=4)
        dr.line([pj(cen), pj(cen + 0.25 * nrm)], fill=(30, 90, 220), width=4)
        dr.rectangle((0, 0, W, 64), fill=(255, 255, 255))
        dr.text((12, 4), label, font=font, fill=(20, 20, 20))
        dr.text((12, 34), f"머리 피치 {pm['head_pitch_deg']:+.0f}° · 화면 틸트 {pm['screen_tilt_deg']:+.0f}° · 시선선 {pm['height_err_mm']:.1f} mm · 법선–얼굴 {pm['angle_deg']:.1f}°",
                font=font2, fill=(60, 60, 60))
        tiles.append(img)
    g = Image.new("RGB", (3 * W, 2 * H), (255, 255, 255))
    for i, t in enumerate(tiles):
        g.paste(t, ((i % 3) * W, (i // 3) * H))
    dr = ImageDraw.Draw(g)
    dr.text((2 * W + 20, H + 40), "빨강: 시선선(눈 → 얼굴 정면)\n파랑: 화면 법선(화면 앞)\nv2.1: 화면 법선 = 얼굴 정면,\n화면 중심 = 시선선 위", font=font, fill=(30, 30, 30))
    g.save(A.ROOT / "docs" / "img" / "scene_side_tilt.png", optimize=True)
    print("saved docs/img/scene_side_tilt.png")


if __name__ == "__main__":
    main()
