"""v1.9 후보 보기용 그림(판정 아님): 지금 v1.8 + 후보 A·B·C를 candidates.json 관절각으로 MuJoCo 오프스크린 렌더.

후보마다 2×2 시트(3/4 앞 앉기, 3/4 앞 서기(모션데스크 상승), 위에서 본 앉기, 3/4 앞 세로 피벗) → img/cand_*.png,
네 후보 나란히 img/compare_seated.png · img/compare_standing.png.
아래팔(파랑)·윗팔 평행사변형(주황)·머리 팔(초록)에 길이(mm) 라벨, 클램프 위치와 책상 뒤 가운데 표시.

실행: uv run --with mujoco==4.0.1 --with numpy --with pillow python docs/compare/v19/render_v19.py
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
OUT = HERE / "img"
sys.path.insert(0, str(HERE))
import design_v19 as D  # noqa: E402
import pick_v19 as P  # noqa: E402

C = json.load(open(HERE / "candidates.json", encoding="utf-8"))
W, H = 960, 720
FONT = "/System/Library/Fonts/AppleSDGothicNeo.ttc"
LINK_COL = {"lower": (40, 110, 220), "upper": (235, 120, 30), "head": (40, 170, 80)}
LINK_GEOMS = {
    "lower": ("lower_arm",),
    "upper": ("lift_bar_top", "lift_bar_top_a", "lift_bar_top_b", "lift_bar_bottom", "lift_actuator"),
    "head": ("head_arm", "head_hub"),
}
SHORT = {"지금 (v1.8)": "now", "후보 A": "A", "후보 B": "B", "후보 C": "C"}


def font(n):
    return ImageFont.truetype(FONT, n)


def build(p, dz=0.0):
    """후보 치수 변형 장면. dz > 0이면 모션데스크: 책상·물품·클램프를 dz 올리고 다리는 늘린다."""
    s = D.variant_xml(p["La"], p["Lp"], p["c"], bx=p["bx"])
    s = s.replace('offwidth="1600" offheight="1000"', f'offwidth="{W}" offheight="{H}"')
    if dz:
        s = s.replace('<body name="desk" pos="0 0 0">', f'<body name="desk" pos="0 0 {dz:.4f}">')
        for leg in ("fl", "fr", "bl", "br"):
            a = f'name="desk_leg_{leg}" type="box" pos="'
            i = s.index(a) + len(a)
            j = s.index('"', i)
            x, y, _ = s[i:j].split()
            s = s[:i] + f"{x} {y} {0.345 - dz / 2:.4f}" + s[j:]
            a2 = 'size="0.02 0.02 0.345"'
            k = s.index(a2, j)
            s = s[:k] + f'size="0.02 0.02 {0.345 + dz / 2:.4f}"' + s[k + len(a2):]
        for b, xy in (("item_laptop", "0.12 0.12"), ("item_mug", "-0.40 -0.10"), ("item_speaker", "-0.52 -0.15")):
            s = s.replace(f'<body name="{b}" pos="{xy} 0.72">', f'<body name="{b}" pos="{xy} {0.72 + dz:.4f}">')
        s = s.replace(f'<body name="arm_base" pos="{p["bx"]:.4f} 0.32 0.72">', f'<body name="arm_base" pos="{p["bx"]:.4f} 0.32 {0.72 + dz:.4f}">')
    m = mujoco.MjModel.from_xml_string(s.replace('file="', f'file="{D.A.SCENE.parent}/'))
    for k, names in LINK_GEOMS.items():
        for n in names:
            g = m.geom(n).id
            m.geom_matid[g] = -1
            m.geom_rgba[g] = [*(np.array(LINK_COL[k]) / 255), 1]
    for n, a in (("monitor_panel", 0.30), ("monitor_screen", 0.18)):  # 모니터를 비쳐 보이게 해 뒤의 팔이 보이도록
        g = m.geom(n).id
        if m.geom_matid[g] >= 0:
            m.geom_rgba[g] = m.mat_rgba[m.geom_matid[g]]
            m.geom_matid[g] = -1
        m.geom_rgba[g][3] = a
    return m


def pose(m, q, key):
    d = mujoco.MjData(m)
    kid = m.key(key).id
    d.qpos[:] = D.A.q7(np.array(q))
    d.mocap_pos[:] = m.key_mpos[kid].reshape(-1, 3)
    d.mocap_quat[:] = m.key_mquat[kid].reshape(-1, 4)
    mujoco.mj_forward(m, d)
    return d


def cam(lookat, dist, az, el):
    c = mujoco.MjvCamera()
    c.lookat[:] = lookat
    c.distance, c.azimuth, c.elevation = dist, az, el
    return c


def render(m, d, c, ortho=0.0):
    """ortho > 0이면 멀리서 좁은 화각(ortho°)으로 거의 직교처럼 본다. 벽(그룹 2)은 숨기고 선으로 그린다."""
    if ortho:
        m.vis.global_.fovy = ortho
    r = mujoco.Renderer(m, H, W)
    opt = mujoco.MjvOption()
    opt.sitegroup[:] = 0
    opt.geomgroup[:] = [1, 1, 0 if ortho else 1, 0, 0, 0]
    opt.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = 0
    r.update_scene(d, camera=c, scene_option=opt)
    img = Image.fromarray(r.render())
    gl = r.scene.camera[0]
    pos, fwd, up = np.array(gl.pos), np.array(gl.forward), np.array(gl.up)
    right = np.cross(fwd, up)
    near, top = gl.frustum_near, gl.frustum_top
    ctr = gl.frustum_center

    def proj(P_):
        v = np.asarray(P_) - pos
        z = v @ fwd
        x, y = v @ right, v @ up
        sx = (x / z * near - ctr) / (top * W / H)
        sy = y / z * near / top
        return (W / 2 + sx * W / 2, H / 2 - sy * H / 2)

    r.close()
    return img, proj


def tag(dr, xy, text, col, f, anchor_xy=None, off=(0, 0), at=None):
    x, y = at if at is not None else (xy[0] + off[0], xy[1] + off[1])
    bb = dr.textbbox((x, y), text, font=f)
    if anchor_xy is not None:
        dr.line([anchor_xy, ((bb[0] + bb[2]) / 2, (bb[1] + bb[3]) / 2)], fill=col, width=2)
        dr.ellipse([anchor_xy[0] - 4, anchor_xy[1] - 4, anchor_xy[0] + 4, anchor_xy[1] + 4], fill=col)
    dr.rounded_rectangle((bb[0] - 6, bb[1] - 4, bb[2] + 6, bb[3] + 4), radius=5, fill=(255, 255, 255, 230), outline=col, width=2)
    dr.text((x, y), text, font=f, fill=col)


def annotate(img, proj, m, d, p, title, view, dz=0.0):
    img = img.convert("RGBA")
    ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
    dr = ImageDraw.Draw(ov)
    f = font(22)
    x = lambda b: d.xpos[m.body(b).id].copy()
    low = np.array([0, 0, -0.070])
    mids = {
        "lower": ((x("j1_link") + low + x("j2_link") + low) / 2, f"아래팔 {p['La'] * 1000:.0f}"),
        "upper": ((x("j2_link") + x("head_post")) / 2, f"윗팔 {p['Lp'] * 1000:.0f}"),
        "head": ((x("j4_swivel") + x("j5_tilt")) / 2, f"머리 팔 {p['c'] * 1000:.0f}"),
    }
    # 라벨은 빈 자리(3/4: 왼쪽 위 벽, 위: 오른쪽 아래 책상)에 고정하고 지시선으로 잇는다
    slots = {"head": (30, 80), "upper": (30, 130), "lower": (30, 180), "clamp": (30, 230)} if view != "top" else \
        {"head": (640, 440), "upper": (640, 490), "lower": (640, 540), "clamp": (640, 590)}
    for k, (P_, t) in mids.items():
        a = proj(P_)
        tag(dr, a, t + " mm", LINK_COL[k], f, anchor_xy=a, at=slots[k])
    base = x("arm_base")
    cl = proj(base)
    tag(dr, cl, f"클램프 x {p['bx'] * 1000:+.0f} mm", (180, 30, 30), f, anchor_xy=cl, at=slots["clamp"])
    if abs(p["bx"]) > 1e-6:
        c0 = proj(np.array([0, 0.33, 0.72 + dz]))
        dr.ellipse([c0[0] - 6, c0[1] - 6, c0[0] + 6, c0[1] + 6], outline=(110, 110, 110), width=3)
        dr.text((c0[0] + 10, c0[1] + 10), "책상 뒤 가운데", font=font(18), fill=(90, 90, 90))
    if view == "top":
        w0, w1 = proj(np.array([-0.6, 0.43, 0.72])), proj(np.array([0.6, 0.43, 0.72]))
        dr.line([w0, w1], fill=(20, 20, 20), width=4)
        dr.text((w0[0] + 4, w0[1] - 28), "벽", font=font(20), fill=(20, 20, 20))
        v0, v1 = proj(np.array([-0.6, 0.35, 0.72])), proj(np.array([0.6, 0.35, 0.72]))
        dr.line([v0, v1], fill=(200, 40, 40), width=2)
        dr.text((v1[0] - 150, v1[1] + 2), "벽 여유 80 mm", font=font(17), fill=(200, 40, 40))
    dr.rectangle((0, 0, W, 44), fill=(255, 255, 255, 215))
    dr.text((14, 8), title, font=font(24), fill=(20, 20, 20))
    return Image.alpha_composite(img, ov).convert("RGB")


VIEW34 = dict(dist=1.9, az=62, el=-34)


def panel(name, kind):
    p = P.CANDS[name]
    r = C[name]["poses"]
    if kind == "seated":
        m = build(p)
        d = pose(m, r["seated"]["q"], "seated")
        img, pj = render(m, d, cam([-0.12, 0.10, 1.00], **VIEW34))
        return annotate(img, pj, m, d, p, f"{name} · 앉기 (3/4 앞)", "34")
    if kind == "standing":
        st = r["standing"]
        m = build(p, st["dz"])
        d = pose(m, st["q"], "standing")
        img, pj = render(m, d, cam([-0.12, 0.10, 1.15], dist=2.4, az=62, el=-30))
        return annotate(img, pj, m, d, p, f"{name} · 서기 (모션데스크 +{st['rise_mm']:.0f} mm)", "34", st["dz"])
    if kind == "top":
        m = build(p)
        d = pose(m, r["seated"]["q"], "seated")
        img, pj = render(m, d, cam([-0.10, 0.10, 0.9], dist=6.0, az=90, el=-89.9), ortho=9.5)
        return annotate(img, pj, m, d, p, f"{name} · 위에서 본 앉기 (팔 접힘·클램프·벽)", "top")
    if kind == "portrait":
        m = build(p)
        d = pose(m, r["portrait"]["q"], "portrait")
        img, pj = render(m, d, cam([-0.12, 0.10, 1.05], **VIEW34))
        return annotate(img, pj, m, d, p, f"{name} · 세로 피벗", "34")


def header(name, w):
    p = P.CANDS[name]
    r = C[name]["poses"]
    img = Image.new("RGB", (w, 70), (245, 246, 248))
    dr = ImageDraw.Draw(img)
    t = (f"{name}   아래팔 {p['La'] * 1000:.0f} · 윗팔 {p['Lp'] * 1000:.0f} · 머리 팔 {p['c'] * 1000:.0f} mm "
         f"(비 {p['La'] / p['Lp']:.2f}, 합 {(p['La'] + p['Lp'] + p['c']) * 1000:.0f} mm)   클램프 x {p['bx'] * 1000:+.0f} mm   "
         f"서기 모션데스크 +{r['standing']['rise_mm']:.0f} mm   숙이기 {r['lean_forward']['frac'] * 100:.0f}% 정지")
    dr.text((18, 18), t, font=font(28), fill=(20, 20, 20))
    return img


def grid(imgs, cols, top=None):
    rows = (len(imgs) + cols - 1) // cols
    th = top.height if top else 0
    out = Image.new("RGB", (cols * W, rows * H + th), (255, 255, 255))
    if top:
        out.paste(top, (0, 0))
    for i, im in enumerate(imgs):
        out.paste(im, ((i % cols) * W, th + (i // cols) * H))
    return out


def main():
    OUT.mkdir(exist_ok=True)
    seated, standing = [], []
    for name in P.CANDS:
        ims = [panel(name, k) for k in ("seated", "standing", "top", "portrait")]
        seated.append(ims[0])
        standing.append(ims[1])
        grid(ims, 2, header(name, 2 * W)).save(OUT / f"cand_{SHORT[name]}.png", optimize=True)
        print("saved", OUT / f"cand_{SHORT[name]}.png", flush=True)
    note = Image.new("RGB", (4 * W, 56), (245, 246, 248))
    ImageDraw.Draw(note).text((18, 12), "파랑 아래팔 · 주황 윗팔(평행사변형) · 초록 머리 팔, 길이 mm. 빨간 라벨 = 클램프 자리(책상 뒤 끝), 회색 원 = 책상 뒤 가운데. 보기용 그림(판정 아님)", font=font(26), fill=(30, 30, 30))
    grid(seated, 4, note).save(OUT / "compare_seated.png", optimize=True)
    grid(standing, 4, note).save(OUT / "compare_standing.png", optimize=True)
    print("saved compare")


if __name__ == "__main__":
    main()
