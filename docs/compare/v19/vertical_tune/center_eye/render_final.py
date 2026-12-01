"""경유점·클램프 앞 이동 결과 그림(clamp_forward.json, 보기용).

- clamp_side.png: V3 앉기 옆 시점, 클램프 앞 이동 0·50·100·150·200 mm 나란히(빨강 눈 높이선, 빨강 세로선 = 책상 뒤 끝).
- final_grid_{V4_0,V3_50}_{wall,nowall}.png: 통과 안 5자세(3/4 앞, 모니터 반투명).
- final_path_{V4_0,V3_50}_wall.mp4: 벽 있음 앉기 → 기대기 이동(사람도 앉기 → 기대기로 같이 옮김).

실행: uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python docs/compare/v19/vertical_tune/center_eye/render_final.py
"""
import json
import sys
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import ImageDraw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent.parent))
sys.path.insert(0, str(HERE.parent.parent / "vertical_vs_b"))
sys.argv = [sys.argv[0], "wall"]
import render_tune as RT  # noqa: E402
import render_v19 as R  # noqa: E402

CF = json.load(open(HERE / "clamp_forward.json", encoding="utf-8"))
W, H = R.W, R.H


def row(arm, fwd):
    return next(r for r in CF if r["arm"] == arm and abs(r["fwd_mm"] - fwd) < 1)


def side(r):
    o = r["result"]
    m = RT.cand_model(o["params"], True)
    d = mujoco.MjData(m)
    RT.set_pose(m, d, o["wall"]["seated"]["q"], "seated")
    img, pj = R.render(m, d, R.cam([-0.15, 0.0, 1.0], dist=2.1, az=180, el=-4))
    dr = ImageDraw.Draw(img)
    a, b = pj(np.array([0, -0.9, 1.2])), pj(np.array([0, 0.45, 1.2]))
    dr.line([a, b], fill=(210, 30, 30), width=2)
    e0, e1 = pj(np.array([-0.25, 0.35, 0.72])), pj(np.array([-0.25, 0.35, 0.60]))
    dr.line([e0, (e0[0], e0[1] - 120)], fill=(210, 30, 30), width=2)
    dr.rectangle((0, 0, W, 44), fill=(255, 255, 255))
    dr.text((14, 8), f"V3 · 클램프 앞 {r['fwd_mm']:.0f} mm · 책상 점유 {r['occupy_mm']:.0f} mm", font=R.font(24), fill=(20, 20, 20))
    ok = r["n_fail_all"] == 0
    st = "전부 통과" if ok else f"실패 {r['n_fail_all']}건: " + (r["path_why"] if r["path_why"] != "앉기부터 실패" else "앉기 " + o["wall"]["seated"]["why"])
    st += f" · 벽 있음 숙이기 {r['lean_wall'] if r['lean_wall'] is not None else '—'}"
    dr.rectangle((0, H - 40, W, H), fill=(255, 255, 255))
    dr.text((14, H - 34), st, font=R.font(19), fill=(20, 110, 40) if ok else (190, 30, 30))
    return img


def grid(r, mode, tag):
    o = dict(r["result"])
    o["name"] = f"{r['arm']} · 클램프 앞 {r['fwd_mm']:.0f} mm"
    if not o[mode].get("lean_forward", {}).get("q"):
        o[mode]["lean_forward"] = dict(o[mode]["seated"], margin=-1.0, frac=0.0)
    RT.TR, RT.MODE = o, mode
    g = R.grid([RT.cand_panel(k) for k, _ in RT.POSES], 3)
    g.resize((g.width * 2 // 3, g.height * 2 // 3)).save(HERE / f"final_grid_{tag}_{mode}.png", optimize=True)


def mocap_lerp(s):
    cur = RT.TU.CUR
    a, b = cur.key("seated").id, cur.key("reclined").id
    p = (1 - s) * cur.key_mpos[a] + s * cur.key_mpos[b]
    q = (1 - s) * cur.key_mquat[a] + s * cur.key_mquat[b]
    q = q.reshape(-1, 4)
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    return p.reshape(-1, 3), q


def video(r, tag):
    o = r["result"]
    qs = o["wall"]["path_sr"]["q_path"]
    m = RT.cand_model(o["params"], True)
    d = mujoco.MjData(m)
    seq = [qs[0]] * 10 + qs + [qs[-1]] * 12
    with imageio.get_writer(HERE / f"final_path_{tag}_wall.mp4", fps=15, codec="libx264", quality=7, macro_block_size=8) as wr:
        for i, q in enumerate(seq):
            s = min(max(i - 10, 0), len(qs) - 1) / (len(qs) - 1)
            d.qpos[:] = q
            d.mocap_pos[:], d.mocap_quat[:] = mocap_lerp(s)
            mujoco.mj_forward(m, d)
            img, pj = R.render(m, d, R.cam([-0.15, 0.0, 1.0], dist=2.3, az=62, el=-28))
            dr = ImageDraw.Draw(img)
            dr.rectangle((0, 0, W, 44), fill=(255, 255, 255))
            dr.text((14, 8), f"{r['arm']} · 클램프 앞 {r['fwd_mm']:.0f} mm · 벽 있음 앉기 → 기대기 ({r['t_path_wall']:.2f} s, 속도 한도 기준)", font=R.font(22), fill=(20, 20, 20))
            wr.append_data(np.array(img))


def main():
    R.grid([side(row("V3", f)) for f in (0, 50, 100, 150, 200)], 5).save(HERE / "clamp_side.png", optimize=True)
    print("saved clamp_side")
    for arm, fwd, tag in (("V4", 0, "V4_0"), ("V3", 50, "V3_50")):
        r = row(arm, fwd)
        for mode in ("wall", "nowall"):
            grid(r, mode, tag)
        video(r, tag)
        print("saved", tag)


if __name__ == "__main__":
    main()
