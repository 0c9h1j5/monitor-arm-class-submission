"""v2.0 참고 영상 동작(CyboPal류 '대기 → 다가옴 → 복귀')을 확정 장면에서 다시 판정하고 영상으로 남긴다.

목표(v1.9 vertical_tune과 같은 정의, 추정): 사람은 앉기 자세 그대로.
  - 대기: 앉기 화면 중심에서 20 mm 위, 화면을 세움(기울기 0).
  - 다가옴: 사용자 쪽으로 300 mm, 화면 중심 = 눈 높이 + 30 mm, 화면이 눈을 봄(눈–화면 약 290 mm, R-01보다 가까움 — 영상 재현용).
대기 → 다가옴 → 복귀를 화면 기준 직선 40등분씩 연속 역기구학(armlib.ik)으로 따라간다.
판정: 접촉 0 · 관절 한도 · 책상 50 mm · 팔–모니터 자기 여유 5 mm, 벽 있음이면 벽 80 mm 더. 벽 없음은 책상 뒤 끝 밖 돌출을 적는다.
결과: 표 출력, docs/media/approach_demo.mp4(벽 있음, 앞 대각선 시점).

실행 예:
    uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/video_motion.py
"""
from __future__ import annotations

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw

import armlib as A
import vertical_kin as VK
from render_scene import load_font


def look_at_R(center, eye):
    """화면 앞(로컬 −y)이 eye를 보도록, 화면 가로(로컬 x)는 수평인 자세."""
    n = (eye - center) / np.linalg.norm(eye - center)
    y = -n
    x = np.cross(y, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    if x[0] < 0:
        x = -x
    return np.stack([x, y, np.cross(x, y)], 1)


def set_seated(m, d, q):
    kid = m.key("seated").id
    d.qpos[:] = A.q7(q)
    d.mocap_pos[:] = m.key_mpos[kid].reshape(-1, 3)
    d.mocap_quat[:] = m.key_mquat[kid].reshape(-1, 4)
    mujoco.mj_forward(m, d)


def judge(m, d, q, wall):
    set_seated(m, d, q)
    lo, hi = A.act_range(m)[:, 0], A.act_range(m)[:, 1]
    cl = A.clearances(m, d)
    sc = A.self_clearance(m, d) * 1000
    if np.any(q < lo - 1e-9) or np.any(q > hi + 1e-9):
        return -998.0, cl, sc
    if d.ncon:
        return -999.0, cl, sc
    mg = min(cl["desk_mm"] - 50, sc - 5)
    if wall:
        mg = min(mg, cl["wall_mm"] - 80)
    return mg, cl, sc


def targets(m, d):
    set_seated(m, d, A.q6(m.key_qpos[m.key("seated").id]))
    eye = d.site_xpos[m.site("eye_center").id].copy()
    ps, _ = A.site_pose(m, d)
    stand = (np.array([ps[0], ps[1], ps[2] + 0.02]), np.eye(3))
    ac = np.array([0.0, ps[1] - 0.30, eye[2] + 0.03])
    return stand, (ac, look_at_R(ac, eye)), eye


def run(wall: bool):
    m = A.load_model(no_wall=not wall)
    d = mujoco.MjData(m)
    (sc, sR), (ac, aR), eye = targets(m, d)
    go = [((1 - s) * sc + s * ac, A.slerp_R(sR, aR, s)) for s in np.linspace(0, 1, 41)]
    path = go + go[::-1][1:]
    sols = VK.ik_multi(m, sc, sR, VK.default_seeds(m, n=80))
    q_seat = A.q6(m.key_qpos[m.key("seated").id])
    sols = sorted(sols, key=lambda q: np.abs(q - q_seat).max())  # 앉기 키프레임에 가까운 해부터
    best = None
    for q0 in sols[:8]:
        if judge(m, d, q0, wall)[0] < 0:
            continue
        q, qs, worst, why = q0, [], 1e9, ""
        for p, R in path:
            q2, err = A.ik(m, d, q, p, R, iters=300)
            if err > 1e-4 or np.abs(q2 - q).max() > 0.35:
                why = "역기구학 끊김"
                break
            mg, cl, scl = judge(m, d, q2, wall)
            worst = min(worst, mg)
            qs.append((q2, mg, cl, scl))
            q = q2
        done = len(qs) == len(path)
        key = (done, worst if done else len(qs))
        if best is None or key > best[0]:
            best = (key, qs, why)
    if best is None:
        return dict(ok=False, why="대기 자세 해 없음", m=m)
    _, qs, why = best
    done = len(qs) == len(path)
    worst = min(qs, key=lambda o: o[1])
    return dict(ok=done and worst[1] >= 0, done=done, why=why, margin=worst[1], wall_mm=min(o[2]["wall_mm"] for o in qs),
                desk_mm=min(o[2]["desk_mm"] for o in qs), self_mm=min(o[3] for o in qs),
                protr_mm=max(o[2]["protr_mm"] for o in qs), eye_mm=float(np.linalg.norm(ac - eye) * 1000),
                q_path=[o[0] for o in qs], m=m)


def video(res, path):
    m = res["m"]
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, 720, 1280)
    font = load_font(26)
    qs = res["q_path"]
    seq = [qs[0]] * 12 + qs[:41] + [qs[40]] * 12 + qs[41:] + [qs[-1]] * 12
    with imageio.get_writer(path, fps=20, codec="libx264", quality=7, macro_block_size=8) as wr:
        for i, q in enumerate(seq):
            set_seated(m, d, q)
            r.update_scene(d, camera="demo_cam")
            img = Image.fromarray(r.render())
            dr = ImageDraw.Draw(img)
            dr.rectangle((0, 0, 1280, 46), fill=(255, 255, 255))
            ph = "대기" if i < 12 else ("다가옴" if i < 65 else "복귀")
            dr.text((16, 9), f"v2.0 수직 다관절 V3 · 참고 영상 동작(대기 → 다가옴 → 복귀) · 벽 있음 · {ph}", font=font, fill=(20, 20, 20))
            wr.append_data(np.array(img))


def main():
    print("| 장면 | 이어짐 | 최소 여유 mm | 벽 mm | 책상 mm | 자기 mm | 책상 뒤 끝 밖 돌출 mm | 다가옴 눈–화면 mm | 판정 |")
    print("|---|---|---|---|---|---|---|---|---|")
    out = {}
    for wall in (True, False):
        o = run(wall)
        out[wall] = o
        if "margin" not in o:
            print(f"| {'벽 있음' if wall else '벽 없음'} | — | — | — | — | — | — | — | FAIL ({o['why']}) |")
            continue
        print(f"| {'벽 있음' if wall else '벽 없음'} | {'끝까지' if o['done'] else o['why']} | {o['margin']:.1f} | "
              f"{o['wall_mm']:.0f}{'' if wall else ' (벽 없음)'} | {o['desk_mm']:.0f} | {o['self_mm']:.1f} | {o['protr_mm']:+.0f} | {o['eye_mm']:.0f} | {'PASS' if o['ok'] else 'FAIL'} |")
    if out[True].get("q_path"):
        video(out[True], A.ROOT / "docs" / "media" / "approach_demo.mp4")
        print("saved docs/media/approach_demo.mp4")


if __name__ == "__main__":
    main()
