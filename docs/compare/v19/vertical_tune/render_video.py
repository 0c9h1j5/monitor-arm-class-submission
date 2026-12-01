"""고른 수직 다관절 후보로 참고 영상(CyboPal류) 동작 재현: 대기 → 다가옴 → 복귀 MuJoCo 영상·키프레임·영상 프레임과 나란히.

tune_results.json의 video.nowall(뒷벽 없음, 영상 조건) 관절 경로를 쓴다. 시점은 영상처럼 옆(사용자 오른쪽)에서.
나오는 것: video/motion_nowall.mp4, video/keyframes.png(대기·중간·다가옴), video/ref_vs_ours.png(영상 프레임 f_01·f_08과 우리 렌더)

실행: uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python docs/compare/v19/vertical_tune/render_video.py
"""
import json
import sys
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "vertical_vs_b"))
import render_tune as RT  # noqa: E402
import render_v19 as R  # noqa: E402

TR = RT.TR
REF = Path("/private/tmp/claude-501/-Users-hyjun--orca-bots-bot-7/d512b565-9eb7-4cc7-94b6-2a5d858f5c4a/scratchpad/vid/frames")
W, H = R.W, R.H
CAMV = dict(lookat=[-0.12, 0.0, 1.05], dist=2.3, az=180, el=-6)  # 사용자 오른쪽 옆에서(영상과 비슷)


def frame(m, d, q, title, sub):
    RT.set_pose(m, d, np.array(q), "seated")
    img, pj = R.render(m, d, R.cam(**CAMV))
    x = lambda b: d.xpos[m.body(b).id].copy()
    p = TR["params"]
    labels = [((x("arm_upper") + x("arm_forearm")) / 2, f"L1 {p['L1'] * 1000:.0f} mm", R.LINK_COL["lower"]),
              ((x("arm_forearm") + x("wrist_yaw_body")) / 2, f"L2 {p['L2'] * 1000:.0f} mm", R.LINK_COL["upper"]),
              ((x("wrist_pitch_body") + x("monitor_mount")) / 2, f"손목 띄움 {p['w'] * 1000:.0f} mm", R.LINK_COL["head"])]
    return RT.RV.annotate(img, pj, m, d, labels, title, sub, True, 0.0)


def main():
    out = HERE / "video"
    out.mkdir(exist_ok=True)
    vid = TR["video"]["nowall"]
    path = vid["q_path"]
    m = RT.cand_model(TR["params"], wall=False)
    d = mujoco.MjData(m)
    n = len(path)
    half = n // 2
    seq = [path[0]] * 10 + path[:half + 1] + [path[half]] * 12 + path[half:] + [path[-1]] * 8
    eye = TR["video"]["targets"]["eye_dist_mm"]
    with imageio.get_writer(out / "motion_nowall.mp4", fps=15, codec="libx264", quality=7, macro_block_size=8) as wr:
        for i, q in enumerate(seq):
            k = min(i, len(seq) - 1)
            wr.append_data(np.array(frame(m, d, q, f"{TR['name']} · 대기 → 다가옴 → 복귀 (뒷벽 없음, 영상 재현)",
                                          f"다가온 자세: 사용자 쪽 300 mm · 눈–화면 {eye:.0f} mm (영상 추정)")))
    kf = [frame(m, d, path[j], f"{TR['name']} · {t}", s) for j, t, s in
          ((0, "대기", "화면 세움, 앉기 화면 위치(영상 f_01에 대응)"), (half // 2, "다가오는 중", "어깨 숙임 · 팔꿈치 펴짐"),
           (half, "다가옴", f"사용자 쪽 300 mm · 화면이 눈을 봄(눈–화면 {eye:.0f} mm, 영상 f_08에 대응)"))]
    R.grid(kf, 3).save(out / "keyframes.png", optimize=True)
    refs = []
    for f in ("f_01.jpg", "f_08.jpg"):
        im = Image.open(REF / f).convert("RGB").resize((W, int(W * 829 / 1280)))
        canvas = Image.new("RGB", (W, H), (255, 255, 255))
        canvas.paste(im, (0, (H - im.height) // 2))
        ImageDraw.Draw(canvas).text((14, 8), f"참고 영상 {f}", font=R.font(24), fill=(20, 20, 20))
        refs.append(canvas)
    R.grid([refs[0], kf[0], refs[1], kf[2]], 2).save(out / "ref_vs_ours.png", optimize=True)
    print("saved video, keyframes, ref_vs_ours")


if __name__ == "__main__":
    main()
