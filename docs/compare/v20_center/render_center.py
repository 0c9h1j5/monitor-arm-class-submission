"""v20_center 그림: 4경우(클램프 x 0 · y 뒤 끝/50 mm 앞 × 벽 있음/없음) 앉기 3/4 시점 나란히 + 통과 경우 5자세 격자 + 지금 옆 배치 비교.

사용: python render_center.py <경우 폴더 루트(각 경우가 scripts/·scenes/ 복사본)> <확정 저장소 루트>
경우 폴더는 run_center.md의 방법으로 만든다(확정 build_scene_v2.py의 BX·BY만 바꿈). 벽 있음 뒤 끝(y32_w0)은 앉기 해가 없어
diag.json의 가장 나은 해(벽 −194 mm)를 그린다.
"""
import importlib, json, os, sys
from pathlib import Path
import mujoco, numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
CASES = sys.argv[1]; REPO = sys.argv[2]
FONT = ImageFont.truetype("/System/Library/Fonts/AppleSDGothicNeo.ttc", 22)
W, H = 640, 480
LABEL = {"side": "지금 옆(x -250, 50 mm 앞)", "y27": "가운데 x 0 · 50 mm 앞", "y32": "가운데 x 0 · 뒤 끝"}


def load(root, wall):
    sys.path.insert(0, str(Path(root) / "scripts"))
    os.environ["MONITOR_ARM_NOWALL"] = "0" if wall else "1"
    for k in ("armlib",):
        sys.modules.pop(k, None)
    A = importlib.import_module("armlib")
    sys.path.pop(0)
    return A, A.load_model(no_wall=not wall)


def shot(m, A, q, key, title, az=135, el=-22):
    d = mujoco.MjData(m)
    kid = m.key(key).id
    d.qpos[:] = A.q7(q)
    d.mocap_pos[:] = m.key_mpos[kid].reshape(-1, 3); d.mocap_quat[:] = m.key_mquat[kid].reshape(-1, 4)
    mujoco.mj_forward(m, d)
    for g in range(m.ngeom):
        if m.geom(g).name in ("monitor_panel", "monitor_screen", "vesa_plate"):
            m.geom_rgba[g, 3] = 0.25
    cam = mujoco.MjvCamera(); cam.lookat[:] = [-0.05, 0.15, 1.0]; cam.distance = 2.0; cam.azimuth = az; cam.elevation = el
    r = mujoco.Renderer(m, H, W); r.update_scene(d, cam)
    img = Image.fromarray(r.render()); dr = ImageDraw.Draw(img)
    dr.rectangle((0, 0, W, 34), fill=(255, 255, 255)); dr.text((10, 5), title, font=FONT, fill=(20, 20, 20))
    r.close()
    return img


def grid(imgs, cols):
    rows = (len(imgs) + cols - 1) // cols
    g = Image.new("RGB", (cols * W, rows * H), (255, 255, 255))
    for i, im in enumerate(imgs):
        g.paste(im, ((i % cols) * W, (i // cols) * H))
    return g


def main():
    res = json.load(open(HERE / "results.json", encoding="utf-8"))
    tiles = []
    for case, wall in (("side", True), ("side", False), ("y27", True), ("y27", False), ("y32", True), ("y32", False)):
        root = REPO if case == "side" else f"{CASES}/{case}_w{0 if wall else 1}"
        A, m = load(root, wall)
        tag = f"{case}_{'wall' if wall else 'nowall'}"
        st = res["cases"][tag]["verdict"]
        if case == "y32" and wall:
            q = np.radians(json.load(open(f"{root}/diag.json"))["seated"][0]["q_deg"])
            st = "앉기 해 없음(그림은 가장 나은 해)"
        else:
            q = A.q6(m.key_qpos[m.key("seated").id])
        tiles.append(shot(m, A, q, "seated", f"{LABEL[case]} · {'벽 있음' if wall else '벽 없음'}"))
        dr = ImageDraw.Draw(tiles[-1]); dr.rectangle((0, H - 32, W, H), fill=(255, 255, 255))
        dr.text((10, H - 29), st[:44], font=FONT, fill=(20, 110, 40) if st.startswith("전부") else (190, 30, 30))
        if case != "side" and res["cases"][tag].get("grid"):
            g = [shot(m, A, A.q6(m.key_qpos[m.key(k).id]), k, f"{LABEL[case]} · {'벽 있음' if wall else '벽 없음'} · {k}")
                 for k in ("seated", "lean_forward", "reclined", "standing", "portrait")]
            grid(g, 3).save(HERE / f"grid_{tag}.png", optimize=True)
    grid(tiles, 2).save(HERE / "seated_cases.png", optimize=True)


if __name__ == "__main__":
    main()
