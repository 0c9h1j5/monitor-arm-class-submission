"""가운데 클램프 + 뒷벽 없음 보기용 그림(center_results.json 관절각, MuJoCo 오프스크린).

후보별 2×2 cand_*_center.png(앉기 3/4 · 서기 3/4 · 위에서 본 앉기 · 세로 피벗), 네 안 앉기 나란히 compare_center_seated.png,
위에서 본 뒤 돌출 비교 compare_center_top.png. 색: 파랑 아래팔 · 주황 윗팔 · 초록 머리 팔. 빨간 선 = 책상 뒤 끝, 보라 라벨 = 뒤 돌출 mm.

실행: uv run --with mujoco==4.0.1 --with numpy --with pillow python docs/compare/v19/center_nowall/render_center.py
"""
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import center_v19 as CV  # noqa: E402  (뒷벽 치운 변형 장면으로 design_v19.variant_xml을 바꿔 둔다)
import render_v19 as R  # noqa: E402

RES = json.load(open(HERE / "center_results.json", encoding="utf-8"))
W, H = R.W, R.H
PURPLE = (130, 40, 170)
SHORT = {"지금 (v1.8)": "now", "후보 A": "A", "후보 B": "B", "후보 C": "C"}
LABEL = {"seated": "앉기", "lean_forward": "숙이기", "reclined": "기대기", "standing": "서기", "portrait": "세로", "pivot": "피벗", "path_sr": "앉기→기대기"}


def annotate(img, proj, m, d, p, title, view, dz=0.0, status=""):
    img = img.convert("RGBA")
    ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
    dr = ImageDraw.Draw(ov)
    f = R.font(22)
    x = lambda b: d.xpos[m.body(b).id].copy()
    low = np.array([0, 0, -0.070])
    mids = {
        "lower": ((x("j1_link") + low + x("j2_link") + low) / 2, f"아래팔 {p['La'] * 1000:.0f} mm"),
        "upper": ((x("j2_link") + x("head_post")) / 2, f"윗팔 {p['Lp'] * 1000:.0f} mm"),
        "head": ((x("j4_swivel") + x("j5_tilt")) / 2, f"머리 팔 {p['c'] * 1000:.0f} mm"),
    }
    slots = {"head": (30, 80), "upper": (30, 130), "lower": (30, 180), "clamp": (30, 230), "protr": (30, 280)} if view != "top" else \
        {"head": (650, 430), "upper": (650, 480), "lower": (650, 530), "clamp": (650, 580), "protr": (650, 630)}
    # 책상 뒤 끝선
    z = 0.72 + dz
    e0, e1 = proj(np.array([-0.6, CV.DESK_BACK, z])), proj(np.array([0.6, CV.DESK_BACK, z]))
    dr.line([e0, e1], fill=(210, 30, 30), width=4)
    dr.text((e1[0] - 150, e1[1] + 4) if view == "top" else (e0[0] + 6, e0[1] - 30), "책상 뒤 끝", font=R.font(19), fill=(210, 30, 30))
    for k, (P_, t) in mids.items():
        a = proj(P_)
        R.tag(dr, a, t, R.LINK_COL[k], f, anchor_xy=a, at=slots[k])
    cl = proj(x("arm_base"))
    R.tag(dr, cl, "클램프 x 0 (책상 뒤 가운데)", (180, 30, 30), f, anchor_xy=cl, at=slots["clamp"])
    pr, pn, pt = CV.protrusion(m, d)
    a = proj(pt)
    R.tag(dr, a, f"뒤 돌출 {pr:+.0f} mm", PURPLE, f, anchor_xy=a, at=slots["protr"])
    dr.rectangle((0, 0, W, 44), fill=(255, 255, 255, 215))
    dr.text((14, 8), title, font=R.font(24), fill=(20, 20, 20))
    if status:
        dr.rectangle((0, H - 40, W, H), fill=(255, 255, 255, 215))
        dr.text((14, H - 34), status, font=R.font(20), fill=(190, 30, 30) if "넘음" in status or "접촉" in status else (20, 110, 40))
    return Image.alpha_composite(img, ov).convert("RGB")


def status_of(v):
    return f"판정: {v['why']}" if v["margin"] < 0 else "판정: 통과"


def panel(name, kind):
    p = CV.CANDS[name]
    best = RES[name]["best"]["poses"]
    if kind == "seated":
        m = R.build(p)
        d = R.pose(m, best["seated"]["q"], "seated")
        img, pj = R.render(m, d, R.cam([-0.05, 0.25, 1.00], dist=2.1, az=62, el=-34))
        return annotate(img, pj, m, d, p, f"{name} · 앉기 (3/4 앞, 뒷벽 없음)", "34", status=status_of(best["seated"]))
    if kind == "standing":
        st = best["standing"]
        m = R.build(p, st["dz"])
        d = R.pose(m, st["q"], "standing")
        img, pj = R.render(m, d, R.cam([-0.05, 0.25, 1.15], dist=2.5, az=62, el=-30))
        return annotate(img, pj, m, d, p, f"{name} · 서기 (모션데스크 +{st['rise_mm']:.0f} mm)", "34", st["dz"], status=status_of(st))
    if kind == "top":
        m = R.build(p)
        d = R.pose(m, best["seated"]["q"], "seated")
        img, pj = R.render(m, d, R.cam([0.0, 0.22, 0.9], dist=6.0, az=90, el=-89.9), ortho=11.0)
        return annotate(img, pj, m, d, p, f"{name} · 위에서 본 앉기 (뒤 돌출)", "top")
    if kind == "portrait":
        m = R.build(p)
        d = R.pose(m, best["portrait"]["q"], "portrait")
        img, pj = R.render(m, d, R.cam([-0.05, 0.25, 1.05], dist=2.1, az=62, el=-34))
        return annotate(img, pj, m, d, p, f"{name} · 세로 피벗", "34", status=f"자세 {status_of(best['portrait'])[4:]} · 회전 중 {status_of(best['pivot'])[4:]}")


def header(name, w):
    p = CV.CANDS[name]
    b = RES[name]["best"]
    P_ = b["poses"]
    img = Image.new("RGB", (w, 150), (245, 246, 248))
    dr = ImageDraw.Draw(img)
    dr.text((18, 10), f"{name} · 가운데 클램프 · 뒷벽 없음   아래팔 {p['La'] * 1000:.0f} · 윗팔 {p['Lp'] * 1000:.0f} · 머리 팔 {p['c'] * 1000:.0f} mm   "
                      f"팔꿈치 {'뒤(벽 쪽)' if b['sign'] > 0 else '앞(모니터 쪽)'}로 접힘   최대 뒤 돌출 {b['max_protr']:.0f} mm   "
                      f"{'전체 통과' if b['ok'] else '실패 있음'}", font=R.font(26), fill=(20, 20, 20))
    row = "   ".join(f"{LABEL[k]} {v.get('protr', float('nan')):.0f}" + ("" if v["margin"] >= 0 else "(실패)") for k, v in P_.items())
    dr.text((18, 56), "뒤 돌출 mm: " + row + f"   숙이기 정지 {P_['lean_forward'].get('frac', 0) * 100:.0f}%",
            font=R.font(24), fill=(60, 60, 60))
    bad = "; ".join(f"{LABEL[k]}: {v['why']}" for k, v in P_.items() if v["margin"] < 0)
    dr.text((18, 100), ("실패 까닭: " + bad) if bad else "실패 없음", font=R.font(24), fill=(190, 30, 30) if bad else (20, 110, 40))
    return img


def main():
    seated, tops = [], []
    for name in CV.CANDS:
        ims = [panel(name, k) for k in ("seated", "standing", "top", "portrait")]
        seated.append(ims[0])
        tops.append(ims[2])
        R.grid(ims, 2, header(name, 2 * W)).save(HERE / f"cand_{SHORT[name]}_center.png", optimize=True)
        print("saved", HERE / f"cand_{SHORT[name]}_center.png", flush=True)
    note = Image.new("RGB", (4 * W, 56), (245, 246, 248))
    ImageDraw.Draw(note).text((18, 12), "가운데 클램프 · 뒷벽 없음. 파랑 아래팔 · 주황 윗팔 · 초록 머리 팔, 빨간 선 = 책상 뒤 끝, 보라 = 뒤 돌출 mm. 보기용(판정은 center_v19.py)",
                              font=R.font(26), fill=(30, 30, 30))
    R.grid(seated, 4, note).save(HERE / "compare_center_seated.png", optimize=True)
    R.grid(tops, 4, note).save(HERE / "compare_center_top.png", optimize=True)
    print("saved compare")


if __name__ == "__main__":
    main()
