"""v1.9 후보 비교 그림: 지금 팔 + 후보 A·B·C × (위에서 본 그림, 옆에서 본 그림), 앉기(파랑)·서기(주황, 모션데스크 최소 상승).

candidates.json(pick_v19.py 결과)의 관절각으로 변형 장면 정기구학을 돌려 그린다.
실행: uv run --with mujoco==4.0.1 --with numpy --with matplotlib python docs/compare/v19/fig_v19.py
"""
import json
import sys
from pathlib import Path

import matplotlib
import mujoco
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import design_v19 as D  # noqa: E402
import pick_v19 as P  # noqa: E402

for f in ("AppleGothic", "Apple SD Gothic Neo", "NanumGothic", "Noto Sans CJK KR"):
    if f in {x.name for x in matplotlib.font_manager.fontManager.ttflist}:
        plt.rcParams["font.family"] = f
        break
plt.rcParams["axes.unicode_minus"] = False

C = json.load(open(HERE / "candidates.json", encoding="utf-8"))
COL = {"seated": "#2b6cb0", "standing": "#dd6b20"}


def frames(m, d, q, key, dz):
    D.set_pose(m, d, np.array(q), key, 0.0)
    pos = lambda b: d.xpos[m.body(b).id].copy()
    B, E, H = pos("j1_link"), pos("j2_link"), pos("head_post")
    J4, J5 = pos("j4_swivel"), pos("j5_tilt")
    g = m.geom("monitor_panel").id
    R = d.geom_xmat[g].reshape(3, 3)
    c = d.geom_xpos[g]
    sx, sy, sz = m.geom_size[g]
    corners = np.array([c + R @ np.array([a * sx, 0, b * sz]) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))])
    low = B.copy()
    low[2] -= 0.070  # 아래팔 높이
    elow = E.copy()
    elow[2] -= 0.070
    pts = dict(B=B, E=E, H=H, J4=J4, J5=J5, low=low, elow=elow, mon=corners)
    for k in pts:
        pts[k] = pts[k] + np.array([0, 0, dz])  # 서기: 모션데스크와 같이 올라간 모양(책상·팔·모니터 모두 +Δ)
    return pts


def draw(ax, pts, color, view, lw=2.2, label=None):
    ix = (0, 1) if view == "top" else (1, 2)
    P_ = lambda *ks: np.array([pts[k][list(ix)] for k in ks])
    seg = P_("low", "elow")
    ax.plot(seg[:, 0], seg[:, 1], "-", color=color, lw=lw + 1.5, solid_capstyle="round", label=label)  # 아래팔
    seg = P_("E", "H")
    ax.plot(seg[:, 0], seg[:, 1], "-", color=color, lw=lw, alpha=0.85)  # 평행사변형(윗팔)
    seg = P_("H", "J4", "J5")
    ax.plot(seg[:, 0], seg[:, 1], ":", color=color, lw=lw - 0.6)  # 끝판 → 머리 팔
    mon = pts["mon"][:, list(ix)]
    ax.fill(mon[:, 0], mon[:, 1], color=color, alpha=0.12)
    ax.plot(mon[:, 0], mon[:, 1], "-", color=color, lw=1.0)
    for k, mk in (("B", "s"), ("E", "o"), ("H", "o"), ("J5", "^")):
        ax.plot(*pts[k][list(ix)], mk, color=color, ms=5)


def main():
    names = list(P.CANDS)
    fig, axes = plt.subplots(2, len(names), figsize=(4.3 * len(names), 8.6))
    for j, name in enumerate(names):
        p = P.CANDS[name]
        r = C[name]
        m = D.model(p["La"], p["Lp"], p["c"], bx=p["bx"])
        d = mujoco.MjData(m)
        st = r["poses"]["standing"]
        for i, view in enumerate(("top", "side")):
            ax = axes[i, j]
            if view == "top":
                ax.axhline(0.43, color="k", lw=2)
                ax.axhline(0.35, color="#c53030", lw=0.8, ls="--")
                ax.add_patch(plt.Rectangle((-0.6, -0.35), 1.2, 0.70, fill=False, ec="#a0aec0", lw=1))
                ax.set_xlim(-0.75, 0.65)
                ax.set_ylim(-0.40, 0.48)
                ax.set_xlabel("x m (사용자 기준 오른쪽 +)")
                ax.set_ylabel("y m (벽 쪽 +)")
            else:
                ax.axvline(0.43, color="k", lw=2)
                ax.axvline(0.35, color="#c53030", lw=0.8, ls="--")
                ax.plot([-0.35, 0.35], [0.72, 0.72], color="#a0aec0", lw=3)
                ax.plot([-0.35, 0.35], [0.72 + st["dz"]] * 2, color=COL["standing"], lw=3, alpha=0.4)
                ax.set_xlim(-0.40, 0.48)
                ax.set_ylim(0.65, 1.62)
                ax.set_xlabel("y m (벽 쪽 +)")
                ax.set_ylabel("z m")
            draw(ax, frames(m, d, r["poses"]["seated"]["q"], "seated", 0.0), COL["seated"], view, label="앉기")
            draw(ax, frames(m, d, st["q"], "standing", st["dz"]), COL["standing"], view, label=f"서기(책상 +{st['rise_mm']:.0f} mm)")
            ax.set_aspect("equal")
            ax.grid(alpha=0.25)
            if i == 0:
                lf = r["poses"]["lean_forward"]
                ax.set_title(f"{name}\n아래팔 {p['La'] * 1000:.0f} · 윗팔 {p['Lp'] * 1000:.0f} · 머리 팔 {p['c'] * 1000:.0f} mm "
                             f"(비 {p['La'] / p['Lp']:.2f})\n클램프 x {p['bx'] * 1000:+.0f} mm · 숙이기 {lf['frac'] * 100:.0f}% 정지(눈 {lf['eye_mm']:.0f} mm)",
                             fontsize=9.5)
                ax.legend(loc="lower left", fontsize=8)
    fig.suptitle("v1.9 팔 길이 후보: 위(위에서 본 그림)·아래(옆에서 본 그림). 굵은 선 아래팔, 가는 선 윗팔, 점선 머리 팔. 검은 선 벽, 빨간 점선 벽 여유 80 mm", fontsize=11)
    fig.tight_layout()
    fig.savefig(HERE / "v19_candidates.png", dpi=110)
    print("saved", HERE / "v19_candidates.png")


if __name__ == "__main__":
    main()
