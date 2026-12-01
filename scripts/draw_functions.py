"""docs/functions.md 2절의 기능 흐름을 docs/img/functions.png로 그린다.

실행: uv run python scripts/draw_functions.py
표(functions.md)에 없는 기능이나 화살표는 넣지 않는다. 바뀌면 표를 고치고 여기를 맞춘다.
"""
from pathlib import Path
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

plt.rcParams["font.family"] = ["AppleGothic", "DejaVu Sans"]  # macOS 한글 글꼴. 다른 OS면 여기를 바꾼다
plt.rcParams["axes.unicode_minus"] = False

OUT = Path(__file__).resolve().parent.parent / "docs" / "img" / "functions.png"
KIND = {"감지": "#d6e9f8", "판단": "#fde9c4", "행동": "#d9efd5", "안전": "#f8d7d7", "운영": "#e6e0f0"}

# id: (x, y, 이름, 종류, R)
NODES = {
    "F-01": (0.0, 3.2, "눈·얼굴 찾기", "감지", "R-01~03, R-08"),
    "F-02": (0.0, 1.4, "옆에서 거리·목", "감지", "R-08, R-17, R-18"),
    "F-04": (2.5, 3.2, "움직여도 되나", "판단", "R-08"),
    "F-05": (5.0, 3.2, "목표 자세", "판단", "R-01~04, R-18"),
    "F-09": (5.0, 5.2, "저장 위치", "행동", "R-07"),
    "F-03": (7.5, 3.2, "모니터 아래 물건", "감지", "R-14, R-17"),
    "F-06": (10.0, 3.2, "경로 짜기", "판단", "R-05, R-10, R-14, R-15"),
    "F-07": (12.5, 4.2, "화면 옮기기", "행동", "R-01~05, R-11"),
    "F-08": (12.5, 2.2, "가로·세로 피벗", "행동", "R-06, R-13"),
    "F-10": (15.0, 3.2, "도착 확인", "감지", "R-01~03, R-05"),
    "F-11": (2.5, 1.4, "거북목 알림", "행동", "R-18"),
}
W, H = 2.1, 0.95


def box(ax, x, y, title, sub, kind, w=W, h=H, style="round,pad=0.02,rounding_size=0.12"):
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle=style,
                                fc=KIND[kind], ec="#555", lw=1))
    ax.text(x, y + 0.14, title, ha="center", va="center", fontsize=8.5)
    ax.text(x, y - 0.22, sub, ha="center", va="center", fontsize=6.8, color="#444")


def arrow(ax, a, b, dashed=False, label=None, rad=0.0, dx=0.0, dy=0.0):
    (x1, y1), (x2, y2) = a, b
    ax.add_patch(FancyArrowPatch((x1, y1), (x2, y2), arrowstyle="-|>", mutation_scale=10,
                                 lw=1.1, ls="--" if dashed else "-", color="#333",
                                 connectionstyle=f"arc3,rad={rad}", shrinkA=0, shrinkB=0))
    if label:
        ax.text((x1 + x2) / 2 + dx, (y1 + y2) / 2 + dy, label, fontsize=6.8, color="#333",
                ha="center", va="center", bbox=dict(fc="white", ec="none", pad=0.6))


def right(n):
    x, y = NODES[n][:2]
    return (x + W / 2, y)


def left(n):
    x, y = NODES[n][:2]
    return (x - W / 2, y)


def top(n):
    x, y = NODES[n][:2]
    return (x, y + H / 2)


def bottom(n):
    x, y = NODES[n][:2]
    return (x, y - H / 2)


def route(ax, pts, label=None, lab_at=None):
    """꺾은선 점선 화살표(실패 경로용)."""
    xs, ys = zip(*pts)
    ax.plot(xs[:-1], ys[:-1], ls="--", lw=1.1, color="#333")
    ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle="-|>", mutation_scale=10, lw=1.1,
                                 ls="--", color="#333", shrinkA=0, shrinkB=0))
    if label:
        ax.text(*lab_at, label, fontsize=7, ha="center", va="center", bbox=dict(fc="white", ec="none", pad=0.8))


fig, ax = plt.subplots(figsize=(16, 8.6))
ax.set_xlim(-1.4, 18.6)
ax.set_ylim(-3.6, 7.5)
ax.axis("off")

for n, (x, y, name, kind, r) in NODES.items():
    box(ax, x, y, f"{n} {name}", r, kind)
IDLE = (17.5, 3.2)
ax.add_patch(FancyBboxPatch((IDLE[0] - 0.5, IDLE[1] - 0.35), 1.0, 0.7, boxstyle="round,pad=0.02,rounding_size=0.3",
                            fc="#fff", ec="#555", lw=1.2))
ax.text(*IDLE, "대기", ha="center", va="center", fontsize=9)

# 실선: 순서
arrow(ax, right("F-01"), (left("F-04")[0], 3.2 + 0.2))
arrow(ax, right("F-02"), (left("F-04")[0], 3.2 - 0.25))
arrow(ax, right("F-04"), left("F-05"))
arrow(ax, right("F-05"), left("F-03"))
arrow(ax, right("F-09"), top("F-03"), rad=-0.25)
arrow(ax, right("F-03"), left("F-06"))
arrow(ax, right("F-06"), left("F-07"), label="자세 이동", dy=0.5, dx=-0.15)
arrow(ax, right("F-06"), left("F-08"), label="피벗 명령", dy=-0.5, dx=-0.15)
arrow(ax, right("F-07"), left("F-10"))
arrow(ax, right("F-08"), left("F-10"))
arrow(ax, right("F-10"), (IDLE[0] - 0.5, IDLE[1]))
# 점선: 실패·끼어들기
arrow(ax, right("F-02"), left("F-11"), dashed=True)
arrow(ax, right("F-11"), (NODES["F-05"][0] - 0.6, bottom("F-05")[1]), dashed=True, rad=-0.15)
route(ax, [top("F-04"), (2.5, 6.3), (IDLE[0], 6.3), (IDLE[0], IDLE[1] + 0.35)], "못 믿음", (9.0, 6.3))
route(ax, [bottom("F-06"), (10.0, 0.9), (IDLE[0], 0.9), (IDLE[0], IDLE[1] - 0.35)], "경로 없음", (13.5, 0.9))
route(ax, [bottom("F-10"), (15.0, 0.1), (5.6, 0.1), (5.6, bottom("F-05")[1])], "기준 밖, 1회", (10.5, 0.1))

# 항상 같이 도는 기능
ax.add_patch(FancyBboxPatch((-1.2, -3.4), 17.6, 3.05, boxstyle="round,pad=0.02,rounding_size=0.15",
                            fc="#fbfbfb", ec="#999", lw=1, ls="--"))
ax.text(-1.0, -0.6, "항상 같이 도는 기능 (정지가 걸리면 어디서든 정지 상태로)", fontsize=8.5, va="center")
ALWAYS = [
    ("F-12", "정지·수동 우선", "R-09"),
    ("F-13", "근접 감시", "R-14, R-15"),
    ("F-14", "토크 이상 정지", "R-10, R-16"),
    ("F-15", "속도·힘·끼임", "R-10, R-11"),
    ("F-16", "정전 추락 막기", "R-09"),
    ("F-17", "영상 버리기", "R-12"),
    ("F-19", "기록", "R-01~06, R-08~16"),
]
for i, (n, name, r) in enumerate(ALWAYS):
    box(ax, 0.8 + i * 2.35, -1.7, f"{n} {name}", r, "안전" if n != "F-19" else "운영")
box(ax, 8.0, -2.9, "F-18 설치 설정 (처음 한 번)", "R-15, R-17, R-19", "운영", w=3.6, h=0.7)

# 범례
for i, (k, c) in enumerate(KIND.items()):
    ax.add_patch(FancyBboxPatch((-1.2 + i * 1.5, 7.0), 0.3, 0.3, boxstyle="round,pad=0.01", fc=c, ec="#555"))
    ax.text(-0.8 + i * 1.5, 7.15, k, fontsize=8, va="center")
ax.text(6.5, 7.15, "실선 = 순서   점선 = 실패했을 때·옆에서 끼어드는 흐름", fontsize=8, va="center")
ax.text(-1.2, 7.5, "기능 흐름 (docs/functions.md 2절)", fontsize=11, va="center")

OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, dpi=130, bbox_inches="tight", facecolor="white")
print("saved", OUT)
