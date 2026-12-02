"""6일차: 닿아야 할 곳(docs/mechanism.md 목표 표)마다 모델 v1·v2가 닿는지 역기구학으로 계산하고 그림을 낸다.

모델 models/monitor_arm_v1.xml, models/monitor_arm_v2.xml (손끝 site `tip` = 화면 중심).
목표 좌표는 scenes/monitor_targets.json의 다섯 자세와 피벗 전 상승점(z 1.260 m)이다. 단위 m.

- 닿는지: 관절 한도 안에서 화면 중심 위치와 화면 자세를 같이 맞추는 감쇠 최소자승 역기구학, 시작점 여러 개.
  자세 어긋남 1° 안에서 위치 오차가 가장 작은 해를 고른다. 위치 오차가 1 mm 안이면 '닿음', 아니면 그 오차가 '모자란 거리'다.
  자세를 1° 안에 못 맞추는 목표는 자세 어긋남을 같이 적는다.
- 보는 것은 관절 한도와 링크 길이뿐이다. 책상·벽·모니터와 팔의 부딪힘은 보지 않는다(그건 D07 확인 코드 몫).
- 그림: 옆에서 본(y–z) 그림. 화면이 사용자를 똑바로 보는 자세(회전 없음)로 x = 0 평면에서 화면 중심이 닿는 범위.
  빨간 점선 = v1, 청록 실선 = v2, 노란 X = 목표. 위치만 맞추는 값은 'pos'로 따로 낸다.

실행:
    uv run python scripts/check_reach.py            # 표 + 그림 docs/img/mechanism_reach.png + docs/data/reach_v1_v2.json
    uv run python scripts/check_reach.py --far      # 일부러 먼 점을 넣어 '모자람'이 나오는지 본다
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
MODELS = {"v1": ROOT / "models" / "monitor_arm_v1.xml", "v2": ROOT / "models" / "monitor_arm_v2.xml"}
TARGETS = ROOT / "scenes" / "monitor_targets.json"

DESK_Z = 0.72
PIVOT_RISE_Z = 0.72 + 0.180 + math.hypot(0.305, 0.18) + 0.006  # D03 R-13: 중심 z ≥ 1.254 m, 시뮬은 6 mm 더 올린다 = 1.260
POS_TOL = 1e-3  # 이 안이면 닿음(m)
ORI_TOL = math.radians(1.0)  # 자세 맞춤 허용(rad)
JOINTS = ("j1_base_yaw", "j2_shoulder_pitch", "j3_elbow_pitch", "j4_wrist_yaw", "j5_wrist_pitch", "j6_pivot_roll")


def load(path: Path) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_path(str(path))


def targets() -> list[dict]:
    """목표 표(mechanism.md 1절)와 같은 순서. 반환: id, 이름, 기능, 중심(m), 자세 R."""
    t = json.loads(TARGETS.read_text(encoding="utf-8"))["targets"]
    names = [
        ("seated", "앉기", "F-07"),
        ("lean_forward", "앞으로 숙이기", "F-07"),
        ("reclined", "기대 눕기", "F-07"),
        ("standing", "서기", "F-07"),
        ("portrait", "세로 피벗(90°)", "F-08"),
    ]
    out = []
    for i, (k, nm, f) in enumerate(names, 1):
        out.append(dict(id=f"P{i}", key=k, name=nm, f=f, center=np.array(t[k]["center"]), R=np.array(t[k]["R"])))
    # 피벗 전 상승점: 세로 목표와 같은 자리에서 중심만 z 1.260 m로 올리고, 화면은 눕힌 그대로(롤 0°)
    p5 = out[-1]
    roll0 = roll_about_normal(p5["R"], -math.pi / 2)
    out.append(dict(id="P6", key="pivot_rise", name="피벗 전 상승점", f="F-08",
                    center=np.array([p5["center"][0], p5["center"][1], PIVOT_RISE_Z]), R=roll0))
    return out


def roll_about_normal(R: np.ndarray, angle: float) -> np.ndarray:
    """화면 법선(로컬 y) 둘레로 angle만큼 돌린 자세."""
    c, s = math.cos(angle), math.sin(angle)
    return R @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_err(R_t: np.ndarray, R: np.ndarray) -> np.ndarray:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, (R_t @ R.T).flatten())
    v = np.zeros(3)
    mujoco.mju_quat2Vel(v, q, 1.0)
    return v


class Arm:
    def __init__(self, path: Path):
        self.m = load(path)
        self.d = mujoco.MjData(self.m)
        self.sid = self.m.site("tip").id
        self.jid = [self.m.joint(j).id for j in JOINTS]
        self.lo = self.m.jnt_range[self.jid, 0]
        self.hi = self.m.jnt_range[self.jid, 1]
        self.jp = np.zeros((3, self.m.nv))
        self.jr = np.zeros((3, self.m.nv))

    def fk(self, q):
        self.d.qpos[:] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        return self.d.site_xpos[self.sid].copy(), self.d.site_xmat[self.sid].reshape(3, 3).copy()

    def ik(self, q0, p_t, R_t=None, w_rot=1.0, iters=150):
        """감쇠 최소자승. R_t가 None이면 위치만 맞춘다. 반환 q, 위치 오차(m), 자세 오차(rad)."""
        q = np.clip(np.array(q0, float), self.lo + 1e-4, self.hi - 1e-4)
        for _ in range(iters):
            p, R = self.fk(q)
            ep = p_t - p
            if R_t is None:
                e, rows = ep, 3
            else:
                er = rot_err(R_t, R)
                e, rows = np.concatenate([ep, w_rot * er]), 6
            if np.linalg.norm(ep) < 1e-7 and (R_t is None or np.linalg.norm(er) < 1e-5):
                break
            mujoco.mj_jacSite(self.m, self.d, self.jp, self.jr, self.sid)
            J = self.jp if R_t is None else np.vstack([self.jp, w_rot * self.jr])
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(rows), e)
            n = np.linalg.norm(dq)
            if n > 0.3:
                dq *= 0.3 / n
            q = np.clip(q + dq, self.lo + 1e-4, self.hi - 1e-4)
        p, R = self.fk(q)
        return q, float(np.linalg.norm(p_t - p)), (float(np.linalg.norm(rot_err(R_t, R))) if R_t is not None else 0.0)

    def seeds(self, n, rng):
        return [self.lo + (self.hi - self.lo) * rng.random(6) for _ in range(n)]

    def solve(self, p_t, R_t, n=60, seed=0, extra=()):
        """여러 시작점 중 자세 1° 안에서 위치 오차가 가장 작은 해(없으면 자세 오차가 가장 작은 해)."""
        rng = np.random.default_rng(seed)
        best_ok, best_any = None, None
        for q0 in list(extra) + [np.zeros(6)] + self.seeds(n, rng):
            q, ep, er = self.ik(q0, p_t, R_t)
            if er <= ORI_TOL and (best_ok is None or ep < best_ok[1]):
                best_ok = (q, ep, er)
            if best_any is None or ep + 0.3 * er < best_any[1] + 0.3 * best_any[2]:
                best_any = (q, ep, er)
            if best_ok and best_ok[1] < 1e-6:
                break
        return best_ok or best_any

    def solve_pos(self, p_t, n=30, seed=0):
        rng = np.random.default_rng(seed)
        best = None
        for q0 in [np.zeros(6)] + self.seeds(n, rng):
            q, ep, _ = self.ik(q0, p_t, None)
            if best is None or ep < best[1]:
                best = (q, ep)
            if best[1] < 1e-6:
                break
        return best


def reach_table(arms: dict[str, Arm], tg: list[dict]) -> list[dict]:
    rows = []
    for t in tg:
        row = dict(id=t["id"], name=t["name"], f=t["f"], center=[round(float(x), 4) for x in t["center"]])
        for v, arm in arms.items():
            q, ep, er = arm.solve(t["center"], t["R"])
            _, ep_pos = arm.solve_pos(t["center"])
            ok = ep <= POS_TOL and er <= ORI_TOL
            mg = margin_mm(arm, t, q) if ok else 0.0
            row[v] = dict(ok=bool(ok), margin_mm=round(mg, 0), short_mm=round(ep * 1000, 1), ori_deg=round(math.degrees(er), 1),
                          pos_only_short_mm=round(ep_pos * 1000, 1), q_deg=[round(math.degrees(x), 1) for x in q])
        rows.append(row)
    return rows


def margin_mm(arm: Arm, t: dict, q_found, limit=0.40) -> float:
    """닿는 목표를 어깨에서 멀어지는 쪽으로 밀어서 처음 못 닿게 되는 거리(mm). 같은 화면 자세를 지킨다. 클수록 여유."""
    arm.fk(q_found)
    sh = arm.d.site_xpos[arm.m.site("shoulder").id].copy()
    u = t["center"] - sh
    u /= np.linalg.norm(u)

    def ok(s):
        q, ep, er = arm.solve(t["center"] + s * u, t["R"], n=25, extra=[q_found])
        return ep <= POS_TOL and er <= ORI_TOL

    lo, hi = 0.0, limit
    if ok(hi):
        return hi * 1000
    for _ in range(9):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    return lo * 1000


def fmt(cell: dict) -> str:
    if cell["ok"]:
        return f"닿음 (여유 {cell['margin_mm']:.0f} mm)"
    s = f"{cell['short_mm']:.1f} mm 모자람"
    if cell["ori_deg"] > math.degrees(ORI_TOL):
        s += f", 자세 {cell['ori_deg']:.1f}° 어긋남"
    return s


# ------------------------------------------------------------------ 그림

def envelope(arm: Arm, ys: np.ndarray, zs: np.ndarray, x=0.0) -> np.ndarray:
    """x = 평면에서 화면이 사용자를 똑바로 보는 자세(R = 단위행렬)로 화면 중심이 닿는 (y, z) 칸.
    칸마다 무작위 시작점으로 풀고, 못 푼 칸은 이웃 칸의 해를 시작점으로 다시 푼다(풀리는 칸이 안 늘 때까지)."""
    R0 = np.eye(3)
    nz, ny = len(zs), len(ys)
    Q = np.full((nz, ny, 6), np.nan)
    rng = np.random.default_rng(1)

    def try_cell(iz, iy, starts):
        p = np.array([x, ys[iy], zs[iz]])
        for q0 in starts:
            q, ep, er = arm.ik(q0, p, R0, iters=100)
            if ep < POS_TOL and er < math.radians(2.0):
                Q[iz, iy] = q
                return True
        return False

    for iz in range(nz):
        for iy in range(ny):
            try_cell(iz, iy, arm.seeds(5, rng))
    for _ in range(8):
        changed = 0
        for iz in range(nz):
            for iy in range(ny):
                if not np.isnan(Q[iz, iy, 0]):
                    continue
                nb = [Q[jz, jy] for jz in range(max(0, iz - 1), min(nz, iz + 2)) for jy in range(max(0, iy - 1), min(ny, iy + 2))
                      if not np.isnan(Q[jz, jy, 0])]
                if nb and try_cell(iz, iy, nb + arm.seeds(2, rng)):
                    changed += 1
        if not changed:
            break
    return ~np.isnan(Q[:, :, 0])


def draw(arms: dict[str, Arm], rows: list[dict], tg: list[dict], out_png: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams["font.family"] = ["AppleGothic", "DejaVu Sans"]  # macOS 한글 글꼴. 다른 OS면 여기를 바꾼다
    plt.rcParams["axes.unicode_minus"] = False
    ys = np.arange(-0.80, 0.80 + 1e-9, 0.02)
    zs = np.arange(0.60, 2.00 + 1e-9, 0.02)
    env = {v: envelope(a, ys, zs) for v, a in arms.items()}

    fig, ax = plt.subplots(figsize=(11, 7.4), dpi=130)
    ax.axhline(DESK_Z, xmin=0, xmax=1, color="#b08a5e", lw=3)
    ax.fill_between([-0.65, 0.35], [DESK_Z - 0.03] * 2, [DESK_Z] * 2, color="#d9bd96")
    ax.axvline(0.43, color="#999", lw=2)
    ax.text(0.44, 1.92, "뒷벽", color="#777", fontsize=9, va="top")
    ax.text(-0.62, DESK_Z + 0.015, "책상 윗면 0.72 m", color="#8a6a3f", fontsize=8)
    for v, col, ls, lw in (("v1", "#d62728", (0, (4, 3)), 2.0), ("v2", "#0aa6a6", "-", 2.4)):
        ax.contour(ys, zs, env[v].astype(float), levels=[0.5], colors=[col], linestyles=[ls], linewidths=[lw])
    ax.plot([], [], color="#d62728", ls=(0, (4, 3)), lw=2, label="v1 닿는 범위(점선)")
    ax.plot([], [], color="#0aa6a6", lw=2.4, label="v2 닿는 범위(실선)")
    for t, r in zip(tg, rows):
        y, z = t["center"][1], t["center"][2]
        miss = [v for v in ("v1", "v2") if not r[v]["ok"]]
        lab = f"{t['id']} {t['name']}"
        if miss:
            lab += "\n" + ", ".join(f"{v} {r[v]['short_mm']:.0f} mm 모자람" for v in miss)
            ax.plot(y, z, marker="*", ms=24, mfc="#e03030", mec="#7a0000", ls="none", zorder=4)
        ax.plot(y, z, marker="X", ms=12, mfc="#f7d21b", mec="#333", mew=1.2, ls="none", zorder=5)
        dy = 0.04 if t["id"] not in ("P3",) else -0.04
        ax.annotate(lab, (y, z), xytext=(y + dy, z + 0.035), fontsize=8.5, ha="left" if dy > 0 else "right", zorder=6,
                    bbox=dict(fc="white", ec="none", alpha=0.75, pad=1.2))
    for v, col in (("v1", "#d62728"), ("v2", "#0aa6a6")):
        s = arms[v].fk(np.zeros(6))  # 몸을 한 번 풀어 어깨 위치를 얻는다
        sh = arms[v].d.site_xpos[arms[v].m.site("shoulder").id]
        ax.plot(sh[1], sh[2], marker="o", ms=7, mfc=col, mec="k", ls="none", zorder=5)
        off = 0.03 if v == "v2" else 0.03
        ax.annotate(f"{v} 어깨 (책상 위 {1000 * (sh[2] - DESK_Z):.0f} mm)", (sh[1], sh[2]), xytext=(sh[1] + 0.03 if v == "v1" else sh[1] - 0.03, sh[2] + (-0.05 if v == "v1" else 0.05)),
                    color=col, fontsize=8, ha="left" if v == "v1" else "right", va="center",
                    bbox=dict(fc="white", ec="none", alpha=0.8, pad=1))
    ax.set_xlim(-0.80, 0.80)
    ax.set_ylim(0.60, 2.00)
    ax.set_aspect("equal")
    ax.set_xlabel("y (m) 왼쪽이 사용자, 오른쪽이 벽")
    ax.set_ylabel("z (m)")
    ax.set_title("닿는지 확인 (옆에서 본 그림, 화면이 사용자를 똑바로 보는 자세, x = 0 평면)", fontsize=11)
    ax.legend(loc="upper left", fontsize=9)
    ax.grid(alpha=0.25)
    fig.text(0.01, 0.005, "MuJoCo 4.0.1 · scripts/check_reach.py · 노란 X 목표 · 빨간 별 = 그 모델이 모자란 목표 · 관절 한도와 링크 길이만 본다(부딪힘은 D07)", fontsize=7.5, color="#555")
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--far", action="store_true", help="일부러 먼 점(사용자 쪽 1.5 m)을 넣어 모자람이 나오는지 본다")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()
    arms = {v: Arm(p) for v, p in MODELS.items()}
    tg = targets()
    if a.far:
        tg = tg + [dict(id="FAR", key="far", name="일부러 먼 점", f="-", center=np.array([0.0, -1.5, 1.2]), R=np.eye(3))]
    rows = reach_table(arms, tg)
    print("| 목표 | 기능 | 화면 중심 (x, y, z) m | v1 | v2 |\n|---|---|---|---|---|")
    for r in rows:
        c = r["center"]
        print(f"| {r['id']} {r['name']} | {r['f']} | ({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}) | {fmt(r['v1'])} | {fmt(r['v2'])} |")
    print("\n위치만 맞출 때(자세 무시) 모자란 거리 mm: " + ", ".join(f"{r['id']} v1 {r['v1']['pos_only_short_mm']} / v2 {r['v2']['pos_only_short_mm']}" for r in rows))
    if a.far:
        far = rows[-1]
        print(f"\nFAR 점: v1 모자람 {far['v1']['short_mm']} mm, v2 모자람 {far['v2']['short_mm']} mm (둘 다 100 mm 넘어야 정상)")
        return 0 if far["v1"]["short_mm"] > 100 and far["v2"]["short_mm"] > 100 else 1
    data = dict(software="MuJoCo " + mujoco.__version__, pivot_rise_z=round(PIVOT_RISE_Z, 4), rows=rows)
    (ROOT / "docs" / "data").mkdir(exist_ok=True)
    (ROOT / "docs" / "data" / "reach_v1_v2.json").write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    if not a.no_plot:
        draw(arms, rows, tg, ROOT / "docs" / "img" / "mechanism_reach.png")
        print("\n그림: docs/img/mechanism_reach.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
