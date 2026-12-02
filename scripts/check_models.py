"""6일차: models/ 모델 파일의 숫자가 docs/mechanism.md 치수 표·관절 표와 같은지 확인한다.

1) 표의 숫자(아래 TABLE)를 xml에서 읽어 낸 값과 하나씩 비교한다.
2) v2 모델의 손끝 `tip`이 장면 scenes/monitor_arm.xml의 `monitor_center`와 같은 자리에 오는지, 관절값 무작위 200개와 키프레임 5개로 비교한다.
표를 고치면 TABLE도 같이 고친다. 어긋나면 종료 코드 1.

실행: uv run python scripts/check_models.py
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_reach as R  # noqa: E402

DEG = math.pi / 180
# docs/mechanism.md 치수 표 / 관절 표와 같은 값 (m, °)
TABLE = {
    "v1": dict(base_x=0.380, base_y=0.320, shoulder_h=0.100, L1=0.400, L2=0.360, wrist_back=0.000, wrist_down=0.000,
               tip_front=0.049, tip_dz=0.0, ranges=(149.0, 85.9, 154.7, 180.0, 180.0, 180.0)),
    "v2": dict(base_x=-0.250, base_y=0.270, shoulder_h=0.180, L1=0.450, L2=0.300, wrist_back=0.080, wrist_down=0.080,
               tip_front=0.0817, tip_dz=-0.00685, ranges=(150.0, 110.0, 155.0, 210.0, 210.0, 180.0)),
}


def read(v: str) -> dict:
    m = R.load(R.MODELS[v])
    d = mujoco.MjData(m)
    mujoco.mj_kinematics(m, d)
    b = m.body
    base = b("arm_base").pos
    sh = d.site_xpos[m.site("shoulder").id]
    tip_local = m.site("tip").pos
    return dict(base_x=base[0], base_y=base[1], shoulder_h=sh[2] - R.DESK_Z, L1=b("j3_link").pos[2], L2=b("j4_wrist").pos[2],
                wrist_back=-b("monitor_mount").pos[1], wrist_down=-b("monitor_mount").pos[2],
                tip_front=-tip_local[1], tip_dz=tip_local[2],
                ranges=tuple(round(float(m.jnt_range[m.joint(j).id, 1]) / DEG, 1) for j in R.JOINTS),
                lower=tuple(round(float(m.jnt_range[m.joint(j).id, 0]) / DEG, 1) for j in R.JOINTS))


def main() -> int:
    bad = 0
    print("| 항목 | v1 xml | v1 표 | v2 xml | v2 표 |\n|---|---|---|---|---|")
    got = {v: read(v) for v in ("v1", "v2")}
    for k in ("base_x", "base_y", "shoulder_h", "L1", "L2", "wrist_back", "wrist_down", "tip_front", "tip_dz", "ranges"):
        cells = []
        for v in ("v1", "v2"):
            g, t = got[v][k], TABLE[v][k]
            if k == "ranges":
                same = all(abs(a - b) <= 0.1 for a, b in zip(g, t))
                cells += [str(g), str(t)]
            else:
                same = abs(g - t) <= 5e-5
                cells += [f"{g * 1000 + 0.0:.1f} mm", f"{t * 1000 + 0.0:.1f} mm"]
            if not same:
                bad += 1
                cells[-1] += " ✗"
        print(f"| {k} | " + " | ".join(cells) + " |")
    for v in ("v1", "v2"):
        assert all(abs(a + b) < 0.05 for a, b in zip(got[v]["ranges"], got[v]["lower"])), "관절 범위가 좌우 대칭이 아니다"
    print("관절 범위는 두 모델 모두 0을 가운데로 좌우 대칭.")

    # 2) v2 손끝 = 장면 monitor_center
    ms = mujoco.MjModel.from_xml_path(str(ROOT / "scenes" / "monitor_arm.xml"))
    ds = mujoco.MjData(ms)
    m2 = R.load(R.MODELS["v2"])
    d2 = mujoco.MjData(m2)
    sid_s, sid_2 = ms.site("monitor_center").id, m2.site("tip").id
    names = R.JOINTS
    qadr_s = [ms.jnt_qposadr[ms.joint(j).id] for j in names]
    rng = np.random.default_rng(0)
    qs = [rng.uniform(m2.jnt_range[[m2.joint(j).id for j in names], 0] * 0.9, m2.jnt_range[[m2.joint(j).id for j in names], 1] * 0.9) for _ in range(200)]
    keys = [np.array(ms.key_qpos[i][qadr_s]) for i in range(ms.nkey) if np.any(ms.key_qpos[i])]
    worst_p, worst_r = 0.0, 0.0
    for q in qs + keys:
        ds.qpos[qadr_s] = q
        mujoco.mj_kinematics(ms, ds)
        d2.qpos[:] = q
        mujoco.mj_kinematics(m2, d2)
        worst_p = max(worst_p, float(np.linalg.norm(ds.site_xpos[sid_s] - d2.site_xpos[sid_2])))
        worst_r = max(worst_r, float(np.abs(ds.site_xmat[sid_s] - d2.site_xmat[sid_2]).max()))
    print(f"v2 손끝 tip과 장면 monitor_center: 관절값 {len(qs)}개 + 키프레임 {len(keys)}개에서 위치 차 최대 {worst_p * 1000:.4f} mm, 자세 행렬 차 최대 {worst_r:.1e}")
    if worst_p > 1e-6 or worst_r > 1e-9:
        bad += 1
    if keys:
        K = np.degrees(np.array(keys))
        print("장면 키프레임 5개에서 쓴 관절 각도(°) 최소~최대: " + ", ".join(f"J{i + 1} {K[:, i].min():.0f}~{K[:, i].max():.0f}" for i in range(6)))
    print("\n치수 표와 xml이 같다." if not bad else f"\n어긋난 곳 {bad}개.")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
