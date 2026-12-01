"""V3 벽 있음 앉기 → 기대기 경로 찾기(새 목표: 화면 중심 = 눈 높이). 보기용 탐색, 확정 아님.

시도(매 스텝 벽 80 · 책상 50 · 자기 5 mm · 접촉 0 · 관절 한도, 벽 있음 판정):
  ① 데카르트 경유점: 앉기 → 경유 화면(위 dz · 앞 dy) → 기대기, 각 구간 화면 중심 직선 + 자세 slerp, 연속 역기구학.
  ② 관절 공간: 앉기 해 → (경유 해) → 기대기 해를 관절각 직선 보간(해 갈아타기 포함: 출발 앉기 해는 숙이기를 가장 많이 따라가는 갈래).
시간: 스텝마다 max(관절 변화 최대 / 0.5 rad/s, 화면 중심 이동 / 0.15 m/s)를 더함(R-11 속도 한도, 가감속 없음) → R-05 5 s와 비교.
결과: path_results.json (통과 경로 관절 열 포함).

실행: uv run --with mujoco==4.0.1 --with numpy python docs/compare/v19/vertical_tune/center_eye/plan_path.py
"""
import itertools
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import eval_center as EC  # noqa: E402
import tune as TU  # noqa: E402

V3 = dict(L1=0.45, L2=0.30, hs=0.18, ox=0.0, w=0.10, v=0.08, sh_deg=110)
W_LIM, V_LIM = 0.5, 0.15


def distinct(sols, i, n=12):
    out = []
    for s in sorted([s for s in sols if s[i] >= 0], key=lambda s: -s[i]):
        if all(np.abs(s[0] - c[0]).max() > 0.2 for c in out):
            out.append(s)
        if len(out) >= n:
            break
    return out


def check(arm, qs, key="reclined"):
    """관절 열을 판정. (최소 여유, 처음 실패 이유, 시간 s)"""
    worst, why, t = 1e9, "", 0.0
    prev_q, prev_p = None, None
    for q in qs:
        mw, _, info = arm.judge(np.asarray(q), key)
        p = arm.d.site_xpos[arm.sid].copy()
        if mw < worst:
            worst, why = mw, info["why_w"]
        if prev_q is not None:
            t += max(np.abs(np.asarray(q) - prev_q).max() / W_LIM, np.linalg.norm(p - prev_p) / V_LIM)
        prev_q, prev_p = np.asarray(q), p
        if mw < 0:
            return mw, why, t
    return worst, why, t


def joint_line(q0, q1, step=0.02):
    n = max(2, int(np.ceil(np.abs(q1 - q0).max() / step)) + 1)
    return [q0 + (q1 - q0) * k / (n - 1) for k in range(n)]


def cart_chain(arm, q0, segs):
    """segs: [(p0,R0,p1,R1), ...]. 연속 역기구학 관절 열 또는 None."""
    qs, q = [q0], q0
    for p0, R0, p1, R1 in segs:
        for k in range(1, 41):
            p, R = TU.D.slerp(p0, R0, p1, R1, k / 40)
            q2, ok = arm.ik(p, R, q, iters=200)
            if not ok or np.abs(q2 - q).max() > 0.35:
                return None
            qs.append(q2)
            q = q2
    return qs


def main():
    EC.use_new_targets()
    rng = np.random.default_rng(0)
    arm = TU.Arm(V3)
    T = TU.D.T
    ps, Rs = T("seated")
    pr, Rr = T("reclined")
    pl, Rl = T("lean_forward")
    seat = distinct(arm.solutions("seated", ps, Rs, rng=rng, n=80), 1)
    recl = distinct(arm.solutions("reclined", pr, Rr, rng=rng, n=80), 1)
    # 앉기 갈래마다 숙이기 따라가는 정도
    branches = []
    for s in seat:
        jl, _, _ = TU.chain(arm, "lean_forward", [TU.D.slerp(ps, Rs, pl, Rl, k / 100) for k in range(101)], s[0], True, keep=3.0)
        branches.append(dict(q=s[0], margin=float(s[1]), lean=max(jl, 0) / 100))
    print("앉기 갈래", [(round(b["margin"], 1), b["lean"]) for b in branches], "기대기 해", len(recl), flush=True)
    found = []
    vias = [(dy, dz) for dy in (0.0, -0.05, -0.10, -0.15, -0.20, -0.25) for dz in (0.0, 0.05, 0.10, 0.15)]
    for bi, b in enumerate(branches):
        # ② 관절 공간 직접
        for ri, r in enumerate(recl):
            qs = joint_line(b["q"], r[0])
            mg, why, t = check(arm, qs)
            if mg >= 0:
                found.append(dict(kind="관절 직선", branch=bi, lean=b["lean"], recl=ri, margin=mg, time=t, qs=[q.tolist() for q in qs]))
        # ①·② 경유점
        for dy, dz in vias:
            pv = ps + np.array([0, dy, dz])
            Rv = Rs
            qs = cart_chain(arm, b["q"], [(ps, Rs, pv, Rv), (pv, Rv, pr, Rr)])
            if qs is not None:
                mg, why, t = check(arm, qs)
                if mg >= 0:
                    found.append(dict(kind=f"데카르트 경유(앞 {-dy * 1000:.0f}, 위 {dz * 1000:.0f} mm)", branch=bi, lean=b["lean"], margin=mg, time=t,
                                      qs=[q.tolist() for q in qs]))
            vs = distinct(arm.solutions("reclined", pv, Rv, rng=rng, n=15), 1, n=4)
            for v in vs:
                for ri, r in enumerate(recl):
                    qs = joint_line(b["q"], v[0]) + joint_line(v[0], r[0])[1:]
                    mg, why, t = check(arm, qs)
                    if mg >= 0:
                        found.append(dict(kind=f"관절 경유(앞 {-dy * 1000:.0f}, 위 {dz * 1000:.0f} mm)", branch=bi, lean=b["lean"], recl=ri, margin=mg, time=t,
                                          qs=[q.tolist() for q in qs]))
        print(f"갈래 {bi} (숙이기 {b['lean']:.2f}) 통과 경로 누적 {len(found)}", flush=True)
    found.sort(key=lambda f: (-f["lean"], f["time"] > 5.0, f["time"], -f["margin"]))
    for bi in range(len(branches)):
        fs = [f for f in found if f["branch"] == bi]
        if fs:
            f = min(fs, key=lambda f: f["time"])
            dq = np.abs(np.array(f["qs"][-1]) - np.array(f["qs"][0]))
            print(f"  갈래 {bi} 가장 빠른: {f['kind']} {f['time']:.2f} s, 관절 변화 deg {np.round(np.degrees(dq)).tolist()}")
    for f in found[:10]:
        print(f"  {f['kind']} 갈래 {f['branch']} 숙이기 {f['lean']:.2f} 여유 {f['margin']:.1f} mm 시간 {f['time']:.2f} s")
    json.dump(dict(params=V3, branches=[dict(margin=b["margin"], lean=b["lean"], q=b["q"].tolist()) for b in branches],
                   n_found=len(found), best=found[:10]), open(HERE / "path_results.json", "w"), ensure_ascii=False, indent=1, default=float)


if __name__ == "__main__":
    main()
