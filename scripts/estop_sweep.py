"""R-09 정지 버튼 누르는 시점을 궤적 전 구간에서 10 ms마다 훑는다(v1.6, 재검수 높음 1).

네 시험 구간(앉기 → 서기, 서기 → 기대 눕기, 피벗 상승 + 회전, 피벗 하강)의 10 ms 격자 × 모니터 2·4·6·8·10 kg, gravcomp 이상 보상. 정지 버튼 없이 한 번 돌리며 10 ms마다
물리 상태를 저장하고, 각 시점에서 그 상태로 돌아가 정지 버튼을 눌러 0.4 s 돌린다. 시점마다
  - 모니터 모든 점(꼭짓점 8개) 5 mm/s 이하가 된 시각(시작)과 그 상태가 20 ms 이어진 시각(정지, R-09 판정: 2~7 kg 100 ms · 8~10 kg 125 ms, 서기→기대 눕기 이동 중 140 ms(v2.2))
  - 관절별 모터 토크(서보 + 동적 제동) 최대 + 그 하중의 남는 정지 부하 → 연속 정격·R-11 한도와 비교
  - 접촉 수
를 잰다. 체결 뒤 흐름(2 s 유지)은 sim_safety의 기본 세 시점에서 본다.
실패가 하나라도 있으면 종료 코드 1.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/estop_sweep.py [2,4,6,8,10] [0.01]
"""
from __future__ import annotations

import copy
import json
import sys

import mujoco
import numpy as np

import armlib as A
import sim_safety as S


def cases(sim: S.Sim):
    m = sim.m
    out = []
    q0 = A.q6(m.key_qpos[m.key("seated").id])
    p1, R1 = sim.key_pose("standing")
    out.append(("앉기→서기", "seated", "standing", S.concat([sim.line(q0, p1, R1, "move", fast=True)]), 0.0))
    q0 = A.q6(m.key_qpos[m.key("standing").id])
    p1, R1 = sim.key_pose("reclined")
    out.append(("서기→기대 눕기", "standing", "reclined", S.concat([sim.jline(q0, sim.keyq("reclined"), "move")]), 0.0))  # v2.1 관절 직선
    q0 = A.q6(m.key_qpos[m.key("seated").id])
    p0, R0 = sim.pose_of(q0)
    pp, Rp = sim.key_pose("portrait")
    pl = np.array([p0[0], p0[1], A.PIVOT_CENTER_Z + 0.006])
    s1 = sim.line(q0, pl, R0, "lift")
    s2 = sim.line(s1[1][-1], pl, Rp, "rotate")
    out.append(("피벗 상승·회전", "seated", None, S.concat([s1, s2]), 0.0))
    # v1.7: 피벗 하강 구간도 넣는다(같은 상승·회전 뒤, 하강이 시작된 뒤 시점만 누른다)
    s3 = sim.line(s2[1][-1], pp, Rp, "descend")
    full = S.concat([s1, s2, s3])
    out.append(("피벗 하강", "seated", None, full, full.phases[2][0]))
    return out


def sweep(kg: float, dt: float = 0.01) -> dict:
    sim = S.Sim(False, kg)
    res_all = {}
    for label, start, user, traj, t_from in cases(sim):
        sim.setup(start, user_key=user)
        base = sim.run("snap", traj, {}, "", extra=0.0, snap_every=dt)
        snaps = base.metrics["snaps"]
        rows = []
        for sd in snaps:
            sim.d = copy.copy(sd)
            t0 = sim.d.time
            if t0 < 0.02 or t0 < t_from:
                continue
            r = sim.run("stop", traj, {}, "", stop_at=t0, brake=S.BRAKE, t_stop=t0 + 0.40)
            em = S.estop_metrics(r.metrics["estop"])
            tq = em["motor"] + sim.reserve
            rows.append({"t": round(t0, 3), "v0": em["v0"], "stop_ms": em["stop_ms"], "start_ms": em["stop_start_ms"], "tau": tq.tolist(), "ncon": em["ncon"]})
        res_all[label] = rows
    sim.d = mujoco.MjData(sim.m)
    return {"kg": kg, "cases": res_all, "reserve": sim.reserve.tolist(), "brake_cap": sim.brake_cap.tolist()}


def summarize(out: dict) -> tuple[list, bool]:
    lim_c = np.minimum(A.RATED, A.R11_TAU)
    lines, ok_all = [], True
    for label, rows in out["cases"].items():
        st = np.array([r["stop_ms"] for r in rows])
        tq = np.array([r["tau"] for r in rows])
        imax = int(np.nanargmax(st))
        jmax = tq.max(axis=0)
        ok = bool(np.all(np.isfinite(st)) and st.max() <= S.r09_stop_limit(out['kg'], 'stand2rec' if label.startswith('서기→기대 눕기') else None) and np.all(jmax <= lim_c + 1e-6) and max(r["ncon"] for r in rows) == 0)
        ok_all &= ok
        lines.append(f"| {out['kg']:.0f} kg | {label} | {len(rows)} | {rows[imax]['start_ms']:.0f} / {np.nanmax(st):.0f} ms (누름 {rows[imax]['t']:.2f} s) | "
                     f"{' · '.join(f'{x:.1f}' for x in jmax)} | {'PASS' if ok else 'FAIL'} |")
    return lines, ok_all


def main():
    kgs = [float(x) for x in (sys.argv[1] if len(sys.argv) > 1 else "2,4,6,8,10").split(",")]
    dt = float(sys.argv[2]) if len(sys.argv) > 2 else 0.01
    print(f"정지 버튼 시점 전 구간 훑기: {dt * 1000:.0f} ms 간격 · 제동 상한 = min(연속 정격, R-11 한도) − 정지 부하")
    print(f"한도(연속 정격 ∧ R-11) J1~J6 {np.minimum(A.RATED, A.R11_TAU).tolist()} N·m")
    print("| 모니터 | 궤적 | 누름 시점 수 | 정지 최대: 시작 / 20 ms 확인(그 누름 시각) | 모터 토크 + 정지 부하 최대 J1~J6 N·m | 판정 |")
    print("|---|---|---|---|---|---|")
    ok_all = True
    dump = []
    for kg in kgs:
        out = sweep(kg, dt)
        dump.append(out)
        lines, ok = summarize(out)
        ok_all &= ok
        for ln in lines:
            print(ln, flush=True)
    (A.ROOT / "docs" / "data").mkdir(parents=True, exist_ok=True)
    json.dump(dump, open(A.ROOT / "docs" / "data" / f"estop_sweep_{'_'.join(str(int(k)) for k in kgs)}.json", "w"), indent=0)
    print("전체", "PASS" if ok_all else "FAIL")
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
