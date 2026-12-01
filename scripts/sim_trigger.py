"""R-20(v2.3) 시험: 새 자세가 2초 넘게 이어지고 목표와 차이가 15 mm 또는 10°를 넘을 때만 움직이는지.

목표와 차이 = armlib.pose_metrics의 R-02 값(화면 중심이 시선선에서 벗어난 mm)과 눈–화면 거리가 0.50~0.70 m 밖으로 나간 mm 중 큰 것,
그리고 R-03 값(화면 법선–얼굴 정면 각도). 시선은 머리 자세로만 정한다(눈동자 이동은 입력에 없음).
50 Hz로 사람(mocap)을 움직이고 src/trigger.MoveTrigger가 시작을 정한다. 팔은 시작하면 관절 직선(자세 바꿈 이동 계획)으로
기구학적으로 따라간다(물리 없이 계획 궤적을 그대로 재생, 안전 판정은 sim_safety에서 따로 함).
  ① 앉아서 1초 동안 고개를 옆으로 30° 돌렸다 돌아옴 → 움직이지 않아야 함
  ② 앉기 → 기대 눕기로 1초에 걸쳐 바꾸고 그대로 있음 → 바뀐 지 2초 뒤 움직이기 시작, 끝나면 R-01~R-03 안
판정: src/judge.judge_r20. 실행: uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/sim_trigger.py
"""
from __future__ import annotations

import sys
from pathlib import Path

import mujoco
import numpy as np

import armlib as A
import sim_safety as S

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
import judge  # noqa: E402
from trigger import MoveTrigger  # noqa: E402

DT = 0.02


def quat_yaw(q, deg):
    r = np.zeros(4)
    mujoco.mju_axisAngle2Quat(r, np.array([0, 0, 1.0]), np.radians(deg))
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, r, q)
    return out


def errors(m, d):
    pm = A.pose_metrics(m, d)
    dist_ex = max(0.0, 0.50 - pm["dist_m"], pm["dist_m"] - 0.70) * 1000
    return max(pm["height_err_mm"], dist_ex), pm["angle_deg"], pm


def run_case(sim, name, human, T_end, goal_key):
    """human(t) → (mocap_pos, mocap_quat). 반환: trace, 시작 시각, 끝 pose_metrics."""
    m = sim.m
    d = mujoco.MjData(m)
    A.reset_to_key(m, d, "seated")
    q = A.q6(m.key_qpos[m.key("seated").id])
    trig = MoveTrigger()
    trace, t_start, traj, t0 = [], None, None, None
    t = 0.0
    while t <= T_end + 1e-9:
        mp, mq = human(t)
        d.mocap_pos[:] = mp
        d.mocap_quat[:] = mq
        moving = False
        if traj is not None:
            tt = t - t0
            if tt <= traj.T[-1]:
                k = int(np.searchsorted(traj.T, tt))
                q = traj.Q[min(k, len(traj.Q) - 1)]
                moving = True
            else:
                q = traj.Q[-1]
        d.qpos[:] = A.q7(q)
        mujoco.mj_forward(m, d)
        e_mm, e_deg, pm = errors(m, d)
        if traj is None and trig.update(t, e_mm, e_deg):
            t_start, t0 = t, t
            sim.d.mocap_pos[:] = d.mocap_pos
            sim.d.mocap_quat[:] = d.mocap_quat
            traj = S.concat([sim.jline(q, sim.keyq(goal_key), "follow")])
        trace.append((round(t, 3), e_mm, e_deg, moving))
        t += DT
    return trace, t_start, pm


def main():
    sim = S.Sim(False, A.MONITOR_KG)
    m = sim.m
    ks, kr = m.key("seated").id, m.key("reclined").id
    p_s, q_s = m.key_mpos[ks].reshape(-1, 3).copy(), m.key_mquat[ks].reshape(-1, 4).copy()
    p_r, q_r = m.key_mpos[kr].reshape(-1, 3).copy(), m.key_mquat[kr].reshape(-1, 4).copy()
    head = m.body("user_head").mocapid[0]

    def turn(t):  # 1.0 s부터 0.15 s에 30° 돌리고, 2.0 s부터 0.15 s에 되돌림(돌린 채 약 1초)
        a = 30.0 * (np.clip((t - 1.0) / 0.15, 0, 1) - np.clip((t - 2.0) / 0.15, 0, 1))
        qq = q_s.copy()
        qq[head] = quat_yaw(q_s[head], a)
        return p_s, qq

    def recline(t):  # 1.0 s부터 1초에 걸쳐 앉기 → 기대 눕기
        s = float(np.clip(t - 1.0, 0, 1))
        qq = (1 - s) * q_s + s * q_r
        qq /= np.linalg.norm(qq, axis=1, keepdims=True)
        return (1 - s) * p_s + s * p_r, qq

    rows = []
    tr1, st1, pm1 = run_case(sim, "turn", turn, 6.0, "seated")
    peak = max(tr1, key=lambda r: r[1] + r[2])
    ok1 = judge.judge_r20(tr1) and st1 is None
    rows.append(("R-20", f"① 1초 고개 돌림(최대 차이 {peak[1]:.0f} mm · {peak[2]:.0f}°, 기준 넘은 시간 {sum(1 for r in tr1 if r[1] > 15 or r[2] > 10) * DT:.2f} s) → "
                         f"{'움직이지 않음' if st1 is None else f'{st1:.2f} s에 움직임'}", ok1))
    tr2, st2, pm2 = run_case(sim, "recline", recline, 9.0, "reclined")
    first_over = next((r[0] for r in tr2 if r[1] > 15 or r[2] > 10), None)
    ok2 = judge.judge_r20(tr2) and st2 is not None and A.pose_ok(pm2)
    rows.append(("R-20", f"② 앉기 → 기대 눕기(1 s에 바꾸고 유지): 기준 넘음 {first_over:.2f} s → 움직임 시작 "
                         f"{(st2 if st2 is not None else float('nan')):.2f} s(차이 {(st2 - first_over) if st2 is not None else float('nan'):.2f} s, 기준 2 s) · "
                         f"끝 거리 {pm2['dist_m']:.3f} m · 시선선 {pm2['height_err_mm']:.1f} mm · 각도 {pm2['angle_deg']:.1f}°", ok2))
    for rid, text, ok in rows:
        print(f"  {'PASS' if ok else 'FAIL'} {rid} {text}")
    print("전체", "PASS" if all(r[2] for r in rows) else "FAIL")
    sys.exit(0 if all(r[2] for r in rows) else 1)


if __name__ == "__main__":
    main()
