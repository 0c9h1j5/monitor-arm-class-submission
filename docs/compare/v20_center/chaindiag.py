"""키프레임 앉기에서 기대기·숙이기, 서기에서 앉기로 연속 IK: 처음 막히는 곳과 까닭."""
import mujoco, numpy as np
import armlib as A, solve_keyframes as SK
m = A.load_model(); d = mujoco.MjData(m)
def run(k0, k1, key, n):
    q = A.q6(m.key_qpos[m.key(k0).id])
    for j in range(1, n + 1):
        p, R = SK.slerp_target(k0, k1, j / n)
        q2, err = A.ik(m, d, q, p, R, iters=300)
        if err > 1e-4 or np.abs(q2 - q).max() > 0.35:
            return f"{k0}→{k1}: {j/n*100:.0f}%에서 역기구학 끊김(해 갈래가 바뀜, 관절 점프 {np.degrees(np.abs(q2-q).max()):.0f}°)"
        mg, cl, sc = SK.margin(m, d, q2, key)
        if mg < 0:
            _, pair = A.self_clearance(m, d, detail=True)
            cons = [(m.geom(d.contact[i].geom1).name, m.geom(d.contact[i].geom2).name) for i in range(d.ncon)][:2]
            why = "관절 한도" if mg == -998 else (f"접촉 {cons}" if mg == -999 else
                  f"벽 {cl['wall_mm']:.0f} mm({cl['wall_geom']}) · 책상 {cl['desk_mm']:.0f} · 자기 {sc:.1f} mm({pair})")
            return f"{k0}→{k1}: {j/n*100:.0f}%에서 막힘 — {why}"
        q = q2
    return f"{k0}→{k1}: 통과"
print("NOWALL", A.NO_WALL)
print(run("seated", "reclined", "reclined", 40)); print(run("seated", "lean_forward", "lean_forward", 100)); print(run("standing", "seated", "seated", 40)); print(run("standing", "reclined", "reclined", 40))
