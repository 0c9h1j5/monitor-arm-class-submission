# v2.3 VESA 판 아래 ToF 개수·각도 고르기(결과는 D07 v2.3). 실행: uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/tof_design.py
"""VESA 판 아래 ToF 배치 고르기: 개수·앞 기울기·옆 벌림별로, 모니터 하단 아래 책상 띠(+30 mm 높이)를 원뿔(반각 13.5°)이
패널에 안 가리고 덮는 비율. 앉기 낮춤(하단 0.85 m)과 서기."""
import itertools, math, numpy as np, mujoco, armlib as A, sim_safety as S
sim = S.Sim(False, 6.0); m = sim.m; d = mujoco.MjData(m)
pan = m.geom("monitor_panel").id
HALF = math.radians(13.5)
def poses():
    q1, _, _ = S.lowered_seated(sim, 0.85)
    return {"앉기 낮춤 0.85": ("seated", q1), "서기": ("standing", sim.keyq("standing"))}
def sensors(n, th, ps):
    xs = {1: [0.0], 2: [-0.045, 0.045], 3: [-0.045, 0.0, 0.045]}[n]
    out = []
    for x in xs:
        psi = 0.0 if x == 0 else math.copysign(ps, x)
        v = np.array([math.tan(math.radians(psi)), -math.tan(math.radians(th)), -1.0]); v /= np.linalg.norm(v)
        out.append((np.array([x, -0.002, -0.055]), v))
    return out
def coverage(key, q, sens):
    A.reset_to_key(m, d, key); d.qpos[:] = A.q7(q); mujoco.mj_forward(m, d)
    bid = m.body("monitor_mount").id; Rb = d.xmat[bid].reshape(3, 3); pb = d.xpos[bid]
    Rp = d.geom_xmat[pan].reshape(3, 3); pp = d.geom_xpos[pan]; hx, hy, hz = m.geom_size[pan]
    # 책상 띠: 패널 가로 폭 × (패널 뒷면 ~ 화면 앞 + 100 mm), 높이 = 책상 + 30 mm
    pts = []
    for u in np.linspace(-hx * 0.95, hx * 0.95, 25):
        for w in np.linspace(-0.10 - hy, hy, 8):  # 로컬 y: −는 화면 앞(사용자 쪽)
            P = pp + Rp @ np.array([u, w, 0.0]); P[2] = A.DESK_Z + 0.030; pts.append(P)
    world = [(pb + Rb @ p, Rb @ v) for p, v in sens]
    hit = 0
    for P in pts:
        ok = False
        for s0, ax in world:
            r = P - s0; L = np.linalg.norm(r); r /= L
            if math.acos(np.clip(r @ ax, -1, 1)) > HALF: continue
            # 패널에 가리는지
            dist = mujoco.mju_rayGeom(pp, Rp.flatten(), m.geom_size[pan], s0, r, mujoco.mjtGeom.mjGEOM_BOX)
            if 0 <= dist < L: continue
            if L > 1.3: continue
            ok = True; break
        hit += ok
    return hit / len(pts)
P = poses()
res = []
for n, th, ps in itertools.product((1, 2, 3), (0, 5, 10, 15, 20, 30), (0, 15, 25, 35)):
    if n == 1 and ps: continue
    sens = sensors(n, th, ps)
    c = {k: coverage(*v, sens) for k, v in P.items()}
    res.append((n, th, ps, c))
    print(n, th, ps, {k: round(v * 100) for k, v in c.items()}, flush=True)
