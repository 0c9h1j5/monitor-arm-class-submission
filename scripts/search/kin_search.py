"""베이스 가운데(x=0) 기구 탐색: L1, L2, 어깨 옆 오프셋 s, 앞 오프셋 f."""
import sys, os, time, math, itertools, json
sys.path.insert(0, 'scripts')
import numpy as np, mujoco, armlib as A

# 지금 장면(오른쪽 뒤)에서 5자세 화면 자세와 경로 목표를 뽑는다
old = A.load_model(); do = mujoco.MjData(old)
targets = {}
for k in A.POSES:
    A.reset_to_key(old, do, k); targets[k] = A.site_pose(old, do)

xml = open('scenes/monitor_arm.xml', encoding='utf-8').read()
xml = xml.replace('<body name="arm_base" pos="0.38 0.32 0.72">', '<body name="arm_base" pos="0 0.32 0.72">')
xml = xml.replace('''        <!-- 2축: 어깨 수평축 상하 꺾임 (shoulder_pitch, 하부 링크 L1 = 0.40 m) -->''',
                  '''        <geom name="shoulder_offset" type="capsule" fromto="0 0 0 0.15 0 0" size="0.030" mass="0.4" material="mat_arm"/>
        <!-- 2축 -->''')
xml = xml.replace('<body name="monitor_mount" pos="0 0 0" gravcomp="1">', '<geom name="preroll_bracket" type="capsule" fromto="0 0 0 0.001 0 0" size="0.020" mass="0.2" contype="0" conaffinity="0" material="mat_metal"/>\n                <body name="monitor_mount" pos="0 0 0" gravcomp="1">', 1)
xml = xml.replace('<site name="monitor_center"', '<geom name="wrist_offset" type="capsule" fromto="0 0 0 0.001 0 0" size="0.020" mass="0.2" contype="0" conaffinity="0" material="mat_metal"/>\n                  <site name="monitor_center"', 1)
tmp = f'scenes/_search_{os.getpid()}.xml'; open(tmp, 'w', encoding='utf-8').write(xml)
m = mujoco.MjModel.from_xml_path(tmp); os.remove(tmp)
d = mujoco.MjData(m); dk = mujoco.MjData(m)
gid = {n: m.geom(n).id for n in ('upper_link', 'forearm_link', 'shoulder_offset')}
bid = {n: m.body(n).id for n in ('arm_upper', 'arm_forearm', 'wrist_yaw_body')}
LO0, HI0 = m.jnt_range[:, 0].copy(), m.jnt_range[:, 1].copy()
MON = m.body('monitor_mount').id
mon_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == MON and m.geom(g).name != 'wrist_offset']
mon_sites = [i for i in range(m.nsite) if m.site_bodyid[i] == MON]
G0 = {g: m.geom_pos[g].copy() for g in mon_geoms}
S0 = {i: m.site_pos[i].copy() for i in mon_sites}
WC0 = m.body_pos[m.body('webcam_unit').id].copy()
WOFF = [0.0]
PREROLL = [os.environ.get('PREROLL', '0') == '1']
WRIST_LIM = [float(os.environ.get('WRIST_LIM', '0'))]
B = np.array([0.0, 0.32, 0.82])  # 베이스 회전축 위 어깨 높이


def set_geom_capsule(g, p0, p1, r):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    v = p1 - p0; L = np.linalg.norm(v)
    m.geom_pos[g] = (p0 + p1) / 2
    z = v / L if L > 1e-9 else np.array([0, 0, 1.0])
    q = np.zeros(4); mujoco.mju_quatZ2Vec(q, z); m.geom_quat[g] = q
    m.geom_size[g][:2] = [r, max(L / 2, 1e-4)]


def configure(L1, L2, s, f, shoulder_lim=1.5, elbow_lim=2.7, w=0.0):
    # 손목 옆 오프셋 w: 모니터(geom·site·웹캠)를 손목 3축 교점에서 화면 로컬 +X로 w만큼 옮기고 브래킷으로 잇는다
    WOFF[0] = w
    if PREROLL[0]:
        # 롤 앞 오프셋: 손목 피치 몸체에서 모니터 몸체(롤 축)를 화면 가로 방향으로 w만큼 띄운다. 롤은 화면 중심을 지난다
        for g in mon_geoms:
            m.geom_pos[g] = G0[g]
        for i in mon_sites:
            m.site_pos[i] = S0[i]
        m.body_pos[m.body('webcam_unit').id] = WC0
        m.body_pos[MON] = [w, 0, 0]
        set_geom_capsule(m.geom('wrist_offset').id, [0, -0.004, 0], [0.001, -0.004, 0], 0.001)
        set_geom_capsule(m.geom('preroll_bracket').id, [0, 0, 0], [w if abs(w) > 1e-3 else 0.001, 0, 0], 0.020)
    else:
      m.body_pos[MON] = [0, 0, 0]
      for g in mon_geoms:
          m.geom_pos[g] = G0[g] + [w, 0, 0]
      for i in mon_sites:
          m.site_pos[i] = S0[i] + [w, 0, 0]
      m.body_pos[m.body('webcam_unit').id] = WC0 + [w, 0, 0]
      set_geom_capsule(m.geom('wrist_offset').id, [0, -0.004, 0], [w if abs(w) > 1e-3 else 0.001, -0.004, 0], 0.020)
    m.body_pos[bid['arm_upper']] = [s, f, 0]
    m.body_pos[bid['arm_forearm']] = [0, 0, L1]
    m.body_pos[bid['wrist_yaw_body']] = [0, 0, L2]
    set_geom_capsule(gid['upper_link'], [0, 0, 0.03], [0, 0, L1 - 0.03], 0.028)
    set_geom_capsule(gid['forearm_link'], [0, 0, 0.03], [0, 0, L2 - 0.03], 0.023)
    set_geom_capsule(gid['shoulder_offset'], [0, 0, 0], [s, f, 0] if (s or f) else [0.001, 0, 0], 0.030)
    m.jnt_range[:, 0], m.jnt_range[:, 1] = LO0, HI0
    m.jnt_range[1] = [-shoulder_lim, shoulder_lim]; m.jnt_range[2] = [-elbow_lim, elbow_lim]
    if WRIST_LIM[0]:
        m.jnt_range[3:6] = [[-WRIST_LIM[0], WRIST_LIM[0]]] * 3


def self_clear():
    mon = {m.body('monitor_mount').id, m.body('webcam_unit').id}
    a_ids = [gid['upper_link'], gid['shoulder_offset']]
    b_ids = [g for g in range(m.ngeom) if m.geom_bodyid[g] in mon]
    ft = np.zeros(6)
    return min(mujoco.mj_geomDistance(m, d, a, b, 0.3, ft) for a in a_ids for b in b_ids)


def evaluate_q(q, key):
    kid = m.key(key).id
    d.qpos[:] = q; d.mocap_pos[:] = m.key_mpos[kid].reshape(-1, 3); d.mocap_quat[:] = m.key_mquat[kid].reshape(-1, 4)
    mujoco.mj_forward(m, d)
    cl = A.clearances(m, d); sc = self_clear() * 1000
    return {'wall': cl['wall_mm'], 'desk': cl['desk_mm'], 'self': sc, 'ncon': int(d.ncon),
            'margin': min(cl['wall_mm'] - 80, cl['desk_mm'] - 50, sc - 5) if d.ncon == 0 else -999.0}


def seeds(p, R, s, rng, n_rand=5):
    # 손목 중심 = 모니터 중심에서 화면 뒤 49 mm (wrist_yaw_body 원점)
    W = p + R @ np.array([-WOFF[0], 0.049, 0])  # 롤 앞 오프셋도 가로형 근처에선 같은 근사
    if PREROLL[0]:
        return [rng.uniform(m.jnt_range[:, 0], m.jnt_range[:, 1]) for _ in range(6 * n_rand)], W
    h = W[:2] - B[:2]; rho = np.linalg.norm(h)
    if rho < abs(s) - 1e-9:
        return None, W
    al = math.atan2(h[1], h[0]); c = math.acos(max(-1, min(1, s / rho))) if rho > 1e-9 else 0
    out = []
    for psi in (al + c, al - c):
        psi = (psi + math.pi) % (2 * math.pi) - math.pi
        for _ in range(n_rand):
            q = rng.uniform(m.jnt_range[:, 0], m.jnt_range[:, 1]); q[0] = psi; out.append(q)
    return out, W


def best_solution(key, s, rng):
    p, R = targets[key]
    sd, W = seeds(p, R, s, rng)
    if sd is None:
        return None
    best = None
    for q0 in sd:
        q, e = A.ik(m, dk, q0, p, R, iters=300 if PREROLL[0] else 120)
        if e > 1e-5:
            continue
        ev = evaluate_q(q, key); ev['q'] = q
        if best is None or ev['margin'] > best['margin']:
            best = ev
            if ev['margin'] > 15:
                break
    return best


def gravity_torques(sol):
    """정지 중력 토크(어깨·팔꿈치) 근사: 링크 질량 길이 비례, 손목+모니터 5.0 kg은 모니터 중심."""
    return None


if __name__ == '__main__':
    rng = np.random.default_rng(0)
    t0 = time.time()
    configure(0.40, 0.36, 0.15, 0.0)
    for k in A.POSES:
        print(k, best_solution(k, 0.15, rng) and {kk: (round(v, 1) if isinstance(v, float) else v) for kk, v in best_solution(k, 0.15, rng).items() if kk != 'q'})
    print('time per config', round((time.time() - t0) / 2, 2), 's')
