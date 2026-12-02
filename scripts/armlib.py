"""장면 v4 공용 함수: 기하 여유, ToF 원뿔, 화면 자세 지표, 6축 역기구학, 궤적 시간 배분.

check_scene.py, sim_safety.py, check_cameras.py, render_scene.py가 같이 쓴다.
"""
from __future__ import annotations

from pathlib import Path
import math
import os

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
SCENE = ROOT / "scenes" / "monitor_arm.xml"

DESK_Z = 0.72
WALL_Y = 0.43  # 실제 벽 앞면. 설치 때 입력한 가상 벽도 같은 값으로 둔다(R-15)
DESK_BACK_Y = 0.35  # 책상 뒤 끝
VWALL_MARGIN = 0.080  # R-15 경로 여유
DESK_MARGIN = 0.050  # R-10 책상 여유
SAFE_LOW_Z = DESK_Z + 0.180  # 책상 물품 기준선 0.90 m (R-13, R-14)
PIVOT_CENTER_Z = SAFE_LOW_Z + math.hypot(0.305, 0.18)  # 1.254 m (R-13)

V_LIN = 0.15  # R-11 화면 직선 속도
W_ANG = 0.50  # R-11 관절·화면 각속도
V_DESC = 0.08  # R-14 0.90 m 아래 하강 속도
TOF_BOTTOM_STOP = 0.040  # R-14
TOF_REAR_STOP = 0.060  # R-15
TOF_HALF_FOV = math.radians(13.5)  # VL53L1X 시야 27도

POSES = ("seated", "lean_forward", "reclined", "standing", "portrait")
# v2.0 사진형 수직 다관절 6축 V3(D06 1절): J1 베이스 요 · J2 어깨 피치 · J3 팔꿈치 피치 · J4 손목 요 · J5 손목 피치 · J6 피벗 롤
ARM_BODIES = ("j1_link", "j2_link", "j3_link", "j4_wrist", "j5_wrist", "monitor_mount", "webcam_unit")
# 제자리에서만 도는 베이스 쪽 부품(턴테이블·어깨 요크·어깨 모듈). 경로 점이 아니라 R-15 경로 판정에서 빼고 따로 적는다
FIXED_ROTATING_GEOMS = ("j1_hub", "shoulder_yoke", "j2_housing")
# v2.2 주인 결정: 모니터에는 센서를 붙이지 않는다(하단 ToF·모니터 뒤·팔꿈치·손목 ToF 6개 뺌).
# 벽 거리는 VESA 판 뒷면 ToF 2개, 책상 물건은 베이스 앞면 카메라(R-14·R-17), 피벗은 올리고 돌리기(R-13), 닿으면 토크 이상 정지(R-16)와 쿠션
# v2.3: VESA가 아래쪽인 기준 모니터라 VESA 판 아래 끝에 ToF 3개(앞 10°, 바깥 둘 옆 15°). 빛이 모니터 아래 끝 밑으로 빠져 책상을 본다.
# 패널에 가리는 광선은 버린다(bottom_gap). 정지 조건: 본 물건 윗면이 모니터 최저점 아래 40 mm 안(R-14)
BOTTOM_TOFS: tuple[str, ...] = ("tof_vesa_bot_l", "tof_vesa_bot_c", "tof_vesa_bot_r")
REAR_TOFS = ("tof_vesa_rear_l", "tof_vesa_rear_r")
JOINT_NAMES = ("j1_base_yaw", "j2_shoulder_pitch", "j3_elbow_pitch", "j4_wrist_yaw", "j5_wrist_pitch", "j6_pivot_roll")
# 관절 모듈 (v2.0, D06 1-3절, ZeroErr 파라미터표, 모두 브레이크 포함 1:100):
# J1·J2 eRob110I V6, J3·J4·J5 eRob80I V6, J6 eRob70I V5 (어깨 균형 스프링 안. 모터만 안은 D06 1-3절 표)
RATED = np.array([87.0, 87.0, 31.0, 31.0, 31.0, 31.0])  # 연속 정격 (v2.3: J6 eRob70I → eRob80I)
PEAK = np.array([204.0, 204.0, 70.0, 70.0, 70.0, 70.0])  # 가감속(시작·정지) 최대
MOMENTARY = np.array([369.0, 369.0, 143.0, 143.0, 143.0, 143.0])  # 순간 최대
# D03 R-11 관절 토크 한도: 베이스·팔꿈치 45, 어깨 60, 손목 3축 20 N·m (v2.0: J1 베이스 · J2 어깨 · J3 팔꿈치 · J4~J6 손목)
R11_TAU = np.array([45.0, 60.0, 45.0, 20.0, 20.0, 20.0])
# 참고 실험용: MONITOR_ARM_R11_WRIST=30이면 손목 3축 한도를 바꿔 본다(v2.0 주인 결정 대기, 기본 20 그대로)
if os.environ.get("MONITOR_ARM_R11_WRIST"):
    R11_TAU[3:6] = float(os.environ["MONITOR_ARM_R11_WRIST"])
R11_FORCE = 80.0  # D03 R-11 말단 접촉력 N
# 기준(6 kg, 균형 스프링 있음) 남는 정지 부하 참고값. 하중·스프링 안별 값은 static_reserve(m)으로 계산한다
STATIC_RESERVE = np.array([0.0, 12.0, 10.0, 8.0, 8.0, 0.3])
TORQUE_LIMITS = MOMENTARY - STATIC_RESERVE  # 참고(순간 최대 - 정지 부하)

# v2.0: 6관절 모두 구동, 종속 관절 없음. 예전(데스커형 7칸) 코드와 맞추려고 q7/q6/JC 이름은 그대로 두고 항등으로 쓴다
ACT_DOF = np.arange(6)
FOLLOW_DOF, LIFT_DOF = None, 1
JC = np.eye(6)


def q7(q):
    """구동 6칸 → qpos(v2.0은 같다). 늘 복사본을 돌려준다(d.qpos를 그대로 넘기면 나중에 같이 바뀐다)."""
    return np.array(q, float)


def q6(q):
    """qpos → 구동 6칸 복사본."""
    return np.array(q, float)


def act_range(m):
    return m.jnt_range[ACT_DOF]


# v2.0 중력 보상 두 안(D06 1-3절, 주인 결정 대기). 환경 변수 MONITOR_ARM_SPRING으로 고른다:
#   "balancer"(기본): 어깨에 영길이 스프링 2개 + 평행 링크(팔꿈치 절대각 전달)로 아래·위 링크와 모니터 무게를 정적 균형.
#                     남는 몫 = 균형식 a·sin q2 + b·cos q2 + c·sin(q2+q3) + d·cos(q2+q3) 맞춤 잔차(손목 띄움 때문) + 장력 설정 오차 1 kg.
#   "none": 스프링 없이 모터만(CyboPal형). 남는 몫 = 중력 토크 전부.
# 장면은 gravcomp(제어기 중력 보상)로 무게를 빼고 돌리므로 실제 모터 토크 = 장면 구동 토크 + 이 남는 몫이다.
SPRING_MODE = os.environ.get("MONITOR_ARM_SPRING", "balancer")
SPRING_K_PER_KG = 0.0  # 예전(데스커형 J3 K·cos) 이름. v2.0은 load_error_torque()를 쓴다


MONITOR_KG = 6.0  # 기준 모니터 EIZO EV2720S 5.7 kg + VESA 판 0.3 kg(v2.5). 지원 범위 2~10 kg

_RESERVE_CACHE: dict = {}


def workspace_samples(m: mujoco.MjModel, n: int = 300, seed: int = 3) -> np.ndarray:
    """정지 부하·관성을 잴 작업 자세(v2.0): 키프레임 5개 + 키프레임 쌍 사이 관절 직선(10등분) + 그 둘레 ±0.1 rad 흔든 자세 n개.
    키프레임이 아직 없으면 관절 범위 임의 자세 중 화면 중심이 책상 위 작업 공간(z 0.85~1.70 m, y −0.45~0.35 m)인 것."""
    rng = np.random.default_rng(seed)
    keys = [m.key_qpos[i][ACT_DOF].copy() for i in range(m.nkey) if np.any(m.key_qpos[i])]
    if len(keys) >= 2:
        out = list(keys)
        for a in range(len(keys)):
            for b in range(a + 1, len(keys)):
                out += [keys[a] + (keys[b] - keys[a]) * k / 10 for k in range(1, 10)]
        base = np.array(out)
        r = act_range(m)
        jit = base[rng.integers(0, len(base), n)] + rng.normal(0, 0.1, (n, 6))
        jit = np.clip(jit, r[:, 0], r[:, 1])
        return np.vstack([base, jit])
    d = mujoco.MjData(m)
    r = act_range(m)
    out = []
    sid = m.site("monitor_center").id
    for _ in range(1500):
        q = r[:, 0] + (r[:, 1] - r[:, 0]) * rng.random(6)
        d.qpos[:] = q7(q)
        mujoco.mj_kinematics(m, d)
        p = d.site_xpos[sid]
        if 0.85 <= p[2] <= 1.70 and -0.45 <= p[1] <= 0.35:
            out.append(q)
    return np.array(out)


def load_error_torque(m: mujoco.MjModel, d: mujoco.MjData, dkg: float = 1.0) -> np.ndarray:
    """지금 자세에서 모니터 무게가 dkg 다를 때 관절 정지 토크(장력 설정 오차). 모니터 무게 중심에 dkg·g를 건 J^T F."""
    jp = np.zeros((3, m.nv))
    mujoco.mj_jacSubtreeCom(m, d, jp, m.body("monitor_mount").id)
    return (jp.T @ np.array([0.0, 0.0, 9.81 * dkg]))[ACT_DOF]


_ERR_CACHE: dict = {}


def load_error_max(m: mujoco.MjModel) -> np.ndarray:
    """작업 공간에서 모니터 1 kg 오차(균형 스프링 장력 설정 오차)가 만드는 관절 정지 토크 최대."""
    key = round(float(m.body_subtreemass[m.body("monitor_mount").id]), 4)
    if key not in _ERR_CACHE:
        d = mujoco.MjData(m)
        E = []
        for q in workspace_samples(m):
            d.qpos[:] = q7(q)
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            E.append(np.abs(load_error_torque(m, d)))
        _ERR_CACHE[key] = np.array(E).max(0)
    return _ERR_CACHE[key]


def static_reserve(m: mujoco.MjModel, mode: str | None = None) -> np.ndarray:
    """그 모델(모니터 무게)·중력 보상 안의 남는 정지 부하 N·m(관절별 작업 공간 최대)."""
    mode = mode or SPRING_MODE
    key = (round(float(m.body_subtreemass[m.body("monitor_mount").id]), 4), mode)
    if key in _RESERVE_CACHE:
        return _RESERVE_CACHE[key]
    d = mujoco.MjData(m)
    Q = workspace_samples(m)
    G, E = [], []
    for q in Q:
        d.qpos[:] = q7(q)
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        G.append(d.qfrc_bias[ACT_DOF].copy())
        E.append(np.abs(load_error_torque(m, d)))
    G, E = np.array(G), np.array(E)
    out = np.abs(G).max(0)
    out[0] = 0.0
    if mode == "balancer":
        a, b = Q[:, 1], Q[:, 1] + Q[:, 2]
        X2 = np.stack([np.sin(a), np.cos(a), np.sin(b), np.cos(b)], 1)
        X3 = np.stack([np.sin(b), np.cos(b)], 1)
        for j, X in ((1, X2), (2, X3)):
            c, *_ = np.linalg.lstsq(X, G[:, j], rcond=None)
            out[j] = float(np.abs(G[:, j] - X @ c).max() + E[:, j].max())
    _RESERVE_CACHE[key] = out
    return out


def drive_caps(m: mujoco.MjModel) -> tuple[np.ndarray, np.ndarray]:
    """구동 토크 한도(장면 값, 정지 부하를 뺀 몫). 평소 서보 = min(R-11 한도, 가감속 최대) - 정지 부하,
    제동(정지 버튼·반사 정지) = min(R-11 한도, 연속 정격) - 정지 부하."""
    res = static_reserve(m)
    servo = 0.95 * np.minimum(R11_TAU, PEAK) - res  # 5%는 토크 추정·한 스텝 늦음 몫
    brake = np.minimum(R11_TAU, RATED) - res
    return servo, brake


# v2.0: 뒷벽은 있을 수도 없을 수도 있다. MONITOR_ARM_NOWALL=1이면 뒷벽과 벽 앞 케이블 막대를 치운 장면으로 판정한다(D03·D07)
NO_WALL = os.environ.get("MONITOR_ARM_NOWALL", "0") == "1"


def scene_xml(monitor_kg: float | None = None, no_wall: bool | None = None) -> str:
    s = SCENE.read_text(encoding="utf-8")
    if monitor_kg is not None and abs(monitor_kg - MONITOR_KG) > 1e-9:
        a = 'size="0.3058 0.02985 0.18215"\n                            mass="5.7"'
        assert s.count(a) == 1
        s = s.replace(a, f'size="0.3058 0.02985 0.18215"\n                            mass="{monitor_kg - 0.3:.3f}"')
    if NO_WALL if no_wall is None else no_wall:
        for a, b in (('<body name="wall" pos="0 0.44 1.0">', '<body name="wall" pos="0 9.0 1.0">'),
                     ('<body name="cable_rod" pos="0.45 0.408 0">', '<body name="cable_rod" pos="0.45 9.0 0">')):
            assert s.count(a) == 1, a
            s = s.replace(a, b)
    return s.replace('file="', f'file="{SCENE.parent}/')


def load_model(monitor_kg: float | None = None, no_wall: bool | None = None) -> mujoco.MjModel:
    """monitor_kg를 주면 모니터 패널 질량을 바꾼 장면(610 x 360 x 30 mm 균일판, 관성도 같이 바뀐다). no_wall은 기본 MONITOR_ARM_NOWALL."""
    return mujoco.MjModel.from_xml_string(scene_xml(monitor_kg, no_wall))


def reset_to_key(m: mujoco.MjModel, d: mujoco.MjData, key: str) -> None:
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    mujoco.mj_forward(m, d)


# ---------------------------------------------------------------- 기하

def geom_extent(m: mujoco.MjModel, d: mujoco.MjData, gid: int, u: np.ndarray) -> float:
    """geom이 방향 u(단위벡터)로 가장 멀리 나간 좌표(u·x 최대값)."""
    p = d.geom_xpos[gid]
    R = d.geom_xmat[gid].reshape(3, 3)
    s = m.geom_size[gid]
    t = m.geom_type[gid]
    base = float(p @ u)
    if t == mujoco.mjtGeom.mjGEOM_BOX:
        return base + float(np.abs(R.T @ u) @ s)
    if t == mujoco.mjtGeom.mjGEOM_CAPSULE:
        return base + abs(float(R[:, 2] @ u)) * s[1] + s[0]
    if t == mujoco.mjtGeom.mjGEOM_CYLINDER:
        c = abs(float(R[:, 2] @ u))
        return base + c * s[1] + s[0] * math.sqrt(max(0.0, 1.0 - c * c))
    if t == mujoco.mjtGeom.mjGEOM_SPHERE:
        return base + s[0]
    if t == mujoco.mjtGeom.mjGEOM_ELLIPSOID:
        return base + float(np.linalg.norm(s * (R.T @ u)))
    raise ValueError(f"지원하지 않는 geom: {m.geom(gid).name}")


def arm_geoms(m: mujoco.MjModel, include_fixed_rotating: bool = False) -> list[int]:
    bodies = {m.body(b).id for b in ARM_BODIES}
    out = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] not in bodies:
            continue
        if not include_fixed_rotating and m.geom(g).name in FIXED_ROTATING_GEOMS:
            continue
        out.append(g)
    return out


def monitor_corners(m: mujoco.MjModel, d: mujoco.MjData) -> np.ndarray:
    gid = m.geom("monitor_panel").id
    pos = d.geom_xpos[gid]
    rot = d.geom_xmat[gid].reshape(3, 3)
    hx, hy, hz = m.geom_size[gid]
    c = np.array([[sx * hx, sy * hy, sz * hz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    return pos + c @ rot.T


def screen_max_speed(m, d) -> float:
    """모니터 모든 점 중 가장 빠른 점의 속도(m/s). 강체라 최대는 패널 꼭짓점 8개 중 하나에서 난다(R-09·R-16 정지 판정)."""
    bid = m.body("monitor_mount").id
    jp = np.zeros((3, m.nv))
    best = 0.0
    for P in monitor_corners(m, d):
        mujoco.mj_jac(m, d, jp, None, P, bid)
        best = max(best, float(np.linalg.norm(jp @ d.qvel)))
    return best


STOP_V = 0.005  # R-09·R-16 정지 판정: 모니터 모든 점 5 mm/s 이하
STOP_HOLD = 0.020  # 그 상태가 20 ms 이어지면 멈춘 것으로 본다(되돌림은 그 뒤에 시작)


def monitor_min_z(m, d) -> float:
    return float(monitor_corners(m, d)[:, 2].min())


def clearances(m: mujoco.MjModel, d: mujoco.MjData) -> dict:
    """책상 여유(R-10), 가상 벽 여유(R-15, 움직이는 링크·모니터), 베이스 회전부 벽 거리."""
    up = np.array([0.0, 0.0, 1.0])
    back = np.array([0.0, 1.0, 0.0])
    moving = arm_geoms(m)
    min_z = min(-geom_extent(m, d, g, -up) for g in moving)
    max_y = -1e9
    max_y_name = ""
    for g in moving:
        y = geom_extent(m, d, g, back)
        if y > max_y:
            max_y, max_y_name = y, m.geom(g).name
    fixed_y = max(geom_extent(m, d, m.geom(n).id, back) for n in FIXED_ROTATING_GEOMS)
    all_y = max(max_y, fixed_y)
    return {
        "protr_mm": (all_y - DESK_BACK_Y) * 1000.0,  # 책상 뒤 끝 밖으로 나간 거리(벽 없을 때, 베이스 포함)
        "desk_mm": (min_z - DESK_Z) * 1000.0,
        "monitor_desk_mm": (monitor_min_z(m, d) - DESK_Z) * 1000.0,
        "wall_mm": (WALL_Y - max_y) * 1000.0,
        "wall_geom": max_y_name,
        "base_wall_mm": (WALL_Y - fixed_y) * 1000.0,
        "max_z": max(geom_extent(m, d, g, up) for g in moving),
    }


def monitor_world_roll_deg(m, d) -> float:
    site_mat = d.site_xmat[m.site("monitor_center").id].reshape(3, 3)
    local_z = site_mat[:, 2]
    deg = abs(math.degrees(math.atan2(float(local_z[0]), float(local_z[2]))))
    return 0.0 if deg < 0.5 else deg


def pose_metrics(m: mujoco.MjModel, d: mujoco.MjData) -> dict:
    """R-01 거리, R-02 화면 중심의 시선선 위 높이 오차, R-03 화면 법선과 얼굴 정면 방향 각도차.

    v2.1(주인 결정): 시선선 = 눈에서 얼굴(머리) 정면 f로 뻗은 선. R-02는 화면 중심이 시선선에서 머리 위아래 방향(머리 +z)으로
    벗어난 거리, R-03은 화면 법선(앞)과 −f 사이 각도. 머리 피치 0이면 v2.0(중심 z = 눈 z, 법선 → 눈)과 같다."""
    eye = d.site_xpos[m.site("eye_center").id].copy()
    center = d.site_xpos[m.site("monitor_center").id].copy()
    roll = monitor_world_roll_deg(m, d)
    dist = float(np.linalg.norm(eye - center))
    Rh = d.xmat[m.body("user_head").id].reshape(3, 3)
    f, up = Rh[:, 1] / np.linalg.norm(Rh[:, 1]), Rh[:, 2] / np.linalg.norm(Rh[:, 2])
    off = float((center - eye) @ up)  # 시선선 위(+)/아래(−)
    sm = d.site_xmat[m.site("monitor_center").id].reshape(3, 3)
    normal = -sm[:, 1]
    ang = math.degrees(math.acos(float(np.clip(normal @ (-f), -1, 1))))
    pitch = math.degrees(math.atan2(f[2], math.hypot(f[0], f[1])))
    tilt = math.degrees(math.atan2(-normal[2], math.hypot(normal[0], normal[1])))  # 화면 법선이 아래를 보는 각(+ = 위로 젖힘, 얼굴 피치와 같은 부호)
    return {
        "dist_m": dist, "target_z": float(eye[2]), "meas_z": float(center[2]), "ref_label": "화면 중심(시선선)",
        "height_err_mm": abs(off) * 1000.0, "angle_deg": ang, "roll_deg": roll, "head_pitch_deg": pitch, "screen_tilt_deg": tilt,
    }


def pose_ok(pm: dict) -> bool:
    return 0.50 <= pm["dist_m"] <= 0.70 and pm["height_err_mm"] <= 15.0 and pm["angle_deg"] <= 10.0


# ---------------------------------------------------------------- ToF

def _cone_dirs(axis: np.ndarray, half: float) -> list[np.ndarray]:
    axis = axis / np.linalg.norm(axis)
    tmp = np.array([1.0, 0, 0]) if abs(axis[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(axis, tmp)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)
    dirs = [axis]
    for ring, n in ((half * 0.5, 6), (half, 12)):
        for k in range(n):
            a = 2 * math.pi * k / n
            v = math.cos(ring) * axis + math.sin(ring) * (math.cos(a) * e1 + math.sin(a) * e2)
            dirs.append(v / np.linalg.norm(v))
    return dirs


def bottom_tof_hits(m: mujoco.MjModel, d: mujoco.MjData, self_bodies: set[int], max_range=1.3) -> list[np.ndarray]:
    """v2.3 VESA 판 아래 ToF(아래를 볼 때만)의 원뿔 광선이 맞힌 점(팔·모니터 자기 몸 무시, 패널에 가리는 광선은 버림)."""
    pan = m.geom("monitor_panel").id
    pp, Rp = d.geom_xpos[pan].copy(), d.geom_xmat[pan].copy()
    gid = np.array([-1], dtype=np.int32)
    hits = []
    for site in BOTTOM_TOFS:
        sid = m.site(site).id
        axis = d.site_xmat[sid].reshape(3, 3)[:, 2].copy()
        if axis[2] > -0.7:
            continue
        p0 = d.site_xpos[sid].copy()
        for v in _cone_dirs(axis, TOF_HALF_FOV):
            if mujoco.mju_rayGeom(pp, Rp, m.geom_size[pan], p0, v, mujoco.mjtGeom.mjGEOM_BOX) >= 0:
                continue  # 모니터 뒤판·아래 끝에 가림
            p, travelled = p0.copy(), 0.0
            for _ in range(4):
                r = mujoco.mj_ray(m, d, p, v, None, 1, m.site_bodyid[sid], gid)
                if r < 0:
                    break
                if m.geom_bodyid[gid[0]] in self_bodies:
                    travelled += r + 1e-4
                    p = p + v * (r + 1e-4)
                    continue
                if travelled + r < max_range:
                    hits.append(p + v * r)
                break
    return hits


def bottom_gap(m: mujoco.MjModel, d: mujoco.MjData, self_bodies: set[int]) -> float:
    """VESA 판 아래 ToF가 본 가장 높은 물체 윗면과 모니터 최저점의 높이 차(m). 본 것이 없으면 inf."""
    hits = bottom_tof_hits(m, d, self_bodies)
    if not hits:
        return math.inf
    return monitor_min_z(m, d) - max(h[2] for h in hits)


def tof_cone(m: mujoco.MjModel, d: mujoco.MjData, site: str, self_bodies: set[int], max_range=1.3) -> float:
    """시야 27도 원뿔을 광선 19개로 샘플해 가장 가까운 거리. 팔 자기 몸은 무시(알려진 기하로 마스크한다고 가정)."""
    sid = m.site(site).id
    p0 = d.site_xpos[sid].copy()
    axis = d.site_xmat[sid].reshape(3, 3)[:, 2].copy()
    best = math.inf
    gid = np.array([-1], dtype=np.int32)
    for v in _cone_dirs(axis, TOF_HALF_FOV):
        p = p0.copy()
        travelled = 0.0
        for _ in range(4):
            r = mujoco.mj_ray(m, d, p, v, None, 1, m.site_bodyid[sid], gid)
            if r < 0:
                break
            if m.geom_bodyid[gid[0]] in self_bodies:
                travelled += r + 1e-4
                p = p + v * (r + 1e-4)
                continue
            dist = travelled + r
            if dist < max_range:
                best = min(best, dist)
            break
    return best


SELF_LINK = ("upper_link", "j3_housing", "cush_elbow", "forearm_link", "j4_housing")
SELF_HEAD = ("j5_housing", "wrist_block", "cush_wrist")


def self_pairs(m: mujoco.MjModel) -> list[tuple[int, int]]:
    """자기 여유를 재는 짝(v2.0): ① 팔(아래 링크·팔꿈치·위 링크·J4) ↔ 모니터·웹캠, ② 아래 링크·팔꿈치 ↔ 손목(J5·손목 블록),
    ③ J5 하우징 ↔ 모니터 쪽(VESA 판·패널·웹캠, 손목 블록에 붙은 J6 모듈은 뺌)."""
    link = [m.geom(n).id for n in SELF_LINK]
    head = [m.geom(n).id for n in SELF_HEAD]
    mon_bodies = {m.body("monitor_mount").id, m.body("webcam_unit").id}
    mon = [g for g in range(m.ngeom) if m.geom_bodyid[g] in mon_bodies]
    return ([(a, b) for a in link for b in mon] + [(a, b) for a in link for b in head if m.geom(a).name not in ("j4_housing", "forearm_link")]
            + [(a, b) for a in head if m.geom(a).name == "j5_housing" for b in mon if m.geom(b).name != "j6_housing"])  # J6 모듈은 손목 블록에 붙은 구조


def self_clearance(m: mujoco.MjModel, d: mujoco.MjData, detail: bool = False):
    """팔 자기 여유(m): self_pairs 짝의 최소 거리. detail=True면 (거리, 짝 이름)."""
    ft = np.zeros(6)
    best, nm = 1e9, ""
    for a, b in self_pairs(m):
        r = mujoco.mj_geomDistance(m, d, a, b, 0.3, ft)
        if r < best:
            best, nm = r, f"{m.geom(a).name}–{m.geom(b).name}"
    return (best, nm) if detail else best


def arm_body_ids(m) -> set[int]:
    return {m.body(b).id for b in ARM_BODIES}


# ---------------------------------------------------------------- 역기구학

def site_pose(m, d, site="monitor_center"):
    sid = m.site(site).id
    return d.site_xpos[sid].copy(), d.site_xmat[sid].reshape(3, 3).copy()


def rot_err(R_t: np.ndarray, R: np.ndarray) -> np.ndarray:
    Re = R_t @ R.T
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, Re.flatten())
    v = np.zeros(3)
    mujoco.mju_quat2Vel(v, q, 1.0)
    return v


def ik(m: mujoco.MjModel, d: mujoco.MjData, q0: np.ndarray, p_t: np.ndarray, R_t: np.ndarray,
       site="monitor_center", iters=200, tol=1e-6) -> tuple[np.ndarray, float]:
    """감쇠 최소자승 6축 역기구학. d는 계산용(물리 진행 안 함). 반환: q, 오차 노름."""
    sid = m.site(site).id
    q = q6(q0).copy()
    lo, hi = act_range(m)[:, 0], act_range(m)[:, 1]
    jp = np.zeros((3, m.nv))
    jr = np.zeros((3, m.nv))
    err = 1.0
    for _ in range(iters):
        d.qpos[:] = q7(q)
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        p = d.site_xpos[sid]
        R = d.site_xmat[sid].reshape(3, 3)
        e = np.concatenate([p_t - p, 0.5 * rot_err(R_t, R)])
        err = float(np.linalg.norm(e))
        if err < tol:
            break
        mujoco.mj_jacSite(m, d, jp, jr, sid)
        J = np.vstack([jp, 0.5 * jr]) @ JC  # 종속 관절을 묶은 6x6
        lam = 1e-3
        dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), e)
        n = np.linalg.norm(dq)
        if n > 0.2:
            dq *= 0.2 / n
        q = np.clip(q + dq, lo + 1e-4, hi - 1e-4)
    return q, err


def fk(m, d, q):
    d.qpos[:] = q7(q)
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)


def slerp_R(R0: np.ndarray, R1: np.ndarray, s: float) -> np.ndarray:
    q0 = np.zeros(4)
    q1 = np.zeros(4)
    mujoco.mju_mat2Quat(q0, R0.flatten())
    mujoco.mju_mat2Quat(q1, R1.flatten())
    if q0 @ q1 < 0:
        q1 = -q1
    ang = math.acos(min(1.0, float(q0 @ q1)))
    if ang < 1e-9:
        q = q0
    else:
        q = (math.sin((1 - s) * ang) * q0 + math.sin(s * ang) * q1) / math.sin(ang)
    out = np.zeros(9)
    mujoco.mju_quat2Mat(out, q / np.linalg.norm(q))
    return out.reshape(3, 3)


def roll_about_normal(R: np.ndarray, angle: float) -> np.ndarray:
    """화면 법선(로컬 Y) 둘레로 angle만큼 돌린 자세."""
    c, s = math.cos(angle), math.sin(angle)
    Ry = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return R @ Ry


def cartesian_path(m, d, q_start, p0, R0, p1, R1, n=240):
    """화면 중심 직선 + 자세 slerp 경로를 n등분해 역기구학으로 푼 관절 경로."""
    qs = [q6(q_start).copy()]
    q = q6(q_start).copy()
    worst = 0.0
    for i in range(1, n + 1):
        s = i / n
        p = (1 - s) * p0 + s * p1
        R = slerp_R(R0, R1, s)
        q, e = ik(m, d, q, p, R)
        worst = max(worst, e)
        qs.append(q.copy())
    return np.array(qs), worst


# v1.4 무게별 J3(들어올림) 각속도 상한 rad/s. 무거운 모니터에서 비상 정지 제동 토크 + 스프링 오차 몫이
# J3 연속 정격 52 N·m 안에 들도록(D07 4-1절). 제어기는 설치 때 맞춘 스프링 설정값으로 모니터 무게를 안다. 6 kg 이하는 제한 없음
J3_CAP_KG = [(6.0, W_ANG * 0.96), (10.0, W_ANG * 0.96)]  # v1.5: J3 eRob110 I(연속 87 N·m)라 2~10 kg 모두 제한 없음(v1.4 eRob90 때 7 kg 0.22·8 kg 0.20·10 kg 0.17)


# v1.6 무게별 J1 각속도 상한 rad/s. 쓰지 않는다(전 구간 0.48). J1을 eRob110I(감속기 호칭 25, 비틀림 강성 2배)로 올려
# 10 kg 쿠션 충돌 반사 정지가 100 ms 안에 들었다. J1을 늦추면 세로 피벗 상승이 8초를 넘는다(10 kg 8.20 s, D07 v1.6 ⑯)
J1_CAP_KG = [(6.0, W_ANG * 0.96), (10.0, W_ANG * 0.96)]


def j1_cap(kg: float) -> float:
    xs, ys = zip(*J1_CAP_KG)
    return float(np.interp(kg, xs, ys))


def j3_cap(kg: float) -> float:
    xs, ys = zip(*J3_CAP_KG)
    return float(np.interp(kg, xs, ys)) if kg > xs[0] else W_ANG * 0.96


# v2.1(주인 결정: R-05 5 s 유지, 속도·가속을 모듈 정격 안에서 올림): 가감속 시간·직선 여유를 상수로 뺐다.
# 이전(v2.0) 0.25 s · 85 %. eRob 1:100 출력 정격 속도 30 rpm(3.1 rad/s)·가감속 토크(eRob110I 204 · eRob80I 70 N·m)는 R-11(0.5 rad/s)보다 훨씬 크다.
T_ACC = 0.25  # 기본(피벗·하강·저장 위치 등): v2.0 그대로
V_MARGIN = 0.85
W_MARGIN = 0.92  # v2.3: VESA가 아래쪽인 모니터는 피벗 때 무게중심이 축에서 85 mm 떨어져 10 kg에서 관절이 0.51 rad/s로 넘쳐 96 → 92 %
# 자세 바꿈 이동(서기 ↔ 앉기 ↔ 기대 눕기, R-05 대상, 관절 공간 직선)만 가감속 0.25 → 0.15 s로 줄인다.
# 화면 직선 계획 속도는 R-11의 82 %: 관절 직선은 화면 속도가 고르지 않아 10 kg에서 서보가 7 %쯤 넘친다(85 %면 151 mm/s, 82 %면 148 mm/s).
# 피벗은 기본(0.25 s · 85 %) 그대로: 빠르게 하면 회전 중 화면 151~160 mm/s(R-11 150)가 된다(D03 ⑨).
FAST_MOVE = dict(t_acc=float(os.environ.get("MONITOR_ARM_TACC", "0.15")), v=V_LIN * float(os.environ.get("MONITOR_ARM_VMARGIN", "0.80")))
# v2.3: 피벗(상승·회전·하강)과 책상 쪽 하강은 느린 계획. VESA가 아래쪽인 모니터는 세로일 때 무게중심이 J6 축에서 옆으로 85 mm라
# 손목 J4·J5가 R-11 20 N·m 가까이 정지 부하를 들고 있어 정지 버튼 제동 몫이 작다(10 kg 피벗 하강 133 ms). R-06(8 s)은 여유가 크다
PIVOT_MOVE = dict(v=V_LIN * 0.60, w=W_ANG * 0.70, vd=V_DESC * 0.50)


def time_parameterize(m, d, Q: np.ndarray, slow_z=SAFE_LOW_Z + 0.006, band=0.030, t_acc=None,
                      v=None, w=None, vd=V_DESC * 0.90, kg: float | None = None, slow=None):
    """관절 경로 Q(n×6)에 시간을 붙인다. 화면 직선·각속도, 관절 각속도, 0.90 m 아래 하강 속도 상한 + 가감속.

    여유: 직선 속도 85%(서보 추종 넘침 약 11% 몫), 각속도 96%, 하강 90%. 0.90 m 위 30 mm 구간에서
    하강 속도 상한을 직선 상한 → 0.08 m/s로 줄여 경계에서 속도가 계단처럼 꺾이지 않게 한다
    (감속 중 서보가 기준보다 1~2 mm 앞서므로 0.906 m에서 다 줄인다). 가감속 0.25 s는
    D03 수치 근거의 가정(직선 약 0.5 m/s², 각 2 rad/s²)과 같은 크기다.
    """
    t_acc = T_ACC if t_acc is None else t_acc
    v = V_LIN * V_MARGIN if v is None else v
    w = W_ANG * W_MARGIN if w is None else w
    n = len(Q)
    P, Rs, Z = [], [], []
    for q in Q:
        fk(m, d, q)
        p, R = site_pose(m, d)
        P.append(p)
        Rs.append(R)
        Z.append(monitor_min_z(m, d))
    e = np.zeros(n)
    for i in range(1, n):
        dp = np.linalg.norm(P[i] - P[i - 1])
        dth = np.linalg.norm(rot_err(Rs[i], Rs[i - 1]))
        dq = np.max(np.abs(Q[i] - Q[i - 1]))
        kk = MONITOR_KG if kg is None else kg
        cand = [dp / v, dth / w, dq / w, abs(Q[i][2] - Q[i - 1][2]) / min(w, j3_cap(kk)), abs(Q[i][0] - Q[i - 1][0]) / min(w, j1_cap(kk))]
        if Z[i] < Z[i - 1]:
            zm = 0.5 * (Z[i] + Z[i - 1])
            k = min(1.0, max(0.0, (zm - slow_z) / band))
            cand.append((Z[i - 1] - Z[i]) / (vd + k * (v - vd)))
        if slow is not None and slow[i]:  # v2.2: 베이스 카메라가 모니터 아래를 못 보는 점은 화면 직선·하강 모두 하강 상한(0.08 m/s × 90 %)으로
            cand += [dp / vd]
        e[i] = max(cand)
    a = 1.0 / t_acc
    u = np.ones(n)
    u[0] = 0.0
    for i in range(1, n):
        u[i] = min(1.0, math.sqrt(u[i - 1] ** 2 + 2 * a * e[i]))
    u[-1] = 0.0
    for i in range(n - 2, -1, -1):
        u[i] = min(u[i], math.sqrt(u[i + 1] ** 2 + 2 * a * e[i + 1]))
    T = np.zeros(n)
    for i in range(1, n):
        um = max(0.5 * (u[i] + u[i - 1]), 1e-3)
        T[i] = T[i - 1] + (e[i] / um if e[i] > 0 else 0.0)
    return T, np.array(P), np.array(Z)


# ---------------------------------------------------------------- 카메라

CAM_RES = {"webcam": (1280, 720), "clamp_cam": (1280, 720), "clamp_cam2": (1280, 720)}


def project(m, d, cam: str, P: np.ndarray, res=None):
    """월드 점 P를 카메라 영상 좌표(px)로. 뒤에 있으면 None."""
    W, H = res or CAM_RES[cam]
    cid = m.camera(cam).id
    c = d.cam_xpos[cid]
    R = d.cam_xmat[cid].reshape(3, 3)
    v = R.T @ (P - c)
    if v[2] >= -1e-6:
        return None
    f = (H / 2) / math.tan(math.radians(m.cam_fovy[cid]) / 2)
    return np.array([W / 2 + f * v[0] / -v[2], H / 2 - f * v[1] / -v[2]])


def in_frame(px, res=(1280, 720)) -> bool:
    return px is not None and 0 <= px[0] < res[0] and 0 <= px[1] < res[1]


def line_of_sight(m, d, cam: str, P: np.ndarray, target_bodies: set[int], tol=0.03) -> bool:
    """카메라에서 P까지 광선이 다른 물체에 먼저 막히지 않는지."""
    cid = m.camera(cam).id
    c = d.cam_xpos[cid].copy()
    v = P - c
    L = float(np.linalg.norm(v))
    v /= L
    gid = np.array([-1], dtype=np.int32)
    # 렌즈 면에서 10 mm 앞에서 광선을 시작한다(렌즈·패널 자기 geom을 맞히지 않게)
    c = c + v * 0.010
    L -= 0.010
    r = mujoco.mj_ray(m, d, c, v, None, 1, m.cam_bodyid[cid], gid)
    if r < 0 or r >= L - 0.002:
        return True
    return m.geom_bodyid[gid[0]] in target_bodies and r >= L - tol


def monitor_bottom_points(m, d, n=5) -> np.ndarray:
    """지금 자세에서 아래로 향한 긴(가로형)·짧은(세로형) 변의 앞면 쪽 점 n개."""
    gid = m.geom("monitor_panel").id
    pos = d.geom_xpos[gid]
    R = d.geom_xmat[gid].reshape(3, 3)
    hx, hy, hz = m.geom_size[gid]
    # 로컬 X·Z 중 월드 아래(-Z)에 더 가까운 축의 끝 변
    if abs(R[2, 0]) > abs(R[2, 2]):
        sgn = -np.sign(R[2, 0])
        pts = [[sgn * hx, -hy, t] for t in np.linspace(-hz * 0.9, hz * 0.9, n)]
    else:
        sgn = -np.sign(R[2, 2])
        pts = [[t, -hy, sgn * hz] for t in np.linspace(-hx * 0.9, hx * 0.9, n)]
    pts = np.array(pts)
    # 표면에서 3 mm 바깥
    out = pts.copy()
    out[:, 1] -= 0.003
    return pos + out @ R.T


VIS_TARGETS = (
    ("eye_left_site", "user_head"), ("eye_right_site", "user_head"), ("neck_front", "user_head"), ("neck_right", "user_head"),
    ("ear_right", "user_head"), ("shoulder_right", "user_torso"),
)


def clamp_visibility(m, d, cam="clamp_cam") -> dict:
    """R-17: 베이스 카메라 화면 안에 있고 다른 물체에 안 가리는지. 사이트별 True/False와 모니터 하단 보이는 점 수."""
    out = {}
    for site, body in VIS_TARGETS:
        P = d.site_xpos[m.site(site).id].copy()
        out[site] = in_frame(project(m, d, cam, P)) and line_of_sight(m, d, cam, P, {m.body(body).id})
    mon = {m.body("monitor_mount").id}
    pts = monitor_bottom_points(m, d)
    out["bottom"] = sum(in_frame(project(m, d, cam, P)) and line_of_sight(m, d, cam, P, mon) for P in pts)
    out["bottom_n"] = len(pts)
    out["neck"] = out["neck_front"] or out["neck_right"]  # 목 앞면이나 오른쪽 옆면 중 하나
    # 모니터 아래 책상 영역: 하단 5점 바로 아래 책상면(또는 물품 윗면) + 30 mm 점이 보이는지
    under = {m.body(n).id for n in ("desk", "item_laptop", "item_mug", "item_speaker")}
    below = 0
    gid = np.array([-1], dtype=np.int32)
    for P in pts:
        top = np.array([P[0], P[1], monitor_min_z(m, d) - 0.002])  # 모니터 바로 밑에서 아래로
        r = mujoco.mj_ray(m, d, top, np.array([0, 0, -1.0]), None, 1, -1, gid)  # 그 자리 책상·물품 윗면
        # 그 자리 책상·물품 윗면에서 30 mm 위 점: 30 mm보다 높은 물건이 거기 있으면 보인다(낮은 건 R-10 여유·하단 ToF 몫)
        Q = top + np.array([0, 0, -r + 0.030]) if r >= 0 else np.array([P[0], P[1], DESK_Z + 0.030])
        below += in_frame(project(m, d, cam, Q)) and line_of_sight(m, d, cam, Q, under)
    out["below"] = below
    # R-17(v0.8): 베이스 카메라는 모니터 하단과 그 아래 책상·물품을 본다. 눈·목은 참고
    out["ok"] = out["bottom"] >= 3 and out["below"] >= 3
    out["eyes_ok"] = out["eye_left_site"] and out["eye_right_site"]
    return out
