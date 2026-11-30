"""장면 v4 공용 함수: 기하 여유, ToF 원뿔, 화면 자세 지표, 6축 역기구학, 궤적 시간 배분.

check_scene.py, sim_safety.py, check_cameras.py, render_scene.py가 같이 쓴다.
"""
from __future__ import annotations

from pathlib import Path
import math

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
SCENE = ROOT / "scenes" / "monitor_arm.xml"

DESK_Z = 0.72
WALL_Y = 0.43  # 실제 벽 앞면. 설치 때 입력한 가상 벽도 같은 값으로 둔다(R-15)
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
ARM_BODIES = (
    "j1_link", "j2_link", "j3_lift", "head_post", "j4_swivel", "j5_tilt", "monitor_mount", "webcam_unit",
)
# 제자리에서만 도는 베이스 쪽 부품. 경로 점이 아니라 R-15 경로 판정에서 빼고 따로 적는다
FIXED_ROTATING_GEOMS = ("j1_hub",)
BOTTOM_TOFS = ("tof_bottom_l", "tof_bottom_r", "tof_bottom_portrait")
REAR_TOFS = ("tof_head_rear", "tof_monitor_rear")
JOINT_NAMES = ("j1_base_yaw", "j2_elbow_yaw", "j3_lift_pitch", "j4_swivel_yaw", "j5_tilt_pitch", "j6_pivot_roll")
# 관절 모터 (v1.6, D06 1-3절, ZeroErr 파라미터표·Rozum 데이터시트): J1 eRob110I V6 1:100, J2 Rozum RDrive 60,
# J3 eRob110I V6 1:100, J4·J5 eRob80I V6 1:100, J6 eRob70I V5 1:100 (eRob는 모두 브레이크 포함 구성)
RATED = np.array([87.0, 39.0, 87.0, 31.0, 31.0, 10.0])  # 연속 정격
PEAK = np.array([204.0, 54.0, 204.0, 70.0, 70.0, 36.0])  # 가감속(시작·정지) 최대
MOMENTARY = np.array([369.0, 54.0, 369.0, 143.0, 143.0, 70.0])  # 순간 최대
# D03 R-11 관절 토크 한도: 베이스·팔꿈치 45, 어깨(J3 들어올림) 60, 손목 3축(J4~J6) 20 N·m
R11_TAU = np.array([45.0, 45.0, 60.0, 20.0, 20.0, 20.0])
R11_FORCE = 80.0  # D03 R-11 말단 접촉력 N
# 기준(6 kg) 남는 정지 부하. 하중별 값은 static_reserve(m)으로 계산한다(J3 스프링 1 kg 오차, J5 틸트 중력 최대, J6)
STATIC_RESERVE = np.array([0.0, 0.0, 5.6, 0.0, 8.1, 0.2])
TORQUE_LIMITS = MOMENTARY - STATIC_RESERVE  # 참고(순간 최대 - 정지 부하)

# 데스커형: 평행사변형 끝판 관절(j3b_follow)은 J3의 -1배로 묶인 종속 관절이다.
# qpos는 7칸, 구동 관절은 6칸. 아래 함수로 서로 바꾼다.
ACT_DOF = np.array([0, 1, 2, 4, 5, 6])
FOLLOW_DOF, LIFT_DOF = 3, 2
JC = np.zeros((7, 6))  # dq7 = JC @ dq6
for _k, _i in enumerate(ACT_DOF):
    JC[_i, _k] = 1.0
JC[FOLLOW_DOF, 2] = -1.0


def q7(q):
    q = np.asarray(q, float)
    if q.shape[0] == 7:
        return q
    out = np.zeros(7)
    out[ACT_DOF] = q
    out[FOLLOW_DOF] = -q[2]
    return out


def q6(q):
    q = np.asarray(q, float)
    return q[ACT_DOF] if q.shape[0] == 7 else q


def act_range(m):
    return m.jnt_range[ACT_DOF]


# 윗팔 평행사변형 가스 스프링(기계식, 장력 나사로 2~10 kg 맞춤). 머리가 늘 수직이라 J3 중력 토크는 정확히 K·cos(q3) 꼴이고
# K는 motor_sizing.py가 장면에서 다시 계산한다(v1.6 값은 D06 1-3절). 1 kg마다 5.6 N·m. 장면은 gravcomp(제어기 중력 보상)로 무게를 빼고 돌리므로
# 스프링 오차는 static_reserve(정지 부하)로 더하고, 오차가 동역학에 실제로 들어간 경우는 scripts/spring_check.py로 따로 본다.
SPRING_K = None  # 고정값을 두지 않는다(이전 69.7은 v1.3 값)
SPRING_K_PER_KG = 5.6


MONITOR_KG = 6.0  # 기준 모니터(패널 5.7 + VESA 판 0.3 kg). 지원 범위 2~10 kg

_RESERVE_CACHE: dict = {}


def static_reserve(m: mujoco.MjModel) -> np.ndarray:
    """그 모델(모니터 무게)의 남는 정지 부하 N·m: J3 스프링 조정 오차 1 kg(5.6), J5 틸트 중력(관절 범위 400점 최대), J6 0.2.
    장면은 gravcomp로 무게를 빼므로 실제 모터 토크 = 장면 구동 토크 + 이 값이다."""
    key = round(float(m.body_mass[m.body("monitor_mount").id]), 4)
    if key in _RESERVE_CACHE:
        return _RESERVE_CACHE[key]
    d = mujoco.MjData(m)
    r = act_range(m)
    rng = np.random.default_rng(3)
    j5 = 0.0
    for _ in range(400):
        q = r[:, 0] + (r[:, 1] - r[:, 0]) * rng.random(6)
        d.qpos[:] = q7(q)
        mujoco.mj_forward(m, d)
        j5 = max(j5, abs(float((JC.T @ d.qfrc_bias)[4])))
    out = np.array([0.0, 0.0, SPRING_K_PER_KG * 1.0, 0.0, j5, 0.2])
    _RESERVE_CACHE[key] = out
    return out


def drive_caps(m: mujoco.MjModel) -> tuple[np.ndarray, np.ndarray]:
    """구동 토크 한도(장면 값, 정지 부하를 뺀 몫). 평소 서보 = min(R-11 한도, 가감속 최대) - 정지 부하,
    제동(정지 버튼·반사 정지) = min(R-11 한도, 연속 정격) - 정지 부하."""
    res = static_reserve(m)
    servo = 0.95 * np.minimum(R11_TAU, PEAK) - res  # 5%는 토크 추정·한 스텝 늦음 몫
    brake = np.minimum(R11_TAU, RATED) - res
    return servo, brake


def load_model(monitor_kg: float | None = None) -> mujoco.MjModel:
    """monitor_kg를 주면 모니터 패널 질량을 바꾼 장면(610 x 360 x 30 mm 균일판, 관성도 같이 바뀐다)."""
    if monitor_kg is None or abs(monitor_kg - MONITOR_KG) < 1e-9:
        return mujoco.MjModel.from_xml_path(str(SCENE))
    s = SCENE.read_text(encoding="utf-8")
    a = 'size="0.305 0.015 0.18"\n                            mass="5.7"'
    assert s.count(a) == 1
    s = s.replace(a, f'size="0.305 0.015 0.18"\n                            mass="{monitor_kg - 0.3:.3f}"')
    return mujoco.MjModel.from_xml_string(s.replace('file="', f'file="{SCENE.parent}/'))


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
    return {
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
    """R-01 거리, R-02 기준 높이 오차, R-03 각도차 (check_scene v3과 같은 정의)."""
    eye = d.site_xpos[m.site("eye_center").id].copy()
    center = d.site_xpos[m.site("monitor_center").id].copy()
    roll = monitor_world_roll_deg(m, d)
    portrait = roll > 45.0
    dist = float(np.linalg.norm(eye - center))
    max_z = float(monitor_corners(m, d)[:, 2].max())
    if portrait:
        target_z, meas_z, label = float(eye[2]), max_z - 0.61 / 3.0, "상단1/3"
    else:
        head = d.xmat[m.body("user_head").id].reshape(3, 3)
        gaze = head[:, 1]
        if gaze[2] > 0.05:
            target_z = float(eye[2] + (center[1] - eye[1]) * (gaze[2] / gaze[1]))
        else:
            target_z = float(eye[2])
        meas_z, label = float(d.site_xpos[m.site("monitor_top").id][2]), "상단"
    sm = d.site_xmat[m.site("monitor_center").id].reshape(3, 3)
    normal = -sm[:, 1]
    to_eye = (eye - center) / np.linalg.norm(eye - center)
    ang = math.degrees(math.acos(float(np.clip(normal @ to_eye, -1, 1))))
    return {
        "dist_m": dist, "target_z": target_z, "meas_z": meas_z, "ref_label": label,
        "height_err_mm": abs(meas_z - target_z) * 1000.0, "angle_deg": ang, "roll_deg": roll,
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


SELF_LINK = ("lower_arm", "j2_hub", "cush_j2", "lift_bar_top", "lift_bar_top_a", "lift_bar_top_b", "lift_bar_bottom", "lift_actuator")
SELF_HEAD = ("head_arm", "j5_housing", "j5_hub", "head_hub")


def self_pairs(m: mujoco.MjModel) -> list[tuple[int, int]]:
    """자기 여유를 재는 짝(v1.4): ① 팔 링크 ↔ 모니터·웹캠, ② 팔 링크 ↔ 머리 팔·J5 하우징·틸트 요크,
    ③ 머리 팔·J5 하우징 ↔ 모니터 쪽(J6 하우징·VESA 판·패널·웹캠)."""
    link = [m.geom(n).id for n in SELF_LINK]
    head = [m.geom(n).id for n in SELF_HEAD]
    mon_bodies = {m.body("monitor_mount").id, m.body("webcam_unit").id}
    mon = [g for g in range(m.ngeom) if m.geom_bodyid[g] in mon_bodies]
    return ([(a, b) for a in link for b in mon] + [(a, b) for a in link for b in head]
            + [(a, b) for a in head if m.geom(a).name in ("head_arm", "j5_housing") for b in mon])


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


def time_parameterize(m, d, Q: np.ndarray, slow_z=SAFE_LOW_Z + 0.006, band=0.030, t_acc=0.25,
                      v=V_LIN * 0.85, w=W_ANG * 0.96, vd=V_DESC * 0.90, kg: float | None = None):
    """관절 경로 Q(n×6)에 시간을 붙인다. 화면 직선·각속도, 관절 각속도, 0.90 m 아래 하강 속도 상한 + 가감속.

    여유: 직선 속도 85%(서보 추종 넘침 약 11% 몫), 각속도 96%, 하강 90%. 0.90 m 위 30 mm 구간에서
    하강 속도 상한을 직선 상한 → 0.08 m/s로 줄여 경계에서 속도가 계단처럼 꺾이지 않게 한다
    (감속 중 서보가 기준보다 1~2 mm 앞서므로 0.906 m에서 다 줄인다). 가감속 0.25 s는
    D03 수치 근거의 가정(직선 약 0.5 m/s², 각 2 rad/s²)과 같은 크기다.
    """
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

CAM_RES = {"webcam": (1280, 720), "clamp_cam": (1280, 720)}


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
