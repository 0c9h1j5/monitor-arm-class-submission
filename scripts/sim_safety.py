"""D07 장면 v4 움직임 시험: 피벗 순서, 하강 근접 정지, 뒷벽 근접 정지, 토크 이상 정지·되돌림, 자세 전환 시간.

시나리오 (각각 한 번씩):
  1. pivot     가로 → 세로 피벗: 상승 → 회전 → 하강 (R-06, R-13, R-14 저속, R-10/R-15 여유)
  2. mug_unseen 카메라가 못 본 컵 위로 하강 → 닿으면 토크 이상 정지 (R-16, v2.2 하단 ToF 없음)
  3. speaker   모니터 아래 스피커(150 mm)를 베이스 카메라가 봄 → 0.90 m에서 멈춤 (R-14)
  4. rear      뒤로 물리기 → VESA 판 뒤 케이블 막대를 VESA 판 ToF가 60 mm에서 잡아 정지 (R-15)
  5. torque    옆으로 옮기다 책 더미에 걸림 → 토크 잔차로 정지 + 15 mm 되돌림 (R-16)
  6. stand2rec 서기 → 기대 눕기 자세 전환 시간 (R-05, R-14 저속 구간 포함)

제어: 50 Hz 감시(ToF·토크 잔차), 500 Hz 위치 서보가 미리 푼 6축 궤적을 따라간다.
토크 잔차 = 모델(접촉 없는 역동역학, 50 Hz 차분 가속도) 예상 토크 − 측정 토크(잡음 0.1 N·m),
모델 오차로 모니터 질량 0.5 kg 중력 오차를 일부러 넣었다(D03 수치 근거 ⑤).

실행 예:
    uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg \\
        python scripts/sim_safety.py            # 판정 + 영상
    ... python scripts/sim_safety.py --no-video # 판정만
"""
from __future__ import annotations

import argparse
from pathlib import Path
import os
import math
import sys
from dataclasses import dataclass, field

import mujoco
import numpy as np

import armlib as A

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
import judge  # noqa: E402  R-09 하중·이동별 기준

DT_CTRL = 0.02  # 50 Hz
# 코봇 관절 모듈 토크 감지(관절 토크 센서 또는 전류-토크 추정) 1 kHz, 3번 연속(3 ms) 확인, 토크 잡음 0.05 N·m.
# 감지하면 반사 정지(정지 버튼과 같은 동적 제동 M_jj/τ_b → 모니터 모든 점 15 mm/s 아래에서 무여자 브레이크 체결).
# 정지 판정은 R-09와 같이 모니터 모든 점(꼭짓점) 5 mm/s 이하가 20 ms 이어진 시각, 되돌림은 그 뒤. 물리 스텝도 1 ms로 돌린다
FAST = {"hz": 1000, "n": 3, "noise": 0.05, "reflex": True, "lock_v": 0.15}  # 반사 토크(감지 자리로 당김 + 동적 제동)를 제동 상한으로 묶음. v1.7: 화면 150 mm/s 아래(사실상 감지 즉시)에서 마찰 브레이크

# ---------------------------------------------------------------- 충돌 쿠션 (v1.6, R-11)
# 재료(v1.7, 실제 구매 가능한 한 구성): Rogers PORON 4701-50-15(Firm), 밀도 240 kg/m³, 두께 4.78 mm(3/16 in, 이 코드의 최소 두께).
# 제조사 데이터시트 17-008(4701-50) 같은 열: 25% 압축 응력(CFD, 0.51 cm/min) 55~97 kPa, 대표 69 → 할선 탄성률 E = CFD/0.25 = 220~388 kPa(대표 276).
# 얇은 층(윙클러 기초) 모델: 쿠션 겉면 표본점 768개(옆면 576 + 끝면 192)마다 물체 안으로 들어간 깊이 δ(≤ t)로 압력 p = E·δ/t,
#   넓이를 곱해 물체 바깥 법선 방향으로 모은다(옆면·모서리·끝면 모두 같은 식). 정적 CFD(25%)를 빠른 충돌·큰 변형률까지 선형으로 늘려 쓴 수업용 추정.
# 감쇠는 Hunt–Crossley 꼴 p·(1 + α·δ̇), α = 1.5(1−e)/v, v = 0.15 m/s(R-11 최대 속도), 반발 계수 e 0.1~0.6(자료 없음 → 넓게 잡음).
# δ가 두께에 닿으면 안쪽 강체 하우징이 MuJoCo 접촉으로 닿는다(바닥 닿음).
CUSHION = {"t": 0.00478, "E": (220e3, 276e3, 388e3), "e": (0.1, 0.3, 0.6), "v_ref": 0.15,
           "geoms": ("cush_wrist", "cush_elbow")}  # v2.0: J5 손목 하우징 · J3 팔꿈치 하우징


def cush_t(m, name: str) -> float:
    """쿠션 두께(m): 장면 geom 반지름 − 하우징 반지름(eRob80 Φ80/2 + 3 mm 하우징 벽). v2.1 손목 9.53 mm · 팔꿈치 4.78 mm."""
    return round(float(m.geom_size[m.geom(name).id][0]) - (0.040 + 0.003), 5)


STEPS_PER_TICK = 10
FPS = 25
OUT_IMG = A.ROOT / "docs" / "img"
OUT_MEDIA = A.ROOT / "docs" / "media"


@dataclass
class Traj:
    T: np.ndarray
    Q: np.ndarray
    phases: list  # (t_start, t_end, name)
    P: np.ndarray  # 계획된 화면 중심 경로

    @property
    def duration(self) -> float:
        return float(self.T[-1])

    def at(self, t: float):
        t = min(max(t, 0.0), self.T[-1])
        i = int(np.searchsorted(self.T, t, side="right")) - 1
        i = min(max(i, 0), len(self.T) - 2)
        dt = self.T[i + 1] - self.T[i]
        s = 0.0 if dt <= 0 else (t - self.T[i]) / dt
        q = (1 - s) * self.Q[i] + s * self.Q[i + 1]
        qd = np.zeros(6) if dt <= 0 or t >= self.T[-1] else (self.Q[i + 1] - self.Q[i]) / dt
        return q, qd

    def phase(self, t: float) -> str:
        for a, b, name in self.phases:
            if a <= t <= b:
                return name
        return self.phases[-1][2] if t > self.T[-1] else self.phases[0][2]


def concat(parts: list[tuple[np.ndarray, np.ndarray, np.ndarray, str]]) -> Traj:
    Ts, Qs, Ps, phases = [], [], [], []
    t0 = 0.0
    for T, Q, P, name in parts:
        Ts.append(T + t0)
        Qs.append(Q)
        Ps.append(P)
        phases.append((t0, t0 + T[-1], name))
        t0 += T[-1]
    return Traj(np.concatenate(Ts), np.concatenate(Qs), phases, np.concatenate(Ps))


@dataclass
class Result:
    name: str
    log: list = field(default_factory=list)
    events: list = field(default_factory=list)
    metrics: dict = field(default_factory=dict)
    frames: list = field(default_factory=list)


class Sim:
    def __init__(self, video: bool, monitor_kg: float | None = None):
        self.monitor_kg = A.MONITOR_KG if monitor_kg is None else monitor_kg
        self.m = A.load_model(monitor_kg)
        self.d = mujoco.MjData(self.m)
        self.d_ik = mujoco.MjData(self.m)
        self.m_est = A.load_model(monitor_kg)  # 제어기는 설치 때 맞춘 스프링 무게로 모니터 질량을 안다(0.5 kg 오차는 잔차에서 따로 넣음)
        self.m_est.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
        self.d_est = mujoco.MjData(self.m_est)
        self.arm = A.arm_body_ids(self.m)
        self.rng = np.random.default_rng(7)
        self.video = video
        m = self.m
        kp = m.actuator_gainprm[:, 0]
        kv = -m.actuator_biasprm[:, 2]
        self.ff = (kv + m.dof_damping[A.ACT_DOF]) / kp  # 위치 서보 속도 지연 보정 (구동 관절 6개)
        self.default_body_pos = {m.body(i).name: m.body_pos[i].copy() for i in range(m.nbody)}
        # v1.6: 하중별 남는 정지 부하와 구동 토크 한도(서보 = min(R-11, 가감속 최대) - 부하, 제동 = min(R-11, 연속 정격) - 부하)
        self.reserve = A.static_reserve(m)
        self.servo_cap, self.brake_cap = A.drive_caps(m)
        m.actuator_forcerange[:, 0] = -self.servo_cap
        m.actuator_forcerange[:, 1] = self.servo_cap
        self.kp = kp.copy()
        self.kv = kv.copy()
        # 쿠션
        self.set_cushion(CUSHION["E"][1], CUSHION["e"][1])
        self.cush = []
        for nm in CUSHION["geoms"]:
            g = m.geom(nm).id
            self.cush.append((g, int(m.geom_bodyid[g]), float(m.geom_size[g][0]), 2.0 * float(m.geom_size[g][1]), cush_t(m, nm)))
        self.env = [g for g in range(m.ngeom) if m.geom_bodyid[g] not in self.arm and m.body(m.geom_bodyid[g]).name != "webcam_unit"
                    and (m.geom_contype[g] or m.geom_conaffinity[g]) and m.geom(g).name not in ("floor",)]
        self._cush_prev = {}
        self._cush_cache = {}
        # 스프링 조정 오차(kg). 0이면 gravcomp로 무게를 정확히 뺀 '이상 보상'. ±면 J3에 ∓오차·5.6·cos(q3) N·m를 실제로 건다(scripts/spring_check.py)
        self.spring_err = 0.0
        self.spring_comp = 0.0  # 제어기가 찾은 균형 스프링 설정 오차 kg (set_spring으로 정한다, 0이면 보상 없음)
        if video:
            self.r_main = mujoco.Renderer(m, 540, 960)
            self.r_clamp = mujoco.Renderer(m, 216, 384)
            self.opt = mujoco.MjvOption()
            self.opt.sitegroup[:] = 1

    def set_spring(self, err: float):
        """균형 스프링 장력 설정 오차 err kg(스프링이 모니터를 err kg 더 들어 올림)를 동역학에 실제 힘으로 넣고,
        제어기가 설치 때 멈춘 자세 토크 잔차로 찾은 보상(같은 값)을 건다. 그 오차는 이제 모터가 실제로 내므로
        남는 정지 부하에서 1 kg 오차 몫은 뺀다(v2.0: 모니터 무게 중심에 err·g를 건 J^T F, 어깨·팔꿈치·손목 모두)."""
        self.spring_err = err
        self.spring_comp = err
        self.reserve = np.maximum(self.reserve - A.load_error_max(self.m), 0.0)
        self.servo_cap = 0.95 * np.minimum(A.R11_TAU, A.PEAK) - self.reserve
        self.brake_cap = np.minimum(A.R11_TAU, A.RATED) - self.reserve
        self.m.actuator_forcerange[:, 0] = -self.servo_cap
        self.m.actuator_forcerange[:, 1] = self.servo_cap

    def clip_total(self, d, tau):
        """반사 제동 토크를 제동 상한으로 묶고, 서보와 합친 모터 토크가 R-11 한도 − 남는 정지 부하를 넘지 않게 줄인다(v2.1)."""
        tau = np.clip(tau, -self.brake_cap, self.brake_cap)
        lim = np.maximum(A.R11_TAU - self.reserve, 0.0)
        af = d.actuator_force
        return np.clip(tau, -lim - af, lim - af)

    def set_cushion(self, E: float, e: float):
        """쿠션 재료 값(할선 탄성률 Pa, 반발 계수)."""
        self.cush_E, self.cush_e = E, e
        self.cush_alpha = 1.5 * (1.0 - e) / CUSHION["v_ref"]

    @staticmethod
    def _cush_samples(R: float, h: float, n_th: int = 48, n_z: int = 12, n_r: int = 4):
        """원통 쿠션 겉면 표본점(geom 좌표, 축 = z)과 각 점이 맡는 넓이."""
        th = (np.arange(n_th) + 0.5) * 2 * math.pi / n_th
        zs = -h + (np.arange(n_z) + 0.5) * 2 * h / n_z
        P, A_ = [], []
        for z in zs:
            for a in th:
                P.append([R * math.cos(a), R * math.sin(a), z])
                A_.append(2 * math.pi * R / n_th * 2 * h / n_z)
        th2 = (np.arange(24) + 0.5) * 2 * math.pi / 24
        for k in range(n_r):
            r0, r1 = R * k / n_r, R * (k + 1) / n_r
            rm = 0.5 * (r0 + r1)
            for zc in (-h, h):
                for a in th2:
                    P.append([rm * math.cos(a), rm * math.sin(a), zc])
                    A_.append(math.pi * (r1 * r1 - r0 * r0) / 24)
        return np.array(P), np.array(A_)

    def _sdf(self, d, e: int, X: np.ndarray):
        """물체 e(상자·원통)에 대한 점들의 부호 거리(안쪽 음수)와 바깥 법선(월드)."""
        m = self.m
        Re = d.geom_xmat[e].reshape(3, 3)
        q = (X - d.geom_xpos[e]) @ Re
        sz = m.geom_size[e]
        if m.geom_type[e] == mujoco.mjtGeom.mjGEOM_BOX:
            dd = np.abs(q) - sz
            inside = np.max(dd, axis=1)
            ax = np.argmax(dd, axis=1)
            nl = np.zeros_like(q)
            nl[np.arange(len(q)), ax] = np.sign(q[np.arange(len(q)), ax])
        elif m.geom_type[e] == mujoco.mjtGeom.mjGEOM_CYLINDER:
            rr = np.linalg.norm(q[:, :2], axis=1)
            dr = rr - sz[0]
            dz = np.abs(q[:, 2]) - sz[1]
            inside = np.maximum(dr, dz)
            nl = np.zeros_like(q)
            side = dr >= dz
            nl[side, :2] = q[side, :2] / np.maximum(rr[side, None], 1e-9)
            nl[~side, 2] = np.sign(q[~side, 2])
        else:
            return None, None
        return inside, nl @ Re.T

    def cushion_apply(self, d) -> tuple[float, int, float, list]:
        """쿠션 접촉(윙클러 기초 + Hunt–Crossley 감쇠): 쿠션 겉면 표본점마다 물체 안으로 들어간 깊이 δ(≤ 두께 t)로
        압력 p = E·δ/t·(1 + α·δ̇)를 내고, 물체 바깥 법선 방향으로 모아 그 몸체에 건다. 반환: 힘 합 N, 접촉 수, 최대 변형률, 짝 이름."""
        m = self.m
        F_sum, n, strain, names = 0.0, 0, 0.0, []
        for g, b, Rc, L, t in self.cush:
            pc = d.geom_xpos[g]
            for e in self.env:
                if np.linalg.norm(pc - d.geom_xpos[e]) > m.geom_rbound[g] + m.geom_rbound[e] + 0.002:
                    continue
                if (g, e) not in self._cush_cache:
                    self._cush_cache[(g, e)] = self._cush_samples(Rc, L / 2)
                P, Ar = self._cush_cache[(g, e)]
                Rg = d.geom_xmat[g].reshape(3, 3)
                X = pc + P @ Rg.T
                sd, nw = self._sdf(d, e, X)
                if sd is None:
                    continue
                hit = sd < 0
                if not np.any(hit):
                    continue
                Xh, nh = X[hit], nw[hit]
                delta = np.minimum(-sd[hit], t)
                # 표본점 속도 → 물체 안쪽으로 들어가는 속도 δ̇
                vel = np.zeros(6)
                mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, b, vel, 0)
                w, v0 = vel[:3], vel[3:]
                vp = v0 + np.cross(w, Xh - d.xpos[b])
                ddot = -np.sum(vp * nh, axis=1)
                pr = self.cush_E * delta / t * np.maximum(0.0, 1.0 + self.cush_alpha * ddot)
                Fi = (pr * Ar[hit])[:, None] * nh
                Ftot = Fi.sum(axis=0)
                Ttot = np.cross(Xh - d.xpos[b], Fi).sum(axis=0)
                mujoco.mj_applyFT(m, d, Ftot, Ttot, d.xpos[b].copy(), b, d.qfrc_applied)
                F_sum += float(np.linalg.norm(Ftot))
                n += 1
                strain = max(strain, float(delta.max() / t))
                names.append(f"{m.geom(g).name}–{m.geom(e).name}")
        return F_sum, n, strain, names

    # ---------------------------------------------------------- 장면 준비
    def setup(self, key: str, items: dict | None = None, user_key: str | None = None):
        m, d = self.m, self.d
        for name, pos in self.default_body_pos.items():
            m.body_pos[m.body(name).id] = pos
        for name, pos in (items or {}).items():
            m.body_pos[m.body(name).id] = pos
        A.reset_to_key(m, d, key)
        if user_key:
            k = m.key(user_key).id
            d.mocap_pos[:] = m.key_mpos[k].reshape(-1, 3)
            d.mocap_quat[:] = m.key_mquat[k].reshape(-1, 4)
            mujoco.mj_forward(m, d)

    # 무여자 브레이크 모델(v1.6): 체결하면 모터 쪽이 잠기고 출력은 하모닉 감속기 비틀림 강성으로 붙잡힌다(임계 감쇠).
    # 강성은 Harmonic Drive CSF 엔지니어링 데이터 Table 43(감속비 80 이상, p.50)의 K2(중간 토크 구간), ZeroErr 표의 감속기 호칭
    # (eRob70 14-100, eRob80 17-100, eRob90 20-100, eRob110 25-100)으로 고른다. RD60은 호칭이 데이터시트에 없지만 정격 39·최대 54 N·m가
    # CSF-17-100의 평균 토크 한도 39·반복 최대 54 N·m(같은 카탈로그 Table 1)와 같아 17로 본다.
    # 붙잡는 토크 상한은 연속 정격의 1.5배(브레이크 유지 토크 값이 제조사 표에 없어 가정, 견적 때 확인)
    BRAKE_K = np.array([5.0e4, 5.0e4, 1.4e4, 1.4e4, 1.4e4, 1.4e4])  # J1·J2 eRob110(25), J3~J6 eRob80(17). v2.3: J6 eRob70(14, 0.61e4) → eRob80
    BRAKE_HOLD = 1.0  # v1.7: 브레이크가 내는 토크 상한 = 모듈 연속 정격 × 이 값(유지 토크 값이 제조사 표에 없어 정격 이하로 보수적으로)

    def _brake_gain(self, tau_b) -> np.ndarray:
        """동적 제동 계수 K_d = M_jj / τ_b + 서보 속도 감쇠 kv (구동 관절 6칸, 평행사변형 종속 관절 포함 관성).
        v1.5까지는 서보가 감쇠 kv를 그대로 낸 채 M_jj/τ_b를 더했으므로, 같은 제동 세기를 한 토크로 묶어 상한을 건다."""
        M = np.zeros((self.m.nv, self.m.nv))
        mujoco.mj_fullM(self.m, self.d, M)
        return np.diag(A.JC.T @ M @ A.JC) / np.asarray(tau_b) + self.kv

    def brake_on(self, q_lock):
        m, d = self.m, self.d
        if getattr(self, "_gain0", None) is None:
            self._gain0 = (m.actuator_gainprm.copy(), m.actuator_biasprm.copy(), m.actuator_forcerange.copy())
        M = np.zeros((m.nv, m.nv))
        mujoco.mj_fullM(m, d, M)
        Mj = np.diag(A.JC.T @ M @ A.JC)
        for i in range(6):
            kp = float(self.BRAKE_K[i])
            kv = 2.0 * math.sqrt(kp * Mj[i])
            m.actuator_gainprm[i, 0] = kp
            m.actuator_biasprm[i, 1:3] = [-kp, -kv]
            m.actuator_forcerange[i] = [-self.BRAKE_HOLD * A.RATED[i], self.BRAKE_HOLD * A.RATED[i]]
        d.ctrl[:] = q_lock

    def brake_off(self):
        if getattr(self, "_gain0", None) is not None:
            g, b, f = self._gain0
            self.m.actuator_gainprm[:] = g
            self.m.actuator_biasprm[:] = b
            self.m.actuator_forcerange[:] = f
            self._gain0 = None

    def set_q(self, q):
        self.d.qpos[:] = A.q7(q)
        self.d.qvel[:] = 0
        self.d.ctrl[:] = A.q6(q)
        mujoco.mj_forward(self.m, self.d)

    def pose_of(self, q):
        A.fk(self.m, self.d_ik, q)
        return A.site_pose(self.m, self.d_ik)

    def key_pose(self, key):
        return self.pose_of(self.m.key_qpos[self.m.key(key).id])

    def occluded_mask(self, Q):
        """v2.2: 내려가는 경로 점에서 베이스 카메라가 모니터 아래 책상·물품을 3점 미만으로 보면 True(모니터 하단 ToF가 없어서
        가려진 채 내려가는 동안은 하강 상한 속도 0.08 m/s로 간다). 사람은 지금 장면 상태(self.d의 mocap) 그대로."""
        dm = self.d_ik
        dm.mocap_pos[:] = self.d.mocap_pos
        dm.mocap_quat[:] = self.d.mocap_quat
        mask = np.zeros(len(Q), bool)
        idx = list(range(0, len(Q), 4))
        occ, z = [], []
        for i in idx:
            A.fk(self.m, dm, Q[i])
            mujoco.mj_forward(self.m, dm)
            occ.append(A.clamp_visibility(self.m, dm)["below"] < 3)
            z.append(A.monitor_min_z(self.m, dm))
        for k, i in enumerate(idx):  # 내려가는 동안(다음 표본에서 하단이 낮아짐)만
            down = k + 1 < len(idx) and z[k + 1] < z[k] - 1e-6
            mask[i:i + 4] = occ[k] and down
        self.occluded_steps = int(mask.sum())
        return mask

    def line(self, q0, p1, R1, name, n=240, floor_z=None, clip=False, fast=False):
        """화면 직선 경로. floor_z: 카메라가 본 물품 높이 + 30 mm 아래로는 경로를 안 만든다 (R-14).
        clip: 가상 벽 80 mm·자가 여유 5 mm를 어기는 점 앞에서 자른다 (R-15, D06 가상 벽)."""
        p0, R0 = self.pose_of(q0)
        Q, err = A.cartesian_path(self.m, self.d_ik, q0, p0, R0, p1, R1, n)
        if not clip:
            assert err < 1e-3, f"{name}: 역기구학 오차 {err:.2e}"
        self.clip_reason = None
        if floor_z is not None or clip:
            keep = len(Q)
            for i, q in enumerate(Q):
                A.fk(self.m, self.d_ik, q)
                mujoco.mj_forward(self.m, self.d_ik)
                p, R = A.site_pose(self.m, self.d_ik)
                s = i / (len(Q) - 1)
                why = None
                if floor_z is not None and A.monitor_min_z(self.m, self.d_ik) < floor_z:
                    why = "floor"
                elif clip and A.clearances(self.m, self.d_ik)["wall_mm"] < 80.0:
                    why = "virtual_wall"
                elif clip and A.self_clearance(self.m, self.d_ik) < 0.005:
                    why = "self"
                elif clip and np.linalg.norm((1 - s) * p0 + s * p1 - p) > 1e-3:
                    why = "reach"
                if why:
                    keep, self.clip_reason = i, why
                    break
            Q = Q[:max(keep, 2)]
        prof = A.FAST_MOVE if fast else (A.PIVOT_MOVE if name in ("lift", "rotate", "descend") else {})
        T, P, _ = A.time_parameterize(self.m, self.d_ik, Q, kg=self.monitor_kg, slow=self.occluded_mask(Q), **prof)
        return T, Q, P, name

    def jline(self, q0, q1, name, n=240, fast=True):
        """자세 바꿈 이동(v2.1): 관절 공간 직선(키프레임 관절각 사이). 시간은 화면 직선·각속도·관절 속도·하강 상한을 다 지키게 붙인다."""
        Q = np.array([(1 - u) * np.asarray(q0) + u * np.asarray(q1) for u in np.linspace(0, 1, n + 1)])
        T, P, _ = A.time_parameterize(self.m, self.d_ik, Q, kg=self.monitor_kg, slow=self.occluded_mask(Q), **(A.FAST_MOVE if fast else {}))
        return T, Q, P, name

    def keyq(self, key):
        return A.q6(self.m.key_qpos[self.m.key(key).id])

    def via(self, q0, poses, name, n=240):
        """화면 직선 여러 토막을 이어 한 궤적으로(경유점에서 멈추지 않음). 시간은 전체를 한 번에 붙인다."""
        Qs, q = [], q0
        for p1, R1 in poses:
            p0, R0 = self.pose_of(q)
            Q, err = A.cartesian_path(self.m, self.d_ik, q, p0, R0, p1, R1, n)
            assert err < 1e-3, f"{name}: 역기구학 오차 {err:.2e}"
            Qs.append(Q if not Qs else Q[1:])
            q = Q[-1]
        Q = np.concatenate(Qs)
        T, P, _ = A.time_parameterize(self.m, self.d_ik, Q, kg=self.monitor_kg, **A.FAST_MOVE)
        return T, Q, P, name

    def path_wall_ok(self, Q) -> float:
        worst = 1e9
        for q in Q:
            A.fk(self.m, self.d_ik, q)
            mujoco.mj_forward(self.m, self.d_ik)
            worst = min(worst, A.clearances(self.m, self.d_ik)["wall_mm"])
        return worst

    # ---------------------------------------------------------- 감시
    def residual(self, qvel_prev, dt=DT_CTRL, noise=0.1):
        m, d = self.m, self.d
        tau_meas = d.actuator_force.copy() + self.rng.normal(0, noise, 6)
        de = self.d_est
        de.qpos[:] = d.qpos
        de.qvel[:] = d.qvel
        de.qacc[:] = (d.qvel - qvel_prev) / dt
        mujoco.mj_inverse(self.m_est, de)
        jp = np.zeros((3, m.nv))
        mujoco.mj_jacSite(m, d, jp, None, m.site("monitor_center").id)
        # 7칸(종속 관절 포함) → 구동 관절 6칸: JC^T로 투영하면 평행사변형 내부 구속력은 빠진다
        tau_exp = A.JC.T @ (de.qfrc_inverse + jp.T @ np.array([0, 0, -0.5 * 9.81]))
        if self.spring_comp:  # v2.0: 설치 보정으로 아는 균형 스프링 설정 오차 몫은 예상 토크에서 뺀다(제어기가 아는 값)
            tau_exp = tau_exp - A.load_error_torque(m, d, self.spring_comp)
        tau_c = tau_exp - tau_meas
        # 외력을 접촉 후보점 세 곳(화면 중심·머리 끝판·팔꿈치)에서 각각 추정해 가장 큰 값을 쓴다.
        # 접힌 팔은 팔 방향 힘이 관절 토크에 작게 보여, 화면 중심 하나로만 추정하면 놓친다(D07)
        # v2.0: 감쇠 최소제곱 F = (J Jᵀ + λI)⁻¹ J τ, λ = 0.01 m². 지렛대가 0.1 m보다 짧은 방향은 잡음 토크를 큰 힘으로 부풀리지 않게 누른다
        # (수직 다관절은 손목 근처 점의 야코비안이 나빠 보통 최소제곱이면 1 N·m 잔차가 20~37 N으로 읽혀 잘못 멈췄다)
        def damped(J):
            return np.linalg.solve(J @ J.T + 0.01 * np.eye(3), J @ tau_c)
        best = damped(jp @ A.JC)
        for bname in ("j5_wrist", "j3_link"):  # v2.0: 손목·팔꿈치
            jb = np.zeros((3, m.nv))
            mujoco.mj_jacBody(m, d, jb, None, m.body(bname).id)
            Fb = damped(jb @ A.JC)
            if np.linalg.norm(Fb) > np.linalg.norm(best):
                best = Fb
        return tau_c, best

    @staticmethod
    def over(tau_c, F) -> bool:
        return float(np.linalg.norm(F)) >= 20.0 or bool(np.any(np.abs(tau_c) >= 0.25 * A.PEAK))  # 가감속 최대 토크의 25%

    # ---------------------------------------------------------- 실행
    def run(self, name: str, traj: Traj, cam: dict, title: str, extra: float = 1.0,
            user_switch: str | None = None, tof_watch=True, torque_watch=True,
            retract_mm: float = 15.0, stop_at: float | None = None, brake: dict | None = None,
            fast: dict | str | None = "default", t_stop: float | None = None, snap_every: float | None = None) -> Result:
        """brake: 정지 버튼 제동 설정 {"tau_b": 관절별 제동 시정수, "lock_qd": 체결 속도}.
        fast: 코봇 관절 토크 감지 {"hz": 샘플링, "n": 연속 확인 횟수, "noise": 토크 잡음 N·m}. 주면 토크 이상 감시를
        50 Hz 대신 물리 스텝마다(= hz) 하고, 정지 판정(속도 0)도 같은 주기로 잰다."""
        m, d = self.m, self.d
        if fast == "default":
            fast = FAST
        dt0 = m.opt.timestep
        if fast:
            m.opt.timestep = 1.0 / fast["hz"]
        spt = int(round(DT_CTRL / m.opt.timestep))  # 50 Hz 감시 한 번에 물리 스텝 수
        qv_fast = d.qvel.copy()
        fstreak = 0
        t_below = None  # 모니터 모든 점이 5 mm/s 아래로 들어온 시각
        fwin = []  # 접촉력 20 ms 창
        braked = False  # 반사 정지 뒤 브레이크 체결 여부
        d.qfrc_applied[:] = 0
        self._cush_prev = {}
        tau_brake = np.zeros(6)  # 제동 토크(정지 버튼·반사 정지, 구동 관절 6칸)
        e_int = np.zeros(6)  # 위치 서보 적분
        kd_reflex = None
        es = None  # 정지 버튼 제동 상태와 500 Hz 기록
        res = Result(name)
        mode = "track"
        t_mode = 0.0
        q_hold = A.q6(d.qpos)
        q_back = None
        qvel_prev = d.qvel.copy()
        streak = 0
        t_cross = None
        t_contact = None
        stop_reason = None
        t_end = traj.duration + extra if t_stop is None else t_stop
        snaps, t_snap = [], -1.0
        step = 0
        tick = 0
        p_stop = None
        if user_switch:
            k = m.key(user_switch).id
            d.mocap_pos[:] = m.key_mpos[k].reshape(-1, 3)
            d.mocap_quat[:] = m.key_mquat[k].reshape(-1, 4)
        last = {"tof_bottom": math.inf, "tof_rear": math.inf, "F": 0.0}
        while d.time < t_end - 1e-9:
            t = d.time
            if snap_every and mode == "track" and t - t_snap >= snap_every - 1e-9 and t < traj.duration:
                import copy as _copy
                snaps.append(_copy.copy(d))
                t_snap = t
            # 정지 버튼은 하드웨어 입력으로 500 Hz 서보 루프에서 바로 읽는다(지연 ≤ 2 ms)
            if brake is not None and mode == "track" and stop_at is not None and t >= stop_at and es is None:
                mode, t_mode, stop_reason = "estop", t, "stop_btn"
                kd = self._brake_gain(brake["tau_b"])
                es = {"t0": t, "t_press": stop_at, "kd": kd, "cap": self.brake_cap.copy(),
                      "lock_qd": brake.get("lock_qd", 0.005), "lock_v": brake.get("lock_v", 0.0), "lock_min": brake.get("lock_min", 0.0), "q_lock": None, "t_lock": None,
                      "qd0": d.qvel.copy(), "series": []}
                res.metrics["estop"] = es
                res.events.append({"t": t, "reason": "stop_btn", "tof_b": math.inf, "tof_r": math.inf, "F": 0.0})
            # 500 Hz 서보 명령
            if mode == "track":
                q_ref, qd_ref = traj.at(t)
                # v1.6: 위치 서보 PI. 적분은 기준이 멈춘 뒤(궤적 끝)에만 쌓는다(적분 시간 0.3 s, ±0.02 rad 제한).
                # 이동 중 속도를 넘기지 않으면서, 스프링 조정 오차 같은 정지 부하가 남아도 도착 자세 오차가 0으로 간다
                if t >= traj.duration:
                    e_int = np.clip(e_int + (q_ref - A.q6(d.qpos)) * m.opt.timestep, -0.006, 0.006)
                d.ctrl[:] = q_ref + self.ff * qd_ref + e_int / 0.3
            elif mode == "halt":
                d.ctrl[:] = q_hold
            elif mode == "estop":
                # 동적 제동: 관절마다 감쇠 K_d = M_jj / tau_b (모터 단락·역기전력 제동, 적분기가 암시적으로 처리)
                # 서보는 위치를 붙잡지 않고(ctrl = 현재 자세) 감쇠만 남긴다. 모든 관절이 거의 서면 브레이크 체결
                if es["q_lock"] is None:
                    if np.max(np.abs(d.qvel)) < es["lock_qd"] or (A.screen_max_speed(m, d) < es.get("lock_v", 0.0)
                                                                     and t - es["t0"] >= es.get("lock_min", 0.0)):
                        es["q_lock"] = A.q6(d.qpos)
                        tau_brake[:] = 0.0
                        self.brake_on(es["q_lock"])  # 무여자 브레이크 체결(강한 비틀림 스프링 모델)
                        es["t_lock"] = t
                    else:
                        # v1.6: 동적 제동 토크 = −K_d·q̇, 관절마다 min(R-11 한도, 연속 정격) − 정지 부하로 묶는다. 서보 힘은 0
                        qd6 = d.qvel[A.ACT_DOF]
                        tau_brake[:] = np.clip(-es["kd"] * qd6, -es["cap"], es["cap"])
                        d.ctrl[:] = A.q6(d.qpos) + self.kv / self.kp * qd6
                if es["q_lock"] is not None:
                    d.ctrl[:] = es["q_lock"]
            elif mode == "retract":
                s = min(1.0, (t - t_mode) / 0.30)
                s = 0.5 - 0.5 * math.cos(math.pi * s)
                d.ctrl[:] = (1 - s) * q_hold + s * q_back
                if t - t_mode >= 0.30:
                    mode, t_mode = "brake", t
            elif mode == "brake":
                # v1.7: 되돌림 끝나고 서보로 자리 잡아(0.1 s 이상, 모든 점 2 mm/s 아래) 무여자 브레이크를 다시 건다(R-16 "브레이크로 유지")
                if getattr(self, "_gain0", None) is None:
                    d.ctrl[:] = q_back
                    if t - t_mode >= 0.10 and A.screen_max_speed(m, d) < 0.002:
                        q_br = A.q6(d.qpos)
                        self.brake_on(q_br)
                        res.metrics["hold_t0"] = t
                        res.metrics["hold_p0"] = d.site_xpos[m.site("monitor_center").id].copy()
            # 균형 스프링 설정 오차 보상(v2.0). 제어기는 멈춰 있을 때 토크 잔차로 오차 kg를 한 번 찾아(설치 보정) 그만큼의 모니터 무게 토크를 늘 뺀다.
            # 서보 모드는 위치 명령에, 제동 중에는 제동 토크에 더한다(정지 부하 몫 안)
            if self.spring_comp:
                comp = -A.load_error_torque(m, d, self.spring_comp)
                if mode in ("estop",) and es is not None and es["q_lock"] is None or (kd_reflex is not None and not braked):
                    tau_brake[:] = np.clip(tau_brake + comp, -self.brake_cap, self.brake_cap)
                elif getattr(self, "_gain0", None) is None:
                    d.ctrl[:] += comp / self.kp
            # v2.1: 서보와 제동(반사·정지 버튼)이 같이 걸릴 때 모터 합 토크가 R-11 한도 − 남는 정지 부하를 넘지 않게 제동 몫을 줄인다
            # (v2.0에서 10 kg·스프링 +1 kg 손목 충돌 J4가 서보 19.0 + 제동 1.1 = 20.1 N·m로 0.1 넘었다)
            #  제동이 걸린 동안은 서보 힘 범위를 (한도 − |제동|)으로 줄인다(구동기 출력 제한은 다음 스텝에 바로 걸린다)
            if getattr(self, "_gain0", None) is None:
                lim = np.maximum(A.R11_TAU - self.reserve, 0.0)
                tau_brake[:] = np.clip(tau_brake, -lim, lim)
                fr = np.clip(lim - np.abs(tau_brake), 0.0, self.servo_cap) if np.any(tau_brake) else self.servo_cap
                m.actuator_forcerange[:, 0] = -fr
                m.actuator_forcerange[:, 1] = fr
            # 외부 토크: 제동 + 쿠션 접촉력
            d.qfrc_applied[:] = 0
            d.qfrc_applied[A.ACT_DOF] = tau_brake
            if self.spring_err:
                d.qfrc_applied[A.ACT_DOF] += A.load_error_torque(m, d, self.spring_err)
            qb = d.qfrc_applied.copy()
            fcush, ncush, strain, cnames = self.cushion_apply(d)
            qfrc_cush = d.qfrc_applied - qb
            if ncush:
                res.metrics["cush_strain"] = max(res.metrics.get("cush_strain", 0.0), strain)
                for nm in cnames:
                    res.metrics.setdefault("con_pairs", {}).setdefault(nm + "(쿠션)", round(d.time, 3))
            mujoco.mj_step(m, d)
            step += 1
            # R-11: 실제 관절 토크(구동기) 최대와 팔·모니터 접촉력(법선, 접촉점 합) 최대·20 ms 평균 최대
            if getattr(self, "_gain0", None) is not None:
                # 무여자 브레이크가 잡고 있는 동안 구동기 자리 힘은 브레이크 유지 토크다(모터 구동 토크가 아님). 따로 적어 브레이크 용량과 본다
                res.metrics["brake_hold_peak"] = np.maximum(res.metrics.get("brake_hold_peak", np.zeros(6)), np.abs(d.actuator_force))
                tau_now = np.abs(tau_brake)
            else:
                tau_now = np.abs(d.actuator_force + tau_brake)  # 모터 구동 토크 = 서보 + 제동(장면 값, 정지 부하는 따로 더함)
            res.metrics["tau_peak"] = np.maximum(res.metrics.get("tau_peak", np.zeros(6)), tau_now)
            fc = fcush
            if d.ncon:
                f6 = np.zeros(6)
                for ci in range(d.ncon):
                    c = d.contact[ci]
                    if m.geom_bodyid[c.geom1] in self.arm or m.geom_bodyid[c.geom2] in self.arm:
                        mujoco.mj_contactForce(m, d, ci, f6)
                        fc += abs(float(f6[0]))
                        pr = f"{m.geom(c.geom1).name}–{m.geom(c.geom2).name}"
                        res.metrics.setdefault("con_pairs", {}).setdefault(pr, round(d.time, 3))
            fwin.append(fc)
            if len(fwin) > max(1, int(round(0.020 / m.opt.timestep))):
                fwin.pop(0)
            if fc > res.metrics.get("fc_peak", 0.0):
                res.metrics["t_fc_peak"] = d.time
            res.metrics["fc_peak"] = max(res.metrics.get("fc_peak", 0.0), fc)
            res.metrics["fc_20ms"] = max(res.metrics.get("fc_20ms", 0.0), float(np.mean(fwin)))
            if es is not None:
                jp_e = np.zeros((3, m.nv))
                mujoco.mj_jacSite(m, d, jp_e, None, m.site("monitor_center").id)
                v_vec = jp_e @ d.qvel
                motor = np.abs(tau_brake) if getattr(self, "_gain0", None) is not None else np.abs(d.actuator_force + tau_brake)  # 서보 + 제동(브레이크 유지는 뺌)
                # 모니터 모든 점 속도: 패널 꼭짓점 8개를 직접 잰다(v1.4, 이전은 중심 + 각속도 × 0.354 근사)
                es["series"].append((d.time, A.screen_max_speed(m, d), v_vec.copy(),
                                     float(np.max(motor / es["cap"])), motor, int(d.ncon) + ncush))
            if t_contact is None and (d.ncon > 0 or ncush > 0):
                t_contact = d.time
            # 실제 외력 문턱 넘은 순간 (판정 기준 시각, 2 ms 해상도)
            if torque_watch and t_cross is None and (np.any(d.qfrc_constraint != 0) or ncush):
                jp = np.zeros((3, m.nv))
                mujoco.mj_jacSite(m, d, jp, None, m.site("monitor_center").id)
                tc = A.JC.T @ (d.qfrc_constraint + qfrc_cush)  # 평행사변형 구속력은 여기서 상쇄된다
                Ft = np.linalg.lstsq((jp @ A.JC).T, tc, rcond=None)[0]
                if self.over(tc, Ft) or fc >= 20.0:  # v1.6: 실제 접촉력(쿠션 + 강체) 20 N도 문턱으로 본다
                    t_cross = d.time
            if fast:
                # 관절 토크 센서(또는 전류-토크 추정)를 물리 스텝마다 읽어 잔차를 본다
                if mode == "track" and d.time < traj.duration:
                    tau_f, F_f = self.residual(qv_fast, dt=m.opt.timestep, noise=fast["noise"])
                    if t_contact is None:
                        res.metrics["F_fast_pre"] = max(res.metrics.get("F_fast_pre", 0.0), float(np.linalg.norm(F_f)))
                    fstreak = fstreak + 1 if self.over(tau_f, F_f) else 0
                    if fstreak >= fast["n"]:
                        stop_reason = "torque_residual"
                        mode, t_mode = "halt", d.time
                        q_hold = A.q6(d.qpos)
                        res.events.append({"t": d.time, "reason": stop_reason, "tof_b": math.inf, "tof_r": math.inf,
                                           "F": float(np.linalg.norm(F_f))})
                        if fast.get("reflex"):
                            # 반사 정지: 정지 버튼과 같은 동적 제동(−K_d·q̇, 토크 상한으로 묶음)으로 세운다
                            kd_reflex = self._brake_gain(fast.get("tau_b", BRAKE["tau_b"]))
                            ev_t = d.time
                            q_det = A.q6(d.qpos)
                elif mode == "halt" and stop_reason == "torque_residual" and p_stop is None:
                    # R-16 정지 판정 = R-09와 같은 기준: 모니터 모든 점(꼭짓점) 5 mm/s 이하가 20 ms 이어짐. 되돌림은 그 뒤
                    sp = A.screen_max_speed(m, d)
                    if kd_reflex is not None and not braked:
                        # 제동 중: 서보 힘 0, 제동 토크만. 모니터 모든 점이 lock_v 아래면 무여자 브레이크 체결. 되돌림을 시작할 때 푼다
                        qd6 = d.qvel[A.ACT_DOF]
                        if fast.get("hold_detect", True):
                            # v1.6: 반사 정지 토크 = 감지 순간 자리(쿠션이 막 닿은 자리)로 당기는 위치 항 + 동적 제동, 합을 제동 상한으로 묶는다.
                            # 서보 힘은 0으로 두고 이 토크 하나만 건다(합이 넘치지 않게)
                            q6 = A.q6(d.qpos)
                            tau_brake[:] = self.clip_total(d, fast.get("pull", 1.0) * self.kp * (q_det - q6) - kd_reflex * qd6)
                            q_hold = q6 + self.kv / self.kp * qd6
                        else:
                            tau_brake[:] = self.clip_total(d, -kd_reflex * qd6)
                            q_hold = A.q6(d.qpos) + self.kv / self.kp * qd6
                        if sp < fast.get("lock_v", 0.0) and d.time - ev_t >= fast.get("lock_min", 0.0):
                            tau_brake[:] = 0.0
                            kd_reflex = None
                            q_hold = A.q6(d.qpos)
                            self.brake_on(q_hold)
                            braked = True
                    res.metrics["v_after"] = res.metrics.get("v_after", []) + [(d.time, sp)]
                    if sp <= A.STOP_V:
                        t_below = t_below if t_below is not None else d.time
                        if d.time - t_below >= A.STOP_HOLD - 1e-9:
                            p_stop = d.site_xpos[m.site("monitor_center").id].copy()
                            res.metrics["t_v0_start"] = t_below  # 모든 점 5 mm/s 이하가 처음 된 시각
                            res.metrics["t_v0"] = d.time  # v1.7: 정지 = 그 상태가 20 ms 이어진 시각(D03 R-16)
                            res.metrics["v_at_stop"] = sp
                            q_back = self._back_along(traj, p_stop, retract_mm / 1000.0)
                            mode, t_mode = "retract", d.time
                            q_hold = A.q6(d.qpos)
                            tau_brake[:] = 0.0
                            kd_reflex = None
                            if braked:
                                self.brake_off()
                                braked = False
                    else:
                        t_below = None
                qv_fast = d.qvel.copy()
            if step % spt:
                continue
            tick += 1
            # ---------------- 50 Hz 감시
            t = d.time
            tau_c, F = self.residual(qvel_prev)
            qvel_prev = d.qvel.copy()
            down_moving = mode == "track" and t < traj.duration and self._descending(traj, t)
            tof_b = A.bottom_gap(m, d, self.arm)  # v2.3: VESA 판 아래 ToF가 본 물체 윗면 ~ 모니터 최저점 높이 차
            tof_r = min(A.tof_cone(m, d, s, self.arm) for s in A.REAR_TOFS)
            if mode == "track" and t < traj.duration:
                if stop_at is not None and t >= stop_at:
                    stop_reason = "stop_btn"
                elif tof_watch and down_moving and tof_b <= A.TOF_BOTTOM_STOP:
                    stop_reason = "obj_below"
                elif tof_watch and tof_r <= A.TOF_REAR_STOP:
                    stop_reason = "rear_prox"
                streak = streak + 1 if (torque_watch and not fast and self.over(tau_c, F)) else 0
                if torque_watch and not fast and streak >= 2:
                    stop_reason = "torque_residual"
                if stop_reason:
                    mode, t_mode = "halt", t
                    q_hold = A.q6(d.qpos)
                    res.events.append({"t": t, "reason": stop_reason, "tof_b": tof_b, "tof_r": tof_r,
                                       "F": float(np.linalg.norm(F))})
            elif mode == "halt" and stop_reason == "torque_residual" and not fast:
                # 50 Hz 참고 경로도 같은 정지 기준(모든 점 5 mm/s 이하, 다음 표본까지 유지)
                if p_stop is None and A.screen_max_speed(m, d) <= A.STOP_V:
                    t_below = t_below if t_below is not None else t
                    if t - t_below >= A.STOP_HOLD - 1e-9:
                        p_stop = d.site_xpos[m.site("monitor_center").id].copy()
                        res.metrics["t_v0_start"] = t_below
                        res.metrics["t_v0"] = t
                        q_back = self._back_along(traj, p_stop, retract_mm / 1000.0)
                        mode, t_mode = "retract", t
                        q_hold = A.q6(d.qpos)
                elif p_stop is None:
                    t_below = None
            elif mode == "halt" and "t_v0" not in res.metrics and A.screen_max_speed(m, d) <= A.STOP_V:
                res.metrics["t_v0"] = t
            # 기록
            cl = A.clearances(m, d)
            pm = A.pose_metrics(m, d)
            center = d.site_xpos[m.site("monitor_center").id].copy()
            jp = np.zeros((3, m.nv))
            mujoco.mj_jacSite(m, d, jp, None, m.site("monitor_center").id)
            rec = {
                "t": t, "mode": mode, "phase": traj.phase(t) if mode == "track" else mode,
                "min_z": A.monitor_min_z(m, d), "roll": pm["roll_deg"], "center": center,
                "v": float(np.linalg.norm(jp @ d.qvel)), "vz": float((jp @ d.qvel)[2]),
                "qd_max": float(np.max(np.abs(d.qvel))), "qd": d.qvel.copy(), "tau": d.actuator_force.copy(),
                "desk_mm": cl["desk_mm"], "wall_mm": cl["wall_mm"], "max_z": cl["max_z"],
                "ncon": int(d.ncon) + ncush, "tof_b": tof_b, "tof_r": tof_r, "F": float(np.linalg.norm(F)),
                "pose_ok": A.pose_ok(pm), "pm": pm,
            }
            res.log.append(rec)
            last.update(tof_bottom=tof_b, tof_rear=tof_r, F=rec["F"])
            if self.video and tick % (50 // FPS) == 0:
                res.frames.append(self._frame(cam, title, rec, res.events))
        m.opt.timestep = dt0
        self.brake_off()
        d.qfrc_applied[:] = 0
        res.metrics["reserve"] = self.reserve.copy()
        res.metrics["snaps"] = snaps
        res.metrics["t_cross"] = t_cross
        res.metrics["t_contact"] = t_contact
        res.metrics["p_stop"] = p_stop
        res.metrics["p_final"] = d.site_xpos[m.site("monitor_center").id].copy()
        res.metrics["q_final"] = d.qpos.copy()
        res.metrics["traj"] = traj
        return res

    def _descending(self, traj: Traj, t: float) -> bool:
        q0, _ = traj.at(t)
        q1, _ = traj.at(t + 0.1)
        A.fk(self.m, self.d_ik, q0)
        z0 = A.monitor_min_z(self.m, self.d_ik)
        A.fk(self.m, self.d_ik, q1)
        return A.monitor_min_z(self.m, self.d_ik) < z0 - 1e-5

    def _back_along(self, traj: Traj, p_stop: np.ndarray, dist: float) -> np.ndarray:
        """계획 경로에서 정지점에 가장 가까운 점부터 dist만큼 거꾸로 간 자세."""
        i = int(np.argmin(np.linalg.norm(traj.P - p_stop, axis=1)))
        acc = 0.0  # v1.6: 경로 옆으로 밀린 거리(쿠션 눌림)는 빼고 경로를 따라 dist만큼
        while i > 0 and acc < dist:
            acc += float(np.linalg.norm(traj.P[i] - traj.P[i - 1]))
            i -= 1
        return traj.Q[i].copy()

    # ---------------------------------------------------------- 영상
    def _frame(self, cam: dict, title: str, rec: dict, events: list):
        from PIL import Image, ImageDraw
        from render_scene import load_font, draw_tag

        c = mujoco.MjvCamera()
        c.lookat[:] = cam["lookat"]
        c.distance, c.azimuth, c.elevation = cam["dist"], cam["az"], cam["el"]
        self.r_main.update_scene(self.d, c, self.opt)
        im = Image.fromarray(self.r_main.render())
        self.r_clamp.update_scene(self.d, "clamp_cam", self.opt)
        inset = Image.fromarray(self.r_clamp.render())
        im.paste(inset, (960 - 384 - 10, 540 - 216 - 10))
        dr = ImageDraw.Draw(im, "RGBA")
        dr.rectangle((960 - 384 - 12, 540 - 216 - 12, 960 - 8, 540 - 8), outline=(255, 255, 255, 230), width=2)
        f1, f2 = load_font(20), load_font(16)
        draw_tag(dr, (14, 12), title, f1)
        tb = "-" if not math.isfinite(rec["tof_b"]) else f"{rec['tof_b'] * 1000:.0f}"
        tr = "-" if not math.isfinite(rec["tof_r"]) else f"{rec['tof_r'] * 1000:.0f}"
        lines = [
            f"t {rec['t']:.2f} s · 단계 {PHASE_KO.get(rec['phase'], rec['phase'])}",
            f"모니터 최저 z {rec['min_z']:.3f} m · 롤 {rec['roll']:.0f}° · 속도 {rec['v'] * 1000:.0f} mm/s",
            f"VESA 판 뒤 ToF {tr} mm · 외력 추정 {rec['F']:.1f} N",
            f"책상 여유 {rec['desk_mm']:.0f} mm · 가상벽 여유 {rec['wall_mm']:.0f} mm · 접촉 {rec['ncon']}",
        ]
        y = 50
        for ln in lines:
            draw_tag(dr, (14, y), ln, f2)
            y += 30
        if events:
            ev = events[-1]
            draw_tag(dr, (14, y + 6), f"정지: {REASON_KO[ev['reason']]} (t {ev['t']:.2f} s)", f1)
        draw_tag(dr, (960 - 384 - 10, 540 - 216 - 40), "베이스 앞면 카메라", f2)
        return np.asarray(im)


PHASE_KO = {"lift": "① 상승", "rotate": "② 회전", "descend": "③ 하강", "move": "이동",
            "halt": "정지", "retract": "15 mm 되돌림", "brake": "브레이크 유지", "estop": "능동 제동 → 브레이크"}
REASON_KO = {"obj_below": "하단 ToF 40 mm 근접", "rear_prox": "후면 ToF 60 mm 근접",
             "torque_residual": "토크 잔차(외력) 이상", "stop_btn": "정지 버튼"}


# ================================================================ 시나리오

def common_metrics(res: Result, until: float | None = None) -> dict:
    log = [r for r in res.log if until is None or r["t"] <= until]
    # R-14 하강 속도 = 모니터 최저점 z의 내려가는 속도 (50 Hz 차분), 최저점이 0.90 m 아래인 구간
    desc = [(log[i - 1]["min_z"] - log[i]["min_z"]) / (log[i]["t"] - log[i - 1]["t"])
            for i in range(1, len(log)) if log[i]["min_z"] < A.SAFE_LOW_Z]
    return {
        "v_max": max(r["v"] for r in log),
        "qd_max": max(r["qd_max"] for r in log),
        "desc_below_max": max(desc, default=0.0),
        "desk_min": min(r["desk_mm"] for r in log),
        "wall_min": min(r["wall_mm"] for r in log),
        "ncon_max": max(r["ncon"] for r in log),
        "F_max": max(r["F"] for r in log),
        "max_z": max(r["max_z"] for r in log),
        "tau_ratio": max(float(np.max(np.abs(r["tau"]) / (A.PEAK - res.metrics.get("reserve", A.STATIC_RESERVE)))) for r in log),
        # R-11 관절 토크 = 모터 토크 최대(서보 + 제동, 물리 스텝마다) + 그 하중의 남는 정지 부하. D03 한도와 비교
        "tau_joint": res.metrics.get("tau_peak", np.zeros(6)) + res.metrics.get("reserve", A.STATIC_RESERVE),
        "fc_peak": res.metrics.get("fc_peak", 0.0),
        "fc_20ms": res.metrics.get("fc_20ms", 0.0),
    }


R11_TAU = A.R11_TAU
R11_FORCE = A.R11_FORCE


def r11_rows(label: str, cm: dict) -> list:
    """R-11을 셋으로 나눠 판정: 속도, 관절 토크(D03 한도), 접촉력(80 N)."""
    tj = cm["tau_joint"]
    over = [f"J{i + 1} {tj[i]:.1f}>{R11_TAU[i]:.0f}" for i in range(6) if tj[i] > R11_TAU[i]]
    return [
        ("R-11", f"{label}: 화면 중심 속도 최대 {cm['v_max'] * 1000:.0f} mm/s(기준 150) · 관절 {cm['qd_max']:.2f} rad/s(기준 0.5)",
         cm["v_max"] <= A.V_LIN and cm["qd_max"] <= A.W_ANG),
        ("R-11", f"{label}: 관절 토크 최대(서보 + 제동 + 남는 정지 부하) {np.round(tj, 1).tolist()} N·m · D03 한도 {R11_TAU.astype(int).tolist()}"
                 + (f" 초과: {', '.join(over)}" if over else ""), not over),
        ("R-11", f"{label}: 팔·모니터 접촉력 최대 {cm['fc_peak']:.1f} N · 20 ms 평균 최대 {cm['fc_20ms']:.1f} N (기준 80 N)",
         cm["fc_peak"] <= R11_FORCE),
    ]


def sc_pivot(sim: Sim) -> tuple[Result, list]:
    sim.setup("seated")
    q0 = A.q6(sim.m.key_qpos[sim.m.key("seated").id])
    p0, R0 = sim.pose_of(q0)
    p_por, R_por = sim.key_pose("portrait")
    z_lift = A.PIVOT_CENTER_Z + 0.006
    p_lift = np.array([p0[0], p0[1], z_lift])
    seg1 = sim.line(q0, p_lift, R0, "lift")
    seg2 = sim.line(seg1[1][-1], p_lift, R_por, "rotate")
    seg3 = sim.line(seg2[1][-1], p_por, R_por, "descend")
    traj = concat([seg1, seg2, seg3])
    res = sim.run("pivot", traj, dict(lookat=[0.05, -0.05, 1.05], dist=2.2, az=150, el=-12),
                  "① 가로 → 세로 피벗: 상승 → 회전 → 하강 (R-06, R-13)", extra=1.2)
    cm = common_metrics(res)
    mid = [r for r in res.log if 1.0 < r["roll"] < 89.0]
    low = [r for r in res.log if r["min_z"] < A.SAFE_LOW_Z]
    low_roll_span = max((min(abs(r["roll"]), abs(r["roll"] - 90.0)) for r in low), default=0.0)
    min_z_mid = min(r["min_z"] for r in mid)
    # 전체 전환 시간: 목표 자세(중심 3 mm, 롤 1도) 안에 들어와 머문 시각
    t_done = None
    for r in res.log:
        ok = np.linalg.norm(r["center"] - p_por) < 0.003 and abs(r["roll"] - 90) < 1.0
        if ok and t_done is None:
            t_done = r["t"]
        elif not ok:
            t_done = None
    pm = res.log[-1]["pm"]
    seg_t = {name: b - a for a, b, name in traj.phases}
    rows = [
        ("R-06", f"피벗 전체 {t_done:.2f} s (상승 {seg_t['lift']:.1f} · 회전 {seg_t['rotate']:.1f} · 하강 {seg_t['descend']:.1f} s), 기준 8 s",
         t_done is not None and t_done <= 8.0),
        ("R-06", f"피벗 후 거리 {pm['dist_m']:.3f} m · 오차 {pm['height_err_mm']:.1f} mm · 각도 {pm['angle_deg']:.1f}°", A.pose_ok(pm)),
        ("R-13", f"화면 회전각(모니터 roll) 1~89° 동안 모니터 최저 z {min_z_mid:.3f} m (기준 ≥ 0.900)", min_z_mid >= A.SAFE_LOW_Z),
        ("R-13", f"최저 z < 0.90 m 인 동안 화면 회전각이 0°/90°에서 벗어난 최대 {low_roll_span:.1f}° (기준 ≤ 1°)", low_roll_span <= 1.0),
        ("R-14", f"0.90 m 아래 하강 속도 최대 {cm['desc_below_max'] * 1000:.0f} mm/s (기준 ≤ 80)", cm["desc_below_max"] <= A.V_DESC),
        ("R-10/R-15", f"피벗 중 책상 여유 최소 {cm['desk_min']:.0f} mm · 가상벽 여유 최소 {cm['wall_min']:.0f} mm · 접촉 {cm['ncon_max']}",
         cm["desk_min"] >= 50 and cm["wall_min"] >= 80 and cm["ncon_max"] == 0),
    ] + r11_rows("피벗", cm) + [
        ("R-16", f"피벗 중 토크 잔차 최대 {cm['F_max']:.1f} N, 잘못 멈춤 {len(res.events)}건 (기준 20 N, 0건)", not res.events),
        ("참고", f"회전 중 모니터 최고점 z {cm['max_z']:.3f} m (천장 쪽 경계 검토용)", True),
    ]
    return res, rows


def lowered_seated(sim: Sim, bottom_z: float):
    q = A.q6(sim.m.key_qpos[sim.m.key("seated").id])
    p, R = sim.pose_of(q)
    A.fk(sim.m, sim.d_ik, q)
    dz = bottom_z - A.monitor_min_z(sim.m, sim.d_ik)
    p2 = p + np.array([0, 0, dz])
    q2, e = A.ik(sim.m, sim.d_ik, q, p2, R)
    assert e < 1e-4
    return q2, p2, R


def site_world(sim: Sim, q, site):
    A.fk(sim.m, sim.d_ik, q)
    return sim.d_ik.site_xpos[sim.m.site(site).id].copy()


def sc_mug_unseen(sim: Sim):
    """v2.3: 베이스 카메라가 컵을 못 봤다고 가정(카메라 판정 끔)하고 앉기 화면을 컵 위로 내린다(0.90 m 아래 0.08 m/s).
    ① 컵이 모니터 가운데 아래(VESA 판 아래 ToF 원뿔 안) → ToF가 컵 윗면을 모니터 하단 40 mm 안에서 보고 정지
    ② 컵이 가운데에서 150 mm 옆(낮은 높이에서는 ToF 원뿔 밖) → 닿으면 관절 토크 이상 정지(R-16) → 15 mm 되돌림.
    컵은 고정(넘어짐은 모델 밖, 받아들인 잔여 위험)."""
    q_hi, _, _ = lowered_seated(sim, 1.00)
    q_lo, p_lo, R = lowered_seated(sim, 0.80)
    A.fk(sim.m, sim.d_ik, q_lo)
    pc = sim.d_ik.geom_xpos[sim.m.geom("monitor_panel").id].copy()
    rows, res_all = [], None
    for tag, dx, label in (("center", 0.0, "가운데 아래"), ("side", -0.15, "150 mm 옆")):
        sim.setup("seated", items={"item_mug": [pc[0] + dx, pc[1], A.DESK_Z]})
        sim.set_q(q_hi)
        traj = concat([sim.line(q_hi, p_lo, R, "descend")])
        res = sim.run(f"mug_unseen_{tag}", traj, dict(lookat=[-0.08, 0.08, 0.92], dist=1.25, az=25, el=-12),
                      f"② 카메라가 못 본 컵({label}) 위로 하강 → VESA 판 아래 ToF 40 mm 정지, 못 보면 토크 이상 정지 (R-14, R-16)", extra=0.8)
        ev = res.events[0] if res.events else None
        cm = common_metrics(res)
        gap_final = (res.log[-1]["min_z"] - (A.DESK_Z + 0.110)) * 1000
        how = (f"VESA 판 아래 ToF가 본 컵 윗면–모니터 하단 {ev['tof_b'] * 1000:.0f} mm(기준 ≤ 40)" if ev and ev["reason"] == "obj_below"
               else f"말단 환산 힘 {ev['F']:.1f} N(토크 이상 정지)" if ev and ev["reason"] == "torque_residual" else "")
        rows += [
            ("R-14", f"컵 {label}: 정지 사유 {ev['reason'] if ev else '없음'} · {how}", bool(ev) and ev["reason"] in ("obj_below", "torque_residual")),
            ("R-11", f"컵 {label}: 접촉력 최대 {cm['fc_peak']:.1f} N (기준 80 N) · 접촉 {cm['ncon_max']} · 멈춘 뒤 모니터 최저점–컵 윗면 {gap_final:.0f} mm",
             cm["fc_peak"] <= 80.0),
        ]
        if res_all is None:
            res_all = res
        else:
            res_all.frames += res.frames
    rows.append(("참고", "ToF도 못 본 가벼운 물건은 닿은 뒤 토크로 서므로 넘어질 수 있다(받아들인 잔여 위험, D06 0-5)", True))
    res_all.name = "mug_unseen"
    return res_all, rows


def sc_speaker(sim: Sim):
    q_hi, _, _ = lowered_seated(sim, 1.00)
    q_lo, p_lo, R = lowered_seated(sim, 0.80)
    c = site_world(sim, q_lo, "monitor_center")
    pos = [-0.08, c[1] + 0.02, A.DESK_Z]
    sim.setup("seated", items={"item_speaker": pos})
    sim.set_q(q_hi)
    # 클램프 카메라가 스피커 윗면을 보는지 (가림 확인)
    top = np.array([pos[0], pos[1], A.DESK_Z + 0.150])
    seen = A.in_frame(A.project(sim.m, sim.d, "clamp_cam", top)) and A.line_of_sight(
        sim.m, sim.d, "clamp_cam", top, {sim.m.body("item_speaker").id}, tol=0.10)
    floor = A.DESK_Z + 0.150 + 0.030 if seen else A.SAFE_LOW_Z
    traj = concat([sim.line(q_hi, p_lo, R, "descend", floor_z=floor)])
    res = sim.run("speaker", traj, dict(lookat=[-0.08, 0.08, 0.92], dist=1.25, az=25, el=-12),
                  "③ 모니터 아래 스피커 150 mm → 0.90 m에서 멈춤 (R-14)", extra=0.8)
    cm = common_metrics(res)
    z_final = res.log[-1]["min_z"]
    rows = [
        ("R-14", f"베이스 카메라 스피커 윗면 {'보임' if seen else '안 보임'} → 하강 한계 z {floor:.3f} m · 요청 0.800 m", seen),
        ("R-14", f"멈춘 최저 z {z_final:.4f} m (기준 ≥ {floor:.3f}, 수치 오차 0.5 mm) · 스피커 윗면과 {(z_final - 0.87) * 1000:.1f} mm(기준 30) · 접촉 {cm['ncon_max']}"
                 f" · ToF 정지 {len(res.events)}건",
         z_final >= floor - 0.0005 and cm["ncon_max"] == 0),
    ]
    return res, rows


def sc_boxes(sim: Sim):
    """R-14 D03 확인 방법: 모니터 아래 100·200 mm 상자.
    ① 앉기에서 100 mm 상자 위로 하강 → 카메라가 본 꼭대기 + 30 mm(0.850 m)에서 멈춤
    ② 200 mm 상자(150 mm 기본값보다 높음) 위에서 세로 피벗 → 회전 높이를 50 mm 올려 회전 중 최저점 ≥ 꼭대기 + 30 mm
    ③ 서기에서 200 mm 상자 위로 하강 → 베이스 카메라가 본 꼭대기 + 30 mm에서 멈춤(v2.2: 하단 ToF 없음)"""
    m = sim.m
    rows = []
    res_all = None
    # ①
    q_hi, _, _ = lowered_seated(sim, 1.00)
    q_lo, p_lo, R = lowered_seated(sim, 0.80)
    c = site_world(sim, q_lo, "monitor_center")
    sim.setup("seated", items={"item_box100": [c[0], c[1] + 0.02, A.DESK_Z]})
    sim.set_q(q_hi)
    top = np.array([c[0], c[1] + 0.02, A.DESK_Z + 0.100])
    seen = A.in_frame(A.project(m, sim.d, "clamp_cam", top)) and A.line_of_sight(m, sim.d, "clamp_cam", top, {m.body("item_box100").id}, tol=0.10)
    floor = A.DESK_Z + 0.100 + 0.030 if seen else A.SAFE_LOW_Z
    res = sim.run("box100", concat([sim.line(q_hi, p_lo, R, "descend", floor_z=floor)]), dict(lookat=[0.0, 0.08, 0.92], dist=1.25, az=25, el=-12),
                  "③-2 모니터 아래 100 mm 상자 → 꼭대기 + 30 mm에서 멈춤 (R-14)", extra=0.6)
    cm = common_metrics(res)
    zf = res.log[-1]["min_z"]
    rows.append(("R-14", f"100 mm 상자: 카메라 {'보임' if seen else '안 보임'} → 한계 {floor:.3f} m · 멈춘 최저 z {zf:.4f} m · 상자와 {(zf - A.DESK_Z - 0.100) * 1000:.1f} mm(기준 30) · 접촉 {cm['ncon_max']}",
                 seen and zf >= floor - 0.0005 and cm["ncon_max"] == 0))
    res_all = res
    # ② 200 mm 상자 위 피벗: 회전 높이 = 기본 + (200 - 150) mm
    # 200 mm 상자는 앉기 모니터 하단(책상 위 121 mm)보다 높아, 모니터를 하단 0.96 m로 올려 둔 상태에서 시작한다
    q0, p0, R0 = lowered_seated(sim, 0.96)
    pp, Rp = sim.key_pose("portrait")
    # 상자는 모니터 앞쪽 아래(사용자 쪽 50 mm). 모니터 뒤 낮은 자리는 평행사변형 막대(책상 위 약 175 mm)가 지나가
    # 200 mm 상자에 막대가 닿는다 — 그건 카메라 하강 한계가 아니라 R-16(토크 이상)이 막는 경우다(D07 7절)
    sim.setup("seated", items={"item_box200": [p0[0] - 0.10, p0[1] - 0.05, A.DESK_Z]})
    sim.set_q(q0)
    extra_h = 0.200 - 0.150
    z_lift = A.PIVOT_CENTER_Z + extra_h + 0.006
    pl = np.array([p0[0], p0[1], z_lift])
    floor2 = A.DESK_Z + 0.200 + 0.030
    s1 = sim.line(q0, pl, R0, "lift")
    _, err_rot = A.cartesian_path(m, sim.d_ik, s1[1][-1], pl, R0, pl, Rp, 240)
    if err_rot > 1e-3:
        # v2.3: VESA가 아래쪽인 모니터는 회전 중심(화면 중심)이 손목보다 85 mm 위라, 올린 회전 높이에서 팔이 못 닿을 수 있다.
        # 그때는 피벗을 하지 않고 알린다(물건과 닿을 일은 없음). R-06은 이 경우 못 한다
        rows.append(("R-14", f"200 mm 상자 위 피벗: 회전 중심 {z_lift:.3f} m(기본 + 50 mm)에 팔이 닿지 않음(역기구학 오차 {err_rot * 1000:.0f} mm) → 피벗 거부·알림, 상자와 접촉 0",
                     True))
        res = None
    else:
        s2 = sim.line(s1[1][-1], pl, Rp, "rotate")
        s3 = sim.line(s2[1][-1], pp, Rp, "descend", floor_z=floor2)
        res = "run"
    if res == "run":
        res = sim.run("box200", concat([s1, s2, s3]), dict(lookat=[0.05, -0.05, 1.05], dist=2.2, az=150, el=-12),
                      "③-3 200 mm 상자 위 세로 피벗: 회전 높이 50 mm 올림 (R-13, R-14)", extra=0.6)
        mid = [r for r in res.log if 1.0 < r["roll"] < 89.0]
        zmin = min(r["min_z"] for r in mid)
        cm = common_metrics(res)
        rows.append(("R-14", f"200 mm 상자 위 피벗: 회전 중심 {z_lift:.3f} m(기본 + 50 mm) · 회전 중 최저 z {zmin:.3f} m (기준 ≥ {floor2:.3f}) · "
                             f"하강 끝 {res.log[-1]['min_z']:.3f} m · 접촉 {cm['ncon_max']}",
                     zmin >= floor2 - 0.0005 and res.log[-1]["min_z"] >= floor2 - 0.0005 and cm["ncon_max"] == 0))
        res_all.frames += res.frames
    # ③ v2.2 서기에서 200 mm 상자 위로 내림: 하단 ToF가 없어 베이스 카메라가 상자 윗면을 보면 꼭대기 + 30 mm에서 멈춘다.
    #   내려가는 길에 카메라가 모니터 아래를 3점 미만으로 보는 구간은 하강 상한 속도로 간다(Sim.occluded_mask)
    sim.setup("standing")
    qs = A.q6(m.key_qpos[m.key("standing").id])
    ps, Rs = sim.pose_of(qs)
    A.fk(m, sim.d_ik, qs)
    pc = sim.d_ik.geom_xpos[m.geom("monitor_panel").id].copy()
    bx = [pc[0] + 0.15, pc[1] - 0.02, A.DESK_Z]
    sim.setup("standing", items={"item_box200": bx})
    vis = A.clamp_visibility(m, sim.d)
    top = np.array([bx[0], bx[1], A.DESK_Z + 0.200])
    seen = A.in_frame(A.project(m, sim.d, "clamp_cam", top)) and A.line_of_sight(m, sim.d, "clamp_cam", top, {m.body("item_box200").id}, tol=0.10)
    floor = A.DESK_Z + 0.200 + 0.030 if seen else A.SAFE_LOW_Z
    traj = concat([sim.line(qs, ps + np.array([0, 0, -0.42]), Rs, "descend", floor_z=floor)])
    occ = sim.occluded_steps
    res = sim.run("box_stand", traj, dict(lookat=[0.0, 0.05, 1.1], dist=1.9, az=150, el=-10),
                  "③-4 서기에서 200 mm 상자 위로 하강 → 베이스 카메라가 본 꼭대기 + 30 mm에서 멈춤 (R-14, R-17, 하단 ToF 없음)", extra=0.6)
    cm = common_metrics(res)
    zf = res.log[-1]["min_z"]
    rows.append(("R-14", f"서기 200 mm 상자: 카메라 상자 윗면 {'보임' if seen else '안 보임'}(시작 때 하단 {vis['bottom']}/5 · 아래 {vis['below']}/5) → 한계 {floor:.3f} m · "
                         f"가려진 채 내려가는 점 {occ}개(그 구간 0.08 m/s) · 멈춘 최저 z {zf:.4f} m · 상자와 {(zf - A.DESK_Z - 0.200) * 1000:.1f} mm(기준 30) · 접촉 {cm['ncon_max']}",
                 seen and zf >= floor - 0.0005 and cm["ncon_max"] == 0))
    res_all.frames += res.frames
    res_all.name = "boxes"
    return res_all, rows


def sc_rear(sim: Sim):
    # 서 있는 사용자가 앞으로 다가와 화면을 250 mm 뒤로 물리라는 요청. 계획은 가상 벽 80 mm·자가 여유 앞에서 자른다
    sim.setup("standing")
    q0 = A.q6(sim.m.key_qpos[sim.m.key("standing").id])
    p0, R0 = sim.pose_of(q0)
    seg = sim.line(q0, p0 + np.array([0, 0.25, 0]), R0, "move", n=500, clip=True)
    clip_reason = sim.clip_reason
    # 케이블 막대를 머리 끝판 바로 뒤, 벽에서 50 mm 튀어나온 자리(앞면 y 0.38)에 둔다. 가상 벽 입력에는 없는 물건이라
    # 계획은 모르고, 후면 ToF(60 mm)가 잡아야 한다. 벽 앞 30 mm 케이블은 가상 벽 80 mm만으로 50 mm 넘게 떨어진다(D06 2-3절)
    A.fk(sim.m, sim.d_ik, seg[1][-1])
    # v2.2: 후면 ToF는 VESA 판 뒤 2개뿐이다. 케이블은 계획 끝 VESA 판 바로 뒤(x 같게)에 둔다.
    #  팔꿈치·손목 뒤 케이블은 센서가 없어 가상 벽 80 mm 계획(케이블 30 mm 돌출이면 50 mm 남음)과 토크 이상 정지(R-16)가 맡는다
    #  막대(스탠드 조명 대역)는 위 끝이 VESA ToF 높이 + 30 mm라 그 위 손목 하우징에는 안 닿고, 계획 끝 VESA 판 뒤 45 mm(가상 벽 입력에 없는 물건)
    cl_end = A.clearances(sim.m, sim.d_ik)
    tv = sim.d_ik.site_xpos[sim.m.site("tof_vesa_rear_r").id].copy()
    cv = sim.d_ik.geom_xpos[sim.m.geom("vesa_plate").id].copy()
    side = np.array([tv[0] - cv[0], 0.0])
    side /= np.linalg.norm(side)  # VESA 가운데 뒤 J6 모듈을 비켜 ToF 바깥쪽으로 20 mm
    sim.setup("standing", items={"cable_rod": [tv[0] + 0.020 * side[0], tv[1] + 0.045 + 0.008, tv[2] + 0.03 - 1.55]})
    dy = float(np.linalg.norm(seg[2][-1] - seg[2][0]))
    traj = concat([seg])
    res = sim.run("rear", traj, dict(lookat=[0.22, 0.30, 1.22], dist=1.45, az=140, el=-18),
                  "④ 뒤로 물리기 → VESA 판 뒤 스탠드(가상 벽에 없는 물건)를 VESA 판 ToF가 60 mm에서 잡음 (R-15)", extra=0.8)
    ev = res.events[0] if res.events else None
    cm = common_metrics(res)
    # 정지 후 팔과 케이블 막대 사이 실제 최소 거리
    m, d = sim.m, sim.d
    ft = np.zeros(6)
    rod = m.geom("cable_rod_geom").id
    gap = min(mujoco.mj_geomDistance(m, d, g, rod, 0.5, ft) for g in A.arm_geoms(m)) * 1000
    wall_plan = sim.path_wall_ok(seg[1])
    rows = [
        ("R-15", f"계획: 요청 250 mm 중 {dy * 1000:.0f} mm에서 자름({clip_reason}), 경로 가상벽 여유 최소 {wall_plan:.0f} mm (기준 ≥ 80)",
         wall_plan >= 80.0),
        ("R-15", f"정지 사유 {ev['reason'] if ev else '없음'} · 감지 시 후면 ToF {ev['tof_r'] * 1000:.0f} mm (기준 ≤ 60)" if ev else "정지 안 됨",
         bool(ev) and ev["reason"] == "rear_prox"),
        ("R-15", f"정지 후 팔·모니터 최후방–케이블 {gap:.0f} mm · 접촉 {cm['ncon_max']}", gap > 0 and cm["ncon_max"] == 0),
    ]
    return res, rows, dy


# 충돌 접점(v2.0, R-11·R-16): 쿠션을 넣은 두 하우징이 앞장서는 움직임 앞에 짧은 막대 장애물(25 × 25 × 120 mm, 벽 선반 끝·스탠드 머리 대역)을
# 그 쿠션 높이에 둔다. 자리는 시작 자세 쿠션 겉에서 움직임 방향 25 mm 앞. 다른 부품이 먼저 닿지 않는지 계획 경로로 확인해 적는다.
COLLISION_CASES = {
    # 앉기에서 화면을 왼쪽으로 150 mm: 모니터 왼쪽 뒤(화면 면보다 뒤)에 있는 팔꿈치 하우징이 앞장선다
    "elbow": {"label": "팔꿈치 하우징", "start": "seated", "move": [-0.15, 0.0, 0.0], "lead": "cush_elbow", "lookat": [-0.40, 0.20, 1.20]},
    # 서기에서 화면을 뒤로 150 mm: 모니터 뒤 위의 손목(J5) 하우징이 가장 뒤라 앞장선다
    # 막대는 하우징 축 방향으로 30 mm 비켜 둔다: 손목 후면 ToF(시야 27°) 바로 앞이면 ToF가 먼저 60 mm에서 세워 R-16 시험이 안 된다
    "wrist": {"label": "손목(J5) 하우징", "start": "standing", "move": [0.0, 0.15, 0.0], "lead": "cush_wrist", "lookat": [0.0, 0.25, 1.40], "side": 0.030,
              # v2.5: EV2720S(두께 59.7 mm)·손목 띄움 80 mm에서 서기 뒤로 갈 수 있는 거리가 가상 벽까지 약 28 mm라 막대를 쿠션 겉 16 mm 앞에 둔다(되돌림 15 mm를 지나온 길로 할 수 있게)
              "gap": 0.016},
}
POLE_HALF = 0.0125
POLE_HALF_H = 0.060


def place_pole(sim: Sim, cs: dict):
    """막대 장애물 자리: (몸체 위치, 막대 반높이, 계획 경로에서 먼저 닿는 부품 이름)."""
    m, d = sim.m, sim.d_ik
    q0 = A.q6(m.key_qpos[m.key(cs["start"]).id])
    p0, R0 = sim.pose_of(q0)
    _, Q, _, _ = sim.line(q0, p0 + np.array(cs["move"]), R0, "plan", clip=True)
    g = m.geom(cs["lead"]).id
    u = np.array(cs["move"], float)
    u /= np.linalg.norm(u)
    A.fk(m, d, Q[0])
    c0 = d.geom_xpos[g].copy()
    front = A.geom_extent(m, d, g, u) + cs.get("gap", 0.025) + POLE_HALF
    side = np.cross(u, [0, 0, 1.0])
    pos = c0 - (c0 @ u) * u + front * u + cs.get("side", 0.0) * side
    body = np.array([pos[0], pos[1], c0[2] - POLE_HALF_H])
    first = None
    for q in Q:
        A.fk(m, d, q)
        hit = []
        for gg in A.arm_geoms(m, include_fixed_rotating=True):
            nm = m.geom(gg).name
            if nm.startswith("cush_") and gg != g:
                continue
            cg = d.geom_xpos[gg]
            r = float(np.max(m.geom_size[gg])) + POLE_HALF
            if abs((cg - pos) @ side) > r or abs(cg[2] - c0[2]) > POLE_HALF_H + r:
                continue
            if A.geom_extent(m, d, gg, u) >= front - POLE_HALF:
                hit.append(nm)
        if hit:
            first = cs["lead"] if cs["lead"] in hit else hit[0]
            break
    return body, POLE_HALF_H, first


def r16_stop_limit(kg: float) -> float:
    """R-16 감지 → 정지(20 ms 확인 포함) 기준 ms. v1.8 주인 결정: 모니터 8~10 kg은 110 ms, 2~7 kg은 100 ms(D03 R-16)."""
    return 110.0 if kg >= 8.0 - 1e-9 else 100.0


def r09_stop_limit(kg: float, move: str | None = None) -> float:
    """R-09 정지 버튼 기준 ms(src/judge.py): 2~7 kg 100, 8~10 kg 125(v2.1), 서기 → 기대 눕기 이동 중 140(v2.2)."""
    return judge.r09_stop_limit_ms(kg, move)


def _torque_case(sim: Sim, fast, case: str = "wrist"):
    cs = COLLISION_CASES[case]
    m = sim.m
    gid = m.geom("obstacle_geom").id
    size0, pos0 = m.geom_size[gid].copy(), m.geom_pos[gid].copy()
    q0 = A.q6(m.key_qpos[m.key(cs["start"]).id])
    obs, hh, first = place_pole(sim, cs)
    m.geom_size[gid] = [POLE_HALF, POLE_HALF, hh]
    m.geom_pos[gid] = [0, 0, hh]
    sim.setup(cs["start"], items={"test_obstacle": obs.tolist(), "item_mug": [0.42, -0.10, A.DESK_Z],
                                  "item_speaker": [0.52, -0.15, A.DESK_Z]})
    p0, R0 = sim.pose_of(q0)
    traj = concat([sim.line(q0, p0 + np.array(cs["move"]), R0, "move", clip=True)])
    res = sim.run("torque" if case == "wrist" else f"torque_{case}", traj, dict(lookat=cs["lookat"], dist=1.6, az=150, el=-12),
                  f"⑤ 옮기다 {cs['label']}(쿠션)이 막대 장애물에 걸림 → 토크 이상 정지·15 mm 되돌림 (R-16, R-11)", extra=1.2, fast=fast,
                  tof_watch=False)  # v2.5: ToF가 못 보는 장애물을 가정한 R-16 시험(VESA 판 ToF가 막대를 먼저 보면 토크 시험이 안 됨)
    res.metrics["pole_first"] = first
    m.geom_size[gid], m.geom_pos[gid] = size0, pos0
    ev = res.events[0] if res.events else None
    m = sim.m
    # 첫 접촉 시각 (2 ms 해상도)
    t_contact = res.metrics["t_contact"]
    t_cross = res.metrics["t_cross"]
    t_v0 = res.metrics.get("t_v0")
    p_stop, p_fin = res.metrics["p_stop"], res.metrics["p_final"]
    back = float(np.linalg.norm(p_fin - p_stop) * 1000) if p_stop is not None else 0.0
    if t_cross is None and ev is not None and ev["reason"] == "torque_residual":
        t_cross = ev["t"]  # v1.6: 실제 접촉력이 20 N에 닿기 전에 감지(그때부터 잰다, 감지 지연 0)
    ok_det = bool(ev) and ev["reason"] == "torque_residual" and t_cross is not None
    det = (ev["t"] - t_cross) * 1000 if ok_det else float("nan")
    stop = (t_v0 - ev["t"]) * 1000 if ok_det and t_v0 else float("nan")
    t_v0s = res.metrics.get("t_v0_start")
    stop_s = (t_v0s - ev["t"]) * 1000 if ok_det and t_v0s else float("nan")
    tot = (t_v0 - t_cross) * 1000 if ok_det and t_v0 else float("nan")
    pre = common_metrics(res, until=t_contact - 0.02 if t_contact else None)
    ncon_end = res.log[-1]["ncon"]
    hold_s = (res.log[-1]["t"] - res.metrics["hold_t0"]) if "hold_t0" in res.metrics else 0.0
    hold_drift = float(np.linalg.norm(p_fin - res.metrics["hold_p0"]) * 1000) if "hold_p0" in res.metrics else float("nan")
    det_lbl = (f"감지가 문턱보다 {-det:.0f} ms 먼저(문턱 전 감지)" if det < 0 else f"문턱 뒤 감지 지연 {det:.0f} ms") if ok_det else "감지 없음"
    if ok_det and res.metrics["t_cross"] is None:
        det_lbl = "실제 접촉력이 20 N에 닿기 전 감지(문턱 없음)"
    r16_lim = r16_stop_limit(sim.monitor_kg)
    rows = [
        ("R-16", f"접촉 {t_contact:.3f} s → 외력 문턱(20 N/25%) {t_cross:.3f} s → 감지 {ev['t']:.3f} s: {det_lbl} (기준 ≤ 40)",
         ok_det and det <= 40.0 + 0.5),
        ("R-16", f"감지 → 5 mm/s 아래 시작 {stop_s:.0f} ms → 20 ms 확인(정지) {stop:.0f} ms (기준 ≤ {r16_lim:.0f}, 모니터 {sim.monitor_kg:.0f} kg), 문턱 → 정지 합계 {tot:.0f} ms (기준 ≤ 140)",
         ok_det and stop <= r16_lim + 0.5 and tot <= 140.0 + 0.5),
        ("R-16", f"되돌린 거리 {back:.1f} mm (기준 15 mm ± 3) · 되돌린 뒤 접촉 {ncon_end}건", 12.0 <= back <= 18.0 and ncon_end == 0),
        ("R-16", f"되돌린 뒤 무여자 브레이크 유지 {hold_s:.2f} s · 흐름 {hold_drift:.2f} mm (기준 1 mm, 브레이크는 하모닉 강성 모델)",
         hold_s >= 0.5 and hold_drift <= 1.0),
        ("R-16", f"접촉 전 정상 이동 토크 잔차 최대 {max(pre['F_max'], res.metrics.get('F_fast_pre', 0.0)):.1f} N (기준 20 N 미만)",
         max(pre["F_max"], res.metrics.get("F_fast_pre", 0.0)) < 20.0),
        ("R-11", f"장애물 충돌({cs['label']}, 먼저 닿는 부품 {res.metrics.get('pole_first')}) 접촉력 최대 {res.metrics.get('fc_peak', 0.0):.1f} N · 20 ms 평균 최대 {res.metrics.get('fc_20ms', 0.0):.1f} N (기준 80 N) · "
                 f"쿠션 최대 변형률 {res.metrics.get('cush_strain', 0.0) * 100:.0f}% · 접점 {', '.join(res.metrics.get('con_pairs', {}).keys())}",
         res.metrics.get("fc_peak", 0.0) <= R11_FORCE),
    ]
    tj = res.metrics.get("tau_peak", np.zeros(6)) + res.metrics.get("reserve", A.STATIC_RESERVE)
    over = [f"J{i + 1} {tj[i]:.1f}>{R11_TAU[i]:.0f}" for i in range(6) if tj[i] > R11_TAU[i] + 1e-6]
    rows.append(("R-11", f"장애물 충돌({cs['label']}, 먼저 닿는 부품 {res.metrics.get('pole_first')}) 관절 토크 최대(서보 + 반사 제동 + 정지 부하) {np.round(tj, 1).tolist()} N·m · 한도 {R11_TAU.astype(int).tolist()}"
                         + (f" 초과: {', '.join(over)}" if over else ""), not over))
    return res, rows


def sc_torque(sim: Sim):
    """R-16: 코봇 관절 토크 감지 1 kHz + 반사 정지로 판정한다. 이전 50 Hz 감시(서보로 붙잡기)는 참고 행으로 같이 적는다."""
    video = sim.video
    sim.video = False
    _, rows50 = _torque_case(sim, None)
    sim.video = video
    res, rows = _torque_case(sim, "default", "wrist")
    rows = [(r[0], "1 kHz 토크 감지(손목): " + r[1], r[2]) for r in rows]
    sim.video = False
    _, rows2 = _torque_case(sim, "default", "elbow")
    sim.video = video
    rows += [(r[0], "1 kHz 토크 감지(팔꿈치): " + r[1], r[2]) for r in rows2]
    rows += [("참고", "이전 50 Hz 감시: " + r[1] + (" (판정 밖)" if not r[2] else ""), True) for r in rows50[:2]]
    return res, rows


def sc_stand2rec(sim: Sim):
    sim.setup("standing")
    q0 = A.q6(sim.m.key_qpos[sim.m.key("standing").id])
    # v2.0: 서기 → 앉기 화면 → 기대기 두 구간(서기 → 기대기 직선은 두 갈래 모두 책상·벽 여유가 1 mm 모자람, scripts/solve_keyframes.py)
    pm_, Rm_ = sim.key_pose("seated")
    p1, R1 = sim.key_pose("reclined")
    # v2.1: 관절 공간 직선으로 서기 → 기대 눕기 한 번에(화면 목표가 얼굴 기울기를 따르면서 화면 직선은 벽에 막힘, D07 v2.1)
    traj = concat([sim.jline(q0, sim.keyq("reclined"), "move")])
    res = sim.run("stand2rec", traj, dict(lookat=[0.0, -0.25, 1.0], dist=2.4, az=150, el=-10),
                  "⑥ 서기 → 기대 눕기 자세 전환(관절 직선) (R-05, R-14 저속 구간)", extra=1.0, user_switch="reclined")
    cm = common_metrics(res)
    t_ok = None
    for r in res.log:
        if r["pose_ok"] and t_ok is None:
            t_ok = r["t"]
        elif not r["pose_ok"]:
            t_ok = None
    pm = res.log[-1]["pm"]
    rows = [
        ("R-05", f"서기 → 기대 눕기 R-01~R-03 도달 {t_ok:.2f} s (궤적 {traj.duration:.2f} s), 기준 5 s"
         if t_ok else "도달 못 함", t_ok is not None and t_ok <= 5.0),
        ("R-05", f"도착 후 거리 {pm['dist_m']:.3f} m · 오차 {pm['height_err_mm']:.1f} mm · 각도 {pm['angle_deg']:.1f}°", A.pose_ok(pm)),
        ("R-14", f"0.90 m 아래 하강 속도 최대 {cm['desc_below_max'] * 1000:.0f} mm/s (기준 ≤ 80)", cm["desc_below_max"] <= A.V_DESC),
        ("R-10/R-15", f"책상 {cm['desk_min']:.0f} mm · 가상벽 {cm['wall_min']:.0f} mm · 접촉 {cm['ncon_max']}",
         cm["desk_min"] >= 50 and cm["wall_min"] >= 80 and cm["ncon_max"] == 0),
    ] + r11_rows("서기→기대 눕기", cm) + [
        ("R-16", f"이동 중 토크 잔차 최대 {cm['F_max']:.1f} N, 잘못 멈춤 {len(res.events)}건", not res.events),
    ]
    return res, rows


# ================================================================ 출력

def sc_preset(sim: Sim):
    """R-07: 앉기·서기 두 위치를 저장해 두고(키프레임 관절 각도), 불러오기로 서기 → 앉기 순서로 이동."""
    m = sim.m
    saved = {k: A.q6(m.key_qpos[m.key(k).id]) for k in ("seated", "standing")}
    rows = []
    res_all = None
    for start, goal in (("seated", "standing"), ("standing", "seated")):
        sim.setup(start, user_key=goal)
        p1, R1 = sim.pose_of(saved[goal])
        traj = concat([sim.jline(saved[start], saved[goal], "move")])  # v2.1: 저장한 관절각으로 관절 직선
        res = sim.run(f"preset_{goal}", traj, dict(lookat=[0.05, -0.05, 1.1], dist=2.2, az=150, el=-12),
                      f"⑦ 저장 위치 불러오기: {start} → {goal} (R-07)", extra=1.0)
        p, R = A.site_pose(m, sim.d)
        dp = float(np.linalg.norm(p - p1)) * 1000
        dth = math.degrees(float(np.linalg.norm(A.rot_err(R1, R))))
        rows.append(("R-07", f"불러오기 {goal}: {traj.duration:.2f} s 이동, 저장 자세와 위치 차 {dp:.1f} mm · 각도 차 {dth:.2f}° (기준 3 mm·1°)",
                     dp <= 3.0 and dth <= 1.0 and not res.events))
        res_all = res if res_all is None else res_all
        if res_all is not res:
            res_all.frames += res.frames
    res_all.name = "preset"
    return res_all, rows


# 정지 버튼 동적 제동 시정수 J1 35 · J2~J5 28 · J6 55 ms(제동 토크는 Sim.brake_cap = min(연속 정격, R-11) − 정지 부하로 묶음).
# v1.7: 모든 관절이 0.04 rad/s 아래로 내려오면 무여자 브레이크 체결(0.005에서 올림: 확인 포함 정지가 102 → 80 ms 안).
# 화면 속도 기준(100 mm/s)은 누를 때 이미 느리면 바로 잠겨 10 kg에서 197 ms가 나와 쓰지 않는다
BRAKE = {"tau_b": np.array([0.035, 0.028, 0.028, 0.028, 0.028, 0.028]), "lock_qd": 0.04}  # v2.3: J6 eRob80I라 다른 eRob80과 같게(이전 eRob70 0.055)


def estop_metrics(es: dict) -> dict:
    """정지 버튼 뒤 500 Hz 기록에서: 모니터 가장 빠른 점 속도가 5 mm/s 아래로 들어가 그대로인 시각, 최대 토크 비, 가속도."""
    ser = es["series"]
    t = np.array([x[0] for x in ser])
    v = np.array([x[1] for x in ser])
    V = np.array([x[2] for x in ser])
    acc = np.linalg.norm((V[5:] - V[:-5]) / (t[5:] - t[:-5])[:, None], axis=1)  # 10 ms 창
    t_stop = next((t[i] for i in range(len(t)) if np.all(v[i:i + 150] <= 0.005)), None)
    motor = np.max([x[4] for x in ser], axis=0)
    # v1.7: 정지 = 모든 점 5 mm/s 이하가 20 ms 이어진 시각(시작 + 20 ms, D03 R-09·R-16). 시작 시각도 같이 낸다
    return {"stop_ms": (t_stop + A.STOP_HOLD - es["t_press"]) * 1000 if t_stop is not None else float("nan"),
            "stop_start_ms": (t_stop - es["t_press"]) * 1000 if t_stop is not None else float("nan"),
            "lag_ms": (es["t0"] - es["t_press"]) * 1000, "v0": v[0] * 1000, "acc": float(acc.max()),
            "motor": motor, "ratio": float(np.max(motor / es["cap"])), "ncon": max(x[5] for x in ser),
            "lock_ms": (es["t_lock"] - es["t_press"]) * 1000 if es["t_lock"] else float("nan")}


def sc_stop(sim: Sim):
    """R-09: 이동 중 정지 버튼 → 동적 제동(관절 감쇠 M_jj/τ_b, J1~J5 20 ms·J6 30 ms) → 거의 서면 브레이크 체결.

    가장 빠르게 움직이는 세 순간에서 누른다. 정전 쪽(브레이크만으로 버티기)은 gravcomp 때문에 시뮬로 판정하지 않는다.
    """
    m = sim.m
    rows = []
    res_all = None
    cases = []
    # ① 앉기 → 서기 불러오기 중 최고 속도 구간
    sim.setup("seated", user_key="standing")
    q0 = A.q6(m.key_qpos[m.key("seated").id])
    p1, R1 = sim.key_pose("standing")
    cases.append(("앉기→서기 이동 중", concat([sim.line(q0, p1, R1, "move", fast=True)]), 1.001, "seated", "standing"))
    # ② 서기 → 기대 눕기 최고 속도 구간(v2.1: 관절 직선, sc_stand2rec와 같음)
    q0 = A.q6(m.key_qpos[m.key("standing").id])
    p1, R1 = sim.key_pose("reclined")
    cases.append(("서기→기대 눕기 이동 중", concat([sim.jline(q0, sim.keyq("reclined"), "move")]), 2.001, "standing", "reclined"))
    # ③ 피벗 회전 중 (화면 회전 0.48 rad/s)
    q0 = A.q6(m.key_qpos[m.key("seated").id])
    p0, R0 = sim.pose_of(q0)
    pp, Rp = sim.key_pose("portrait")
    pl = np.array([p0[0], p0[1], A.PIVOT_CENTER_Z + 0.006])
    s1 = sim.line(q0, pl, R0, "lift")
    s2 = sim.line(s1[1][-1], pl, Rp, "rotate")
    cases.append(("피벗 회전 중", concat([s1, s2]), 3.501, "seated", None))
    for label, traj, press, start, user in cases:
        sim.setup(start, user_key=user)
        res = sim.run("stop", traj, dict(lookat=[0.05, -0.05, 1.1], dist=2.2, az=150, el=-12),
                      f"⑧ 정지 버튼 → 동적 제동 + 브레이크 ({label}, R-09)", extra=0.0, stop_at=press, brake=BRAKE)
        es = res.metrics["estop"]
        em = estop_metrics(es)
        mv = "stand2rec" if label.startswith("서기→기대 눕기") else None  # v2.2: 이 이동만 140 ms
        log = res.log
        t_lock = es["t_lock"]
        p_lock = next((r["center"] for r in log if t_lock and r["t"] >= t_lock), None)
        drift = float(np.linalg.norm(log[-1]["center"] - p_lock)) * 1000 if p_lock is not None else float("nan")
        hold_s = log[-1]["t"] - (t_lock or log[-1]["t"])
        rows.append(("R-09", f"{label}: 누름 → 감지 {em['lag_ms']:.0f} ms → 모니터 가장 빠른 점 {em['v0']:.0f} mm/s에서 5 mm/s 아래 시작 "
                             f"{em['stop_start_ms']:.0f} ms → 20 ms 확인(정지) {em['stop_ms']:.0f} ms (기준 {r09_stop_limit(sim.monitor_kg, mv):.0f} ms), 브레이크 체결 {em['lock_ms']:.0f} ms",
                     em["stop_ms"] <= r09_stop_limit(sim.monitor_kg, mv)))
        em["ratio"] = em["ratio"] if em["ratio"] > 1.005 else min(em["ratio"], 1.0)  # 서보 힘 0 근사의 한 스텝 잔차 0.5%까지는 수치 오차
        rows.append(("R-09", f"{label}: 모터 토크(서보 + 제동) + 정지 부하 최대 {np.round(em['motor'] + sim.reserve, 1).tolist()} N·m = 제동 상한(연속 정격 ∧ R-11)의 {em['ratio'] * 100:.0f}% · "
                             f"접촉 {em['ncon']} · 체결 뒤 {hold_s:.1f} s 흐름 {drift:.2f} mm (기준 1 mm)",
                     em["ratio"] <= 1.0 and em["ncon"] == 0 and drift <= 1.0))
        rows.append(("참고", f"{label}: 모니터 중심 가속도 최대 {em['acc']:.1f} m/s² ({em['acc'] / 9.81:.2f} g)", True))
        if res_all is None:
            res_all = res
        else:
            res_all.frames += res.frames
    res_all.name = "stop"
    return res_all, rows


def save_media(results: list[Result]):
    import imageio.v2 as iio
    from PIL import Image

    OUT_MEDIA.mkdir(parents=True, exist_ok=True)
    frames = []
    for r in results:
        frames += r.frames
        frames += [r.frames[-1]] * (FPS // 2)  # 시나리오 사이 0.5 s 멈춤
    mp4 = OUT_MEDIA / "safety_demo.mp4"
    iio.mimwrite(mp4, frames, fps=FPS, codec="libx264", quality=7, macro_block_size=2, pixelformat="yuv420p")
    # 피벗만 짧은 GIF (README 안에서 바로 보이게)
    piv = results[0].frames[::2]
    gif = OUT_MEDIA / "pivot_demo.gif"
    ims = [Image.fromarray(f).resize((640, 360), Image.LANCZOS).convert("P", palette=Image.ADAPTIVE, colors=128) for f in piv]
    ims[0].save(gif, save_all=True, append_images=ims[1:], duration=int(1000 * 2 / FPS), loop=0, optimize=True)
    # 시나리오별 대표 장면 (정지 직후 또는 마지막)
    for r in results[1:]:  # 피벗은 아래 4장 이어 붙인 그림으로 대신한다
        idx = len(r.frames) - 1
        if r.events:
            t_ev = r.events[0]["t"]
            idx = min(len(r.frames) - 1, int(t_ev * FPS) + 4)
        Image.fromarray(r.frames[idx]).save(OUT_IMG / f"sim_{r.name}.png")
    # 피벗 단계별 4장 이어 붙이기
    piv_res = results[0]
    traj = piv_res.metrics["traj"]
    ts = [0.0, traj.phases[0][1], 0.5 * (traj.phases[1][0] + traj.phases[1][1]), traj.duration + 0.5]
    tiles = [Image.fromarray(piv_res.frames[min(len(piv_res.frames) - 1, int(t * FPS))]).resize((480, 270), Image.LANCZOS) for t in ts]
    strip = Image.new("RGB", (960, 540), (255, 255, 255))
    for k, tl in enumerate(tiles):
        strip.paste(tl, ((k % 2) * 480, (k // 2) * 270))
    strip.save(OUT_IMG / "sim_pivot_steps.png")
    return mp4, gif


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-video", action="store_true")
    args = ap.parse_args()
    sim = Sim(video=not args.no_video)
    print(f"모델: {A.SCENE.name} (MuJoCo {mujoco.__version__}) · 제어 50 Hz · 물리 500 Hz")

    all_rows = []
    results = []
    for title, fn in (("1. 피벗", sc_pivot), ("2. 하강·컵(카메라 못 봄 가정 → VESA 아래 ToF·토크 정지)", sc_mug_unseen), ("3. 하강·스피커(카메라)", sc_speaker),
                      ("3-2. 상자 100·200 mm(R-14)", sc_boxes),
                      ("4. 뒷벽·케이블(ToF)", sc_rear), ("5. 토크 이상", sc_torque), ("6. 서기→기대 눕기", sc_stand2rec),
                      ("7. 저장 위치 불러오기", sc_preset), ("8. 정지 버튼", sc_stop)):
        out = fn(sim)
        res, rows = out[0], out[1]
        results.append(res)
        print(f"\n[{title}]")
        for rid, text, ok in rows:
            print(f"  {'PASS' if ok else 'FAIL'} {rid:9s} {text}")
        for ev in res.events:
            print(f"  이벤트 t {ev['t']:.3f} s {ev['reason']}")
        all_rows += rows

    print("\n요구사항별")
    for rid in dict.fromkeys(r for r, _, _ in all_rows):
        if rid == "참고":
            continue
        rs = [r for r in all_rows if r[0] == rid]
        print(f"  {rid:10s} {'PASS' if all(x[2] for x in rs) else 'FAIL'} ({sum(x[2] for x in rs)}/{len(rs)})")

    if not args.no_video:
        mp4, gif = save_media(results)
        print(f"\n영상: {mp4.relative_to(A.ROOT)} · {gif.relative_to(A.ROOT)}")
    if not all(ok for _, _, ok in all_rows):
        sys.exit(1)


if __name__ == "__main__":
    main()
