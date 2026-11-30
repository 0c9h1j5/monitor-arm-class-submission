"""D07 장면 v4 움직임 시험: 피벗 순서, 하강 근접 정지, 뒷벽 근접 정지, 토크 이상 정지·되돌림, 자세 전환 시간.

시나리오 (각각 한 번씩):
  1. pivot     가로 → 세로 피벗: 상승 → 회전 → 하강 (R-06, R-13, R-14 저속, R-10/R-15 여유)
  2. tof_mug   하강 중 모니터 아래 컵 → 하단 ToF 40 mm 정지 (R-14, 카메라 정보는 끈 상태)
  3. speaker   모니터 아래 스피커(150 mm)를 베이스 카메라가 봄 → 0.90 m에서 멈춤 (R-14)
  4. rear      뒤로 물리기 → 벽 앞 케이블 막대를 후면 ToF가 60 mm에서 잡아 정지 (R-15)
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
import math
import sys
from dataclasses import dataclass, field

import mujoco
import numpy as np

import armlib as A

DT_CTRL = 0.02  # 50 Hz
# 코봇 관절 모듈 토크 감지(관절 토크 센서 또는 전류-토크 추정) 1 kHz, 3번 연속(3 ms) 확인, 토크 잡음 0.05 N·m.
# 감지하면 반사 정지(정지 버튼과 같은 동적 제동 M_jj/τ_b → 모니터 모든 점 15 mm/s 아래에서 무여자 브레이크 체결).
# 정지 판정은 R-09와 같이 모니터 모든 점(꼭짓점) 5 mm/s 이하가 20 ms 이어진 시각, 되돌림은 그 뒤. 물리 스텝도 1 ms로 돌린다
FAST = {"hz": 1000, "n": 3, "noise": 0.05, "reflex": True, "lock_v": 0.015, "ramp": 0.005}  # v1.5: 반사 동적 제동을 5 ms에 걸쳐 올림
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
        if video:
            self.r_main = mujoco.Renderer(m, 540, 960)
            self.r_clamp = mujoco.Renderer(m, 216, 384)
            self.opt = mujoco.MjvOption()
            self.opt.sitegroup[:] = 1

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

    # 무여자 브레이크 모델: 체결하면 관절을 강한 비틀림 스프링(하모닉 감속기 강성 급, 2e4 N·m/rad, 임계 감쇠)으로
    # 그 자리에 붙잡는다. 붙잡는 토크는 모듈 연속 정격의 1.5배까지(브레이크 유지 토크 가정)
    BRAKE_K = 2.0e4

    def brake_on(self, q_lock):
        m, d = self.m, self.d
        if getattr(self, "_gain0", None) is None:
            self._gain0 = (m.actuator_gainprm.copy(), m.actuator_biasprm.copy(), m.actuator_forcerange.copy())
        M = np.zeros((m.nv, m.nv))
        mujoco.mj_fullM(m, d, M)
        Mj = np.diag(A.JC.T @ M @ A.JC)
        for i in range(6):
            kp, kv = self.BRAKE_K, 2.0 * math.sqrt(self.BRAKE_K * Mj[i])
            m.actuator_gainprm[i, 0] = kp
            m.actuator_biasprm[i, 1:3] = [-kp, -kv]
            m.actuator_forcerange[i] = [-1.5 * A.RATED[i], 1.5 * A.RATED[i]]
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

    def line(self, q0, p1, R1, name, n=240, floor_z=None, clip=False):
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
        T, P, _ = A.time_parameterize(self.m, self.d_ik, Q, kg=self.monitor_kg)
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
        tau_c = tau_exp - tau_meas
        # 외력을 접촉 후보점 세 곳(화면 중심·머리 끝판·팔꿈치)에서 각각 추정해 가장 큰 값을 쓴다.
        # 데스커형은 접힌 자세에서 팔 방향 힘이 관절 토크에 작게 보여, 화면 중심 하나로만 추정하면 놓친다(D07)
        best = np.linalg.lstsq((jp @ A.JC).T, tau_c, rcond=None)[0]
        for bname in ("head_post", "j2_link"):
            jb = np.zeros((3, m.nv))
            mujoco.mj_jacBody(m, d, jb, None, m.body(bname).id)
            Fb = np.linalg.lstsq((jb @ A.JC).T, tau_c, rcond=None)[0]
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
            fast: dict | str | None = "default") -> Result:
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
        reflex_damp0 = None  # 감지 직후 동적 제동 중이면 원래 감쇠
        t_below = None  # 모니터 모든 점이 5 mm/s 아래로 들어온 시각
        fwin = []  # 접촉력 20 ms 창
        braked = False  # 반사 정지 뒤 브레이크 체결 여부
        d.qfrc_applied[:] = 0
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
        t_end = traj.duration + extra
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
            # 정지 버튼은 하드웨어 입력으로 500 Hz 서보 루프에서 바로 읽는다(지연 ≤ 2 ms)
            if brake is not None and mode == "track" and stop_at is not None and t >= stop_at and es is None:
                mode, t_mode, stop_reason = "estop", t, "stop_btn"
                M = np.zeros((m.nv, m.nv))
                mujoco.mj_fullM(m, d, M)
                tb = np.empty(m.nv)  # 관절별 제동 시정수(종속 관절은 J3 값)
                tb[A.ACT_DOF] = brake["tau_b"]
                tb[A.FOLLOW_DOF] = tb[A.LIFT_DOF]
                kd = np.diag(M) / tb
                es = {"t0": t, "t_press": stop_at, "kd": kd, "damp0": m.dof_damping.copy(),
                      "lock_qd": brake.get("lock_qd", 0.005), "q_lock": None, "t_lock": None,
                      "qd0": d.qvel.copy(), "series": []}
                m.dof_damping[:] = es["damp0"] + kd
                res.metrics["estop"] = es
                res.events.append({"t": t, "reason": "stop_btn", "tof_b": math.inf, "tof_r": math.inf, "F": 0.0})
            # 500 Hz 서보 명령
            if mode == "track":
                q_ref, qd_ref = traj.at(t)
                d.ctrl[:] = q_ref + self.ff * qd_ref
            elif mode == "halt":
                d.ctrl[:] = q_hold
            elif mode == "estop":
                # 동적 제동: 관절마다 감쇠 K_d = M_jj / tau_b (모터 단락·역기전력 제동, 적분기가 암시적으로 처리)
                # 서보는 위치를 붙잡지 않고(ctrl = 현재 자세) 감쇠만 남긴다. 모든 관절이 거의 서면 브레이크 체결
                if es["q_lock"] is None:
                    d.ctrl[:] = A.q6(d.qpos)
                    if np.max(np.abs(d.qvel)) < es["lock_qd"]:
                        es["q_lock"] = A.q6(d.qpos)
                        self.brake_on(es["q_lock"])  # 무여자 브레이크 체결(강한 비틀림 스프링 모델)
                        es["t_lock"] = t
                else:
                    d.ctrl[:] = es["q_lock"]
            elif mode == "retract":
                s = min(1.0, (t - t_mode) / 0.30)
                s = 0.5 - 0.5 * math.cos(math.pi * s)
                d.ctrl[:] = (1 - s) * q_hold + s * q_back
                if t - t_mode >= 0.30:
                    mode, t_mode = "brake", t
            elif mode == "brake":
                d.ctrl[:] = q_back
            mujoco.mj_step(m, d)
            step += 1
            # R-11: 실제 관절 토크(구동기) 최대와 팔·모니터 접촉력(법선, 접촉점 합) 최대·20 ms 평균 최대
            tau_now = np.abs(d.actuator_force)
            res.metrics["tau_peak"] = np.maximum(res.metrics.get("tau_peak", np.zeros(6)), tau_now)
            fc = 0.0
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
                motor = np.abs(d.actuator_force + A.JC.T @ (d.qfrc_damper + es["damp0"] * d.qvel))  # 서보 + 제동 감쇠 토크
                # 모니터 모든 점 속도: 패널 꼭짓점 8개를 직접 잰다(v1.4, 이전은 중심 + 각속도 × 0.354 근사)
                es["series"].append((d.time, A.screen_max_speed(m, d), v_vec.copy(),
                                     float(np.max(motor / A.TORQUE_LIMITS)), motor, int(d.ncon)))
            if t_contact is None and d.ncon > 0:
                t_contact = d.time
            # 실제 외력 문턱 넘은 순간 (판정 기준 시각, 2 ms 해상도)
            if torque_watch and t_cross is None and np.any(d.qfrc_constraint != 0):
                jp = np.zeros((3, m.nv))
                mujoco.mj_jacSite(m, d, jp, None, m.site("monitor_center").id)
                tc = A.JC.T @ d.qfrc_constraint  # 평행사변형 구속력은 여기서 상쇄된다
                Ft = np.linalg.lstsq((jp @ A.JC).T, tc, rcond=None)[0]
                if self.over(tc, Ft):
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
                            # 반사 정지: 서보로 감지 자리를 붙잡지 않고 정지 버튼과 같은 동적 제동(M_jj/τ_b)으로 세운다
                            M = np.zeros((m.nv, m.nv))
                            mujoco.mj_fullM(m, d, M)
                            tb = np.empty(m.nv)
                            tb[A.ACT_DOF] = fast.get("tau_b", BRAKE["tau_b"])
                            tb[A.FOLLOW_DOF] = tb[A.LIFT_DOF]
                            reflex_damp0 = m.dof_damping.copy()
                            reflex_add = np.diag(M) / tb
                            t_reflex = d.time
                            ramp = fast.get("ramp", 0.0)
                            m.dof_damping[:] = reflex_damp0 + (reflex_add if ramp <= 0 else 0.0)
                elif mode == "halt" and stop_reason == "torque_residual" and p_stop is None:
                    # R-16 정지 판정 = R-09와 같은 기준: 모니터 모든 점(꼭짓점) 5 mm/s 이하가 20 ms 이어짐. 되돌림은 그 뒤
                    sp = A.screen_max_speed(m, d)
                    if reflex_damp0 is not None and not braked and fast.get("ramp", 0.0) > 0:
                        # v1.5: 동적 제동을 ramp 동안 0 → 최대로 올린다(충돌 순간 감쇠가 계단처럼 들어가 접촉력이 튀지 않게)
                        m.dof_damping[:] = reflex_damp0 + reflex_add * min(1.0, (d.time - t_reflex) / fast["ramp"])
                    if reflex_damp0 is not None and not braked:
                        # 제동 중에는 지금 자리를 따라가고(밀지 않음), 모니터 모든 점이 lock_v 아래면 무여자 브레이크 체결.
                        # 브레이크는 관절을 거의 붙잡는 큰 감쇠(M_jj / 2 ms)로 모델링한다. 되돌림을 시작할 때 푼다
                        # v1.5: hold_detect면 서보 목표를 감지 순간 자리에 둔다(밀고 들어가지 않게 감지 자리로 당김 + 동적 제동)
                        if not fast.get("hold_detect"):
                            q_hold = A.q6(d.qpos)
                        if sp < fast.get("lock_v", 0.0):
                            m.dof_damping[:] = reflex_damp0
                            reflex_damp0 = None
                            q_hold = A.q6(d.qpos)
                            self.brake_on(q_hold)
                            braked = True
                    res.metrics["v_after"] = res.metrics.get("v_after", []) + [(d.time, sp)]
                    if sp <= A.STOP_V:
                        t_below = t_below if t_below is not None else d.time
                        if d.time - t_below >= A.STOP_HOLD - 1e-9:
                            p_stop = d.site_xpos[m.site("monitor_center").id].copy()
                            res.metrics["t_v0"] = t_below
                            res.metrics["v_at_stop"] = sp
                            q_back = self._back_along(traj, p_stop, retract_mm / 1000.0)
                            mode, t_mode = "retract", d.time
                            q_hold = A.q6(d.qpos)
                            if reflex_damp0 is not None:
                                m.dof_damping[:] = reflex_damp0
                                reflex_damp0 = None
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
            tof_b = math.inf
            for s in A.BOTTOM_TOFS:
                if d.site_xmat[m.site(s).id].reshape(3, 3)[2, 2] < -0.7:
                    tof_b = min(tof_b, A.tof_cone(m, d, s, self.arm))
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
                        res.metrics["t_v0"] = t_below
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
                "qd_max": float(np.max(np.abs(d.qvel))), "tau": d.actuator_force.copy(),
                "desk_mm": cl["desk_mm"], "wall_mm": cl["wall_mm"], "max_z": cl["max_z"],
                "ncon": int(d.ncon), "tof_b": tof_b, "tof_r": tof_r, "F": float(np.linalg.norm(F)),
                "pose_ok": A.pose_ok(pm), "pm": pm,
            }
            res.log.append(rec)
            last.update(tof_bottom=tof_b, tof_rear=tof_r, F=rec["F"])
            if self.video and tick % (50 // FPS) == 0:
                res.frames.append(self._frame(cam, title, rec, res.events))
        if es is not None:
            m.dof_damping[:] = es["damp0"]  # 다음 시나리오를 위해 원래 감쇠로
        m.opt.timestep = dt0
        self.brake_off()
        if reflex_damp0 is not None:
            m.dof_damping[:] = reflex_damp0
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
        acc = float(np.linalg.norm(traj.P[i] - p_stop))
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
            f"하단 ToF {tb} mm · 후면 ToF {tr} mm · 외력 추정 {rec['F']:.1f} N",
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
        "tau_ratio": max(float(np.max(np.abs(r["tau"]) / (A.PEAK - A.STATIC_RESERVE))) for r in log),  # 평소 이동: 가감속 최대 기준
        # R-11 관절 토크 = 구동기 토크 최대(물리 스텝마다) + 남는 정지 부하(스프링 오차·틸트 중력). D03 한도와 비교
        "tau_joint": res.metrics.get("tau_peak", np.zeros(6)) + A.STATIC_RESERVE,
        "fc_peak": res.metrics.get("fc_peak", 0.0),
        "fc_20ms": res.metrics.get("fc_20ms", 0.0),
    }


R11_TAU = np.array([45.0, 45.0, 60.0, 20.0, 20.0, 20.0])  # D03 R-11: 베이스·팔꿈치 45, 어깨(데스커형 J3 들어올림) 60, 손목 3축(J4~J6) 20 N·m
R11_FORCE = 80.0  # D03 R-11 말단 접촉력 N


def r11_rows(label: str, cm: dict) -> list:
    """R-11을 셋으로 나눠 판정: 속도, 관절 토크(D03 한도), 접촉력(80 N)."""
    tj = cm["tau_joint"]
    over = [f"J{i + 1} {tj[i]:.1f}>{R11_TAU[i]:.0f}" for i in range(6) if tj[i] > R11_TAU[i]]
    return [
        ("R-11", f"{label}: 화면 중심 속도 최대 {cm['v_max'] * 1000:.0f} mm/s(기준 150) · 관절 {cm['qd_max']:.2f} rad/s(기준 0.5)",
         cm["v_max"] <= A.V_LIN and cm["qd_max"] <= A.W_ANG),
        ("R-11", f"{label}: 관절 토크 최대(구동기 + 남는 정지 부하) {np.round(tj, 1).tolist()} N·m · D03 한도 {R11_TAU.astype(int).tolist()}"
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


def sc_tof_mug(sim: Sim):
    q_hi, _, _ = lowered_seated(sim, 1.00)
    q_lo, p_lo, R = lowered_seated(sim, 0.80)
    tof = site_world(sim, q_lo, "tof_bottom_l")
    sim.setup("seated", items={"item_mug": [tof[0], tof[1], A.DESK_Z]})
    sim.set_q(q_hi)
    traj = concat([sim.line(q_hi, p_lo, R, "descend")])
    res = sim.run("tof_mug", traj, dict(lookat=[-0.08, 0.08, 0.92], dist=1.25, az=25, el=-12),
                  "② 하강 중 모니터 아래 컵 → 하단 ToF 40 mm 정지 (R-14)", extra=0.8)
    ev = res.events[0] if res.events else None
    cm = common_metrics(res)
    mug_top = A.DESK_Z + 0.110
    gap_final = (res.log[-1]["min_z"] - mug_top) * 1000
    tof_final = res.log[-1]["tof_b"] * 1000
    rows = [
        ("R-14", f"정지 사유 {ev['reason'] if ev else '없음'} · 감지 시 하단 ToF {ev['tof_b'] * 1000:.0f} mm (기준 ≤ 40)" if ev else "정지 안 됨",
         bool(ev) and ev["reason"] == "obj_below"),
        ("R-14", f"정지 후 하단 ToF {tof_final:.0f} mm · 모니터 최저점–컵 윗면 {gap_final:.0f} mm · 접촉 {cm['ncon_max']}",
         cm["ncon_max"] == 0 and gap_final > 0),
        ("R-14", f"0.90 m 아래 하강 속도 최대 {cm['desc_below_max'] * 1000:.0f} mm/s (기준 ≤ 80)", cm["desc_below_max"] <= A.V_DESC),
    ]
    return res, rows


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
    ③ 서기(카메라가 아래팔에 가림, R-17 v1.3) 200 mm 상자 위로 하강 → 카메라 없이 하단 ToF 40 mm로 정지"""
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
    s1 = sim.line(q0, pl, R0, "lift")
    s2 = sim.line(s1[1][-1], pl, Rp, "rotate")
    floor2 = A.DESK_Z + 0.200 + 0.030
    s3 = sim.line(s2[1][-1], pp, Rp, "descend", floor_z=floor2)
    res = sim.run("box200", concat([s1, s2, s3]), dict(lookat=[0.05, -0.05, 1.05], dist=2.2, az=150, el=-12),
                  "③-3 200 mm 상자 위 세로 피벗: 회전 높이 50 mm 올림 (R-13, R-14)", extra=0.6)
    mid = [r for r in res.log if 1.0 < r["roll"] < 89.0]
    zmin = min(r["min_z"] for r in mid)
    cm = common_metrics(res)
    rows.append(("R-14", f"200 mm 상자 위 피벗: 회전 중심 {z_lift:.3f} m(기본 + 50 mm) · 회전 중 최저 z {zmin:.3f} m (기준 ≥ {floor2:.3f}) · "
                         f"하강 끝 {res.log[-1]['min_z']:.3f} m · 접촉 {cm['ncon_max']}",
                 zmin >= floor2 - 0.0005 and res.log[-1]["min_z"] >= floor2 - 0.0005 and cm["ncon_max"] == 0))
    res_all.frames += res.frames
    # ③ 서기: 카메라 가림 → 하단 ToF만
    sim.setup("standing")
    qs = A.q6(m.key_qpos[m.key("standing").id])
    ps, Rs = sim.pose_of(qs)
    A.fk(m, sim.d_ik, qs)
    tof = sim.d_ik.site_xpos[m.site("tof_bottom_r").id].copy()  # 오른쪽 하단 ToF 아래(왼쪽은 서기에서 평행사변형 막대가 낮게 지나감)
    # 상자는 ToF가 윗면 안쪽 10 mm에 오도록 사용자 쪽으로 50 mm, 오른쪽으로 20 mm 옮긴다
    # (서기에서 내려올 때 팔꿈치 하우징이 화면 뒤 (0.06, 0.12) → (0.20, 0.27) m로 쓸고 지나가므로 그 길을 비켜 둔다)
    sim.setup("standing", items={"item_box200": [tof[0] + 0.02, tof[1] - 0.05, A.DESK_Z]})
    vis = A.clamp_visibility(m, sim.d)
    traj = concat([sim.line(qs, ps + np.array([0, 0, -0.30]), Rs, "descend")])
    res = sim.run("box_stand", traj, dict(lookat=[0.0, 0.05, 1.1], dist=1.9, az=150, el=-10),
                  "③-4 서기, 카메라 가림 → 하단 ToF만으로 200 mm 상자 위에서 정지 (R-14, R-17)", extra=0.6)
    ev = res.events[0] if res.events else None
    cm = common_metrics(res)
    gap = (res.log[-1]["min_z"] - A.DESK_Z - 0.200) * 1000
    rows.append(("R-14", f"서기·카메라 가림(하단 {vis['bottom']}/5): 정지 사유 {ev['reason'] if ev else '없음'} · 감지 시 하단 ToF "
                         f"{(ev['tof_b'] * 1000 if ev else float('nan')):.0f} mm(기준 ≤ 40) · 정지 후 상자와 {gap:.0f} mm · 접촉 {cm['ncon_max']}",
                 bool(ev) and ev["reason"] == "obj_below" and gap > 0 and cm["ncon_max"] == 0))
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
    hx = float(sim.d_ik.xpos[sim.m.body("head_post").id][0])
    sim.setup("standing", items={"cable_rod": [hx, 0.388, 0.0]})
    dy = float(np.linalg.norm(seg[2][-1] - seg[2][0]))
    traj = concat([seg])
    res = sim.run("rear", traj, dict(lookat=[0.22, 0.30, 1.22], dist=1.45, az=140, el=-18),
                  "④ 뒤로 물리기 → 팔꿈치 뒤 케이블을 후면 ToF가 60 mm에서 잡음 (R-15)", extra=0.8)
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


def _torque_case(sim: Sim, fast):
    # v1.3: 앉기는 팔이 접혀 옆으로 20 mm밖에 못 가서(자기 여유·가상 벽), 팔을 편 기대 눕기에서 화면을 왼쪽으로 옮긴다.
    # 머리 끝판(x -0.36)이 앞장서 40 mm 뒤 책 더미에 걸린다. 컵·스피커는 오른쪽으로 치워 둔다
    sim.setup("reclined", items={"test_obstacle": [-0.50, -0.095, A.DESK_Z], "item_mug": [0.42, -0.10, A.DESK_Z],
                                 "item_speaker": [0.52, -0.15, A.DESK_Z]})
    q0 = A.q6(sim.m.key_qpos[sim.m.key("reclined").id])
    p0, R0 = sim.pose_of(q0)
    traj = concat([sim.line(q0, p0 + np.array([-0.15, 0, 0]), R0, "move", clip=True)])
    res = sim.run("torque", traj, dict(lookat=[-0.40, -0.10, 1.0], dist=1.6, az=150, el=-12),
                  "⑤ 옆으로 옮기다 머리 끝판이 책 더미에 걸림 → 토크 이상 정지·15 mm 되돌림 (R-16)", extra=1.2, fast=fast)
    ev = res.events[0] if res.events else None
    m = sim.m
    # 첫 접촉 시각 (2 ms 해상도)
    t_contact = res.metrics["t_contact"]
    t_cross = res.metrics["t_cross"]
    t_v0 = res.metrics.get("t_v0")
    p_stop, p_fin = res.metrics["p_stop"], res.metrics["p_final"]
    back = float(np.linalg.norm(p_fin - p_stop) * 1000) if p_stop is not None else 0.0
    ok_det = bool(ev) and ev["reason"] == "torque_residual" and t_cross is not None
    det = (ev["t"] - t_cross) * 1000 if ok_det else float("nan")
    stop = (t_v0 - ev["t"]) * 1000 if ok_det and t_v0 else float("nan")
    tot = (t_v0 - t_cross) * 1000 if ok_det and t_v0 else float("nan")
    pre = common_metrics(res, until=t_contact - 0.02 if t_contact else None)
    ncon_end = res.log[-1]["ncon"]
    rows = [
        ("R-16", f"접촉 {t_contact:.3f} s → 외력 문턱(20 N/25%) {t_cross:.3f} s → 감지 {ev['t']:.3f} s: 감지 지연 {det:.0f} ms (기준 ≤ 40)",
         ok_det and det <= 40.0 + 0.5),
        ("R-16", f"감지 → 속도 0 {stop:.0f} ms (기준 ≤ 100), 문턱 → 정지 합계 {tot:.0f} ms (기준 ≤ 140)",
         ok_det and stop <= 100.0 + 0.5 and tot <= 140.0 + 0.5),
        ("R-16", f"되돌린 거리 {back:.1f} mm (기준 15 mm ± 3) · 되돌린 뒤 접촉 {ncon_end}건", 12.0 <= back <= 18.0 and ncon_end == 0),
        ("R-16", f"접촉 전 정상 이동 토크 잔차 최대 {max(pre['F_max'], res.metrics.get('F_fast_pre', 0.0)):.1f} N (기준 20 N 미만)",
         max(pre["F_max"], res.metrics.get("F_fast_pre", 0.0)) < 20.0),
        ("R-11", f"책 더미 충돌 접촉력 최대 {res.metrics.get('fc_peak', 0.0):.1f} N · 20 ms 평균 최대 {res.metrics.get('fc_20ms', 0.0):.1f} N (기준 80 N, 접촉점은 머리 끝판)",
         res.metrics.get("fc_peak", 0.0) <= R11_FORCE),
    ]
    return res, rows


def sc_torque(sim: Sim):
    """R-16: 코봇 관절 토크 감지 1 kHz + 반사 정지로 판정한다. 이전 50 Hz 감시(서보로 붙잡기)는 참고 행으로 같이 적는다."""
    video = sim.video
    sim.video = False
    _, rows50 = _torque_case(sim, None)
    sim.video = video
    res, rows = _torque_case(sim, "default")
    rows = [(r[0], "1 kHz 토크 감지: " + r[1], r[2]) for r in rows]
    rows += [("참고", "이전 50 Hz 감시: " + r[1] + (" (FAIL)" if not r[2] else ""), True) for r in rows50[:2]]
    return res, rows


def sc_stand2rec(sim: Sim):
    sim.setup("standing")
    q0 = A.q6(sim.m.key_qpos[sim.m.key("standing").id])
    p1, R1 = sim.key_pose("reclined")
    traj = concat([sim.line(q0, p1, R1, "move")])
    res = sim.run("stand2rec", traj, dict(lookat=[0.0, -0.25, 1.0], dist=2.4, az=150, el=-10),
                  "⑥ 서기 → 기대 눕기 자세 전환 (R-05, R-14 저속 구간)", extra=1.0, user_switch="reclined")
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
        traj = concat([sim.line(saved[start], p1, R1, "move")])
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


# 동적 제동 시정수(v1.3 확정 모듈): J1 32 ms, J2~J5 28 ms, J6 40 ms. 제동 토크가 각 모듈 연속 정격 안에 들도록 늦췄다
# (J1 eRob80 31, J3 eRob90 52 - 스프링 오차 5.6, J6 eRob70 10 N·m). 0.005 rad/s 아래에서 브레이크 체결
BRAKE = {"tau_b": np.array([0.035, 0.028, 0.028, 0.028, 0.028, 0.055]), "lock_qd": 0.005}  # J1 32 → 35 ms(v1.5, 10 kg J1 연속 31 안), J6 40 → 55 ms(v1.4)


def estop_metrics(es: dict) -> dict:
    """정지 버튼 뒤 500 Hz 기록에서: 모니터 가장 빠른 점 속도가 5 mm/s 아래로 들어가 그대로인 시각, 최대 토크 비, 가속도."""
    ser = es["series"]
    t = np.array([x[0] for x in ser])
    v = np.array([x[1] for x in ser])
    V = np.array([x[2] for x in ser])
    acc = np.linalg.norm((V[5:] - V[:-5]) / (t[5:] - t[:-5])[:, None], axis=1)  # 10 ms 창
    t_stop = next((t[i] for i in range(len(t)) if np.all(v[i:i + 150] <= 0.005)), None)
    motor = np.max([x[4] for x in ser], axis=0)
    return {"stop_ms": (t_stop - es["t_press"]) * 1000 if t_stop is not None else float("nan"),
            "lag_ms": (es["t0"] - es["t_press"]) * 1000, "v0": v[0] * 1000, "acc": float(acc.max()),
            "motor": motor, "ratio": float(np.max(motor / A.TORQUE_LIMITS)), "ncon": max(x[5] for x in ser),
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
    cases.append(("앉기→서기 이동 중", concat([sim.line(q0, p1, R1, "move")]), 1.001, "seated", "standing"))
    # ② 서기 → 기대 눕기 최고 속도 구간
    q0 = A.q6(m.key_qpos[m.key("standing").id])
    p1, R1 = sim.key_pose("reclined")
    cases.append(("서기→기대 눕기 이동 중", concat([sim.line(q0, p1, R1, "move")]), 2.001, "standing", "reclined"))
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
        log = res.log
        t_lock = es["t_lock"]
        p_lock = next((r["center"] for r in log if t_lock and r["t"] >= t_lock), None)
        drift = float(np.linalg.norm(log[-1]["center"] - p_lock)) * 1000 if p_lock is not None else float("nan")
        hold_s = log[-1]["t"] - (t_lock or log[-1]["t"])
        rows.append(("R-09", f"{label}: 누름 → 감지 {em['lag_ms']:.0f} ms → 모니터 가장 빠른 점 {em['v0']:.0f} mm/s에서 5 mm/s 아래까지 "
                             f"{em['stop_ms']:.0f} ms (기준 100 ms), 브레이크 체결 {em['lock_ms']:.0f} ms",
                     em["stop_ms"] <= 100.0))
        rows.append(("R-09", f"{label}: 제동 토크 최대 {np.round(em['motor'], 1).tolist()} N·m = 상한의 {em['ratio'] * 100:.0f}% · "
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
    for title, fn in (("1. 피벗", sc_pivot), ("2. 하강·컵(ToF)", sc_tof_mug), ("3. 하강·스피커(카메라)", sc_speaker),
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
