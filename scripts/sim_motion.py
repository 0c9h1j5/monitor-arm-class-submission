"""움직임 영상: 앉기 → 기대 눕기를 모니터암이 따라가 맞추는 장면, 가로 → 세로 피벗 뒷면 시점.

- 사람 대역(머리·상체·허벅지·정강이·의자·등받이 mocap 6개)을 seated → reclined 키프레임 사이로
  3초 동안 실제로 기울인다. 카메라 판단 지연 0.5 s 뒤 팔이 기대 눕기 화면 자세로 따라간다.
- 화면에 6축 관절 이름·각도·각속도와 각 관절의 회전축(색 선)을 그려 어느 축이 도는지 보이게 한다.
- 앞쪽 대각선(demo_cam)과 모니터 뒤(rear_cam, 사용자 반대편) 두 시점을 같은 시뮬에서 같이 찍는다.
  뒷면 시점은 벽·가상 벽 표시·케이블 막대(group 2)를 숨기고 찍는다.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg \\
        python scripts/sim_motion.py
"""
from __future__ import annotations

import math
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

import armlib as A
import sim_safety as S
from render_scene import draw_tag, load_font

W, H = 1280, 720
FPS = 25
OUT_IMG = A.ROOT / "docs" / "img"
OUT_MEDIA = A.ROOT / "docs" / "media"

JOINTS = [
    ("j1_base_yaw", "J1 베이스 요", (230, 70, 60)),
    ("j2_shoulder_pitch", "J2 어깨 피치", (245, 150, 30)),
    ("j3_elbow_pitch", "J3 팔꿈치 피치", (225, 200, 40)),
    ("j4_wrist_yaw", "J4 손목 요", (60, 185, 90)),
    ("j5_wrist_pitch", "J5 손목 피치", (60, 140, 235)),
    ("j6_pivot_roll", "J6 피벗 롤", (165, 90, 220)),
]


def smoothstep(x: float) -> float:
    x = min(1.0, max(0.0, x))
    return x * x * (3 - 2 * x)


def slerp_q(q0, q1, s):
    q0 = np.asarray(q0, float)
    q1 = np.asarray(q1, float)
    if q0 @ q1 < 0:
        q1 = -q1
    ang = math.acos(min(1.0, float(q0 @ q1)))
    if ang < 1e-9:
        return q0
    q = (math.sin((1 - s) * ang) * q0 + math.sin(s * ang) * q1) / math.sin(ang)
    return q / np.linalg.norm(q)


class Recorder:
    def __init__(self, m: mujoco.MjModel, views: dict):
        self.m = m
        self.r = mujoco.Renderer(m, H, W)
        self.r_cl = mujoco.Renderer(m, 216, 384)
        self.views = views  # 이름 → (카메라, 벽 숨김 여부)
        self.frames = {k: [] for k in views}
        self.f_title = load_font(24)
        self.f = load_font(18)
        self.f_small = load_font(15)

    def opt(self, hide_wall: bool):
        o = mujoco.MjvOption()
        o.sitegroup[:] = 1
        o.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = 0
        if hide_wall:
            o.geomgroup[2] = 0
            o.sitegroup[2] = 0
        return o

    def grab(self, d: mujoco.MjData, title: str, lines: list[str]):
        m = self.m
        for name, (cam, hide) in self.views.items():
            self.r.update_scene(d, cam, self.opt(hide))
            im = Image.fromarray(self.r.render())
            dr = ImageDraw.Draw(im, "RGBA")
            self._axes(dr, d, cam)
            self._panel(dr, d)
            self._clamp_inset(im, d)
            view_ko = "모니터 뒤(사용자 반대편) 시점 · 벽·케이블 막대 숨김" if hide else "앞쪽 대각선 시점"
            draw_tag(dr, (16, 14), title, self.f_title)
            draw_tag(dr, (16, 56), view_ko, self.f_small)
            y = 92
            for ln in lines:
                draw_tag(dr, (16, y), ln, self.f)
                y += 34
            self.frames[name].append(np.asarray(im))

    def _axes(self, dr, d, cam):
        """관절마다 회전축을 ±축 길이 선으로, 관절 위치를 색 원으로 그린다. 손목 3축은 같은 점이라 고리 크기를 다르게."""
        m = self.m
        for k, (jn, _, col) in enumerate(JOINTS):
            j = m.joint(jn).id
            anchor = d.xanchor[j].copy()
            axis = d.xaxis[j].copy()
            L = 0.13 if k < 3 else 0.10
            p0 = A.project(m, d, cam, anchor - axis * L, res=(W, H))
            p1 = A.project(m, d, cam, anchor + axis * L, res=(W, H))
            pc = A.project(m, d, cam, anchor, res=(W, H))
            if p0 is None or p1 is None or pc is None:
                continue
            dr.line([tuple(p0), tuple(p1)], fill=col + (255,), width=5)
            r = 9 if k < 3 else 9 + 6 * (k - 3)
            dr.ellipse((pc[0] - r, pc[1] - r, pc[0] + r, pc[1] + r), outline=col + (255,), width=4)
            # 축 끝 화살촉 (회전 방향 기준인 +축 쪽)
            v = p1 - p0
            n = np.linalg.norm(v)
            if n > 1:
                v /= n
                q = np.array([-v[1], v[0]])
                tip = p1
                dr.polygon([tuple(tip), tuple(tip - 14 * v + 7 * q), tuple(tip - 14 * v - 7 * q)], fill=col + (255,))

    def _clamp_inset(self, im, d):
        """오른쪽 아래: 베이스 앞면 카메라(clamp_cam) 화면. 눈·목은 보이면 초록 원, 가리면 빨간 X (R-17)."""
        m = self.m
        self.r_cl.update_scene(d, "clamp_cam", self.opt(False))
        inset = Image.fromarray(self.r_cl.render())
        di = ImageDraw.Draw(inset, "RGBA")
        vis = A.clamp_visibility(m, d)
        sx = 384 / 1280
        for site, key in (("eye_left_site", "eye_left_site"), ("eye_right_site", "eye_right_site"), ("neck_right", "neck")):
            px = A.project(m, d, "clamp_cam", d.site_xpos[m.site(site).id])
            if not A.in_frame(px):
                continue
            x, y = px * sx
            if vis[key]:
                di.ellipse((x - 6, y - 6, x + 6, y + 6), outline=(40, 220, 90, 255), width=3)
            else:
                di.line([(x - 6, y - 6), (x + 6, y + 6)], fill=(235, 50, 50, 255), width=3)
                di.line([(x - 6, y + 6), (x + 6, y - 6)], fill=(235, 50, 50, 255), width=3)
        x0, y0 = W - 384 - 12, H - 216 - 12
        im.paste(inset, (x0, y0))
        dr = ImageDraw.Draw(im, "RGBA")
        dr.rectangle((x0 - 2, y0 - 2, x0 + 386, y0 + 218), outline=(255, 255, 255, 230), width=2)
        eyes = int(vis["eye_left_site"]) + int(vis["eye_right_site"])
        draw_tag(dr, (x0, y0 - 34), f"베이스 카메라: 모니터 하단 {vis['bottom']}/5 · 그 아래 {vis['below']}/5 · (참고 눈 {eyes}/2 · 목 {'O' if vis['neck'] else 'X'})", self.f_small)

    def _panel(self, dr, d):
        """오른쪽 위: 6축 이름·각도·각속도와 관절 범위 안 위치 막대."""
        m = self.m
        x0, y0, w = W - 372, 14, 358
        h = 40 + 46 * len(JOINTS)
        dr.rounded_rectangle((x0, y0, x0 + w, y0 + h), radius=10, fill=(18, 22, 28, 200))
        dr.text((x0 + 14, y0 + 10), "6축 관절 (각도 · 각속도)", font=self.f, fill=(255, 255, 255))
        for k, (jn, ko, col) in enumerate(JOINTS):
            j = m.joint(jn).id
            q = float(d.qpos[m.jnt_qposadr[j]])
            qd = float(d.qvel[m.jnt_dofadr[j]])
            y = y0 + 44 + 46 * k
            active = abs(qd) > 0.03
            dr.ellipse((x0 + 14, y + 4, x0 + 30, y + 20), fill=col + (255,))
            dr.text((x0 + 40, y), f"{ko}", font=self.f_small, fill=(255, 255, 255) if active else (175, 180, 188))
            dr.text((x0 + 40, y + 19), jn, font=self.f_small, fill=(150, 156, 166))
            dr.text((x0 + 200, y), f"{math.degrees(q):+7.1f}°", font=self.f, fill=(255, 255, 255))
            dr.text((x0 + 280, y + 2), f"{math.degrees(qd):+5.0f}°/s", font=self.f_small,
                    fill=col + (255,) if active else (150, 156, 166))
            lo, hi = m.jnt_range[j]
            bx0, bx1, by = x0 + 200, x0 + w - 14, y + 34
            dr.line([(bx0, by), (bx1, by)], fill=(90, 96, 106), width=3)
            px = bx0 + (q - lo) / (hi - lo) * (bx1 - bx0)
            dr.ellipse((px - 4, by - 4, px + 4, by + 4), fill=col + (255,))


def run_recline(sim: S.Sim) -> tuple[Recorder, dict]:
    m, d = sim.m, sim.d
    sim.setup("seated")
    ks, kr = m.key("seated").id, m.key("reclined").id
    mp0, mq0 = m.key_mpos[ks].reshape(-1, 3), m.key_mquat[ks].reshape(-1, 4)
    mp1, mq1 = m.key_mpos[kr].reshape(-1, 3), m.key_mquat[kr].reshape(-1, 4)
    q0 = A.q6(m.key_qpos[ks])
    p1, R1 = sim.key_pose("reclined")
    traj = S.concat([sim.jline(q0, sim.keyq("reclined"), "move", fast=False)])  # v2.1: 관절 직선(사람을 따라가는 속도는 기본)
    T_START, T_HUMAN, T_DELAY = 0.4, 3.0, 0.5  # 사람 움직임 시작, 걸리는 시간, 카메라 판단 지연
    t_arm = T_START + T_DELAY
    t_end = t_arm + traj.duration + 1.2
    rec = Recorder(m, {"front": ("demo_cam", False), "rear": ("rear_cam", True)})
    log = {"ncon": 0, "desk": 1e9, "wall": 1e9, "t_ok": None, "vis": []}
    step = 0
    while d.time < t_end:
        t = d.time
        s = smoothstep((t - T_START) / T_HUMAN)
        d.mocap_pos[:] = (1 - s) * mp0 + s * mp1
        for i in range(m.nmocap):
            d.mocap_quat[i] = slerp_q(mq0[i], mq1[i], s)
        q_ref, qd_ref = traj.at(t - t_arm)
        if t < t_arm:
            q_ref, qd_ref = q0, np.zeros(6)
        d.ctrl[:] = q_ref + sim.ff * qd_ref
        mujoco.mj_step(m, d)
        step += 1
        if step % 10:
            continue
        cl = A.clearances(m, d)
        pm = A.pose_metrics(m, d)
        log["ncon"] = max(log["ncon"], d.ncon)
        log["desk"] = min(log["desk"], cl["desk_mm"])
        log["wall"] = min(log["wall"], cl["wall_mm"])
        v = A.clamp_visibility(m, d)
        log["vis"].append((t, s, v))
        ok = A.pose_ok(pm) and s >= 1.0
        if ok and log["t_ok"] is None:
            log["t_ok"] = d.time
        elif not ok:
            log["t_ok"] = None
        if step % (500 // FPS) == 0:
            if t < T_START:
                phase = "앉아 있음"
            elif t < t_arm:
                phase = "사람이 기대기 시작 → 카메라 판단 중"
            elif t < t_arm + traj.duration:
                phase = "모니터암이 따라가는 중" if s < 1 else "사람은 다 기댐 · 모니터암 따라가는 중"
            else:
                phase = "맞춤 끝"
            rec.grab(d, "앉기 → 의자에 기대 눕기: 모니터암 따라가기", [
                f"t {t:4.1f} s · {phase}",
                f"사람 기울기 {s * 100:3.0f}% · 눈–화면 {pm['dist_m'] * 100:4.1f} cm · 각도차 {pm['angle_deg']:4.1f}°",
                f"높이 오차 {pm['height_err_mm']:5.1f} mm · 책상 여유 {cl['desk_mm']:3.0f} mm · 접촉 {d.ncon}",
            ])
    pm = A.pose_metrics(m, d)
    log.update(final=pm, t_start=T_START, t_human=T_HUMAN, t_arm=t_arm, traj=traj.duration)
    return rec, log


# ---------------------------------------------------------------------- 거북목 경고 (R-18, v1.3)
WARN_ON_MM, WARN_ON_S = 50.0, 3.0    # 머리 전방 이동(1초 이동 평균) 50 mm 이상이 3초 이어지고 팔이 따라가기 한계면 경고
WARN_OFF_MM, WARN_OFF_S = 30.0, 1.0  # 30 mm 안으로 1초 돌아오면 해제하고 정상 추종으로 복귀


def warn_banner(frame: np.ndarray, on: bool, fwd_mm: float) -> np.ndarray:
    im = Image.fromarray(frame)
    dr = ImageDraw.Draw(im)
    if on:
        dr.rectangle([0, H - 96, W, H], fill=(205, 40, 40))
        dr.text((30, H - 86), "거북목 자세입니다 · 고개를 뒤로 해 주세요", fill=(255, 255, 255), font=load_font(40))
        dr.text((30, H - 36), f"머리가 앉은 기준보다 {fwd_mm:.0f} mm 앞으로 · 모니터암은 벽·자기 여유 한계에서 멈춤 (화면 알림 + 짧은 알림음)",
                fill=(255, 235, 235), font=load_font(22))
    return np.asarray(im)


REALERT_S = 30.0  # 경고가 켜져 있는 동안 알림음을 다시 내는 간격


def run_turtle(sim: S.Sim, hold: float = 6.0, record: bool = True) -> tuple[Recorder, dict]:
    """앉기 → 고개를 앞으로(숙이기) → 5초 유지 → 되돌림. 팔은 숙이기 목표 쪽으로 따라가다 한계(lean_forward 키프레임)에서 멈추고,
    머리 전방 이동이 50 mm 이상 3초 이어지면 경고, 30 mm 안으로 1초 돌아오면 해제·앉기 위치로 복귀."""
    m, d = sim.m, sim.d
    sim.setup("seated")
    ks, kl = m.key("seated").id, m.key("lean_forward").id
    mp0, mq0 = m.key_mpos[ks].reshape(-1, 3), m.key_mquat[ks].reshape(-1, 4)
    mp1, mq1 = m.key_mpos[kl].reshape(-1, 3), m.key_mquat[kl].reshape(-1, 4)
    q_seat = A.q6(m.key_qpos[ks])
    p_hold, R_hold = sim.key_pose("lean_forward")
    p_seat, R_seat = sim.key_pose("seated")
    T0, T_IN, T_HOLD, T_OUT, DELAY = 0.4, 1.5, hold, 1.5, 0.5
    t_back_start = T0 + T_IN + T_HOLD
    t_end = t_back_start + T_OUT + 5.0
    rng = np.random.default_rng(5)
    eye0 = None
    hist = []  # (t, 측정 전방 이동 mm) 10 Hz
    traj, t_traj, mode = None, 0.0, "seated"
    warn, t_warn_on, t_warn_off, t_cond, t_rel, t_back_ok = False, None, None, None, None, None
    rec = Recorder(m, {"front": ("demo_cam", False), "rear": ("rear_cam", True)})
    log = {"ncon": 0, "wall": 1e9, "self": 1e9, "desk": 1e9, "fwd_max": 0.0, "events": [], "t_reached": None}
    t_beep = 0.0
    step = 0
    fwd_avg = 0.0
    while d.time < t_end:
        t = d.time
        s_in = smoothstep((t - T0) / T_IN)
        s_out = smoothstep((t - t_back_start) / T_OUT)
        s = s_in * (1 - s_out)
        d.mocap_pos[:] = (1 - s) * mp0 + s * mp1
        for i in range(m.nmocap):
            d.mocap_quat[i] = slerp_q(mq0[i], mq1[i], s)
        if traj is not None:
            q_ref, qd_ref = traj.at(t - t_traj)
        else:
            q_ref, qd_ref = (q_seat if mode == "seated" else A.q6(m.key_qpos[kl])), np.zeros(6)
        d.ctrl[:] = q_ref + sim.ff * qd_ref
        mujoco.mj_step(m, d)
        step += 1
        if step % 10:
            continue
        # ----- 50 Hz 감시 (웹캠 눈 위치 추정: 10 Hz, 잡음 σ 10 mm, 1초 이동 평균)
        eye = d.site_xpos[m.site("eye_center").id].copy()
        if eye0 is None:
            eye0 = eye.copy()
        if step % 50 == 0:
            hist.append((t, (eye[1] - eye0[1]) * 1000 + rng.normal(0, 10.0)))
            win = [v for tt, v in hist if tt > t - 1.0]
            fwd_avg = float(np.mean(win))
        log["fwd_max"] = max(log["fwd_max"], (eye[1] - eye0[1]) * 1000)
        if mode == "seated" and fwd_avg >= 20.0 and t > T0 + DELAY:
            traj = S.concat([sim.line(A.q6(d.qpos), p_hold, R_hold, "follow")])  # 숙이기 목표 쪽으로, 한계(정지 자세)까지만
            t_traj, mode = t, "follow"
        # 한계 도달 = 실제로 정지 자세에 닿아 섰을 때(화면 중심이 정지 자세에서 2 mm 안, 모니터 모든 점 5 mm/s 이하)
        c_now = d.site_xpos[m.site("monitor_center").id]
        at_limit = (mode == "follow" and float(np.linalg.norm(c_now - p_hold)) <= 0.002
                    and A.screen_max_speed(m, d) <= A.STOP_V)
        if at_limit and log.get("t_reached") is None:
            log["t_reached"] = t
        if not warn:
            if at_limit and fwd_avg >= WARN_ON_MM:
                t_cond = t_cond if t_cond is not None else t
                if t - t_cond >= WARN_ON_S:
                    warn, t_warn_on = True, t
                    log["events"].append(("경고 켜짐(화면 알림)", t))
                    log["events"].append(("알림음", t))
                    t_beep = t
            else:
                t_cond = None
        else:
            if fwd_avg < WARN_OFF_MM:
                t_rel = t_rel if t_rel is not None else t
                if t - t_rel >= WARN_OFF_S:
                    warn, t_warn_off = False, t
                    log["events"].append(("경고 꺼짐", t))
                    traj = S.concat([sim.line(A.q6(d.qpos), p_seat, R_seat, "back")])
                    t_traj, mode = t, "back"
            else:
                t_rel = None
            if warn and t - t_beep >= REALERT_S:
                t_beep = t
                log["events"].append(("알림음(다시)", t))
        cl = A.clearances(m, d)
        pm = A.pose_metrics(m, d)
        log["ncon"] = max(log["ncon"], d.ncon)
        log["wall"] = min(log["wall"], cl["wall_mm"])
        log["desk"] = min(log["desk"], cl["desk_mm"])
        log["self"] = min(log["self"], A.self_clearance(m, d) * 1000)
        if mode == "back" and t - t_traj >= traj.duration and t_back_ok is None and A.pose_ok(pm):
            t_back_ok = t
        if at_limit and "hold_pm" not in log:
            log["hold_pm"] = pm
        if record and step % (500 // FPS) == 0:
            phase = {"seated": "앉아 있음", "follow": "고개를 내밂 → 따라가다 벽·자기 여유 한계에서 멈춤", "back": "고개를 되돌림 → 정상 추종 복귀"}[mode]
            rec.grab(d, "숙이기(거북목) → 한계에서 멈추고 경고 → 되돌리면 복귀 (R-18)", [
                f"t {t:4.1f} s · {phase}",
                f"머리 전방 이동(1초 평균) {fwd_avg:4.0f} mm · 눈–화면 {pm['dist_m'] * 100:4.1f} cm · 각도차 {pm['angle_deg']:4.1f}°",
                f"가상벽 여유 {cl['wall_mm']:3.0f} mm · 팔–모니터 {A.self_clearance(m, d) * 1000:3.0f} mm · 접촉 {d.ncon} · 경고 {'켜짐' if warn else '꺼짐'}",
            ])
            for key in rec.frames:
                rec.frames[key][-1] = warn_banner(rec.frames[key][-1], warn, fwd_avg)
    log.update(t_lean=T0, t_lean_done=T0 + T_IN, t_back=t_back_start, t_warn_on=t_warn_on, t_warn_off=t_warn_off,
               t_back_ok=t_back_ok, final=A.pose_metrics(m, d))
    return rec, log


def run_pivot_rear(sim: S.Sim) -> tuple[Recorder, dict]:
    m, d = sim.m, sim.d
    sim.setup("seated")
    q0 = A.q6(m.key_qpos[m.key("seated").id])
    p0, R0 = sim.pose_of(q0)
    p_por, R_por = sim.key_pose("portrait")
    p_lift = np.array([p0[0], p0[1], A.PIVOT_CENTER_Z + 0.006])
    seg1 = sim.line(q0, p_lift, R0, "lift")
    seg2 = sim.line(seg1[1][-1], p_lift, R_por, "rotate")
    seg3 = sim.line(seg2[1][-1], p_por, R_por, "descend")
    traj = S.concat([seg1, seg2, seg3])
    rec = Recorder(m, {"rear": ("rear_cam", True)})
    t_end = traj.duration + 1.0
    ko = {"lift": "① 상승", "rotate": "② 회전", "descend": "③ 하강"}
    log = {"ncon": 0, "min_mid": 1e9, "r17": []}
    step = 0
    while d.time < t_end:
        t = d.time
        q_ref, qd_ref = traj.at(t)
        d.ctrl[:] = q_ref + sim.ff * qd_ref
        mujoco.mj_step(m, d)
        step += 1
        if step % 10:
            continue
        roll = A.monitor_world_roll_deg(m, d)
        zmin = A.monitor_min_z(m, d)
        log["ncon"] = max(log["ncon"], d.ncon)
        log["r17"].append(A.clamp_visibility(m, d)["ok"])
        if 1 < roll < 89:
            log["min_mid"] = min(log["min_mid"], zmin)
        if step % (500 // FPS) == 0:
            phase = ko.get(traj.phase(t), "") if t <= traj.duration else "끝"
            rec.grab(d, "가로 → 세로 피벗 (뒷면 시점)", [
                f"t {t:4.1f} s · 단계 {phase}",
                f"화면 롤 {roll:4.0f}° · 모니터 최저 z {zmin:.3f} m (회전 중 ≥ 0.900)",
            ])
    log["duration"] = traj.duration
    return rec, log


def save(frames, path, gif=None, gif_step=2, gif_w=640):
    import imageio.v2 as iio

    iio.mimwrite(path, frames, fps=FPS, codec="libx264", quality=7, macro_block_size=2, pixelformat="yuv420p")
    if gif:
        ims = [Image.fromarray(f).resize((gif_w, gif_w * H // W), Image.LANCZOS)
               .convert("P", palette=Image.ADAPTIVE, colors=128) for f in frames[::gif_step]]
        ims[0].save(gif, save_all=True, append_images=ims[1:], duration=int(1000 * gif_step / FPS), loop=0, optimize=True)


def strip(frames, times, path):
    tiles = [Image.fromarray(frames[min(len(frames) - 1, int(t * FPS))]).resize((640, 360), Image.LANCZOS) for t in times]
    out = Image.new("RGB", (1280, 360 * ((len(tiles) + 1) // 2)), (255, 255, 255))
    for k, tl in enumerate(tiles):
        out.paste(tl, ((k % 2) * 640, (k // 2) * 360))
    out.save(path)


def main():
    OUT_MEDIA.mkdir(parents=True, exist_ok=True)
    sim = S.Sim(video=False)
    rec, log = run_recline(sim)
    pm = log["final"]
    ok = A.pose_ok(pm) and log["ncon"] == 0 and log["desk"] >= 50 and log["wall"] >= 80
    print(f"[기대기 따라가기] {'PASS' if ok else 'FAIL'} | 사람 {log['t_start']:.1f}~{log['t_start'] + log['t_human']:.1f} s 기울임 · "
          f"팔 시작 {log['t_arm']:.1f} s · 궤적 {log['traj']:.2f} s · R-01~R-03 맞춤 {log['t_ok']:.2f} s")
    vis = log["vis"]
    n = len(vis)

    def frac(key):
        return sum(bool(v[key]) for _, _, v in vis) / n * 100

    eyes_ok = [t for t, _, v in vis if v["eye_left_site"] and v["eye_right_site"]]
    print(f"  베이스 카메라(R-17) 기대기 동안 50 Hz {n}회: 모니터 하단 3점 이상 {sum(v['bottom'] >= 3 for _, _, v in vis) / n * 100:.0f}% · "
          f"그 아래 책상·물품 3점 이상 {sum(v['below'] >= 3 for _, _, v in vis) / n * 100:.0f}% → R-17 {frac('ok'):.0f}% | "
          f"참고 두 눈 {sum(1 for t, _, v in vis if v['eye_left_site'] and v['eye_right_site']) / n * 100:.0f}% · 목 {frac('neck'):.0f}%")
    log["vis_summary"] = dict(eyes=sum(1 for t, _, v in vis if v["eye_left_site"] and v["eye_right_site"]) / n * 100,
                              neck=frac("neck"), all=frac("ok"))
    print(f"  끝 자세 거리 {pm['dist_m']:.3f} m · 높이 오차 {pm['height_err_mm']:.1f} mm · 각도 {pm['angle_deg']:.1f}° · "
          f"책상 최소 {log['desk']:.0f} mm · 가상벽 최소 {log['wall']:.0f} mm · 접촉 최대 {log['ncon']}")
    save(rec.frames["front"], OUT_MEDIA / "recline_front.mp4")
    save(rec.frames["rear"], OUT_MEDIA / "recline_rear.mp4", gif=OUT_MEDIA / "recline_rear.gif", gif_step=3, gif_w=560)
    t_mid = log["t_arm"] + 0.5 * log["traj"]
    Image.fromarray(rec.frames["front"][int(t_mid * FPS)]).save(OUT_IMG / "motion_recline_front.png")
    Image.fromarray(rec.frames["rear"][int(t_mid * FPS)]).save(OUT_IMG / "motion_recline_rear.png")
    strip(rec.frames["rear"], [0.2, log["t_arm"] + 0.2, t_mid, log["t_arm"] + log["traj"] + 0.6],
          OUT_IMG / "motion_recline_steps.png")

    sim2 = S.Sim(video=False)
    rec2, log2 = run_pivot_rear(sim2)
    ok2 = log2["ncon"] == 0 and log2["min_mid"] >= A.SAFE_LOW_Z
    print(f"[피벗 뒷면] {'PASS' if ok2 else 'FAIL'} | 궤적 {log2['duration']:.2f} s · 회전 중 최저 z {log2['min_mid']:.3f} m · 접촉 {log2['ncon']} · "
          f"베이스 카메라 하단·아래 보임(R-17) {sum(log2['r17']) / len(log2['r17']) * 100:.0f}%")
    save(rec2.frames["rear"], OUT_MEDIA / "pivot_rear.mp4", gif=OUT_MEDIA / "pivot_rear.gif", gif_step=3, gif_w=560)
    n = len(rec2.frames["rear"])
    Image.fromarray(rec2.frames["rear"][int(n * 0.45)]).save(OUT_IMG / "motion_pivot_rear.png")
    sim3 = S.Sim(video=False)
    rec3, log3 = run_turtle(sim3)
    hp = log3.get("hold_pm", {})
    ok3 = (log3["wall"] >= 80 and log3["self"] >= 5.0 and log3["ncon"] == 0 and log3["t_reached"] is not None
           and log3["t_warn_on"] is not None and log3["t_warn_off"] is not None and log3["t_back_ok"] is not None)
    print(f"[거북목 경고] {'PASS' if ok3 else 'FAIL'} | 고개 내밂 {log3['t_lean']:.1f}~{log3['t_lean_done']:.1f} s(최대 {log3['fwd_max']:.0f} mm) · "
          f"경고 켜짐 {log3['t_warn_on'] or float('nan'):.2f} s(내밀기 끝나고 {(log3['t_warn_on'] or float('nan')) - log3['t_lean_done']:.2f} s) · "
          f"되돌림 {log3['t_back']:.1f} s → 경고 꺼짐 {log3['t_warn_off'] or float('nan'):.2f} s → 앉기 맞춤 {log3['t_back_ok'] or float('nan'):.2f} s")
    print(f"  정지 자세 눈–화면 {hp.get('dist_m', float('nan')):.3f} m · 높이 오차 {hp.get('height_err_mm', float('nan')):.1f} mm · "
          f"각도 {hp.get('angle_deg', float('nan')):.1f}° | 전 구간 가상벽 최소 {log3['wall']:.0f} mm · 팔–모니터 최소 {log3['self']:.1f} mm · "
          f"책상 최소 {log3['desk']:.0f} mm · 접촉 {log3['ncon']}")
    print("  판정 나눔: 입력 = 눈 사이트 위치 + 잡음 σ 10 mm(웹캠 영상 인식은 아직 없음) · "
          f"한계 도달 {log3['t_reached'] if log3['t_reached'] is None else round(log3['t_reached'], 2)} s(정지 자세 2 mm 안·5 mm/s 이하) · "
          f"자기 여유 하한 5.0 mm · 이벤트 {[(e, round(t, 2)) for e, t in log3['events']]}")
    sim4 = S.Sim(video=False)
    _, log4 = run_turtle(sim4, hold=35.0, record=False)
    raw = [t for e, t in log4["events"] if e.startswith("알림음")]
    beeps = [round(t, 2) for t in raw]
    ok4 = len(raw) >= 2 and abs((raw[1] - raw[0]) - REALERT_S) <= 0.05  # v2.1: 0.1 s로 반올림한 뒤 빼면 30.1로 잘못 FAIL(4.84 → 34.86)
    print(f"[거북목 다시 알림] {'PASS' if ok4 else 'FAIL'} | 35초 유지: 알림음 {beeps} s (간격 {REALERT_S:.0f} s 기대)")
    ok3 = ok3 and ok4
    save(rec3.frames["front"], OUT_MEDIA / "turtle_warn_front.mp4", gif=OUT_MEDIA / "turtle_warn_front.gif", gif_step=3, gif_w=560)
    save(rec3.frames["rear"], OUT_MEDIA / "turtle_warn_rear.mp4")
    if log3["t_warn_on"]:
        Image.fromarray(rec3.frames["front"][min(len(rec3.frames["front"]) - 1, int((log3["t_warn_on"] + 0.5) * FPS))]).save(OUT_IMG / "motion_turtle_warn.png")
    print("영상:", *(f"docs/media/{n}" for n in ("recline_front.mp4", "recline_rear.mp4", "recline_rear.gif", "pivot_rear.mp4", "pivot_rear.gif",
                                                "turtle_warn_front.mp4", "turtle_warn_front.gif", "turtle_warn_rear.mp4")))
    if not (ok and ok2 and ok3):
        sys.exit(1)


if __name__ == "__main__":
    main()
