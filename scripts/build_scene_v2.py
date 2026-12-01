"""v2.0 장면 만들기: 사진형 수직 다관절 6축 V3 (scenes/monitor_arm.xml을 다시 쓴다).

치수(주인 결정, docs/compare/v19/vertical_tune/center_eye):
  L1 450 mm(어깨 → 팔꿈치) · L2 300 mm(팔꿈치 → 손목 3축 중심) · 어깨 축 책상 위 180 mm
  · 손목 띄움 100 mm(손목 중심 → 모니터 뒤판) · 손목이 화면 중심 위 80 mm를 잡음 · 어깨 ±110° · 손목 3축 ±210°
  · 클램프: 책상 뒤 끝 C 클램프 + L자 받침, 베이스 축은 책상 뒤 끝에서 80 mm 안(옆 x −250 mm), 책상 위 점유 145 mm.
관절: J1 베이스 요(수직) · J2 어깨 피치 · J3 팔꿈치 피치 · J4 손목 요(앞팔 축) · J5 손목 피치 · J6 피벗 롤(화면 법선, VESA 중심).
모듈(D06 1-3절): J1·J2 eRob110I V6 · J3·J4·J5 eRob80I V6 · J6 eRob70I V5, 모두 브레이크 포함(어깨 균형 스프링 안 기준).

방 · 책상 · 사람 · 모니터(VESA 판 · 패널 · 웹캠 · ToF 사이트)는 지금 장면에서 그대로 가져온다.
팔 블록은 '<body name="arm_base"'부터 사람 머리 주석 앞까지를 통째로 바꾸므로 여러 번 돌려도 같다.
키프레임 qpos는 자리만 두고 scripts/solve_keyframes.py가 화면 목표(scenes/monitor_targets.json)로 풀어 넣는다.

실행: uv run --with mujoco==4.0.1 --with numpy python scripts/build_scene_v2.py
"""
from __future__ import annotations

import math
import re
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
SCENE = ROOT / "scenes" / "monitor_arm.xml"

P = dict(L1=0.45, L2=0.30, HS=0.18, W=0.10, V=0.08, BX=-0.25, BY=0.27, SH_DEG=110, WR_DEG=210, EL_DEG=155)
# 모듈: (이름, 지름 m, 길이 m, 질량 kg)  ZeroErr 파라미터표, 브레이크 포함 구성
MOD = {"eRob110I": (0.110, 0.0802, 2.68), "eRob90I": (0.090, 0.0989, 1.87), "eRob80I": (0.080, 0.0642, 1.09), "eRob70I": (0.070, 0.071, 0.88)}
CUSH_T = 0.00478  # PORON 4701-50-15 4.78 mm (팔꿈치)
# v2.1(주인 결정: R-11 손목 20 N·m 유지, 손목 쪽 쿠션 보강): 손목(J5) 하우징은 같은 제품(4701-50, 240 kg/m³)의 더 두꺼운 판.
CUSH_T_WRIST = float(__import__("os").environ.get("MONITOR_ARM_CUSH_WRIST", "0.00953"))  # 3/8 in = 9.53 mm


def lookat_xyaxes(cam, target):
    f = np.asarray(target, float) - np.asarray(cam, float)
    f /= np.linalg.norm(f)
    x = np.cross(f, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(x, f)
    return " ".join(f"{v:.4f}" for v in (*x, *y))


def monitor_subtree(s: str) -> str:
    """지금 장면에서 monitor_mount 몸체(웹캠 포함)를 잘라 오고, J6 관절·하우징 줄만 새 것으로."""
    i = s.index('<body name="monitor_mount"')
    j, depth = i, 0
    for mm in re.finditer(r"<body\b|</body>", s[i:]):
        depth += 1 if mm.group(0) == "<body" else -1
        if depth == 0:
            j = i + mm.end()
            break
    sub = s[i:j]
    sub = re.sub(r'<body name="monitor_mount" pos="[^"]*"', '<body name="monitor_mount" pos="0 {MY} {MZ}"', sub, count=1)
    sub = re.sub(r'<joint name="j6_pivot_roll"[^>]*/>', '<joint name="j6_pivot_roll" type="hinge" axis="0 1 0" range="{J6R}" damping="1.5"/>', sub)
    sub = re.sub(r'<geom name="j6_housing"[^>]*/>', '<geom name="j6_housing" type="cylinder" pos="0 0.0395 0" euler="1.5708 0 0" size="0.039 0.0355" mass="0.88" material="mat_joint"/>', sub, flags=re.S)
    sub = re.sub(r"<!--[^>]*J6[^>]*-->\s*", "", sub)
    return sub


def arm_block(mon: str) -> str:
    L1, L2, HS, W, V = P["L1"], P["L2"], P["HS"], P["W"], P["V"]
    sh, wr, el = (math.radians(P[k]) for k in ("SH_DEG", "WR_DEG", "EL_DEG"))
    d110, l110, m110 = MOD["eRob110I"]
    d90, l90, m90 = MOD["eRob90I"]
    d80, l80, m80 = MOD["eRob80I"]
    d70, l70, m70 = MOD["eRob70I"]
    col_h = 0.105  # 고정 기둥 높이(J1 모듈이 안에, R-19 150 mm 안)
    # 베이스 앞면 카메라: 기둥 앞면(사용자 쪽) 아래, 모니터 아래 책상 가운데를 본다
    cam_local = np.array([0.0, -0.068, 0.040])
    cam_world = np.array([P["BX"], P["BY"], 0.72]) + cam_local
    xy = lookat_xyaxes(cam_world, [0.0, 0.0, 0.95])  # 다섯 자세 모두 모니터 하단·그 아래가 보이는 방향(R-17)
    mon = (mon.replace("{MY}", f"{-W:.4f}").replace("{MZ}", f"{-V:.4f}")
           .replace("{J6R}", f"{-math.pi:.4f} {math.pi:.4f}"))
    occ = 0.35 - (P["BY"] - 0.065)
    return f'''    <!-- v2.0 사진형 수직 다관절 6축 V3 (주인 결정 2026-12-01, docs/compare/v19/vertical_tune/center_eye).
         베이스 축: 옆 x = {P["BX"]:.3f} m, 책상 뒤 끝에서 {0.35 - P["BY"]:.3f} m 안(y = {P["BY"]:.3f}). 책상 뒤 끝 C 클램프 + L자 받침, 책상 위 점유 {occ * 1000:.0f} mm.
         고정 기둥 높이 {col_h * 1000:.0f} mm(R-19 150 mm 안), 어깨 축 책상 위 {HS * 1000:.0f} mm -->
    <body name="arm_base" pos="{P["BX"]:.4f} {P["BY"]:.4f} 0.72">
      <!-- L자 받침: 책상 윗면 판(두께 12 mm) + 뒤 끝을 감싸는 C 클램프 턱 -->
      <geom name="arm_clamp" type="box" pos="0 {(0.365 - P["BY"] - 0.065) / 2:.4f} 0.006" size="0.070 {(0.365 - P["BY"] + 0.065) / 2:.4f} 0.006"
            contype="0" conaffinity="0" material="mat_arm"/>
      <geom name="clamp_jaw" type="box" pos="0 {0.365 - P["BY"] + 0.006:.4f} -0.030" size="0.050 0.006 0.042"
            contype="0" conaffinity="0" material="mat_metal"/>
      <geom name="clamp_screw" type="cylinder" pos="0 {0.35 - P["BY"] - 0.020:.4f} -0.050" size="0.010 0.020"
            contype="0" conaffinity="0" material="mat_metal"/>
      <!-- 고정 기둥(지름 130 mm): 안에 J1 ZeroErr eRob110I V6 1:100 브레이크 포함(Φ110 × 80.2 mm, 2.68 kg, 연속 87 N·m) -->
      <geom name="base_pedestal" type="cylinder" pos="0 0 {0.012 + (col_h - 0.012) / 2:.4f}" size="0.065 {(col_h - 0.012) / 2:.4f}"
            contype="0" conaffinity="0" material="mat_metal"/>
      <!-- 베이스 앞면 카메라(R-17): 기둥 앞면 검은 창 안 렌즈. 모니터 아래·책상 물품을 본다 -->
      <geom name="base_cam_panel" type="box" pos="0 -0.0655 0.040" size="0.035 0.002 0.026" contype="0" conaffinity="0" rgba="0.05 0.05 0.06 1"/>
      <geom name="clamp_cam_lens" type="cylinder" pos="0 -0.0675 0.040" euler="1.5708 0 0" size="0.011 0.0015" contype="0" conaffinity="0" rgba="0.25 0.55 0.95 1"/>
      <body name="clamp_cam_unit" pos="{cam_local[0]:.4f} {cam_local[1]:.4f} {cam_local[2]:.4f}" xyaxes="{xy}">
        <camera name="clamp_cam" pos="0 0 0" xyaxes="1 0 0 0 1 0" fovy="75"/>
        <site name="clamp_cam_site" pos="0 0 0" size="0.006" rgba="0.95 0.55 0.12 1"/>
      </body>

      <!-- J1 베이스 요: 기둥 위 회전 턴테이블. 그 위 요크가 J2 어깨 모듈을 잡는다 -->
      <body name="j1_link" pos="0 0 {col_h:.4f}" gravcomp="1">
        <joint name="j1_base_yaw" type="hinge" axis="0 0 1" range="-2.6180 2.6180" damping="2.0"/>
        <geom name="j1_hub" type="cylinder" pos="0 0 0.012" size="0.065 0.012" contype="0" conaffinity="0" mass="0.40" material="mat_joint"/>
        <geom name="shoulder_yoke" type="box" pos="{-(d110 / 2 + 0.012):.4f} 0 {(HS - col_h) / 2 + 0.012:.4f}" size="0.010 0.045 {(HS - col_h) / 2 + 0.012:.4f}"
              contype="0" conaffinity="0" mass="0.35" material="mat_arm"/>
        <!-- J2 어깨 피치: ZeroErr eRob110I V6 1:100 브레이크 포함(Φ110 × 80.2 mm, 2.68 kg). 축은 화면 가로(x) 방향 -->
        <geom name="j2_housing" type="cylinder" pos="0 0 {HS - col_h:.4f}" euler="0 1.5708 0" size="{d110 / 2 + 0.003:.4f} {l110 / 2:.4f}"
              contype="0" conaffinity="0" mass="{m110:.2f}" material="mat_joint"/>
        <body name="j2_link" pos="0 0 {HS - col_h:.4f}" gravcomp="1">
          <joint name="j2_shoulder_pitch" type="hinge" axis="1 0 0" range="{-sh:.4f} {sh:.4f}" damping="4.0"/>
          <!-- 아래 링크 L1 = {L1 * 1000:.0f} mm(알루미늄 원관 Φ56, 케이블 안) -->
          <geom name="upper_link" type="capsule" fromto="0 0 0.060 0 0 {L1 - 0.050:.4f}" size="0.028" mass="0.75" material="mat_arm"/>
          <body name="j3_link" pos="0 0 {L1:.4f}" gravcomp="1">
            <joint name="j3_elbow_pitch" type="hinge" axis="1 0 0" range="{-el:.4f} {el:.4f}" damping="3.5"/>
            <!-- J3 팔꿈치: ZeroErr eRob80I V6 1:100 브레이크 포함(Φ80 × 64.2 mm, 1.09 kg). 균형 스프링 안에서 10 kg 남는 토크 약 22 N·m(연속 31 안).
                 eRob90I(Φ90)는 쿠션 겉이 기대기 이동 중 벽 79.6 mm·책상 49.9 mm로 0.4 mm 모자랐다 -->
            <geom name="j3_housing" type="cylinder" pos="0 0 0" euler="0 1.5708 0" size="{d80 / 2 + 0.003:.4f} {l80 / 2:.4f}" mass="{m80:.2f}" material="mat_joint"/>
            <!-- ToF(후면 1): 팔꿈치 하우징 끝 뚜껑에서 피치 축 −x 방향(J1이 −90° 근처라 벽 쪽)을 본다. 정지 60 mm (R-15) -->
            <site name="tof_elbow_rear" pos="{-(l80 / 2 + 0.008):.4f} 0 0" zaxis="-1 0 0" size="0.007" rgba="0.95 0.20 0.70 1"/>
            <!-- 충돌 쿠션(R-11·R-16): 팔꿈치 하우징 겉 PORON 4701-50-15 4.78 mm(가장 먼저 닿는 곳) -->
            <geom name="cush_elbow" type="cylinder" pos="0 0 0" euler="0 1.5708 0" size="{d80 / 2 + 0.003 + CUSH_T:.5f} {l80 / 2 + CUSH_T:.5f}"
                  contype="0" conaffinity="0" mass="0.045" rgba="0.92 0.93 0.94 1"/>
            <!-- 위 링크 L2 = {L2 * 1000:.0f} mm(원관 Φ50) -->
            <geom name="forearm_link" type="capsule" fromto="0 0 0.050 0 0 {L2 - 0.080:.4f}" size="0.025" mass="0.45" material="mat_arm"/>
            <body name="j4_wrist" pos="0 0 {L2:.4f}" gravcomp="1">
              <!-- J4 손목 요(앞팔 축): ZeroErr eRob80I V6 브레이크 포함(Φ80 × 64.2 mm, 1.09 kg). 10 kg에서 중력 토크 약 14 N·m라 eRob70I(연속 10)로는 모자람 -->
              <joint name="j4_wrist_yaw" type="hinge" axis="0 0 1" range="{-wr:.4f} {wr:.4f}" damping="2.5"/>
              <geom name="j4_housing" type="cylinder" pos="0 0 -0.040" size="{d80 / 2 + 0.003:.4f} {l80 / 2:.4f}" mass="{m80:.2f}" material="mat_joint"/>
              <body name="j5_wrist" pos="0 0 0" gravcomp="1">
                <!-- J5 손목 피치: ZeroErr eRob80I V6 브레이크 포함(Φ80 × 64.2 mm, 1.09 kg) -->
                <joint name="j5_wrist_pitch" type="hinge" axis="1 0 0" range="{-wr:.4f} {wr:.4f}" damping="2.5"/>
                <geom name="j5_housing" type="cylinder" pos="0 0 0" euler="0 1.5708 0" size="{d80 / 2 + 0.003:.4f} {l80 / 2:.4f}" mass="{m80:.2f}" material="mat_joint"/>
                <!-- 손목 블록(각진 하우징): 손목 중심에서 모니터 뒤 J6 모듈까지 {W * 1000:.0f} mm 띄우고 화면 중심 위 {V * 1000:.0f} mm를 잡는다 -->
                <geom name="wrist_block" type="box" pos="0 {-(W - 0.04) / 2 - 0.02:.4f} {-V / 2 + 0.02:.4f}" size="0.030 {(W - 0.04) / 2:.4f} {V / 2 + 0.01:.4f}"
                      mass="0.30" material="mat_arm"/>
                <!-- ToF(후면 2): 손목 하우징 뒤(모니터 반대쪽)를 본다. 서기·세로에서 가장 뒤로 나오는 곳. 정지 60 mm (R-15) -->
                <site name="tof_wrist_rear" pos="0 0.050 0" zaxis="0 1 0" size="0.007" rgba="0.95 0.20 0.70 1"/>
                <!-- 충돌 쿠션: J5 손목 하우징 겉 PORON 4701-50-15 4.78 mm(모니터 뒤 위에서 옆·뒤로 먼저 닿는 곳) -->
                <geom name="cush_wrist" type="cylinder" pos="0 0 0" euler="0 1.5708 0" size="{d80 / 2 + 0.003 + CUSH_T_WRIST:.5f} {l80 / 2 + CUSH_T_WRIST:.5f}"
                      contype="0" conaffinity="0" mass="0.03" rgba="0.92 0.93 0.94 1"/>
                {mon}
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>

'''


TAIL = '''  <contact>
    <!-- v2.0: 이웃 몸체(부모–자식) 접촉은 MuJoCo가 뺀다. 자기 여유는 armlib.self_pairs로 잰다 -->
  </contact>
  <actuator>
    <!-- 위치 서보. forcerange는 sim_safety.Sim이 모니터 무게마다 armlib.drive_caps로 다시 건다 -->
    <position name="act_j1" joint="j1_base_yaw" kp="400" kv="45" ctrlrange="-2.618 2.618" forcerange="-45 45"/>
    <position name="act_j2" joint="j2_shoulder_pitch" kp="600" kv="80" ctrlrange="-1.92 1.92" forcerange="-60 60"/>
    <position name="act_j3" joint="j3_elbow_pitch" kp="450" kv="55" ctrlrange="-2.705 2.705" forcerange="-45 45"/>
    <position name="act_j4" joint="j4_wrist_yaw" kp="200" kv="22" ctrlrange="-3.665 3.665" forcerange="-20 20"/>
    <position name="act_j5" joint="j5_wrist_pitch" kp="220" kv="25" ctrlrange="-3.665 3.665" forcerange="-20 20"/>
    <position name="act_j6" joint="j6_pivot_roll" kp="100" kv="12" ctrlrange="-3.1416 3.1416" forcerange="-10 10"/>
  </actuator>
  <sensor>
{SENS}
    <framepos name="monitor_center_pos" objtype="site" objname="monitor_center"/>
    <framepos name="monitor_top_pos" objtype="site" objname="monitor_top"/>
    <framepos name="eye_center_pos" objtype="site" objname="eye_center"/>
    <force name="wrist_ft_force" site="wrist_ft"/>
    <torque name="wrist_ft_torque" site="wrist_ft"/>
    <!-- ToF 6개 (VL53L1X급 가정, 사이트 +Z 방향 광선 1개. 시야 27도 원뿔은 스크립트에서 mj_ray로 샘플) -->
    <rangefinder name="tof_bottom_l" site="tof_bottom_l" cutoff="1.3"/>
    <rangefinder name="tof_bottom_r" site="tof_bottom_r" cutoff="1.3"/>
    <rangefinder name="tof_bottom_portrait" site="tof_bottom_portrait" cutoff="1.3"/>
    <rangefinder name="tof_elbow_rear" site="tof_elbow_rear" cutoff="1.3"/>
    <rangefinder name="tof_monitor_rear" site="tof_monitor_rear" cutoff="1.3"/>
    <rangefinder name="tof_wrist_rear" site="tof_wrist_rear" cutoff="1.3"/>
  </sensor>
  <keyframe>
    <!-- qpos 6칸: j1_base_yaw, j2_shoulder_pitch, j3_elbow_pitch, j4_wrist_yaw, j5_wrist_pitch, j6_pivot_roll.
         값은 scripts/solve_keyframes.py가 scenes/monitor_targets.json(화면 중심 = 눈 높이, v2.0)의 화면 목표로 풀어 넣는다 -->
{KEYS}
  </keyframe>
</mujoco>
'''


def main():
    s = SCENE.read_text(encoding="utf-8")
    mon = monitor_subtree(s)
    a = s.index('    <body name="arm_base"')
    a = s.rfind("\n", 0, s.rfind("<!--", 0, a)) + 1 if "v2.0 사진형" in s[max(0, a - 600):a] else a
    b = s.index("    <!-- 사용자 머리")
    head = s[:a]
    head = re.sub(r'<mujoco model="[^"]*">', '<mujoco model="monitor_arm_vertical6_v2">', head)
    # 이전 장면의 팔 설명 주석(arm_base 바로 위) 정리
    head = re.sub(r"    <!-- 데스커형 전동 6관절 모니터암 C-클램프 베이스[^>]*-->\n", "", head)
    body_end = s.index("  </worldbody>")
    people = s[b:body_end]
    keys = []
    for k in ("seated", "lean_forward", "reclined", "standing", "portrait"):
        mm = re.search(rf'<key name="{k}"\s+qpos="[^"]*"\s+ctrl="[^"]*"\s+(mpos="[^"]*")\s+(mquat="[^"]*")', s)
        keys.append(f'    <key name="{k}"\n         qpos="0 0 0 0 0 0"\n         ctrl="0 0 0 0 0 0"\n         {mm.group(1)}\n         {mm.group(2)}/>')
    sens = []
    for j, a_ in (("j1_base_yaw", "act_j1"), ("j2_shoulder_pitch", "act_j2"), ("j3_elbow_pitch", "act_j3"),
                  ("j4_wrist_yaw", "act_j4"), ("j5_wrist_pitch", "act_j5"), ("j6_pivot_roll", "act_j6")):
        sens.append(f'    <jointpos name="{j}_pos" joint="{j}"/>\n    <jointvel name="{j}_vel" joint="{j}"/>\n    <actuatorfrc name="{j}_torque" actuator="{a_}"/>')
    out = head + arm_block(mon) + people + "  </worldbody>\n" + TAIL.replace("{SENS}", "\n".join(sens)).replace("{KEYS}", "\n".join(keys))
    SCENE.write_text(out, encoding="utf-8")
    print("wrote", SCENE)


if __name__ == "__main__":
    main()
