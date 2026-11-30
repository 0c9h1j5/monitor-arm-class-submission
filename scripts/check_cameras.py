"""두 카메라 기하 확인 (R-08 거리 교차 확인, R-18 거북목 감지).

얼굴 인식은 하지 않는다. 장면의 눈·귀·어깨 사이트를 두 카메라(1280×720)에 핀홀로 투영하고
랜드마크 잡음(σ 1.5 px, 가정)을 더해 아래를 몬테카를로(각 400회)로 본다.

- 모니터 카메라 단독 거리: 동공간 거리(IPD 64 mm 가정)의 픽셀 길이로 깊이를 구해 눈–화면 중심 거리 추정
- 두 카메라 삼각측량 거리: 눈 중심을 두 영상에서 잡아 광선 교차(중점)로 3D 위치 → 거리
- R-08: 정상 자세에서 두 거리 차이가 50 mm 안에 드는지(95% 값), IPD를 6 mm 틀리게 가정하면 잡히는지
- R-18: 머리만 앞으로 0·30·50 mm 옮긴 대역에서 귀–어깨 앞뒤 차이 변화가 30 mm 문턱에 걸리는 비율

실행 예:
    uv run --with mujoco==4.0.1 --with numpy python scripts/check_cameras.py
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

import armlib as A

N = 400
SIGMA_PX = 1.5
IPD = 0.064
rng = np.random.default_rng(3)


def cam_model(m, d, cam):
    cid = m.camera(cam).id
    W, H = A.CAM_RES[cam]
    f = (H / 2) / math.tan(math.radians(m.cam_fovy[cid]) / 2)
    return d.cam_xpos[cid].copy(), d.cam_xmat[cid].reshape(3, 3).copy(), f, W, H


def noisy_px(m, d, cam, P):
    px = A.project(m, d, cam, P)
    return np.round(px + rng.normal(0, SIGMA_PX, 2))


def ray(cm, px):
    c, R, f, W, H = cm
    v = np.array([(px[0] - W / 2) / f, -(px[1] - H / 2) / f, -1.0])
    v = R @ v
    return c, v / np.linalg.norm(v)


def triangulate(r1, r2):
    (c1, v1), (c2, v2) = r1, r2
    w0 = c1 - c2
    a, b, cc = v1 @ v1, v1 @ v2, v2 @ v2
    dd, e = v1 @ w0, v2 @ w0
    den = a * cc - b * b
    s = (b * e - cc * dd) / den
    t = (a * e - b * dd) / den
    return 0.5 * ((c1 + s * v1) + (c2 + t * v2))


def mono_eye(m, d, ipd_assumed):
    cm = cam_model(m, d, "webcam")
    pl = noisy_px(m, d, "webcam", d.site_xpos[m.site("eye_left_site").id])
    pr = noisy_px(m, d, "webcam", d.site_xpos[m.site("eye_right_site").id])
    c, R, f, W, H = cm
    depth = f * ipd_assumed / np.linalg.norm(pl - pr)
    mid = 0.5 * (pl + pr)
    v = np.array([(mid[0] - W / 2) / f * depth, -(mid[1] - H / 2) / f * depth, -depth])
    return c + R @ v


def tri_point(m, d, site):
    P = d.site_xpos[m.site(site).id]
    r1 = ray(cam_model(m, d, "webcam"), noisy_px(m, d, "webcam", P))
    r2 = ray(cam_model(m, d, "clamp_cam"), noisy_px(m, d, "clamp_cam", P))
    return triangulate(r1, r2)


def r08(m, d, key, ipd_assumed=IPD, frames=1):
    """frames: 두 거리를 몇 프레임 평균해 비교하는지 (10 Hz 추적이면 10프레임 = 1 s)."""
    A.reset_to_key(m, d, key)
    center = d.site_xpos[m.site("monitor_center").id]
    true = float(np.linalg.norm(d.site_xpos[m.site("eye_center").id] - center))
    gaps, emono, etri = [], [], []
    for _ in range(N):
        dm = np.mean([np.linalg.norm(mono_eye(m, d, ipd_assumed) - center) for _ in range(frames)])
        dt = np.mean([np.linalg.norm(tri_point(m, d, "eye_center") - center) for _ in range(frames)])
        gaps.append(abs(dm - dt))
        emono.append(abs(dm - true))
        etri.append(abs(dt - true))
    return true, np.percentile(gaps, 95) * 1000, np.percentile(emono, 95) * 1000, np.percentile(etri, 95) * 1000


def forward_offset(m, d):
    ear = tri_point(m, d, "ear_right")
    sh = tri_point(m, d, "shoulder_right")
    return float(ear[1] - sh[1])


def r18(m, d, shift_mm):
    A.reset_to_key(m, d, "seated")
    base = np.mean([forward_offset(m, d) for _ in range(N)])  # 시작할 때 잰 본인 기준(평균)
    d.mocap_pos[m.body("user_head").mocapid[0]] += np.array([0, shift_mm / 1000.0, 0])
    mujoco.mj_forward(m, d)
    single = np.array([forward_offset(m, d) - base for _ in range(N)]) * 1000
    # 10 Hz로 10초(100프레임) 평균을 쓰면
    avg = np.array([np.mean([forward_offset(m, d) for _ in range(100)]) - base for _ in range(60)]) * 1000
    return single, avg


def main():
    m = A.load_model()
    d = mujoco.MjData(m)
    rows = []
    print(f"MuJoCo {mujoco.__version__} · 1280×720 두 카메라 · 랜드마크 잡음 σ {SIGMA_PX} px · 각 {N}회")
    print("\n[R-08] 눈–화면 거리: 모니터 카메라 단독(IPD 64 mm) vs 두 카메라 삼각측량, 95% 값")
    for frames, rid in ((1, "R-08 1프레임"), (10, "R-08 10프레임")):
        print(f"  -- {frames}프레임 {'값' if frames == 1 else '평균'}")
        for key in A.POSES:
            true, gap, em, et = r08(m, d, key, frames=frames)
            ok = gap <= 50.0
            rows.append((rid, ok))
            print(f"  {'PASS' if ok else 'FAIL'} {key:12s} 실제 {true:.3f} m · 두 추정 차이 {gap:.0f} mm (기준 ≤ 50) · "
                  f"단독 오차 {em:.0f} mm · 삼각측량 오차 {et:.0f} mm")
    true, gap, _, _ = r08(m, d, "seated", ipd_assumed=0.070, frames=10)
    print(f"  참고 seated 10프레임, 실제 IPD 64 mm인데 70 mm로 가정: 두 추정 차이 {gap:.0f} mm → "
          f"{'불일치로 잡힘(이동 보류)' if gap > 50 else '못 잡음'}")

    print("\n[R-18] 머리만 앞으로 옮긴 대역: 귀–어깨 앞뒤 차이 변화 (기준 30 mm)")
    for shift in (0, 30, 50):
        single, avg = r18(m, d, shift)
        rate1 = float(np.mean(single >= 30.0)) * 100
        rate2 = float(np.mean(avg >= 30.0)) * 100
        print(f"  +{shift:2d} mm: 한 프레임 {np.mean(single):5.1f} ± {np.std(single):4.1f} mm, 30 mm 넘는 비율 {rate1:5.1f}% · "
              f"10초 평균 {np.mean(avg):5.1f} ± {np.std(avg):3.1f} mm, 넘는 비율 {rate2:5.1f}%")
        if shift == 0:
            rows.append(("R-18 오경보", rate2 == 0.0))
        if shift == 50:
            rows.append(("R-18 감지", rate2 == 100.0))
    print("\n요구사항별")
    for rid in dict.fromkeys(r for r, _ in rows):
        rs = [ok for r, ok in rows if r == rid]
        print(f"  {rid:10s} {'PASS' if all(rs) else 'FAIL'} ({sum(rs)}/{len(rs)})")


if __name__ == "__main__":
    main()
