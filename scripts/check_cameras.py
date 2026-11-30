"""두 카메라 기하 확인 (R-08 거리 교차 확인, R-18 거북목 감지).

얼굴 인식은 하지 않는다. 장면의 눈·귀·어깨 사이트를 두 카메라(1280×720)에 핀홀로 투영하고
랜드마크 잡음(σ 1.5 px, 가정)을 더해 10 Hz 시계열을 여러 번(100회) 돌려 본다.

- 모니터 카메라 단독 거리: 동공간 거리(IPD 64 mm 가정)의 픽셀 길이로 깊이를 구해 눈–화면 중심 거리 추정
- 두 카메라 삼각측량 거리: 눈 중심을 두 영상에서 잡아 광선 교차(중점)로 3D 위치 → 거리
- R-08: 정상 자세에서 두 거리의 1초 이동 평균 차이가 50 mm 안에 드는지, IPD를 6 mm 틀리게 가정하면 잡히는지
- R-18: 머리만 앞으로 0~50 mm 옮긴 대역에서 1초 이동 평균이 30 mm 문턱을 10초 내내 넘는 비율

실행 예:
    uv run --with mujoco==4.0.1 --with numpy python scripts/check_cameras.py
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

import armlib as A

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


def moving_avg(x, w=10):
    """10 Hz 추정값의 1초(10프레임) 이동 평균."""
    c = np.cumsum(np.insert(np.asarray(x, float), 0, 0.0))
    return (c[w:] - c[:-w]) / w


def r08(m, d, key, ipd_assumed=IPD, trials=100, seconds=10):
    """10 Hz로 seconds초 동안 두 거리를 추정하고 1초 이동 평균끼리 비교한다.

    반환: 실제 거리, 1프레임 차이 95% 값, 이동 평균 차이 95% 값, 이동 평균이 50 mm를 한 번이라도 넘은 시행 비율.
    """
    A.reset_to_key(m, d, key)
    center = d.site_xpos[m.site("monitor_center").id]
    true = float(np.linalg.norm(d.site_xpos[m.site("eye_center").id] - center))
    raw, win, trip = [], [], 0
    for _ in range(trials):
        dm = np.array([np.linalg.norm(mono_eye(m, d, ipd_assumed) - center) for _ in range(seconds * 10)])
        dt = np.array([np.linalg.norm(tri_point(m, d, "eye_center") - center) for _ in range(seconds * 10)])
        raw.extend(np.abs(dm - dt))
        g = np.abs(moving_avg(dm) - moving_avg(dt))
        win.extend(g)
        trip += bool(np.any(g > 0.050))
    return true, np.percentile(raw, 95) * 1000, np.percentile(win, 95) * 1000, trip / trials * 100


def forward_offset(m, d):
    ear = tri_point(m, d, "ear_right")
    sh = tri_point(m, d, "shoulder_right")
    return float(ear[1] - sh[1])


def r18(m, d, shift_mm, trials=100):
    """머리를 shift_mm 앞으로 옮긴 뒤 11초 동안 10 Hz로 귀–어깨 차이를 잰다.

    감지 = 1초 이동 평균이 기준 + 30 mm 이상인 상태가 10초 내내 이어짐(R-18).
    반환: 1초 이동 평균 값들(mm), 감지 비율(%).
    """
    A.reset_to_key(m, d, "seated")
    base = np.mean([forward_offset(m, d) for _ in range(200)])  # 시작할 때 20초 재서 잡은 본인 기준
    d.mocap_pos[m.body("user_head").mocapid[0]] += np.array([0, shift_mm / 1000.0, 0])
    mujoco.mj_forward(m, d)
    vals, hits = [], 0
    for _ in range(trials):
        x = (np.array([forward_offset(m, d) for _ in range(110)]) - base) * 1000
        ma = moving_avg(x)
        vals.extend(ma)
        hits += bool(np.all(ma >= 30.0))
    return np.array(vals), hits / trials * 100


def main():
    m = A.load_model()
    d = mujoco.MjData(m)
    rows = []
    print(f"MuJoCo {mujoco.__version__} · 1280×720 두 카메라 · 랜드마크 잡음 σ {SIGMA_PX} px · 추적 10 Hz")
    print("\n[R-08] 눈–화면 거리: 모니터 카메라 단독(IPD 64 mm) vs 두 카메라 삼각측량, 10 Hz · 10초 × 100회")
    print("       판정은 두 거리의 1초 이동 평균끼리 비교 (D03 R-08, D08 S-12)")
    for key in A.POSES:
        A.reset_to_key(m, d, key)
        vis = A.clamp_visibility(m, d)
        if not (vis["eye_left_site"] and vis["eye_right_site"]):
            rows.append(("R-08 교차 확인 가능", False))
            print(f"  ---- {key:12s} 베이스 카메라에서 눈이 가려(모니터) 교차 확인 불가 → S-12대로 확인 생략·알림")
            continue
        rows.append(("R-08 교차 확인 가능", True))
        true, raw95, win95, trip = r08(m, d, key)
        ok = win95 <= 50.0 and trip == 0
        rows.append(("R-08", ok))
        print(f"  {'PASS' if ok else 'FAIL'} {key:12s} 실제 {true:.3f} m · 1초 평균 차이 95% {win95:.0f} mm (기준 ≤ 50) · "
              f"10초 동안 잘못 멈춘 시행 {trip:.0f}% · (참고 1프레임 95% {raw95:.0f} mm)")
    true, raw95, win95, trip = r08(m, d, "lean_forward", ipd_assumed=0.070, trials=30)
    ok = trip == 100
    rows.append(("R-08 불일치 감지", ok))
    print(f"  {"PASS" if ok else "FAIL"} lean_forward, 실제 IPD 64 mm인데 70 mm로 가정: 1초 평균 차이 95% {win95:.0f} mm, "
          f"불일치로 잡힌 시행 {trip:.0f}%")

    print("\n[R-18] 머리만 앞으로 옮긴 대역: 1초 이동 평균이 기준 + 30 mm 이상으로 10초 내내 유지되면 감지, 100회")
    A.reset_to_key(m, d, "seated")
    vis = A.clamp_visibility(m, d)
    print(f"  seated에서 베이스 카메라: 오른쪽 귀 {'보임' if vis['ear_right'] else '가림'} · 오른쪽 어깨 {'보임' if vis['shoulder_right'] else '가림'}")
    for shift in (0, 25, 30, 35, 40, 50):
        vals, rate = r18(m, d, shift)
        print(f"  +{shift:2d} mm: 1초 평균 {np.mean(vals):5.1f} ± {np.std(vals):3.1f} mm · 감지 {rate:5.1f}%")
        if shift == 0:
            rows.append(("R-18 오경보", rate == 0.0))
        if shift == 50:
            rows.append(("R-18 50 mm 감지", rate == 100.0))
        if shift == 30:
            rows.append(("R-18 30 mm 감지(참고)", rate >= 95.0))
    print("\n요구사항별")
    for rid in dict.fromkeys(r for r, _ in rows):
        rs = [ok for r, ok in rows if r == rid]
        print(f"  {rid:10s} {'PASS' if all(rs) else 'FAIL'} ({sum(rs)}/{len(rs)})")


if __name__ == "__main__":
    main()
