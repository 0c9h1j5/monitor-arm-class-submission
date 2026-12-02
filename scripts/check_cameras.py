"""카메라 기하 확인 (R-08 웹캠 단독 거리 신뢰도, R-18 베이스 카메라 보조 거북목 참고).

얼굴 인식은 하지 않는다. 장면의 눈·귀·어깨 사이트를 두 카메라(1280×720)에 핀홀로 투영하고
랜드마크 잡음(σ 1.5 px, 가정)을 더해 10 Hz 시계열을 여러 번(100회) 돌려 본다.

- 모니터 카메라 단독 거리: 동공간 거리(IPD 64 mm 가정)의 픽셀 길이로 깊이를 구해 눈–화면 중심 거리 추정
- 두 카메라 삼각측량 거리: 눈 중심을 두 영상에서 잡아 광선 교차(중점)로 3D 위치 → 거리
- R-08: 웹캠 하나로 눈 간격·얼굴 너비 두 단서 거리의 1초 이동 평균 차이가 50 mm 안에 드는지, IPD를 6 mm 틀리게 가정하면 잡히는지
- R-18(대체됨, 참고): 베이스 카메라가 귀·어깨를 볼 때 머리를 앞으로 옮긴 대역의 감지 비율

실행 예:
    uv run --with mujoco==4.0.1 --with numpy python scripts/check_cameras.py
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

import sys
from pathlib import Path

import armlib as A

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
import judge  # noqa: E402  R-08 기준(v2.6: 잘못 보류 ≤ 1/100)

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


FACE_W = 0.168  # 귀(이주) 사이 너비 가정
EAR_BACK = 0.099  # 눈 중심에서 귀까지 뒤쪽 거리 가정


def mono_eye_from_ears(m, d, face_w=FACE_W):
    """웹캠 단독 두 번째 단서: 귀 사이 픽셀 너비로 깊이를 구하고 눈 쪽으로 EAR_BACK만큼 당긴다."""
    c, R, f, W, H = cam_model(m, d, "webcam")
    pl = noisy_px(m, d, "webcam", d.site_xpos[m.site("ear_left").id])
    pr = noisy_px(m, d, "webcam", d.site_xpos[m.site("ear_right").id])
    depth = f * face_w / np.linalg.norm(pl - pr) - EAR_BACK
    mid = 0.5 * (pl + pr)
    v = np.array([(mid[0] - W / 2) / f * depth, -(mid[1] - H / 2) / f * depth, -depth])
    return c + R @ v


def r08(m, d, key, ipd_assumed=IPD, trials=100, seconds=10):
    """R-08(v0.8, 웹캠 단독): 10 Hz로 seconds초 동안 눈 간격 단서와 얼굴 너비 단서로 눈–화면 거리를 따로 구해
    1초 이동 평균끼리 비교한다. 반환: 실제 거리, 눈 간격 픽셀, 두 단서 차 95%, 잘못 멈춘(불일치>50 mm) 시행 비율,
    눈 간격 단서 1초 평균의 실제 대비 오차 95%."""
    A.reset_to_key(m, d, key)
    center = d.site_xpos[m.site("monitor_center").id]
    true = float(np.linalg.norm(d.site_xpos[m.site("eye_center").id] - center))
    pl = A.project(m, d, "webcam", d.site_xpos[m.site("eye_left_site").id])
    pr = A.project(m, d, "webcam", d.site_xpos[m.site("eye_right_site").id])
    ipd_px = float(np.linalg.norm(pl - pr))
    win, err, trip = [], [], 0
    for _ in range(trials):
        da = np.array([np.linalg.norm(mono_eye(m, d, ipd_assumed) - center) for _ in range(seconds * 10)])
        db = np.array([np.linalg.norm(mono_eye_from_ears(m, d) - center) for _ in range(seconds * 10)])
        g = np.abs(moving_avg(da) - moving_avg(db))
        win.extend(g)
        err.extend(np.abs(moving_avg(da) - true))
        trip += bool(np.any(g > 0.050))
    return true, ipd_px, np.percentile(win, 95) * 1000, trip / trials * 100, np.percentile(err, 95) * 1000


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


def face_valid(m, d, ipd_assumed=IPD) -> tuple[bool, str]:
    """R-08 유효 판정(웹캠 하나): 두 눈·두 귀가 화면 안, 눈 간격 ≥ 40 px, 두 단서 1초(10 표본) 평균 차 ≤ 50 mm."""
    pts = {s: A.project(m, d, "webcam", d.site_xpos[m.site(s).id]) for s in ("eye_left_site", "eye_right_site", "ear_left", "ear_right")}
    if not all(A.in_frame(p) for p in pts.values()):
        return False, "얼굴이 웹캠 밖"
    if np.linalg.norm(pts["eye_left_site"] - pts["eye_right_site"]) < 40.0:
        return False, "눈 간격 40 px 미만"
    center = d.site_xpos[m.site("monitor_center").id]
    da = np.mean([np.linalg.norm(mono_eye(m, d, ipd_assumed) - center) for _ in range(10)])
    db = np.mean([np.linalg.norm(mono_eye_from_ears(m, d) - center) for _ in range(10)])
    if abs(da - db) > 0.050:
        return False, f"두 단서 차 {abs(da - db) * 1000:.0f} mm"
    return True, "유효"


def r08_hold(m, shift, ipd_assumed=IPD, seconds=2.0) -> tuple[bool, str, float, float]:
    """R-08 경로 시험: 앉기에서 사용자 머리를 shift만큼 옮긴 뒤 자동 맞춤을 요청한다.
    유효면 화면을 머리 쪽으로 50 mm 옮기는 목표(역기구학)를 서보에 주고, 아니면 지금 자리를 그대로 유지한다.
    seconds초 물리를 돌려 화면 중심이 움직인 거리를 잰다. 반환: 유효, 사유, 이동 mm, 요청 이동 mm."""
    d = mujoco.MjData(m)
    d_ik = mujoco.MjData(m)
    A.reset_to_key(m, d, "seated")
    hid = m.body("user_head").id
    mid = m.body_mocapid[hid]
    d.mocap_pos[mid] = d.mocap_pos[mid] + np.asarray(shift)
    mujoco.mj_forward(m, d)
    ok, why = face_valid(m, d, ipd_assumed)
    q0 = A.q6(d.qpos)
    p0, R0 = A.site_pose(m, d)
    req = 0.0
    if ok:
        eye = d.site_xpos[m.site("eye_center").id]
        v = eye - p0
        v[2] = 0.0
        p1 = p0 + 0.050 * v / np.linalg.norm(v)
        q1, e = A.ik(m, d_ik, q0, p1, R0)
        d.ctrl[:] = q1
        req = 50.0
    else:
        d.ctrl[:] = q0  # 현재 위치 유지
    for _ in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
    p_end = d.site_xpos[m.site("monitor_center").id]
    return ok, why, float(np.linalg.norm(p_end - p0)) * 1000, req


def main():
    m = A.load_model()
    d = mujoco.MjData(m)
    rows = []
    print(f"MuJoCo {mujoco.__version__} · 1280×720 두 카메라 · 랜드마크 잡음 σ {SIGMA_PX} px · 추적 10 Hz")
    print("\n[R-08] 웹캠 단독 눈–화면 거리 신뢰도: 눈 간격(64 mm) 단서 vs 얼굴 너비(귀 사이 168 mm) 단서, 10 Hz · 10초 × 100회")
    print("       유효 조건: 눈 간격 ≥ 40 px, 두 단서의 1초 이동 평균 차 ≤ 50 mm (D03 R-08, D08 S-12). 판정: 정상 자세 잘못 보류 ≤ 1/100(v2.6)")
    for key in A.POSES:
        true, ipd_px, win95, trip, err95 = r08(m, d, key)
        ok = judge.judge_r08_normal(ipd_px, win95, round(trip), 100)  # trip은 100회 중 % = 회수
        rows.append(("R-08", ok))
        print(f"  {'PASS' if ok else 'FAIL'} {key:12s} 실제 {true:.3f} m · 눈 간격 {ipd_px:.0f} px · 두 단서 차 95% {win95:.0f} mm · "
              f"10초 동안 잘못 멈춘 시행 {trip:.0f}% · 거리 오차 95% {err95:.0f} mm")
    true, ipd_px, win95, trip, err95 = r08(m, d, "seated", ipd_assumed=0.070, trials=30)
    ok = trip == 100
    rows.append(("R-08 불일치 감지", ok))
    print(f"  {'PASS' if ok else 'FAIL'} seated, 실제 IPD 64 mm인데 70 mm로 가정: 두 단서 차 95% {win95:.0f} mm, 불일치로 잡힌 시행 {trip:.0f}%")

    print("\n[R-08 경로] 앉기에서 머리를 옮기고 자동 맞춤 요청 → 유효면 이동, 무효면 현재 위치 유지(2초 물리, 서보 유지)")
    for label, shift, ipd, expect_ok in (("머리 옆으로 0.05 m(얼굴 화면 안)", [0.05, 0, 0], IPD, True),
                                        ("머리 옆으로 0.80 m(얼굴이 화면 가장자리)", [0.80, 0, 0], IPD, False),
                                        ("머리 옆으로 1.00 m(얼굴 웹캠 밖)", [1.00, 0, 0], IPD, False),
                                        ("머리 위로 0.90 m(얼굴 웹캠 밖)", [0, 0, 0.90], IPD, False),
                                        ("눈 간격 가정 70 mm(두 단서 불일치)", [0, 0, 0], 0.070, False)):
        ok, why, moved, req = r08_hold(m, shift, ipd)
        good = (ok == expect_ok) and ((moved >= 40.0) if ok else (moved <= 1.0))
        rows.append(("R-08 시야 이탈·불일치 유지", good))
        print(f"  {'PASS' if good else 'FAIL'} {label}: 판정 {why} → {'이동 요청 ' + str(int(req)) + ' mm' if ok else '이동 안 함, 현재 위치 유지'} · 2초 뒤 화면 중심 이동 {moved:.1f} mm")

    print("\n[R-18 참고·대체됨] 베이스 카메라가 귀·어깨를 볼 때만 보조. 머리만 앞으로 옮긴 대역: 1초 이동 평균이 기준 + 30 mm 이상으로 10초 내내 유지되면 감지, 100회")
    A.reset_to_key(m, d, "seated")
    vis = A.clamp_visibility(m, d)
    print(f"  seated에서 베이스 카메라: 오른쪽 귀 {'보임' if vis['ear_right'] else '가림'} · 오른쪽 어깨 {'보임' if vis['shoulder_right'] else '가림'}")
    for shift in (0, 25, 30, 35, 40, 50):
        vals, rate = r18(m, d, shift)
        print(f"  +{shift:2d} mm: 1초 평균 {np.mean(vals):5.1f} ± {np.std(vals):3.1f} mm · 감지 {rate:5.1f}%")
    # R-18 v1.2(베이스 카메라 귀–어깨 30 mm·10초)는 v1.3에서 웹캠 거북목 경고로 대체됐다. 판정에 넣지 않고 이력 참고로만 출력한다
    print("\n요구사항별")
    for rid in dict.fromkeys(r for r, _ in rows):
        rs = [ok for r, ok in rows if r == rid]
        print(f"  {rid:10s} {'PASS' if all(rs) else 'FAIL'} ({sum(rs)}/{len(rs)})")


if __name__ == "__main__":
    main()
