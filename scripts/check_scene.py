"""D07 장면 v4 정적 확인 코드 (scenes/monitor_arm.xml, 수직 다관절 6축 RRRRRR).

5개 키프레임에서 R-01~R-03, R-10(책상 50 mm·가상 벽 80 mm·접촉 0), R-15(가상 벽 80 mm 해),
R-17(클램프 카메라에 눈·모니터 하단이 보임), R-19(고정부 높이 150 mm 이하)를 판정한다.
움직이는 시험(R-05, R-06, R-13, R-14, R-15 정지, R-16)은 sim_safety.py에서 본다.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy python scripts/check_scene.py
"""
from __future__ import annotations

import mujoco
import numpy as np

import armlib as A

RESULTS: list[tuple[str, str, bool]] = []


def record(rid: str, text: str, ok: bool) -> bool:
    RESULTS.append((rid, text, ok))
    return ok


def clamp_cam_visibility(m, d, seg: np.ndarray | None) -> dict:
    """R-17: 클램프 카메라 영상 안에 들어오고(화각) 다른 물체에 안 가리는지(광선)."""
    head = {m.body("user_head").id}
    mon = {m.body("monitor_mount").id}
    eyes = []
    for s in ("eye_left_site", "eye_right_site"):
        P = d.site_xpos[m.site(s).id].copy()
        px = A.project(m, d, "clamp_cam", P)
        eyes.append(A.in_frame(px) and A.line_of_sight(m, d, "clamp_cam", P, head))
    bottom = []
    for P in A.monitor_bottom_points(m, d):
        px = A.project(m, d, "clamp_cam", P)
        bottom.append(A.in_frame(px) and A.line_of_sight(m, d, "clamp_cam", P, mon))
    out = {"eyes": sum(eyes), "bottom": sum(bottom), "bottom_n": len(bottom)}
    if seg is not None:
        ids = seg[..., 0]
        typ = seg[..., 1]
        geom_t = int(mujoco.mjtObj.mjOBJ_GEOM)

        def count(name):
            return int(np.sum((ids == m.geom(name).id) & (typ == geom_t)))

        out["eye_px"] = count("eye_left") + count("eye_right")
        out["panel_px"] = count("monitor_panel")
    return out


def check_pose(m: mujoco.MjModel, key: str, seg_renderer) -> bool:
    d = mujoco.MjData(m)
    A.reset_to_key(m, d, key)
    for _ in range(500):  # 1.0 s 물리 진행
        mujoco.mj_step(m, d)

    pm = A.pose_metrics(m, d)
    cl = A.clearances(m, d)
    ok_pose = A.pose_ok(pm)
    ok_r10 = cl["desk_mm"] >= 50.0 and cl["wall_mm"] >= 80.0 and d.ncon == 0

    arm = A.arm_body_ids(m)
    tof = {s: A.tof_cone(m, d, s, arm) for s in A.BOTTOM_TOFS + A.REAR_TOFS}
    # 정지 상태에서 근접 정지가 잘못 걸리지 않는지 (아래 향한 하단 센서만, 후면은 항상)
    down = [s for s in A.BOTTOM_TOFS if d.site_xmat[m.site(s).id].reshape(3, 3)[2, 2] < -0.7]
    tof_ok = all(tof[s] > A.TOF_BOTTOM_STOP for s in down) and all(tof[s] > A.TOF_REAR_STOP for s in A.REAR_TOFS)

    seg_renderer.update_scene(d, "clamp_cam")
    seg = seg_renderer.render()
    vis = clamp_cam_visibility(m, d, seg)
    ok_r17 = vis["eyes"] == 2 and vis["bottom"] >= 3 and vis["eye_px"] > 0

    elbow = d.xpos[m.body("arm_forearm").id]
    ok = ok_pose and ok_r10 and tof_ok and ok_r17
    print(
        f"[{key:12s}] {'PASS' if ok else 'FAIL'} | 거리 {pm['dist_m']:.3f} m (R-01) | "
        f"{pm['ref_label']} {pm['meas_z']:.3f}/목표 {pm['target_z']:.3f} m (오차 {pm['height_err_mm']:.1f} mm, R-02) | "
        f"각도차 {pm['angle_deg']:.1f}도 (R-03) | 피벗 {pm['roll_deg']:.0f}도"
    )
    print(
        f"{'':15s}책상여유 {cl['desk_mm']:.0f} mm · 가상벽 여유 {cl['wall_mm']:.0f} mm({cl['wall_geom']}) · "
        f"접촉 {d.ncon}건 (R-10, R-15) | 팔꿈치 (x {elbow[0]:.3f}, y {elbow[1]:.3f}) · "
        f"하부링크–모니터 {A.self_clearance(m, d) * 1000:.0f} mm"
    )
    tof_txt = " ".join(
        f"{s.replace('tof_', '')} {tof[s] * 1000:.0f}" if np.isfinite(tof[s]) else f"{s.replace('tof_', '')} -"
        for s in A.BOTTOM_TOFS + A.REAR_TOFS
    )
    print(f"{'':15s}ToF(mm, 아래향 {len(down)}개) {tof_txt} → {'정지 안 걸림' if tof_ok else '정지 걸림'}")
    print(
        f"{'':15s}clamp_cam 눈 {vis['eyes']}/2 (픽셀 {vis['eye_px']}) · 모니터 하단 {vis['bottom']}/{vis['bottom_n']}점 "
        f"(패널 픽셀 {vis['panel_px']}) (R-17)"
    )
    record("R-01~03", f"{key}: 거리 {pm['dist_m']:.3f} m · 오차 {pm['height_err_mm']:.1f} mm · 각도 {pm['angle_deg']:.1f}°", ok_pose)
    record("R-10/R-15", f"{key}: 책상 {cl['desk_mm']:.0f} mm · 가상벽 {cl['wall_mm']:.0f} mm · 접촉 {d.ncon}", ok_r10)
    record("R-17", f"{key}: 눈 {vis['eyes']}/2 · 하단 {vis['bottom']}/{vis['bottom_n']}", ok_r17)
    return ok


def check_fixed_height(m: mujoco.MjModel) -> bool:
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    up = np.array([0, 0, 1.0])
    core = max(A.geom_extent(m, d, m.geom(n).id, up) for n in ("arm_clamp", "base_pedestal"))
    extra_names = ("bracket_x", "bracket_y", "bracket_post", "clamp_cam_body")
    extra = max(A.geom_extent(m, d, m.geom(n).id, up) for n in extra_names)
    h_core = (core - A.DESK_Z) * 1000
    h_all = (max(core, extra) - A.DESK_Z) * 1000
    ok = h_core <= 150 and h_all <= 150
    print(
        f"[R-19 고정부 ] {'PASS' if ok else 'FAIL'} | 클램프+받침 {h_core:.0f} mm · "
        f"브래킷·클램프 카메라 포함 {h_all:.0f} mm (기준 150 mm)"
    )
    return record("R-19", f"클램프+받침 {h_core:.0f} mm, 카메라 포함 {h_all:.0f} mm", ok)


def main() -> None:
    m = A.load_model()
    moving_mass = round(sum(float(m.body(n).mass[0]) for n in A.ARM_BODIES), 3)
    monitor_mass = round(float(m.body("monitor_mount").mass[0]), 3)
    sensors = [m.sensor(i).name for i in range(m.nsensor)]
    rf = [n for i, n in enumerate(sensors) if m.sensor_type[i] == mujoco.mjtSensor.mjSENS_RANGEFINDER]
    tq = [n for n in sensors if n.endswith("_torque") and not n.startswith("wrist_ft")]

    print(f"모델: {A.SCENE.name} (MuJoCo {mujoco.__version__})")
    print(
        f"관절 {m.njnt}개 {[m.joint(i).name for i in range(m.njnt)]}, 액추에이터 {m.nu}개, "
        f"카메라 {m.ncam}개 {[m.camera(i).name for i in range(m.ncam)]}"
    )
    print(f"구동부 질량 합 {moving_mass} kg (모니터+VESA {monitor_mass} kg)")
    print(f"ToF {len(rf)}개 {rf}")
    print(f"관절 토크 센서 {len(tq)}개 {tq}")
    assert m.njnt == 6 and m.nu == 6, "6축(관절 6, 액추에이터 6) 구성이 아님"
    ok = record("센서", f"카메라 {m.ncam} · ToF {len(rf)} · 토크 {len(tq)}", {"webcam", "clamp_cam"} <= {m.camera(i).name for i in range(m.ncam)} and len(rf) == 5 and len(tq) == 6)

    seg_r = mujoco.Renderer(m, 720, 1280)
    seg_r.enable_segmentation_rendering()
    for key in A.POSES:
        ok &= check_pose(m, key, seg_r)
    seg_r.close()
    ok &= check_fixed_height(m)

    print("\n요구사항별")
    for rid in dict.fromkeys(r for r, _, _ in RESULTS):
        rows = [r for r in RESULTS if r[0] == rid]
        print(f"  {rid:10s} {'PASS' if all(x[2] for x in rows) else 'FAIL'} ({sum(x[2] for x in rows)}/{len(rows)})")
    if not ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
