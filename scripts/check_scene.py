"""D07 장면 정적 확인 코드 (scenes/monitor_arm.xml, v2.0 사진형 수직 다관절 6축).

MONITOR_ARM_NOWALL=1이면 뒷벽 없는 장면: 벽 대신 책상 뒤 끝 밖 돌출을 적는다.

5개 키프레임에서 R-01~R-03, R-10(책상 50 mm·가상 벽 80 mm·접촉 0), R-15(가상 벽 80 mm 해),
R-17(베이스 앞면 카메라에 모니터 하단과 그 아래 책상·물품이 보임, 눈·목은 참고), R-19(고정부 높이 150 mm 이하)를 판정한다.
움직이는 시험(R-05, R-06, R-13, R-14, R-15 정지, R-16)은 sim_safety.py에서 본다.

실행 예:
    uv run --with mujoco==4.0.1 --with numpy python scripts/check_scene.py
"""
from __future__ import annotations

import mujoco
import numpy as np

import sys
from pathlib import Path

import armlib as A

# 판정 기준(D03 숫자)은 src/judge.py에 둔다(5일차). 여기서는 재고, PASS/FAIL은 judge로 낸다.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
import judge  # noqa: E402

RESULTS: list[tuple[str, str, bool]] = []


def record(rid: str, text: str, ok: bool) -> bool:
    RESULTS.append((rid, text, ok))
    return ok


def seg_counts(m, seg: np.ndarray) -> dict:
    """세그멘테이션 렌더에서 눈 구와 모니터 패널 픽셀 수(그림 확인용 보조 값)."""
    ids, typ = seg[..., 0], seg[..., 1]
    geom_t = int(mujoco.mjtObj.mjOBJ_GEOM)

    def count(name):
        return int(np.sum((ids == m.geom(name).id) & (typ == geom_t)))

    return {"eye_px": count("eye_left") + count("eye_right"), "panel_px": count("monitor_panel")}


def check_pose(m: mujoco.MjModel, key: str, seg_renderer) -> bool:
    d = mujoco.MjData(m)
    A.reset_to_key(m, d, key)
    for _ in range(500):  # 1.0 s 물리 진행
        mujoco.mj_step(m, d)

    pm = A.pose_metrics(m, d)
    cl = A.clearances(m, d)
    jr = judge.judge_pose(dict(dist_m=pm["dist_m"], height_err_mm=pm["height_err_mm"], angle_deg=pm["angle_deg"],
                               desk_clear_mm=cl["desk_mm"], wall_clear_mm=(1e9 if A.NO_WALL else cl["wall_mm"]), contacts=int(d.ncon)))
    ok_pose = jr["R-01"] and jr["R-02"] and jr["R-03"]
    ok_r10 = jr["R-10"] and jr["R-15"]

    arm = A.arm_body_ids(m)
    tof = {s: A.tof_cone(m, d, s, arm) for s in A.BOTTOM_TOFS + A.REAR_TOFS}
    # 정지 상태에서 근접 정지가 잘못 걸리지 않는지 (아래 향한 하단 센서만, 후면은 항상)
    down = [s for s in A.BOTTOM_TOFS if d.site_xmat[m.site(s).id].reshape(3, 3)[2, 2] < -0.7]
    hits = A.bottom_tof_hits(m, d, arm)
    gap = A.bottom_gap(m, d, arm)
    tof_ok = gap > A.TOF_BOTTOM_STOP and all(tof[s] > A.TOF_REAR_STOP for s in A.REAR_TOFS)

    seg_renderer.update_scene(d, "clamp_cam")
    seg = seg_renderer.render()
    vis = A.clamp_visibility(m, d)
    vis.update(seg_counts(m, seg))
    ok_r17 = vis["ok"]
    r17_how = "카메라"
    if not ok_r17 and vis["below"] >= 3 and len(down) == 3 and len(hits) >= 3 * 19 // 2:
        # v2.3: 카메라가 모니터 하단 모서리를 못 봐도(서기에서 앞팔이 가림) 그 아래 영역은 보이고, VESA 판 아래 ToF 3개가
        # 모서리 밑 책상을 본다(광선 절반 넘게 책상·물품에 닿음, 정지 거리 밖)
        ok_r17 = gap > A.TOF_BOTTOM_STOP
        r17_how = f"카메라 하단 가림 → VESA 판 아래 ToF 3개(광선 {len(hits)}/57이 책상에 닿음, 하단–책상 {gap * 1000:.0f} mm)"
    elbow = d.xpos[m.body("j3_link").id]
    lean = key == "lean_forward"  # v1.3: 숙이기는 거북목 경고 정지 자세(R-18). R-01~R-04 대상이 아니다
    ok = (ok_pose or lean) and ok_r10 and tof_ok
    lean = key == "lean_forward"
    tag = "참고, R-01~R-03 적용 제외: R-18 거북목 정지 자세" if lean else None
    print(
        f"[{key:12s}] {'PASS' if ok else 'FAIL'}{' (R-18 판정)' if lean else ''} | 거리 {pm['dist_m']:.3f} m ({tag or 'R-01'}) | "
        f"화면 중심 z {pm['meas_z']:.3f} m · 시선선에서 {pm['height_err_mm']:.1f} mm ({'참고' if lean else 'R-02'}) | "
        f"법선–얼굴 정면 {pm['angle_deg']:.1f}도 ({'참고' if lean else 'R-03'}) | 머리 피치 {pm['head_pitch_deg']:+.1f}° · 화면 틸트 {pm['screen_tilt_deg']:+.1f}° | 피벗 {pm['roll_deg']:.0f}도"
    )
    print(
        f"{'':15s}책상여유 {cl['desk_mm']:.0f} mm · " + (f"뒤 돌출 {cl['protr_mm']:+.0f} mm(벽 없음) · " if A.NO_WALL else f"가상벽 여유 {cl['wall_mm']:.0f} mm({cl['wall_geom']}) · ") + f"접촉 {d.ncon}건 (R-10, R-15) | 팔꿈치 (x {elbow[0]:.3f}, y {elbow[1]:.3f}) · "
        f"자기 여유 {A.self_clearance(m, d) * 1000:.0f} mm(링크·머리·모니터)"
    )
    tof_txt = " ".join(
        f"{s.replace('tof_', '')} {tof[s] * 1000:.0f}" if np.isfinite(tof[s]) else f"{s.replace('tof_', '')} -"
        for s in A.BOTTOM_TOFS + A.REAR_TOFS
    )
    print(f"{'':15s}ToF(mm, VESA 판 뒤 {len(A.REAR_TOFS)}개 · 아래 {len(down)}개) {tof_txt} · 아래 ToF가 본 물체–모니터 하단 {gap * 1000:.0f} mm → {'정지 안 걸림' if tof_ok else '정지 걸림'}")
    eyes = int(vis["eye_left_site"]) + int(vis["eye_right_site"])
    print(
        f"{'':15s}{'PASS' if ok_r17 else 'FAIL'} [{r17_how}] 베이스 카메라(clamp_cam) 모니터 하단 {vis['bottom']}/{vis['bottom_n']}점 · "
        f"그 아래 책상·물품(+30 mm) {vis['below']}/{vis['bottom_n']}점 (R-17) | 참고: 눈 {eyes}/2 · 목 {'O' if vis['neck'] else 'X'} · "
        f"어깨(몸통) {'O' if vis['shoulder_right'] else 'X'}"
    )
    if lean:
        sc = A.self_clearance(m, d) * 1000
        record("R-18", f"{key}: 거북목 경고 정지 자세 벽 {cl['wall_mm']:.0f} mm · 자기 {sc:.0f} mm · 접촉 {d.ncon} "
                       f"(참고 거리 {pm['dist_m']:.3f} m · 높이 오차 {pm['height_err_mm']:.1f} mm · 각도 {pm['angle_deg']:.1f}°)",
               (A.NO_WALL or cl["wall_mm"] >= 80.0) and sc >= 5.0 and d.ncon == 0)
    else:
        record("R-01", f"{key}: {pm['dist_m']:.3f} m", 0.50 <= pm["dist_m"] <= 0.70)
        record("R-02", f"{key}: {pm['height_err_mm']:.1f} mm", pm["height_err_mm"] <= 15.0)
        record("R-03", f"{key}: {pm['angle_deg']:.1f}°", pm["angle_deg"] <= 10.0)
        if key != "portrait":
            record("R-04", f"{key}: R-01~R-03 {'모두 통과' if ok_pose else '실패'}", ok_pose)
    record("R-10/R-15", f"{key}: 책상 {cl['desk_mm']:.0f} mm · " + (f"뒤 돌출 {cl['protr_mm']:+.0f} mm" if A.NO_WALL else f"가상벽 {cl['wall_mm']:.0f} mm") + f" · 접촉 {d.ncon}", ok_r10)
    record("R-17", f"{key}: 하단 {vis['bottom']}/{vis['bottom_n']} · 아래 {vis['below']}/{vis['bottom_n']}"
                   + ("" if r17_how == "카메라" else f" ({r17_how})"), ok_r17)
    return ok and ok_r17


def check_fixed_height(m: mujoco.MjModel) -> bool:
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    up = np.array([0, 0, 1.0])
    core = max(A.geom_extent(m, d, m.geom(n).id, up) for n in ("arm_clamp", "base_pedestal"))
    extra_names = ("base_cam_panel", "clamp_cam_lens")
    extra = max(A.geom_extent(m, d, m.geom(n).id, up) for n in extra_names)
    h_core = (core - A.DESK_Z) * 1000
    h_all = (max(core, extra) - A.DESK_Z) * 1000
    ok = judge.judge_r19(max(core, extra) - A.DESK_Z)
    print(
        f"[R-19 고정부 ] {'PASS' if ok else 'FAIL'} | L자 받침+고정 기둥 {h_core:.0f} mm · "
        f"카메라 창 포함 {h_all:.0f} mm (기준 150 mm)"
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
    assert m.nu == 6 and m.njnt == 6 and m.neq == 0, "v2.0 수직 다관절 6축(구동 6, 종속 관절 없음) 구성이 아님"
    ok = record("센서", f"카메라 {m.ncam} · ToF {len(rf)} · 토크 {len(tq)}", {"webcam", "clamp_cam"} <= {m.camera(i).name for i in range(m.ncam)} and len(rf) == len(A.REAR_TOFS) + len(A.BOTTOM_TOFS) == 5 and len(tq) == 6)

    seg_r = mujoco.Renderer(m, 720, 1280)
    seg_r.enable_segmentation_rendering()
    for key in A.POSES:
        ok &= check_pose(m, key, seg_r)
    seg_r.close()
    ok &= check_fixed_height(m)

    print("\n요구사항별")
    for rid in dict.fromkeys(r for r, _, _ in RESULTS):
        rows = [r for r in RESULTS if r[0] == rid]
        bad = [x[1].split(":")[0] for x in rows if not x[2]]
        print(f"  {rid:10s} {'PASS' if not bad else 'FAIL'} ({sum(x[2] for x in rows)}/{len(rows)})"
              + (f" 실패: {', '.join(bad)}" if bad else ""))
    if not ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
