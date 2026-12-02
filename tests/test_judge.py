"""src/judge.py 시험. 값은 scripts/check_scene.py가 낸 실제 결과(D07 3절)에서 가져왔다."""
from judge import judge_pose, judge_keyframes, judge_r19, judge_r09, r09_stop_limit_ms, judge_r20, r21_remeasure, r21_stop_limit_from_estimate
from trigger import MoveTrigger
from judge import judge_r08_normal

# check_scene.py 실행 결과(MuJoCo 4.0.1)를 옮긴 것
REAL = {
    "seated":       dict(dist_m=0.614, height_err_mm=0.1, angle_deg=5.2, desk_clear_mm=121, wall_clear_mm=123, contacts=0),
    "lean_forward": dict(dist_m=0.507, height_err_mm=0.7, angle_deg=7.6, desk_clear_mm=74,  wall_clear_mm=102, contacts=0),
    "reclined":     dict(dist_m=0.541, height_err_mm=4.4, angle_deg=9.4, desk_clear_mm=58,  wall_clear_mm=299, contacts=0),
    "standing":     dict(dist_m=0.614, height_err_mm=0.1, angle_deg=5.2, desk_clear_mm=481, wall_clear_mm=126, contacts=0),
    "portrait":     dict(dist_m=0.596, height_err_mm=0.1, angle_deg=2.7, desk_clear_mm=74,  wall_clear_mm=109, contacts=0),
}


def ok_pose(**changes):
    return {**REAL["seated"], **changes}


def test_real_results_all_pass():
    assert all(judge_keyframes(REAL).values())


def test_distance_edges_are_inclusive():
    assert judge_pose(ok_pose(dist_m=0.50))["R-01"]
    assert judge_pose(ok_pose(dist_m=0.70))["R-01"]
    assert not judge_pose(ok_pose(dist_m=0.499))["R-01"]
    assert not judge_pose(ok_pose(dist_m=0.701))["R-01"]


def test_height_error_15mm_ok_16mm_fail():
    assert judge_pose(ok_pose(height_err_mm=15.0))["R-02"]
    assert not judge_pose(ok_pose(height_err_mm=15.1))["R-02"]


def test_angle_over_10_deg_fails():
    assert judge_pose(ok_pose(angle_deg=10.0))["R-03"]
    assert not judge_pose(ok_pose(angle_deg=10.1))["R-03"]


def test_contact_fails_r10():
    assert not judge_pose(ok_pose(contacts=1))["R-10"]


def test_desk_clearance_below_50mm_fails_r10():
    assert judge_pose(ok_pose(desk_clear_mm=50))["R-10"]
    assert not judge_pose(ok_pose(desk_clear_mm=49))["R-10"]


def test_wall_clearance_80mm_boundary_r15():
    assert judge_pose(ok_pose(wall_clear_mm=80))["R-15"]
    assert not judge_pose(ok_pose(wall_clear_mm=79))["R-15"]


def test_missing_value_is_fail_not_error():
    broken = {k: v for k, v in REAL["seated"].items() if k != "dist_m"}
    assert not judge_pose(broken)["R-01"]
    assert not judge_pose({})["R-10"]


def test_r04_needs_all_four_postures():
    only_three = {k: v for k, v in REAL.items() if k != "standing"}
    assert not judge_keyframes(only_three)["R-04"]
    assert judge_keyframes(REAL)["R-04"]


def test_r04_fails_when_one_posture_fails():
    bad = {**REAL, "reclined": {**REAL["reclined"], "angle_deg": 12.0}}
    res = judge_keyframes(bad)
    assert not res["R-04"]
    assert not res["R-03"]
    assert res["R-01"]


def test_portrait_does_not_count_for_r04():
    assert judge_keyframes({k: REAL[k] for k in ("seated", "lean_forward", "reclined", "standing")})["R-04"]


def test_clamp_height_r19():
    assert judge_r19(0.075)
    assert judge_r19(0.150)
    assert not judge_r19(0.151)
    assert not judge_r19(None)


def test_r09_limits_by_weight_and_move():
    """D03 R-09: 2~7 kg 100 ms, 8~10 kg 125 ms(v2.1), 서기 → 기대 눕기 이동 중은 140 ms(v2.2), 그중 10 kg은 150 ms(v2.4)."""
    assert r09_stop_limit_ms(2.0) == 100.0
    assert r09_stop_limit_ms(7.0) == 100.0
    assert r09_stop_limit_ms(8.0) == 125.0
    assert r09_stop_limit_ms(10.0) == 125.0
    assert r09_stop_limit_ms(4.0, "stand2rec") == 140.0
    assert r09_stop_limit_ms(9.0, "stand2rec") == 140.0
    assert r09_stop_limit_ms(10.0, "stand2rec") == 150.0   # v2.4: 10 kg만 150 ms


def test_r09_edges_and_missing():
    assert judge_r09(100.0, 6.0) and not judge_r09(100.1, 6.0)
    assert judge_r09(125.0, 10.0) and not judge_r09(125.1, 10.0)
    assert judge_r09(140.0, 9.0, "stand2rec") and not judge_r09(140.1, 9.0, "stand2rec")
    assert judge_r09(150.0, 10.0, "stand2rec") and not judge_r09(150.1, 10.0, "stand2rec")
    assert not judge_r09(126.0, 10.0)   # 다른 이동은 10 kg도 125 ms
    assert not judge_r09(None, 6.0)
    assert not judge_r09(float("nan"), 6.0)


def _trace(segments, moving_from=None, dt=0.02):
    """segments: [(길이 s, 거리 차 mm, 각도 차 °)] → trace. moving_from 시각부터 움직임."""
    out, t = [], 0.0
    for dur, e_mm, e_deg in segments:
        for _ in range(int(round(dur / dt))):
            out.append((t, e_mm, e_deg, moving_from is not None and t >= moving_from))
            t += dt
    return out


def test_r20_short_head_turn_does_not_move():
    """1초 고개 돌림(차이 80 mm·30°) 뒤 돌아옴 → 움직이지 않아야 PASS, 움직이면 FAIL."""
    seg = [(1.0, 0, 0), (1.0, 80, 30), (2.0, 0, 0)]
    assert judge_r20(_trace(seg))
    assert not judge_r20(_trace(seg, moving_from=1.5))


def test_r20_long_posture_change_moves_after_2s():
    seg = [(1.0, 0, 0), (4.0, 120, 14)]
    assert judge_r20(_trace(seg, moving_from=3.02))       # 1.0 s에 시작 → 3.0 s에 움직임
    assert not judge_r20(_trace(seg, moving_from=2.5))    # 2초 전에 움직임
    assert not judge_r20(_trace(seg))                     # 끝내 안 움직임


def test_r20_small_difference_never_moves():
    assert judge_r20(_trace([(5.0, 14.9, 9.9)]))
    assert not judge_r20(_trace([(5.0, 14.9, 9.9)], moving_from=3.0))


def test_trigger_fires_once_after_hold():
    tr = MoveTrigger()
    fired = [t for t in [i * 0.02 for i in range(200)] if tr.update(t, 50.0 if t >= 1.0 else 0.0, 0.0)]
    assert len(fired) == 1 and abs(fired[0] - 3.0) < 0.021


def test_r21_remeasure_and_stop_limit():
    assert not r21_remeasure((0.0, 85.0), (5.0, 70.0))   # 16 mm 차이 → 그대로
    assert r21_remeasure((0.0, 85.0), (0.0, 50.0))       # 35 mm 차이 → 다시 재기
    assert r21_stop_limit_from_estimate(5.7) == 100.0
    assert r21_stop_limit_from_estimate(8.3) == 125.0
    assert r21_stop_limit_from_estimate(7.85) == 125.0   # 경계 아래 0.2 kg 안 → 무거운 쪽
    assert r21_stop_limit_from_estimate(7.7) == 100.0


def test_r08_allows_one_false_hold_per_100():
    """v2.6: 정상 자세 100회 중 잘못 보류 1회까지 PASS, 2회부터 FAIL."""
    assert judge_r08_normal(48, 24, 0)
    assert judge_r08_normal(48, 24, 1)
    assert not judge_r08_normal(48, 24, 2)
    assert not judge_r08_normal(39, 24, 0)      # 눈 간격 40 px 미만
    assert not judge_r08_normal(48, 51, 0)      # 두 단서 차 95 % 50 mm 넘음
