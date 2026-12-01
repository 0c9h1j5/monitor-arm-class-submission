"""src/judge.py 시험. 값은 scripts/check_scene.py가 낸 실제 결과(D07 3절)에서 가져왔다."""
from judge import judge_pose, judge_keyframes, judge_r19, judge_r09, r09_stop_limit_ms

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
    """D03 R-09: 2~7 kg 100 ms, 8~10 kg 125 ms(v2.1), 서기 → 기대 눕기 이동 중은 140 ms(v2.2)."""
    assert r09_stop_limit_ms(2.0) == 100.0
    assert r09_stop_limit_ms(7.0) == 100.0
    assert r09_stop_limit_ms(8.0) == 125.0
    assert r09_stop_limit_ms(10.0) == 125.0
    assert r09_stop_limit_ms(4.0, "stand2rec") == 140.0
    assert r09_stop_limit_ms(10.0, "stand2rec") == 140.0


def test_r09_edges_and_missing():
    assert judge_r09(100.0, 6.0) and not judge_r09(100.1, 6.0)
    assert judge_r09(125.0, 10.0) and not judge_r09(125.1, 10.0)
    assert judge_r09(140.0, 10.0, "stand2rec") and not judge_r09(140.1, 10.0, "stand2rec")
    assert not judge_r09(None, 6.0)
    assert not judge_r09(float("nan"), 6.0)
