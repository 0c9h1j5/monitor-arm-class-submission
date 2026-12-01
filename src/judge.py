"""요구사항 판정 함수 (D03 요구사항 명세 기준).

키프레임 하나를 재서 나온 값을 dict로 받아 R별로 PASS/FAIL을 돌려준다.
사람이 쓴 시험(tests/test_judge.py)을 통과하도록 만들었고, 기준 숫자는 D03 그대로다.
측정은 scripts/check_scene.py가 하고, 이 파일은 판정만 한다.

값이 빠져 있으면 오류로 멈추지 않고 FAIL로 본다(재지 않은 것을 통과시키지 않는다).
"""

# D03 기준값. (잠정)은 D03에서도 잠정이다.
DIST_MIN_M, DIST_MAX_M = 0.50, 0.70   # R-01
HEIGHT_TOL_MM = 15.0                   # R-02 (잠정)
ANGLE_MAX_DEG = 10.0                   # R-03 (잠정)
DESK_CLEAR_MIN_MM = 50.0               # R-10 책상 여유 (잠정)
WALL_CLEAR_MIN_MM = 80.0               # R-15 가상 벽 여유
CLAMP_MAX_ABOVE_DESK_M = 0.150         # R-19

# R-04가 요구하는 4가지 작업 자세. 세로 피벗(portrait)은 R-06 쪽이라 여기 넣지 않는다.
POSTURES = ("seated", "lean_forward", "reclined", "standing")


def _get(result: dict, key: str):
    """값이 없거나 숫자가 아니면 None."""
    v = result.get(key)
    return v if isinstance(v, (int, float)) and not isinstance(v, bool) else None


def judge_r01(result: dict) -> bool:
    v = _get(result, "dist_m")
    return v is not None and DIST_MIN_M <= v <= DIST_MAX_M


def judge_r02(result: dict) -> bool:
    v = _get(result, "height_err_mm")
    return v is not None and v <= HEIGHT_TOL_MM


def judge_r03(result: dict) -> bool:
    v = _get(result, "angle_deg")
    return v is not None and v <= ANGLE_MAX_DEG


def judge_r10(result: dict) -> bool:
    """책상 여유 50 mm 이상, 접촉 0건. (뒷벽 80 mm는 R-15)"""
    desk = _get(result, "desk_clear_mm")
    contacts = _get(result, "contacts")
    return desk is not None and contacts is not None and desk >= DESK_CLEAR_MIN_MM and contacts == 0


def judge_r15(result: dict) -> bool:
    v = _get(result, "wall_clear_mm")
    return v is not None and v >= WALL_CLEAR_MIN_MM


def judge_r19(clamp_top_above_desk_m) -> bool:
    """고정부(C-클램프 + 받침) 최고점이 책상면 위 150 mm 이하."""
    return (
        isinstance(clamp_top_above_desk_m, (int, float))
        and not isinstance(clamp_top_above_desk_m, bool)
        and clamp_top_above_desk_m <= CLAMP_MAX_ABOVE_DESK_M
    )


def judge_pose(result: dict) -> dict[str, bool]:
    """키프레임 하나의 측정값 → {R 번호: 통과 여부} (이 값으로 판정할 수 있는 R만)."""
    return {
        "R-01": judge_r01(result),
        "R-02": judge_r02(result),
        "R-03": judge_r03(result),
        "R-10": judge_r10(result),
        "R-15": judge_r15(result),
    }


def judge_keyframes(results: dict[str, dict]) -> dict[str, bool]:
    """키프레임 이름 → 측정값 dict를 받아 R별 결과를 낸다.

    R-01·R-02·R-03·R-10·R-15는 주어진 키프레임 전부에서 통과해야 PASS.
    R-04는 4가지 자세(POSTURES)가 모두 있고 각각 R-01~R-03을 통과해야 PASS.
    """
    per_pose = {name: judge_pose(r) for name, r in results.items()}
    out: dict[str, bool] = {}
    for r in ("R-01", "R-02", "R-03", "R-10", "R-15"):
        out[r] = bool(per_pose) and all(p[r] for p in per_pose.values())
    out["R-04"] = all(
        name in per_pose and all(per_pose[name][r] for r in ("R-01", "R-02", "R-03"))
        for name in POSTURES
    )
    return dict(sorted(out.items()))


def label(passed: bool) -> str:
    return "PASS" if passed else "FAIL"
