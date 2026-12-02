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


# R-09 정지 버튼: 누름 → 모니터 모든 점 5 mm/s 이하가 20 ms 이어진 시각(ms) 기준.
# v2.1 주인 결정: 모니터 8~10 kg은 125 ms. v2.2 주인 결정: 서기 → 기대 눕기 이동 중 정지는 140 ms(D03 R-09 ⑧·⑩).
# v2.4 주인 결정: 그중 10 kg 모니터만 150 ms(⑪).
R09_STOP_MS = 100.0
R09_STOP_MS_HEAVY = 125.0       # 8~10 kg
R09_HEAVY_KG = 8.0
R09_STOP_MS_STAND2REC = 140.0   # 서기 → 기대 눕기 이동 중(2~9 kg)
R09_STOP_MS_STAND2REC_10KG = 150.0  # v2.4 주인 결정: 10 kg 모니터의 서기 → 기대 눕기만
R09_10KG = 10.0
R09_MOVE_STAND2REC = "stand2rec"


def r09_stop_limit_ms(monitor_kg: float, move: str | None = None) -> float:
    """R-09 정지 기준 ms. move가 'stand2rec'(서기 → 기대 눕기 이동 중)이면 140(10 kg은 150, v2.4), 아니면 8 kg 이상 125, 그 밖 100."""
    if move == R09_MOVE_STAND2REC:
        return R09_STOP_MS_STAND2REC_10KG if monitor_kg >= R09_10KG - 1e-9 else R09_STOP_MS_STAND2REC
    return R09_STOP_MS_HEAVY if monitor_kg >= R09_HEAVY_KG - 1e-9 else R09_STOP_MS


def judge_r09(stop_ms, monitor_kg: float, move: str | None = None) -> bool:
    """정지 버튼 누름 → 20 ms 확인 정지 시간이 기준 이하. 재지 못했으면(None·NaN) FAIL."""
    if not isinstance(stop_ms, (int, float)) or isinstance(stop_ms, bool) or stop_ms != stop_ms:
        return False
    return stop_ms <= r09_stop_limit_ms(monitor_kg, move)


# R-20 (v2.3): 새 자세가 2초 넘게 이어지고 목표와 차이가 15 mm 또는 10°를 넘을 때만 움직인다.
R20_HOLD_S = 2.0
R20_POS_TOL_MM = 15.0
R20_ANG_TOL_DEG = 10.0
R20_START_LATE_S = 0.10   # 조건을 채운 뒤 이 시간 안에 움직이기 시작해야 한다(제어 주기 몫)


def judge_r20(trace: list[tuple[float, float, float, bool]]) -> bool:
    """trace = [(t, 목표와 거리 차 mm, 각도 차 °, 팔이 움직이는 중인지)] 시간순.
    PASS: ① 차이가 기준을 넘은 상태가 2초가 안 됐는데 팔이 움직이기 시작한 적이 없고
          ② 2초 넘게 이어진 경우는 2초 + 0.1 s 안에 움직이기 시작했다."""
    if not trace:
        return False
    t_since, prev_moving = None, False
    for t, e_mm, e_deg, moving in trace:
        over = e_mm > R20_POS_TOL_MM or e_deg > R20_ANG_TOL_DEG
        if not prev_moving:
            if over and t_since is None:
                t_since = t
            elif not over:
                t_since = None
            if moving and (t_since is None or t - t_since < R20_HOLD_S - 1e-9):
                return False  # 너무 일찍(또는 이유 없이) 움직임
            if not moving and t_since is not None and t - t_since > R20_HOLD_S + R20_START_LATE_S:
                return False  # 2초 넘게 이어졌는데 안 움직임
        else:
            t_since = None
        prev_moving = moving
    return True


# R-21 (v2.3): 설치·등록. 무게는 관절 토크로 추정해 정지 기준을 고르고, 입력한 VESA–화면 차이와 추정 무게중심이 30 mm 넘게 다르면 다시 재라고 알린다.
R21_COM_TOL_MM = 30.0


def r21_remeasure(input_offset_mm: tuple[float, float], com_offset_mm: tuple[float, float]) -> bool:
    """입력한 VESA → 화면 중심 차이(dx, dz)와 토크로 추정한 무게중심(x, z)이 30 mm 넘게 다르면 True(다시 재라고 알림)."""
    dx = input_offset_mm[0] - com_offset_mm[0]
    dz = input_offset_mm[1] - com_offset_mm[1]
    return (dx * dx + dz * dz) ** 0.5 > R21_COM_TOL_MM


R21_MASS_MARGIN_KG = 0.2  # 토크 무게 추정 오차(시뮬 약 −0.06 kg, 팔 질량 모델 오차 3 % 가정)보다 넉넉히


def r21_stop_limit_from_estimate(est_kg: float, move: str | None = None) -> float:
    """추정한 모니터 무게로 R-09 정지 기준을 고른다(2~7 kg 100 ms, 8~10 kg 125 ms, 서기 → 기대 눕기 140 ms).
    추정 무게가 8 kg 경계 아래 0.2 kg 안이면 무거운 쪽(8~10 kg)으로 본다: 추정이 실제보다 조금 작게 나와도 실제 무게의 기준을 고르게."""
    return r09_stop_limit_ms(est_kg + R21_MASS_MARGIN_KG, move)


# R-08 (v2.6 주인 결정): 정상 자세 10초 × 100회 시험에서 잘못 보류(두 단서 차 > 50 mm로 멈춤)는 자세마다 100회 중 1회까지 허용.
R08_MIN_IPD_PX = 40.0
R08_MAX_DIFF95_MM = 50.0
R08_MAX_FALSE_HOLD_PER_100 = 1


def judge_r08_normal(ipd_px: float, diff95_mm: float, false_holds: int, trials: int = 100) -> bool:
    """정상 자세 신뢰도: 눈 간격 ≥ 40 px, 두 단서 차 95 % ≤ 50 mm, 잘못 보류 ≤ 1/100(시행 수에 비례)."""
    if trials <= 0:
        return False
    return (ipd_px >= R08_MIN_IPD_PX and diff95_mm <= R08_MAX_DIFF95_MM
            and false_holds <= R08_MAX_FALSE_HOLD_PER_100 * trials / 100.0 + 1e-9)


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
