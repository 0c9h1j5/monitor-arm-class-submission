"""자세 바꿈 추종 시작 조건(D03 R-20, v2.3 주인 결정).

새 자세(머리 위치·얼굴 방향으로 정한 화면 목표)와 지금 화면의 차이가 거리 15 mm 또는 각도 10°를 넘는 상태가
2초 넘게 이어질 때만 움직이기 시작한다. 그보다 짧게 고개를 돌렸다 돌아오면 따라가지 않는다.
눈동자 움직임은 입력에 넣지 않는다(목표는 머리 자세로만 정함).
"""
from __future__ import annotations

HOLD_S = 2.0          # 새 자세 유지 시간
POS_TOL_MM = 15.0     # R-02와 같은 크기
ANG_TOL_DEG = 10.0    # R-03과 같은 크기


def exceeds(err_mm: float, err_deg: float) -> bool:
    return err_mm > POS_TOL_MM or err_deg > ANG_TOL_DEG


class MoveTrigger:
    """시간 순서로 (t, 거리 차 mm, 각도 차 °)를 넣으면, 움직이기 시작할 때 True를 한 번 돌려준다."""

    def __init__(self, hold_s: float = HOLD_S):
        self.hold_s = hold_s
        self.t_since: float | None = None
        self.fired = False

    def update(self, t: float, err_mm: float, err_deg: float) -> bool:
        if not exceeds(err_mm, err_deg):
            self.t_since = None
            self.fired = False
            return False
        if self.t_since is None:
            self.t_since = t
        if not self.fired and t - self.t_since >= self.hold_s - 1e-9:
            self.fired = True
            return True
        return False
