"""6일차 기구 모델 시험: models/ xml이 치수 표와 같은지, v1·v2가 닿는지(docs/mechanism.md 4절 값)."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import check_models  # noqa: E402
import check_reach as R  # noqa: E402


def test_model_numbers_match_table():
    assert check_models.main() == 0


def solve_all(v):
    arm = R.Arm(R.MODELS[v])
    return {t["id"]: arm.solve(t["center"], t["R"]) for t in R.targets()}


def test_v2_reaches_every_target():
    for tid, (_, ep, er) in solve_all("v2").items():
        assert ep <= R.POS_TOL and er <= R.ORI_TOL, tid


def test_v1_misses_only_standing_by_about_87_mm():
    res = solve_all("v1")
    miss = {tid: ep for tid, (_, ep, er) in res.items() if not (ep <= R.POS_TOL and er <= R.ORI_TOL)}
    assert list(miss) == ["P4"]
    assert abs(miss["P4"] * 1000 - 87.4) < 1.0


def test_far_point_gives_shortfall():
    # 일부러 먼 점을 넣으면 '모자람'이 나와야 한다(교안 16쪽 검토 방법)
    for v in ("v1", "v2"):
        arm = R.Arm(R.MODELS[v])
        _, ep, _ = arm.solve(np.array([0.0, -1.5, 1.2]), np.eye(3))
        assert ep > 0.5


def test_pivot_rise_height():
    assert math.isclose(R.PIVOT_RISE_Z, 1.260, abs_tol=1e-3)
