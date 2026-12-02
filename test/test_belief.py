"""belief.py（誘拐の確率・戻す先の位置）の単体テスト。"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'vlm_kidnapping_detect', 'detector'))

from belief import (KIDNAPPED, NORMAL, BeliefFilter, Entry, Pose2D, corrected_pose,  # noqa: E402
                    insert_by_stamp, normal_since, recompute, select_anchor)

# config/vlm_detector.yaml の既定値
F = BeliefFilter(p_kid_given_kid=0.594, p_kid_given_normal=0.086, q=0.05)
TH = 0.6


def test_two_consecutive_cross_from_baseline():
    b0 = F.baseline()
    b1 = F.step(b0, KIDNAPPED)[1]
    b2 = F.step(b1, KIDNAPPED)[1]
    assert b1 < TH < b2
    assert F.consecutive_to_cross(TH) == 2


def test_no_sticking_after_long_normal():
    b = 0.5
    for _ in range(500):
        b = F.step(b, NORMAL)[1]
    assert b == pytest.approx(F.baseline(), abs=1e-9)
    assert b > 0.01
    assert F.step(F.step(b, KIDNAPPED)[1], KIDNAPPED)[1] > TH


def test_prediction_floor():
    assert F.predict(0.0) == pytest.approx(0.05)


def test_invalid_parameters():
    with pytest.raises(ValueError):
        BeliefFilter(1.0, 0.1, 0.05)


def test_pose_compose_inverse():
    a = Pose2D(1.0, 2.0, math.radians(30))
    i = a.compose(a.inverse())
    assert (i.x, i.y, i.yaw) == pytest.approx((0, 0, 0), abs=1e-12)


def test_corrected_pose_straight():
    # 推定位置 (5, 0) を東向き、odom では北向きで 2 m 進んだ → 推定の向きで 2 m 先
    target = corrected_pose(Pose2D(5, 0, 0), Pose2D(0, 0, math.pi / 2), Pose2D(0, 2, math.pi / 2))
    assert (target.x, target.y, target.yaw) == pytest.approx((7, 0, 0), abs=1e-9)


def test_corrected_pose_turn():
    # 推定位置で北向き。odom ではその場で 90° 左に回った → 西向き
    target = corrected_pose(Pose2D(1, 1, math.pi / 2), Pose2D(3, 3, 0), Pose2D(3, 3, math.pi / 2))
    assert (target.x, target.y) == pytest.approx((1, 1), abs=1e-9)
    assert abs(target.yaw) == pytest.approx(math.pi, abs=1e-9)


def _entries():
    p = Pose2D(0, 0, 0)
    base = F.baseline()
    # 正常(落ち着き) → 誘拐 → 正常 ×3（最後は誤り） → 誘拐 → 誘拐(ここで初めて超える)
    # （「誘拐状態」の後の「正常」が 2 回以下だと、次の「誘拐状態」1 回で超える）
    labels = [NORMAL, KIDNAPPED, NORMAL, NORMAL, NORMAL, KIDNAPPED, KIDNAPPED]
    out, b = [], base
    for i, lab in enumerate(labels):
        prior, b = F.step(b, lab)
        out.append(Entry(i, float(i * 5), lab, prior, b, p, p))
    return out


def test_anchor_modes():
    h = _entries()
    base = F.baseline()
    assert [e.posterior > TH for e in h] == [False] * 6 + [True]
    assert select_anchor(h, 'last_normal', baseline=base, threshold=TH).id == 4
    assert select_anchor(h, 'last_below_baseline', baseline=base, threshold=TH).id == 0
    assert select_anchor(h, 'last_below_threshold', baseline=base, threshold=TH).id == 5


def test_anchor_skips_missing_pose():
    h = _entries()
    h[4].map_pose = None
    assert select_anchor(h, 'last_normal', baseline=F.baseline(), threshold=TH).id == 3


def test_anchor_none_and_bad_mode():
    assert select_anchor([], 'last_normal', baseline=0.04, threshold=TH) is None
    with pytest.raises(ValueError):
        select_anchor([], 'foo', baseline=0.04, threshold=TH)


# ---------------------------------------------------------------- 時刻順に計算し直す
def _e(i, t, label):
    return Entry(i, t, label, 0.0, 0.0, None, None)


def _run(arrivals):
    """届いた順に入れて計算し直し、最後の確率と履歴を返す。"""
    hist = []
    for e in arrivals:
        hist, _ = insert_by_stamp(hist, e)
        hist = recompute(F, F.baseline(), hist)
    return hist[-1].posterior, hist


def test_insert_by_stamp_order():
    hist = [_e(0, 1.0, NORMAL), _e(2, 3.0, NORMAL)]
    out, i = insert_by_stamp(hist, _e(1, 2.0, KIDNAPPED))
    assert i == 1 and [e.id for e in out] == [0, 1, 2]
    out, i = insert_by_stamp(hist, _e(3, 3.0, KIDNAPPED))   # 同じ時刻なら後ろ
    assert i == 2 and [e.id for e in out] == [0, 2, 3]
    assert [e.id for e in hist] == [0, 2]                    # 元のリストは変えない


def test_recompute_matches_in_order_steps():
    labels = [NORMAL, KIDNAPPED, NORMAL, KIDNAPPED, KIDNAPPED]
    hist = recompute(F, F.baseline(), [_e(i, float(i), lab) for i, lab in enumerate(labels)])
    b = F.baseline()
    for e, lab in zip(hist, labels):
        prior, b = F.step(b, lab)
        assert e.prior == pytest.approx(prior) and e.posterior == pytest.approx(b)


def test_late_arrival_same_as_in_order():
    in_order = [_e(0, 0.0, NORMAL), _e(1, 5.0, KIDNAPPED), _e(2, 10.0, KIDNAPPED)]
    late = [in_order[0], in_order[2], in_order[1]]          # #1 が #2 より後に届く
    b1, h1 = _run(in_order)
    b2, h2 = _run(late)
    assert b2 == pytest.approx(b1) and b2 > TH
    assert [e.id for e in h2] == [0, 1, 2]


def test_late_arrival_crossing_only_in_the_past():
    # 届いた順：誘拐状態(0)・正常(10)・正常(15)。遅れて 誘拐状態(5) が届く
    # 時刻順では 0.406 → 0.842（超える）→ 0.715 → 0.545。最新の値はしきい値以下なので、リセットしない側
    arrivals = [_e(0, 0.0, KIDNAPPED), _e(2, 10.0, NORMAL), _e(3, 15.0, NORMAL)]
    b_before, _ = _run(arrivals)
    assert b_before < TH
    b_after, hist = _run(arrivals + [_e(1, 5.0, KIDNAPPED)])
    assert [e.id for e in hist] == [0, 1, 2, 3]
    assert hist[1].posterior > TH
    assert b_after < TH


def test_normal_since():
    assert normal_since([]) is None
    assert normal_since([_e(0, 1.0, NORMAL), _e(1, 2.0, KIDNAPPED)]) is None
    hist = [_e(0, 1.0, NORMAL), _e(1, 2.0, KIDNAPPED), _e(2, 3.0, NORMAL), _e(3, 4.0, NORMAL)]
    assert normal_since(hist) == 3.0
