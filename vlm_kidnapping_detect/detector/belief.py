"""誘拐の確率の計算と、戻す先の位置の計算（ROS に依存しない部分）。

kidnap_recovery_node.py から使う。test/test_belief.py で確かめる。

確率の更新は 2 状態（正常／誘拐）のベイズフィルタ：
  予測：b ← b + (1 − b)·q         … 前の判定から今までに誘拐が起きたかもしれない分
  更新：b ← L·b / (L·b + L'·(1 − b))
        「誘拐状態」と答えたとき L = P(誘拐状態 | 誘拐)、L' = P(誘拐状態 | 正常)
        「正常」と答えたとき     L = 1 − P(誘拐状態 | 誘拐)、L' = 1 − P(誘拐状態 | 正常)
遅れて届いた判定も使えるように、前のリセット（か起動）の後の判定を画像の時刻順に並べ、
確率を「正常」が続いたときの値から計算し直す（recompute）。q は判定 1 回ごとのまま。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Optional, Sequence

NORMAL = 'normal'
KIDNAPPED = 'kidnapped'
NONE = 'none'

ANCHOR_MODES = ('last_normal', 'last_below_baseline', 'last_below_threshold')


# ---------------------------------------------------------------- 確率
@dataclass
class BeliefFilter:
    p_kid_given_kid: float      # P(「誘拐状態」と答える | 誘拐)
    p_kid_given_normal: float   # P(「誘拐状態」と答える | 正常)
    q: float                    # 判定 1 回の間に誘拐される確率

    def __post_init__(self):
        for name in ('p_kid_given_kid', 'p_kid_given_normal', 'q'):
            v = getattr(self, name)
            if not 0.0 < v < 1.0:
                raise ValueError(f'{name} は 0 と 1 の間にしてください（{v}）')

    def predict(self, b: float) -> float:
        return b + (1.0 - b) * self.q

    def correct(self, b: float, label: str) -> float:
        if label == KIDNAPPED:
            lk, ln = self.p_kid_given_kid, self.p_kid_given_normal
        elif label == NORMAL:
            lk, ln = 1.0 - self.p_kid_given_kid, 1.0 - self.p_kid_given_normal
        else:
            raise ValueError(f'label は normal か kidnapped（{label}）')
        return lk * b / (lk * b + ln * (1.0 - b))

    def step(self, b: float, label: str) -> tuple[float, float]:
        """(予測した確率, 更新した確率) を返す。"""
        prior = self.predict(b)
        return prior, self.correct(prior, label)

    def baseline(self, iterations: int = 1000) -> float:
        """「正常」と答え続けたときに落ち着く確率（更新した後の値）。"""
        b = 0.0
        for _ in range(iterations):
            nb = self.step(b, NORMAL)[1]
            if abs(nb - b) < 1e-12:
                return nb
            b = nb
        return b

    def consecutive_to_cross(self, threshold: float, start: Optional[float] = None, limit: int = 100) -> int:
        """start（既定は baseline）から「誘拐状態」が何回続けばしきい値を超えるか。"""
        b = self.baseline() if start is None else start
        for n in range(1, limit + 1):
            b = self.step(b, KIDNAPPED)[1]
            if b > threshold:
                return n
        return -1


# ---------------------------------------------------------------- 位置
@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float

    def compose(self, other: 'Pose2D') -> 'Pose2D':
        """self ⊕ other（self の座標系で表した other を、self の親の座標系で表す）。"""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose2D(self.x + c * other.x - s * other.y,
                      self.y + s * other.x + c * other.y,
                      normalize_angle(self.yaw + other.yaw))

    def inverse(self) -> 'Pose2D':
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose2D(-c * self.x - s * self.y, s * self.x - c * self.y, normalize_angle(-self.yaw))


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def corrected_pose(map_then: Pose2D, odom_then: Pose2D, odom_now: Pose2D) -> Pose2D:
    """戻す先：あのときの推定位置 ⊕ (あのときの odom⁻¹ ⊕ 今の odom)。"""
    return map_then.compose(odom_then.inverse().compose(odom_now))


# ---------------------------------------------------------------- 戻す先の選び方
@dataclass
class Entry:
    """更新に使った判定 1 回分。"""
    id: int
    stamp: float                # 画像の時刻 [s]
    label: str                  # normal / kidnapped
    prior: float                # 予測した確率
    posterior: float            # 更新した確率
    map_pose: Optional[Pose2D]  # 送ったときの推定位置（取れなかったら None）
    odom_pose: Optional[Pose2D]


def select_anchor(history: Sequence[Entry], mode: str, *, baseline: float, threshold: float,
                  baseline_tolerance: float = 0.01) -> Optional[Entry]:
    """戻す先にする判定を選ぶ。history は古い順で、最後がしきい値を超えた判定。

    - last_normal：最後に「正常」と答えた判定
    - last_below_baseline：更新した確率が baseline + baseline_tolerance 以下だった最後の判定
    - last_below_threshold：更新した確率がしきい値以下だった最後の判定（超える直前）
    位置が取れていない判定は選ばない。見つからなければ None。
    """
    if mode not in ANCHOR_MODES:
        raise ValueError(f'anchor_mode は {ANCHOR_MODES} のどれか（{mode}）')
    for e in reversed(history):
        if e.map_pose is None or e.odom_pose is None:
            continue
        if mode == 'last_normal' and e.label == NORMAL:
            return e
        if mode == 'last_below_baseline' and e.posterior <= baseline + baseline_tolerance:
            return e
        if mode == 'last_below_threshold' and e.posterior <= threshold:
            return e
    return None


# ---------------------------------------------------------------- 時刻順に計算し直す
def insert_by_stamp(history: Sequence[Entry], entry: Entry) -> tuple[list[Entry], int]:
    """entry を画像の時刻順の位置に入れた新しいリストと、入れた位置を返す（同じ時刻なら後ろに入れる）。"""
    i = len(history)
    while i > 0 and history[i - 1].stamp > entry.stamp:
        i -= 1
    return list(history[:i]) + [entry] + list(history[i:]), i


def recompute(belief: BeliefFilter, start: float, history: Sequence[Entry]) -> list[Entry]:
    """history（画像の時刻順）を start から順に更新し、prior・posterior を入れ直したリストを返す。"""
    out = []
    b = start
    for e in history:
        prior, b = belief.step(b, e.label)
        out.append(replace(e, prior=prior, posterior=b))
    return out


def normal_since(history: Sequence[Entry]) -> Optional[float]:
    """最後に続いている「正常」の最初の画像の時刻。最後が「正常」でなければ None。"""
    since = None
    for e in reversed(history):
        if e.label != NORMAL:
            break
        since = e.stamp
    return since
