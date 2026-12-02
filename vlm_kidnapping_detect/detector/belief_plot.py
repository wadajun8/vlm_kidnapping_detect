"""誘拐の確率の時系列を、OpenCV で画像（BGR）に描く（kidnap_recovery_node が RViz 用に出す・止めたときに PNG に残す）。

- 横：画像の時刻（start からの秒）、縦：誘拐の確率 0〜1
- しきい値の横線は赤。VLM の判定の点は「誘拐状態」がオレンジ、「正常」が緑
- しきい値を超えた（誘拐と判断してリセットを始めた）時刻に太い縦線と「KIDNAPPED -> RESET (...)」、その後の待ちは帯で塗る
- 文字は英数字だけ（cv2.putText は日本語を描けない）
"""
from dataclasses import dataclass
from typing import Optional, Sequence

import cv2
import numpy as np

KIDNAPPED = 'kidnapped'
NORMAL = 'normal'

# 色（BGR）
BG = (255, 255, 255)
AXIS = (60, 60, 60)
GRID = (225, 225, 225)
LINE = (90, 90, 90)
THRESHOLD = (0, 0, 230)        # 赤
POINT_KIDNAPPED = (0, 140, 255)  # オレンジ
POINT_NORMAL = (40, 170, 40)     # 緑
RESET = (170, 0, 170)          # 紫（リセット開始の縦線）
HOLD = (240, 220, 245)         # 待ちの帯
MANUAL = (120, 120, 120)       # 灰色（手で確率を戻した縦線）
FONT = cv2.FONT_HERSHEY_SIMPLEX

MARGIN_L, MARGIN_R, MARGIN_T, MARGIN_B = 55, 15, 40, 35


@dataclass
class Point:
    t: float          # 画像の時刻 [s]
    prob: float       # 更新後の誘拐の確率
    label: str        # 'kidnapped' / 'normal'


@dataclass
class Reset:
    t: float          # しきい値を超えた（リセットを始めた）時刻 [s]
    kind: str         # 'initialpose' / 'global_localization' / 'manual'（手で確率を戻した）
    hold_until: float  # 待ち終わる時刻 [s]（待たないときは t と同じ）
    dry_run: bool = False


def _nice_step(span: float) -> float:
    """目盛りの間隔（1・2・5 × 10^n）を、だいたい 6 本になるように選ぶ。"""
    raw = max(span, 1e-6) / 6
    mag = 10 ** np.floor(np.log10(raw))
    for m in (1, 2, 5, 10):
        if raw <= m * mag:
            return float(m * mag)
    return float(10 * mag)


def draw_belief_plot(points: Sequence[Point], resets: Sequence[Reset], *, start: float,
                     now: float, threshold: float, window_sec: float = 0.0, width: int = 800,
                     height: int = 400, stage: int = 0, holding: bool = False,
                     title: str = 'P(kidnapped)') -> np.ndarray:
    """確率の時系列を描いた画像（height × width × 3、BGR、uint8）を返す。

    横軸は [max(start, now − window_sec), now]（window_sec が 0 以下なら start から）。時刻は start からの秒で書く。
    """
    img = np.full((height, width, 3), BG, np.uint8)
    x0, x1 = MARGIN_L, width - MARGIN_R
    y0, y1 = MARGIN_T, height - MARGIN_B          # y0 が確率 1、y1 が確率 0
    t_lo = max(start, now - window_sec) if window_sec > 0 else start
    t_hi = max(now, t_lo + 1.0)

    def px(t: float) -> int:
        return int(round(x0 + (t - t_lo) / (t_hi - t_lo) * (x1 - x0)))

    def py(p: float) -> int:
        return int(round(y1 - min(max(p, 0.0), 1.0) * (y1 - y0)))

    # 待ちの帯（格子より先に塗る）
    for r in resets:
        if r.hold_until > r.t and r.hold_until >= t_lo and r.t <= t_hi:
            cv2.rectangle(img, (max(px(r.t), x0), y0), (min(px(r.hold_until), x1), y1), HOLD, -1)

    # 格子と目盛り
    for p in np.linspace(0, 1, 6):
        y = py(p)
        cv2.line(img, (x0, y), (x1, y), GRID, 1)
        cv2.putText(img, f'{p:.1f}', (8, y + 4), FONT, 0.4, AXIS, 1, cv2.LINE_AA)
    step = _nice_step(t_hi - t_lo)
    k = np.ceil((t_lo - start) / step)
    while start + k * step <= t_hi:
        x = px(start + k * step)
        cv2.line(img, (x, y0), (x, y1), GRID, 1)
        cv2.putText(img, f'{k * step:g}', (x - 10, y1 + 15), FONT, 0.4, AXIS, 1, cv2.LINE_AA)
        k += 1
    cv2.rectangle(img, (x0, y0), (x1, y1), AXIS, 1)
    cv2.putText(img, 'time [s]', (x1 - 60, height - 5), FONT, 0.4, AXIS, 1, cv2.LINE_AA)

    # しきい値（赤）
    yt = py(threshold)
    cv2.line(img, (x0, yt), (x1, yt), THRESHOLD, 2)
    cv2.putText(img, f'threshold {threshold:g}', (x0 + 5, yt - 5), FONT, 0.45, THRESHOLD, 1,
                cv2.LINE_AA)

    # しきい値を超えた（誘拐と判断してリセットを始めた）時刻
    shown = [r for r in resets if t_lo <= r.t <= t_hi]
    for i, r in enumerate(shown):
        x = px(r.t)
        manual = r.kind == 'manual'
        color = MANUAL if manual else RESET
        cv2.line(img, (x, y0), (x, y1), color, 2 if manual else 3)
        # 文字は 2 行。右に入らなければ線の左に置き、隣どうしで重ならないよう高さを交互にずらす
        texts = (['MANUAL', '(back to baseline)'] if manual else
                 ['KIDNAPPED -> RESET', f'({"dry run" if r.dry_run else r.kind})'])
        sizes = [cv2.getTextSize(s, FONT, 0.45, 1)[0] for s in texts]
        tw = max(w for w, _ in sizes)
        th = sizes[0][1]
        tx = x + 5 if x + 5 + tw <= x1 - 2 else x - 5 - tw
        ty = y0 + 4 + (i % 2) * (2 * th + 16)
        cv2.rectangle(img, (tx - 2, ty), (tx + tw + 2, ty + 2 * th + 12), BG, -1)
        for j, s in enumerate(texts):
            cv2.putText(img, s, (tx, ty + th + 2 + j * (th + 6)), FONT, 0.45, color, 1,
                        cv2.LINE_AA)

    # 確率の線と判定の点
    visible = [pt for pt in points if t_lo <= pt.t <= t_hi]
    for a, b in zip(visible, visible[1:]):
        cv2.line(img, (px(a.t), py(a.prob)), (px(b.t), py(b.prob)), LINE, 1, cv2.LINE_AA)
    for pt in visible:
        color = POINT_KIDNAPPED if pt.label == KIDNAPPED else POINT_NORMAL
        cv2.circle(img, (px(pt.t), py(pt.prob)), 5, color, -1, cv2.LINE_AA)

    # 上：題と今の状態、凡例
    last: Optional[Point] = points[-1] if points else None
    state = f'now {last.prob:.3f}' if last else 'no judgment yet'
    state += f'  stage {stage}' + ('  HOLDING' if holding else '')
    if last:
        state += f'  last: {last.label}'
    cv2.putText(img, title, (x0, 16), FONT, 0.5, AXIS, 1, cv2.LINE_AA)
    cv2.putText(img, state, (x0 + 120, 16), FONT, 0.5, AXIS, 1, cv2.LINE_AA)
    lx = x0
    for color, name in ((POINT_KIDNAPPED, 'VLM: kidnapped'), (POINT_NORMAL, 'VLM: normal')):
        cv2.circle(img, (lx + 5, 30), 5, color, -1, cv2.LINE_AA)
        cv2.putText(img, name, (lx + 14, 34), FONT, 0.4, AXIS, 1, cv2.LINE_AA)
        lx += 130
    cv2.line(img, (lx, 30), (lx + 20, 30), THRESHOLD, 2)
    cv2.putText(img, 'threshold', (lx + 24, 34), FONT, 0.4, AXIS, 1, cv2.LINE_AA)
    lx += 100
    cv2.line(img, (lx, 30), (lx + 20, 30), RESET, 3)
    cv2.putText(img, 'kidnapped -> reset', (lx + 24, 34), FONT, 0.4, AXIS, 1, cv2.LINE_AA)
    return img
