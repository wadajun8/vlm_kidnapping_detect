"""belief_plot.py（誘拐の確率のグラフ）の単体テスト。"""
import os
import sys

import numpy as np

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..', 'vlm_kidnapping_detect', 'detector'))

from belief_plot import (MANUAL, MARGIN_B, MARGIN_L, MARGIN_R, MARGIN_T,  # noqa: E402
                         POINT_KIDNAPPED, RESET, THRESHOLD, Point, Reset, draw_belief_plot)


def _red_rows(img):
    """しきい値の赤（THRESHOLD）で塗られた画素が多い行。"""
    mask = np.all(img == THRESHOLD, axis=2)
    return np.where(mask.sum(axis=1) > img.shape[1] // 2)[0]


def test_size_and_dtype():
    img = draw_belief_plot([], [], start=0.0, now=10.0, threshold=0.6, width=640, height=320)
    assert img.shape == (320, 640, 3) and img.dtype == np.uint8


def test_empty_and_single_point_do_not_fail():
    draw_belief_plot([], [], start=5.0, now=5.0, threshold=0.6)
    draw_belief_plot([Point(5.0, 0.2, 'normal')], [], start=5.0, now=5.0, threshold=0.6)


def test_threshold_line_is_red_at_expected_row():
    h = 400
    img = draw_belief_plot([], [], start=0.0, now=60.0, threshold=0.6, height=h)
    y_expected = round((h - MARGIN_B) - 0.6 * ((h - MARGIN_B) - MARGIN_T))
    rows = _red_rows(img)
    assert len(rows) > 0 and min(abs(rows - y_expected)) <= 1


def test_kidnapped_point_is_orange_and_reset_line_is_drawn():
    w, h = 800, 400
    pts = [Point(10.0, 0.1, 'normal'), Point(15.0, 0.4, 'kidnapped'),
           Point(20.0, 0.8, 'kidnapped')]
    img = draw_belief_plot(pts, [Reset(20.0, 'initialpose', 30.0)], start=0.0, now=40.0,
                           threshold=0.6, width=w, height=h)
    x = round(MARGIN_L + 15.0 / 40.0 * ((w - MARGIN_R) - MARGIN_L))
    y = round((h - MARGIN_B) - 0.4 * ((h - MARGIN_B) - MARGIN_T))
    assert tuple(img[y, x]) == POINT_KIDNAPPED
    xr = round(MARGIN_L + 20.0 / 40.0 * ((w - MARGIN_R) - MARGIN_L))
    column = np.all(img[:, xr] == RESET, axis=1)
    assert column.sum() > (h - MARGIN_B - MARGIN_T) // 2


def test_window_hides_old_points():
    pts = [Point(1.0, 0.9, 'kidnapped')]
    img = draw_belief_plot(pts, [], start=0.0, now=500.0, threshold=0.6, window_sec=60.0)
    assert not np.all(img == POINT_KIDNAPPED, axis=2)[MARGIN_T + 1:-MARGIN_B - 1].any()


def test_manual_reset_is_gray_not_purple():
    w, h = 800, 400
    img = draw_belief_plot([], [Reset(20.0, 'manual', 20.0)], start=0.0, now=40.0,
                           threshold=0.6, width=w, height=h)
    xr = round(MARGIN_L + 20.0 / 40.0 * ((w - MARGIN_R) - MARGIN_L))
    assert np.all(img[:, xr] == MANUAL, axis=1).sum() > (h - MARGIN_B - MARGIN_T) // 2
    assert not np.all(img[MARGIN_T:h - MARGIN_B, xr] == RESET, axis=1).any()
