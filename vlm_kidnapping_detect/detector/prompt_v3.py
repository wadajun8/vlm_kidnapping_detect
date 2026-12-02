"""プロンプト v3 の穴埋め（ROS に依存しない部分）。

v3（prompts/v3_overlay*.md）は v2 の文の、重ねる回数・間隔・見ている長さ・色の並びの所だけを穴にしたもの。
既定（5 回・1 秒ごと）で埋めると v2 と 1 文字も違わない（test/test_prompt_v3.py で確かめる）。

色の並びは superposition（map_scan_superposition.py の OverlayRenderer）と同じ付け方から作る：
古い順に i = 0..n−1、t = i/(n−1)、OpenCV の色相 h = int(120·(1−t))（120 = 青、0 = 赤）。
"""
from __future__ import annotations

# OpenCV の色相（0〜180）ごとの名前。間の色相はいちばん近い名前にする
HUE_NAMES = [(120, '青'), (105, '水色'), (90, 'シアン'), (75, '青緑'), (60, '緑'),
             (45, '黄緑'), (30, '黄'), (15, '橙'), (0, '赤')]

DEFAULT_SNAPSHOT_COUNT = 5
DEFAULT_CAPTURE_INTERVAL_SEC = 1.0


def hue_of(i: int, n: int) -> int:
    """i 番目（0 が一番古い）の世代の色相。superposition の _color_for と同じ式。"""
    t = i / (n - 1) if n > 1 else 1.0
    t = max(0.0, min(1.0, t))
    return int(120 * (1.0 - t))


def color_name(hue: int) -> str:
    return min(HUE_NAMES, key=lambda hn: abs(hn[0] - hue))[1]


def color_sequence(n: int) -> list[str]:
    """古い順の色の名前（続けて同じ名前になるものは 1 つにまとめる）。"""
    names: list[str] = []
    for i in range(n):
        name = color_name(hue_of(i, n))
        if not names or names[-1] != name:
            names.append(name)
    return names


def fmt_num(x: float) -> str:
    """1.0 → '1'、0.5 → '0.5'。"""
    return f'{x:g}'


def fill(template: str, snapshot_count: int, capture_interval_sec: float) -> str:
    """v3 のテンプレートの穴を埋める。

    {snapshot_count}：重ねる回数、{capture_interval_sec}：重ねる間隔 [s]、
    {window_sec}：見ている長さ（回数 × 間隔。v2 の「直近5秒間を1秒ごとに5回分」と同じ数え方）、
    {colors}：古い順の色（「青 → シアン → 緑 → 黄 → 赤」）
    """
    if snapshot_count < 1:
        raise ValueError(f'snapshot_count は 1 以上（{snapshot_count}）')
    if capture_interval_sec <= 0:
        raise ValueError(f'capture_interval_sec は正（{capture_interval_sec}）')
    values = {
        '{snapshot_count}': str(snapshot_count),
        '{capture_interval_sec}': fmt_num(capture_interval_sec),
        '{window_sec}': fmt_num(snapshot_count * capture_interval_sec),
        '{colors}': ' → '.join(color_sequence(snapshot_count)),
    }
    out = template
    for key, value in values.items():
        out = out.replace(key, value)
    return out
