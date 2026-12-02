"""prompt_v3.py（プロンプト v3 の穴埋め）の単体テスト。"""
import hashlib
import os
import sys

import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..', 'vlm_kidnapping_detect', 'detector'))
from prompt_v3 import color_sequence, fill, hue_of  # noqa: E402

PROMPTS = os.path.join(HERE, '..', 'prompts')


def read(name: str) -> str:
    with open(os.path.join(PROMPTS, name), encoding='utf-8') as f:
        return f.read()


def sha(text: str) -> str:
    return hashlib.sha256(text.encode()).hexdigest()


@pytest.mark.parametrize('v3, v2', [
    ('v3_overlay.md', 'v2_overlay.md'),
    ('v3_overlay_camera.md', 'v2_overlay_camera.md'),
])
def test_default_is_same_as_v2(v3, v2):
    # 既定（5 回・1 秒ごと）で埋めた v3 は、v2 と 1 文字も違わない
    filled = fill(read(v3), 5, 1.0)
    assert filled == read(v2)
    assert sha(filled) == sha(read(v2))


def test_no_hole_left():
    for name in ('v3_overlay.md', 'v3_overlay_camera.md'):
        filled = fill(read(name), 3, 0.5)
        assert '{' not in filled and '}' not in filled


def test_colors_match_superposition_hues():
    # superposition の _color_for と同じ：古い順に色相 120（青）→ 0（赤）
    assert [hue_of(i, 5) for i in range(5)] == [120, 90, 60, 30, 0]
    assert color_sequence(5) == ['青', 'シアン', '緑', '黄', '赤']
    assert color_sequence(3) == ['青', '緑', '赤']
    assert color_sequence(1) == ['赤']
    assert color_sequence(2) == ['青', '赤']


def test_many_snapshots_start_blue_end_red_without_repeats():
    seq = color_sequence(20)
    assert seq[0] == '青' and seq[-1] == '赤'
    assert all(a != b for a, b in zip(seq, seq[1:]))


def test_numbers_in_text():
    filled = fill(read('v3_overlay.md'), 3, 0.5)
    assert '直近1.5秒間を0.5秒ごとに3回分重ねており、古い順に 青 → 緑 → 赤（最新）' in filled


def test_bad_values():
    with pytest.raises(ValueError):
        fill('x', 0, 1.0)
    with pytest.raises(ValueError):
        fill('x', 5, 0.0)
