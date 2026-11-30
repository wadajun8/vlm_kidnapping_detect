"""worker_client.py（API の経路の選び方・判定の読み方）の単体テスト。実際には送らない。"""
import os
import sys

import pytest

DETECTOR = os.path.join(os.path.dirname(__file__), '..', 'vlm_kidnapping_detect', 'detector')
sys.path.insert(0, DETECTOR)

from worker_client import choose_api, parse_verdict  # noqa: E402

WORKER = {'WORKER_URL': 'https://example.invalid', 'APP_ACCESS_TOKEN': 'x'}
ANTHROPIC = {'ANTHROPIC_API_KEY': 'x'}


@pytest.mark.parametrize(('mode', 'env', 'expected'), [
    ('auto', WORKER, 'worker'),
    ('auto', ANTHROPIC, 'anthropic'),
    ('auto', WORKER | ANTHROPIC, 'worker'),      # 両方あれば Worker
    ('anthropic', WORKER | ANTHROPIC, 'anthropic'),
    ('worker', WORKER | ANTHROPIC, 'worker'),
])
def test_choose_api(mode, env, expected):
    assert choose_api(mode, env) == expected


@pytest.mark.parametrize(('mode', 'env'), [
    ('auto', {}),
    ('auto', {'WORKER_URL': 'https://example.invalid'}),   # トークンがなければ Worker は選ばない
    ('worker', ANTHROPIC),
    ('anthropic', WORKER),
])
def test_choose_api_missing_env(mode, env):
    with pytest.raises(RuntimeError, match='export'):
        choose_api(mode, env)


def test_choose_api_bad_mode():
    with pytest.raises(ValueError):
        choose_api('openai', ANTHROPIC)


def test_error_message_has_no_secret():
    with pytest.raises(RuntimeError) as e:
        choose_api('worker', {'WORKER_URL': 'https://secret.invalid'})
    assert 'secret.invalid' not in str(e.value)


@pytest.mark.parametrize(('text', 'expected'), [
    ('根拠…\n判定：誘拐状態', '誘拐状態'),
    ('**判定：正常**', '正常'),
    ('判定：正常\n判定：誘拐状態', None),   # 2 つあれば読めない
    ('', None),                               # refusal などで本文がない
    (None, None),
])
def test_parse_verdict(text, expected):
    assert parse_verdict(text) == expected
