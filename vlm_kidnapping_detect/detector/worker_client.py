"""Claude の呼び出し（2 つの経路）と、応答の「判定：」行の読み方。

【API の経路】vlm_judge_node のパラメータ api で選ぶ（config/vlm_detector.yaml、launch の api:=）
  - anthropic：Claude の API に直接送る（公式の anthropic SDK。`pip install anthropic` が要る）
        環境変数 ANTHROPIC_API_KEY を設定した端末で起動する
  - worker   ：Claude Cloudflare Worker 経由で送る（作者の環境。POST {WORKER_URL}/v1/messages）
        環境変数 WORKER_URL・APP_ACCESS_TOKEN を設定した端末で起動する
  - auto（既定）：WORKER_URL があれば worker、なければ ANTHROPIC_API_KEY があれば anthropic。どちらもなければ止まる
  どちらの経路でも、送る中身（モデル・thinking・effort・画像・プロンプト）は同じ。応答は dict で返す。
  鍵・トークンの値はどこにも出さない。

読み方は ai_token_program/tools/vlm_judge/verdict.py・live_judge.py と同じ規則。
"""
from __future__ import annotations

import os
import re
import time
from collections.abc import Mapping
from typing import Any, Final, Literal, Protocol, get_args

ApiMode = Literal['auto', 'anthropic', 'worker']
ApiName = Literal['anthropic', 'worker']

API_MODES: Final = get_args(ApiMode)
WORKER_ENV: Final = ('WORKER_URL', 'APP_ACCESS_TOKEN')
ANTHROPIC_ENV: Final = 'ANTHROPIC_API_KEY'
RETRY_STATUS: Final = frozenset({429, 500, 502, 503, 504})
VERDICT_LINE: Final = re.compile(r"^[\s>*`-]*判定\s*[：:]\s*(.*?)[\s*`]*$")
VERDICTS: Final = {'正常': 'normal', '誘拐状態': 'kidnapped'}
SETUP_HINT: Final = (
    'Claude の API を直接使うなら `export ANTHROPIC_API_KEY=<your-key>`、'
    'Worker を使うなら `export WORKER_URL=https://<your-worker>` と `export APP_ACCESS_TOKEN=<token>` '
    'をしてから起動してください')


class ClaudeClient(Protocol):
    """Messages API の本文を受け取り、応答を dict で返すもの。"""

    name: ApiName

    def call(self, body: dict[str, Any]) -> dict[str, Any]: ...


def parse_verdict(text: str | None) -> str | None:
    """「判定：」の行がちょうど 1 つで、中身が 正常 / 誘拐状態 なら、その文字列を返す。"""
    lines = (text or '').splitlines()
    found = [m.group(1).strip() for line in lines if (m := VERDICT_LINE.match(line))]
    return found[0] if len(found) == 1 and found[0] in VERDICTS else None


def choose_api(mode: str, env: Mapping[str, str] | None = None) -> ApiName:
    """使う経路を決める。要る環境変数がなければ RuntimeError。"""
    env = os.environ if env is None else env
    if mode not in API_MODES:
        raise ValueError(f'api は {API_MODES} のどれか（{mode}）')
    missing_worker = [k for k in WORKER_ENV if not env.get(k)]
    has_anthropic = bool(env.get(ANTHROPIC_ENV))
    match mode:
        case 'auto' if not missing_worker:
            return 'worker'
        case 'auto' if has_anthropic:
            return 'anthropic'
        case 'auto':
            raise RuntimeError(f'API の環境変数がありません。{SETUP_HINT}')
        case 'worker' if missing_worker:
            raise RuntimeError(f'環境変数 {", ".join(missing_worker)} がありません。{SETUP_HINT}')
        case 'anthropic' if not has_anthropic:
            raise RuntimeError(f'環境変数 {ANTHROPIC_ENV} がありません。{SETUP_HINT}')
    return mode  # type: ignore[return-value]


def make_client(mode: str, timeout_sec: float, max_retries: int) -> ClaudeClient:
    """api の値から呼び出し用のクライアントを作る。client.name が使った経路。"""
    cls = WorkerClient if choose_api(mode) == 'worker' else AnthropicClient
    return cls(timeout_sec, max_retries)


class AnthropicClient:
    """Claude の API に直接送る（公式の anthropic SDK）。鍵は SDK が ANTHROPIC_API_KEY から読む。"""

    name: ApiName = 'anthropic'

    def __init__(self, timeout_sec: float, max_retries: int) -> None:
        try:
            import anthropic
        except ImportError:
            raise RuntimeError('anthropic のパッケージがありません（`pip install anthropic`）') from None
        # 429・5xx・通信エラーの再試行は SDK が max_retries 回まで行う
        self._client = anthropic.Anthropic(timeout=timeout_sec, max_retries=max_retries)

    def call(self, body: dict[str, Any]) -> dict[str, Any]:
        # stop_reason が refusal（安全のための判定で断られた）でも例外にはならない。
        # そのときは「判定：」の行がないので、判定が読めない回として扱われる
        return self._client.messages.create(**body).model_dump(mode='json')


class WorkerClient:
    """Claude Cloudflare Worker 経由で送る（環境変数 WORKER_URL・APP_ACCESS_TOKEN）。"""

    name: ApiName = 'worker'

    def __init__(self, timeout_sec: float, max_retries: int) -> None:
        import requests

        if missing := [k for k in WORKER_ENV if not os.environ.get(k)]:
            raise RuntimeError(f'環境変数 {", ".join(missing)} がありません。{SETUP_HINT}')
        self._requests = requests
        self._endpoint = os.environ['WORKER_URL'].rstrip('/') + '/v1/messages'
        self._headers = {'x-api-key': os.environ['APP_ACCESS_TOKEN'],
                         'content-type': 'application/json'}
        self._timeout_sec = timeout_sec
        self._max_retries = max_retries

    def call(self, body: dict[str, Any]) -> dict[str, Any]:
        for attempt in range(self._max_retries + 1):
            last = attempt == self._max_retries
            try:
                r = self._requests.post(self._endpoint, headers=self._headers, json=body,
                                        timeout=self._timeout_sec)
            except self._requests.RequestException as e:
                if last:
                    raise RuntimeError(f'Network error: {type(e).__name__}') from None
            else:
                if r.ok:
                    return r.json()
                if last or r.status_code not in RETRY_STATUS:
                    raise RuntimeError(f'HTTP {r.status_code}: {r.text[:300]}')
            time.sleep(2 ** attempt)
        raise AssertionError('unreachable')
