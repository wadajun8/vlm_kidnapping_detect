"""Claude Worker の呼び出しと、応答の「判定：」行の読み方。

呼び方は CLAUDE_WORKER_DEV_GUIDE.md に従う（環境変数 WORKER_URL・APP_ACCESS_TOKEN、POST /v1/messages）。
読み方は ai_token_program/tools/vlm_judge/verdict.py・live_judge.py と同じ規則。
トークンの値はどこにも出さない。
"""
from __future__ import annotations

import os
import re
import time

import requests

RETRY_STATUS = {429, 500, 502, 503, 504}
VERDICT_LINE = re.compile(r"^[\s>*`-]*判定\s*[：:]\s*(.*?)[\s*`]*$")
VERDICTS = {'正常': 'normal', '誘拐状態': 'kidnapped'}


def parse_verdict(text: str):
    """「判定：」の行がちょうど 1 つで、中身が 正常 / 誘拐状態 なら、その文字列を返す。"""
    found = [m.group(1).strip() for line in (text or '').splitlines() if (m := VERDICT_LINE.match(line))]
    return found[0] if len(found) == 1 and found[0] in VERDICTS else None


class WorkerClient:
    def __init__(self, timeout_sec: float, max_retries: int):
        missing = [k for k in ('WORKER_URL', 'APP_ACCESS_TOKEN') if not os.environ.get(k)]
        if missing:
            raise RuntimeError(f'環境変数 {", ".join(missing)} がありません（source してから起動してください）')
        self.endpoint = os.environ['WORKER_URL'].rstrip('/') + '/v1/messages'
        self.headers = {'x-api-key': os.environ['APP_ACCESS_TOKEN'], 'content-type': 'application/json'}
        self.timeout_sec = timeout_sec
        self.max_retries = max_retries

    def call(self, body: dict) -> dict:
        for attempt in range(self.max_retries + 1):
            try:
                r = requests.post(self.endpoint, headers=self.headers, json=body, timeout=self.timeout_sec)
            except requests.RequestException as e:
                if attempt < self.max_retries:
                    time.sleep(2 ** attempt)
                    continue
                raise RuntimeError(f'Network error: {type(e).__name__}') from None
            if r.status_code in RETRY_STATUS and attempt < self.max_retries:
                time.sleep(2 ** attempt)
                continue
            if not r.ok:
                raise RuntimeError(f'HTTP {r.status_code}: {r.text[:300]}')
            return r.json()
        raise RuntimeError('unreachable')
