#!/usr/bin/env python3
"""重畳画像を一定の間隔で Claude（API に直接、または Worker 経由）に送り、「正常／誘拐状態」を /vlm_judgment に出すノード。

- interval_sec ごとに、最新の /vlm_context_image（use_camera のときはカメラ画像も）を並列に送る
- enabled が false のあいだは送らない（既定 false。RViz の検知パネルの「開始」か `ros2 param set … enabled true` で送り始める）
- 送る瞬間に、画像の時刻の map→base_footprint（推定位置）と odom→base_footprint を TF から控え、判定と一緒に出す
- /kidnap_belief が holding（リセット後に待っている）のあいだは送らない
- enabled・interval_sec・use_camera・model は動いている間に変えられる（RViz の検知パネル・ros2 param set）。
  変えたことは judgments.jsonl に {"event": "param", ...} として残す
- プロンプトは既定で v3（prompts/v3_overlay*.md）。superposition_node の snapshot_count・capture_interval_sec を
  読み、送るたびにその値で穴を埋める（既定の 5 回・1 秒ごとなら v2 と同じ文）。値が変わったら、変わる前の時刻の
  重畳画像は送らない。prompt_file を指定したときは、その文をそのまま送る
- 送ったとき（status=sent）と応答が返ったとき（status=done）に、同じ id で /vlm_judgment を出す
- 送り先はパラメータ api で選ぶ（auto / anthropic / worker。要る環境変数は worker_client.py の先頭）
- 送る内容と応答は端末に出し、out_dir に judgments.jsonl・responses/ として残す。トークンと画像の base64 は出さない

既定の条件は連続判定の実験 2026_11_12_seq_claude_opus の「カメラなし」と同じ
（プロンプト v2_overlay と同じ文、claude-opus-5-5、adaptive thinking、effort medium、max_tokens 16000、5 秒おき）。
"""
import base64
import hashlib
import json
import math
import os
import signal
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import cv2  # noqa: E402
import rclpy  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from cv_bridge import CvBridge  # noqa: E402
from geometry_msgs.msg import Pose2D as Pose2DMsg  # noqa: E402
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # noqa: E402
from rcl_interfaces.msg import ParameterEvent, SetParametersResult  # noqa: E402
from rcl_interfaces.srv import GetParameters  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from tf2_ros import Buffer, TransformException, TransformListener  # noqa: E402

from vlm_kidnapping_detect.msg import KidnapBelief, VlmJudgment  # noqa: E402
import prompt_v3  # noqa: E402
from worker_client import VERDICTS, make_client, parse_verdict  # noqa: E402

JUDGMENT_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
USAGE_KEYS = ('input_tokens', 'output_tokens', 'cache_read_input_tokens', 'cache_creation_input_tokens')
MODEL_USAGE_KEYS = ('input_tokens', 'output_tokens', 'cache_read_input_tokens',
                    'cache_write_5m_tokens', 'cache_write_1h_tokens')
# 金額の目安 [USD / 100 万トークン]（入力, 出力, キャッシュの読み）。Anthropic の API の料金（2026/11 時点）。
# config/vlm_detector.yaml の prices（"モデル:入力:出力:キャッシュの読み"）で上書きできる。Haiku 5.5 は入力 10 万トークンまでの料金
DEFAULT_PRICES = ['claude-opus-5-5:4.0:20.0:0.2', 'claude-sonnet-5-5:2.0:10.0:0.1', 'claude-haiku-5-5:0.1:0.5:0.01']
# キャッシュの書き込みは入力の料金の何倍か（保持 5 分・1 時間）。キャッシュの読みを書かないときは入力の 0.1 倍にする
CACHE_WRITE_5M = 1.25
CACHE_WRITE_1H = 2.0
CACHE_READ_DEFAULT = 0.1
SUPERPOSITION_PARAMS = ('snapshot_count', 'capture_interval_sec')


def parse_prices(items) -> dict:
    """["model:in:out:cache_read", ...] → {model: (in, out, cache_read)}。cache_read は省略できる（入力の 0.1 倍）。"""
    prices = {}
    for item in items:
        model, *nums = item.split(':')
        if len(nums) == 2:
            nums.append(float(nums[0]) * CACHE_READ_DEFAULT)
        if len(nums) != 3:
            raise ValueError(f'prices の書き方が違う（"モデル:入力:出力:キャッシュの読み"）：{item}')
        prices[model] = tuple(float(x) for x in nums)
    return prices


def cache_writes(u: dict) -> tuple:
    """usage からキャッシュの書き込みのトークン数を（保持 5 分, 1 時間）で返す。内訳がなければ 5 分とみなす。"""
    detail = u.get('cache_creation') or {}
    if detail:
        return detail.get('ephemeral_5m_input_tokens') or 0, detail.get('ephemeral_1h_input_tokens') or 0
    return u.get('cache_creation_input_tokens') or 0, 0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def default_out_dir(name: str) -> str:
    return str(Path.home() / '.ros' / 'vlm_detector' / datetime.now().strftime('%Y_%m%d_%H%M%S') / name)


class VlmJudgeNode(Node):
    def __init__(self):
        super().__init__('vlm_judge_node')
        p = self.declare_parameter
        api = p('api', 'auto').value                                   # auto / anthropic / worker
        self.model = p('model', 'claude-opus-5-5').value
        self.max_tokens = p('max_tokens', 16000).value
        self.thinking_adaptive = p('thinking_adaptive', True).value   # adaptive thinking（display summarized）
        self.effort = p('effort', 'medium').value                     # 空文字なら output_config を送らない
        self.enabled = p('enabled', False).value                       # false のあいだは送らない
        self.use_camera = p('use_camera', False).value
        prompt_file = p('prompt_file', '').value                      # 空ならカメラの有無で v3 を選ぶ
        self.interval_sec = p('interval_sec', 5.0).value
        self.max_in_flight = p('max_in_flight', 6).value
        timeout_sec = p('timeout_sec', 60.0).value
        max_retries = p('max_retries', 2).value
        self.camera_tolerance_sec = p('camera_tolerance_sec', 0.2).value
        self.overlay_topic = p('overlay_topic', '/vlm_context_image').value
        self.camera_topic = p('camera_topic', '/camera/color/image_raw').value
        self.map_frame = p('map_frame', 'map').value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_footprint').value
        out_dir = p('out_dir', '').value or default_out_dir('judge')
        # 止めたときに出す金額の目安（モデルごと）
        self.prices = parse_prices(p('prices', DEFAULT_PRICES).value)
        # 重ねる回数・間隔を読む superposition のノード（v3 の穴埋めに使う）
        self.overlay_node = p('overlay_node', '/superposition_node').value

        # プロンプト：prompt_file を指定したらその文をそのまま、なければ v3 のテンプレート（カメラの有無で選ぶ）
        self.fixed_prompt = None
        self.templates = {}
        if prompt_file:
            path = Path(prompt_file)
            self.fixed_prompt = (path, path.read_text())
        else:
            share = os.path.join(get_package_share_directory('vlm_kidnapping_detect'), 'prompts')
            for camera, name in ((False, 'v3_overlay.md'), (True, 'v3_overlay_camera.md')):
                path = Path(share) / name
                self.templates[camera] = (path, path.read_text())
        # superposition の今の値（読めるまでは既定値）と、値が変わった時刻（それより前の画像は送らない）
        self.sp_values = {'snapshot_count': prompt_v3.DEFAULT_SNAPSHOT_COUNT,
                          'capture_interval_sec': prompt_v3.DEFAULT_CAPTURE_INTERVAL_SEC}
        self.sp_known = False
        self.sp_changed_at = None
        self.extra_body = {'max_tokens': self.max_tokens}
        if self.thinking_adaptive:
            self.extra_body['thinking'] = {'type': 'adaptive', 'display': 'summarized'}
        if self.effort:
            self.extra_body['output_config'] = {'effort': self.effort}

        self.out = Path(out_dir).expanduser()
        (self.out / 'responses').mkdir(parents=True, exist_ok=True)
        self.log_file = open(self.out / 'judgments.jsonl', 'a')
        self.client = make_client(api, timeout_sec, max_retries)
        self.pool = ThreadPoolExecutor(max_workers=self.max_in_flight)
        self.bridge = CvBridge()
        self.lock = threading.Lock()

        self.latest_overlay = None      # 最新の重畳画像メッセージ
        self.last_sent_stamp = None
        self.cameras = []
        self.holding = False
        self.was_enabled = None
        self.in_flight = 0
        self.next_id = 0
        self.usage_total = {'sent': 0, 'responses': 0, 'failed': 0, 'input_tokens': 0, 'output_tokens': 0,
                            'cache_read_input_tokens': 0, 'cache_creation_input_tokens': 0}
        self.usage_by_model = {}        # モデル → 入力・出力・キャッシュの読み・書き（5 分・1 時間）のトークン数（金額の目安に使う）

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(VlmJudgment, '/vlm_judgment', JUDGMENT_QOS)
        self.create_subscription(Image, self.overlay_topic, self._on_overlay, 10)
        # カメラの topic は常に購読しておき、use_camera のときだけ使う（動いている間に切り替えられるように）
        self.create_subscription(Image, self.camera_topic, self._on_camera, qos_profile_sensor_data)
        self.create_subscription(KidnapBelief, '/kidnap_belief', self._on_belief, 10)
        self.create_subscription(ParameterEvent, '/parameter_events', self._on_parameter_event, 10)
        self.sp_client = self.create_client(GetParameters, f'{self.overlay_node}/get_parameters')
        self.tick_group = MutuallyExclusiveCallbackGroup()
        self.timer = self.create_timer(self.interval_sec, self._tick, callback_group=self.tick_group)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.get_logger().info(f'[準備] 送り先 {self.client.name}（api={api}）')
        self.get_logger().info(f'[準備] モデル {self.model}・送る設定 {json.dumps(self.extra_body, ensure_ascii=False)}')
        prompt_desc = (f'{self.fixed_prompt[0]}（指定した文をそのまま送る）' if self.fixed_prompt else
                       f'v3（{self.templates[False][0].parent}/v3_overlay*.md。{self.overlay_node} の重ねる回数・間隔で埋める）')
        self.get_logger().info(f'[準備] プロンプト {prompt_desc}・'
                               f'画像 {"重畳画像＋カメラ画像" if self.use_camera else "重畳画像のみ"}・'
                               f'{self.interval_sec:g} 秒おき・同時に待つ応答は最大 {self.max_in_flight}')
        self.get_logger().info(f'[準備] 記録先 {self.out}')
        if not self.enabled:
            self.get_logger().warn('[停止中] まだ API に送らない。RViz の検知パネルの「開始」で送り始める'
                                   '（ros2 param set /vlm_judge_node enabled true でもよい）')
        self._log_event({'event': 'start', 'enabled': self.enabled, 'interval_sec': self.interval_sec,
                         'use_camera': self.use_camera, 'model': self.model})

    # ---------------------------------------------------------------- 受信
    def _on_overlay(self, msg):
        with self.lock:
            self.latest_overlay = msg

    def _on_camera(self, msg):
        with self.lock:
            self.cameras.append(msg)
            self.cameras = self.cameras[-30:]

    def _on_belief(self, msg):
        if msg.holding != self.holding:
            self.get_logger().info(f'[待機] {"リセット後なので画像を送るのを止める" if msg.holding else "待ち終わったので再開する"}')
        self.holding = msg.holding

    # ---------------------------------------------------------------- 設定を変える
    def _on_set_parameters(self, params):
        """enabled・interval_sec・use_camera・model をその場で反映する。ほかは起動のときだけ。"""
        live = {'enabled', 'interval_sec', 'use_camera', 'model'}
        for prm in params:
            if prm.name not in live:
                return SetParametersResult(successful=False,
                                           reason=f'{prm.name} は起動のときだけ決められる（変えられるのは {sorted(live)}）')
            if prm.name == 'interval_sec' and not prm.value > 0:
                return SetParametersResult(successful=False, reason='interval_sec は正の数')
            if prm.name == 'model' and not str(prm.value).strip():
                return SetParametersResult(successful=False, reason='model が空')
        for prm in params:
            before = getattr(self, prm.name)
            if before == prm.value:
                continue
            setattr(self, prm.name, prm.value)
            if prm.name == 'interval_sec':
                self.timer.cancel()
                self.destroy_timer(self.timer)
                self.timer = self.create_timer(self.interval_sec, self._tick, callback_group=self.tick_group)
            if prm.name == 'model' and prm.value not in self.prices:
                self.get_logger().warn(f'[設定] {prm.value} の料金が prices にないので、金額の目安には入れない')
            if prm.name == 'use_camera' and self.fixed_prompt:
                self.get_logger().warn('[設定] prompt_file を指定しているので、プロンプトは切り替えない')
            self.get_logger().info(f'[設定] {prm.name}：{before} → {prm.value}')
            self._log_event({'event': 'param', 'node': 'vlm_judge_node', 'name': prm.name,
                             'before': before, 'after': prm.value})
        return SetParametersResult(successful=True)

    def _on_parameter_event(self, msg):
        """superposition の重ねる回数・間隔が変わったら覚える（v3 の穴埋めに使う）。"""
        if msg.node != self.overlay_node:
            return
        for prm in list(msg.new_parameters) + list(msg.changed_parameters):
            if prm.name in SUPERPOSITION_PARAMS:
                v = prm.value
                value = v.integer_value if prm.name == 'snapshot_count' else v.double_value
                self._set_sp_value(prm.name, value, changed=True)

    def _set_sp_value(self, name, value, changed: bool):
        before = self.sp_values[name]
        self.sp_values[name] = value
        if changed and before != value:
            self.sp_changed_at = self.get_clock().now()
            self.get_logger().info(f'[設定] {self.overlay_node} の {name}：{before} → {value}'
                                   '（プロンプトもこの値で作る。これより前の重畳画像は送らない）')
            self._log_event({'event': 'param', 'node': self.overlay_node, 'name': name,
                             'before': before, 'after': value})

    def _fetch_sp_values(self):
        """起動後、superposition の今の値を 1 回読む（読めるまで _tick のたびに試す）。"""
        if self.sp_known or not self.sp_client.service_is_ready():
            return
        self.sp_known = True
        future = self.sp_client.call_async(GetParameters.Request(names=list(SUPERPOSITION_PARAMS)))

        def done(f):
            try:
                values = f.result().values
            except Exception as e:  # noqa: BLE001
                self.sp_known = False
                self.get_logger().warn(f'{self.overlay_node} の値を読めなかった：{e}')
                return
            if len(values) == 2:
                self._set_sp_value('snapshot_count', values[0].integer_value, changed=False)
                self._set_sp_value('capture_interval_sec', values[1].double_value, changed=False)
                self.get_logger().info(f'[準備] {self.overlay_node}：{self.sp_values["snapshot_count"]} 回分を'
                                       f' {self.sp_values["capture_interval_sec"]:g} 秒ごとに重ねている')
        future.add_done_callback(done)

    def _prompt(self, use_camera: bool):
        """今の設定で送るプロンプト（パス, 文, sha256, 埋めた値）。"""
        if self.fixed_prompt:
            path, text = self.fixed_prompt
            filled = None
        else:
            path, template = self.templates[use_camera]
            n, dt = self.sp_values['snapshot_count'], self.sp_values['capture_interval_sec']
            text = prompt_v3.fill(template, n, dt)
            filled = {'snapshot_count': n, 'capture_interval_sec': dt}
        return path, text, hashlib.sha256(text.encode()).hexdigest(), filled

    def _log_event(self, rec):
        rec = {'time': datetime.now().isoformat(timespec='seconds'), **rec}
        with self.lock:
            self.log_file.write(json.dumps(rec, ensure_ascii=False) + '\n')
            self.log_file.flush()

    def _lookup(self, target, stamp):
        try:
            tf = self.tf_buffer.lookup_transform(target, self.base_frame, stamp, timeout=Duration(seconds=0.2))
        except TransformException as e:
            self.get_logger().warn(f'TF {target}→{self.base_frame} が引けない：{e}')
            return None
        t = tf.transform
        return Pose2DMsg(x=t.translation.x, y=t.translation.y, theta=yaw_of(t.rotation))

    # ---------------------------------------------------------------- 送る
    def _tick(self):
        self._fetch_sp_values()
        if self.enabled != self.was_enabled:
            if self.was_enabled is not None:
                self.get_logger().warn('[開始] API に送り始める' if self.enabled else '[停止] API に送るのを止める'
                                       '（応答待ちの分は届いたら使う）')
            self.was_enabled = self.enabled
        if not self.enabled or self.holding:
            return
        with self.lock:
            overlay = self.latest_overlay
            in_flight = self.in_flight
        if overlay is None:
            self.get_logger().info('[待機] 重畳画像がまだ届いていない')
            return
        stamp = Time.from_msg(overlay.header.stamp)
        if self.last_sent_stamp is not None and stamp <= self.last_sent_stamp:
            self.get_logger().info('[待機] 前に送った後の新しい重畳画像がない')
            return
        if self.sp_changed_at is not None and stamp < self.sp_changed_at:
            self.get_logger().info('[待機] 重ねる回数・間隔を変えた後の重畳画像がまだない')
            return
        if in_flight >= self.max_in_flight:
            self.get_logger().info(f'[待機] 応答待ちが {in_flight} 件あるので、この回は送らない')
            return
        self.last_sent_stamp = stamp
        map_pose = self._lookup(self.map_frame, stamp)
        odom_pose = self._lookup(self.odom_frame, stamp)
        use_camera, model = self.use_camera, self.model
        prompt = self._prompt(use_camera)
        j = VlmJudgment(id=self.next_id, status='sent', stamp=overlay.header.stamp, label='none',
                        pose_valid=map_pose is not None and odom_pose is not None,
                        model=model, prompt_file=prompt[0].name)
        if j.pose_valid:
            j.map_pose, j.odom_pose = map_pose, odom_pose
        self.next_id += 1
        with self.lock:
            self.in_flight += 1
            self.usage_total['sent'] += 1
        self.pub.publish(j)
        self.pool.submit(self._judge, j, overlay, use_camera, model, prompt)

    def _pick_camera(self, stamp):
        end = time.monotonic() + 0.5     # カメラ画像は遅れて届くので、画像の時刻より後のものが来るまで少し待つ
        while time.monotonic() < end:
            with self.lock:
                if self.cameras and Time.from_msg(self.cameras[-1].header.stamp) >= stamp:
                    break
            time.sleep(0.01)
        with self.lock:
            cams = list(self.cameras)
        if not cams:
            return None, None
        m = min(cams, key=lambda c: abs((Time.from_msg(c.header.stamp) - stamp).nanoseconds))
        diff = (Time.from_msg(m.header.stamp) - stamp).nanoseconds * 1e-9
        return (m, diff) if abs(diff) <= self.camera_tolerance_sec else (None, diff)

    def _judge(self, j, overlay_msg, use_camera, model, prompt):
        prompt_path, prompt_text, prompt_sha, prompt_values = prompt
        t_img = Time.from_msg(j.stamp).nanoseconds * 1e-9
        stem = f'J{j.id:04d}_{t_img:.1f}'
        rec = {'id': j.id, 'image_stamp': t_img, 'sent_at': datetime.now().isoformat(timespec='seconds'),
               'api': self.client.name, 'model': model, 'extra_body': self.extra_body,
               'prompt': str(prompt_path), 'prompt_sha256': prompt_sha, 'use_camera': use_camera,
               'interval_sec': self.interval_sec, 'pose_valid': j.pose_valid}
        if prompt_values:
            rec['prompt_values'] = prompt_values
        if j.pose_valid:
            rec['map_pose'] = [j.map_pose.x, j.map_pose.y, j.map_pose.theta]
            rec['odom_pose'] = [j.odom_pose.x, j.odom_pose.y, j.odom_pose.theta]
        t0 = time.monotonic()
        try:
            images = [('overlay', self.bridge.imgmsg_to_cv2(overlay_msg, desired_encoding='bgr8'))]
            if use_camera:
                cam_msg, diff = self._pick_camera(Time.from_msg(j.stamp))
                if cam_msg is None:
                    raise RuntimeError(f'時刻の合うカメラ画像がない（いちばん近いもので {diff} 秒ずれ）')
                images.append(('camera', self.bridge.imgmsg_to_cv2(cam_msg, desired_encoding='bgr8')))
                rec['camera_time_diff_sec'] = round(diff, 3)
            content, desc = [], []
            for kind, img in images:
                ok, png = cv2.imencode('.png', img)
                cv2.imwrite(str(self.out / 'responses' / f'{stem}_{kind}.png'), img)
                rec[kind] = f'{stem}_{kind}.png'
                content.append({'type': 'image', 'source': {'type': 'base64', 'media_type': 'image/png',
                                                            'data': base64.b64encode(png.tobytes()).decode()}})
                desc.append(f'{kind} {img.shape[1]}×{img.shape[0]} PNG {len(png) / 1e3:.0f} KB')
            content.append({'type': 'text', 'text': prompt_text})
            body = {'model': model, **self.extra_body, 'messages': [{'role': 'user', 'content': content}]}
            values = (f'・{prompt_values["snapshot_count"]} 回分 {prompt_values["capture_interval_sec"]:g} 秒ごと'
                      if prompt_values else '')
            self.get_logger().info(f'[送信] #{j.id} 画像の時刻 {t_img:.1f} → {" ＋ ".join(desc)} ＋ '
                                   f'プロンプト {prompt_path.name}{values}（{model}）')
            res = self.client.call(body)
            text = ''.join(b.get('text', '') for b in res.get('content', []) if b.get('type') == 'text')
            verdict = parse_verdict(text)
            j.raw_verdict = verdict or ''
            j.label = VERDICTS.get(verdict, 'none')
            (self.out / 'responses' / f'{stem}.md').write_text(text)
            u = res.get('usage') or {}
            with self.lock:
                self.usage_total['responses'] += 1
                for k in USAGE_KEYS:
                    self.usage_total[k] += u.get(k) or 0
                per = self.usage_by_model.setdefault(model, dict.fromkeys(MODEL_USAGE_KEYS, 0))
                w5, w1 = cache_writes(u)
                per['input_tokens'] += u.get('input_tokens') or 0
                per['output_tokens'] += u.get('output_tokens') or 0
                per['cache_read_input_tokens'] += u.get('cache_read_input_tokens') or 0
                per['cache_write_5m_tokens'] += w5
                per['cache_write_1h_tokens'] += w1
            rec.update(response_model=res.get('model'), stop_reason=res.get('stop_reason'), usage=u,
                       verdict=verdict, response=f'{stem}.md')
            line = (f'[受信] #{j.id} 画像の時刻 {t_img:.1f} → 判定：{verdict or "読めず"}'
                    f'（{time.monotonic() - t0:.1f} 秒、入力 {u.get("input_tokens")}・'
                    f'出力 {u.get("output_tokens")} トークン）')
            # 「誘拐状態」と読めなかった回は WARN（端末で黄色になる）、「正常」は INFO。
            # rclpy は同じ行から違う強さで出すと ValueError になるので、行を分ける
            if j.label == 'normal':
                self.get_logger().info(line)
            else:
                self.get_logger().warn(line)
        except Exception as e:  # noqa: BLE001  失敗しても none で出して先へ進む
            rec['error'] = str(e)[:300]
            with self.lock:
                self.usage_total['failed'] += 1
            self.get_logger().error(f'[失敗] #{j.id} {str(e)[:200]}')
        j.latency_sec = time.monotonic() - t0
        j.status = 'done'
        rec.update(latency_sec=round(j.latency_sec, 2), label=j.label)
        with self.lock:
            self.in_flight -= 1
            self.log_file.write(json.dumps(rec, ensure_ascii=False) + '\n')
            self.log_file.flush()
        self.pub.publish(j)

    # ---------------------------------------------------------------- 止めたとき
    def wait_in_flight(self, timeout: float, stop: threading.Event) -> None:
        """応答待ちがなくなるまで待つ（最大 timeout 秒。stop が立ったらすぐやめる）。"""
        end = time.monotonic() + timeout
        while time.monotonic() < end and not stop.is_set():
            with self.lock:
                if self.in_flight == 0:
                    return
            time.sleep(0.1)

    def usage_report(self) -> str:
        """この回の API の合計と金額の目安を文字にし、usage_total.json に残す。"""
        with self.lock:
            total = dict(self.usage_total)
            by_model = {m: dict(v) for m, v in self.usage_by_model.items()}
            pending = self.in_flight
        lines, cost = usage_lines(total, pending, by_model, self.prices)
        (self.out / 'usage_total.json').write_text(json.dumps(
            {**total, 'pending_at_stop': pending, 'by_model': by_model,
             'prices_per_mtok': {m: list(v) for m, v in self.prices.items()},
             'cost_usd': round(cost, 4)}, ensure_ascii=False, indent=2) + '\n')
        return '\n'.join(lines)


def usage_lines(total: dict, pending: int, by_model: dict, prices: dict):
    """API の合計を出す行と、金額の目安 [USD] を返す（モデルごとの料金で足す。キャッシュの読み・書きも入れる）。"""
    lines = [f'[API の合計] 判定 {total["sent"]} 回（応答 {total["responses"]}・失敗 {total["failed"]}・'
             f'待ちきれなかった {pending} 件は含まない）',
             f'  入力 {total["input_tokens"]:,} トークン・出力 {total["output_tokens"]:,} トークン']
    cache = (total['cache_read_input_tokens'], total['cache_creation_input_tokens'])
    if any(cache):
        lines.append(f'  キャッシュ 読み {cache[0]:,}・書き {cache[1]:,} トークン')
    cost = 0.0
    for model, u in by_model.items():
        if model not in prices:
            lines.append(f'  {model}：料金が prices にないので金額に入れていない')
            continue
        price_in, price_out, price_read = prices[model]
        read = u.get('cache_read_input_tokens', 0)
        w5, w1 = u.get('cache_write_5m_tokens', 0), u.get('cache_write_1h_tokens', 0)
        c = (u['input_tokens'] * price_in + u['output_tokens'] * price_out + read * price_read
             + w5 * price_in * CACHE_WRITE_5M + w1 * price_in * CACHE_WRITE_1H) / 1e6
        cost += c
        text = f'  {model}：入力 {u["input_tokens"]:,}・出力 {u["output_tokens"]:,}'
        if read or w5 or w1:
            text += f'・キャッシュ 読み {read:,}・書き {w5 + w1:,}'
        lines.append(f'{text} トークン → 約 ${c:.2f}（入力 ${price_in:g}/100 万・出力 ${price_out:g}/100 万・'
                     f'キャッシュ 読み ${price_read:g}/100 万・書き 入力の {CACHE_WRITE_5M:g} 倍（1 時間は {CACHE_WRITE_1H:g} 倍））')
    lines.append(f'  合計 約 ${cost:.2f}')
    return lines, cost


# 止めたときに応答を待つ長さ [秒]。launch/vlm_detector.launch.py の sigterm_timeout（30 秒）より短くする
STOP_WAIT_SEC = 25.0


def main():
    rclpy.init()
    node = VlmJudgeNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C では SIGINT が 2 回届く（端末から・launch から）。2 回目で後片付けが切れないよう無視し、
        # 応答待ちが残っていれば、届くまで待ってから合計を出す（料金はかかるので合計に入れる）。
        # launch の SIGTERM（sigterm_timeout の 30 秒後）が来たら待つのをやめる
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        stop = threading.Event()
        signal.signal(signal.SIGTERM, lambda *_: stop.set())
        with node.lock:
            pending = node.in_flight
        if pending:
            print(f'[停止] 応答待ちの {pending} 件が届くのを待ってから合計を出す（最大 {STOP_WAIT_SEC:g} 秒）',
                  flush=True)
            node.wait_in_flight(STOP_WAIT_SEC, stop)
        print(node.usage_report(), flush=True)
        node.pool.shutdown(wait=False, cancel_futures=True)
        with node.lock:
            left = node.in_flight
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if left:
            os._exit(0)  # 待ちきれなかった応答のスレッドを待たずに抜ける（待つと終わるときの join で止まる）


if __name__ == '__main__':
    main()
