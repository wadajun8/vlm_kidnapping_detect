#!/usr/bin/env python3
"""重畳画像を一定の間隔で Claude（API に直接、または Worker 経由）に送り、「正常／誘拐状態」を /vlm_judgment に出すノード。

- interval_sec ごとに、最新の /vlm_context_image（use_camera のときはカメラ画像も）を並列に送る
- 送る瞬間に、画像の時刻の map→base_footprint（推定位置）と odom→base_footprint を TF から控え、判定と一緒に出す
- /kidnap_belief が holding（リセット後に待っている）のあいだは送らない
- 送ったとき（status=sent）と応答が返ったとき（status=done）に、同じ id で /vlm_judgment を出す
- 送り先はパラメータ api で選ぶ（auto / anthropic / worker。要る環境変数は worker_client.py の先頭）
- 送る内容と応答は端末に出し、out_dir に judgments.jsonl・responses/ として残す。トークンと画像の base64 は出さない

既定の条件は連続判定の実験 2026_11_12_seq_claude_opus の「カメラなし」と同じ
（プロンプト v2_overlay、claude-opus-5-5、adaptive thinking、effort medium、max_tokens 16000、5 秒おき）。
"""
import base64
import hashlib
import json
import math
import os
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
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from tf2_ros import Buffer, TransformException, TransformListener  # noqa: E402

from vlm_kidnapping_detect.msg import KidnapBelief, VlmJudgment  # noqa: E402
from worker_client import VERDICTS, make_client, parse_verdict  # noqa: E402

JUDGMENT_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
USAGE_KEYS = ('input_tokens', 'output_tokens', 'cache_read_input_tokens', 'cache_creation_input_tokens')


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
        self.use_camera = p('use_camera', False).value
        prompt_file = p('prompt_file', '').value                      # 空ならカメラの有無で v2 を選ぶ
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
        # 止めたときに出す金額の目安 [USD / 100 万トークン]（既定は claude-opus-5-5。model を変えたらここも変える）
        self.price_in = p('price_input_per_mtok', 4.0).value
        self.price_out = p('price_output_per_mtok', 20.0).value

        if not prompt_file:
            name = 'v2_overlay_camera.md' if self.use_camera else 'v2_overlay.md'
            prompt_file = os.path.join(get_package_share_directory('vlm_kidnapping_detect'), 'prompts', name)
        self.prompt_path = Path(prompt_file)
        self.prompt = self.prompt_path.read_text()
        self.prompt_sha = hashlib.sha256(self.prompt.encode()).hexdigest()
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
        self.in_flight = 0
        self.next_id = 0
        self.usage_total = {'sent': 0, 'responses': 0, 'failed': 0, 'input_tokens': 0, 'output_tokens': 0,
                            'cache_read_input_tokens': 0, 'cache_creation_input_tokens': 0}

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(VlmJudgment, '/vlm_judgment', JUDGMENT_QOS)
        self.create_subscription(Image, self.overlay_topic, self._on_overlay, 10)
        if self.use_camera:
            self.create_subscription(Image, self.camera_topic, self._on_camera, qos_profile_sensor_data)
        self.create_subscription(KidnapBelief, '/kidnap_belief', self._on_belief, 10)
        self.create_timer(self.interval_sec, self._tick, callback_group=MutuallyExclusiveCallbackGroup())

        self.get_logger().info(f'[準備] 送り先 {self.client.name}（api={api}）')
        self.get_logger().info(f'[準備] モデル {self.model}・送る設定 {json.dumps(self.extra_body, ensure_ascii=False)}')
        self.get_logger().info(f'[準備] プロンプト {self.prompt_path}（sha256 {self.prompt_sha[:12]}…）・'
                               f'画像 {"重畳画像＋カメラ画像" if self.use_camera else "重畳画像のみ"}・'
                               f'{self.interval_sec:g} 秒おき・同時に待つ応答は最大 {self.max_in_flight}')
        self.get_logger().info(f'[準備] 記録先 {self.out}')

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
        if self.holding:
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
        if in_flight >= self.max_in_flight:
            self.get_logger().info(f'[待機] 応答待ちが {in_flight} 件あるので、この回は送らない')
            return
        self.last_sent_stamp = stamp
        map_pose = self._lookup(self.map_frame, stamp)
        odom_pose = self._lookup(self.odom_frame, stamp)
        j = VlmJudgment(id=self.next_id, status='sent', stamp=overlay.header.stamp, label='none',
                        pose_valid=map_pose is not None and odom_pose is not None,
                        model=self.model, prompt_file=self.prompt_path.name)
        if j.pose_valid:
            j.map_pose, j.odom_pose = map_pose, odom_pose
        self.next_id += 1
        with self.lock:
            self.in_flight += 1
            self.usage_total['sent'] += 1
        self.pub.publish(j)
        self.pool.submit(self._judge, j, overlay)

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

    def _judge(self, j, overlay_msg):
        t_img = Time.from_msg(j.stamp).nanoseconds * 1e-9
        stem = f'J{j.id:04d}_{t_img:.1f}'
        rec = {'id': j.id, 'image_stamp': t_img, 'sent_at': datetime.now().isoformat(timespec='seconds'),
               'api': self.client.name, 'model': self.model, 'extra_body': self.extra_body,
               'prompt': str(self.prompt_path), 'prompt_sha256': self.prompt_sha, 'pose_valid': j.pose_valid}
        if j.pose_valid:
            rec['map_pose'] = [j.map_pose.x, j.map_pose.y, j.map_pose.theta]
            rec['odom_pose'] = [j.odom_pose.x, j.odom_pose.y, j.odom_pose.theta]
        t0 = time.monotonic()
        try:
            images = [('overlay', self.bridge.imgmsg_to_cv2(overlay_msg, desired_encoding='bgr8'))]
            if self.use_camera:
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
            content.append({'type': 'text', 'text': self.prompt})
            body = {'model': self.model, **self.extra_body, 'messages': [{'role': 'user', 'content': content}]}
            self.get_logger().info(f'[送信] #{j.id} 画像の時刻 {t_img:.1f} → {" ＋ ".join(desc)} ＋ '
                                   f'プロンプト {self.prompt_path.name}（{self.model}）')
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
    def usage_report(self) -> str:
        """この回の API の合計と金額の目安を文字にし、usage_total.json に残す。"""
        with self.lock:
            total = dict(self.usage_total)
            pending = self.in_flight
        lines, cost = usage_lines(total, pending, self.price_in, self.price_out, self.model)
        (self.out / 'usage_total.json').write_text(json.dumps(
            {**total, 'pending_at_stop': pending, 'model': self.model,
             'price_input_per_mtok': self.price_in, 'price_output_per_mtok': self.price_out,
             'cost_usd': round(cost, 4)}, ensure_ascii=False, indent=2) + '\n')
        return '\n'.join(lines)


def usage_lines(total: dict, pending: int, price_in: float, price_out: float, model: str):
    """API の合計を出す行と、金額の目安 [USD] を返す（キャッシュのトークンは金額に入れない）。"""
    cost = (total['input_tokens'] * price_in + total['output_tokens'] * price_out) / 1e6
    lines = [f'[API の合計] 判定 {total["sent"]} 回（応答 {total["responses"]}・失敗 {total["failed"]}・'
             f'止めたときに待っていた {pending} 件は含まない）',
             f'  入力 {total["input_tokens"]:,} トークン・出力 {total["output_tokens"]:,} トークン']
    cache = (total['cache_read_input_tokens'], total['cache_creation_input_tokens'])
    if any(cache):
        lines.append(f'  キャッシュ 読み {cache[0]:,}・書き {cache[1]:,} トークン（金額には入れていない）')
    lines.append(f'  約 ${cost:.2f}（入力 ${price_in:g}/100 万・出力 ${price_out:g}/100 万 で計算。{model}）')
    return lines, cost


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
        print(node.usage_report(), flush=True)
        node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
