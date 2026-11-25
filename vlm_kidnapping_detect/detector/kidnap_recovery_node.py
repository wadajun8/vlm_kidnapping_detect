#!/usr/bin/env python3
"""/vlm_judgment から誘拐の確率を更新し、しきい値を超えたら MCL をリセットするノード（emcl2 は改造しない）。

- 判定は返ってきた順にすぐ使う。すでに使った判定より前の時刻の画像の判定が後から返ったら、記録だけして使わない
  （遅い応答 1 回で更新が止まらないようにするため）。読めなかった回も使わない
- 更新：予測 b ← b + (1−b)·q → ベイズ更新（belief.py）
- しきい値を超えたとき
  - 段階 0 → 1：戻す先の判定を選び（anchor_mode）、「そのときの推定位置 ⊕ そこから今までの odom の差」を /initialpose に送る
                 戻す先がなければ段階 2 へ
  - 段階 1・2 → 2：/global_localization（std_srvs/Empty）を呼ぶ
  - リセットの後は hold_sec 待つ（/kidnap_belief の holding=true の間、vlm_judge_node は送らない）
    待ち終わるまでの時刻の画像の判定は使わない。確率は「正常」が続いたときの値に戻す
  - 「正常」が stage_reset_sec 続いたら段階 0 に戻す
- dry_run=true ならリセットは呼ばず、呼んだはずの内容を出すだけ（待ちもしない）
- 判定ごとの確率とリセットの内容は端末に出し、out_dir/belief.jsonl に残す
"""
import json
import math
import os
import sys
from datetime import datetime
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import rclpy  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.time import Time  # noqa: E402
from std_srvs.srv import Empty  # noqa: E402
from tf2_ros import Buffer, TransformException, TransformListener  # noqa: E402

from belief import (ANCHOR_MODES, KIDNAPPED, NORMAL, BeliefFilter, Entry, Pose2D,  # noqa: E402
                    corrected_pose, select_anchor)
from vlm_kidnapping_detect.msg import KidnapBelief, VlmJudgment  # noqa: E402

JUDGMENT_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
STAGE_NAMES = {0: '監視中', 1: '/initialpose で戻した後', 2: '/global_localization の後'}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def sec(t) -> float:
    return Time.from_msg(t).nanoseconds * 1e-9 if not isinstance(t, Time) else t.nanoseconds * 1e-9


def fmt_pose(p: Pose2D) -> str:
    return f'({p.x:.2f}, {p.y:.2f}, {math.degrees(p.yaw):.0f}°)'


class KidnapRecoveryNode(Node):
    def __init__(self):
        super().__init__('kidnap_recovery_node')
        p = self.declare_parameter
        self.filter = BeliefFilter(p('p_kid_given_kid', 0.594).value,
                                   p('p_kid_given_normal', 0.086).value,
                                   p('q', 0.05).value)
        self.threshold = p('threshold', 0.6).value
        self.anchor_mode = p('anchor_mode', 'last_normal').value
        if self.anchor_mode not in ANCHOR_MODES:
            raise ValueError(f'anchor_mode は {ANCHOR_MODES} のどれか（{self.anchor_mode}）')
        self.baseline_tolerance = p('baseline_tolerance', 0.01).value
        self.std_xy = p('initialpose_std_xy_m', 0.1).value
        self.std_yaw = math.radians(p('initialpose_std_yaw_deg', 3.0).value)
        self.hold_sec = p('hold_sec', 10.0).value
        self.stage_reset_sec = p('stage_reset_sec', 30.0).value
        self.dry_run = p('dry_run', False).value
        global_service = p('global_localization_service', '/global_localization').value
        self.map_frame = p('map_frame', 'map').value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_footprint').value
        out_dir = p('out_dir', '').value or str(
            Path.home() / '.ros' / 'vlm_detector' / datetime.now().strftime('%Y_%m%d_%H%M%S') / 'recovery')

        self.baseline = self.filter.baseline()
        self.b = self.baseline
        self.stage = 0
        self.holding = False
        self.hold_until = 0.0           # この時刻 [s] より前の画像の判定は使わない
        self.last_stamp = 0.0           # 最後に更新に使った画像の時刻
        self.history = []               # 最後のリセットの後に使った判定（Entry）
        self.normal_since = None        # 「正常」が続き始めた画像の時刻

        self.out = Path(out_dir).expanduser()
        self.out.mkdir(parents=True, exist_ok=True)
        self.log_file = open(self.out / 'belief.jsonl', 'a')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.global_cli = self.create_client(Empty, global_service)
        self.belief_pub = self.create_publisher(KidnapBelief, '/kidnap_belief', 10)
        self.create_subscription(VlmJudgment, '/vlm_judgment', self._on_judgment, JUDGMENT_QOS)
        self.create_timer(0.5, self._tick)

        n1 = self.filter.consecutive_to_cross(self.threshold)
        print(f'[準備] 尤度 P(誘拐状態|誘拐)={self.filter.p_kid_given_kid:g}・P(誘拐状態|正常)='
              f'{self.filter.p_kid_given_normal:g}・q={self.filter.q:g}・しきい値 {self.threshold:g}', flush=True)
        print(f'[準備] 「正常」が続いたときの確率 {self.baseline:.3f}。そこから「誘拐状態」{n1} 回連続でしきい値を超える',
              flush=True)
        print(f'[準備] 戻す先 {self.anchor_mode}・待つ長さ {self.hold_sec:g} 秒・段階を戻すまで {self.stage_reset_sec:g} 秒'
              f'{"・dry run（リセットは呼ばない）" if self.dry_run else ""}', flush=True)
        print(f'[準備] 記録先 {self.out}', flush=True)

    # ---------------------------------------------------------------- 受信
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_judgment(self, msg):
        if msg.status == 'done':
            self._process(msg)

    def _tick(self):
        if self.holding and self._now() >= self.hold_until:
            self.holding = False
            print(f'[再開] 待ち終わった（段階 {self.stage}：{STAGE_NAMES[self.stage]}）', flush=True)
        self._publish_belief()

    # ---------------------------------------------------------------- 更新
    def _process(self, msg):
        t = sec(msg.stamp)
        rec = {'id': msg.id, 'image_stamp': t, 'label': msg.label, 'latency_sec': round(msg.latency_sec, 2)}
        if t < self.hold_until:
            print(f'[捨てる] #{msg.id}（画像の時刻 {t:.1f}）はリセット前・待ちの間の画像なので使わない'
                  f'（判定：{msg.raw_verdict or "読めず"}）', flush=True)
            self._log({**rec, 'event': 'discarded_before_hold_end'})
            return
        if msg.label not in (NORMAL, KIDNAPPED):
            print(f'[飛ばす] #{msg.id}（画像の時刻 {t:.1f}）は判定が読めなかったので使わない', flush=True)
            self._log({**rec, 'event': 'skipped_no_label'})
            return
        if t <= self.last_stamp:
            print(f'[無視] #{msg.id}（画像の時刻 {t:.1f}）は、もっと新しい画像（{self.last_stamp:.1f}）の判定を'
                  f'先に使ったので使わない（判定：{msg.raw_verdict}、{msg.latency_sec:.1f} 秒）', flush=True)
            self._log({**rec, 'event': 'ignored_older_than_used', 'last_used_stamp': self.last_stamp})
            return
        before = self.b
        prior, self.b = self.filter.step(self.b, msg.label)
        self.last_stamp = t
        pose_ok = msg.pose_valid
        self.history.append(Entry(
            msg.id, t, msg.label, prior, self.b,
            Pose2D(msg.map_pose.x, msg.map_pose.y, msg.map_pose.theta) if pose_ok else None,
            Pose2D(msg.odom_pose.x, msg.odom_pose.y, msg.odom_pose.theta) if pose_ok else None))
        print(f'[更新] #{msg.id} 画像の時刻 {t:.1f} 判定：{msg.raw_verdict} → 誘拐の確率 {before:.3f} → 予測 {prior:.3f}'
              f' → {self.b:.3f}（しきい値 {self.threshold:g}、段階 {self.stage}）', flush=True)
        self._log({**rec, 'event': 'update', 'before': before, 'prior': prior, 'posterior': self.b,
                   'stage': self.stage})

        if msg.label == NORMAL:
            self.normal_since = t if self.normal_since is None else self.normal_since
            if self.stage > 0 and t - self.normal_since >= self.stage_reset_sec:
                print(f'[段階] 「正常」が {t - self.normal_since:.0f} 秒続いたので段階 0 に戻す', flush=True)
                self._log({'id': msg.id, 'event': 'stage_reset', 'from': self.stage})
                self.stage = 0
        else:
            self.normal_since = None

        if self.b > self.threshold:
            self._reset(msg.id)

    # ---------------------------------------------------------------- リセット
    def _odom_now(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time(),
                                                 timeout=Duration(seconds=0.2))
        except TransformException as e:
            self.get_logger().warn(f'今の odom が引けない：{e}')
            return None
        tr = tf.transform
        return Pose2D(tr.translation.x, tr.translation.y, yaw_of(tr.rotation))

    def _reset(self, trigger_id):
        rec = {'id': trigger_id, 'event': 'reset', 'stage_before': self.stage, 'probability': self.b,
               'dry_run': self.dry_run}
        target = None
        if self.stage == 0:
            anchor = select_anchor(self.history, self.anchor_mode, baseline=self.baseline,
                                   threshold=self.threshold, baseline_tolerance=self.baseline_tolerance)
            odom_now = self._odom_now()
            if anchor is None or odom_now is None:
                why = '戻す先の判定がない' if anchor is None else '今の odom が引けない'
                print(f'[リセット] {why}ので、/global_localization へ進む', flush=True)
                rec['initialpose_skipped'] = why
            else:
                target = corrected_pose(anchor.map_pose, anchor.odom_pose, odom_now)
                d = anchor.odom_pose.inverse().compose(odom_now)
                m = anchor.map_pose
                rec.update(anchor_id=anchor.id, anchor_stamp=anchor.stamp, anchor_map_pose=[m.x, m.y, m.yaw],
                           odom_delta=[d.x, d.y, d.yaw], target=[target.x, target.y, target.yaw])
                print(f'[リセット] #{anchor.id}（画像の時刻 {anchor.stamp:.1f}、{self.anchor_mode}）の推定位置 '
                      f'{fmt_pose(anchor.map_pose)} ＋ odom の差 {math.hypot(d.x, d.y):.2f} m・{math.degrees(d.yaw):.0f}° '
                      f'→ /initialpose {fmt_pose(target)}{"（dry run なので送らない）" if self.dry_run else ""}',
                      flush=True)
                if not self.dry_run:
                    self._send_initialpose(target)
        if target is None:
            print(f'[リセット] /global_localization を呼ぶ{"（dry run なので呼ばない）" if self.dry_run else ""}',
                  flush=True)
            if not self.dry_run:
                self._call_global()
        self.stage = 1 if target is not None else 2
        rec['stage_after'] = self.stage
        self.b = self.baseline
        self.history = []
        self.normal_since = None
        if not self.dry_run:
            self.holding = True
            self.hold_until = self._now() + self.hold_sec
            rec['hold_until'] = self.hold_until
            print(f'[待機] {self.hold_sec:g} 秒待つ（それまでの時刻の画像の判定は使わない）', flush=True)
        self._log(rec)
        self._publish_belief()

    def _send_initialpose(self, pose: Pose2D):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose.x, pose.y
        msg.pose.pose.orientation.z = math.sin(pose.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(pose.yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = self.std_xy ** 2
        cov[35] = self.std_yaw ** 2
        msg.pose.covariance = cov
        self.initialpose_pub.publish(msg)

    def _call_global(self):
        if not self.global_cli.service_is_ready():
            self.get_logger().error(f'{self.global_cli.srv_name} がない。全域リセットを呼べなかった')
            return
        self.global_cli.call_async(Empty.Request())

    # ---------------------------------------------------------------- 出力
    def _publish_belief(self):
        m = KidnapBelief(probability=self.b, stage=self.stage, holding=self.holding, dry_run=self.dry_run)
        m.stamp = Time(nanoseconds=int(self.last_stamp * 1e9)).to_msg()
        m.hold_until = Time(nanoseconds=int(self.hold_until * 1e9)).to_msg()
        self.belief_pub.publish(m)

    def _log(self, rec):
        rec['node_time'] = self._now()
        self.log_file.write(json.dumps(rec, ensure_ascii=False) + '\n')
        self.log_file.flush()


def main():
    rclpy.init()
    node = KidnapRecoveryNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
