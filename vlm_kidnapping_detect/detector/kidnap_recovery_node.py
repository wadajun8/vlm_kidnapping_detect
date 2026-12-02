#!/usr/bin/env python3
"""/vlm_judgment から誘拐の確率を更新し、しきい値を超えたら MCL をリセットするノード（emcl2 は改造しない）。

- 判定は返ってきたらすぐ使う。前のリセット（か起動）の後に使った判定を画像の時刻順に並べ、
  確率を「正常」が続いたときの値から計算し直して、最新の値に従う。
  すでに使った判定より前の時刻の画像の判定が後から返っても、時刻順の位置に入れて計算し直す。読めなかった回は使わない
- 更新：予測 b ← b + (1−b)·q → ベイズ更新（belief.py）
- 最新の値がしきい値を超えたとき（計算し直す途中で超えていても、最新の値がしきい値以下ならリセットしない）
  - 段階 0 → 1：戻す先の判定を選び（anchor_mode）、「そのときの推定位置 ⊕ そこから今までの odom の差」を /initialpose に送る
                 戻す先がなければ段階 2 へ
  - 段階 1・2 → 2：/global_localization（std_srvs/Empty）を呼ぶ
  - リセットの後は hold_sec 待つ（/kidnap_belief の holding=true の間、vlm_judge_node は送らない）
    待ち終わるまでの時刻の画像の判定は使わない（dry run で待たないときも、リセットのときにいちばん新しかった画像までは使わない）。
    確率は「正常」が続いたときの値に戻し、時刻順の履歴も空にする
  - 「正常」が stage_reset_sec 続いたら段階 0 に戻す
- dry_run=true ならリセットは呼ばず、呼んだはずの内容を出すだけ（待ちもしない）
- threshold・dry_run は動いている間に変えられる（RViz の検知パネル・ros2 param set）。変えたことは belief.jsonl に残す
- ~/reset_belief（std_srvs/Trigger）で、確率を「正常」が続いたときの値に戻し、段階を 0 に、履歴を空にする
  （自分で 2D Pose Estimate して位置を直したときなど。グラフに灰色の縦線を出す）
- 判定ごとの確率とリセットの内容は端末に出し、out_dir/belief.jsonl に残す
- 確率のグラフを plot_period_sec ごとに /kidnap_belief_plot（Image）に出す（RViz で見る）。止めたときは out_dir/belief.png に残す
"""
import json
import math
import os
import signal
import sys
from datetime import datetime
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import cv2  # noqa: E402
from cv_bridge import CvBridge  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rcl_interfaces.msg import SetParametersResult  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from std_srvs.srv import Empty, Trigger  # noqa: E402
from tf2_ros import Buffer, TransformException, TransformListener  # noqa: E402

from belief import (ANCHOR_MODES, KIDNAPPED, NORMAL, BeliefFilter, Entry, Pose2D,  # noqa: E402
                    corrected_pose, insert_by_stamp, normal_since, recompute, select_anchor)
from belief_plot import Point, Reset, draw_belief_plot  # noqa: E402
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
        # 確率のグラフ（/kidnap_belief_plot、RViz の Image 表示で見る）
        self.plot_period_sec = p('plot_period_sec', 1.0).value
        self.plot_window_sec = p('plot_window_sec', 300.0).value   # 0 なら起動からすべて
        self.plot_width = p('plot_width', 800).value
        self.plot_height = p('plot_height', 400).value
        out_dir = p('out_dir', '').value or str(
            Path.home() / '.ros' / 'vlm_detector' / datetime.now().strftime('%Y_%m%d_%H%M%S') / 'recovery')

        self.baseline = self.filter.baseline()
        self.b = self.baseline
        self.stage = 0
        self.holding = False
        self.hold_until = 0.0           # この時刻 [s] より前の画像の判定は使わない
        self.segment_after = -1.0       # リセット（手で戻すのも含む）のときにいちばん新しかった画像の時刻。これ以前の画像の判定は使わない
        self.last_stamp = 0.0           # 更新に使った画像のうち、いちばん新しい時刻
        self.history = []               # 最後のリセットの後に使った判定（Entry、画像の時刻順）
        self.plot_points = []           # (画像の時刻, 更新後の確率, 判定) … グラフ用。起動からすべて
        self.plot_seg = 0               # plot_points のうち、最後のリセットの後の分が始まる位置（計算し直したら書き換える）
        self.plot_resets = []           # しきい値を超えて（誘拐と判断して）リセットを始めた時刻と種類
        self.plot_start = None          # グラフの横軸の 0（最初に時刻が取れたとき）
        self.plot_last = None
        self.bridge = CvBridge()

        self.out = Path(out_dir).expanduser()
        self.out.mkdir(parents=True, exist_ok=True)
        self.log_file = open(self.out / 'belief.jsonl', 'a')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.global_cli = self.create_client(Empty, global_service)
        self.belief_pub = self.create_publisher(KidnapBelief, '/kidnap_belief', 10)
        self.plot_pub = self.create_publisher(Image, '/kidnap_belief_plot', 1)
        self.create_subscription(VlmJudgment, '/vlm_judgment', self._on_judgment, JUDGMENT_QOS)
        self.create_timer(0.5, self._tick)
        self.create_service(Trigger, '~/reset_belief', self._on_reset_belief)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        n1 = self.filter.consecutive_to_cross(self.threshold)
        self.get_logger().info(f'[準備] 尤度 P(誘拐状態|誘拐)={self.filter.p_kid_given_kid:g}・P(誘拐状態|正常)='
                               f'{self.filter.p_kid_given_normal:g}・q={self.filter.q:g}・しきい値 {self.threshold:g}')
        self.get_logger().info(f'[準備] 「正常」が続いたときの確率 {self.baseline:.3f}。そこから「誘拐状態」{n1} 回連続でしきい値を超える')
        self.get_logger().info(f'[準備] 戻す先 {self.anchor_mode}・待つ長さ {self.hold_sec:g} 秒・'
                               f'段階を戻すまで {self.stage_reset_sec:g} 秒'
                               f'{"・dry run（リセットは呼ばない）" if self.dry_run else ""}')
        self.get_logger().info(f'[準備] 記録先 {self.out}')

    # ---------------------------------------------------------------- 設定を変える
    def _on_set_parameters(self, params):
        """threshold・dry_run をその場で反映する。ほかは起動のときだけ。"""
        live = {'threshold', 'dry_run'}
        for prm in params:
            if prm.name not in live:
                return SetParametersResult(successful=False,
                                           reason=f'{prm.name} は起動のときだけ決められる（変えられるのは {sorted(live)}）')
            if prm.name == 'threshold' and not 0.0 < prm.value < 1.0:
                return SetParametersResult(successful=False, reason='threshold は 0 と 1 の間')
            if prm.name == 'threshold' and prm.value <= self.baseline:
                return SetParametersResult(
                    successful=False, reason=f'threshold は「正常」が続いたときの確率 {self.baseline:.3f} より大きく')
        for prm in params:
            before = getattr(self, prm.name)
            if before == prm.value:
                continue
            setattr(self, prm.name, prm.value)
            extra = ''
            if prm.name == 'threshold':
                extra = f'（「誘拐状態」{self.filter.consecutive_to_cross(self.threshold)} 回連続で超える）'
            if prm.name == 'dry_run':
                extra = '（リセットは呼ばない）' if self.dry_run else '（しきい値を超えたらリセットする）'
            self.get_logger().info(f'[設定] {prm.name}：{before} → {prm.value}{extra}')
            self._log({'event': 'param', 'name': prm.name, 'before': before, 'after': prm.value})
        self._publish_belief()
        return SetParametersResult(successful=True)

    def _on_reset_belief(self, request, response):
        before = self.b
        now = self._now()
        self.b = self.baseline
        self.stage = 0
        self.history = []
        self.plot_seg = len(self.plot_points)
        self.segment_after = self.last_stamp
        self.plot_resets.append(Reset(now, 'manual', now))
        self.get_logger().info(f'[手で戻す] 誘拐の確率 {before:.3f} → {self.baseline:.3f}、段階 0 に戻した')
        self._log({'event': 'manual_reset', 'before': before, 'after': self.baseline})
        self._publish_belief()
        response.success = True
        response.message = f'誘拐の確率を {before:.3f} から {self.baseline:.3f} に戻した'
        return response

    # ---------------------------------------------------------------- 受信
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_judgment(self, msg):
        if msg.status == 'done':
            self._process(msg)

    def _tick(self):
        if self.holding and self._now() >= self.hold_until:
            self.holding = False
            self.get_logger().info(f'[再開] 待ち終わった（段階 {self.stage}：{STAGE_NAMES[self.stage]}）')
        self._publish_belief()
        self._publish_plot()

    # ---------------------------------------------------------------- 更新
    def _process(self, msg):
        t = sec(msg.stamp)
        rec = {'id': msg.id, 'image_stamp': t, 'label': msg.label, 'latency_sec': round(msg.latency_sec, 2)}
        if t < self.hold_until or t <= self.segment_after:
            self.get_logger().info(f'[捨てる] #{msg.id}（画像の時刻 {t:.1f}）はリセット前・待ちの間の画像なので使わない'
                                   f'（判定：{msg.raw_verdict or "読めず"}）')
            why = 'discarded_before_hold_end' if t < self.hold_until else 'discarded_before_reset'
            self._log({**rec, 'event': why})
            return
        if msg.label not in (NORMAL, KIDNAPPED):
            self.get_logger().info(f'[飛ばす] #{msg.id}（画像の時刻 {t:.1f}）は判定が読めなかったので使わない')
            self._log({**rec, 'event': 'skipped_no_label'})
            return
        before = self.b
        late = t <= self.last_stamp     # もっと新しい画像の判定を先に使っていた
        pose_ok = msg.pose_valid
        entry = Entry(msg.id, t, msg.label, 0.0, 0.0,
                      Pose2D(msg.map_pose.x, msg.map_pose.y, msg.map_pose.theta) if pose_ok else None,
                      Pose2D(msg.odom_pose.x, msg.odom_pose.y, msg.odom_pose.theta) if pose_ok else None)
        history, i = insert_by_stamp(self.history, entry)
        self.history = recompute(self.filter, self.baseline, history)
        self.b = self.history[-1].posterior
        self.last_stamp = max(self.last_stamp, t)
        own = self.history[i]
        self.plot_points[self.plot_seg:] = [Point(e.stamp, e.posterior, e.label) for e in self.history]
        if late:
            self.get_logger().info(f'[遅れて届いた] #{msg.id} 画像の時刻 {t:.1f} 判定：{msg.raw_verdict}'
                                   f'（{msg.latency_sec:.1f} 秒）。もっと新しい画像（{self.last_stamp:.1f}）の判定を先に使ったので、'
                                   f'時刻順に並べて計算し直す：誘拐の確率 {before:.3f} → {self.b:.3f}'
                                   f'（しきい値 {self.threshold:g}、段階 {self.stage}）')
        else:
            self.get_logger().info(f'[更新] #{msg.id} 画像の時刻 {t:.1f} 判定：{msg.raw_verdict} → '
                                   f'誘拐の確率 {before:.3f} → 予測 {own.prior:.3f} → {self.b:.3f}'
                                   f'（しきい値 {self.threshold:g}、段階 {self.stage}）')
        # before・posterior は「そのときの最新の値」（届く前・計算し直した後）。prior・own_posterior はこの判定の位置での値
        log = {**rec, 'event': 'update', 'late': late, 'before': before, 'prior': own.prior,
               'own_posterior': own.posterior, 'posterior': self.b, 'stage': self.stage}
        if late:
            log.update(last_used_stamp=self.last_stamp,
                       recomputed=[{'id': e.id, 'image_stamp': e.stamp, 'label': e.label, 'posterior': e.posterior}
                                   for e in self.history])
        self._log(log)

        newest = self.history[-1].stamp
        since = normal_since(self.history)
        if self.stage > 0 and since is not None and newest - since >= self.stage_reset_sec:
            self.get_logger().info(f'[段階] 「正常」が {newest - since:.0f} 秒続いたので段階 0 に戻す')
            self._log({'id': msg.id, 'event': 'stage_reset', 'from': self.stage})
            self.stage = 0

        if self.b > self.threshold:
            self._reset(msg.id, newest)     # グラフの縦線は、時刻順でいちばん新しい画像の時刻に引く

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

    def _reset(self, trigger_id, trigger_stamp):
        rec = {'id': trigger_id, 'event': 'reset', 'stage_before': self.stage, 'probability': self.b,
               'dry_run': self.dry_run}
        target = None
        if self.stage == 0:
            anchor = select_anchor(self.history, self.anchor_mode, baseline=self.baseline,
                                   threshold=self.threshold, baseline_tolerance=self.baseline_tolerance)
            odom_now = self._odom_now()
            if anchor is None or odom_now is None:
                why = '戻す先の判定がない' if anchor is None else '今の odom が引けない'
                self.get_logger().warn(f'[リセット] {why}ので、/global_localization へ進む')
                rec['initialpose_skipped'] = why
            else:
                target = corrected_pose(anchor.map_pose, anchor.odom_pose, odom_now)
                d = anchor.odom_pose.inverse().compose(odom_now)
                m = anchor.map_pose
                rec.update(anchor_id=anchor.id, anchor_stamp=anchor.stamp, anchor_map_pose=[m.x, m.y, m.yaw],
                           odom_delta=[d.x, d.y, d.yaw], target=[target.x, target.y, target.yaw])
                self.get_logger().warn(
                    f'[リセット] #{anchor.id}（画像の時刻 {anchor.stamp:.1f}、{self.anchor_mode}）の推定位置 '
                    f'{fmt_pose(anchor.map_pose)} ＋ odom の差 {math.hypot(d.x, d.y):.2f} m・'
                    f'{math.degrees(d.yaw):.0f}° → /initialpose {fmt_pose(target)}'
                    f'{"（dry run なので送らない）" if self.dry_run else ""}')
                if not self.dry_run:
                    self._send_initialpose(target)
        if target is None:
            self.get_logger().warn(f'[リセット] /global_localization を呼ぶ{"（dry run なので呼ばない）" if self.dry_run else ""}')
            if not self.dry_run:
                self._call_global()
        self.stage = 1 if target is not None else 2
        rec['stage_after'] = self.stage
        self.plot_resets.append(Reset(trigger_stamp, 'initialpose' if target is not None else 'global_localization',
                                      trigger_stamp if self.dry_run else self._now() + self.hold_sec,
                                      dry_run=self.dry_run))
        self.b = self.baseline
        self.history = []
        self.plot_seg = len(self.plot_points)
        self.segment_after = self.last_stamp
        if not self.dry_run:
            self.holding = True
            self.hold_until = self._now() + self.hold_sec
            rec['hold_until'] = self.hold_until
            self.get_logger().info(f'[待機] {self.hold_sec:g} 秒待つ（それまでの時刻の画像の判定は使わない）')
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

    def _plot_image(self, now: float, window_sec: float):
        start = self.plot_start if self.plot_start is not None else now
        return draw_belief_plot(self.plot_points, self.plot_resets, start=start, now=now,
                                threshold=self.threshold, window_sec=window_sec, width=self.plot_width,
                                height=self.plot_height, stage=self.stage, holding=self.holding)

    def _publish_plot(self):
        """plot_period_sec ごとに、今の時刻までのグラフを出す（判定が来なくても横軸が進む）。"""
        now = self._now()
        if now <= 0:                    # use_sim_time で /clock がまだ来ていない
            return
        if self.plot_start is None:
            self.plot_start = now
        if self.plot_last is not None and now - self.plot_last < self.plot_period_sec:
            return
        self.plot_last = now
        msg = self.bridge.cv2_to_imgmsg(self._plot_image(now, self.plot_window_sec), encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        self.plot_pub.publish(msg)

    def save_plot(self) -> Path:
        """起動からすべてのグラフを out_dir/belief.png に保存する（止めたとき）。"""
        path = self.out / 'belief.png'
        now = max([self._now()] + [pt.t for pt in self.plot_points])
        cv2.imwrite(str(path), self._plot_image(now, 0.0))
        return path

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
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C の 2 回目（launch から）で後片付けが切れないように
        try:
            print(f'[グラフ] 誘拐の確率のグラフ（判定 {len(node.plot_points)} 回・リセット {len(node.plot_resets)} 回）を '
                  f'{node.save_plot()} に保存した', flush=True)
        except Exception as e:  # noqa: BLE001  止めるときなので、失敗しても先へ進む
            print(f'[グラフ] 保存できなかった：{e}', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
