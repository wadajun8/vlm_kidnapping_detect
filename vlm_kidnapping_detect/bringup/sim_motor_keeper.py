#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Junya Wada
# SPDX-License-Identifier: BSD-3-Clause
"""sim のとき、period_sec ごとに /motor_power（std_srvs/SetBool、data: true）を呼んでモーターを入れておくノード。

sim のドライバ（raspicat_sim）は、cmd_vel が 60 秒来ないとモーターを切る（watchdog）。
呼ぶたびに watchdog も戻るので、止めたままにしてもモーターが切れたままにならない。
ドライバは呼ばれるたびに「Turned motors on」を出すので、間隔は 1 分にしている（watchdog と同じ長さなので、
止めている間は watchdog が先に切り、すぐ入れ直すことがある。走っている間は cmd_vel で watchdog が戻る）。
一度入るまで（service が無い・失敗した間）は retry_sec ごとに試す（起動直後に 1 分待たないため）。
ログは状態（service が無い／入った／失敗）が変わったときだけ出す。実機では起動しない（手で呼ぶ）。
"""
import signal
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import SetBool


class SimMotorKeeper(Node):

    def __init__(self):
        super().__init__('sim_motor_keeper')
        period = self.declare_parameter('period_sec', 60.0).value
        retry = self.declare_parameter('retry_sec', 1.0).value
        service = self.declare_parameter('service', '/motor_power').value
        self.cli = self.create_client(SetBool, service)
        self.state: Optional[str] = None
        self.pending = None
        self.create_timer(period, self._tick)
        self.create_timer(retry, self._retry)
        self.get_logger().info(f'[準備] {period:g} 秒ごとに {service}（data: true）を呼ぶ'
                               f'（入るまでは {retry:g} 秒ごと）')
        self._tick()

    def _set_state(self, state: str, text: str, warn: bool = False):
        if state == self.state:
            return
        self.state = state
        (self.get_logger().warn if warn else self.get_logger().info)(text)

    def _retry(self):
        if self.state != 'on':
            self._tick()

    def _tick(self):
        if self.pending is not None and not self.pending.done():
            return
        if not self.cli.service_is_ready():
            self._set_state('no_service', f'[待機] {self.cli.srv_name} がまだ無い')
            return
        self.pending = self.cli.call_async(SetBool.Request(data=True))
        self.pending.add_done_callback(self._on_done)

    def _on_done(self, future):
        try:
            res = future.result()
        except Exception as e:  # noqa: BLE001  次の回にまた呼ぶ
            self._set_state('failed', f'[失敗] {self.cli.srv_name} を呼べなかった：{e}', warn=True)
            return
        if res.success:
            self._set_state('on', f'[モーター] 入れた（{res.message}）。この後も呼び続ける')
        else:
            self._set_state('failed', f'[失敗] {self.cli.srv_name} が失敗を返した：{res.message}',
                            warn=True)


def main():
    rclpy.init()
    node = SimMotorKeeper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C の 2 回目（launch から）で後片付けが切れないように
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
