#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Junya Wada
# SPDX-License-Identifier: BSD-3-Clause
"""emcl2 のログファイルから WARN 以上の行だけをターミナルに出し直すノード。

bringup では emcl2 のターミナルへのログを止める（--disable-stdout-logs）。ファイル（emcl2_node_*.log）と
/rosout には残るが、Humble ではノード名と違うロガー（emcl2_node）のログが /rosout に流れないため、
ファイルを読む。

- 読む先：ROS_LOG_DIR、なければ ROS_HOME/log、なければ ~/.ros/log の emcl2_node_<pid>_<ms>.log
- このノードの起動より since_slack_sec 前以降にできた中で一番新しいファイルを、頭から読む
  （emcl2 が起動し直して新しいファイルができたら、そちらに移る）
- [WARN]・[ERROR]・[FATAL] で始まる行だけを、そのまま標準出力に出す
"""
import os
import re
import signal
import time
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

FILE_PATTERN = re.compile(r'^emcl2_node_\d+_(\d+)\.log$')
LEVEL_PATTERN = re.compile(r'^\[(WARN|ERROR|FATAL)\]')


def ros_log_dir() -> Path:
    """rcl のログの置き場所（rcl_logging_interface と同じ順で決める）。"""
    if os.environ.get('ROS_LOG_DIR'):
        return Path(os.environ['ROS_LOG_DIR']).expanduser()
    if os.environ.get('ROS_HOME'):
        return Path(os.environ['ROS_HOME']).expanduser() / 'log'
    return Path.home() / '.ros' / 'log'


def newest_log(log_dir: Path, since_ms: int) -> Optional[Path]:
    """since_ms 以降にできた emcl2_node_*.log のうち、一番新しいもの（名前の時刻で比べる）。"""
    found = []
    for path in log_dir.glob('emcl2_node_*.log'):
        m = FILE_PATTERN.match(path.name)
        if m and int(m.group(1)) >= since_ms:
            found.append((int(m.group(1)), path))
    return max(found)[1] if found else None


def is_warn_or_above(line: str) -> bool:
    return LEVEL_PATTERN.match(line) is not None


class Emcl2LogRelay(Node):

    def __init__(self):
        super().__init__('emcl2_log_relay')
        slack = self.declare_parameter('since_slack_sec', 10.0).value
        period = self.declare_parameter('period_sec', 0.5).value
        self.no_file_warn_sec = self.declare_parameter('no_file_warn_sec', 30.0).value
        self.log_dir = ros_log_dir()
        self.started = time.time()
        self.since_ms = int((self.started - slack) * 1000)
        self.path: Optional[Path] = None
        self.file = None
        self.partial = ''
        self.warned_no_file = False
        self.create_timer(period, self._tick)
        self.get_logger().info(
            f'[準備] {self.log_dir}/emcl2_node_*.log から WARN 以上の行だけを出す')

    def _tick(self):
        newest = newest_log(self.log_dir, self.since_ms)
        if newest is None:
            if not self.warned_no_file and time.time() - self.started > self.no_file_warn_sec:
                self.warned_no_file = True
                self.get_logger().warn(
                    f'[待機] {self.no_file_warn_sec:g} 秒たっても {self.log_dir} に emcl2 のログができない')
            return
        if newest != self.path:
            self._open(newest)
        self._read()

    def _open(self, path: Path):
        if self.file is not None:
            self._read()
            self.file.close()
        self.path = path
        self.file = open(path, encoding='utf-8', errors='replace')
        self.partial = ''
        self.get_logger().info(f'[開始] {path} を読む')

    def _read(self):
        chunk = self.file.read()
        if not chunk:
            return
        lines = (self.partial + chunk).split('\n')
        self.partial = lines.pop()  # 書きかけの行は次に回す
        for line in lines:
            if is_warn_or_above(line):
                print(line, flush=True)

    def destroy_node(self):
        if self.file is not None:
            self.file.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = Emcl2LogRelay()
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
