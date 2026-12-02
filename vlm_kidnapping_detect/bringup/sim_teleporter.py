#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Junya Wada
# SPDX-License-Identifier: BSD-3-Clause
"""sim のとき、/teleport_pose（PoseStamped、地図の座標）を受け取り、Gazebo のロボットをその位置に運ぶノード。

RViz のツール「Teleport」（rviz_plugins/teleport_tool.cpp）で置いた姿勢を、/gazebo/set_entity_state で
Gazebo のロボット（entity）に反映する。体ごと運ばれる誘拐（teleport）を手で起こすため。
odom は動かないので、推定位置は運ぶ前のまま残る。

- 地図の座標 → Gazebo の座標：world_to_map（Gazebo の world から見た地図の原点。既定は iscas_museum の
  x 0・y 2・yaw 0、data_collection/config/collection.yaml の world_to_map と同じ）の逆で変える
- frame_id が map_frame でない姿勢は運ばない（RViz の Fixed Frame を map にしておく）
- 実機では起動しない（Gazebo が無い）
"""
import math
import signal

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import PoseStamped, Quaternion
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def map_to_world(x: float, y: float, yaw: float, w2m: tuple[float, float, float]
                 ) -> tuple[float, float, float]:
    """地図の姿勢を Gazebo の world の姿勢に変える（collect_dataset.py の Frame2D.map_to_world と同じ）。"""
    ox, oy, oyaw = w2m
    c, s = math.cos(oyaw), math.sin(oyaw)
    dx, dy = x - ox, y - oy
    return c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(yaw - oyaw), math.cos(yaw - oyaw))


class SimTeleporter(Node):

    def __init__(self):
        super().__init__('sim_teleporter')
        topic = self.declare_parameter('topic', '/teleport_pose').value
        service = self.declare_parameter('service', '/gazebo/set_entity_state').value
        self.entity = self.declare_parameter('robot_entity', 'raspicat').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.w2m = (self.declare_parameter('world_to_map_x', 0.0).value,
                    self.declare_parameter('world_to_map_y', 2.0).value,
                    math.radians(self.declare_parameter('world_to_map_yaw_deg', 0.0).value))
        self.cli = self.create_client(SetEntityState, service)
        self.create_subscription(PoseStamped, topic, self._on_pose, 1)
        self.get_logger().info(f'[準備] {topic} を受け取ったら {service} で {self.entity} を運ぶ'
                               f'（RViz の「Teleport」で置く）')

    def _on_pose(self, msg: PoseStamped):
        if msg.header.frame_id.lstrip('/') != self.map_frame:
            self.get_logger().warn(f'[無視] frame_id が {msg.header.frame_id}'
                                   f'（{self.map_frame} のときだけ運ぶ。'
                                   f'RViz の Fixed Frame を {self.map_frame} にする）')
            return
        if not self.cli.service_is_ready():
            self.get_logger().warn(f'[無視] {self.cli.srv_name} がまだ無い（Gazebo が起動していない？）')
            return
        p, q = msg.pose.position, msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        wx, wy, wyaw = map_to_world(p.x, p.y, yaw, self.w2m)
        state = EntityState(name=self.entity, reference_frame='world')
        state.pose.position.x, state.pose.position.y = wx, wy
        state.pose.orientation = Quaternion(z=math.sin(wyaw / 2.0), w=math.cos(wyaw / 2.0))
        text = (f'地図 ({p.x:.2f}, {p.y:.2f}, {math.degrees(yaw):.0f}°) '
                f'= Gazebo ({wx:.2f}, {wy:.2f}, {math.degrees(wyaw):.0f}°)')
        future = self.cli.call_async(SetEntityState.Request(state=state))
        future.add_done_callback(lambda f: self._on_done(f, text))

    def _on_done(self, future, text: str):
        try:
            res = future.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'[失敗] {text} に運べなかった：{e}')
            return
        if res.success:
            self.get_logger().info(f'[teleport] {text} に運んだ')
        else:
            self.get_logger().warn(f'[失敗] {text}：set_entity_state が失敗を返した')


def main():
    rclpy.init()
    node = SimTeleporter()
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
