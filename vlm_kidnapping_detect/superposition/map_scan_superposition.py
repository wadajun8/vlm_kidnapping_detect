#!/usr/bin/python3
# SPDX-FileCopyrightText: 2026 Junya Wada
# SPDX-License-Identifier: BSD-3-Clause
"""
パーティクルフィルタ(AMCL等)の推定結果と地図・スキャンを重畳描画し、
VLMへのコンテキスト画像として配信・保存するROS2ノード。

責務ごとに以下のクラスへ分割している:
    MapImage        : OccupancyGrid -> ベース画像、および世界座標<->画素座標変換
    PoseEstimator    : ParticleCloud / PoseArray から推定姿勢・パーティクル画素を計算
    ScanProjector    : LaserScan を画素座標へ投影
    OverlayRenderer  : スナップショット履歴を時系列カラーで描画
    ImageSaver       : 画像のディスク保存
    Superposition    : 上記を束ねるROS2ノード本体(購読/配信/サービス)
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
import signal
from typing import Deque, List, Optional, Sequence, Tuple, Union

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseArray, Quaternion
from nav2_msgs.msg import ParticleCloud
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Image, LaserScan

# std_srvs.srvのTriggerを削除し、カスタムサービスをインポート
from vlm_kidnapping_detect.srv import SaveOverlayImage

# --- 型エイリアス ---
Pixel = Tuple[int, int]
WeightedPixel = Tuple[int, int, float]
PoseWorld = Tuple[float, float, float]   # x, y, yaw
PosePixel = Tuple[int, int, float]       # px, py, yaw
BGRColor = Tuple[int, int, int]
ParticleMsg = Union[ParticleCloud, PoseArray]

# --- 占有格子の値と描画色 ---
OCC_FREE = 0
OCC_OCCUPIED = 100
OCC_UNKNOWN = -1

COLOR_FREE: BGRColor = (255, 255, 255)
COLOR_OCCUPIED: BGRColor = (0, 0, 0)
COLOR_UNKNOWN: BGRColor = (200, 200, 200)

# レーザースキャンはパーティクルと区別するため固定色で描画する。
# パーティクルの時系列カラーは 青->シアン->緑->黄->赤 の色相を使うため、
# そこに含まれないマゼンタを既定色にしている。
COLOR_LASER: BGRColor = (255, 0, 255)  # BGR: マゼンタ

# 重畳画像と対応付けるため保持するカメラ画像の枚数(10Hzで約3秒分)
CAMERA_BUFFER_SIZE = 30


def quaternion_to_yaw(q: Quaternion) -> float:
    """クォータニオンからYaw角を取り出す"""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


@dataclass
class Snapshot:
    """1回分のキャプチャ結果(描画に必要な画素情報のみを保持)"""

    pose: Optional[PosePixel]
    particles: List[WeightedPixel] = field(default_factory=list)
    laser_points: List[Pixel] = field(default_factory=list)


@dataclass
class Capture:
    """同時刻とみなせる重畳画像とカメラ画像の組"""
    overlay: np.ndarray
    stamp: Time                     # 重畳画像の時刻(使用したスキャンの時刻)
    camera_msg: Optional[Image]     # stampに最も近いカメラ画像(許容差を超えればNone)
    camera_time_diff: Optional[float]  # カメラ画像の時刻 - stamp [秒]
    # stampより後のカメラ画像がまだ届いておらず、より近い画像が来る可能性があるか
    camera_pending: bool = False


class MapImage:
    """OccupancyGridからベース画像を作成し、座標変換を提供する"""

    def __init__(self) -> None:
        self.image: Optional[np.ndarray] = None
        self.info = None
        self.frame_id: str = 'map'

    def update(self, msg: OccupancyGrid) -> None:
        self.info = msg.info
        self.frame_id = msg.header.frame_id or 'map'

        grid = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)

        img = np.zeros((msg.info.height, msg.info.width, 3), dtype=np.uint8)
        img[grid == OCC_FREE] = COLOR_FREE
        img[grid == OCC_OCCUPIED] = COLOR_OCCUPIED
        img[grid == OCC_UNKNOWN] = COLOR_UNKNOWN

        self.image = np.flipud(img).copy()

    @property
    def ready(self) -> bool:
        return self.image is not None and self.info is not None

    def world_to_pixel(self, x: float, y: float) -> Pixel:
        info = self.info
        res = info.resolution
        ox = info.origin.position.x
        oy = info.origin.position.y
        px = int((x - ox) / res)
        py = info.height - 1 - int((y - oy) / res)
        return px, py

    def in_bounds(self, px: int, py: int) -> bool:
        return 0 <= px < self.info.width and 0 <= py < self.info.height


class PoseEstimator:
    """ParticleCloud / PoseArray の違いを吸収し、推定姿勢とパーティクル画素を計算する"""

    @staticmethod
    def _weighted_poses(particle_msg: ParticleMsg) -> List[Tuple[float, float, float, float]]:
        """(x, y, yaw, weight) のリストへ正規化する"""
        if isinstance(particle_msg, ParticleCloud):
            return [
                (
                    p.pose.position.x,
                    p.pose.position.y,
                    quaternion_to_yaw(p.pose.orientation),
                    p.weight,
                )
                for p in particle_msg.particles
            ]

        poses = particle_msg.poses
        weight = 1.0 / len(poses) if poses else 1.0
        return [
            (p.position.x, p.position.y, quaternion_to_yaw(p.orientation), weight)
            for p in poses
        ]

    @classmethod
    def best_pose_world(cls, particle_msg: ParticleMsg) -> Optional[PoseWorld]:
        poses = cls._weighted_poses(particle_msg)
        sum_w = sum(w for *_, w in poses)
        if sum_w <= 0.0:
            return None

        sum_x = sum(w * x for x, _, _, w in poses)
        sum_y = sum(w * y for _, y, _, w in poses)
        sum_sin = sum(w * math.sin(yaw) for _, _, yaw, w in poses)
        sum_cos = sum(w * math.cos(yaw) for _, _, yaw, w in poses)

        return sum_x / sum_w, sum_y / sum_w, math.atan2(sum_sin, sum_cos)

    @classmethod
    def best_pose_pixel(cls, particle_msg: ParticleMsg, map_image: MapImage) -> Optional[PosePixel]:
        world = cls.best_pose_world(particle_msg)
        if world is None:
            return None

        x, y, yaw = world
        px, py = map_image.world_to_pixel(x, y)
        if map_image.in_bounds(px, py):
            return px, py, yaw
        return None

    @classmethod
    def particle_pixels(cls, particle_msg: ParticleMsg, map_image: MapImage) -> List[WeightedPixel]:
        pixels: List[WeightedPixel] = []
        for x, y, _, w in cls._weighted_poses(particle_msg):
            px, py = map_image.world_to_pixel(x, y)
            if map_image.in_bounds(px, py):
                pixels.append((px, py, w))
        return pixels


class ScanProjector:
    """LaserScanをロボット姿勢基準で世界座標へ変換し、地図の画素座標へ投影する"""

    @staticmethod
    def project(scan_msg: LaserScan, robot_pose_world: PoseWorld, map_image: MapImage) -> List[Pixel]:
        robot_x, robot_y, robot_yaw = robot_pose_world
        cos_yaw = math.cos(robot_yaw)
        sin_yaw = math.sin(robot_yaw)

        points: List[Pixel] = []
        angle = scan_msg.angle_min
        for r in scan_msg.ranges:
            if scan_msg.range_min <= r <= scan_msg.range_max and math.isfinite(r):
                lx = r * math.cos(angle)
                ly = r * math.sin(angle)

                wx = robot_x + lx * cos_yaw - ly * sin_yaw
                wy = robot_y + lx * sin_yaw + ly * cos_yaw

                px, py = map_image.world_to_pixel(wx, wy)
                if map_image.in_bounds(px, py):
                    points.append((px, py))

            angle += scan_msg.angle_increment

        return points


@dataclass
class RenderConfig:
    show_particles: bool = True
    show_laser_scan: bool = True
    show_best_pose: bool = True
    particle_radius: int = 2
    best_pose_radius: int = 4
    laser_point_radius: int = 1
    laser_color: BGRColor = COLOR_LASER
    # 不透明度（0〜1）。1.0 で従来どおり上書き、1.0 未満で下の地図の色が透けて見える
    laser_alpha: float = 1.0
    particle_alpha: float = 1.0


class OverlayRenderer:
    """スナップショット履歴を時系列カラー(新しいほど赤寄り)でベース画像に描画する"""

    def __init__(self, config: RenderConfig) -> None:
        self.config = config

    def render(self, base_map_img: np.ndarray, history: Sequence[Snapshot]) -> np.ndarray:
        overlay = base_map_img.copy()
        n = len(history)
        if n == 0:
            return overlay

        for i, snap in enumerate(history):
            t = i / (n - 1) if n > 1 else 1.0
            color = self._color_for(t)
            is_latest = i == n - 1

            if self.config.show_particles:
                self._draw_particles(overlay, snap.particles, color)

            if self.config.show_laser_scan and is_latest:
                self._draw_laser_points(overlay, snap.laser_points, self.config.laser_color)

            if self.config.show_best_pose and snap.pose is not None:
                self._draw_best_pose(overlay, snap.pose, t)

        return overlay

    def _draw_particles(self, img: np.ndarray, particles: Sequence[WeightedPixel], color: BGRColor) -> None:
        """particle_time_series_node.py方式:円の輪郭ではなく、
        パーティクル位置の画素をベクトル演算で直接上書きする。
        重み(weight)は座標抽出時に無視され、点の大きさには反映しない。"""
        if not particles:
            return

        points = np.array([(px, py) for px, py, _weight in particles], dtype=np.int32)
        px_arr = points[:, 0]
        py_arr = points[:, 1]

        valid = (
            (px_arr >= 0)
            & (py_arr >= 0)
            & (px_arr < img.shape[1])
            & (py_arr < img.shape[0])
        )
        if not np.any(valid):
            return

        mask = np.zeros(img.shape[:2], dtype=bool)
        mask[py_arr[valid], px_arr[valid]] = True
        self._blend(img, mask, color, self.config.particle_alpha)

    def _draw_laser_points(self, img: np.ndarray, points: Sequence[Pixel], color: BGRColor) -> None:
        if not points:
            return
        mask = np.zeros(img.shape[:2], dtype=np.uint8)
        for px, py in points:
            cv2.circle(mask, (px, py), self.config.laser_point_radius, 255, -1)
        self._blend(img, mask.astype(bool), color, self.config.laser_alpha)

    @staticmethod
    def _blend(img: np.ndarray, mask: np.ndarray, color: BGRColor, alpha: float) -> None:
        """mask の画素を color で塗る。alpha < 1 なら下の色と混ぜる（アルファ合成）。
        同じ画素に何度描いても1回分しか混ぜない（点が重なっても濃くならない）。"""
        if alpha >= 1.0:
            img[mask] = color
            return
        below = img[mask].astype(np.float32)
        mixed = alpha * np.array(color, dtype=np.float32) + (1.0 - alpha) * below
        img[mask] = np.clip(np.rint(mixed), 0, 255).astype(np.uint8)

    def _draw_best_pose(self, img: np.ndarray, pose: PosePixel, t: float) -> None:
        px, py, yaw = pose
        color = self._color_for(t)
        r = max(1, int(self.config.best_pose_radius * (0.4 + 0.6 * t)))

        cv2.circle(img, (px, py), r, (0, 0, 0), 2)
        cv2.circle(img, (px, py), r, color, -1)

        length = r * 3
        ex = int(px + length * math.cos(yaw))
        ey = int(py - length * math.sin(yaw))
        cv2.arrowedLine(img, (px, py), (ex, ey), (0, 0, 0), 2, tipLength=0.4)

    @staticmethod
    def _color_for(t: float) -> BGRColor:
        t = max(0.0, min(1.0, t))
        hue = int(120 * (1.0 - t))
        hsv = np.uint8([[[hue, 255, 220]]])
        bgr = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0][0]
        return int(bgr[0]), int(bgr[1]), int(bgr[2])


class ImageSaver:
    """タイムスタンプ付きでオーバーレイ画像・カメラ画像をディスクへ保存する"""

    def __init__(self, output_dir: Union[str, Path] = '.') -> None:
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)

    def save(
        self,
        overlay: Optional[np.ndarray],
        camera_img: Optional[np.ndarray],
        stamp: Optional[Time] = None,
    ) -> Tuple[bool, str]:
        if overlay is None:
            return False, 'No overlay image available'

        # 2026_0906_135042_123 の形式(ミリ秒まで付けて連続保存時の上書きを防ぐ)
        when = (datetime.fromtimestamp(stamp.nanoseconds * 1e-9) if stamp is not None
                else datetime.now())
        timestamp = when.strftime('%Y_%m%d_%H%M%S_%f')[:-3]
        try:
            overlay_path = self.output_dir / f'{timestamp}_overlay.png'
            cv2.imwrite(str(overlay_path), overlay)
            message = f'Overlay saved to {overlay_path}'

            if camera_img is not None:
                perspective_path = self.output_dir / f'{timestamp}_perspective.png'
                cv2.imwrite(str(perspective_path), camera_img)
                message += f', Perspective saved to {perspective_path}'

            return True, message
        except Exception as e:  # 保存失敗はサービス応答として呼び出し元へ返す
            return False, f'Error saving images: {e}'


class StateLogger:
    """key毎に直前の状態を覚え、状態が変化した時だけログを出す"""

    _UNSET = object()

    def __init__(self, logger) -> None:
        self._logger = logger
        self._states: dict = {}

    def get(self, key: str):
        return self._states.get(key)

    def update(self, key: str, state, message: str, level: str = 'info') -> bool:
        """状態が前回と異なればlevelでmessageを出力し、Trueを返す"""
        if self._states.get(key, self._UNSET) == state:
            return False
        self._states[key] = state
        # rclpyは同じ呼び出し行で重要度を変えると例外になるため、重要度毎に行を分ける
        if level == 'error':
            self._logger.error(message)
        elif level == 'warn':
            self._logger.warn(message)
        else:
            self._logger.info(message)
        return True


@dataclass
class NodeParams:
    capture_interval_sec: float = 1.0
    # この秒数以上受信が無ければ途絶とみなす(0以下で無効)
    topic_timeout_sec: float = 3.0
    snapshot_count: int = 5
    particle_topic: str = '/particle_cloud'
    particle_msg_type: str = 'ParticleCloud'
    show_particles: bool = True
    show_laser_scan: bool = True
    show_best_pose: bool = True
    particle_radius: int = 2
    best_pose_radius: int = 4
    laser_point_radius: int = 1
    laser_point_color: List[int] = field(default_factory=lambda: list(COLOR_LASER))
    laser_alpha: float = 1.0      # LiDAR点群の不透明度（0〜1）
    particle_alpha: float = 1.0   # パーティクルの不透明度（0〜1）
    # 重畳画像との時刻差がこれ以下のカメラ画像だけを組にして保存する [秒]
    camera_sync_tolerance_sec: float = 0.2


class Superposition(Node):
    def __init__(self) -> None:
        super().__init__('superposition')

        self.params = self._load_params()
        self.map_image = MapImage()
        self.renderer = OverlayRenderer(RenderConfig(
            show_particles=self.params.show_particles,
            show_laser_scan=self.params.show_laser_scan,
            show_best_pose=self.params.show_best_pose,
            particle_radius=self.params.particle_radius,
            best_pose_radius=self.params.best_pose_radius,
            laser_point_radius=self.params.laser_point_radius,
            laser_color=self._laser_color(),
            laser_alpha=self._alpha('laser_alpha'),
            particle_alpha=self._alpha('particle_alpha'),
        ))
        self.saver = ImageSaver('/tmp')
        self.cv_bridge = CvBridge()

        # --- 最新メッセージのキャッシュ ---
        self.latest_particle_msg: Optional[ParticleMsg] = None
        self.latest_scan_msg: Optional[LaserScan] = None
        self.camera_buffer: Deque[Image] = deque(maxlen=CAMERA_BUFFER_SIZE)
        self.latest_capture: Optional[Capture] = None

        # --- 状態変化時のみログを出すためのロガー ---
        self.state_log = StateLogger(self.get_logger())

        # --- 購読トピック毎の最終受信時刻(途絶検知用) ---
        self._last_received: dict = {}

        # --- 一度でもパブリッシュしたか(「開始」と「再開」のログを出し分ける) ---
        self._has_published = False

        # --- 監視する購読トピックと、ログに出すデータの名前 ---
        self._topic_sources = {
            self.params.particle_topic: 'パーティクル',
            '/scan': 'LiDARスキャン',
            '/camera/color/image_raw': 'カメラ画像',
        }

        # --- スナップショット履歴 ---
        self.snapshot_history: Deque[Snapshot] = deque(maxlen=self.params.snapshot_count)

        # --- 連続保存用の状態管理変数 ---
        self._continuous_save_timer = None
        self._images_to_save = 0

        self._init_subscriptions_and_services()

        self.capture_timer = self.create_timer(
            self.params.capture_interval_sec, self._on_capture_timer)
        self.monitor_timer = self.create_timer(1.0, self._on_monitor_timer)
        # 重ねる回数・間隔は動いている間に変えられる（RViz の検知パネル・ros2 param set）
        self.add_on_set_parameters_callback(self._on_set_parameters)

        interval = self.params.capture_interval_sec
        self.get_logger().info(
            f'{interval}秒ごと、'
            f'直近{self.params.snapshot_count}個の重畳画像を、'
            f'{interval}秒ごとに /vlm_context_image へパブリッシュ')
        self.get_logger().info(
            f'起動 (particle_topic={self.params.particle_topic}, '
            f'particle_msg_type={self.params.particle_msg_type}, '
            f'capture_interval={self.params.capture_interval_sec}s, '
            f'topic_timeout={self.params.topic_timeout_sec}s, '
            f'snapshot_count={self.params.snapshot_count}, '
            f'show_particles={self.params.show_particles}, '
            f'show_laser_scan={self.params.show_laser_scan}, '
            f'show_best_pose={self.params.show_best_pose}, '
            f'laser_alpha={self.renderer.config.laser_alpha}, '
            f'particle_alpha={self.renderer.config.particle_alpha})')

    def _on_set_parameters(self, params) -> SetParametersResult:
        """snapshot_count・capture_interval_sec をその場で反映する（履歴は空にし、たまるまで配信しない）。

        ほかのパラメータは起動のときだけ。vlm_judge_node はこの 2 つを /parameter_events で知り、
        プロンプト v3 の数をそれに合わせる。
        """
        live = {'snapshot_count', 'capture_interval_sec'}
        for prm in params:
            if prm.name not in live:
                return SetParametersResult(
                    successful=False,
                    reason=f'{prm.name} は起動のときだけ決められる（変えられるのは {sorted(live)}）')
            if prm.name == 'snapshot_count' and not 1 <= int(prm.value) <= 30:
                return SetParametersResult(successful=False, reason='snapshot_count は 1〜30')
            if prm.name == 'capture_interval_sec' and not float(prm.value) > 0.0:
                return SetParametersResult(successful=False, reason='capture_interval_sec は正の数')
        for prm in params:
            before = getattr(self.params, prm.name)
            if before == prm.value:
                continue
            setattr(self.params, prm.name, prm.value)
            if prm.name == 'capture_interval_sec':
                self.capture_timer.cancel()
                self.destroy_timer(self.capture_timer)
                self.capture_timer = self.create_timer(
                    self.params.capture_interval_sec, self._on_capture_timer)
            self.snapshot_history = deque(maxlen=self.params.snapshot_count)
            self.get_logger().info(
                f'[設定] {prm.name}：{before} → {prm.value}'
                f'（履歴を空にした。{self.params.snapshot_count}枚たまったらパブリッシュを再開）')
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------
    # 初期化
    # ------------------------------------------------------------------
    def _load_params(self) -> NodeParams:
        defaults = NodeParams()
        for name, default in vars(defaults).items():
            self.declare_parameter(name, default)
        values = {name: self.get_parameter(name).value for name in vars(defaults)}
        return NodeParams(**values)

    def _alpha(self, name: str) -> float:
        """不透明度のパラメータを検証する。0より大きく1以下でなければ1.0（上書き）にする"""
        value = float(getattr(self.params, name))
        if 0.0 < value <= 1.0:
            return value
        self.get_logger().warn(f'{name}が不正です({value})。1.0（上書き）を使用します')
        return 1.0

    def _laser_color(self) -> BGRColor:
        """laser_point_colorパラメータ(BGR)を検証してタプルへ変換する"""
        raw = self.params.laser_point_color
        try:
            channels = [int(c) for c in raw]
        except (TypeError, ValueError):
            channels = []

        if len(channels) != 3 or any(c < 0 or c > 255 for c in channels):
            self.get_logger().warn(
                f'laser_point_colorが不正です({raw})。既定値{COLOR_LASER}を使用します')
            return COLOR_LASER

        return channels[0], channels[1], channels[2]

    def _init_subscriptions_and_services(self) -> None:
        map_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        particle_qos = QoSProfile(
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self._on_map, map_qos)

        particle_type = PoseArray if self.params.particle_msg_type == 'PoseArray' else ParticleCloud
        self.particle_sub = self.create_subscription(
            particle_type, self.params.particle_topic, self._on_particles, particle_qos)

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)

        self.camera_sub = self.create_subscription(
            Image, '/camera/color/image_raw', self._on_camera, qos_profile_sensor_data)

        self.image_pub = self.create_publisher(Image, '/vlm_context_image', 10)

        self.save_service = self.create_service(
            SaveOverlayImage, '/save_overlay_image', self._on_save_overlay_request)

    # ------------------------------------------------------------------
    # 購読コールバック
    # ------------------------------------------------------------------
    def _on_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        # 定期的に再配信されても、地図の中身(サイズ・解像度・原点)が変わった時だけログを出す
        self.state_log.update(
            'map',
            (info.width, info.height, info.resolution,
             info.origin.position.x, info.origin.position.y),
            f'マップ受信 (/map, {info.width}x{info.height}, '
            f'resolution={info.resolution:.3f})')
        self.map_image.update(msg)

    def _on_particles(self, msg: ParticleMsg) -> None:
        self._mark_received(self.params.particle_topic)
        empty = isinstance(msg, PoseArray) and len(msg.poses) == 0
        self.state_log.update(
            'particles_empty', empty,
            f'パーティクルが空です ({self.params.particle_topic})' if empty
            else f'パーティクル受信 ({self.params.particle_topic})',
            level='warn' if empty else 'info')
        self.latest_particle_msg = None if empty else msg

    def _on_scan(self, msg: LaserScan) -> None:
        self._mark_received('/scan')
        self.latest_scan_msg = msg

    def _on_camera(self, msg: Image) -> None:
        self._mark_received('/camera/color/image_raw')
        self.camera_buffer.append(msg)
        if self.latest_capture is not None and self.latest_capture.camera_pending:
            self._resolve_camera(self.latest_capture)

    # ------------------------------------------------------------------
    # publisherの有無・受信状態の監視
    # ------------------------------------------------------------------
    def _mark_received(self, topic: str) -> None:
        """受信時刻を記録し、未受信/途絶からの復帰時だけログを出す"""
        self._last_received[topic] = self.get_clock().now()
        source = self._topic_sources[topic]
        prev = self.state_log.get(f'recv:{topic}')
        self.state_log.update(
            f'recv:{topic}', 'receiving',
            f'{source}の受信再開 ({topic})' if prev == 'timeout'
            else f'{source}の受信開始 ({topic})')

    def _on_monitor_timer(self) -> None:
        # 購読トピック: publisherの有無の変化をログに出す
        for topic, source in self._topic_sources.items():
            # パーティクルはpublisherの有無を通知しない(途絶判定も対象外)
            if topic == self.params.particle_topic:
                continue
            has_pub = self.count_publishers(topic) > 0
            prev = self.state_log.get(f'pub:{topic}')
            if has_pub:
                message = f'{source}のpublisherを検出 ({topic})'
            elif prev:
                message = f'{source}のpublisherがいなくなりました ({topic})'
            else:
                message = f'{source}のpublisherがいません ({topic})'
            self.state_log.update(
                f'pub:{topic}', has_pub, message,
                level='info' if has_pub else 'warn')
            self._check_timeout(topic)

    def _check_timeout(self, topic: str) -> None:
        # AMCLは静止中パーティクルを配信しないため、パーティクルは途絶判定の対象外
        if topic == self.params.particle_topic:
            return
        timeout = self.params.topic_timeout_sec
        last = self._last_received.get(topic)
        if timeout <= 0.0 or last is None:
            return
        elapsed = (self.get_clock().now() - last).nanoseconds * 1e-9
        if elapsed >= timeout:
            self.state_log.update(
                f'recv:{topic}', 'timeout',
                f'{self._topic_sources[topic]}の受信途絶 '
                f'({topic}, {timeout:.1f}秒以上受信なし)', level='warn')

    # ------------------------------------------------------------------
    # キャプチャ・描画・配信
    # ------------------------------------------------------------------
    def _on_capture_timer(self) -> None:
        # キャプチャはcapture_interval_sec毎に走るため、状態が変わった時だけログを出す
        if not self.map_image.ready:
            self.state_log.update(
                'capture', 'no_map', 'マップ未受信のためキャプチャを待機中', level='warn')
            return
        if self.latest_particle_msg is None:
            self.state_log.update(
                'capture', 'no_particle', 'パーティクル未受信のためキャプチャを待機中', level='warn')
            return

        try:
            snapshot = self._build_snapshot(self.latest_particle_msg)
            self.snapshot_history.append(snapshot)

            # snapshot_count枚たまるまでは描画・パブリッシュしない
            if len(self.snapshot_history) < self.params.snapshot_count:
                self.state_log.update(
                    'capture', 'collecting',
                    f'スナップショット収集中 ({self.params.snapshot_count}枚たまったらパブリッシュ開始)')
                return

            overlay = self.renderer.render(self.map_image.image, self.snapshot_history)
            stamp = self._capture_stamp()
            self.latest_capture = Capture(overlay, stamp, None, None, camera_pending=True)
            self._resolve_camera(self.latest_capture)
            self._publish_overlay()
        except Exception as e:  # 同じエラーが続いても1回だけ出す
            self.state_log.update(
                'capture', ('error', str(e)), f'重畳画像の生成・配信に失敗: {e}', level='error')
            return

        self.state_log.update(
            'capture', 'publishing',
            '重畳画像のパブリッシュ再開 (/vlm_context_image)' if self._has_published
            else '重畳画像のパブリッシュ開始 (/vlm_context_image)')
        self._has_published = True

        in_map = snapshot.pose is not None
        if in_map:
            in_map_message = ('推定姿勢は地図内です' if self.state_log.get('pose_in_map') is None
                              else '推定姿勢が地図内に戻りました')
        self.state_log.update(
            'pose_in_map', in_map,
            in_map_message if in_map else '推定姿勢が地図の範囲外です',
            level='info' if in_map else 'warn')

    def _build_snapshot(self, particle_msg: ParticleMsg) -> Snapshot:
        pose_px = PoseEstimator.best_pose_pixel(particle_msg, self.map_image)

        particles: List[WeightedPixel] = []
        if self.params.show_particles:
            particles = PoseEstimator.particle_pixels(particle_msg, self.map_image)

        laser_points: List[Pixel] = []
        if (self.params.show_laser_scan
                and self.latest_scan_msg is not None
                and pose_px is not None):
            best_pose_world = PoseEstimator.best_pose_world(particle_msg)
            if best_pose_world is not None:
                laser_points = ScanProjector.project(
                    self.latest_scan_msg, best_pose_world, self.map_image)

        return Snapshot(pose=pose_px, particles=particles, laser_points=laser_points)

    def _capture_stamp(self) -> Time:
        """重畳画像の時刻。描画に使ったスキャンの時刻とし、無ければ現在時刻"""
        if self.params.show_laser_scan and self.latest_scan_msg is not None:
            return Time.from_msg(self.latest_scan_msg.header.stamp)
        return self.get_clock().now()

    def _resolve_camera(self, capture: Capture) -> None:
        """captureに組にするカメラ画像を決める

        カメラ画像は重畳画像より遅れて届くため、重畳画像の時刻の時点ではそれより後の画像が
        まだ無いことが多い。その時点で選ぶと常に古い側の画像になるので、stampより後の画像が
        届くまでは決定せず(camera_pending)、カメラ画像を受信するたびに選び直す
        """
        capture.camera_msg, capture.camera_time_diff = self._find_camera_msg(capture.stamp)
        capture.camera_pending = not (
            self.camera_buffer
            and Time.from_msg(self.camera_buffer[-1].header.stamp) >= capture.stamp)

    def _find_camera_msg(self, stamp: Time) -> Tuple[Optional[Image], Optional[float]]:
        """stampに最も近いカメラ画像と時刻差[秒]を返す。許容差を超えればNone"""
        if not self.camera_buffer:
            return None, None
        msg = min(
            self.camera_buffer,
            key=lambda m: abs((Time.from_msg(m.header.stamp) - stamp).nanoseconds))
        diff = (Time.from_msg(msg.header.stamp) - stamp).nanoseconds * 1e-9
        if abs(diff) > self.params.camera_sync_tolerance_sec:
            return None, diff
        return msg, diff

    def _publish_overlay(self) -> None:
        if self.latest_capture is None:
            return

        out_msg = self.cv_bridge.cv2_to_imgmsg(self.latest_capture.overlay, encoding='bgr8')
        out_msg.header.stamp = self.latest_capture.stamp.to_msg()
        out_msg.header.frame_id = self.map_image.frame_id
        self.image_pub.publish(out_msg)

    # ------------------------------------------------------------------
    # 保存サービス
    # ------------------------------------------------------------------
    def _on_save_overlay_request(self, request, response):
        num_images = request.num_images if request.num_images > 0 else 1
        interval = float(request.interval_sec)

        self.get_logger().info(
            f'保存要求を受信 (num_images={num_images}, interval_sec={interval})')

        if num_images == 1 or interval <= 0.0:
            success, message = self._save_single_image()
            response.success = success
            response.message = message
            return response

        self._cancel_continuous_save_timer(log_cancel=True)
        self._images_to_save = num_images

        self._save_single_image()
        self._images_to_save -= 1

        if self._images_to_save > 0:
            self._continuous_save_timer = self.create_timer(
                interval, self._on_continuous_save_timer)

        response.success = True
        response.message = f'{interval}秒ごとに合計{num_images}枚の画像保存を開始しました。'
        return response

    def _on_continuous_save_timer(self) -> None:
        if self._images_to_save > 0:
            self._save_single_image()
            self._images_to_save -= 1

        if self._images_to_save <= 0:
            self._cancel_continuous_save_timer(log_cancel=False)
            self.get_logger().info('指定された全画像の連続保存が完了しました。')

    def _cancel_continuous_save_timer(self, log_cancel: bool) -> None:
        if self._continuous_save_timer is not None:
            self._continuous_save_timer.cancel()
            self._continuous_save_timer = None
            if log_cancel:
                self.get_logger().info('以前の保存処理をキャンセルして新しい保存を開始します。')

    def _save_single_image(self) -> Tuple[bool, str]:
        """最新の重畳画像と、同時刻のカメラ画像を組で保存し、成否とメッセージを返す"""
        capture = self.latest_capture
        if capture is None:
            self.get_logger().warn('オーバーレイ画像未生成のため保存をスキップ')
            return self.saver.save(None, None)

        # 連続保存中に毎枚同じ警告が出ないよう、カメラ画像の有無は変化時のみログを出す
        camera_img = None
        tolerance = self.params.camera_sync_tolerance_sec
        if capture.camera_msg is not None:
            try:
                camera_img = self.cv_bridge.imgmsg_to_cv2(
                    capture.camera_msg, desired_encoding='bgr8')
                self.state_log.update(
                    'save_camera', 'ok', '保存: 同時刻のカメラ画像も保存します')
            except Exception as e:
                self.state_log.update(
                    'save_camera', ('error', str(e)),
                    f'カメラ画像の変換に失敗したため、オーバーレイ画像のみ保存します: {e}',
                    level='error')
        elif capture.camera_time_diff is not None:
            self.state_log.update(
                'save_camera', 'out_of_sync',
                f'重畳画像と{tolerance}秒以内のカメラ画像が無いため、オーバーレイ画像のみ保存します '
                f'(最も近い画像の時刻差 {capture.camera_time_diff:+.3f}秒)', level='warn')
        else:
            self.state_log.update(
                'save_camera', 'missing',
                'カメラ画像未受信のため、オーバーレイ画像のみ保存します', level='warn')

        success, message = self.saver.save(capture.overlay, camera_img, capture.stamp)
        if success and camera_img is not None:
            message += f' (時刻差 {capture.camera_time_diff:+.3f}秒)'
        if success:
            self.get_logger().info(message)
        else:
            self.get_logger().error(message)
        return success, message


def main(args=None) -> None:
    # rclpyのSIGINTハンドラはcontextを先に閉じてしまい「終了」ログを出せないため無効化する。
    # KeyboardInterruptで抜ける形だと、メッセージを受け取るC++の処理の最中にSIGINTが当たったとき
    # RuntimeError（Unable to convert call argument）になってTracebackで落ちるので、
    # SIGINT・SIGTERMでは旗を立てるだけにし、spin_onceのループを抜けてからshutdownする
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Superposition()
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(True))
    try:
        while rclpy.ok() and not stop:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.get_logger().info('終了')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
