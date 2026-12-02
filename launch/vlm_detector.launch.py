"""VLM で誘拐を検知して復帰させる 2 つのノード（vlm_judge_node・kidnap_recovery_node）を起動する

superposition（/vlm_context_image）と emcl2 が動いている前提。パラメータは config/vlm_detector.yaml。
API の環境変数を設定した端末で起動する（直接なら ANTHROPIC_API_KEY、Worker なら WORKER_URL・APP_ACCESS_TOKEN）。

  ros2 launch vlm_kidnapping_detect vlm_detector.launch.py                 # リセットあり
  ros2 launch vlm_kidnapping_detect vlm_detector.launch.py dry_run:=true   # 判定と確率だけ（リセットしない）
  ros2 launch vlm_kidnapping_detect vlm_detector.launch.py use_camera:=true interval_sec:=2.0 model:=claude-haiku-5-5
  ros2 launch vlm_kidnapping_detect vlm_detector.launch.py detect_on_start:=true   # 起動したらすぐ API に送り始める

vlm_judge_node は既定で「停止中」で起動し、API に送らない。RViz の検知パネルの「開始」
（または ros2 param set /vlm_judge_node enabled true）で送り始める。
  ros2 launch vlm_kidnapping_detect vlm_detector.launch.py localizer:=amcl     # 全域リセットを amcl の service にする

記録は out_dir（既定は ~/.ros/vlm_detector/<起動した日時>/）の judge/ と recovery/ に残る。
"""
from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

GLOBAL_RESET_SERVICES = {'emcl2': '/global_localization', 'amcl': '/reinitialize_global_localization'}

ARGS = {
    'localizer': ('emcl2', 'emcl2 または amcl（全域リセットの service が変わる）'),
    'detect_on_start': ('false', 'true なら起動したらすぐ API に送り始める（false なら RViz の検知パネルの「開始」を待つ）'),
    'dry_run': ('false', 'true ならリセットを呼ばない'),
    'use_sim_time': ('true', 'シミュレータなら true'),
    'use_camera': ('false', 'カメラ画像も送るか'),
    'interval_sec': ('5.0', '判定の間隔 [s]'),
    'model': ('claude-opus-5-5', 'モデル名'),
    'api': ('auto', 'auto / anthropic（Claude の API に直接）/ worker'),
    'out_dir': ('', '記録先（空なら ~/.ros/vlm_detector/<日時>）'),
}


def launch_nodes(context):
    get = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    config = PathJoinSubstitution([FindPackageShare('vlm_kidnapping_detect'), 'config', 'vlm_detector.yaml'])
    out = Path(get('out_dir') or Path.home() / '.ros' / 'vlm_detector' / datetime.now().strftime('%Y_%m%d_%H%M%S'))
    sim = get('use_sim_time').lower() == 'true'
    localizer = get('localizer')
    if localizer not in GLOBAL_RESET_SERVICES:
        raise RuntimeError(f'localizer は {list(GLOBAL_RESET_SERVICES)} のどれか: {localizer}')
    return [
        # 止めたときに応答待ちを最大 25 秒待つ（vlm_judge_node の STOP_WAIT_SEC）ので、SIGTERM はその後にする
        Node(package='vlm_kidnapping_detect', executable='vlm_judge_node', name='vlm_judge_node',
             output='screen', emulate_tty=True, sigterm_timeout='30',
             parameters=[config, {'use_sim_time': sim, 'out_dir': str(out / 'judge'),
                                  'use_camera': get('use_camera').lower() == 'true',
                                  'interval_sec': float(get('interval_sec')), 'model': get('model'),
                                  'api': get('api'),
                                  'enabled': get('detect_on_start').lower() == 'true'}]),
        Node(package='vlm_kidnapping_detect', executable='kidnap_recovery_node', name='kidnap_recovery_node',
             output='screen', emulate_tty=True,
             parameters=[config, {'use_sim_time': sim, 'out_dir': str(out / 'recovery'),
                                  'dry_run': get('dry_run').lower() == 'true',
                                  'global_localization_service': GLOBAL_RESET_SERVICES[localizer]}]),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + [OpaqueFunction(function=launch_nodes)])
