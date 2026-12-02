"""sim か実機の一式と、VLM で誘拐を検知・復帰させる 2 つのノードを 1 回で起動する

  robot:=sim  … sim_collection.launch.py（Gazebo＋nav2＋superposition。地図は iscas_museum に固定）
  robot:=real … raspicat_navigation のナビの launch ＋ superposition
                （use_camera:=true なら camera_server も）
                （ドライバ・LiDAR は ssh 先の raspicat で別に起動しておく）
  どちらも最後に vlm_detector.launch.py（vlm_judge_node・kidnap_recovery_node）を呼ぶ
  （use_vlm:=false なら呼ばない。API に送らずに sim・実機と rviz だけ動かす）。
  sim では sim_motor_keeper（1 分ごとに /motor_power）も起動する（motor_keeper:=false で止める）。
  sim では sim_teleporter も起動する（rviz の「Teleport」で置いた位置に Gazebo のロボットを運ぶ）。
  emcl2 のときは、emcl2 のログをターミナルに出さず（emcl2_quiet:=true が既定）、
  emcl2_log_relay がログファイルから WARN 以上だけを出し直す。

API の設定：直接なら `export ANTHROPIC_API_KEY=<your-key>`、Worker なら WORKER_URL・APP_ACCESS_TOKEN を
設定した端末で起動する（どちらもなければ vlm_judge_node が止まる）。

例：
  ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py                    # sim
  ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py dry_run:=true gui:=true
  ros2 launch vlm_kidnapping_detect vlm_detector_bringup.launch.py robot:=real \\
      map:=/abs/path/map.yaml use_camera:=true \\
      video_device:=/dev/v4l/by-id/usb-XXXX-video-index0

引数の一覧は README の「まとめて起動する」、または --show-args。

【他の PC で動かすとき】ナビの launch の名前が違えば nav2_launch:=、地図は map:=、パラメータは params_file:=、
カメラは video_device:= で変える。実機の既定のナビの launch は REAL_NAV2_LAUNCH（下）。
include はすべて GroupAction(forwarding=False) で囲む（親の引数、例えば空の map が include 先へ漏れて
既定値を上書きしないようにするため）。
"""
from __future__ import annotations

from launch import LaunchContext, LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

PACKAGE = 'vlm_kidnapping_detect'
NAV_PACKAGE = 'raspicat_navigation'
# 実機の既定のナビの launch（raspicat_navigation/launch/ の中）。amcl のファイル名の綴りは実際のまま
REAL_NAV2_LAUNCH = {'emcl2': 'real_nav2_emcl2.launch.py', 'amcl': 'amcl_raspciat_nav2.launch.py'}
# superposition が読むパーティクル（sim_collection.launch.py の LOCALIZERS と同じ値）
PARTICLES = {
    'emcl2': {'particle_topic': '/particlecloud', 'particle_msg_type': 'PoseArray'},
    'amcl': {'particle_topic': '/particle_cloud', 'particle_msg_type': 'ParticleCloud'},
}
REAL_ONLY = ('nav2_launch', 'map', 'params_file', 'video_device')
# vlm_detector.launch.py にそのまま渡す引数
DETECTOR_ARGS = ('detect_on_start', 'dry_run', 'use_camera', 'interval_sec', 'model', 'api', 'out_dir')

ARGS: dict[str, tuple[str, str]] = {
    'robot': ('sim', 'sim または real'),
    'localizer': ('emcl2', 'emcl2 または amcl（検知の launch にも渡す。全域リセットの service が変わる）'),
    'gui': ('false', 'sim のとき Gazebo の画面（gzclient）も開く'),
    'use_rviz': ('true', 'rviz を開く（2D Pose Estimate・Nav2 Goal・ウェイポイント・誘拐の確率のグラフ）'),
    'emcl2_quiet': ('true', 'emcl2 のとき、emcl2 のログをターミナルに出さず、WARN 以上だけを emcl2_log_relay で出し直す'
                    '（false なら今までどおり全部出す。ファイルにはどちらでも残る）'),
    'motor_keeper': ('true', 'sim のとき、1 分ごとに /motor_power を呼ぶ（ドライバは cmd_vel が 60 秒来ないとモーターを切る）'),
    'nav2_launch': ('', 'real だけ。raspicat_navigation/launch/ のファイル名（空なら localizer で決まる既定）'),
    'map': ('', 'real だけ・必須。地図の yaml の絶対パス'),
    'params_file': ('', 'real だけ。nav2・emcl2 のパラメータの yaml（空ならナビの launch の既定）'),
    'video_device': ('', 'real で use_camera:=true のとき。カメラのデバイス（空なら camera_server.yaml の値）'),
    'use_vlm': ('true', 'false なら検知の 2 つのノード（vlm_judge_node・kidnap_recovery_node）を起動しない'
                '（API に送らない。sim・実機・superposition・rviz だけ動かす。確率のグラフは出ない）'),
    'detect_on_start': ('false', 'true なら起動したらすぐ API に送り始める（false なら RViz の検知パネルの「開始」を待つ）'),
    'dry_run': ('false', 'true ならリセットを呼ばない'),
    'use_camera': ('false', 'カメラ画像も VLM に送るか（real では true のときだけ camera_server を起動）'),
    'interval_sec': ('5.0', '判定の間隔 [s]'),
    'model': ('claude-opus-5-5', 'モデル名'),
    'api': ('auto', 'auto / anthropic（Claude の API に直接）/ worker'),
    'out_dir': ('', '検知ノードの記録先（空なら ~/.ros/vlm_detector/<日時>）'),
}


def _include(package: str, launch_file: str, args: dict[str, str]) -> GroupAction:
    """launch を include する。親の引数は引き継がず、args だけを渡す（空の値は渡さない）。"""
    path = PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])
    source = PythonLaunchDescriptionSource(path)
    passed = {k: v for k, v in args.items() if v != ''}
    include = IncludeLaunchDescription(source, launch_arguments=passed.items())
    return GroupAction([include], forwarding=False)


def _config(name: str) -> PathJoinSubstitution:
    return PathJoinSubstitution([FindPackageShare(PACKAGE), 'config', name])


def _sim(get) -> list:
    actions = [_include(PACKAGE, 'sim_collection.launch.py',
                        {'localizer': get('localizer'), 'emcl2_quiet': get('emcl2_quiet')})]
    if get('motor_keeper').lower() == 'true':
        actions.append(Node(package=PACKAGE, executable='sim_motor_keeper',
                            name='sim_motor_keeper', output='screen', emulate_tty=True))
    # rviz の「Teleport」（/teleport_pose）で置いた位置に、Gazebo のロボットを運ぶ
    actions.append(Node(package=PACKAGE, executable='sim_teleporter', name='sim_teleporter',
                        output='screen', emulate_tty=True))
    if get('gui').lower() == 'true':
        actions.append(_include('gazebo_ros', 'gzclient.launch.py', {}))
    # sim_collection.launch.py はデータ収集用に rviz を切っているので、ここで開く
    actions += _rviz(get, use_sim_time=True)
    return actions


def _rviz(get, use_sim_time: bool) -> list:
    """rviz を開く。設定は nav2.rviz に誘拐の確率のグラフ（/kidnap_belief_plot）を足した config/rviz/vlm_detector.rviz。"""
    if get('use_rviz').lower() != 'true':
        return []
    return [Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                 arguments=['-d', _config('rviz/vlm_detector.rviz')],
                 parameters=[{'use_sim_time': use_sim_time}])]


def _real(get) -> list:
    localizer = get('localizer')
    if not get('map'):
        raise RuntimeError('robot:=real では map:=<地図の yaml の絶対パス> を渡してください')
    nav2_launch = get('nav2_launch') or REAL_NAV2_LAUNCH[localizer]
    actions: list = [
        LogInfo(msg=f'[bringup] 実機：{NAV_PACKAGE}/{nav2_launch}・地図 {get("map")}'),
        _include(NAV_PACKAGE, nav2_launch, {
            'use_sim_time': 'False', 'map': get('map'), 'params_file': get('params_file'),
            # rviz はナビの launch では開かず、下でグラフを足した設定で開く
            'use_rviz': 'false',
            'emcl2_quiet': get('emcl2_quiet') if localizer == 'emcl2' else '',
        }),
        Node(package=PACKAGE, executable='superposition', name='superposition_node',
             output='screen',
             parameters=[_config('superposition.yaml'), PARTICLES[localizer]]),
    ]
    actions += _rviz(get, use_sim_time=False)
    # カメラ画像を送らないときは camera_server も起動しない（カメラがつながっていなくてもよい）
    if get('use_camera').lower() == 'true':
        camera_params: list = [_config('camera_server.yaml')]
        if device := get('video_device'):
            camera_params.append({'video_device': device})
        actions.append(Node(package=PACKAGE, executable='camera_server', name='camera_server_node',
                            output='screen', parameters=camera_params))
    elif get('video_device'):
        actions.append(LogInfo(msg='[bringup] use_camera:=false なので video_device は使わない'))
    return actions


def _setup(context: LaunchContext) -> list:
    def get(name: str) -> str:
        return LaunchConfiguration(name).perform(context).strip()

    robot, localizer = get('robot').lower(), get('localizer')
    if robot not in ('sim', 'real'):
        raise RuntimeError(f'robot は sim か real：{robot}')
    if localizer not in PARTICLES:
        raise RuntimeError(f'localizer は {list(PARTICLES)} のどれか：{localizer}')

    actions: list = []
    if robot == 'sim':
        if ignored := [k for k in REAL_ONLY if get(k)]:
            actions.append(LogInfo(msg=f'[bringup] sim では {", ".join(ignored)} を使わない（無視する）'))
        actions += _sim(get)
    else:
        actions += _real(get)

    # emcl2 のログを静かにしたときは、ファイルから WARN 以上だけを出し直す
    # （real で nav2_launch に emcl2_quiet を持たない launch を渡したときは、emcl2 がそのまま出すので重なる）
    if localizer == 'emcl2' and get('emcl2_quiet').lower() == 'true':
        actions.append(Node(package=PACKAGE, executable='emcl2_log_relay', name='emcl2_log_relay',
                            output='screen', emulate_tty=True))

    if get('use_vlm').lower() != 'true':
        actions.append(LogInfo(msg='[bringup] use_vlm:=false なので検知のノードは起動しない（API に送らない）'))
        return actions

    detector = {k: get(k) for k in DETECTOR_ARGS}
    detector |= {'localizer': localizer, 'use_sim_time': 'true' if robot == 'sim' else 'false'}
    actions.append(_include(PACKAGE, 'vlm_detector.launch.py', detector))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + [OpaqueFunction(function=_setup)])
