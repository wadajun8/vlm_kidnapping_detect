cmake_minimum_required(VERSION 3.8)
project(vlm_kidnapping_detect)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
# ※ find_package(ament_cmake_python REQUIRED) は削除

# カスタムサービスのビルド
# （ここで自動的にPython用のサービスモジュールも生成されます）
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SaveOverlayImage.srv"
  "msg/VlmJudgment.msg"
  "msg/KidnapBelief.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs
)

# ※ ament_python_install_package(${PROJECT_NAME}) は削除（これが衝突の原因）

# ノード（実行ファイル）のインストール
# RENAMEを使うと--symlink-installでもコピーになり、ノードの変更に再ビルドが必要になる。
# そのため元のファイル名でインストールし、実行ファイル名はそこへのシンボリックリンクにする
#   lib/<pkg>/camera_server -> camera_server_node.py -> (symlink-install時) src内のファイル
set(NODES
  "superposition:vlm_kidnapping_detect/superposition/map_scan_superposition.py"
  "camera_server:vlm_kidnapping_detect/camera_server/camera_server_node.py"
  "collect_dataset:data_collection/collect_dataset.py"
  "record_environment:data_collection/record_environment.py"
  "vlm_judge_node:vlm_kidnapping_detect/detector/vlm_judge_node.py"
  "kidnap_recovery_node:vlm_kidnapping_detect/detector/kidnap_recovery_node.py"
  "emcl2_log_relay:vlm_kidnapping_detect/bringup/emcl2_log_relay.py"
  "sim_motor_keeper:vlm_kidnapping_detect/bringup/sim_motor_keeper.py"
  "sim_teleporter:vlm_kidnapping_detect/bringup/sim_teleporter.py"
)
foreach(node IN LISTS NODES)
  string(REPLACE ":" ";" node "${node}")
  list(GET node 0 exec_name)
  list(GET node 1 script)
  get_filename_component(script_name ${script} NAME)
  install(PROGRAMS ${script} DESTINATION lib/${PROJECT_NAME})
  install(CODE "execute_process(COMMAND \${CMAKE_COMMAND} -E create_symlink
    ${script_name} \$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/${exec_name})")
endforeach()

# ノードが import するモジュール（ノードと同じ lib/<pkg> に置く）
install(FILES
  vlm_kidnapping_detect/detector/belief.py
  vlm_kidnapping_detect/detector/belief_plot.py
  vlm_kidnapping_detect/detector/worker_client.py
  vlm_kidnapping_detect/detector/prompt_v3.py
  DESTINATION lib/${PROJECT_NAME}
)

# プロンプト（vlm_judge_node が使う。ai_token_program/prompts/ からそのままコピーしたもの）
install(DIRECTORY prompts/
  DESTINATION share/${PROJECT_NAME}/prompts
)

# launchファイル
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# パラメータファイル
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# データセット収集（data_collection/）の launch・パラメータ
install(DIRECTORY data_collection/launch/
  DESTINATION share/${PROJECT_NAME}/launch
)
install(DIRECTORY data_collection/config/
  DESTINATION share/${PROJECT_NAME}/config
)

# リソースファイルのインストール
install(DIRECTORY resource/
  DESTINATION share/${PROJECT_NAME}/resource
)
ament_index_register_resource(${PROJECT_NAME} CONTENT "")

# RViz のツール「Teleport」（/teleport_pose に姿勢を出し、sim_teleporter がロボットを運ぶ）と
# パネル「Kidnap detector」（検知の開始／停止・設定の変更）。どちらも rviz_plugins/
# ライブラリ名は rosidl が使う ${PROJECT_NAME} と重ならないようにする
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
set(CMAKE_AUTOMOC ON)
add_library(${PROJECT_NAME}_rviz_plugins SHARED
  rviz_plugins/teleport_tool.cpp
  rviz_plugins/teleport_tool.hpp
  rviz_plugins/detector_panel.cpp
  rviz_plugins/detector_panel.hpp
)
target_compile_features(${PROJECT_NAME}_rviz_plugins PUBLIC cxx_std_17)
ament_target_dependencies(${PROJECT_NAME}_rviz_plugins
  rclcpp pluginlib rviz_common rviz_default_plugins geometry_msgs std_srvs rcl_interfaces
)
# このパッケージの msg（KidnapBelief）を C++ で使う
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(${PROJECT_NAME}_rviz_plugins Qt5::Widgets "${cpp_typesupport_target}")
install(TARGETS ${PROJECT_NAME}_rviz_plugins
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
pluginlib_export_plugin_description_file(rviz_common rviz_plugins/plugins.xml)

ament_package()
