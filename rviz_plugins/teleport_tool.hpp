// SPDX-FileCopyrightText: 2026 Junya Wada
// SPDX-License-Identifier: BSD-3-Clause
//
// RViz のツール「Teleport」：クリックで位置、ドラッグで向きを決め、その姿勢を PoseStamped で出す（既定 /teleport_pose）。
// 操作は RViz 標準の「2D Goal Pose」（rviz_default_plugins::tools::GoalTool）と同じで、出す先だけが違う。
// sim では sim_teleporter ノードがこれを受け取り、Gazebo のロボットをその位置に運ぶ（体ごと運ばれる誘拐）。

#ifndef VLM_KIDNAPPING_DETECT__TELEPORT_TOOL_HPP_
#define VLM_KIDNAPPING_DETECT__TELEPORT_TOOL_HPP_

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_default_plugins/tools/pose/pose_tool.hpp>

namespace rviz_common
{
namespace properties
{
class StringProperty;
class QosProfileProperty;
}  // namespace properties
}  // namespace rviz_common

namespace vlm_kidnapping_detect
{

class TeleportTool : public rviz_default_plugins::tools::PoseTool
{
  Q_OBJECT

public:
  TeleportTool();
  ~TeleportTool() override;

  void onInitialize() override;

protected:
  void onPoseSet(double x, double y, double theta) override;

private Q_SLOTS:
  void updateTopic();

private:
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  rclcpp::Clock::SharedPtr clock_;
  rviz_common::properties::StringProperty * topic_property_;
  rviz_common::properties::QosProfileProperty * qos_profile_property_;
  rclcpp::QoS qos_profile_;
};

}  // namespace vlm_kidnapping_detect

#endif  // VLM_KIDNAPPING_DETECT__TELEPORT_TOOL_HPP_
