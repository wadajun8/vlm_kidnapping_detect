// SPDX-FileCopyrightText: 2026 Junya Wada
// SPDX-License-Identifier: BSD-3-Clause
//
// RViz のツール「Teleport」。中身は rviz_default_plugins の GoalTool（2D Goal Pose）と同じ形で、
// 名前・ショートカット（t）・既定の出す先（/teleport_pose）だけを変えている。

#include "teleport_tool.hpp"

#include <string>

#include <rviz_common/display_context.hpp>
#include <rviz_common/properties/qos_profile_property.hpp>
#include <rviz_common/properties/string_property.hpp>

namespace vlm_kidnapping_detect
{

TeleportTool::TeleportTool()
: rviz_default_plugins::tools::PoseTool(), qos_profile_(5)
{
  shortcut_key_ = 't';
  topic_property_ = new rviz_common::properties::StringProperty(
    "Topic", "/teleport_pose",
    "ロボットを運ぶ先の姿勢を出す topic（sim_teleporter が受け取って Gazebo のロボットを運ぶ）",
    getPropertyContainer(), SLOT(updateTopic()), this);
  qos_profile_property_ =
    new rviz_common::properties::QosProfileProperty(topic_property_, qos_profile_);
}

TeleportTool::~TeleportTool() = default;

void TeleportTool::onInitialize()
{
  PoseTool::onInitialize();
  qos_profile_property_->initialize(
    [this](rclcpp::QoS profile) {this->qos_profile_ = profile;});
  setName("Teleport");
  updateTopic();
}

void TeleportTool::updateTopic()
{
  rclcpp::Node::SharedPtr node = context_->getRosNodeAbstraction().lock()->get_raw_node();
  publisher_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(
    topic_property_->getStdString(), qos_profile_);
  clock_ = node->get_clock();
}

void TeleportTool::onPoseSet(double x, double y, double theta)
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = clock_->now();
  msg.header.frame_id = context_->getFixedFrame().toStdString();
  msg.pose.position.x = x;
  msg.pose.position.y = y;
  msg.pose.position.z = 0.0;
  msg.pose.orientation = orientationAroundZAxis(theta);
  logPose("teleport", msg.pose.position, msg.pose.orientation, theta, msg.header.frame_id);
  publisher_->publish(msg);
}

}  // namespace vlm_kidnapping_detect

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(vlm_kidnapping_detect::TeleportTool, rviz_common::Tool)
