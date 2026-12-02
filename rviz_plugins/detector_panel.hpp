// SPDX-FileCopyrightText: 2026 Junya Wada
// SPDX-License-Identifier: BSD-3-Clause
//
// RViz のパネル「Kidnap detector」：VLM の誘拐の検知を開始／停止し、設定をその場で変える。
// 中身は各ノードの ROS 2 パラメータを書き換えるだけ（ros2 param set と同じ）。
//   /vlm_judge_node       enabled・interval_sec・use_camera・model
//   /superposition_node   snapshot_count・capture_interval_sec
//   /kidnap_recovery_node threshold・dry_run、サービス ~/reset_belief（確率を初期値に戻す）
// 今の確率・段階・待っているかは /kidnap_belief から表示する。

#ifndef VLM_KIDNAPPING_DETECT__DETECTOR_PANEL_HPP_
#define VLM_KIDNAPPING_DETECT__DETECTOR_PANEL_HPP_

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_event.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "vlm_kidnapping_detect/msg/kidnap_belief.hpp"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QTimer;

namespace vlm_kidnapping_detect
{

class DetectorPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit DetectorPanel(QWidget * parent = nullptr);
  ~DetectorPanel() override;

  void onInitialize() override;

private Q_SLOTS:
  void onTimer();
  void onToggle();
  void onResetBelief();

private:
  struct Remote
  {
    std::string name;
    std::shared_ptr<rclcpp::AsyncParametersClient> client;
    bool loaded = false;      // 今の値を読んで入力欄に入れたか
    bool loading = false;
  };

  void setParam(Remote & remote, const rclcpp::Parameter & param);
  void load(Remote & remote, const std::vector<std::string> & names);
  void applyValue(const std::string & node, const rclcpp::Parameter & param);
  void setMessage(const QString & text);

  rclcpp::Node::SharedPtr node_;
  Remote judge_;
  Remote superposition_;
  Remote recovery_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;
  rclcpp::Subscription<vlm_kidnapping_detect::msg::KidnapBelief>::SharedPtr belief_sub_;
  rclcpp::Subscription<rcl_interfaces::msg::ParameterEvent>::SharedPtr events_sub_;

  // ROS のコールバックで受け取り、QTimer で画面に出す（画面の部品は GUI のスレッドだけで触る）
  std::mutex mutex_;
  std::vector<std::pair<std::string, rclcpp::Parameter>> pending_values_;
  std::vector<QString> pending_messages_;
  vlm_kidnapping_detect::msg::KidnapBelief::SharedPtr belief_;
  bool enabled_ = false;

  QLabel * state_label_;
  QLabel * belief_label_;
  QLabel * message_label_;
  QPushButton * toggle_button_;
  QPushButton * reset_button_;
  QDoubleSpinBox * interval_spin_;
  QSpinBox * count_spin_;
  QDoubleSpinBox * capture_spin_;
  QCheckBox * camera_check_;
  QCheckBox * reset_check_;
  QDoubleSpinBox * threshold_spin_;
  QComboBox * model_combo_;
  QTimer * timer_;
};

}  // namespace vlm_kidnapping_detect

#endif  // VLM_KIDNAPPING_DETECT__DETECTOR_PANEL_HPP_
