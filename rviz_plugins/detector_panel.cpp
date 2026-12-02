// SPDX-FileCopyrightText: 2026 Junya Wada
// SPDX-License-Identifier: BSD-3-Clause
//
// RViz のパネル「Kidnap detector」。説明は detector_panel.hpp の先頭。

#include "detector_panel.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>

#include <rviz_common/display_context.hpp>

namespace vlm_kidnapping_detect
{

namespace
{
// パネルで選べるモデル（Claude だけ。料金は config/vlm_detector.yaml の prices）
const char * const kModels[] = {"claude-opus-5-5", "claude-sonnet-5-5", "claude-haiku-5-5"};
}  // namespace

DetectorPanel::DetectorPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  state_label_ = new QLabel("検知のノードを待っている…");
  state_label_->setStyleSheet("font-weight: bold;");
  belief_label_ = new QLabel("");
  message_label_ = new QLabel("");
  message_label_->setWordWrap(true);

  toggle_button_ = new QPushButton("開始");
  reset_button_ = new QPushButton("確率を初期値に戻す");
  auto * buttons = new QHBoxLayout;
  buttons->addWidget(toggle_button_);
  buttons->addWidget(reset_button_);

  interval_spin_ = new QDoubleSpinBox;
  interval_spin_->setRange(0.5, 300.0);
  interval_spin_->setSingleStep(0.5);
  interval_spin_->setSuffix(" 秒ごと");
  count_spin_ = new QSpinBox;
  count_spin_->setRange(1, 30);
  count_spin_->setSuffix(" 回分");
  capture_spin_ = new QDoubleSpinBox;
  capture_spin_->setRange(0.1, 10.0);
  capture_spin_->setSingleStep(0.5);
  capture_spin_->setSuffix(" 秒ごと");
  camera_check_ = new QCheckBox("カメラ画像も送る");
  reset_check_ = new QCheckBox("しきい値を超えたらリセットする");
  threshold_spin_ = new QDoubleSpinBox;
  threshold_spin_->setRange(0.05, 0.99);
  threshold_spin_->setSingleStep(0.05);
  threshold_spin_->setDecimals(2);
  model_combo_ = new QComboBox;
  for (const char * m : kModels) {
    model_combo_->addItem(m);
  }
  // 矢印やキー入力の途中では送らず、確定したとき（Enter・フォーカスが外れたとき）だけ送る
  for (auto * spin : {interval_spin_, capture_spin_, threshold_spin_}) {
    spin->setKeyboardTracking(false);
  }
  count_spin_->setKeyboardTracking(false);

  auto * form = new QFormLayout;
  form->addRow("API を呼ぶ間隔", interval_spin_);
  form->addRow("重ねる回数", count_spin_);
  form->addRow("重ねる間隔", capture_spin_);
  form->addRow("モデル", model_combo_);
  form->addRow("しきい値", threshold_spin_);
  form->addRow(camera_check_);
  form->addRow(reset_check_);

  auto * layout = new QVBoxLayout;
  layout->addWidget(state_label_);
  layout->addWidget(belief_label_);
  layout->addLayout(buttons);
  layout->addLayout(form);
  layout->addWidget(message_label_);
  layout->addStretch();
  setLayout(layout);

  for (QWidget * w : std::vector<QWidget *>{toggle_button_, reset_button_, interval_spin_, count_spin_,
      capture_spin_, camera_check_, reset_check_, threshold_spin_, model_combo_})
  {
    w->setEnabled(false);
  }

  connect(toggle_button_, &QPushButton::clicked, this, &DetectorPanel::onToggle);
  connect(reset_button_, &QPushButton::clicked, this, &DetectorPanel::onResetBelief);
  connect(interval_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
    [this](double v) {setParam(judge_, rclcpp::Parameter("interval_sec", v));});
  connect(count_spin_, QOverload<int>::of(&QSpinBox::valueChanged), this,
    [this](int v) {setParam(superposition_, rclcpp::Parameter("snapshot_count", v));});
  connect(capture_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
    [this](double v) {setParam(superposition_, rclcpp::Parameter("capture_interval_sec", v));});
  connect(camera_check_, &QCheckBox::toggled, this,
    [this](bool v) {setParam(judge_, rclcpp::Parameter("use_camera", v));});
  connect(reset_check_, &QCheckBox::toggled, this,
    [this](bool v) {setParam(recovery_, rclcpp::Parameter("dry_run", !v));});
  connect(threshold_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
    [this](double v) {setParam(recovery_, rclcpp::Parameter("threshold", v));});
  connect(model_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {setParam(judge_, rclcpp::Parameter("model", model_combo_->currentText().toStdString()));});

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &DetectorPanel::onTimer);
}

DetectorPanel::~DetectorPanel() = default;

void DetectorPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  judge_.name = "/vlm_judge_node";
  superposition_.name = "/superposition_node";
  recovery_.name = "/kidnap_recovery_node";
  for (Remote * r : {&judge_, &superposition_, &recovery_}) {
    r->client = std::make_shared<rclcpp::AsyncParametersClient>(node_, r->name);
  }
  reset_client_ = node_->create_client<std_srvs::srv::Trigger>("/kidnap_recovery_node/reset_belief");
  belief_sub_ = node_->create_subscription<vlm_kidnapping_detect::msg::KidnapBelief>(
    "/kidnap_belief", 10, [this](vlm_kidnapping_detect::msg::KidnapBelief::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      belief_ = msg;
    });
  // ほかから（ros2 param set など）変えたときも入力欄に反映する
  events_sub_ = node_->create_subscription<rcl_interfaces::msg::ParameterEvent>(
    "/parameter_events", 50, [this](rcl_interfaces::msg::ParameterEvent::SharedPtr msg) {
      if (msg->node != judge_.name && msg->node != superposition_.name && msg->node != recovery_.name) {
        return;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & p : msg->changed_parameters) {
        pending_values_.emplace_back(msg->node, rclcpp::Parameter::from_parameter_msg(p));
      }
    });
  timer_->start(500);
}

void DetectorPanel::load(Remote & remote, const std::vector<std::string> & names)
{
  if (remote.loaded || remote.loading || !remote.client->service_is_ready()) {
    return;
  }
  remote.loading = true;
  const std::string name = remote.name;
  remote.client->get_parameters(names, [this, name](std::shared_future<std::vector<rclcpp::Parameter>> f) {
      std::lock_guard<std::mutex> lock(mutex_);
      try {
        for (const auto & p : f.get()) {
          pending_values_.emplace_back(name, p);
        }
        pending_values_.emplace_back(name, rclcpp::Parameter("__loaded__", true));
      } catch (const std::exception & e) {
        pending_values_.emplace_back(name, rclcpp::Parameter("__failed__", true));
        pending_messages_.push_back(QString::fromStdString(name + " の値を読めなかった：" + e.what()));
      }
    });
}

void DetectorPanel::setParam(Remote & remote, const rclcpp::Parameter & param)
{
  if (!remote.loaded || !remote.client->service_is_ready()) {
    setMessage(QString::fromStdString(remote.name + " が動いていないので変えられない"));
    return;
  }
  const std::string label = remote.name + " の " + param.get_name() + " を " + param.value_to_string();
  remote.client->set_parameters({param},
    [this, label](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
      std::lock_guard<std::mutex> lock(mutex_);
      try {
        const auto results = f.get();
        if (!results.empty() && !results[0].successful) {
          pending_messages_.push_back(QString::fromStdString("変えられなかった：" + label + "（" + results[0].reason + "）"));
        } else {
          pending_messages_.push_back(QString::fromStdString("変えた：" + label));
        }
      } catch (const std::exception & e) {
        pending_messages_.push_back(QString::fromStdString("変えられなかった：" + label + "（" + e.what() + "）"));
      }
    });
}

void DetectorPanel::applyValue(const std::string & node, const rclcpp::Parameter & p)
{
  const std::string & n = p.get_name();
  Remote * remote = node == judge_.name ? &judge_ : node == superposition_.name ? &superposition_ : &recovery_;
  if (n == "__loaded__") {
    remote->loading = false;
    remote->loaded = true;
    return;
  }
  if (n == "__failed__") {
    remote->loading = false;
    return;
  }
  if (node == judge_.name) {
    if (n == "enabled") {
      enabled_ = p.as_bool();
    } else if (n == "interval_sec") {
      const QSignalBlocker b(interval_spin_);
      interval_spin_->setValue(p.as_double());
    } else if (n == "use_camera") {
      const QSignalBlocker b(camera_check_);
      camera_check_->setChecked(p.as_bool());
    } else if (n == "model") {
      const QSignalBlocker b(model_combo_);
      const QString model = QString::fromStdString(p.as_string());
      if (model_combo_->findText(model) < 0) {
        model_combo_->addItem(model);   // yaml・launch で一覧にないモデルを指定したとき
      }
      model_combo_->setCurrentText(model);
    }
  } else if (node == superposition_.name) {
    if (n == "snapshot_count") {
      const QSignalBlocker b(count_spin_);
      count_spin_->setValue(static_cast<int>(p.as_int()));
    } else if (n == "capture_interval_sec") {
      const QSignalBlocker b(capture_spin_);
      capture_spin_->setValue(p.as_double());
    }
  } else {
    if (n == "threshold") {
      const QSignalBlocker b(threshold_spin_);
      threshold_spin_->setValue(p.as_double());
    } else if (n == "dry_run") {
      const QSignalBlocker b(reset_check_);
      reset_check_->setChecked(!p.as_bool());
    }
  }
}

void DetectorPanel::onTimer()
{
  load(judge_, {"enabled", "interval_sec", "use_camera", "model"});
  load(superposition_, {"snapshot_count", "capture_interval_sec"});
  load(recovery_, {"threshold", "dry_run"});

  std::vector<std::pair<std::string, rclcpp::Parameter>> values;
  std::vector<QString> messages;
  vlm_kidnapping_detect::msg::KidnapBelief::SharedPtr belief;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    values.swap(pending_values_);
    messages.swap(pending_messages_);
    belief = belief_;
  }
  for (const auto & [node, p] : values) {
    applyValue(node, p);
  }
  for (const auto & m : messages) {
    setMessage(m);
  }

  // ノードが落ちたら、次に戻ってきたときに読み直す
  for (Remote * r : {&judge_, &superposition_, &recovery_}) {
    if (r->loaded && !r->client->service_is_ready()) {
      r->loaded = false;
    }
  }
  const bool judge_ok = judge_.loaded;
  toggle_button_->setEnabled(judge_ok);
  interval_spin_->setEnabled(judge_ok);
  camera_check_->setEnabled(judge_ok);
  model_combo_->setEnabled(judge_ok);
  count_spin_->setEnabled(superposition_.loaded);
  capture_spin_->setEnabled(superposition_.loaded);
  reset_button_->setEnabled(recovery_.loaded);
  reset_check_->setEnabled(recovery_.loaded);
  threshold_spin_->setEnabled(recovery_.loaded);

  if (!judge_ok) {
    state_label_->setText("検知のノード（vlm_judge_node）が動いていない");
    state_label_->setStyleSheet("font-weight: bold; color: gray;");
  } else if (enabled_) {
    state_label_->setText("● 検知中（API に送っている）");
    state_label_->setStyleSheet("font-weight: bold; color: #c0392b;");
  } else {
    state_label_->setText("■ 停止中（API に送らない）");
    state_label_->setStyleSheet("font-weight: bold; color: #2c7a2c;");
  }
  toggle_button_->setText(enabled_ ? "停止" : "開始");

  if (belief) {
    static const char * const stages[] = {"監視中", "/initialpose の後", "全域リセットの後"};
    const int stage = belief->stage < 3 ? belief->stage : 0;
    belief_label_->setText(QString("誘拐の確率 %1・段階 %2（%3）%4%5")
      .arg(belief->probability, 0, 'f', 3).arg(belief->stage).arg(stages[stage])
      .arg(belief->holding ? "・リセット後の待ち" : "")
      .arg(belief->dry_run ? "・リセットしない" : ""));
  }
}

void DetectorPanel::onToggle()
{
  setParam(judge_, rclcpp::Parameter("enabled", !enabled_));
}

void DetectorPanel::onResetBelief()
{
  if (!reset_client_->service_is_ready()) {
    setMessage("kidnap_recovery_node が動いていないので戻せない");
    return;
  }
  reset_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
      std::lock_guard<std::mutex> lock(mutex_);
      pending_messages_.push_back(QString::fromStdString(f.get()->message));
    });
}

void DetectorPanel::setMessage(const QString & text)
{
  message_label_->setText(text);
}

}  // namespace vlm_kidnapping_detect

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(vlm_kidnapping_detect::DetectorPanel, rviz_common::Panel)
