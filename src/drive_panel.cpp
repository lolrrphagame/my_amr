// Copyright 2026 TanLoc
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <mutex>

#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QTimer>
#include <QVBoxLayout>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/panel.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "std_msgs/msg/string.hpp"

namespace my_amr
{
class DrivePanel : public rviz_common::Panel
{
public:
  explicit DrivePanel(QWidget * parent = nullptr)
  : Panel(parent), label_(new QLabel(tr("Waiting for motor readiness"), this))
  {
    label_->setWordWrap(true);
    label_->setTextFormat(Qt::PlainText);
    auto layout = new QVBoxLayout(this);
    layout->addWidget(label_);
    auto timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this]() {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = std::chrono::steady_clock::now().time_since_epoch();
        const auto age = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count() - sent_;
        label_->setText(
          sent_ > 0 && age >= 0 && age < 400000000 ?
          text_ : tr("Waiting for fresh motor readiness"));
      });
    timer->start(100);
  }

  void onInitialize() override
  {
    auto node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
    subscription_ = node->create_subscription<std_msgs::msg::String>(
      "/amr/navigation_state", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String & message) {
        const auto state = QJsonDocument::fromJson(QByteArray::fromStdString(message.data)).object();
        const auto sent = state.value("sent_monotonic_ns").toDouble();
        const auto reason = state.value("reason").toString();
        QString title = state.value("fault").toBool() ? tr("DRIVE FAULT") : tr("DRIVE UNAVAILABLE");
        if (state.value("ready").toBool()) {
          title = state.value("web_control").toBool() ? tr("WEB CONTROL READY") :
            tr("RVIZ CONTROL READY");
        }
        std::lock_guard<std::mutex> lock(mutex_);
        sent_ = sent;
        text_ = title + QStringLiteral("\n") + reason;
      });
  }

private:
  QLabel * label_;
  std::mutex mutex_;
  double sent_ = 0;
  QString text_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};
}  // namespace my_amr

PLUGINLIB_EXPORT_CLASS(my_amr::DrivePanel, rviz_common::Panel)
