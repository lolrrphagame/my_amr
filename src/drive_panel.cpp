// Copyright 2026 TanLoc
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <mutex>

#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/panel.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace my_amr
{
class DrivePanel : public rviz_common::Panel
{
public:
  explicit DrivePanel(QWidget * parent = nullptr)
  : Panel(parent), label_(new QLabel(tr("Waiting for motor readiness"), this)),
    resume_(new QPushButton(tr("Resume navigation"), this)),
    stop_(new QPushButton(tr("Request STOP"), this))
  {
    label_->setWordWrap(true);
    label_->setTextFormat(Qt::PlainText);
    auto layout = new QVBoxLayout(this);
    layout->addWidget(label_);
    layout->addWidget(resume_);
    layout->addWidget(stop_);
    resume_->setEnabled(false);
    stop_->setEnabled(false);
    connect(resume_, &QPushButton::clicked, this, [this]() {request(resume_client_);});
    connect(stop_, &QPushButton::clicked, this, [this]() {request(stop_client_);});
    auto timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this]() {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = std::chrono::steady_clock::now().time_since_epoch();
        const auto age = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count() - sent_;
        const bool fresh = sent_ > 0 && age >= 0 && age < 400000000;
        resume_->setEnabled(fresh && rviz_control_ && resume_ready_);
        stop_->setEnabled(fresh && rviz_control_);
        if (heartbeat_) {
          heartbeat_->publish(std_msgs::msg::Empty{});
        }
        label_->setText(
          fresh ?
          text_ : tr("Waiting for fresh motor readiness"));
      });
    timer->start(100);
  }

  void onInitialize() override
  {
    auto node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
    heartbeat_ = node->create_publisher<std_msgs::msg::Empty>("/amr/rviz_heartbeat", 1);
    resume_client_ = node->create_client<std_srvs::srv::Trigger>("/amr/resume_navigation");
    stop_client_ = node->create_client<std_srvs::srv::Trigger>("/amr/stop_navigation");
    subscription_ = node->create_subscription<std_msgs::msg::String>(
      "/amr/navigation_state", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String & message) {
        const auto state = QJsonDocument::fromJson(QByteArray::fromStdString(message.data)).object();
        const auto sent = state.value("sent_monotonic_ns").toDouble();
        const auto reason = state.value("reason").toString();
        QString title = state.value("fault").toBool() ? tr("DRIVE FAULT") : tr("DRIVE UNAVAILABLE");
        const auto task = state.value("task").toObject();
        if (task.value("phase").toString() == QStringLiteral("paused")) {
          title = tr("NAVIGATION PAUSED");
        } else if (state.value("ready").toBool()) {
          title = state.value("web_control").toBool() ? tr("WEB CONTROL READY") :
            tr("RVIZ CONTROL READY");
        }
        std::lock_guard<std::mutex> lock(mutex_);
        sent_ = sent;
        rviz_control_ = !state.value("web_control").toBool();
        resume_ready_ = task.value("resume_ready").toBool();
        text_ = title + QStringLiteral("\n") + reason;
      });
  }

private:
  using TriggerClient = rclcpp::Client<std_srvs::srv::Trigger>;

  static void request(const TriggerClient::SharedPtr & client)
  {
    if (client && client->service_is_ready()) {
      client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
        [](TriggerClient::SharedFuture) {});
    }
  }

  QLabel * label_;
  QPushButton * resume_;
  QPushButton * stop_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr heartbeat_;
  TriggerClient::SharedPtr resume_client_, stop_client_;
  bool rviz_control_ = false;
  bool resume_ready_ = false;
  std::mutex mutex_;
  double sent_ = 0;
  QString text_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};
}  // namespace my_amr

PLUGINLIB_EXPORT_CLASS(my_amr::DrivePanel, rviz_common::Panel)
