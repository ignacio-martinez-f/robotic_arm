// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Bridge's state and event callbacks, connection watch, the queue of
// orders for the door and the routine loads. Part of the class declared in
// bridge.hpp.

#include "barc_gui/bridge.hpp"
#include "barc_gui/status_logic.hpp"

#include <algorithm>
#include <mutex>
#include <string>
#include <utility>

namespace barc_gui
{

double Bridge::now() const
{
  return static_cast<double>(node_->get_clock()->now().nanoseconds()) / 1e9;
}

void Bridge::onState(StateMsg::ConstSharedPtr msg)
{
  last_state_time_ = now();
  if (!connected_) {
    connected_ = true;
    ever_connected_ = true;
    emit connectionChanged(true);
    // A line of its own on connecting. /ui/event_log is not latched, so an
    // interface that opens after the system finds the panel blank and cannot
    // tell whether there is nothing or nothing arrives.
    localLine(0, "log_connected");
  }
  emit stateReceived(msg);
}

void Bridge::onEvent(EventMsg::ConstSharedPtr msg)
{
  emit eventReceived(msg);
}

void Bridge::watchConnection()
{
  // /system_state is republished with a heartbeat precisely so that its
  // absence can be noticed. Without this, the last message would stay on
  // screen forever and the operator would be reading a machine that is gone.
  if (!connected_) {
    return;
  }
  if (now() - last_state_time_ > state_timeout_) {
    connected_ = false;
    localLine(2, "log_no_state");
    emit connectionChanged(false);
  }
}

void Bridge::request(const QString & action, const QString & argument)
{
  std::lock_guard<std::mutex> lock(queue_mutex_);
  queue_.emplace_back(action, argument);
}

void Bridge::drainQueue()
{
  for (;;) {
    std::pair<QString, QString> pending_request;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (queue_.empty()) {
        return;
      }
      pending_request = queue_.front();
      queue_.pop_front();
    }

    if (!cli_action_->service_is_ready()) {
      localLine(2, "log_no_router");
      continue;
    }

    auto req = std::make_shared<barc_interfaces::srv::TriggerAction::Request>();
    req->action = pending_request.first.toStdString();
    req->argument = pending_request.second.toStdString();

    const QString action = pending_request.first;
    // zero_joint: the panel waits for the door's answer before it lets the
    // button be pressed again (the firmware's result reaches the event log
    // through arm_control).
    const int zero_joint = action == QStringLiteral("zero_joint")
      ? pending_request.second.mid(1).toInt() : 0;
    // control_mode: the same, for the Control mode box.
    const bool control_mode = action == QStringLiteral("control_mode");
    cli_action_->async_send_request(
      req,
      [this, action, zero_joint, control_mode](
        rclcpp::Client<barc_interfaces::srv::TriggerAction>::SharedFuture future) {
        auto response = future.get();
        if (zero_joint > 0) {
          emit zeroAnswered(zero_joint, static_cast<bool>(response),
            response && response->success,
            response ? QString::fromStdString(response->message) : QString());
        }
        if (control_mode) {
          emit controlModeAnswered(static_cast<bool>(response),
            response && response->success,
            response ? QString::fromStdString(response->message) : QString());
        }
        if (!response) {
          localLine(1, "log_no_response", action);
        } else if (!response->success) {
          // The reason is written by input_router, which is the one that
          // knows why it said no. Here it is only framed.
          localLine(1, "log_rejected", action,
            QString::fromStdString(response->message));
        }
      });
  }
}

void Bridge::setDriver(int joint, bool on)
{
  // A command like any other: the door (input_router) runs it.
  request(QStringLiteral("set_driver"),
    QStringLiteral("j%1:%2").arg(joint).arg(on ? QStringLiteral("on") : QStringLiteral("off")));
}

void Bridge::setAllDrivers(bool on)
{
  request(QStringLiteral("set_driver"),
    on ? QStringLiteral("all:on") : QStringLiteral("all:off"));
}

void Bridge::zeroJoint(int joint)
{
  request(QStringLiteral("zero_joint"), QStringLiteral("j%1").arg(joint));
}

void Bridge::setControlMode(unsigned closed_mask)
{
  request(QStringLiteral("control_mode"), controlModeArgument(closed_mask));
}

void Bridge::loadRoutine(const QString & name)
{
  std::lock_guard<std::mutex> lock(load_mutex_);
  if (std::find(loads_.begin(), loads_.end(), name) == loads_.end()) {
    loads_.push_back(name);
  }
}

void Bridge::drainLoads()
{
  if (load_sent_ >= 0.0) {
    if (now() - load_sent_ <= load_timeout_) {
      return;
    }
    // Given up on. An answer that still arrives carries an old ticket and is
    // dropped: the tab has already been told there was none.
    emit routineLoaded(load_name_, nullptr);
    load_sent_ = -1.0;
  }

  QString name;
  {
    std::lock_guard<std::mutex> lock(load_mutex_);
    if (loads_.empty()) {
      return;
    }
    name = loads_.front();
    loads_.pop_front();
  }
  if (!cli_load_->service_is_ready()) {
    emit routineLoaded(name, nullptr);
    return;
  }

  auto req = std::make_shared<LoadRoutineSrv::Request>();
  req->routine_name = name.toStdString();
  load_name_ = name;
  load_sent_ = now();
  const uint64_t ticket = ++load_ticket_;
  cli_load_->async_send_request(
    req,
    [this, name, ticket](rclcpp::Client<LoadRoutineSrv>::SharedFuture future) {
      if (ticket != load_ticket_ || load_sent_ < 0.0) {
        return;
      }
      load_sent_ = -1.0;
      emit routineLoaded(name, future.get());
    });
}

void Bridge::localLine(int level, const std::string & key,
  const QString & a1, const QString & a2)
{
  // It travels as a key and not as text, so the panel can write it again in
  // the other language. Writing it here would freeze it in whatever language
  // was set when it happened.
  emit ownLine(level, QString::fromStdString(key), a1, a2);
}

}  // namespace barc_gui
