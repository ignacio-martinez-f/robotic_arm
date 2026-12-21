// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Bridge's handling of /link_state: the port and its phase, the session
// change, and the worlds folder. Part of the class declared in bridge.hpp.

#include "barc_gui/bridge.hpp"

#include <algorithm>
#include <mutex>
#include <string>

#include <QDesktopServices>
#include <QUrl>

namespace barc_gui
{

PortState Bridge::convertPort(const barc_interfaces::msg::LinkState & msg)
{
  // Copy, do not translate: the PortState enums carry LinkState's values, and
  // the texts come already written by link_manager.
  PortState e;
  e.port = msg.port;
  e.phase = msg.phase;
  e.attempt = msg.attempt;
  e.max_attempts = msg.max_attempts;
  e.detail = QString::fromStdString(msg.detail);
  e.active_option = QString::fromStdString(msg.active_option);
  for (int i = 0; i < PortState::kPorts; ++i) {
    const auto & p = msg.ports[i];
    e.available[i] = p.available;
    e.reason[i] = QString::fromStdString(p.unavailable_reason);
    e.default_label[i] = QString::fromStdString(p.default_label);
    e.help[i] = QString::fromStdString(p.help);
    for (const auto & o : p.options) {
      PortOption op;
      op.value = QString::fromStdString(o.value);
      op.text = QString::fromStdString(o.text);
      op.available = o.available;
      op.reason = QString::fromStdString(o.unavailable_reason);
      op.signal_dbm = o.signal_dbm;
      e.options[i].push_back(op);
    }
  }
  // Only the simulator has a folder: the one with the user's own worlds.
  e.folder = QString::fromStdString(
    msg.ports[PortState::index(PortState::SIM)].folder);
  return e;
}

void Bridge::onPort(const barc_interfaces::msg::LinkState & msg)
{
  const PortState port = convertPort(msg);
  {
    std::lock_guard<std::mutex> lock(port_mutex_);
    port_ = port;
  }
  // Compared for CHANGE, not for increase: a link_manager that restarts counts
  // from 0 again, and that is another session too. The first reading with 0
  // changes nothing, because there was none yet.
  const bool new_session = (msg.session != session_);
  const bool leaves_connected =
    (phase_ == PortState::CONNECTED && msg.phase != PortState::CONNECTED);
  if (new_session || leaves_connected) {
    clearReadings();
  }
  // A new port brings its own stack, and the nodes that only belonged to the
  // last one -- arm_control on USB and WiFi -- are forgotten with it: kept,
  // they would sit in the list as inactive for a port no longer open. The
  // nodes of the system itself stay, whatever the port.
  if (new_session) {
    for (auto it = heartbeats_.begin(); it != heartbeats_.end(); ) {
      const std::string name = it->first.toStdString();
      if (std::find(known_nodes_.begin(), known_nodes_.end(), name) == known_nodes_.end()) {
        it = heartbeats_.erase(it);
      } else {
        ++it;
      }
    }
  }
  session_ = msg.session;
  phase_ = msg.phase;
  // The session before the phase: both cross through the Qt queue, in order,
  // and the view has to reset its time before painting the model again.
  if (new_session) {
    emit sessionStarted();
  }
  emit portChanged(port);
}

void Bridge::clearReadings()
{
  // Nothing reads the TF buffer (see tf_ in bridge.hpp); it is cleared with
  // the rest. Static transforms survive clear(): tf2 keeps them in a StaticCache whose
  // clearList() does nothing, and that is welcome, because /tf_static is
  // latched and is not republished. What is cleared is the dynamic part,
  // which the new port fills again as soon as it publishes.
  tf_->clear();
  joints_.reset();
  arm_fault_.reset();
  encoders_.reset();
  encoders_time_ = -1.0;
}

PortState Bridge::port() const
{
  std::lock_guard<std::mutex> lock(port_mutex_);
  return port_;
}

void Bridge::openWorldsFolder()
{
  const QString folder = port().folder;
  if (folder.isEmpty()) {
    // Without /link_state yet it is not known where it is: no guessing.
    RCLCPP_WARN(node_->get_logger(),
      "worlds folder: link_manager has not published one");
    return;
  }
  if (!QDesktopServices::openUrl(QUrl::fromLocalFile(folder))) {
    RCLCPP_WARN(node_->get_logger(),
      "could not open %s in the file manager", qUtf8Printable(folder));
  }
}

}  // namespace barc_gui
