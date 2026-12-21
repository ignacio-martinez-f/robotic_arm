// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Bridge's readings sent at the readout rate: joints, encoders, nodes and
// the TCP. Part of the class declared in bridge.hpp.

#include "barc_gui/bridge.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>

namespace barc_gui
{

double Bridge::secondsSinceState() const
{
  // Negative when none ever arrived. That is not the same as "long ago": the
  // bar says different things, and they are different.
  if (!ever_connected_) {
    return -1.0;
  }
  return now() - last_state_time_;
}

void Bridge::emitReadings()
{
  emit jointsChanged(jointReadings());
  emit tcpChanged(tcpReading());
  emit nodesChanged(nodeReadings());
  emit encodersChanged(encoderReadings());
}

JointReadings Bridge::jointReadings() const
{
  JointReadings out;
  // Outside CONNECTED, dashes: nobody is talking to the arm, and whatever
  // arrives while the port closes is not its current state.
  if (phase_ != PortState::CONNECTED) {
    return out;
  }
  auto msg = joints_;
  if (!msg || msg->name.empty()) {
    return out;
  }
  // Cut to the shorter one: if for whatever reason fewer positions than names
  // arrived, the ones present are shown instead of crashing.
  const size_t n = std::min(msg->name.size(), msg->position.size());
  auto fault = arm_fault_;
  for (size_t i = 0; i < n; ++i) {
    JointReading j;
    j.name = QString::fromStdString(msg->name[i]);
    j.degrees = msg->position[i] * 180.0 / M_PI;
    // Only if the arm spoke about THIS joint. Leaving it false does not say
    // "good", it says "nobody has said anything about it".
    // The fault names its joint by number (1..6); the names are this
    // window's `joint_names`, in that order.
    const size_t fault_joint = fault ? fault->joint : 0;
    if (fault && fault_joint >= 1 && fault_joint <= joint_names_.size() &&
      joint_names_[fault_joint - 1] == msg->name[i])
    {
      j.has_fault = true;
      j.fault = fault->fault;
    }
    out.push_back(j);
  }
  return out;
}

EncoderReadings Bridge::encoderReadings() const
{
  EncoderReadings out;
  // Like the joints: outside CONNECTED, or with nothing recent, dashes.
  if (phase_ != PortState::CONNECTED || !encoders_ || encoders_time_ < 0.0 ||
    now() - encoders_time_ > encoder_timeout_)
  {
    return out;
  }
  const size_t n = std::min(joint_names_.size(), encoders_->angle.size());
  for (size_t i = 0; i < n; ++i) {
    EncoderReading e;
    e.name = QString::fromStdString(joint_names_[i]);
    e.degrees = static_cast<double>(encoders_->angle[i]) * 180.0 / M_PI;
    e.valid = (encoders_->valid & (1u << i)) != 0;
    e.closed_loop = (encoders_->closed_loop & (1u << i)) != 0;
    e.closed_active = (encoders_->closed_active & (1u << i)) != 0;
    out.push_back(e);
  }
  return out;
}

NodeReadings Bridge::nodeReadings() const
{
  NodeReadings out;
  const double t_now = now();
  // The map comes sorted by name, which is how it has to be shown: a list
  // that reorders itself every time a heartbeat arrives cannot be read.
  for (const auto & entry_pair : heartbeats_) {
    NodeReading n;
    n.name = entry_pair.first;
    n.state = entry_pair.second.state;
    n.detail = entry_pair.second.detail;
    n.alive = (t_now - entry_pair.second.seen) <= heartbeat_timeout_;
    n.heard = true;
    out.push_back(n);
  }
  // And the known ones that never beat, as not alive.
  for (const auto & name : known_nodes_) {
    const QString q = QString::fromStdString(name);
    if (heartbeats_.find(q) == heartbeats_.end()) {
      NodeReading n;
      n.name = q;
      out.push_back(n);
    }
  }
  for (auto & n : out) {
    n.starting = !n.alive && graph_.count(n.name) > 0;
    n.core = std::find(core_nodes_.begin(), core_nodes_.end(),
        n.name.toStdString()) != core_nodes_.end();
  }
  return out;
}

namespace
{
/// A pose in mm and roll/pitch/yaw degrees.
PoseReading toReading(const geometry_msgs::msg::Pose & pose)
{
  const auto & p = pose.position;
  const auto & r = pose.orientation;

  // Quaternion to roll/pitch/yaw by hand, so as not to drag in another
  // library for six lines of trigonometry.
  const double sinr = 2.0 * (r.w * r.x + r.y * r.z);
  const double cosr = 1.0 - 2.0 * (r.x * r.x + r.y * r.y);
  const double sinp = 2.0 * (r.w * r.y - r.z * r.x);
  const double siny = 2.0 * (r.w * r.z + r.x * r.y);
  const double cosy = 1.0 - 2.0 * (r.y * r.y + r.z * r.z);
  const double degrees = 180.0 / M_PI;

  PoseReading out;
  out.x = p.x * 1000.0;
  out.y = p.y * 1000.0;
  out.z = p.z * 1000.0;
  out.rx = std::atan2(sinr, cosr) * degrees;
  // Clamped before asin: a quaternion with rounding noise can give something
  // like 1.0000001 and return NaN, which is painted as "nan" on screen.
  out.ry = std::asin(std::max(-1.0, std::min(1.0, sinp))) * degrees;
  out.rz = std::atan2(siny, cosy) * degrees;
  return out;
}
}  // namespace

TcpReading Bridge::tcpReading() const
{
  TcpReading out;
  // Same as the joints: without CONNECTED there is no tip to measure.
  if (phase_ != PortState::CONNECTED) {
    return out;
  }
  std::lock_guard<std::mutex> lock(position_mutex_);
  // Older than a second is a mode_manager that stopped talking: dashes, not
  // a position the arm has left.
  if (last_position_time_ < 0.0 || now() - last_position_time_ > 1.0 ||
    !last_position_.valid)
  {
    return out;
  }
  out.valid = true;
  out.reference = QString::fromStdString(last_position_.work_frame);
  out.bpos = toReading(last_position_.bpos);
  out.mpos = toReading(last_position_.mpos);
  out.wpos0 = toReading(last_position_.wpos0);
  out.wpos = toReading(last_position_.wpos);
  out.space = static_cast<int>(last_position_.active_work_space);
  out.wpos_valid = last_position_.wpos_valid;
  out.tool = QString::fromStdString(last_position_.tool);
  return out;
}

}  // namespace barc_gui
