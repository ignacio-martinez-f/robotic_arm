// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Bridge's kinematics lookup for the teaching draft: where the tip is at
// each taught point. Part of the class declared in bridge.hpp.

#include "barc_gui/bridge.hpp"

#include <cmath>
#include <vector>

namespace barc_gui
{

namespace
{
/// The key a taught point is cached under: its joint values, in microradians.
std::vector<long long> jointKey(const std::vector<double> & joints)
{
  std::vector<long long> key;
  key.reserve(joints.size());
  for (double q : joints) {
    key.push_back(std::llround(q * 1e6));
  }
  return key;
}
}  // namespace

void Bridge::locateTeach(barc_interfaces::msg::TeachState::ConstSharedPtr teach)
{
  using Step = barc_interfaces::msg::RoutineStep;
  using Waypoint = barc_interfaces::msg::Waypoint;
  located_ = teach;
  // The ticket tells the answers of this draft from those of one already
  // replaced: only the last one asked for is emitted when they are all in.
  const uint64_t ticket = ++locate_ticket_;
  auto pending = std::make_shared<int>(0);
  for (const auto & s : teach->steps) {
    if (s.kind != Step::KIND_MOVE || s.point.target_kind != Waypoint::TARGET_JOINTS ||
      s.point.joint_positions.size() != joint_names_.size())
    {
      continue;
    }
    const auto key = jointKey(s.point.joint_positions);
    if (fk_cache_.count(key) || !cli_fk_->service_is_ready()) {
      continue;
    }
    auto req = std::make_shared<moveit_msgs::srv::GetPositionFK::Request>();
    req->header.frame_id = base_frame_;
    req->fk_link_names = {tcp_frame_};
    req->robot_state.joint_state.name = joint_names_;
    req->robot_state.joint_state.position = s.point.joint_positions;
    ++*pending;
    cli_fk_->async_send_request(req,
      [this, key, ticket, pending](
        rclcpp::Client<moveit_msgs::srv::GetPositionFK>::SharedFuture future) {
        const auto res = future.get();
        // 1 is MoveItErrorCodes::SUCCESS.
        if (res && res->error_code.val == 1 && !res->pose_stamped.empty()) {
          const auto & p = res->pose_stamped.front().pose.position;
          fk_cache_[key] = {p.x, p.y, p.z};
        }
        if (--*pending == 0 && ticket == locate_ticket_) {
          emitTeachLocated();
        }
      });
  }
  // What is known already, at once: a draft whose points were all asked for
  // before needs no answer to be shown.
  emitTeachLocated();
}

void Bridge::emitTeachLocated()
{
  using Step = barc_interfaces::msg::RoutineStep;
  using Waypoint = barc_interfaces::msg::Waypoint;
  TeachPositions out;
  if (located_) {
    for (const auto & s : located_->steps) {
      StepPosition at;
      if (s.kind == Step::KIND_MOVE && s.point.target_kind == Waypoint::TARGET_JOINTS) {
        auto it = fk_cache_.find(jointKey(s.point.joint_positions));
        if (it != fk_cache_.end()) {
          at.known = true;
          at.x = it->second[0];
          at.y = it->second[1];
          at.z = it->second[2];
        }
      }
      out.push_back(at);
    }
  }
  emit teachLocated(out);
}

}  // namespace barc_gui
