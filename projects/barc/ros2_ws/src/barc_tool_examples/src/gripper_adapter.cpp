// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A gripper on a ROS 2 driver that already exists: a BARC adapter (C++).
//
// The same adapter as scripts/gripper_adapter.py: the same contract and
// behaviour, held to it by the same tests (test/test_contract.py,
// test/test_check.py). Each BARC action becomes a goal of the driver's
// control_msgs/action/ParallelGripperCommand (ros2_control's
// parallel_gripper_controller, the interface of Robotiq's, Franka's hand and
// many others), and the driver's answer becomes the action's results. The
// lines marked BARC are the link with BARC. See docs/en/packages/barc_tool_sdk.md.
//
// One known difference: when the driver's result carries no position and no
// joint state was heard yet, the Python adapter raises (round(None)) where
// this one answers 0.0 mm (in move()). It cannot happen in practice: the
// adapter is ready only once a joint state was heard.
//
// WHY IT EXISTS
//   A maker's gripper already has a ROS 2 driver. BARC does not talk to it
//   directly: this node sits between them, so the driver needs no change and
//   BARC sees the same interface as with any other tool.
//
// WHAT IT SERVES (through BarcTool, the SDK does the ROS side)
//   ~/execute  the actions "open" (to max_opening_mm), "close" (to 0) and
//              "close_to" (to goal.value [mm]) of sheets/example_gripper.yaml.
//              Each ends with the opening [mm], "gripped" (stopped by a part
//              before the goal) and "reached".
//
// WHAT IT PUBLISHES (through BarcTool)
//   ~/state  latched: ready only while the driver's action server is up and
//            its joint states keep coming; the status text; the live value
//            "opening" [mm].
//
// WHAT IT READS
//   joint_states   (parameter) sensor_msgs/JointState of the driver; the
//                  finger joint gives the live opening.
//   /system_state  (through BarcTool) the stop: the running driver goal is
//                  cancelled, the gripper holds what it has.
//
// WHAT IT CALLS
//   gripper_action  (parameter) the driver's
//                   control_msgs/action/ParallelGripperCommand action server.
//
// PARAMETERS
//   gripper_action  (string) the driver's action server name.
//   joint           (string) the finger joint, in the driver and in joint_states.
//   joint_states    (string) the driver's joint states topic.
//   max_opening_mm  (double, [mm]) the full opening: the target of "open".
//                   Each finger travels half of an opening.
//   max_effort      (double, in the driver's effort unit) the effort the
//                   driver may use; sent with every goal.
//   simulated, tool (from the SDK) as in every tool.
//
// WHAT IT DOES NOT DO
//   It does not start the driver (the sheet's `start` does), and it does not
//   move the arm.
//
//   ros2 launch barc_tool_examples gripper_driver.launch.py
//   ros2 run barc_tool_examples gripper_adapter_cpp

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <control_msgs/action/parallel_gripper_command.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <barc_tool_sdk/barc_tool.hpp>                   // BARC: the link

namespace
{
constexpr auto kPoll = std::chrono::milliseconds(20);   // while waiting on the driver
constexpr double kLiveStepMm = 0.1;   // [mm] the live opening is shown again when it moved this much
// Without joint_states for this long the driver is taken as gone: the ROS
// graph can take far longer to notice a dead process.
constexpr auto kDriverSilence = std::chrono::seconds(1);

// `v` rounded to one decimal.
double round1(double v) {return std::round(v * 10.0) / 10.0;}

// `v` [mm] as text with one decimal and the unit, for the status.
std::string mm(double v)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.1f mm", v);
  return buf;
}
}  // namespace

// The adapter's node: BARC's open, close and close_to as the driver's goals.
class GripperAdapter : public barc_tool_sdk::BarcTool
{
public:
  using Gripper = control_msgs::action::ParallelGripperCommand;
  using DriverGoal = rclcpp_action::ClientGoalHandle<Gripper>;
  using Goal = barc_tool_sdk::Goal;
  using Result = barc_tool_sdk::Result;

  GripperAdapter()
  : BarcTool("gripper_adapter")                           // BARC: the sheet's driver.node
  {
    // Where the driver is: the sheet's `params`.
    action_name_ = declare_parameter<std::string>(
      "gripper_action", "/example_gripper/gripper_controller/gripper_cmd");
    joint_ = declare_parameter<std::string>("joint", "gripper_finger_joint");
    const auto states = declare_parameter<std::string>(
      "joint_states", "/example_gripper/joint_states");
    max_opening_ = declare_parameter<double>("max_opening_mm", 80.0);
    max_effort_ = declare_parameter<double>("max_effort", 20.0);

    // The driver's interface, in a reentrant group: its answers come in while
    // an action waits for them in the SDK's thread.
    driver_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    driver_ = rclcpp_action::create_client<Gripper>(this, action_name_, driver_group_);
    rclcpp::SubscriptionOptions options;
    options.callback_group = driver_group_;
    joints_ = create_subscription<sensor_msgs::msg::JointState>(
      states, 10, [this](const sensor_msgs::msg::JointState & msg) {on_joints(msg);}, options);
    watch_ = create_wall_timer(
      std::chrono::milliseconds(500), [this]() {watch_driver();}, driver_group_);

    register_action("open", [this](Goal & g) {return move(g, max_opening_);});   // BARC
    register_action("close", [this](Goal & g) {return move(g, 0.0);});
    register_action("close_to", [this](Goal & g) {return move(g, g.value);});
    watch_driver();
  }

  // Called by the SDK when the stop latches: cancel the driver's running goal.
  void on_estop() override                                // BARC: mandatory
  {
    // The driver stops where it is. A gripper holds what it has: the stop
    // does not open it.
    std::lock_guard<std::mutex> lock(mutex_);
    if (running_) {
      driver_->async_cancel_goal(running_);
    }
  }

private:
  // --- the translation ----------------------------------------------------
  // Send the driver a goal for the opening [mm], wait for it, return the results.
  // `move` is a member of this class, not std::move; the actions call it.
  Result move(Goal & goal, double opening_mm)
  {
    Gripper::Goal command;
    command.command.name = {joint_};
    command.command.position = {opening_mm / 2000.0};      // each finger: half, in m
    command.command.effort = {max_effort_};
    set_status("moving to " + mm(opening_mm));

    auto sent = driver_->async_send_goal(command);
    if (!wait(sent, goal)) {
      return stopped();
    }
    auto handle = sent.get();
    if (!handle) {
      return Result::fail("the gripper's driver refused the goal");
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      running_ = handle;
    }
    auto answer = driver_->async_get_result(handle);
    const bool done = wait(answer, goal);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      running_.reset();
    }
    if (!done) {
      driver_->async_cancel_goal(handle);
      return stopped();
    }
    const auto & result = *answer.get().result;
    if (!(result.reached_goal || result.stalled)) {
      return Result::fail("the gripper's driver did not finish the move");
    }
    double opening = 0.0;
    if (!result.state.position.empty()) {
      opening = 2000.0 * result.state.position[0];
    } else {
      std::lock_guard<std::mutex> lock(mutex_);
      opening = opening_.value_or(0.0);
    }
    set_status("idle");
    return Result::ok({
        {"opening", round1(opening), "mm"},
        {"gripped", static_cast<bool>(result.stalled)},   // stopped by a part, before the goal
        {"reached", static_cast<bool>(result.reached_goal)}});
  }

  // Wait for a driver future, giving feedback; false if the goal was stopped first.
  template<class Future>
  bool wait(Future & future, const Goal & goal)
  {
    while (future.wait_for(kPoll) != std::future_status::ready) {
      if (goal.stopped()) {                               // BARC: stop, E-stop, timeout, cancel
        return false;
      }
      goal.feedback(-1.0, "moving");
    }
    return true;
  }

  // The result of an action that was stopped before the gripper got there.
  Result stopped()
  {
    set_status("stopped");
    return Result::fail("stopped before the gripper got there");
  }

  // --- the driver's state, as BARC's --------------------------------------
  // The driver's joint states: note when it was heard and show the opening [mm].
  void on_joints(const sensor_msgs::msg::JointState & msg)
  {
    for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
      if (msg.name[i] != joint_) {
        continue;
      }
      const double now_mm = 2000.0 * msg.position[i];
      bool moved = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        heard_ = std::chrono::steady_clock::now();
        moved = !opening_ || std::abs(now_mm - *opening_) >= kLiveStepMm;
        if (moved) {
          opening_ = now_mm;
        }
      }
      if (moved) {
        set_value("opening", round1(now_mm), "mm");       // BARC: live, in the Tool tab
      }
    }
  }

  // Every 0.5 s: ready only while the driver's server is up and its joint states come.
  void watch_driver()
  {
    bool heard = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      heard = heard_ && std::chrono::steady_clock::now() - *heard_ < kDriverSilence;
    }
    const bool up = driver_->action_server_is_ready() && heard;
    if (!up_ || *up_ != up) {
      up_ = up;
      set_status(up ? "idle" : "waiting for the driver (" + action_name_ + ")");
      set_ready(up);                                      // BARC: actions only with the driver
    }
  }

  std::string action_name_;     // the driver's action server
  std::string joint_;           // the finger joint
  double max_opening_{80.0};    // [mm] the full opening
  double max_effort_{20.0};     // the driver's effort unit
  std::optional<double> opening_;   // [mm] what the driver reads, once heard
  std::optional<std::chrono::steady_clock::time_point> heard_;   // its last joint_states
  std::optional<bool> up_;      // whether the driver was up at the last look, once looked
  std::mutex mutex_;            // guards opening_, heard_ and running_
  DriverGoal::SharedPtr running_;   // the driver's goal now, to cancel on the stop

  rclcpp::CallbackGroup::SharedPtr driver_group_;
  rclcpp_action::Client<Gripper>::SharedPtr driver_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::TimerBase::SharedPtr watch_;
};

// Entry point: build the node and spin it until shutdown.
int main(int argc, char ** argv)
{
  return barc_tool_sdk::run<GripperAdapter>(argc, argv);  // BARC: spins it properly
}
