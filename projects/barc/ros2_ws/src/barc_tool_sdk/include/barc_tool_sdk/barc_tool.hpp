// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// BARC's side of an external tool's node, written once (C++).
//
// The same as the Python barc_tool_sdk, with the same names. The programmer
// derives from BarcTool and writes only the tool:
//
//   #include <barc_tool_sdk/barc_tool.hpp>
//
//   class Screwdriver : public barc_tool_sdk::BarcTool
//   {
//   public:
//     Screwdriver() : BarcTool("screwdriver")           // the sheet's driver.node
//     {
//       // ...connect to the hardware...
//       register_action("screw", [this](Goal & goal) { return screw(goal); });
//       set_ready(true);
//     }
//     void on_estop() override { /* make the hardware safe now */ }   // mandatory
//   private:
//     Result screw(Goal & goal)
//     {
//       // ...goal.value, goal.stopped(), goal.feedback(...)...
//       return Result::ok({{"torque", 1.2, "N·m"}});
//     }
//   };
//
//   int main(int argc, char ** argv) { return barc_tool_sdk::run<Screwdriver>(argc, argv); }
//
// What it does for the node: the action server ~/execute (ToolAction), each
// goal in a thread of its own; the latched state ~/state (ExternalToolState)
// every 0.5 s and at every change; the stop from /system_state (goal.stopped()
// and on_estop()); the parameters `simulated` and `tool`. Everything else in the
// node is free. The one rule: it never moves the arm.
//
// Each declaration here is implemented in src/barc_tool.cpp, except run<>(),
// which is a template and lives in this header. The guide, with the same
// names in Python and C++: docs/en/packages/barc_tool_sdk.md.

#ifndef BARC_TOOL_SDK__BARC_TOOL_HPP_
#define BARC_TOOL_SDK__BARC_TOOL_HPP_

#include <atomic>
#include <cstdio>
#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <barc_interfaces/action/tool_action.hpp>
#include <barc_interfaces/msg/external_tool_state.hpp>
#include <barc_interfaces/msg/system_state.hpp>

namespace barc_tool_sdk
{

// The action BARC sends to a tool, and the handle of one goal on the server side.
using ToolAction = barc_interfaces::action::ToolAction;
using GoalHandle = rclcpp_action::ServerGoalHandle<ToolAction>;

// One named value: a reading, or a result of an action.
//   {"torque", 1.2, "N·m"}   {"found", true}   {"part", "M4 screw"}
struct Value
{
  // A number with its unit.
  Value(std::string name, double value, std::string unit = "");
  // An int and a bool spelled out: a literal 0 would otherwise be as good a
  // null `const char *` as a double, and {"count", 0} would not compile.
  Value(std::string name, int value, std::string unit = "");
  // A bool, stored as value 1.0 / 0.0.
  Value(std::string name, bool value);
  // A string: a value that is not a number.
  Value(std::string name, std::string text);
  Value(std::string name, const char * text);

  std::string name;
  double value{0.0};   // the number; 0 for a text value
  std::string unit;    // its unit, "" for none
  std::string text;    // the string, when the value is not a number
};

// What an action ends with.
struct Result
{
  // The action worked: its results, and an optional note.
  static Result ok(std::vector<Value> values = {}, std::string message = "");
  // The action could not be done; `message` is for the operator, in English.
  static Result fail(std::string message);

  bool success{true};
  std::string message;       // why it failed (or a note); "" when there is none
  std::vector<Value> values; // the results, named as the sheet's `results`
};

// Declared here so that Goal can name it as its friend.
class BarcTool;

// One action asked by BARC, as the tool's method sees it.
class Goal
{
public:
  std::string action;      // the sheet's action name
  bool has_value{false};   // whether value was given
  double value{0.0};       // in the sheet's unit, already range-checked
  double timeout{0.0};     // [s] when BARC will cancel it; 0: no limit

  // Whether the action must end now: cancelled, the stop, or shutting down.
  bool stopped() const;
  // How far it is: progress 0..1 (negative: cannot tell).
  void feedback(double progress, const std::string & status = "") const;
  // Sleep, waking up as soon as it is stopped: true when the time passed.
  bool wait(double seconds) const;

private:
  friend class BarcTool;
  // Only BarcTool makes goals: one per accepted request, from its handle.
  Goal(const BarcTool & tool, std::shared_ptr<GoalHandle> handle);

  const BarcTool & tool_;                 // asked for the stop and for shutdown
  std::shared_ptr<GoalHandle> handle_;    // the ROS goal: cancel flag, feedback
};

// The base of an external tool's node. Derive from it; see the header text.
class BarcTool : public rclcpp::Node
{
public:
  // What a sheet action runs: gets the goal, returns its Result.
  using Handler = std::function<Result(Goal &)>;

  // Declares the parameters `simulated` and `tool` and creates ~/state,
  // ~/execute and the /system_state subscription.
  explicit BarcTool(
    const std::string & node_name,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  // Waits for the thread of the last action to end.
  ~BarcTool() override;

  // The parameter `simulated`: BARC sets it in the simulator.
  bool simulated() const {return simulated_;}
  // The parameter `tool`: the name of the sheet.
  const std::string & tool_name() const {return tool_name_;}
  // Whether BARC's stop is latched now.
  bool estop() const {return estop_.load();}
  // Whether ROS is still up for this node (false while shutting down).
  bool running() const {return context_->is_valid();}

  // Make the hardware safe, NOW: BARC's stop latched. Mandatory.
  virtual void on_estop() = 0;
  // The node is closing (BARC removed the tool, or Ctrl+C). Optional.
  virtual void on_shutdown() {}

protected:
  // One handler per sheet action; it returns Result::ok(...) or Result::fail(...).
  void register_action(const std::string & name, Handler handler);

  // Whether the tool can take an action now (hardware found, homed...).
  void set_ready(bool ready = true);
  // A short line for the operator: "homing", "idle"...
  void set_status(const std::string & status);
  // A live reading for the Tool tab: a number (with its unit), a bool or a string.
  void set_value(const std::string & name, double value, const std::string & unit = "");
  void set_value(const std::string & name, int value, const std::string & unit = "");
  void set_value(const std::string & name, bool value);
  void set_value(const std::string & name, const std::string & text);
  void set_value(const std::string & name, const char * text);
  // Stop showing a live reading.
  void clear_value(const std::string & name);
  // Why the tool cannot work; while set, actions are refused with it.
  void set_fault(const std::string & fault);  // "" when fine again

private:
  // Action server: accepts every goal, so that a refusal can carry its reason.
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const ToolAction::Goal>);
  // Action server: accepts every cancel request.
  rclcpp_action::CancelResponse handle_cancel(std::shared_ptr<GoalHandle>);
  // Action server: aborts the goal with the refusal's reason, or starts its thread.
  void handle_accepted(std::shared_ptr<GoalHandle> handle);
  // Body of the action's thread: runs the handler and ends the goal.
  void execute(std::shared_ptr<GoalHandle> handle);
  // Why `action` cannot start now, or "" if it can. The caller holds mutex_.
  std::string refusal(const std::string & action) const;
  // /system_state callback: follows the stop, calls on_estop() when it latches.
  void on_system_state(const barc_interfaces::msg::SystemState & msg);
  // Publishes ~/state from what the tool set; at every change and by timer.
  void publish_state();

  rclcpp::Context::SharedPtr context_;   // this node's ROS context, for running()
  bool simulated_{false};                // the parameter `simulated`
  std::string tool_name_;                // the parameter `tool`

  mutable std::mutex mutex_;             // guards the fields below up to worker_
  std::map<std::string, Handler> handlers_;   // action name -> handler, sorted
  bool ready_{false};                    // set_ready
  bool busy_{false};                     // an action is running
  std::atomic<bool> estop_{false};       // the stop is latched; read by any thread
  std::string status_;                   // set_status
  std::string fault_;                    // set_fault
  std::vector<std::string> value_order_; // live readings, in the order first set
  std::map<std::string, Value> values_;  // live readings by name
  std::thread worker_;                   // runs the current (or last) action

  rclcpp::CallbackGroup::SharedPtr group_;   // reentrant: the callbacks run in parallel
  rclcpp::Publisher<barc_interfaces::msg::ExternalToolState>::SharedPtr state_pub_;
  rclcpp_action::Server<ToolAction>::SharedPtr server_;
  rclcpp::Subscription<barc_interfaces::msg::SystemState>::SharedPtr system_sub_;
  rclcpp::TimerBase::SharedPtr state_timer_;   // publishes the state every kStatePeriod
};

// Bring the node up and spin it until it is closed: the whole of main().
template<class ToolT>
int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  {
    std::shared_ptr<ToolT> node;
    try {
      node = std::make_shared<ToolT>();
    } catch (const std::exception & e) {
      std::fprintf(stderr, "the tool's node could not start: %s\n", e.what());
      rc = 1;
    }
    if (node) {
      rclcpp::executors::MultiThreadedExecutor executor;
      executor.add_node(node);
      executor.spin();
      node->on_shutdown();
    }
  }
  rclcpp::shutdown();
  return rc;
}

}  // namespace barc_tool_sdk

#endif  // BARC_TOOL_SDK__BARC_TOOL_HPP_
