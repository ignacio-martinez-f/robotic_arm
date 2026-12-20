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

using ToolAction = barc_interfaces::action::ToolAction;
using GoalHandle = rclcpp_action::ServerGoalHandle<ToolAction>;

// One named value: a reading, or a result of an action.
//   {"torque", 1.2, "N·m"}   {"found", true}   {"part", "M4 screw"}
struct Value
{
  Value(std::string name, double value, std::string unit = "");
  // An int and a bool spelled out: a literal 0 would otherwise be as good a
  // null `const char *` as a double, and {"count", 0} would not compile.
  Value(std::string name, int value, std::string unit = "");
  Value(std::string name, bool value);
  Value(std::string name, std::string text);
  Value(std::string name, const char * text);

  std::string name;
  double value{0.0};
  std::string unit;
  std::string text;
};

// What an action ends with.
struct Result
{
  static Result ok(std::vector<Value> values = {}, std::string message = "");
  static Result fail(std::string message);  // for the operator, in English

  bool success{true};
  std::string message;
  std::vector<Value> values;
};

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
  Goal(const BarcTool & tool, std::shared_ptr<GoalHandle> handle);

  const BarcTool & tool_;
  std::shared_ptr<GoalHandle> handle_;
};

class BarcTool : public rclcpp::Node
{
public:
  using Handler = std::function<Result(Goal &)>;

  explicit BarcTool(
    const std::string & node_name,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~BarcTool() override;

  bool simulated() const {return simulated_;}
  const std::string & tool_name() const {return tool_name_;}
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

  void set_ready(bool ready = true);
  void set_status(const std::string & status);
  void set_value(const std::string & name, double value, const std::string & unit = "");
  void set_value(const std::string & name, int value, const std::string & unit = "");
  void set_value(const std::string & name, bool value);
  void set_value(const std::string & name, const std::string & text);
  void set_value(const std::string & name, const char * text);
  void clear_value(const std::string & name);
  void set_fault(const std::string & fault);  // "" when fine again

private:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const ToolAction::Goal>);
  rclcpp_action::CancelResponse handle_cancel(std::shared_ptr<GoalHandle>);
  void handle_accepted(std::shared_ptr<GoalHandle> handle);
  void execute(std::shared_ptr<GoalHandle> handle);
  std::string refusal(const std::string & action) const;
  void on_system_state(const barc_interfaces::msg::SystemState & msg);
  void publish_state();

  rclcpp::Context::SharedPtr context_;
  bool simulated_{false};
  std::string tool_name_;

  mutable std::mutex mutex_;
  std::map<std::string, Handler> handlers_;
  bool ready_{false};
  bool busy_{false};
  std::atomic<bool> estop_{false};
  std::string status_;
  std::string fault_;
  std::vector<std::string> value_order_;
  std::map<std::string, Value> values_;
  std::thread worker_;

  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Publisher<barc_interfaces::msg::ExternalToolState>::SharedPtr state_pub_;
  rclcpp_action::Server<ToolAction>::SharedPtr server_;
  rclcpp::Subscription<barc_interfaces::msg::SystemState>::SharedPtr system_sub_;
  rclcpp::TimerBase::SharedPtr state_timer_;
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
