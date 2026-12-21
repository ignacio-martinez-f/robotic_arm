// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// BARC's side of an external tool's node (C++): the implementation of what
// barc_tool.hpp declares. See that header for what it reads, publishes and
// serves; it does not move the arm.

#include "barc_tool_sdk/barc_tool.hpp"

#include <algorithm>
#include <chrono>

namespace barc_tool_sdk
{

namespace
{

// What BARC's latched topics use: the last message waits for whoever joins late.
rclcpp::QoS latched()
{
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
}

// [s] the state again even when nothing changed: BARC takes more than 1 s of
// silence as the node being gone.
constexpr auto kStatePeriod = std::chrono::milliseconds(500);

// [s] how often Goal::wait() looks at whether the goal was stopped.
constexpr double kWaitStep = 0.02;

// A Value as the NamedValue message of the state and of an action's result.
barc_interfaces::msg::NamedValue to_msg(const Value & v)
{
  barc_interfaces::msg::NamedValue msg;
  msg.name = v.name;
  msg.value = v.value;
  msg.unit = v.unit;
  msg.text = v.text;
  return msg;
}

}  // namespace

// ----------------------------------------------------------------------
// Value, Result
// ----------------------------------------------------------------------
Value::Value(std::string name_, double value_, std::string unit_)
: name(std::move(name_)), value(value_), unit(std::move(unit_)) {}

Value::Value(std::string name_, int value_, std::string unit_)
: name(std::move(name_)), value(static_cast<double>(value_)), unit(std::move(unit_)) {}

Value::Value(std::string name_, bool value_)
: name(std::move(name_)), value(value_ ? 1.0 : 0.0) {}

Value::Value(std::string name_, std::string text_)
: name(std::move(name_)), text(std::move(text_)) {}

Value::Value(std::string name_, const char * text_)
: name(std::move(name_)), text(text_ ? text_ : "") {}

Result Result::ok(std::vector<Value> values, std::string message)
{
  Result r;
  r.success = true;
  r.values = std::move(values);
  r.message = std::move(message);
  return r;
}

Result Result::fail(std::string message)
{
  Result r;
  r.success = false;
  r.message = std::move(message);
  return r;
}

// ----------------------------------------------------------------------
// Goal
// ----------------------------------------------------------------------
Goal::Goal(const BarcTool & tool, std::shared_ptr<GoalHandle> handle)
: tool_(tool), handle_(std::move(handle))
{
  const auto request = handle_->get_goal();
  action = request->action;
  has_value = request->has_value;
  value = request->has_value ? request->value : 0.0;
  timeout = request->timeout;
}

bool Goal::stopped() const
{
  return handle_->is_canceling() || tool_.estop() ||
         !tool_.running();
}

void Goal::feedback(double progress, const std::string & status) const
{
  auto msg = std::make_shared<ToolAction::Feedback>();
  msg->progress = static_cast<float>(progress);
  msg->status = status;
  handle_->publish_feedback(msg);
}

// Polls stopped() every kWaitStep until `seconds` have passed.
bool Goal::wait(double seconds) const
{
  using clock = std::chrono::steady_clock;
  const auto end = clock::now() + std::chrono::duration<double>(seconds);
  while (true) {
    if (stopped()) {
      return false;
    }
    const double left = std::chrono::duration<double>(end - clock::now()).count();
    if (left <= 0.0) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::duration<double>(std::min(kWaitStep, left)));
  }
}

// ----------------------------------------------------------------------
// BarcTool
// ----------------------------------------------------------------------
// One reentrant callback group holds the action server, the /system_state
// subscription and the state timer, so that they can run in parallel.
BarcTool::BarcTool(const std::string & node_name, const rclcpp::NodeOptions & options)
: rclcpp::Node(node_name, options)
{
  context_ = get_node_base_interface()->get_context();
  simulated_ = declare_parameter<bool>("simulated", false);
  tool_name_ = declare_parameter<std::string>("tool", "");

  group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  state_pub_ = create_publisher<barc_interfaces::msg::ExternalToolState>("~/state", latched());

  using std::placeholders::_1;
  using std::placeholders::_2;
  server_ = rclcpp_action::create_server<ToolAction>(
    this, "~/execute",
    std::bind(&BarcTool::handle_goal, this, _1, _2),
    std::bind(&BarcTool::handle_cancel, this, _1),
    std::bind(&BarcTool::handle_accepted, this, _1),
    rcl_action_server_get_default_options(), group_);

  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = group_;
  system_sub_ = create_subscription<barc_interfaces::msg::SystemState>(
    "/system_state", latched(),
    [this](const barc_interfaces::msg::SystemState & msg) {on_system_state(msg);},
    sub_options);
  state_timer_ = create_wall_timer(kStatePeriod, [this]() {publish_state();}, group_);
}

BarcTool::~BarcTool()
{
  if (worker_.joinable()) {
    worker_.join();
  }
}

void BarcTool::register_action(const std::string & name, Handler handler)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    handlers_[name] = std::move(handler);
  }
  publish_state();
}

void BarcTool::set_ready(bool ready)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ready_ = ready;
  }
  publish_state();
}

void BarcTool::set_status(const std::string & status)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status_ = status;
  }
  publish_state();
}

// The numeric and the string set_value keep the order in which names were first set.
void BarcTool::set_value(const std::string & name, double value, const std::string & unit)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (values_.find(name) == values_.end()) {
      value_order_.push_back(name);
    }
    values_.insert_or_assign(name, Value(name, value, unit));
  }
  publish_state();
}

void BarcTool::set_value(const std::string & name, int value, const std::string & unit)
{
  set_value(name, static_cast<double>(value), unit);
}

void BarcTool::set_value(const std::string & name, bool value)
{
  set_value(name, value ? 1.0 : 0.0);
}

void BarcTool::set_value(const std::string & name, const std::string & text)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (values_.find(name) == values_.end()) {
      value_order_.push_back(name);
    }
    values_.insert_or_assign(name, Value(name, text));
  }
  publish_state();
}

void BarcTool::set_value(const std::string & name, const char * text)
{
  set_value(name, std::string(text ? text : ""));
}

void BarcTool::clear_value(const std::string & name)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    values_.erase(name);
    value_order_.erase(
      std::remove(value_order_.begin(), value_order_.end(), name), value_order_.end());
  }
  publish_state();
}

void BarcTool::set_fault(const std::string & fault)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    fault_ = fault;
  }
  publish_state();
}

// Copies the tool's state under the lock and publishes it after releasing it.
void BarcTool::publish_state()
{
  barc_interfaces::msg::ExternalToolState msg;
  msg.header.stamp = now();
  msg.tool = tool_name_;
  msg.simulated = simulated_;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & entry : handlers_) {
      msg.actions.push_back(entry.first);   // std::map: already sorted
    }
    msg.ready = ready_ && fault_.empty();
    msg.busy = busy_;
    msg.status = status_;
    msg.fault = fault_;
    for (const auto & name : value_order_) {
      msg.values.push_back(to_msg(values_.at(name)));
    }
  }
  state_pub_->publish(msg);
}

// The checks in the order the Python SDK makes them: unknown action, stop,
// fault, not ready, busy.
std::string BarcTool::refusal(const std::string & action) const
{
  if (handlers_.find(action) == handlers_.end()) {
    std::string known;
    for (const auto & entry : handlers_) {
      known += (known.empty() ? "" : ", ") + entry.first;
    }
    return "'" + action + "' is not an action of this tool: " + known;
  }
  if (estop_.load()) {
    return "the stop is latched";
  }
  if (!fault_.empty()) {
    return "the tool has a fault: " + fault_;
  }
  if (!ready_) {
    return "the tool is not ready";
  }
  if (busy_) {
    return "another action is running";
  }
  return "";
}

rclcpp_action::GoalResponse BarcTool::handle_goal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const ToolAction::Goal>)
{
  // Every goal is accepted, so that a refusal can say why: a rejected goal
  // reaches the client with no message at all.
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse BarcTool::handle_cancel(std::shared_ptr<GoalHandle>)
{
  return rclcpp_action::CancelResponse::ACCEPT;
}

// Refusal and busy_ are decided under one lock, so two goals cannot both start.
void BarcTool::handle_accepted(std::shared_ptr<GoalHandle> handle)
{
  std::string why;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    why = refusal(handle->get_goal()->action);
    if (why.empty()) {
      busy_ = true;
    }
  }
  if (!why.empty()) {
    auto result = std::make_shared<ToolAction::Result>();
    result->success = false;
    result->message = why;
    handle->abort(result);
    return;
  }
  // One action at a time: the thread of the one before has ended (busy_ was
  // false), so joining it does not wait.
  if (worker_.joinable()) {
    worker_.join();
  }
  worker_ = std::thread([this, handle]() {execute(handle);});
}

// Runs in worker_. An exception from the handler becomes a failed Result; the
// goal ends cancelled, succeeded or aborted.
void BarcTool::execute(std::shared_ptr<GoalHandle> handle)
{
  publish_state();
  Goal goal(*this, handle);
  Handler handler;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    handler = handlers_.at(goal.action);
  }
  Result outcome;
  try {
    outcome = handler(goal);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "'%s' threw: %s", goal.action.c_str(), e.what());
    outcome = Result::fail("'" + goal.action + "' failed: " + e.what());
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    busy_ = false;
  }
  publish_state();

  auto result = std::make_shared<ToolAction::Result>();
  result->success = outcome.success;
  result->message = outcome.message;
  for (const auto & v : outcome.values) {
    result->values.push_back(to_msg(v));
  }
  if (handle->is_canceling()) {
    result->success = false;
    if (result->message.empty()) {
      result->message = "cancelled";
    }
    handle->canceled(result);
  } else if (result->success) {
    handle->succeed(result);
  } else {
    handle->abort(result);
  }
}

// on_estop() is called only on the rising edge of the latch, not at each message.
void BarcTool::on_system_state(const barc_interfaces::msg::SystemState & msg)
{
  const bool latched_now = msg.estop_latched;
  const bool rising = latched_now && !estop_.load();
  estop_.store(latched_now);
  if (rising) {
    try {
      on_estop();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "on_estop threw: %s", e.what());
    }
  }
  publish_state();
}

}  // namespace barc_tool_sdk
