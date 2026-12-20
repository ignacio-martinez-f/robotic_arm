// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A screwdriver that stops at a torque: a BARC external tool written from scratch (C++).
//
// The same tool as scripts/screwdriver.py, line for line. The lines marked
// BARC are the link with BARC, the same in every tool; the rest is this
// tool's own. No real hardware: it only runs with simulated:=true.
//
//   ros2 run barc_tool_examples screwdriver_cpp --ros-args -p simulated:=true

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <barc_tool_sdk/barc_tool.hpp>                   // BARC: the link

namespace
{
constexpr double kSeatTurns = 5.0;       // turns before the screw's head seats
constexpr double kSpeed = 4.0;           // [turns/s]
constexpr double kTorqueRate = 2.0;      // [N·m/s] once seated
constexpr double kStep = 0.05;           // [s]
constexpr double kDefaultTorque = 1.0;   // [N·m] when the action comes without a value

double round_to(double v, int digits)
{
  const double k = std::pow(10.0, digits);
  return std::round(v * k) / k;
}

std::string fixed(double v, int digits)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.*f", digits, v);
  return buf;
}
}  // namespace

class Screwdriver : public barc_tool_sdk::BarcTool
{
public:
  using Goal = barc_tool_sdk::Goal;
  using Result = barc_tool_sdk::Result;

  Screwdriver()
  : BarcTool("screwdriver")                               // BARC: the sheet's driver.node
  {
    register_action("screw", [this](Goal & g) {return screw(g);});        // BARC: one per
    register_action("unscrew", [this](Goal & g) {return unscrew(g);});    // sheet action
    if (!simulated()) {
      // A real one would open its port here, and say what failed if it could not.
      set_fault("this example has no real hardware: run it with simulated:=true");
      return;
    }
    show();
    set_status("idle");
    set_ready(true);                                      // BARC: actions may come now
  }

  void on_estop() override                                // BARC: mandatory
  {
    // A real one would cut its motor here, at once. The simulated motor only
    // turns inside the actions, and they see goal.wait() return false.
    set_status("stopped by the E-stop");
  }

private:
  Result screw(Goal & goal)
  {
    const double target = goal.has_value ? goal.value : kDefaultTorque;
    turns_ = 0.0;
    torque_ = 0.0;
    set_status("screwing");
    while (torque_ < target) {
      if (!goal.wait(kStep)) {                            // BARC: stop, E-stop, timeout, cancel
        set_status("stopped");
        return Result::fail(
          "stopped at " + fixed(torque_, 2) + " N·m, " + fixed(turns_, 1) + " turns");
      }
      motor_step(+1);
      const double seated = std::min(turns_ / kSeatTurns, 1.0);
      goal.feedback(
        0.8 * seated + 0.2 * std::min(torque_ / target, 1.0),
        seated < 1.0 ? "seating" : "tightening");
    }
    set_status("idle");
    return Result::ok({{"torque", round_to(torque_, 3), "N·m"}, {"turns", round_to(turns_, 2)}});
  }

  Result unscrew(Goal & goal)
  {
    torque_ = 0.0;
    set_status("unscrewing");
    const double start = turns_;
    while (turns_ > 0.0) {
      if (!goal.wait(kStep)) {
        set_status("stopped");
        return Result::fail("stopped with " + fixed(turns_, 1) + " turns still in");
      }
      motor_step(-1);
      goal.feedback(start > 0.0 ? 1.0 - turns_ / start : 1.0, "unscrewing");
    }
    set_status("idle");
    return Result::ok({{"turns", round_to(start, 2)}});
  }

  // --- the simulated hardware -------------------------------------------
  void motor_step(int direction)
  {
    if (direction > 0 && turns_ >= kSeatTurns) {
      torque_ += kTorqueRate * kStep;
    } else {
      turns_ = std::max(0.0, turns_ + direction * kSpeed * kStep);
    }
    show();
  }

  void show()
  {
    set_value("torque", round_to(torque_, 3), "N·m");    // BARC: live, in the Tool tab
    set_value("turns", round_to(turns_, 2));
  }

  double turns_{0.0};
  double torque_{0.0};
};

int main(int argc, char ** argv)
{
  return barc_tool_sdk::run<Screwdriver>(argc, argv);    // BARC: spins it properly
}
