#!/usr/bin/python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A screwdriver that stops at a torque: a BARC external tool written from scratch.

The template of a driver from scratch (config/tools/README.md, "External
tools"; docs/en/packages/barc_tool_sdk.md). The lines marked BARC are the link
with BARC, the same in every tool; the rest is this tool's own.

WHY IT EXISTS
  To show a third party the least a tool's node needs: subclass BarcTool,
  register one method per action of the tool's sheet, and say what to do on
  the E-stop. The C++ twin is src/screwdriver.cpp.

WHAT IT SERVES (through BarcTool, the SDK does the ROS side)
  ~/execute  the actions "screw" and "unscrew" of sheets/example_screwdriver.yaml.
             "screw" turns until the torque reaches the goal's value [N·m]
             (DEFAULT_TORQUE when the action has none); "unscrew" turns back
             until no turns are left. Both give feedback and end with the
             values they read.

WHAT IT PUBLISHES (through BarcTool)
  ~/state  latched: ready, status text, the live values "torque" [N·m] and
           "turns", and the fault if there is one.

WHAT IT READS (through BarcTool)
  /system_state  the stop: a running goal sees goal.wait() return False and
                 on_estop() is called.

PARAMETERS
  simulated  (bool, set by BARC in the simulator) must be true: the motor and
             the torque sensor are simulated; without it the node sets a
             fault and never becomes ready. Driving a real screwdriver would
             replace _motor_step() with talking to it.
  tool       (string, from the SDK) the sheet's name.

WHAT IT DOES NOT DO
  It does not move the arm, and it has no real hardware.

    ros2 run barc_tool_examples screwdriver_py --ros-args -p simulated:=true
"""

from barc_tool_sdk import BarcTool, ToolError, run      # BARC: the link

SEAT_TURNS = 5.0       # turns before the screw's head seats
SPEED = 4.0            # [turns/s] of the simulated motor
TORQUE_RATE = 2.0      # [N·m/s] once seated
STEP = 0.05            # [s] one simulated motor step, and how long goal.wait() waits
DEFAULT_TORQUE = 1.0   # [N·m] when the action comes without a value


class Screwdriver(BarcTool):
    """The tool's node: a simulated screwdriver with two actions, screw and unscrew."""

    def __init__(self):
        super().__init__("screwdriver")                 # BARC: the sheet's driver.node
        self.turns = 0.0
        self.torque = 0.0
        if not self.simulated:
            # A real one would open its port here, and say what failed if it could not.
            self.set_fault("this example has no real hardware: run it with simulated:=true")
            return
        self._show()
        self.set_status("idle")
        self.set_ready(True)                            # BARC: actions may come now

    @BarcTool.action("screw")                           # BARC: one method per sheet action
    def screw(self, goal):
        """Turn until the torque reaches goal.value [N·m]; give feedback while doing it."""
        target = goal.value if goal.has_value else DEFAULT_TORQUE
        self.turns = 0.0
        self.torque = 0.0
        self.set_status("screwing")
        while self.torque < target:
            if not goal.wait(STEP):                     # BARC: stop, E-stop, timeout, cancel
                self.set_status("stopped")
                raise ToolError(f"stopped at {self.torque:.2f} N·m, {self.turns:.1f} turns")
            self._motor_step(+1)
            seated = min(self.turns / SEAT_TURNS, 1.0)
            goal.feedback(0.8 * seated + 0.2 * min(self.torque / target, 1.0),
                          "seating" if seated < 1.0 else "tightening")
        self.set_status("idle")
        return {"torque": (round(self.torque, 3), "N·m"), "turns": round(self.turns, 2)}

    @BarcTool.action("unscrew")
    def unscrew(self, goal):
        """Turn back until no turns are left; give feedback while doing it."""
        self.torque = 0.0
        self.set_status("unscrewing")
        start = self.turns
        while self.turns > 0.0:
            if not goal.wait(STEP):
                self.set_status("stopped")
                raise ToolError(f"stopped with {self.turns:.1f} turns still in")
            self._motor_step(-1)
            goal.feedback(1.0 - self.turns / start if start else 1.0, "unscrewing")
        self.set_status("idle")
        return {"turns": round(start, 2)}

    def on_estop(self):                                 # BARC: mandatory
        """Called by the SDK when the stop latches: make the hardware safe at once."""
        # A real one would cut its motor here, at once. The simulated motor
        # only turns inside the actions, and they see goal.wait() return False.
        self.set_status("stopped by the E-stop")

    # --- the simulated hardware -------------------------------------------
    def _motor_step(self, direction):
        """One STEP of the simulated motor: +1 screws in, -1 out. Torque only builds once seated."""
        if direction > 0 and self.turns >= SEAT_TURNS:
            self.torque += TORQUE_RATE * STEP
        else:
            self.turns = max(0.0, self.turns + direction * SPEED * STEP)
        self._show()

    def _show(self):
        """Publish the live values: torque [N·m] and turns."""
        self.set_value("torque", round(self.torque, 3), "N·m")   # BARC: live, in the Tool tab
        self.set_value("turns", round(self.turns, 2))


def main():
    """Entry point: build the node and spin it until shutdown."""
    run(Screwdriver)                                    # BARC: spins it properly


if __name__ == "__main__":
    main()
