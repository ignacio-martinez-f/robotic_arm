# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""check: an external tool, started as BARC starts it, held to the contract and its sheet.

    ros2 run barc_tool_sdk check SHEET [--real] [--action NAME[=VALUE]]...
                                       [--no-start] [--domain N] [--logs DIR]

SHEET is a file, or a name in BARC's tool library. In order, it:

  1. reads the sheet: the driver block and the actions;
  2. starts the `start` entries in order, each when the one before is
     ready, as BARC does when the tool is fitted (--no-start: the tool is
     already running, started by hand);
  3. reads <node>/state: that it comes, comes again within 1 s, says the
     sheet's name, ends ready within ready_timeout, and has no fault;
  4. compares the node's actions with the sheet's;
  5. sends an action that does not exist: it must be refused with a reason;
  6. runs the actions: in the simulator (the default) each of the sheet's,
     in its order, with its default value (or the middle of its range); with
     --real only those named with --action. Each must end within its
     timeout, with the sheet's results and their units;
  7. latches the stop on /system_state (its own, in its own domain): a
     running action must end within 1 s, a new one must be refused while it
     is latched, and work again once released; then cancels one;
  8. stops the entries in reverse with SIGINT, as BARC does when the tool
     is removed: each must end within 10 s, with nothing left behind.

It runs in a ROS domain of its own (unless --no-start, which uses the
current one), so its stop never reaches a BARC that is running. Each line
says ✓ (as it must), ! (works, but look at it) or ✗ (BARC would not work
with it); it exits 1 when there is any ✗ and 2 when the sheet is not found.

WHAT IT USES
  <node>/state     subscribed (latched), to read the tool's state.
  <node>/execute   the ToolAction server, to send the sheet's actions.
  /system_state    published (latched), to latch and release the stop, in its
                   own domain only.

WHAT IT DOES NOT DO
  It does not move the arm and does not need BARC running. It plays only the
  contract's side of BARC (class Tool); the tool's own code is not inspected.
"""

import argparse
import fcntl
import os
import sys
import tempfile
import threading
import time

import yaml

from barc_tool_sdk import processes
from barc_tool_sdk import sheet as sheet_mod

ACTION_GRACE = 2.0     # [s] beyond an action's timeout before it counts as hung
STOP_LIMIT = 1.0       # [s] for a running action to end once the stop latches
# [s] longest silence of <node>/state that is accepted: BARC takes more than
# 1 s without a state as the node being gone.
STATE_PERIOD_MAX = 1.0
# Name of an action no sheet has, sent to see that the tool refuses it.
UNKNOWN_ACTION = "__barc_check_no_such_action__"
# ROS domains a check may pick: 120 to 199. ROS 2 allows 0 to 232; these stay
# clear of the low domains people use by hand and of the top ones. Domains from
# 102 up may have DDS ports in the Linux ephemeral range, so a port can clash
# with another program; a check that fails to start for that is run again.
DOMAIN_FIRST = 120
DOMAIN_COUNT = 80


class DomainLock:
    """A ROS domain held for one check: nobody else on this machine gets it until release.

    The hold is an exclusive flock on a file named for the domain in `lock_dir`;
    the system drops it when the process ends, even if it is killed.
    """

    def __init__(self, domain, handle):
        self.domain = domain
        self._handle = handle

    def release(self):
        if self._handle is not None:
            self._handle.close()
            self._handle = None


def pick_domain(lock_dir=None):
    """Hold the first free domain from DOMAIN_FIRST on; a DomainLock.

    Two checks that run at once never share a domain, whatever their pids.
    Raises RuntimeError when all DOMAIN_COUNT are held.
    """
    lock_dir = lock_dir or tempfile.gettempdir()
    for domain in range(DOMAIN_FIRST, DOMAIN_FIRST + DOMAIN_COUNT):
        path = os.path.join(lock_dir, f"barc_check_domain_{domain}.lock")
        try:
            # Read-only is enough for flock, so a lock file another user
            # created is still usable.
            handle = os.fdopen(os.open(path, os.O_RDONLY | os.O_CREAT, 0o666))
        except OSError:
            continue
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            handle.close()
            continue
        return DomainLock(domain, handle)
    raise RuntimeError(f"no free ROS domain from {DOMAIN_FIRST} to "
                       f"{DOMAIN_FIRST + DOMAIN_COUNT - 1}: too many checks running")


class Report:
    """The lines check prints and the count of ✗ (failures) and ! (warnings)."""

    def __init__(self, out):
        self.out = out
        self.failures = 0
        self.warnings = 0

    def ok(self, text):
        self._line("✓", text)

    def warn(self, text):
        self.warnings += 1
        self._line("!", text)

    def fail(self, text):
        self.failures += 1
        self._line("✗", text)

    def note(self, text):
        self._line(" ", text)

    def section(self, text):
        print(f"\n{text}", file=self.out, flush=True)

    def _line(self, mark, text):
        print(f"  {mark} {text}", file=self.out, flush=True)


def resolve_sheet(arg):
    """The sheet's path: `arg` if it is a file, else its name in the tool library.

    Raises FileNotFoundError when it is neither.
    """
    if os.path.isfile(arg):
        return arg
    from barc_tool_sdk.new_tool import library_dir
    path = os.path.join(library_dir(), arg if arg.endswith(".yaml") else arg + ".yaml")
    if os.path.isfile(path):
        return path
    raise FileNotFoundError(f"no sheet '{arg}': neither a file nor in {library_dir()}")


def default_value(spec):
    """The value to send for an action: its default, else the middle of its range.

    None when the action takes no argument; 0.0 when it has neither.
    """
    arg = spec.get("arg")
    if not arg:
        return None
    if "default" in arg:
        return float(arg["default"])
    if "range" in arg:
        lo, hi = arg["range"]
        return (lo + hi) / 2.0
    return 0.0


class Tool:
    """BARC's side, reduced to the contract: what check plays.

    Own ROS context in the given domain, spun in a thread. It collects
    <node>/state, sends goals to <node>/execute and publishes /system_state.
    """

    def __init__(self, node_name, domain):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from barc_interfaces.action import ToolAction
        from barc_interfaces.msg import ExternalToolState, SystemState
        from barc_tool_sdk.barc_tool import LATCHED

        self.ToolAction = ToolAction
        self.SystemState = SystemState
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node("barc_check", context=self.context)
        self.states = []
        self.node.create_subscription(ExternalToolState, f"{node_name}/state",
                                      self._on_state, LATCHED)
        self.system = self.node.create_publisher(SystemState, "/system_state", LATCHED)
        self.client = ActionClient(self.node, ToolAction, f"{node_name}/execute")
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self._spin = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin.start()

    def _on_state(self, msg):
        self.states.append((time.monotonic(), msg))

    @property
    def state(self):
        return self.states[-1][1] if self.states else None

    def wait_for(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return True
            time.sleep(0.05)
        return predicate()

    def latch_stop(self, latched):
        msg = self.SystemState()
        msg.mode = self.SystemState.MODE_ESTOP if latched else self.SystemState.MODE_IDLE
        msg.estop_latched = latched
        self.system.publish(msg)

    def send(self, action, value=None, timeout=0.0):
        goal = self.ToolAction.Goal()
        goal.action = action
        goal.has_value = value is not None
        goal.value = float(value or 0.0)
        goal.timeout = float(timeout)
        return Sent(self.client.send_goal_async(goal))

    def close(self):
        """In order: the spinning thread ends before what it spins is destroyed."""
        import rclpy
        self.executor.shutdown(timeout_sec=2.0)
        self._spin.join(timeout=2.0)
        self.client.destroy()
        self.node.destroy_node()
        rclpy.try_shutdown(context=self.context)


class Sent:
    """One goal sent to the tool: wait for it to be accepted, cancel it, get its result."""

    def __init__(self, future):
        self.future = future
        self._handle = None
        self._result = None

    def handle(self, timeout=5.0):
        if self._handle is None:
            end = time.monotonic() + timeout
            while not self.future.done():
                if time.monotonic() > end:
                    return None
                time.sleep(0.02)
            self._handle = self.future.result()
        return self._handle

    def cancel(self):
        h = self.handle()
        if h is not None:
            h.cancel_goal_async()

    def result(self, timeout):
        """(status, result), or None when it did not end within timeout."""
        h = self.handle()
        if h is None:
            return None
        if self._result is None:
            self._result = h.get_result_async()
        end = time.monotonic() + timeout
        while not self._result.done():
            if time.monotonic() > end:
                return None
            time.sleep(0.02)
        r = self._result.result()
        return r.status, r.result


def run_check(path, *, real=False, actions_asked=None, start=True, domain=None,
              logs=None, out=sys.stdout):
    """Run the eight steps of the header on the sheet at `path`; return the Report.

    real: simulated:=false, and only the actions in `actions_asked`
    ("NAME[=VALUE]") are run. start: False when the tool is already running.
    domain: ROS domain to start in (default: the first free one, see pick_domain).
    logs: directory for the started entries' output. out: where lines are written.
    """
    report = Report(out)
    from action_msgs.msg import GoalStatus

    # 1. The sheet ------------------------------------------------------------
    report.section(f"1. The sheet: {path}")
    with open(path, encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}
    tool = os.path.splitext(os.path.basename(path))[0]
    if not sheet_mod.is_external(data):
        report.fail("it is not an external tool's sheet (driver: {type: external})")
        return report
    errs = sheet_mod.errors(data)
    for e in errs:
        report.fail(e)
    if errs:
        return report
    for block in ("info", "mount"):
        if block not in data:
            report.warn(f"{block}: missing; BARC will not fit it without")
    specs, toggles = sheet_mod.actions(data)
    node_name = sheet_mod.node_name(data)
    report.ok(f"driver: node {node_name}, {len(sheet_mod.start_entries(data))} entries "
              f"to start; actions: {', '.join(specs)}"
              + (f"; toggles: {', '.join(toggles)}" if toggles else ""))

    # 2. Start ----------------------------------------------------------------
    simulated = not real
    lock = None
    if start:
        if domain is None:
            try:
                lock = pick_domain()
            except RuntimeError as e:
                report.fail(str(e))
                return report
            domain = lock.domain
        os.environ["ROS_DOMAIN_ID"] = str(domain)
    else:
        domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    try:
        tool_link = Tool(node_name, domain)
    except BaseException:
        if lock:
            lock.release()
        raise
    up = []
    try:
        report.section(f"2. Start (ROS domain {domain}, simulated: {str(simulated).lower()})")
        deadline = time.monotonic() + sheet_mod.ready_timeout(data)
        if start:
            entries = sheet_mod.start_entries(data)
            if not entries:
                report.note("no start entries: the node must already be running")
            log_dir = logs or tempfile.mkdtemp(prefix=f"barc_check_{tool}_")
            try:
                up = processes.start(entries, processes.Graph(tool_link.node),
                                     simulated=simulated, tool=tool, deadline=deadline,
                                     log_dir=log_dir, report=report.ok)
            except processes.StartError as e:
                report.fail(str(e))
                return report
            report.note(f"their output: {log_dir}")
        else:
            report.note("--no-start: the tool is already running")

        # 3. The state ----------------------------------------------------
        report.section(f"3. The state: {node_name}/state")
        if not tool_link.wait_for(lambda: tool_link.state is not None,
                                  max(deadline - time.monotonic(), 3.0)):
            report.fail(f"nothing on {node_name}/state: is the node named {node_name}, "
                        "and does it use barc_tool_sdk?")
            return report
        report.ok("it comes (latched)")
        n = len(tool_link.states)
        if tool_link.wait_for(lambda: len(tool_link.states) > n, STATE_PERIOD_MAX + 0.5):
            report.ok("it comes again within 1 s")
        else:
            report.fail("silent for more than 1 s: BARC takes that as the node gone")
        if not tool_link.wait_for(lambda: tool_link.state.ready,
                                  max(deadline - time.monotonic(), 0.5)):
            s = tool_link.state
            report.fail("not ready within ready_timeout"
                        + (f": fault '{s.fault}'" if s.fault else "")
                        + (f", status '{s.status}'" if s.status else ""))
            return report
        s = tool_link.state
        report.ok(f"ready; status '{s.status}'" if s.status else "ready")
        if s.tool != tool:
            report.warn(f"it says it is '{s.tool}', the sheet is '{tool}' "
                        "(BARC passes the parameter tool: does the node read it?)")
        if s.simulated != simulated:
            report.warn(f"simulated is {str(s.simulated).lower()}, it was started with "
                        f"{str(simulated).lower()}")
        if s.values:
            report.ok("live values: " + ", ".join(
                f"{v.name} {v.text or f'{v.value:g}'}{(' ' + v.unit) if v.unit else ''}"
                for v in s.values))

        # 4. The actions ---------------------------------------------------
        report.section("4. The actions")
        offered = set(s.actions)
        missing = [a for a in specs if a not in offered]
        extra = sorted(offered - set(specs))
        for a in missing:
            report.fail(f"'{a}' is in the sheet, and the node does not serve it")
        for a in extra:
            report.warn(f"'{a}' is served by the node, and not in the sheet: nobody will ask it")
        if not missing:
            report.ok("the node serves every action of the sheet")
        if not tool_link.client.wait_for_server(timeout_sec=5.0):
            report.fail(f"no action server on {node_name}/execute")
            return report

        # 5. An action that does not exist ----------------------------------
        report.section("5. An action that does not exist")
        r = tool_link.send(UNKNOWN_ACTION).result(5.0)
        if r is None:
            report.fail("no answer within 5 s")
        elif r[0] == GoalStatus.STATUS_ABORTED and not r[1].success and r[1].message:
            report.ok(f"refused: \"{r[1].message}\"")
        else:
            report.fail("not refused with a reason (it must end aborted, with a message)")

        # 6. Running the actions ------------------------------------------
        report.section("6. Running the actions")
        if actions_asked:
            plan = []
            for item in actions_asked:
                name, _, value = item.partition("=")
                if name not in specs:
                    report.fail(f"--action {name}: not an action of the sheet")
                    continue
                plan.append((name, float(value) if value else default_value(specs[name])))
        elif simulated:
            plan = [(a, default_value(specs[a])) for a in specs if a in offered]
        else:
            plan = []
            report.note("--real: no action is run unless named with --action")
        durations = {}
        for name, value in plan:
            timeout = float(specs[name]["timeout"])
            t0 = time.monotonic()
            r = tool_link.send(name, value, timeout).result(timeout + ACTION_GRACE)
            took = time.monotonic() - t0
            label = f"{name}" + (f" {value:g}" if value is not None else "")
            if r is None:
                report.fail(f"{label}: did not end within its timeout ({timeout:g} s)")
                continue
            status, result = r
            if status != GoalStatus.STATUS_SUCCEEDED or not result.success:
                report.fail(f"{label}: failed: \"{result.message}\"")
                continue
            durations[name] = took
            got = {v.name: v for v in result.values}
            want = specs[name].get("results") or {}
            bad = []
            for k, unit in want.items():
                if k not in got:
                    bad.append(f"no '{k}'")
                elif (got[k].unit or "") != unit:
                    bad.append(f"'{k}' in '{got[k].unit}', the sheet says '{unit}'")
            shown = ", ".join(f"{k} {v.text or f'{v.value:g}'}{(' ' + v.unit) if v.unit else ''}"
                              for k, v in got.items())
            if bad:
                report.fail(f"{label}: done in {took:.2f} s, but its results: " + "; ".join(bad))
            else:
                report.ok(f"{label}: done in {took:.2f} s" + (f" — {shown}" if shown else ""))
            for k in got:
                if k not in want:
                    report.warn(f"{label}: returns '{k}', which the sheet does not name")

        # 7. The stop and cancelling --------------------------------------
        report.section("7. The stop and cancelling")
        longest = max(durations, key=durations.get) if durations else None
        if longest is not None and durations[longest] >= 0.4:
            value = dict(plan)[longest]
            sent = tool_link.send(longest, value, float(specs[longest]["timeout"]))
            time.sleep(min(0.2, durations[longest] / 3))
            tool_link.latch_stop(True)
            r = sent.result(STOP_LIMIT)
            if r is None:
                report.fail(f"{longest}: still running 1 s after the stop latched: the node "
                            "must stop by itself (goal.stopped / goal.wait)")
                sent.result(float(specs[longest]["timeout"]))
            elif r[0] == GoalStatus.STATUS_SUCCEEDED:
                report.warn(f"{longest}: ended well after the stop latched: did it see it?")
            else:
                report.ok(f"{longest}: ended by the stop: \"{r[1].message}\"")
        else:
            tool_link.latch_stop(True)
            report.note("no action long enough to stop halfway: only the refusal is checked")
        time.sleep(0.3)
        if plan:
            name, value = plan[0]
            r = tool_link.send(name, value).result(3.0)
            if r is not None and r[0] == GoalStatus.STATUS_ABORTED and r[1].message:
                report.ok(f"refused while latched: \"{r[1].message}\"")
            else:
                report.fail("an action was not refused with the stop latched")
        tool_link.latch_stop(False)
        time.sleep(0.3)
        if plan:
            name, value = plan[-1]
            r = tool_link.send(name, value, float(specs[name]["timeout"])).result(
                float(specs[name]["timeout"]) + ACTION_GRACE)
            if r is not None and r[0] == GoalStatus.STATUS_SUCCEEDED:
                report.ok(f"works again once released ({name})")
            else:
                report.fail(f"does not work again once the stop is released ({name})")
        if longest is not None and durations[longest] >= 0.4:
            value = dict(plan)[longest]
            sent = tool_link.send(longest, value, float(specs[longest]["timeout"]))
            time.sleep(min(0.2, durations[longest] / 3))
            sent.cancel()
            r = sent.result(STOP_LIMIT + 1.0)
            if r is None:
                report.fail(f"{longest}: still running after it was cancelled")
            elif r[0] == GoalStatus.STATUS_CANCELED:
                report.ok(f"{longest}: cancelled")
            else:
                report.warn(f"{longest}: ended {'well' if r[1].success else 'failed'} "
                            "instead of cancelled")
    finally:
        # 8. Stop ---------------------------------------------------------
        if up:
            report.section("8. Stop, in reverse")
            killed = processes.stop(up, report=lambda line: (
                report.ok if line.endswith("(SIGINT)") or line.endswith("(had ended)")
                else report.fail)(line))
            if not killed:
                report.ok("everything that was started is down")
        tool_link.close()
        if lock:
            lock.release()
    return report


def main(argv=None):
    """The command line of `ros2 run barc_tool_sdk check`. Returns the exit code."""
    parser = argparse.ArgumentParser(
        prog="check",
        description="Start an external tool as BARC does and hold it to the contract "
                    "and its sheet.")
    parser.add_argument("sheet", help="the tool's sheet: a file, or a name in the library")
    parser.add_argument("--real", action="store_true",
                        help="simulated:=false; actions run only when named with --action")
    parser.add_argument("--action", action="append", default=[], metavar="NAME[=VALUE]",
                        help="run this action (may be repeated); with no --action, in the "
                             "simulator every action of the sheet is run")
    parser.add_argument("--no-start", action="store_true",
                        help="the tool is already running: start nothing, use this domain")
    parser.add_argument("--domain", type=int,
                        help="the ROS domain to start it in (default: the first free one)")
    parser.add_argument("--logs", help="where the entries' output goes (default: a temp dir)")
    args = parser.parse_args(argv)
    try:
        path = resolve_sheet(args.sheet)
    except FileNotFoundError as e:
        print(f"check: {e}", file=sys.stderr)
        return 2
    report = run_check(path, real=args.real, actions_asked=args.action,
                       start=not args.no_start, domain=args.domain, logs=args.logs)
    print(f"\n{report.failures} ✗, {report.warnings} !: "
          + ("BARC can work with it." if not report.failures else "BARC would not work with it."))
    return 1 if report.failures else 0


if __name__ == "__main__":
    sys.exit(main())
