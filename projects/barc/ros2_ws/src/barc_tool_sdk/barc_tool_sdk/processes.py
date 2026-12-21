# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Bringing a tool's `start` entries up in order, and down in reverse.

Shared: `check` uses it to start a tool as BARC does, and BARC itself when a
tool is fitted and removed. The rules (config/tools/README.md, "External
tools"):

  * each entry runs in a process group of its own, so that a stop reaches
    every process it started -- `ros2 run`'s node, every node of a launch
    file -- and SIGINT is not ignored by it as a background job;
  * up in order, each entry after the one before is ready; down in reverse:
    SIGINT to the group (a Ctrl+C: the nodes close cleanly), then SIGTERM,
    then SIGKILL, each after its grace;
  * an entry whose `ready` already holds before it is started (a driver
    somebody started by hand) is used and left alone: only what was started
    here is stopped here;
  * what BARC knows goes to every entry: the parameters `simulated` and
    `tool` to a `run`, the arguments `simulated:=` and `tool:=` to a
    `launch`, and BARC_SIMULATED / BARC_TOOL in the environment of all;
  * whoever starts entries for good (tool_manager) writes their process
    groups down (record), so that what outlives it -- a SIGKILL, stop.sh's
    last pass -- is brought down by stop.sh or by the next start (reap).

It does not read sheets (sheet.py does) and does not talk to the tool: it
only starts processes, asks the ROS graph whether they are up, and signals
them.
"""

import os
import shlex
import signal
import subprocess
import tempfile
import time

from barc_tool_sdk.sheet import Entry  # noqa: F401 -- what `entries` are

POLL = 0.1            # [s] between looks at the graph or at a process while waiting
# Where the process groups of a fitted tool are written down: one per line.
# stop.sh reads the same path (TOOL_GROUPS_FILE in projects/barc/scripts/stop.sh).
GROUPS_FILE = os.path.join(tempfile.gettempdir(), f"barc_tool_groups_{os.getuid()}")
STOP_GRACE = 10.0     # [s] after SIGINT, before SIGTERM: time for a clean close
TERM_GRACE = 3.0      # [s] after SIGTERM, before SIGKILL (and the wait in reap)


def command_line(entry, simulated, tool):
    """The command that starts an entry, with what BARC passes to it."""
    flag = "true" if simulated else "false"
    if entry.kind == "run":
        cmd = ["ros2", "run", entry.what["package"], entry.what["executable"]]
        cmd += [str(a) for a in (entry.args or [])]
        cmd += ["--ros-args", "-p", f"simulated:={flag}", "-p", f"tool:={tool}"]
        for k, v in entry.params.items():
            cmd += ["-p", f"{k}:={_param(v)}"]
        return cmd
    if entry.kind == "launch":
        cmd = ["ros2", "launch", entry.what["package"], entry.what["file"],
               f"simulated:={flag}", f"tool:={tool}"]
        cmd += [f"{k}:={v}" for k, v in (entry.args or {}).items()]
        return cmd
    what = entry.what
    parts = shlex.split(what) if isinstance(what, str) else [str(c) for c in what]
    return [os.path.expanduser(p) for p in parts]


def _param(v):
    """A node parameter's value as `ros2 run -p name:=value` takes it."""
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (list, dict)):
        import yaml
        return yaml.safe_dump(v, default_flow_style=True).strip()
    return str(v)


class Graph:
    """What `ready` asks of the ROS graph, through a node of the caller's."""

    def __init__(self, node):
        self.node = node

    def holds(self, kind, name):
        """Whether a node, topic, service or action called `name` exists now."""
        if kind == "node":
            return name in {(ns.rstrip("/") + "/" + n) for n, ns in
                            self.node.get_node_names_and_namespaces()}
        if kind == "topic":
            return name in {t for t, _ in self.node.get_topic_names_and_types()}
        if kind == "service":
            return name in {s for s, _ in self.node.get_service_names_and_types()}
        if kind == "action":
            from rclpy.action import get_action_names_and_types
            return name in {a for a, _ in get_action_names_and_types(self.node)}
        return False


class Running:
    """One entry: started here (proc set) or found already up (proc None)."""

    def __init__(self, entry, proc=None, log=None):
        self.entry = entry
        self.proc = proc
        self.log = log

    @property
    def started_here(self):
        """Whether this process was started by `start` (and so is stopped by `stop`)."""
        return self.proc is not None


class StartError(Exception):
    """An entry did not come up; what was started before it is down again."""


def start(entries, graph, *, simulated, tool, deadline, env=None, log_dir=None,
          report=lambda line: None):
    """Bring the entries up in order; returns the Running list.

    deadline: time.monotonic() by which all of them must be ready. On a
    failure everything started here is stopped again and StartError raised.
    """
    up = []
    base = dict(os.environ if env is None else env)
    base["BARC_SIMULATED"] = "1" if simulated else "0"
    base["BARC_TOOL"] = tool
    try:
        for entry in entries:
            if entry.ready_kind != "alive" and graph.holds(entry.ready_kind, entry.ready_what):
                report(f"{entry.name}: already running ({entry.ready_kind} "
                       f"{entry.ready_what}): used, and left running")
                up.append(Running(entry))
                continue
            cmd = command_line(entry, simulated, tool)
            log = None
            out = subprocess.DEVNULL
            if log_dir:
                os.makedirs(log_dir, exist_ok=True)
                log = os.path.join(log_dir, f"{entry.name}.log")
                out = open(log, "w", encoding="utf-8")
            proc = subprocess.Popen(cmd, env=dict(base, **entry.env), start_new_session=True,
                                    stdout=out, stderr=subprocess.STDOUT)
            if out is not subprocess.DEVNULL:
                out.close()
            running = Running(entry, proc, log)
            up.append(running)
            report(f"{entry.name}: started ({entry.describe()})")
            _wait_ready(running, graph, deadline)
            report(f"{entry.name}: ready")
    except BaseException:
        stop(up)
        raise
    return up


def _wait_ready(running, graph, deadline):
    """Wait until the entry's `ready` holds; raise StartError if it ends or time runs out.

    For `alive`, ready means the process is still running after that many
    seconds (or at the deadline, if that is sooner).
    """
    entry = running.entry
    if entry.ready_kind == "alive":
        until = min(time.monotonic() + float(entry.ready_what), deadline)
        while time.monotonic() < until:
            if running.proc.poll() is not None:
                raise StartError(_ended(running))
            time.sleep(POLL)
        if running.proc.poll() is not None:
            raise StartError(_ended(running))
        return
    while not graph.holds(entry.ready_kind, entry.ready_what):
        if running.proc.poll() is not None:
            raise StartError(_ended(running))
        if time.monotonic() > deadline:
            raise StartError(f"{entry.name}: not ready in time: no {entry.ready_kind} "
                             f"{entry.ready_what}" + _see(running))
        time.sleep(POLL)


def _ended(running):
    """Message for an entry whose process ended before it was ready."""
    return (f"{running.entry.name}: ended by itself (exit {running.proc.returncode})"
            + _see(running))


def _see(running):
    """The tail of a message that points at the entry's log file, if it has one."""
    return f"; its output is in {running.log}" if running.log else ""


def stop(up, report=lambda line: None):
    """Bring down what was started here, in reverse. Returns the entries that had to be killed."""
    killed = []
    for running in reversed(up):
        if not running.started_here:
            continue
        how = stop_one(running.proc)
        if how != "SIGINT":
            killed.append(running.entry.name)
        report(f"{running.entry.name}: stopped ({how})")
    return killed


def stop_one(proc, grace=STOP_GRACE):
    """SIGINT to its group, then SIGTERM, then SIGKILL. Returns which one ended it."""
    if proc.poll() is not None:
        return "had ended"
    for sig, wait in ((signal.SIGINT, grace), (signal.SIGTERM, TERM_GRACE),
                      (signal.SIGKILL, TERM_GRACE)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return sig.name
        try:
            proc.wait(timeout=wait)
            _reap_group(proc.pid)
            return sig.name
        except subprocess.TimeoutExpired:
            continue
    return "SIGKILL (still there)"


def _reap_group(pgid):
    """What the group's leader left behind gets SIGINT too, and then SIGKILL."""
    try:
        os.killpg(pgid, signal.SIGINT)
    except ProcessLookupError:
        return
    end = time.monotonic() + STOP_GRACE
    while time.monotonic() < end:
        try:
            os.killpg(pgid, 0)
        except ProcessLookupError:
            return
        time.sleep(POLL)
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        pass


# ----------------------------------------------------------------------
# What outlives its starter
# ----------------------------------------------------------------------
def record(up, path=GROUPS_FILE):
    """Write down the process groups started here, for whoever has to reap them."""
    groups = [str(r.proc.pid) for r in up if r.started_here]
    if not groups:
        forget(path)
        return
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("".join(g + "\n" for g in groups))


def forget(path=GROUPS_FILE):
    """Delete the file of process groups; nothing happens if it is not there."""
    try:
        os.remove(path)
    except FileNotFoundError:
        pass


def reap(path=GROUPS_FILE):
    """Bring down the groups written down by a starter that is gone. Returns how many."""
    try:
        with open(path, encoding="utf-8") as fh:
            groups = [int(line) for line in fh if line.strip().isdigit()]
    except FileNotFoundError:
        return 0
    alive = []
    for g in groups:
        try:
            os.killpg(g, signal.SIGINT)
            alive.append(g)
        except (ProcessLookupError, PermissionError):
            pass
    end = time.monotonic() + TERM_GRACE
    while alive and time.monotonic() < end:
        alive = [g for g in alive if group_alive(g)]
        time.sleep(POLL)
    for g in alive:
        try:
            os.killpg(g, signal.SIGKILL)
        except ProcessLookupError:
            pass
    forget(path)
    return len(groups)


def group_alive(g):
    """Whether any process of group g is still running: a zombie does not count.

    killpg(g, 0) counts zombies too, and a process whose parent is gone may stay
    one for good where nothing reaps orphans (PID 1 of a container). /proc says
    each process's group and state; without /proc, killpg is the answer.
    """
    try:
        names = os.listdir("/proc")
    except OSError:
        try:
            os.killpg(g, 0)
            return True
        except ProcessLookupError:
            return False
    for name in names:
        if not name.isdigit():
            continue
        try:
            with open(f"/proc/{name}/stat", encoding="utf-8") as fh:
                stat = fh.read()
        except OSError:
            continue
        # pid (comm) state ppid pgrp ...: comm may hold spaces, so from its ')'.
        fields = stat[stat.rfind(")") + 2:].split()
        if len(fields) > 2 and int(fields[2]) == g and fields[0] != "Z":
            return True
    return False
