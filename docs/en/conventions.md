> Spanish version: [../es/convenciones.md](../es/convenciones.md)
> Both files have the same structure and the same rule numbers; change them together.

# Conventions

These are the standing rules of the repository. Read them before you touch a
file. They cover how code and comments are written, how a large node file is
divided, and where each kind of file lives.

## 1. Writing rules

### R1. Comments describe the code as it is

A comment explains what the code does and why it is that way. It does not say
how it came to be that way. These stay out of comments: "before", "now" (in the
sense of "since a change"), "no longer", "changed", "fixed", "new", stage or
version labels, dates, and references to a person or a work session. If the
reason for a decision still holds, keep the reason and drop the anecdote.

The test: the comment must still be true if the file had always been this way.

Bad:

```python
# Fixed in v2: the heartbeat used to be sent every 2 s, now it is 1 s because
# the owner asked for a faster watchdog (2026-12-01).
HEARTBEAT_PERIOD = 1.0
```

Rewritten:

```python
# Period of the node heartbeat [s]. The watchdog declares a node silent after
# a few missed beats, so a short period keeps the detection time low.
HEARTBEAT_PERIOD = 1.0
```

Exceptions. A date or version that is itself a datum stays: a measurement, a
pinned dependency. A version that names the interface the code speaks stays
too (contract 3 with the firmware, `test_contract_v3.py`). A version that marks
when something was added does not. Wording that describes a state at run time
("the central is no longer accepted") is not history.

### R2. Where history may live

History is allowed in `CHANGELOG.md`, in the git log, in `docs/archive/` and in
the dated logs under `calibration/`. Nothing else tells history.

Maintainer e-mail addresses in `package.xml` stay. They are there for
traceability.

### R3. Language

Everything is in English: code, comments, names, console messages, YAML, scripts
and firmware. Spanish appears only in what exists to translate: the translator
node, the GUI and `i18n` text tables, their tests, and the operator-facing texts
that go through those tables. Those files carry English comments and content in
both languages. An operator-facing text that is printed in two languages outside
a table (for example in `barc_cmd.sh`) keeps both.

The firmware consoles are a debugging channel and are in English. Translation of
what the firmware reports happens on the PC side, never in the firmware, so a
different firmware can be used without teaching it Spanish.

The MATLAB study exists in two language versions. They share every number except
the sample count: the English version runs a small sample for a quick
demonstration, and the Spanish version runs the full sample used for the sizing.
Any other change to one version is made to the other in the same commit.

### R4. The main file of a node is its map

The order is fixed:

1. The interpreter line if there is one, then the license, then the header.
2. The header: the node's role in the system, why it exists, what it reads, what
   it publishes, what services it offers, what it calls, what it does not do.
3. Imports and constants, each constant with its unit and its reason.
4. The node class. First the wiring: the only place that lists every parameter,
   publisher, subscription, service and timer. Then one titled block per
   responsibility.
5. `main`.

In firmware, the sections of the header name frames instead of topics: what the
board receives and sends on each bus (pointing to the protocol file, not
restating it), and the steps of its loop in order. When the node is divided, the
header ends with a map of the neighbouring files, titled "WHERE THINGS ARE", one
line per file.

A reader must be able to understand the node from the header and the wiring
alone. A skeleton of a node's main file, with the header sections the nodes use:

```python
# SPDX-FileCopyrightText: <year> <authors>
# SPDX-License-Identifier: <license>

"""One line saying what the node is.

WHY IT EXISTS
  The reason this node is separate and not part of another one.

WHAT IT READS
  /topic_in (latched), /other_topic.

WHAT IT PUBLISHES
  /topic_out, and what its absence means.

WHAT IT SERVES
  ~/do_something: who calls it and what happens when it refuses.

WHAT IT DOES NOT DO
  What a reader might expect here that is another node's job.
"""

import rclpy
from rclpy.node import Node

from .alarms import AlarmsMixin    # logic that shares state with the node
from .jog import JogMixin

# Bad checks in a row before a symptom becomes an alarm [count].
ALARM_AFTER = 3


class ExampleNode(AlarmsMixin, JogMixin, Node):
    # ---- Wiring: every parameter, publisher, subscription, service, timer ----
    def __init__(self):
        super().__init__('example')
        self.declare_parameter('period', 0.5)  # [s]
        # ... publishers, subscriptions, services, timers ...

    # Responsibilities live in alarms.py and jog.py, one titled block each.


def main(args=None):
    rclpy.init(args=args)
    # ... build the node, spin, shut down ...
```

### R5. One file, one responsibility, and the name says which

Behaviour that is not wiring lives in neighbouring modules named for what they
do (`alarms.py`, `estop.py`, `jog.py`), never in `utils` or `helpers`. Pure
logic, with no ROS in it, goes in modules that are tested on their own.

Constants live in the module that uses them. Constants that several modules of a
package share live in one small module named for what they describe (for
example `contract.py`), which also avoids import cycles. The node file does not
re-export names for the convenience of tests.

Unused code is not deleted. Once it is confirmed that nothing calls it, it
stays in place with a comment that says it is not wired in, what it was meant
for, and what is missing to put it to work:

```python
# NOT WIRED IN. Nothing calls this. It was meant to smooth the goal before
# it is sent. Missing: a parameter that enables it and a test that feeds it
# a ramp.
def smooth_goal(samples, order):
    ...
```

### R6. Size

A file of more than about 600 lines is reviewed. Either it is divided by
responsibility (section 2), or its header says why it is a single file, for
example because it is a table of texts. In firmware, another valid reason is
that its blocks share file-static state that would otherwise become global.

### R7. Functions are grouped by responsibility

Inside a file, what serves the same purpose sits together under a block title.
A service handler or a callback lives with the responsibility it belongs to: the
service that opens the restart window goes in the restart block, not in a
"services" block. The wiring of R4 is the index that lists them all.

```python
    # ---- Restart window ----
    def _on_expect_restart(self, request, response): ...
    def _restart_over(self): ...
```

### R8. What gets explained

One or two lines saying what it does and when it is called go on every class,
every callback, every service handler, every function longer than about 10
lines, and every declaration in a C or C++ header. Parameters carry their unit
when they have one.

```c
/** Sends one joint command to the CAN bus. Called by the control tick, once
 *  per joint per cycle. `angle_rad` is in radians. */
int can_send_joint(uint8_t joint, float angle_rad);
```

### R9. Documentation matches the code

A number, a name or a count that appears in a document is checked against the
code when the batch of work that touches it is closed. What cannot be checked is
not stated.

A document points at code by file and by name (`profiles.py`, `_resolve`), never
by line number: a line number is wrong after the next edit, and nothing reports
it.

### R10. Reordering does not change behaviour

A commit that only reorders does not alter what the program does. The same tests
pass before and after, and the number of tests per package does not go down. In
such a commit a test may change only its import paths and the module a patch
targets (`monkeypatch.setattr(module, ...)`), nothing else. Tests may be added
for logic that became testable.

A behaviour defect found on the way is fixed in its own commit, with its test.
Before fixing, check the history to tell a long-standing defect from a hurried
patch that was badly applied: `git log -L` or `git blame` on the lines in
question shows whether the code was ever right. The two cases are fixed
differently, since the second may only need the original intent restored.

### R11. What crosses a boundary is not renamed

Packages, topics, services, actions, messages, the CAN protocol and the entry
points in `setup.py` keep their names. Console words that a tool reads (for
example those `arm_console.py` interprets) and the format of calibration
recordings are boundaries too. They are translated only if both sides change in
the same commit and their tests pass. Recordings are not rewritten.

### R12. Firmware

The same rules apply. The "main file" is the one that contains `app_main` or the
loop of each task. Firmware console output is in English (R3).

### R13. Third-party and generated code

This code is exempt and keeps the license it came with: the MCP2515 driver, the
micro-ROS component, `sdkconfig`, and the YAML files that the MoveIt assistant
generates. Only its own header is adjusted, if it has one.

### R14. Rules by language

- C and C++: the interface is documented in the header; one widget class per
  header; a class is defined in the `.cpp` of the same name; every file that is
  added goes into the build lists. Free functions and small tables live in the
  header of the widget or module they serve; a helper used by several has its
  own file. A data member is documented when its name and type do not explain
  it.
- Shell: blocks with titles, no embedded Python.
- Launch and YAML: each parameter with its unit and its reason.
- Tests: shared helpers live in a test module, not in production code.

## 2. How large node files are divided

The pattern, in order:

- Logic that does not touch ROS moves out to pure modules with their own tests
  (for example `logic.py`, `resume.py` and `signals.py` in the controller).
- What shares much state with the node is grouped into partial classes, one per
  responsibility, each in its own file, and the node class gathers them. The
  node's file keeps the header, the wiring and `main`.
- Each division is a commit that only moves code (R10). It is checked with the
  tests and with a simulator session that follows a fixed list of steps.
- The one non-mechanical change allowed in a move: logic that tests call by name
  becomes a pure function in a module without ROS, and the method keeps its name
  as a thin caller that passes the node's state as arguments.
- How a move is checked: every function is compared before and after as a syntax
  tree with docstrings removed (Python), or as source with comments and string
  literals removed (C and C++). What differs is listed in the commit message.
  For firmware, the size of the built image before and after is an extra sign.
- The partial-class pattern is for Python nodes. In C with file-static state, a
  file is divided only along state it does not share.
- For C++ with Qt: every header with `Q_OBJECT` is listed in the build file,
  each file includes what it uses and does not rely on an include arriving
  through another header, and tests that read source folders are checked when
  files move.

Tests reach into the node's private state (`node._beats`, `node._raise = ...`),
so a split into separate objects would break them. Partial classes keep that
state in one object. Five safeguards apply to every division:

1. Before moving code, search for tests that patch constants of the node's
   module. If the method that reads the constant moves, the patch has no effect
   and the test may still pass without testing anything.
2. Tests that import names from the node's module update their import in the
   same commit.
3. Partial classes have no constructor of their own and come before `Node` in
   the inheritance list.
4. Locks and callback groups are created as attributes in the node's
   constructor.
5. Each partial class lists in its header which node attributes it reads and
   which it writes.

## 3. Folder structure

```
README.md              welcome: what it is, image, quick start, repository map
CHANGELOG.md           the only history
docs/
  en/                  the full manual in English
  es/                  the same manual in Spanish, file by file
  media/               images and GIFs used by both
  archive/             closed plans and logs
projects/
  barc/                the arm
    ros2_ws/src/       the ROS 2 packages, each with a short README
    firmware/          central, node, common, test, tools, calibration
    config/  scripts/
  test_bench/          test bench (independent)
  probe_tower/         probe tower (independent)
  matlab_sizing/       MATLAB study (independent)
```

- **Manual in `docs/`.** Architecture, installation, operation, the routine
  guide and one page per package. `docs/en` and `docs/es` have the same files,
  and this document is among them. Package pages are in
  `packages/<package>.md` and firmware pages in `firmware/<board>.md`, under
  both `docs/en` and `docs/es`.
- **Package README.** Short and in English: what the package is, a map of its
  files, and a link to its page in `docs/en` and `docs/es`.
- **MATLAB** is code, so it lives under `projects/`, not under `docs/`. The test
  bench, the probe tower and the MATLAB study each stand on their own.
- **`calibration/`** keeps the recordings as data. Its dated logs are
  measurement records and stay there.
- **Geometry correction of the base.** The correction of the arm's base along X,
  Y and Z is zero in the repository. An installation keeps its measured values
  outside the repository, in BARC's data folder, so a fresh installation starts
  from zero and corrects its own clearances and offsets.
- **Links between documents** are kept valid. When a document moves, every
  reference to it (GUI help menu, scripts that print a path, installer messages,
  the changelog) changes in the same commit, and the link check passes.
