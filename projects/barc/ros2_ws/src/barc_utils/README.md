# barc_utils

The little that every node in this system does **the same way**.

| module | the one answer it holds |
|--------|-------------------------|
| `heartbeat.py` | what "this node is alive" looks like on the wire |
| `eventlog.py` | what a line for the operator looks like on the wire |
| `qos.py` | the profile a state topic travels with, on both ends |
| `paths.py` | where the repo and `robotic_arm_external` are on this machine |
| `link_env.py` | what `projects/barc/config/link.env` says: serial chips, the agent's UDP port, the arm's network |
| `rotations.py` | how roll/pitch/yaw turn into a rotation |

Shared rather than copied, and the reason is not tidiness. Every one of these
drifts **silently**, which is the expensive kind: nothing raises, the node keeps
running, and what reaches a person is a watchdog pointing at the wrong node, an
event panel naming the wrong source, a subscription that never connects, an
operator told there are no routes on a machine where there plainly are, or an
arm that lands at a different angle from the one that was typed.

## `Heartbeat`

Five copies drift — one node's period quietly grows past the timeout and it
looks dead; another's timer never gets started and it looks alive to `ps` and
dead to nothing at all. **A drifted heartbeat is a watchdog that trusts the
wrong thing**, which is worse than no watchdog, because now there is something
to point at.

Two lines in a node:

```python
from barc_utils.heartbeat import Heartbeat

self._hb = Heartbeat(self)                       # in __init__
self._hb.degraded("no /joint_states")            # when something is wrong
self._hb.ok()                                    # when it is not
```

Publishes `barc_interfaces/Heartbeat` on `/node_heartbeat`. Pass
`callback_group=` on a node with a `MultiThreadedExecutor`.

**The timer lives inside**, so a node that forgets everything else still says it
is alive. That matters: the whole point is catching a node that stopped doing
things, and a heartbeat the node had to remember to send would go quiet for the
same reasons the node did.

**One shared topic, not one per node.** `system_watchdog` takes a single
subscription and can name a node it was never told about. Per-node topics would
mean it only watches what somebody remembered to configure.

### Three states, and the middle one earns its place

```
ok          nothing to report
busy        working; may be slow to answer. NOT a fault.
degraded    something is wrong. See the detail.
```

`busy` exists so a route in flight stays ordinary work. A watchdog that could
not tell it from a fault would either alarm on every movement or teach everyone
to ignore it.

### It reports, it does not decide

`degraded()` is a **symptom**, not an alarm. The node says what it sees;
`system_watchdog` debounces and judges; `mode_manager` is told. A node raising
its own alarm would be setting policy from inside the thing being watched, and a
single bad reading would stop the arm.

Say it in words an operator can act on. It reaches the GUI unchanged.

## `EventLogger`: a line for the operator

```python
from barc_utils.eventlog import EventLogger

self._log = EventLogger(self).log                # in __init__
self._log(EventLog.LEVEL_WARN, "goal refused: ...")
```

Publishes `barc_interfaces/EventLog` on `/ui/event_log` (VOLATILE, queue of 20)
with `source` set to the node's name — the name its heartbeat carries — and
writes the same text to the node's own logger at the matching severity: `error`,
`warning` or `info`.

The GUI's event panel and `barc_translator` read every node's lines alike, so
the fields have to be filled alike. The text goes out exactly as written; the
translation into the operator's other language is `barc_translator`'s job, and
it matches that text. What the operator should not see goes to `get_logger()`
directly.

`/ui/event_log` is a stream, not a state: it stays VOLATILE, so a reader that
joins later does not get an old warning replayed as if it were new.

## `LATCHED`: the profile of a state topic

```python
from barc_utils.qos import LATCHED

self.create_publisher(SystemState, "/system_state", LATCHED)
self.create_subscription(LinkState, "/link_state", self._on_link, LATCHED)
```

KEEP_LAST 1, RELIABLE, TRANSIENT_LOCAL. A state topic is read by whoever arrives
later, and several are published only when they change, so the kept sample is
the only news a late reader gets. TRANSIENT_LOCAL has to be on **both** ends — a
VOLATILE reader never receives the kept sample — and a mismatch does not raise.

The state topics that use it: `/system_state`, `/link_state`, `/active_alarms`,
`/estop_button`, `/tool_state`, `/robot_description` (read),
`/route_catalogue`, `/playback_state`, `/controller_bindings`.

Not for events: `/link_ok` is republished every watchdog cycle from a VOLATILE
publisher, and `/ui/event_log` is a stream. Asking TRANSIENT_LOCAL of either
would make the reader incompatible with its publisher.

## `paths`: where the repo and the external tree are

Taught routes, the tool library, the pad's profiles and the extra worlds are
**runtime data, not code**, so they live beside the repo instead of inside it —
the layout `projects/barc/scripts/bootstrap.sh` creates:

```
<umbrella>/robotic_arm/            <- this repo          repo_root()
<umbrella>/robotic_arm_external/   <- the external tree  external_root()
    barc/  arm_control/  test_bench/
```

```python
from barc_utils.paths import external_path, repo_root, resolve

library = resolve(g("library_path").value, "ARM_ROUTES_DIR", "barc", "routes")
worlds = external_path("barc", "worlds")
scripts = os.path.join(repo_root(), "projects", "barc", "scripts")
```

**`repo_root()`** is seven directories up from `barc`'s installed `share/`; the
walk is written out level by level in `paths.py`. **`external_root()`** is:

| | where it comes from |
|---|---|
| 1 | `$ARM_EXTERNAL_ROOT`, whenever it is set. Expanded and made absolute. |
| 2 | `robotic_arm_external` beside `repo_root()`. |

**`resolve(param, env_var, *parts)`** is the order every node that reads a
library follows:

| | where it comes from |
|---|---|
| 1 | the parameter, when it is not empty — what a launch file passes |
| 2 | the environment variable, when it is set — a second library tried without editing a launch file |
| 3 | `external_path(*parts)` — the file an operator actually edits |

The first two are expanded (`~`) and made absolute.

There is **no check that anything exists**. A missing tree comes back as the
path the operator should create beside their own repo; answering with a path
out of somebody else's home instead sends them looking somewhere they have never
had. What to do with a missing file — seed it, report it, refuse — is the
caller's decision.

**The count is anchored on `barc`'s own share directory**, never on the
caller's, so a package sitting at a different depth still gets the same answer.
A derivation that is one directory short still returns a string; nothing
raises, and the tree it names does not exist.

**The workspace has to be sourced.** The derivation asks ament where `barc` is
installed, with no guard around the lookup: this module was imported out of that
same install, so the share directory is there. If it somehow is not, the
environment was never set up, and failing loudly beats returning a path nobody
can account for.

### Who asks

| caller | what it asks for |
|--------|------------------|
| `route_manager` (node and launch) | `barc/routes` — the route library; `library_path`, then `$ARM_ROUTES_DIR` |
| `tool_manager` (node and launch) | `barc/tools.yaml` — the tool library; `library_file`, then `$ARM_TOOL_LIBRARY` |
| `gamepad_driver_node.py` | `barc/controller_profiles.yaml` — the pad's bindings; `profiles_file`, then `$ARM_CONTROLLER_PROFILES` |
| `barc_gazebo/gazebo.launch.py`, `link_manager` (`stack_sim.py`), `projects/barc/scripts/sim_stack.sh` | `barc/worlds` — worlds kept outside the repo |
| `link_manager` | `repo_root()/projects/barc/scripts` — the scripts it runs |

Overriding one library is a job someone can have; the point of the shared
derivation is that overriding none of them still leaves them all naming the
same tree.

## `rotations`: one convention for angles

```python
from barc_utils.rotations import rpy_to_quat, quat_to_matrix, matrix_to_quat

qx, qy, qz, qw = rpy_to_quat(roll, pitch, yaw)       # radians
R = quat_to_matrix(pose.orientation)                 # 3x3 numpy array
```

Fixed axes X, then Y, then Z: `R = Rz(yaw) Ry(pitch) Rx(roll)`, the convention
of `rpy="..."` in a URDF origin. Quaternions are `(x, y, z, w)`, as in
`geometry_msgs`. Radians throughout.

The same three angles are written in one node and read in another: an operator
types `rpy:0,90,0` at `input_router`, a taught point stores `orientation_rpy`
for `motion_controller`, a tool's `tcp_rotation_rpy` becomes `tool_manager`'s TCP
frame. They land the arm in the same place only if every node turns angles into
a rotation the same way.

`matrix_to_rpy` puts everything in yaw at pitch ±90°, where roll and yaw name
the same turn. The tests check the round trip away from that point, and that the
closed-form `rpy_to_quat` and the matrix path give the same rotation.

## If you are extending this

Something belongs here when **every node has to do it identically for the system
to work**. The heartbeat qualifies: the watchdog's judgement is only as good as
the uniformity of what it watches. So do the others: the event panel reads every
node's lines alike, both ends of a state topic have to ask for the same profile,
the nodes are all naming files inside one tree, and they all turn the same
angles into the same rotation.

Convenience shared between two nodes does not qualify — that is a library, and
this package is not one. Keep it small enough that reading it whole is quick.
