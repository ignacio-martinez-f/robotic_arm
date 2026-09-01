# sim_common

The little that every node in this system does **the same way**. Today that is
two things: saying it is alive, and knowing where the out-of-git tree of runtime
data is.

| module | the one answer it holds |
|--------|-------------------------|
| `heartbeat.py` | what "this node is alive" looks like on the wire |
| `rutas.py` | where `robotic_arm_external` is on this machine |

Shared rather than copied, and the reason is not tidiness. Both of these drift
**silently**, which is the expensive kind: nothing raises, the node keeps
running, and what reaches a person is a watchdog pointing at the wrong node or
an operator being told there are no routes on a machine where there plainly are.

## `Heartbeat`

Five copies drift — one node's period quietly grows past the timeout and it
looks dead; another's timer never gets started and it looks alive to `ps` and
dead to nothing at all. **A drifted heartbeat is a watchdog that trusts the
wrong thing**, which is worse than no watchdog, because now there is something
to point at.

Two lines in a node:

```python
from sim_common.heartbeat import Heartbeat

self._hb = Heartbeat(self)                       # in __init__
self._hb.degraded("no llega /joint_states")      # when something is wrong
self._hb.ok()                                    # when it is not
```

Publishes `sim_interfaces/Heartbeat` on `/node_heartbeat`. Pass
`callback_group=` on a node with a `MultiThreadedExecutor`.

**The timer lives inside**, so a node that forgets everything else still says it
is alive. That matters: the whole point is catching a node that stopped doing
things, and a heartbeat the node had to remember to send would go quiet for the
same reasons the node did.

**One shared topic, not one per node.** `system_watchdog` takes a single
subscription and can name a node it was never told about. Per-node topics would
mean it only watches what somebody remembered to configure.

## Three states, and the middle one earns its place

```
ok          nothing to report
busy        working; may be slow to answer. NOT a fault.
degraded    something is wrong. See the detail.
```

`busy` exists so a route in flight stays ordinary work. A watchdog that could
not tell it from a fault would either alarm on every movement or teach everyone
to ignore it.

## It reports, it does not decide

`degraded()` is a **symptom**, not an alarm. The node says what it sees;
`system_watchdog` debounces and judges; `mode_manager` is told. A node raising
its own alarm would be setting policy from inside the thing being watched, and a
single bad reading would stop the arm.

Say it in words an operator can act on. It reaches the GUI unchanged.

## `rutas`: where the external tree is

Taught routes, the tool library and the pad's profiles are **runtime data, not
code**, so they live beside the repo instead of inside it — the layout
`scripts/bootstrap.sh` creates:

```
<umbrella>/robotic_arm/            <- this repo
<umbrella>/robotic_arm_external/   <- what this module points at
    simulator/  arm_control/  test_bench/
```

```python
from sim_common.rutas import external_path

library = external_path("simulator", "routes")     # or external_root()
```

**Two steps, in this order:**

| | where it comes from |
|---|---|
| 1 | `$ARM_EXTERNAL_ROOT`, whenever it is set. Expanded and made absolute. |
| 2 | Derived from `sim_common`'s installed `share/`: eight directories up to the umbrella, then `robotic_arm_external`. |

There is no third step and **no check that the directory exists**. A missing
tree comes back as the path the operator should create beside their own repo;
answering with a path out of somebody else's home instead sends them looking
somewhere they have never had. The environment variable is there because a
clone that keeps its data elsewhere — a shared disk, a second checkout being
compared against this one — has no other way to say so, and the derivation can
only ever describe the single layout `bootstrap.sh` builds.

**The count is anchored on `sim_common`'s own share directory**, never on the
caller's, so a package sitting at a different depth still gets the same answer.
Getting that count right is exactly what went wrong when each launch file
derived it for itself: they walked three levels up from their own share, landed
on `.../ros2_ws/install`, called it the workspace, and were one directory short
from there on. The tree they built never existed, so their `isdir()` guard never
passed, so the hardcoded `~/tesis_robotic_arm/...` fallback is what actually ran
— on every machine, every time, which is the one outcome the derivation existed
to prevent. The walk is now written out level by level in `rutas.py`; edit it
there and all three callers move together.

**The workspace has to be sourced.** The derivation asks ament where
`sim_common` is installed, with no guard around the lookup: this module was
imported out of that same install, so the share directory is there. If it
somehow is not, the environment was never set up, and failing loudly beats
returning a path nobody can account for.

### Who asks

| caller | what it asks for |
|--------|------------------|
| `route_manager.launch.py` | `simulator/routes` — the route library |
| `tool_manager.launch.py` | `simulator/tools.yaml` — the tool library |
| `gamepad_driver_node.py` | `simulator/controller_profiles.yaml` — the pad's bindings |

In all three it is the **default**, not the only answer: the two launch files
declare it as a launch argument, and the pad checks its own parameter and
`$ARM_CONTROLLER_PROFILES` first. Overriding one library is a job someone can
have; the point of the shared derivation is that overriding none of them still
leaves the three naming the same tree.

## If you are extending this

Something belongs here when **every node has to do it identically for the system
to work**. The heartbeat qualifies: the watchdog's judgement is only as good as
the uniformity of what it watches. So does the external root: the nodes are all
naming files inside one tree, and a node that resolves it differently is not
looking at a different copy of the data — it is looking at nothing.

Convenience shared between two nodes does not qualify — that is a library, and
this package is not one. Keep it small enough that reading it whole is quick.
