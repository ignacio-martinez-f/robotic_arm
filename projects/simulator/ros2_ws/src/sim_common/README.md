# sim_common

The little that every node in this system does **the same way**. Today that is
one thing: the heartbeat.

Shared rather than copied, and the reason is not tidiness. Five copies drift —
one node's period quietly grows past the timeout and it looks dead; another's
timer never gets started and it looks alive to `ps` and dead to nothing at all.
**A drifted heartbeat is a watchdog that trusts the wrong thing**, which is
worse than no watchdog, because now there is something to point at.

## `Heartbeat`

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

## If you are extending this

Something belongs here when **every node has to do it identically for the system
to work**. The heartbeat qualifies: the watchdog's judgement is only as good as
the uniformity of what it watches.

Convenience shared between two nodes does not qualify — that is a library, and
this package is not one. Keep it small enough that reading it whole is quick.
