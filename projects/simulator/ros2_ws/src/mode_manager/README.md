# mode_manager

Decides **what the system will accept** and publishes that decision. It is the
only place where that policy lives, so no other node has to work it out: they
read the flags and obey.

It **authorises, it never commands motion**. Nothing here publishes a
trajectory, a jog or a goal. `motion_controller` is the only node that turns an
authorised request into movement, and keeping those two jobs apart is what makes
"who moved the arm" answerable with a single name.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/system_state` | `sim_interfaces/SystemState` | **Latched** (`TRANSIENT_LOCAL`) and republished at `publish_rate`. |
| `/ui/event_log` | `sim_interfaces/EventLog` | Mode changes, estops, alarms. Already localised. |

`/system_state` is latched so a node or GUI starting later gets the current
state at once instead of sitting blind until the next tick. It is *also*
republished on a timer: a latched topic alone would keep serving a stale state
for ever if this node died, and a watchdog needs to notice that.

### Subscribes
| Topic | Type | Meaning if absent |
|-------|------|-------------------|
| `/motion_active` | `std_msgs/Bool` | Assumed false: mode changes are not blocked. |
| `/link_ok` | `std_msgs/Bool` | See `require_link_for_motion` below. |

Both are plain booleans on purpose. They carry one bit each, and keeping them
out of the interface package lets this node run before `motion_controller` and
`system_watchdog` exist.

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/set_mode` | `sim_interfaces/SetMode` | Request IDLE, JOG, MOVE or AUTO. |
| `~/set_reference_frame` | `sim_interfaces/SetReferenceFrame` | Frame for jog and cartesian goals. |
| `~/estop` | `std_srvs/Trigger` | Engage the stop. Never refused. |
| `~/rearm` | `std_srvs/Trigger` | Clear the estop latch. |
| `~/raise_alarm` | `sim_interfaces/RaiseAlarm` | Report a detected fault. |
| `~/clear_alarm` | `std_srvs/Trigger` | Leave the alarm state. |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `publish_rate` | 5.0 | Hz for the state heartbeat. |
| `require_link_for_motion` | true | Refuse motion modes until `/link_ok` is true. **Set false** while `system_watchdog` does not exist, or everything is refused. |
| `default_frame` | `base_link` | |
| `available_frames` | `[base_link, end_efector]` | What `set_reference_frame` accepts. |

## The rules, and why

**It starts in IDLE.** Coming up in a motion mode would let a stick knocked at
the wrong moment move the arm before anyone had looked at it.

**Estop is the one transition that is never refused**, from any state, with no
conditions.

**Rearming drops to IDLE**, never back into the mode that was running. Resuming
motion has to be a separate, deliberate act.

**Losing the link mid-motion latches the estop.** That is a fault, not a mode
change, so recovery goes through an explicit rearm.

**Permissions ship already combined with link health.** A node reads
`allow_jog` and obeys; it never has to cross "allowed by the mode" with "is the
arm reachable". The policy lives in one place.

**An alarm outranks an estop.** While one is active, mode changes are refused
and `rearm` redirects to `clear_alarm`. An estop is something somebody asked
for; an alarm is something the system detected, and clearing it without fixing
the cause would paper over the fault.

**`clear_alarm` does not check that the cause is gone.** This node is not the
one watching for it and cannot know. It lets the arm out, and whatever raised
the alarm raises it again on its next check if the condition still holds — the
same self-correcting pattern GRBL uses for `$X`. An operator cannot talk their
way past a real fault, and this node never has to learn how to measure one.

## Modes

```
IDLE   nothing authorised
JOG    incremental steps, bounded by the operator's gesture
MOVE   single destinations, the arm travels on its own
AUTO   a stored route is running
ESTOP  a stop somebody asked for      -> rearm
ALARM  a fault the system detected    -> clear_alarm
```

JOG and MOVE are separate because their **risk** differs, not their name: in jog
the travel is bounded by the operator's hand, in move the arm is given a
destination and goes there by itself.

Permissions are a table with one row per mode, in `PERMISSIONS`. Adding a mode
means adding a row, not threading another condition through the code.

## If you are extending this

**To add a mode**: add the constant to `SystemState.msg`, a row to
`PERMISSIONS`, an entry in `MODE_NAMES` and `SOURCE_FOR_MODE`, and decide
whether it belongs in `REQUESTABLE` (ESTOP and ALARM do not: they have their own
entry points).

**To add an alarm cause**: add the constant to `SystemState.msg` and a label to
`ALARM_NAMES`. Detection belongs in `system_watchdog`, not here — this node
takes reports, it does not look for faults.

**To read the state from a new node**: subscribe to `/system_state` with
`TRANSIENT_LOCAL` durability, or you will miss the latched message and wait for
the next tick. Check `allow_*` rather than inferring anything from `mode`.

**Do not** call `~/raise_alarm` from a node that merely suspects something. The
intended flow is that nodes report symptoms to `system_watchdog`, which
validates, debounces and correlates them, and only then raises the alarm here.
