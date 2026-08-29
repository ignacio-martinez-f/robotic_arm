# sim_gui

The operator interface. **A peripheral like any other**: it commands through
`input_router` and reads the system's state from topics, and it holds no
privilege the gamepad does not also have.

Closing this window stops nothing. The system runs without it.

## It shows what the system reports, never what it was asked

This is the rule the whole design hangs on, and it is easy to break by accident.

`ui_action` answers **"dispatched", not "done"**: the calls behind it are not
awaited, so a success means the request left the building. A screen that treated
that as confirmation would show a route running that was refused — which has
already happened, 80 ms after a jog, because `allow_route` was still false.

The dangerous version is the same thing with the stop: a window that paints
`DETENIDO` because *it* sent an estop will say the arm is stopped on the day
that call fails.

So **pressing a button changes nothing on screen.** The screen changes when a
topic says something changed. It feels less responsive, and it is the difference
between a display and one that can be trusted.

If immediate feedback is ever needed, the honest form is a distinct *requested*
state — never reusing the *done* one for it.

## Qt and rclpy each own a thread

```
ROS  -> Qt    a Qt signal, emitted from the ROS callback
Qt   -> ROS   a request queued, drained by a ROS timer
```

Nothing else crosses. Signals are queued onto the GUI thread by construction,
and the queue in the other direction means **every rclpy call happens on an
executor thread**. Calling into rclpy from Qt appears to work and then wedges
the node under load — the same failure that has cost this project two
afternoons already.

## What it reads

| Topic | For |
|-------|-----|
| `/system_state` | Everything in the header, the alarm, the permissions. |
| `/ui/event_log` | The log panel. Six nodes publish here. |

**It can say "I do not know."** `/system_state` is republished on a heartbeat
precisely so its absence is detectable; after `state_timeout` the header says so
rather than leaving the last message on screen. Showing IDLE because nothing
arrived would be the screen inventing the safest-looking answer it has.

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `action_service` | `/input_router/ui_action` | The door. |
| `restart_command` | `""` | What "restart the layer" runs. Empty hides the button. |
| `state_timeout` | 3.0 | Silence before the header admits it does not know. |
| `language` | `es` | Which language it OPENS in. `es` or `en`. |
| `translate_service` | `/sim_translator/translate` | Who renders what other nodes said. Absent is fine. |
| `screenshot_path` | `""` | Photograph the window there and quit. For the docs. |
| `screenshot_delay` | 6.0 | How long to let the system fill it in first. |

**`screenshot_path` is how the figures in the documentation are made**, and how
the layout gets checked on a machine with no capture tool — installing one to
look at our own window would be out of proportion. Empty means it never fires.

**`restart_command` is empty by default on purpose.** An installation that has
not said how it restarts itself should not be guessed at, and a button that runs
the wrong thing is worse than no button.

## Two languages

Every visible string lives in `textos.py`, keyed, with a column per language.
**None is written in a widget.** Each widget that shows text implements
`retraducir()`, and the ones painted from state keep the last message they were
given so they can paint it again in the other language -- a panel that goes
blank on a language change is a panel that quietly stopped reporting.

`language` picks the one it opens with (`ARM_LANG` in the launcher feeds it);
the menu switches it live, with the window already full.

**What the other nodes say goes through `sim_translator`.** Their lines arrive
as finished text -- `status_message`, `alarm_detail`, `alarm_action`, and every
line on `/ui/event_log` -- so this program cannot write them, only ask. The
bridge keeps the **original** of each one, asks for a rendering, and caches it
per language; `/system_state` repeats the same handful of sentences on its
heartbeat, so in the steady state that costs nothing.

The originals are what get stored, never what was shown. That is what lets a
language change redraw the backlog too, instead of leaving half the log pane in
the previous language.

**If the translator is not running**, those lines show as they arrived, and
nothing here reports a problem: it is the same screen you would have had with no
translator at all. Nothing waits on it — a translation is a nicety, and the
window paints whether one arrives or not.

Its own lines travel to the pane as a **key and arguments, never as text**, so
they are redrafted on a switch instead of freezing in the language they happened
in.

Qt's own machinery (`.ts`/`.qm` via `pylupdate5`/`lrelease`) was not used: it
adds a build step and a **binary** file per language to a repo that holds only
what another machine needs to clone and run. The cost of the dict is that
nothing extracts strings automatically, so `comprobar()` checks every key has
both languages and the same placeholders in each.

## The layout, and the 3D that is not here yet

Laid out like bCNC: **ribbon tabs** across the top choosing the working context,
a **column of labelled groups** down the left with the state banner at the very
top, the canvas filling the right, and the log along the bottom.

The 3D view will be **RViz, embedded** — so that this is the *same program* on
the bench as in simulation. **Gazebo stays a separate window on purpose**: it is
the stand-in for looking at the real arm, and embedding it would make the
simulator's screen differ from the one that ships.

Worth knowing before designing a layout around it: RViz2 has no clean embeddable
widget the way RViz 1 did. It is a reparented window or nothing.

## Phases

| | |
|---|---|
| **1 — this one** | Shell, state header, alarm banner with its remedy, log, estop |
| 2 | Jog: frame, step, six axes, three rotations, six joints, home |
| 3 | Routes: catalogue, run, transport, progress |
| 4 | Teach and edit |
| 5 | Tool, and the pad's bindings tab |
| 6 | Diagnostics: node health, simulated faults |

Phases 1 to 4 are the milestone: with those the GUI replaces the terminal for a
normal session.

## If you are extending this

**To add a tab**: build the widget and `_ribbon.addTab(...)`, then add its
title to `retraducir()`. Fill it from `_on_state` or from a new subscription —
never from a button handler.

**To add any visible string**: give it a key in `textos.py` with both languages,
and read it through `t("clave")`. A literal in a widget is a string that stays
Spanish in English and that nothing will catch until somebody switches.

**To add a command**: it must already exist in `input_router`'s vocabulary. If
it does not, add it *there*. Calling `mode_manager` or `motion_controller` from
here would put a second hand on the arm with nothing arbitrating between them,
which is the one thing that must not happen.

**Do not cache system state.** Every copy is a second source of truth, and the
screen will eventually show its copy instead of the machine.
