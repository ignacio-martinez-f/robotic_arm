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
| `/system_state` | The mode, the alarm, the permissions, the link, the working frame. |
| `/ui/event_log` | The log panel. Six nodes publish here. |
| `/node_heartbeat` | Who is alive, behind the advanced toggle. **Shown, never judged.** |
| `/execution_state` | What the arm is doing right now. |
| `/active_alarms` | Every condition standing, for the count and the bubble. |
| `/joint_states` | The joint readout. **Position only** — see below. |
| TF | The TCP readout, `base_frame` to `tcp_frame`. |

**Position only, never velocity or effort.** Gazebo publishes all three because
it knows all three; the real arm can report none but the first. A panel that
fills up in simulation and shows dashes on the bench is a panel that was
designed against the simulator instead of against the machine.

**The TCP comes from TF, not from arithmetic here.** The number on the screen
then comes out of the same transform the planner used, so the two cannot
disagree about where the arm is.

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
| `base_frame` | `base_link` | What the TCP readout is measured **from**. |
| `tcp_frame` | `end_efector` | And **to**. A parameter because the day a gripper arrives, the tip moves. |
| `readout_rate` | 10.0 | Hz. Joints arrive far faster; a label repainted at that rate is not read, only felt. |
| `heartbeat_timeout` | 4.0 | Silence before a node is shown as absent. Shown, not alarmed on. |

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

Laid out like bCNC. Everything the operator touches is one column, at one width,
and it is two pieces separated by a rule:

```
ribbon      pestanas de contexto, y SU CONTENIDO SE DESPLAZA
------------------------------------------------------------
HOME  PONER CERO      permanentes: ni cambian de pestana
PARO DE EMERGENCIA    ni se desplazan con el scroll
registro
comando
```

The canvas takes everything to the right.

**The tab content scrolls; the window does not grow.** Without that, a panel
appearing — an alarm, another readout — stretches the window, and the window
ends up off the edge of the screen exactly when something has gone wrong, which
is the worst possible moment to be chasing borders. The window decides its size;
its content does not.

**Everything below the rule is permanent**, and the stop is the reason. A stop
you have to scroll to, or change tabs to reach, is not a stop. Once that block
exists, HOME, the log and the command line belong in it too: they are orders to
the machine, not to whichever context you happen to be looking at.

**The command line reaches the whole vocabulary** without waiting for the panel
that will one day wrap it: typing `goto ruta/p1` is the button that does not
exist yet. It neither completes nor validates — the list of what exists belongs
to `input_router`, and a second copy here would go stale in silence, offering a
withdrawn order or hiding a new one. What you type is sent as it is, and if it
does not exist the reason lands in the log. Up and down walk the history.

## Alarms: a count that is always there, and the detail on demand

The alarm box **occupies the same space whether or not there is anything to
say**: nothing, a number, and a colour. Its background when there are none,
yellow when everything standing is a notice, red when something is blocking, and
darker red when a fault wants power cut — that last one is not "red like a
refused route", and colouring it the same would say it was.

Clicking opens a **non-modal** window with the code, the cause, the detail and
the remedy for each one, scrollable, and it refreshes itself while it is open.

**Non-modal is not a preference.** A modal dialog — or one with `Qt.Popup`,
which grabs the mouse — eats the first click it is given: the operator would
press the stop and only manage to close the alarm window. A stop that takes two
clicks is not a stop.

**The mode banner shows the code of the blocking one** (`ALARMA:7`) and opens
the same window with just that alarm. In `ALARM` the question stops being "what
is it doing" and becomes "which one", and the others — if there are others — are
in their own box: "why will it not move" and "what else is going on" are
different questions.

The count comes from `/active_alarms`, which the watchdog publishes with **every
condition it can see**, not only the one it raised. Counting what this window
happened to have seen would make the number its own opinion, and two screens
would disagree about how many alarms a machine has.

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
