# sim_gui — EN RETIRADA, se sustituye por `barc_gui` (C++)

**This package is being replaced and must not survive the port.** `barc_gui` is
already the interface `launch_simulator.sh` opens by default; this one only
comes up if you ask for it with `--gui-vieja`. It stays until the last thing
anybody still wants from it has a home in C++, and then it comes out of the
repository. Leaving it in would ship an obsolete, incomplete second GUI that
nobody maintains.

## Why the port

The 3D view cannot be embedded from Python, and it is not for want of trying:

| route | CPU | fps | OpenGL | control of the displays |
|---|---|---|---|---|
| RViz reparented into a Qt widget | — | — | — | window manager takes it back |
| RViz inside Xephyr | ~150 % | 19-21 | **software** | none: it is another process |
| `rviz_common::RenderPanel`, in C++ | **8-12 %** | fluid | hardware | total |

RViz2 has **no Python bindings** — `rviz_common` is C++ and there is nothing in
`site-packages` — so the only route left from Python was reparenting its X
window, and a healthy window manager pulls it straight back into its own frame.
It appeared to work for an afternoon because mutter was broken that day.

The nested-X-server route does embed, but loses hardware acceleration.

The C++ route was measured with a throwaway probe: it compiled against Jazzy's
installed `rviz_common` first try, ran at 8-12 %, and gives control over the
displays themselves — the TF tree can be switched off from our own checkbox,
which is impossible while RViz is a black box in another process.

## What carries over, and what does not

**The architecture is settled and does not change with the language**: it
reports rather than echoes, it commands only through `input_router`, the stop is
global and never disabled, alarms are counted from the system's own list, the
name comes from `deployment`, and every visible string lives in one table.

**Nothing in the workspace tests this package**, and nothing new should: the
only checks that ever reached inside it were the ones on the string table, and
they have been ported. They are now `barc_gui/test/test_textos.cpp` and
`barc_gui/test/test_claves.cpp`, which is where a fix to either belongs. The
pair also catches what the Python one never looked for: a key the code asks for
and the table does not have compiles, runs, and paints `<lienzo_aparte?>` in the
window for days — which is how that check came to exist.

What is left here is `textos.py`'s own `comprobar()` at the bottom of the file.
**Nothing calls it** — it is the original of the check that now lives in
`barc_gui`, and it goes out with the package.

---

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
| `/ui/event_log` | The log panel. Every node that acts publishes here — seven of them today; the GUIs only read. |
| `/node_heartbeat` | Who is alive, behind the advanced toggle. **Shown, never judged.** |
| `/active_alarms` | Every condition standing, for the count and the bubble. |
| `/joint_states` | The joint readout. **Position only** — see below. |
| TF | The TCP readout, `base_frame` to `tcp_frame`. |

**What Status shows, and what it deliberately does not.** The tab answers "how
is the arm", not "where do I want to send it". So the TCP readout is one line in
machine coordinates, and choosing a reference frame or a coordinate system
belongs to the movement menu — the panel that will use them. Having the
selectors here invited changing them by accident, and every number beside them
then meant something else with nothing announcing it.

There is no activity panel either. `mode_manager` **derives** the mode from the
activity — `ACTIVITY_JOG` becomes `MODE_JOG`, `GOAL` becomes `MOVE`, `ROUTE`
becomes `AUTO` — so it was the same fact written twice, and `status_message`
already carries the detail under the banner.

**The joints carry their encoder's state**, because on the real arm a single one
can come loose. **"ok" in grey means the arm has reported nothing about that
joint** — not that anything was verified. A green tick there would claim a check
that does not exist.

And today the arm can only speak about **one** joint at a time: `/arm_fault`
carries one fault, not a list, cleared by `FAULT_NONE`. This screen shows
exactly that and no more. When the firmware is written, per-joint health
deserves a message of its own — this panel is already asking for it.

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
| `deployment` | `""` | `sim` names the program **BARC Sim**; anything else names it **BARC**. |
| `arm_network` | `BrazoNet` | The arm's network, so the window can say what to connect to. |
| `stop_command` | `""` | What "close the whole system" runs. Empty offers nothing. |
| `stop_gui_command` | `""` | What "this window only" runs. |
| `rviz_config` | the packaged `barc.rviz` | The 3D view. Missing or empty leaves the placeholder. |
| `embed_rviz` | true | Whether to bring RViz up at all. |
| `translate_service` | `/barc_translator/translate` | Who renders what other nodes said. Absent is fine. |
| `screenshot_path` | `""` | Photograph the window there and quit. For the docs. |
| `screenshot_delay` | 6.0 | How long to let the system fill it in first. |
| `base_frame` | `base_link` | What the TCP readout is measured **from**. |
| `tcp_frame` | `end_efector` | And **to**. A parameter because the day a gripper arrives, the tip moves. |
| `readout_rate` | 10.0 | Hz. Joints arrive far faster; a label repainted at that rate is not read, only felt. |
| `heartbeat_timeout` | 4.0 | Silence before a node is shown as absent. Shown, not alarmed on. |

## No link is a normal state on the bench, and it says what to do

In simulation the link only drops if Gazebo dies. On the real arm, starting with
no link is the ordinary case: the machine has not joined the arm's network yet.
It needs no action beyond connecting and waiting.

**The blocking is not this window's job and never was.** `mode_manager` stops
authorising motion the moment `/link_ok` goes stale, so by the time the operator
looks, nothing is permitted. What was missing was not a lock, it was an
instruction — so the panel says how to fix it, in a box that appears only while
the link is down. Permanent connection instructions are noise 99 % of the time
and stop being read for the 1 % that matters.

**What it says depends on `deployment`.** In the simulator a dead link means
Gazebo went away, and sending the operator to look for a WiFi there is sending
them after something that does not exist.

`arm_network` is a parameter because the name of a network is a fact about the
installation, not about the program. It is interpolated into a sentence that
still translates.

**One machine at a time.** The link assumes nothing else is driving the arm.
There is no arbitration between two computers holding the same connection, and
none is planned for the prototype: it is a fragile link that has been tested and
works, and the assumption is that nobody starts a second one. If that ever stops
being true, the place to fix it is the arm, not this window.

**The name is a parameter, not a constant.** This same program is the one that
goes to the bench, so writing "simulator" into the code would tie it to half its
useful life. The launcher passes `deployment:=sim`; the bench launcher will pass
nothing. Neither name is translated — a translated name is a different name.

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

**What the other nodes say goes through `barc_translator`.** Their lines arrive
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

## The layout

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

The canvas takes everything to the right: RViz lives there.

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

## The 3D view: RViz2, in a window beside this one

**It is not embedded, and the placeholder says so** instead of faking a
container that never fills. `Lienzo` launches `rviz2 -d <config>` next to the
window and owns the process; the canvas keeps the grey panel and a line saying
the view is elsewhere. Pretending otherwise would leave an operator waiting for
a picture in a frame that was never going to draw one.

The three routes and what each cost are the table at the top of this file. The
one that got tried longest was reparenting the X window — `QWindow.fromWinId`
plus `createWindowContainer` — and a healthy window manager pulls it straight
back out.

**A screenshot cannot tell you whether that worked, which is why the wrong
answer lasted an afternoon.** `widget.grab()` paints only what Qt paints, and an
embedded X window draws natively, so the container photographs blank whether the
embedding took or not. The check with any meaning is the X window tree, read
while the session is healthy — not an image of the frame.

Getting the view genuinely inside the frame is what the C++ port is for; in
`barc_gui` it is an `rviz_common::RenderPanel` and there is no second window.

**Why RViz and not the Gazebo window.** This is the same view on the bench.
Gazebo is the stand-in for looking at the real arm and does not exist there;
embedding it would make the simulator's screen differ from the one that ships.

**The config only looks.** `config/barc.rviz` carries Grid, RobotModel and TF,
and its only tool is `MoveCamera`. No MotionPlanning panel, no Interact, no goal
poses. That is not about saving space: an RViz that could command would be a
second hand on the arm with nothing arbitrating between them, which is the one
thing this system is built to avoid.

**If RViz does not come up** — not installed, `embed_rviz` false, or the config
file missing — nothing is reported and the window works exactly as before.
Looking at the arm is a convenience; the state and the stop do not depend on it.

**It is released on every exit path.** `closeEvent` covers the X and File →
Quit, but not `app.quit()` — which is how the screenshot mode leaves — so the
release hangs off `aboutToQuit`. Without that, an orphan RViz stayed alive with
nowhere to draw itself.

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

## Closing is two different things, so it asks

The X and File → Quit both end in `close()`, so both meet the same question.
One door: two behaviours depending on which way you left is how you end up with
one path that asks and one that does not.

| | |
|---|---|
| **The whole system** | Gazebo, MoveIt and every node. The usual thing when you have finished working. |
| **This window only** | The arm and the rest keep running. The translator goes too — today it serves nothing else. |

Closing everything is what you normally mean, so it is the option presented
first. **The keyboard focus starts on Cancel** anyway: the usual choice being
the usual choice does not mean an Enter aimed at something else should shut a
system down.

**If the arm is running**, the dialog says so. It does not refuse — wanting to
close *because* something is running is a legitimate reason — but closing on top
of a movement in progress should not happen by not noticing.

**With no `stop_command` configured, nothing is asked**: the window closes and
that is all. An installation that has not said how it shuts down should not be
guessed at, exactly as with `restart_command`.

## Why shutting down is a script and not a node

The obvious idea is to ask `system_watchdog` — it already knows which nodes
there should be. It is the wrong home, for three reasons.

**It would make the observer an actor.** Today its only action is raising an
alarm through `mode_manager`; it never touches a process. A bug in the watching
logic currently costs a false alarm, not a dead system.

**It could not do it anyway.** It knows node *names*, from heartbeats — not
PIDs. Killing them means `pkill` by pattern from inside a node, which is the
operation that has already taken down an SSH session and the watchdog itself
when a pattern matched its own parameter list.

**Something already does it, and it is tested.** `stop.sh` knows the exact
patterns, kills in order (peripherals, then the application layer, then MoveIt,
then Gazebo), checks nothing survived, and stops the daemon.

**And neither "only the registered nodes" nor "everything".** Gazebo,
`move_group`, `robot_state_publisher` and the `ros_gz` bridge do not heartbeat,
so the registered ones are not enough; and a broad pattern on a bench that may
be running a micro-ROS agent takes down what it should not. What `stop.sh` has
is the right answer: **an explicit list of what this project starts.** The
invariant worth keeping is that what the launcher brings up is what `stop.sh`
brings down.

**The script is launched detached** (`start_new_session`). Without it, a script
whose first job is to kill its own parent dies halfway through doing it.

## It stopped at phase one

Shell, state header, alarm banner with its remedy, log and estop — and one
ribbon tab, Estado (`main_window.py`, the single `addTab`). Jog, routes, teach,
tool and diagnostics were the phases after it, and they are being built in
`barc_gui` instead; that package's README carries the current list and says
which panels are still placeholders.

**So nothing new is added here.** A panel written in this window is a panel
written twice, and the second copy is the one nobody remembers to change.

## If you are extending something in here anyway

Only for a fix to what already exists — the rules below are what the port kept,
so breaking one here breaks the same thing there.

**Nothing is painted from a button handler.** Fill a widget from `_on_state` or
from a subscription; pressing a button changes nothing on screen.

**To add any visible string**: give it a key in `textos.py` with both languages,
and read it through `t("clave")`. A literal in a widget is a string that stays
Spanish in English and that nothing will catch until somebody switches.

**Every command goes through `input_router`'s vocabulary.** Calling
`mode_manager` or `motion_controller` from here would put a second hand on the
arm with nothing arbitrating between them, which is the one thing that must not
happen.

**Do not cache system state.** Every copy is a second source of truth, and the
screen will eventually show its copy instead of the machine.
