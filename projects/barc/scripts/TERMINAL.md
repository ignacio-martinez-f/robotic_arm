# BARC from a terminal

Everything the interface does to the arm, it asks of `input_router` through
one service, `/input_router/ui_action`. A terminal can ask the same way, so
BARC runs perfectly well with no screen at all: over ssh, on a machine with no
monitor, or from a script. This guide is the whole of it — how to start it,
how to stop it, and every order with its arguments and an example.

Three scripts, all in this folder:

| Script | What it is for |
|--------|----------------|
| `barc_headless.sh` | start BARC with no interface and no pad, open a port and wait for CONNECTED |
| `barc_cmd.sh` | give orders to a running BARC, read its state, open the interface or switch the pad |
| `stop.sh` | bring the whole of BARC down |

The examples are written from this folder (`./barc_cmd.sh ...`); with the full
path they work from anywhere.

## Starting it

```bash
./barc_headless.sh sim                    # the simulator, world arm_world.sdf
./barc_headless.sh sim arm_world_cubo.sdf # the simulator, another world
./barc_headless.sh usb                    # the real arm over USB, first device of a known chip
./barc_headless.sh usb /dev/serial/by-id/usb-1a86_USB_Single_Serial_<serial>-if00
./barc_headless.sh wifi                   # the real arm over WiFi (this machine on the arm's network)
```

**The port is required.** With no interface there is no link panel to choose
one from later, so without it the script prints how it is called and exits
with code 1.

It runs `launch_barc.sh --none --port <port>` detached from the terminal — the
same launcher the desktop icon runs, with no peripherals — and waits for the
link to reach CONNECTED, printing each node the launcher starts and each step
`link_manager` publishes on `/link_state`:

```
== starting BARC with no interface or pad, port sim
   == mode_manager
   == watchdog  (core: [...]; optional: [routine_manager,tool_manager]; on demand: [gamepad_driver])
   == link_manager (opens sim)
   link: SIM, CONNECTING: starting Gazebo
   == tool_manager
   link: SIM, CONNECTING: move_action up, waiting for the controllers
   == routine_manager
   == input_router
   == motion_controller
   All up; connecting via sim.
   link: SIM, CONNECTING: setting the clock of the motion nodes
   link: SIM, CONNECTED

CONNECTED via SIM after 31 s.
```

Then the prompt comes back and orders can be given. Exit codes: `0` connected,
`1` bad arguments or it did not connect (the reason is printed: a port this
machine cannot offer, `link_manager` giving up, or no CONNECTED after 180 s),
`2` BARC was already up and nothing was started — to open a port on it, use
`barc_cmd.sh connect`.

The launcher's own output (its roll call, and the watchdog's lines) is in
`/tmp/barc_headless.log`; the nodes write to `/tmp/arm_launch.log` as always.

## Stopping it

```bash
./stop.sh
```

The same as for any other way of starting BARC: every node, the simulator or
the real arm's stack, checked at the end. Started headless, the launcher has no
terminal whose Ctrl+C would close it, so `stop.sh` is the way down.

**`barc_cmd.sh stop` is not this.** `stop` is one of `input_router`'s actions:
it stops the routine or goal in progress and leaves BARC running.

To see what is up at any moment, starting nothing:

```bash
./launch_barc.sh --status
```

## Giving orders: `barc_cmd.sh`

```bash
./barc_cmd.sh <action> [argument...]
```

Everything after the action is its argument, joined by spaces. The answer is
`input_router`'s:

```
$ ./barc_cmd.sh run_routine demo
accepted: routine 'demo'
   log [mode_manager] INFO: IDLE -> AUTO
   log [input_router] INFO: routine 'demo' started
$ ./barc_cmd.sh jog +z
refused: the arm is busy with a routine
$ ./barc_cmd.sh pause
accepted: requested
   log [input_router] WARN: playback refused: nothing is running
```

(The last one arrived when the routine had already finished: `input_router`
accepted the pause and `motion_controller`, behind it, had nothing to pause.)

- **`accepted: ...`** means the request passed every check `input_router` can
  make on its own — the mode allows it, a port is open, an arm answers behind
  it — and was sent on. It is not yet a result: the lines the nodes write to
  `/ui/event_log` during the next second and a half are printed below the
  answer, and that is where a refusal from further in (a rearm refused, a goal
  with no solution) shows.
- **`refused: <reason>`** is a refusal from `input_router` itself, with its
  reason. Exit code 1.
- **`input_router is not answering`**: BARC is not up. Exit code 3.

Exit codes: `0` accepted or done, `1` refused, `2` bad arguments, `3` BARC not
up.

### The script's own commands

| Command | What it does | Example |
|---------|--------------|---------|
| `help` (or no command) | lists everything below, with `input_router`'s actions read from its code | `./barc_cmd.sh help` |
| `status` | the mode (and the base mode under it), the stop and the alarm if there is one, the port and its phase, the routine in progress (action N of M, its kind and steps, progress and time, lap), and whether the interface and the pad are on | `./barc_cmd.sh status` |
| `gui` (or `gui on`) | opens the interface on the running system, on this machine's screen, with the same parameters the launcher gives it; says so if it is already open | `./barc_cmd.sh gui` |
| `gui off` | closes the interface and leaves the rest of the system up. Closing the interface's window instead stops the whole system | `./barc_cmd.sh gui off` |
| `pad on` | switches the pad on (`gamepad.sh start`); if no pad is plugged in it says so, starts the driver anyway (it takes the pad when it appears) and writes the line to `/tmp/arm_launch.log` | `./barc_cmd.sh pad on` |
| `pad off` | switches the pad off (`gamepad.sh stop`), announcing it to the watchdog first, so it raises no alarm | `./barc_cmd.sh pad off` |
| `pad status` | says whether the pad is on, and whether a pad is plugged in | `./barc_cmd.sh pad status` |

An example of `status` with a routine running:

```
mode:    AUTO (base IDLE) -- AUTO: demo
port:    SIM, phase CONNECTED
routine:   demo, PLAYING, action 1 of 1 (move, steps 1-2), 42 %, 1.8 s, lap 2
peripherals: interface off, pad off
```

The routine counts **actions**, as the interface does: a run of consecutive
moves, flown as one trajectory, is one action, and a tool action is another.
The percentage is that action's; a tool action has none, only its time.

An interface opened with `gui` on a system started headless is not on the
watchdog's list of optional nodes (the launcher did not ask for it), so it is
not watched: closing it raises nothing, and neither does a crash of it.

### `input_router`'s actions

This is the whole vocabulary: each is a method `_act_<name>` of
`input_router` (`projects/barc/ros2_ws/src/barc_input_router/barc_input_router/input_router_node.py`),
and `barc_cmd.sh help` lists them from there. Units are the operator's: mm and
degrees.

**Stop and alarms**

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `estop` | none | Latches the emergency stop. With the stop already latched, the same action **rearms** — there is no separate `rearm` — and it is refused while the physical button is pressed. | `./barc_cmd.sh estop` |
| `estop_button` | `on` or `off`; none toggles it | Presses or releases the **simulated** physical button, so the stop sequence can be shown without an arm: press, rearm refused, release, rearm. SIM or no port only; over USB and WiFi it is refused, the button is the arm's. | `./barc_cmd.sh estop_button on` |
| `clear_alarm` | none | Clears the alarm. If its cause is still there, the watchdog raises it again. | `./barc_cmd.sh clear_alarm` |

**Work spaces and frames**

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `set_zero` | axes: `x`, `y`, `z` or a combination; none for all three | Marks the zero of the active work space where the tip is, on those axes only. | `./barc_cmd.sh set_zero xy` |
| `set_work_space` | `abs`, `1`, `2` or `3` | Chooses the work space coordinates are read and written in. Choosing does not mark: that is `set_zero`. | `./barc_cmd.sh set_work_space 1` |
| `clear_zero` | none | Forgets the zero of the active work space (refused in `abs`, which has none). | `./barc_cmd.sh clear_zero` |
| `frame_next` | none | Switches the reference frame between `base_link` and `tcp`, the fitted tool's working point. | `./barc_cmd.sh frame_next` |
| `set_frame` | the frame's name | Chooses the reference frame by name. | `./barc_cmd.sh set_frame base_link` |

**Teaching and routines**

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `teach_toggle` | a routine, optional | Enters TEACH, teaching into that routine if given, or leaves it. | `./barc_cmd.sh teach_toggle pick` |
| `save_point` | none, `routine`, or `routine:point` | In TEACH, saves where the tip is as the next point (`p1`, `p2`...) of the routine being taught, or of `routine`; `routine:point` re-teaches that point. | `./barc_cmd.sh save_point pick:p3` |
| `run_routine` | `routine[:loop[:from[:speed[:accel]]]]` | Runs a stored routine. `loop` (or `1`, `true`, `yes`) repeats it until stopped, `once` (or anything else) runs it once; `from` is the step it starts at, counted from 0; `speed` and `accel` are the scalings 0..1 for the points that set none, 0 for the routine's own. | `./barc_cmd.sh run_routine demo:once:0:0.5:0.2` |
| `routine_edit` | `operation:routine[:point[:extra]]` | Edits a stored routine. Operations: `delete:routine:point`, `move:routine:point:index`, `rename:routine:point:new`, `clear:routine` (keeps it, drops its points), `delete_routine:routine`, `rename_routine:routine:new`. | `./barc_cmd.sh routine_edit rename:pick:p3:base` |
| `set_library` | a folder | Points `routine_manager` at another routine library, creating the folder if it does not exist. | `./barc_cmd.sh set_library ~/routines_test` |
| `play` | none | Resumes the routine or goal that is paused. | `./barc_cmd.sh play` |
| `pause` | none | Pauses the routine or goal in progress. | `./barc_cmd.sh pause` |
| `stop` | none | Stops the routine or goal in progress, now. Not BARC: that is `stop.sh`. | `./barc_cmd.sh stop` |

**Moving**

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `jog` | `<+\|-><axis>[:<amount>]`; axes `x y z` (mm), `rx ry rz` (degrees), `j1`..`j6` (degrees of one joint); `+x+y` moves two linear axes at once | One increment. Without an amount, the jog step (`set_jog_step`). It does not plan: long linear steps are not straight lines, and it warns. | `./barc_cmd.sh jog +z:5` |
| `set_jog_step` | mm, or `deg:<degrees>` | What one jog is worth when no amount is given. | `./barc_cmd.sh set_jog_step deg:2` |
| `joint` | `jN:<degrees>` | Takes one joint to an angle, the other five where they are; refused, with the joint's range, if it is outside. | `./barc_cmd.sh joint j3:45` |
| `home` | none | With the absolute work space, the rest pose, in joint space; with a relative one, that space's zero, keeping the tool's orientation. | `./barc_cmd.sh home` |
| `goto` | `routine/point` | Goes to a taught point. | `./barc_cmd.sh goto pick/p1` |
| `move` | `cart:x,y,z[;rpy:r,p,y][;lin\|ptp]` | Goes to a point written in mm, in the active frame and work space. An empty field is not asked for (`cart:150,,` moves X only); without `rpy:` the tool keeps its orientation; `lin` for a straight line, `ptp` (the default) for the free path. | `./barc_cmd.sh move "cart:250,0,300;lin"` |

**The tool**

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `tool` | the tool's action | Works the fitted tool by hand; the actions are the tool's own, e.g. `open` and `close` for the gripper. | `./barc_cmd.sh tool open` |
| `set_tool` | a tool's name; none removes it | Fits a tool from the library, which moves the working point every routine was taught against. | `./barc_cmd.sh set_tool ar4_gripper` |

**The port**

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `connect` | `sim`, `usb` or `wifi`, then optionally its option: a world, a serial device, the arm's network | Opens a port. `link_manager` refuses a port already open or one this machine cannot offer, and says why. | `./barc_cmd.sh connect sim arm_world_cubo.sdf` |
| `disconnect` | none | Closes the port that is open. Refused while the arm is moving. | `./barc_cmd.sh disconnect` |
| `rescan` | `sim`, `usb` or `wifi`; `sim` by default | Looks again at what a port offers: the worlds, the serial devices, the network. | `./barc_cmd.sh rescan usb` |

Arguments with a `;` need quotes, or the shell takes the `;` as the end of the
command: `./barc_cmd.sh move "cart:250,0,300;lin"`.

## A session, start to end

```bash
./barc_headless.sh sim                    # up and connected
./barc_cmd.sh status                      # IDLE, SIM CONNECTED
./barc_cmd.sh run_routine demo:loop:0:0.3   # accepted: routine 'demo', cycling
./barc_cmd.sh status                      # AUTO, routine demo, action 1 of 1 ...
./barc_cmd.sh jog +z                      # refused: the arm is busy with a routine
./barc_cmd.sh pause                       # accepted
./barc_cmd.sh play                        # accepted
./barc_cmd.sh gui                         # the interface, on the machine's screen
./barc_cmd.sh gui off                     # and closed again, the system still up
./stop.sh                                 # everything down
```

## The same system, other ways in

- **With the interface from the start**: `./launch_barc.sh`, which is what the
  desktop icon runs; the port is chosen in the interface's link panel, or with
  `--port sim` here. Options and details: [README.md](README.md).
- **The pad** is switched on and off from the interface's Utilities menu as well
  as with `barc_cmd.sh pad on|off`; both run `gamepad.sh start|stop`.
