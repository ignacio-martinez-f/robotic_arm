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
  answer, and that is where a refusal from further in (a release refused, a goal
  with no solution) shows.
- **`refused: <reason>`** is a refusal from `input_router` itself, with its
  reason. Exit code 1.
- **`input_router is not answering`**: BARC is not up. Exit code 3.

Exit codes: `0` accepted or done, `1` refused, `2` bad arguments, `3` BARC not
up.

### The script's own commands

| Command | What it does | Example |
|---------|--------------|---------|
| `help` (or no command) | lists every command: the script's own, then `input_router`'s actions by group, each with how it is written and one line of what it does | `./barc_cmd.sh help` |
| `help <topic>` | one topic's commands, each with how it is written and what it does. The topics are the catalogue's groups: `safety`, `spaces`, `motion`, `routines`, `teaching`, `editing`, `cursor`, `tools`, `port`, and `terminal` for this script's own; the whole list ends naming them | `./barc_cmd.sh help motion` |
| `help <command>` | one command in full: how it is written, its topic, what it does and an example | `./barc_cmd.sh help run_routine` |
| `help <word>...` | a search: every command whose name, keywords or summary hold every word given, in English or Spanish and without accents, names that start with it first | `./barc_cmd.sh help pinza` |
| `help ... --es` | any of the above in Spanish; `--en` (the default) in English. Goes after `help`, before or after the rest. Exit code 2 when nothing is found | `./barc_cmd.sh help cero --es` |
| `status` | the mode (and the base mode under it), the stop and the alarm if there is one, the port and its phase, the routine in progress (action N of M, its kind and steps, progress and time, lap; with logic, what it waits for and its signals and variables), and whether the interface and the pad are on | `./barc_cmd.sh status` |
| `gui` (or `gui on`) | opens the interface on the running system, on this machine's screen, with the same parameters the launcher gives it; says so if it is already open | `./barc_cmd.sh gui` |
| `gui off` | closes the interface and leaves the rest of the system up. Closing the interface's window instead stops the whole system | `./barc_cmd.sh gui off` |
| `pad on` | switches the pad on (`gamepad.sh start`); if no pad is plugged in it says so, starts the driver anyway (it takes the pad when it appears) and writes the line to `/tmp/arm_launch.log` | `./barc_cmd.sh pad on` |
| `pad off` | switches the pad off (`gamepad.sh stop`), announcing it to the watchdog first, so it raises no alarm | `./barc_cmd.sh pad off` |
| `pad status` | says whether the pad is on, and whether a pad is plugged in | `./barc_cmd.sh pad status` |

`help` works with BARC down and nothing sourced: it reads the **command
catalogue** of this tree's sources (see below). An example of `help <command>`:

```
$ ./barc_cmd.sh help move
move  (Moving)
  usage:   move cart:x,y,z[;rpy:r,p,y][;lin|ptp]
  go to a point written in mm (and degrees), in the active frame and work space
  example: barc_cmd.sh move "cart:250,0,300;lin"
```

An example of `status` with a routine running:

```
mode:    AUTO (base IDLE) -- AUTO: demo
port:    SIM, phase CONNECTED
routine:   demo, PLAYING, action 1 of 1 (move, steps 1-2), 42 %, 1.8 s, lap 2
peripherals: interface off, pad off
```

With a routine with logic, two more lines: what it waits for, and its
signals and variables (`/routine_values`; `?` is a value it does not know,
`(out)` an output, `(var)` a variable):

```
routine:   deadman_example, PAUSED, action 3 of 7 (move, steps 3-4), 0 %, 0.0 s, lap 1
waiting:   deadman
values:    deadman=false, lamp (out)=true, laps (var)=0
```

The routine counts **actions**, as the interface does: a run of consecutive
moves, flown as one trajectory, is one action, and a tool action is another.
The percentage is that action's; a tool action has none, only its time.

An interface opened with `gui` on a system started headless is not on the
watchdog's list of optional nodes (the launcher did not ask for it), so it is
not watched: closing it raises nothing, and neither does a crash of it.

### `input_router`'s actions

This is the whole vocabulary: each is a method `_act_<name>` of
`input_router` (`projects/barc/ros2_ws/src/barc_input_router/barc_input_router/input_router_node.py`).
Units are the operator's: mm and degrees.

**The command catalogue.** How each command is written and one line of what it
does, in English and Spanish, are in one file,
`projects/barc/ros2_ws/src/barc_input_router/config/commands.yaml`, which every
console reads for its help: `barc_cmd.sh help` here, `/help` in the
interface's command box, and any console to come. It has three sections:

| Section | What it holds | Who shows it |
|---------|---------------|--------------|
| `door` | `input_router`'s actions, one per `_act_<name>` method | every console |
| `gui` | the interface's own `/` commands (`/help`, `/status`, `/pad`, `/gui_off`, `/clear`, `/clear_point_N`) | the interface |
| `terminal` | this script's own commands (`help`, `status`, `gui`, `pad`) | `barc_cmd.sh` |

A console shows `door` and its own section only: each console answers its own
commands, even where the names repeat (`/status` and `status`). An entry has
`name`, `group`, `usage` and `summary` (in every language), and optionally
`keywords` (words an operator might type for it, per language: `pinza`,
`cero`) and an `example`; the file's header says what each is. A group is also
a help **topic** (`help <group>`), so no group may be named like a command,
and groups are kept to a handful of commands so a topic reads as one short
list. Tests keep it honest:
`barc_input_router`'s `test_commands.py` fails if an `_act_*` method has no
entry or an entry has no method, and if this guide has no row for one of them;
`barc_gui`'s `test_commands` does the same for the `gui` section against the
commands the window answers. Adding an action is: the method, its entry in the
catalogue, its row here. The tables below are the long version, with every
option.

**Stop and alarms**

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `estop` | none | Latches the emergency stop. With the stop already latched, the same action **releases** it — there is no separate `rearm` — and it is refused while the physical button is pressed. Released, the arm stays **disarmed**, J2, J3 and J5 still holding it (the owner, 2026-11-30); arming it again is `enable` (the rearm). | `./barc_cmd.sh estop` |
| `enable` | none | Arms the arm, and rearms it after a stop or after drivers set by hand (the same protocol): on the real arm only once it is ready to be armed, it turns every driver on (every connection starts DISABLED) and sends it HOME at once: the first HOME goes in joints, unplanned and without the soft limits, from wherever the arm came to rest; from its end the limits hold. Then the tool's `initial` action. | `./barc_cmd.sh enable` |
| `disable` | none | Disarms the arm, from IDLE: takes it to its rest posture (`rest_position`) and then turns its drives off. Before the first HOME it turns them off where the arm is. | `./barc_cmd.sh disable` |
| `set_driver` | `jN:on` or `jN:off`; or `all:on` / `all:off`, every driver (*Energizar todos* / *Desenergizar todos*; off, J2, J3 and J5 go too, so the arm may drop under its own weight). All on by hand is NOT armed: the arm holds its pose and accepts no motion; zeros and control-mode changes are allowed | One driver by hand, or all, as the Status tab's Advanced section does: only on the real arm (USB or WiFi), armed or disarmed, with no stop and the arm still. Afterwards the arm is disarmed with that mask and refuses every motion until `enable` (the rearm: every driver on, HOME first). | `./barc_cmd.sh set_driver j3:off` |
| `zero_joint` | `jN` | Joint N's position now becomes its encoder's zero, kept in the board's flash. Allowed whenever the arm is disarmed, also with J2, J3 and J5 holding after a stop or drivers on by hand; refused while it is armed. The firmware's answer goes to the log. | `./barc_cmd.sh zero_joint j2` |
| `control_mode` | `closed:jN[,jN...]` (the joints named), `closed:all` or `closed:none` (every joint open loop) | Each joint's control mode, as the Status tab's Advanced section sets it: the joints named run **closed loop** (a PID on their encoder corrects the steps), every other one **open loop** (the steps alone). Always the whole set: a joint not named goes open loop. The board saves it in its flash and keeps it after a reboot; a joint configured closed runs open loop while its encoder does not read or has no zero. Only on the real arm with a contract 3 firmware, disarmed and still (J2, J3 and J5 holding after a stop count as disarmed); refused while it is armed or moving. The firmware's answer goes to the log. | `./barc_cmd.sh control_mode closed:j1,j2,j3,j5` |
| `estop_button` | `on` or `off`; none toggles it | Presses or releases the **simulated** physical button, so the stop sequence can be shown without an arm: press (the stop; `estop` cannot release it), button up (the stop released, the arm disarmed), arm again (`enable`, the rearm). SIM or no port only; over USB and WiFi it is refused, the button is the arm's. | `./barc_cmd.sh estop_button on` |
| `clear_alarm` | none | Clears the alarm. If its cause is still there, the watchdog raises it again. | `./barc_cmd.sh clear_alarm` |

**Work spaces and frames**

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `set_zero` | axes: `x`, `y`, `z` or a combination, none for all three; then optionally `;rot` (take the TCP's orientation too) and `;space:N` (mark space N, not the active one). Or `at:x,y,z[;rpy:r,p,y][;space:N]`: the zero from BPos numbers in mm and degrees | Marks the zero of a work space where the tip is, on those axes only, or where the numbers say. | `./barc_cmd.sh set_zero xy` |
| `set_work_space` | `tcp` (also `abs`, `0`), `1`, `2` or `3`, `mpos`, `bpos` | Chooses the work space coordinates are read and written in: the TCP origin, WPos1..3, MPos (goals place the flange) or BPos. Choosing does not mark: that is `set_zero`. | `./barc_cmd.sh set_work_space 1` |
| `work_space_next` | none | Switches to the next work space, round the whole list. | `./barc_cmd.sh work_space_next` |
| `work_space_prev` | none | Switches to the previous work space. | `./barc_cmd.sh work_space_prev` |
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

**Teaching (the session with a draft)**

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `teach_start` | none (a new routine), a routine of the library, or a `file.yaml` | Opens a teaching session over a copy; what is taught goes into a draft. | `./barc_cmd.sh teach_start pick` |
| `teach_resume` | none | Goes on with the session: after a stop, or over a draft left on disk. | `./barc_cmd.sh teach_resume` |
| `teach_finish` | `name[\|folder[\|overwrite[\|description]]]` | Closes the session and keeps the draft as routine `name`, in the library unless a folder is given. A routine already there is replaced only with `overwrite` (or `1`, `true`, `yes`), or if it is the one the session started from; the description says what the routine is for. | `./barc_cmd.sh teach_finish pick` |
| `teach_discard` | none | Closes the session and throws the draft away. | `./barc_cmd.sh teach_discard` |
| `teach_save` | a point name, optional | Saves where the arm is as a new point, after the cursor. | `./barc_cmd.sh teach_save p3` |
| `teach_reteach` | none | Puts where the arm is into the point under the cursor. | `./barc_cmd.sh teach_reteach` |
| `teach_tool` | `action[:value]`, optional; none: the tool's own | Works the tool and writes the step after the cursor, with the value it ran with. | `./barc_cmd.sh teach_tool close` |
| `teach_delete` | none | Deletes the step under the cursor. | `./barc_cmd.sh teach_delete` |
| `teach_move` | `up` or `down` | Moves the step under the cursor one place. | `./barc_cmd.sh teach_move up` |
| `teach_cursor` | `n`, counted from 1 | Puts the cursor on step n. | `./barc_cmd.sh teach_cursor 2` |
| `teach_cursor_next` | none | Moves the cursor to the next step. | `./barc_cmd.sh teach_cursor_next` |
| `teach_cursor_prev` | none | Moves the cursor to the previous step. | `./barc_cmd.sh teach_cursor_prev` |
| `teach_goto` | none | Sends the arm to the point under the cursor. | `./barc_cmd.sh teach_goto` |
| `teach_update` | `motion=PTP\|LIN;speed=0..1;dwell=s;blend=mm;name=x;desc=text`, every part optional | Sets what the point under the cursor is. | `./barc_cmd.sh teach_update "motion=LIN;speed=0.5"` |
| `teach_blend` | `first:last:percent` | Joins steps first..last into one movement: the ends exact, the corners rounded by that percentage of the way to the nearer point (45 at most); `0` splits them. | `./barc_cmd.sh teach_blend 2:5:20` |
| `teach_step_next` | none | Rehearses: moves the cursor on and does that step (goes to the point, or works the tool). | `./barc_cmd.sh teach_step_next` |
| `teach_step_prev` | none | Rehearses backwards: moves the cursor back and goes to that point. | `./barc_cmd.sh teach_step_prev` |

`teach_toggle` and `save_point`, in the table above, are the old way, writing
straight into the routine; the session is the one to prefer.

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
| `tool` | `action[:value]`, optional; none: the tool's own, chosen by `tool_manager` | Works the fitted tool by hand; the actions are the tool's own, e.g. `open` and `close` for the gripper, or `close_to:22` for one that takes a value (in its unit; without it, its default). | `./barc_cmd.sh tool open` |
| `set_tool` | a tool's name; none removes it | Fits a tool from the library, in IDLE only, which moves the working point every routine was taught against. | `./barc_cmd.sh set_tool ar4_gripper` |
| `tool_set` | `channel=value`, in the channel's unit | One channel of the fitted tool by hand: an output (`true`/`false` for a digital one), or, simulated, an input forced. Like `tool`, allowed with the stop latched: the stop stops the tool (each output's `on_estop`) but does not lock it, so the gripper can be opened from BARC; without BARC or the CAN bus only E1+E6 (the node's safe mode). Changing the tool (`set_tool`) is not. | `./barc_cmd.sh tool_set pump=50` |
| `tool_save` | `name[\|previous]`, a newline, then the sheet's YAML | Saves a sheet of the tool library, renaming `previous` if given: what the Tool tab's editor sends. | — |
| `tool_delete` | a sheet's name | Deletes a sheet of the tool library; not the fitted one. | `./barc_cmd.sh tool_delete old_gripper` |
| `tool_save_action` | an action's name | Adds an action to the fitted tool: its outputs as they are now. | `./barc_cmd.sh tool_save_action half_open` |

**The port and the simulator**

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `connect` | `sim`, `usb` or `wifi`, then optionally its option: a world, a serial device, the arm's network | Opens a port. `link_manager` refuses a port already open or one this machine cannot offer, and says why. | `./barc_cmd.sh connect sim arm_world_cubo.sdf` |
| `disconnect` | none | Closes the port that is open. Refused while the arm is moving. | `./barc_cmd.sh disconnect` |
| `rescan` | `sim`, `usb` or `wifi`; `sim` by default | Looks again at what a port offers: the worlds, the serial devices, the network. | `./barc_cmd.sh rescan usb` |
| `reset_world` | none | Simulator only: leaves the world as its file says (the loose objects back in place and at rest, whatever was added by hand removed), without restarting the simulation. | `./barc_cmd.sh reset_world` |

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
