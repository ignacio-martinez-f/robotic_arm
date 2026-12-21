> Spanish version: [../../es/barc/terminal.md](../../es/barc/terminal.md)
> Both files have the same structure; change them together.

# BARC from a terminal

Everything the interface does to the arm, it asks of `input_router` through one
service, `/input_router/ui_action`. A terminal can ask the same way, so BARC runs
with no screen at all: over ssh, on a machine with no monitor, or from a script.
This page is the whole of it: how to start BARC, how to stop it, and every order
with its argument and an example.

Three scripts in `projects/barc/scripts/` do it:

| Script | What it is for |
|--------|----------------|
| `barc_headless.sh` | Start BARC with no interface and no pad, open a port and wait for CONNECTED. |
| `barc_cmd.sh` | Give orders to a running BARC, read its state, open the interface or switch the pad. |
| `stop.sh` | Bring the whole of BARC down. |

The examples are written from that folder (`./barc_cmd.sh ...`). With the full
path they work from anywhere. What each script does inside, and how the launcher
decides what to start, is in [scripts.md](scripts.md). Installing BARC is in
[getting_started.md](getting_started.md); how the nodes fit together is in
[architecture.md](architecture.md); the table of contents of the manual is
[../index.md](../index.md).

## Starting it

```bash
./barc_headless.sh sim                      # the simulator, world arm_world.sdf
./barc_headless.sh sim cube_stacking.sdf    # the simulator, another world
./barc_headless.sh usb                      # the real arm over USB, first device of a known chip
./barc_headless.sh usb /dev/serial/by-id/usb-1a86_USB_Single_Serial_<serial>-if00
./barc_headless.sh wifi                     # the real arm over WiFi (this machine on the arm's network)
```

The worlds of the simulator are the files of `barc_gazebo/worlds/` and of the
`worlds/` folder inside the operator's data folder.

**The port is required.** With no interface there is no link panel to choose one
from later, and a system left with no port can do nothing until someone opens
one. Without a port the script prints how it is called and exits with code 1.

It runs `launch_barc.sh --none --port <port>` detached from the terminal, which
is the same launcher the desktop icon runs, with no peripherals. It then waits
for the link to reach CONNECTED, printing each node the launcher starts and each
step `link_manager` publishes on `/link_state`:

```
== starting BARC with no interface or pad, port sim
   == mode_manager
   == watchdog
   == link_manager (opens sim)
   link: SIM, CONNECTING: ...
   ...
   All up; connecting via sim.
   link: SIM, CONNECTED

CONNECTED via SIM after ... s, and DISABLED:
Enable it:  .../barc_cmd.sh enable   (drives on, the first HOME, the tool's initial)
Orders:     .../barc_cmd.sh help
Stop it:    .../stop.sh
Launcher:   /tmp/barc_headless.log   (nodes: /tmp/arm_launch.log)
```

The detail after each `link:` phase is whatever `link_manager` reports at that
step. When CONNECTED arrives the arm is DISABLED: orders that move it are refused
until `barc_cmd.sh enable` turns the drives on and sends it HOME.

Exit codes of `barc_headless.sh`:

| Code | Meaning |
|------|---------|
| `0` | Connected. |
| `1` | Bad arguments, or it did not connect. The reason is printed: a port this machine cannot offer, `link_manager` giving up (phase FAILED), the launcher ending early, or no CONNECTED after 180 s. |
| `2` | BARC was already up and nothing was started. To open a port on it, use `barc_cmd.sh connect`. |

The launcher's own output (its roll call and the watchdog's lines) is in
`/tmp/barc_headless.log`, which every run empties. The nodes write to
`/tmp/arm_launch.log` as always.

## Stopping it

```bash
./stop.sh
```

This is the same as for any other way of starting BARC: every node, and the
simulator's or the real arm's stack, brought down in order and checked at the
end. Started headless, the launcher has no terminal whose Ctrl+C would close it,
so `stop.sh` is the way down.

**`barc_cmd.sh stop` is not this.** `stop` is one of `input_router`'s actions: it
stops the routine or goal in progress and leaves BARC running.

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
$ ./barc_cmd.sh run_routine stack_cubes
accepted: routine 'stack_cubes'
   log [input_router] INFO: routine 'stack_cubes' started
$ ./barc_cmd.sh jog +z
refused: <the reason>
```

- **`accepted: ...`** means the request passed every check `input_router` can make
  on its own (the mode allows it, a port is open, an arm answers behind it) and
  was sent on. It is not yet a result. The lines the nodes write to
  `/ui/event_log` during the next second and a half are printed below the answer
  with the prefix `log [source] LEVEL:`, and that is where a refusal from further
  in shows (a release refused, a goal with no solution).
- **`refused: <reason>`** is a refusal from `input_router` itself, with its
  reason. Exit code 1.
- **`input_router is not answering: ...`** means BARC is not up. Exit code 3.
  `input_router did not answer in 10 s` is also exit code 3.

Exit codes: `0` accepted or done, `1` refused, `2` bad arguments, `3` BARC not
up.

An action the script has never heard of still goes through: the vocabulary is
`input_router`'s, and it answers for names it does not know.

### The script's own commands

| Command | What it does | Example |
|---------|--------------|---------|
| `help` (or no command) | Lists every command: the script's own, then `input_router`'s actions by topic, each with how it is written and one line of what it does. | `./barc_cmd.sh help` |
| `help <topic>` | One topic's commands, each with how it is written and what it does. The topics are the catalogue's groups: `safety`, `spaces`, `motion`, `routines`, `teaching`, `editing`, `cursor`, `tools`, `port`, and `terminal` for this script's own. The whole list ends by naming them. | `./barc_cmd.sh help motion` |
| `help <command>` | One command in full: how it is written, its topic, what it does and an example. | `./barc_cmd.sh help run_routine` |
| `help <word>` | A search: every command whose name, keywords or summary hold every word given, in English or Spanish and without accents, names that start with the text first. It takes one argument, so quote several words together. | `./barc_cmd.sh help pinza` |
| `help ... --es` | Any of the above in Spanish. `--en` (the default) is English. The flag goes before or after the rest. Exit code 2 when nothing is found. | `./barc_cmd.sh help cero --es` |
| `status` | The mode (and the base mode under it), the stop and the alarm if there is one, the port and its phase, the routine in progress (action N of M, its kind and steps, progress and time, lap; with logic, what it waits for and its signals and variables), and whether the interface and the pad are on. | `./barc_cmd.sh status` |
| `gui` (or `gui on`) | Opens the interface on the running system, on this machine's screen, with the same parameters the launcher gives it. Says so if it is already open, and exits 3 if BARC is not up. | `./barc_cmd.sh gui` |
| `gui off` | Closes the interface and leaves the rest of the system up. Closing the interface's window instead stops the whole system. | `./barc_cmd.sh gui off` |
| `pad on` | Switches the pad on (`gamepad.sh start`). With no pad plugged in it says so, starts the driver anyway (it takes the pad when it appears) and writes the line to `/tmp/arm_launch.log`. | `./barc_cmd.sh pad on` |
| `pad off` | Switches the pad off (`gamepad.sh stop`), announcing it to the watchdog first, so it raises no alarm. | `./barc_cmd.sh pad off` |
| `pad status` | Says whether the pad is on, and whether a pad is plugged in. | `./barc_cmd.sh pad status` |

`help` works with BARC down and nothing sourced: it reads the **command
catalogue** from this tree's sources (see below). An example of
`help <command>`:

```
$ ./barc_cmd.sh help move
move  (Moving)
  usage:   move cart:x,y,z[;rpy:r,p,y][;lin|ptp]
  go to a point written in mm (and degrees), in the active frame and work space
  example: barc_cmd.sh move "cart:250,0,300;lin"
```

`status` prints one block, in this order. With no routine and nothing wrong:

```
mode:    IDLE
port:    SIM, phase CONNECTED
routine:   none in progress
peripherals: interface off, pad off
```

When a stop is latched it adds `stop:    LATCHED` (with `(physical button
pressed)` if the arm's button is the cause), and when there is an alarm it adds
`alarm:   <cause>, <severity>: <detail>`. With a routine playing, the routine line
reads like this:

```
routine:   stack_cubes, PLAYING, action 1 of 4 (move, steps 1-3), 42 %, 1.8 s, lap 1
```

With a routine with logic, two more lines follow: what it waits for, and its
signals and variables (from `/routine_values`; `?` is a value it does not know,
`(out)` an output, `(var)` a variable):

```
waiting:   <signal>
values:    <name>=<value>, <name> (out)=<value>, <name> (var)=<value>
```

The routine counts **actions**, as the interface does: a run of consecutive
moves, flown as one trajectory, is one action, and a tool action is another. The
percentage is that action's. A tool action has none, only its time.

An interface opened with `gui` on a system started headless is not on the
watchdog's list of optional nodes (the launcher did not ask for it), so it is not
watched: closing it raises nothing, and neither does a crash of it.

### `input_router`'s actions

This is the whole vocabulary of the door: each action is a method `_act_<name>`
of `InputRouter`, in the modules of `barc_input_router/`. Units are the
operator's: mm and degrees. The page of the package is
[../packages/barc_input_router.md](../packages/barc_input_router.md).

**The command catalogue.** How each command is written and one line of what it
does, in English and Spanish, are in one file,
`barc_input_router/config/commands.yaml`, which every console reads for its help:
`barc_cmd.sh help` here, `/help` in the interface's command box, and any console
added later. It has three sections:

| Section | What it holds | Who shows it |
|---------|---------------|--------------|
| `door` | `input_router`'s actions, one per `_act_<name>` method. | Every console. |
| `gui` | The interface's own `/` commands (`/help`, `/status`, `/pad`, `/gui_off`, `/clear`, `/clear_point_N`). | The interface. |
| `terminal` | This script's own commands (`help`, `status`, `gui`, `pad`). | `barc_cmd.sh`. |

A console shows `door` and its own section only: each console answers its own
commands, even where the names repeat (`/status` and `status`). An entry has
`name`, `group`, `usage` and `summary` (in every language), and optionally
`keywords` (words an operator might type for it, per language) and an `example`;
the header of the file says what each is. A group is also a help topic
(`help <group>`), so no group may be named like a command, and groups are kept
to a handful of commands so that a topic reads as one short list.

Tests keep it honest. `barc_input_router`'s `test_commands.py` fails if an
`_act_*` method has no entry, if an entry has no method, and if this page has no
table row for one of them. `barc_gui`'s `test_commands` does the same for the
`gui` section against the commands the window answers. Adding an action is: the
method, its entry in the catalogue, its row here. The tables below are the long
version, with every option.

The complete list of names comes from the code and is always current:

```sh
grep -rn 'def _act_' projects/barc/ros2_ws/src/barc_input_router/barc_input_router/
```

Arguments with a `;` need quotes, or the shell takes the `;` as the end of the
command: `./barc_cmd.sh move "cart:250,0,300;lin"`. Arguments with a `|` need
quotes for the same reason.

**Stop and alarms** (topic `safety`)

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `estop` | none | Latches the emergency stop. With the stop already latched, the same action releases it: there is no separate rearm. It is refused while the physical button is pressed. Released, the arm stays disarmed, with J2, J3 and J5 still holding it. Arming it again is `enable`. | `./barc_cmd.sh estop` |
| `enable` | none | Arms the arm, and rearms it after a stop or after drivers set by hand (the same protocol). On the real arm it waits until the arm is ready to be armed, turns every driver on (every connection starts with them off) and sends the arm HOME at once. The first HOME goes in joints, unplanned and without the soft limits, from wherever the arm came to rest; from its end the limits hold. Then the tool's `initial` action runs. | `./barc_cmd.sh enable` |
| `disable` | none | Disarms the arm, from IDLE: takes it to its rest posture (`rest_position`) and then turns its drives off. Before the first HOME it turns them off where the arm is. | `./barc_cmd.sh disable` |
| `set_driver` | `jN:on` or `jN:off`; or `all:on` / `all:off`, every driver. With `all:off`, J2, J3 and J5 go too, so the arm may drop under its own weight. All on by hand is not armed: the arm holds its pose and accepts no motion; zeros and control-mode changes are allowed. | One driver by hand, or all, as the Status tab's Advanced section does: only on the real arm (USB or WiFi), armed or disarmed, with no stop and the arm still. Afterwards the arm is disarmed with that mask and refuses every motion until `enable` (every driver on, HOME first). | `./barc_cmd.sh set_driver j3:off` |
| `zero_joint` | `jN` | Joint N's position now becomes its encoder's zero, kept in the board's flash. Allowed whenever the arm is disarmed, also with J2, J3 and J5 holding after a stop or drivers on by hand. Refused while it is armed. The firmware's answer goes to the log. | `./barc_cmd.sh zero_joint j2` |
| `control_mode` | `closed:jN[,jN...]` (the joints named), `closed:all` or `closed:none` (every joint open loop) | Each joint's control mode, as the Status tab's Advanced section sets it. The joints named run closed loop (a PID on their encoder corrects the steps), every other one open loop (the steps alone). It is always the whole set: a joint not named goes open loop. The board saves it in its flash and keeps it after a reboot. A joint configured closed runs open loop while its encoder does not read or has no zero. Only on the real arm with a contract 3 firmware, disarmed and still (J2, J3 and J5 holding after a stop count as disarmed). Refused while it is armed or moving. The firmware's answer goes to the log. | `./barc_cmd.sh control_mode closed:j1,j2,j3,j5` |
| `estop_button` | `on` or `off`; none toggles it | Presses or releases the simulated physical button, so the stop sequence can be shown without an arm: press (the stop; `estop` cannot release it), button up (the stop released, the arm disarmed), arm again (`enable`). SIM or no port only; over USB and WiFi it is refused, because the button is the arm's. | `./barc_cmd.sh estop_button on` |
| `clear_alarm` | none | Clears the alarm. If its cause is still there, the watchdog raises it again. | `./barc_cmd.sh clear_alarm` |

**Work spaces and frames** (topic `spaces`)

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `set_zero` | Axes: `x`, `y`, `z` or a combination, none for all three; then optionally `;rot` (take the TCP's orientation too) and `;space:N` (mark space N, not the active one). Or `at:x,y,z[;rpy:r,p,y][;space:N]`: the zero from BPos numbers in mm and degrees. | Marks the zero of a work space where the tip is, on those axes only, or where the numbers say. | `./barc_cmd.sh set_zero xy` |
| `set_work_space` | `tcp` (also `abs`, `0`), `1`, `2` or `3`, `mpos`, `bpos` | Chooses the work space coordinates are read and written in: the TCP origin, WPos1..3, MPos (goals place the flange) or BPos. Choosing does not mark: that is `set_zero`. | `./barc_cmd.sh set_work_space 1` |
| `work_space_next` | none | Switches to the next work space, round the whole list. | `./barc_cmd.sh work_space_next` |
| `work_space_prev` | none | Switches to the previous work space. | `./barc_cmd.sh work_space_prev` |
| `clear_zero` | none | Forgets the zero of the active work space (refused in `abs`, which has none). | `./barc_cmd.sh clear_zero` |
| `frame_next` | none | Switches the reference frame between `base_link` and `tcp`, the fitted tool's working point. | `./barc_cmd.sh frame_next` |
| `set_frame` | the frame's name | Chooses the reference frame by name. | `./barc_cmd.sh set_frame base_link` |

**Moving** (topic `motion`)

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `jog` | `<+\|-><axis>[:<amount>]`; axes `x y z` (mm), `rx ry rz` (degrees), `j1`..`j6` (degrees of one joint); `+x+y` moves two linear axes at once | One increment. Without an amount, the jog step (`set_jog_step`). It does not plan: long linear steps are not straight lines, and it warns. | `./barc_cmd.sh jog +z:5` |
| `set_jog_step` | mm, or `deg:<degrees>` | What one jog is worth when no amount is given. | `./barc_cmd.sh set_jog_step deg:2` |
| `joint` | `jN:<degrees>` | Takes one joint to an angle, the other five where they are. Refused, with the joint's range, if the angle is outside it. | `./barc_cmd.sh joint j3:45` |
| `home` | none | With the absolute work space, the rest pose, in joint space. With a relative one, that space's zero, keeping the tool's orientation. | `./barc_cmd.sh home` |
| `goto` | `routine/point` | Goes to a taught point. | `./barc_cmd.sh goto pick/p1` |
| `move` | `cart:x,y,z[;rpy:r,p,y][;lin\|ptp]` | Goes to a point written in mm, in the active frame and work space. An empty field is not asked for (`cart:150,,` moves X only). Without `rpy:` the tool keeps its orientation. `lin` is a straight line, `ptp` (the default) the free path. | `./barc_cmd.sh move "cart:250,0,300;lin"` |

**Routines** (topic `routines`)

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `run_routine` | `routine[:loop[:from[:speed[:accel]]]]` | Runs a stored routine. `loop` (or `1`, `true`, `yes`) repeats it until stopped, anything else runs it once (`once` by convention). `from` is the step it starts at, counted from 0. `speed` and `accel` are scalings in (0, 1] for the points that set none; 0 or left out keeps the routine's own. | `./barc_cmd.sh run_routine stack_cubes:once:0:0.5:0.2` |
| `routine_edit` | `operation:routine[:point[:extra]]` | Edits a stored routine. Operations: `delete:routine:point`, `move:routine:point:index`, `rename:routine:point:new`, `clear:routine` (keeps it, drops its points), `delete_routine:routine`, `rename_routine:routine:new`. | `./barc_cmd.sh routine_edit rename:pick:p3:base` |
| `set_library` | a folder | Points `routine_manager` at another routine library, creating the folder if it does not exist. | `./barc_cmd.sh set_library ~/routines_test` |
| `play` | none | Resumes the routine or goal that is paused. | `./barc_cmd.sh play` |
| `pause` | none | Pauses the routine or goal in progress. | `./barc_cmd.sh pause` |
| `stop` | none | Stops the routine or goal in progress, now. This does not stop BARC: that is `stop.sh`. | `./barc_cmd.sh stop` |

**Teaching: the session** (topic `teaching`)

The session works over a draft: what is taught goes into the draft, and
`teach_finish` keeps it as a routine. `teach_toggle` and `save_point` write
straight into a stored routine instead; the session is the one to prefer.

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `teach_start` | none (a new routine), a routine of the library, or a `file.yaml` | Opens a teaching session over a copy; what is taught goes into a draft. | `./barc_cmd.sh teach_start pick` |
| `teach_resume` | none | Goes on with the session: after a stop, or over a draft left on disk. | `./barc_cmd.sh teach_resume` |
| `teach_finish` | `name[\|folder[\|overwrite[\|description]]]` | Closes the session and keeps the draft as routine `name`, in the library unless a folder is given. A routine already there is replaced only with `overwrite` (or `1`, `true`, `yes`), or if it is the one the session started from. The description says what the routine is for. | `./barc_cmd.sh teach_finish pick` |
| `teach_discard` | none | Closes the session and throws the draft away. | `./barc_cmd.sh teach_discard` |
| `teach_toggle` | a routine, optional | Enters TEACH, teaching into that routine if given, or leaves it. | `./barc_cmd.sh teach_toggle pick` |
| `save_point` | none, `routine`, or `routine:point` | In TEACH, saves where the tip is as the next point (`p1`, `p2`...) of the routine being taught, or of `routine`. `routine:point` re-teaches that point. | `./barc_cmd.sh save_point pick:p3` |

**Teaching: editing the steps** (topic `editing`)

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `teach_save` | a point name, optional | Saves where the arm is as a new point, after the cursor. | `./barc_cmd.sh teach_save p3` |
| `teach_reteach` | none | Puts where the arm is into the point under the cursor. | `./barc_cmd.sh teach_reteach` |
| `teach_tool` | `action[:value]`, optional; none: the tool's own | Works the tool and writes the step after the cursor, with the value it ran with. | `./barc_cmd.sh teach_tool close` |
| `teach_delete` | none | Deletes the step under the cursor. | `./barc_cmd.sh teach_delete` |
| `teach_move` | `up` or `down` | Moves the step under the cursor one place. | `./barc_cmd.sh teach_move up` |
| `teach_update` | `motion=PTP\|LIN;speed=0..1;dwell=s;blend=mm;name=x;desc=text`, every part optional | Sets what the point under the cursor is. | `./barc_cmd.sh teach_update "motion=LIN;speed=0.5"` |
| `teach_blend` | `first:last:percent` | Joins steps first..last into one movement: the ends exact, the corners rounded by that percentage of the way to the nearer point (45 at most). `0` splits them. | `./barc_cmd.sh teach_blend 2:5:20` |

**Teaching: the cursor and rehearsing** (topic `cursor`)

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `teach_cursor` | `n`, counted from 1 | Puts the cursor on step n. | `./barc_cmd.sh teach_cursor 2` |
| `teach_cursor_next` | none | Moves the cursor to the next step. | `./barc_cmd.sh teach_cursor_next` |
| `teach_cursor_prev` | none | Moves the cursor to the previous step. | `./barc_cmd.sh teach_cursor_prev` |
| `teach_goto` | none | Sends the arm to the point under the cursor. | `./barc_cmd.sh teach_goto` |
| `teach_step_next` | none | Rehearses: moves the cursor on and does that step (goes to the point, or works the tool). | `./barc_cmd.sh teach_step_next` |
| `teach_step_prev` | none | Rehearses backwards: moves the cursor back and goes to that point. | `./barc_cmd.sh teach_step_prev` |

**The tool** (topic `tools`)

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `tool` | `action[:value]`, optional; none: the tool's own, chosen by `tool_manager` | Works the fitted tool by hand. The actions are the tool's own, for example `open` and `close` for the gripper, or `close_to:22` for one that takes a value (in its unit; without it, its default). | `./barc_cmd.sh tool open` |
| `set_tool` | a tool's name; none removes it | Fits a tool from the library, in IDLE only. It moves the working point every routine was taught against. | `./barc_cmd.sh set_tool ar4_gripper` |
| `tool_set` | `channel=value`, in the channel's unit | One channel of the fitted tool by hand: an output (`true`/`false` for a digital one), or, simulated, an input forced. Like `tool`, allowed with the stop latched: the stop stops the tool (each output's `on_estop`) but does not lock it, so the gripper can be opened from BARC. Without BARC or the CAN bus only E1+E6 work (the node's safe mode). Changing the tool (`set_tool`) is not allowed then. | `./barc_cmd.sh tool_set pump=50` |
| `tool_save` | `name[\|previous]`, a newline, then the sheet's YAML | Saves a sheet of the tool library, renaming `previous` if given: what the Tool tab's editor sends. It is not meant to be typed. | none |
| `tool_delete` | a sheet's name | Deletes a sheet of the tool library; not the fitted one. | `./barc_cmd.sh tool_delete old_gripper` |
| `tool_save_action` | an action's name | Adds an action to the fitted tool: its outputs as they are now. | `./barc_cmd.sh tool_save_action half_open` |

The tool sheets and their actions are explained in [tools.md](tools.md).

**The port and the simulator** (topic `port`)

| Action | Argument | What it does | Example |
|--------|----------|--------------|---------|
| `connect` | `sim`, `usb` or `wifi`, then optionally its option: a world, a serial device, the arm's network | Opens a port. `link_manager` refuses a port already open or one this machine cannot offer, and says why. | `./barc_cmd.sh connect sim cube_stacking.sdf` |
| `disconnect` | none | Closes the port that is open. Refused while the arm is moving. | `./barc_cmd.sh disconnect` |
| `rescan` | `sim`, `usb` or `wifi`; `sim` by default | Looks again at what a port offers: the worlds, the serial devices, the network. | `./barc_cmd.sh rescan usb` |
| `reset_world` | none | Simulator only: leaves the world as its file says (the loose objects back in place and at rest, whatever was added by hand removed), without restarting the simulation. | `./barc_cmd.sh reset_world` |

## A session, start to end

```bash
./barc_headless.sh sim                      # up and connected, the arm DISABLED
./barc_cmd.sh enable                        # drives on, the first HOME
./barc_cmd.sh status                        # IDLE, SIM CONNECTED
./barc_cmd.sh run_routine stack_cubes:loop  # accepted: routine 'stack_cubes'
./barc_cmd.sh status                        # AUTO, the routine in progress
./barc_cmd.sh jog +z                        # refused: the arm is busy with a routine
./barc_cmd.sh pause                         # accepted
./barc_cmd.sh play                          # accepted
./barc_cmd.sh stop                          # the routine stops, BARC stays up
./barc_cmd.sh gui                           # the interface, on the machine's screen
./barc_cmd.sh gui off                       # and closed again, the system still up
./stop.sh                                   # everything down
```

`stack_cubes` is one of the example routines the data folder starts with; it is
written for the world `cube_stacking.sdf`, so the session above is meant to be
started with `./barc_headless.sh sim cube_stacking.sdf`. The names of the
routines that exist come from `ros2 topic echo /routine_catalogue --once`.

## Calling the door without `barc_cmd.sh`

`barc_cmd.sh` is one client of the door. Any other client (a script, another
node, an HTTP bridge) calls the same service: `/input_router/ui_action`, of type
`barc_interfaces/srv/TriggerAction`, with one string `action` and one string
`argument`. The calling shell has to have ROS and the workspace on it, because
`launch_barc.sh` sources them for the nodes it starts and not for your terminal:

```sh
source /opt/ros/jazzy/setup.bash
source projects/barc/ros2_ws/install/setup.bash
```

Then, with the system up:

```sh
# Open the simulator port, with its default world.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'connect', argument: 'sim'}"

# The rest posture: the six joint zeros, in joint space.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'home', argument: ''}"

# A destination written as numbers: 50 mm forward and 50 mm up from the
# machine zero.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'move', argument: 'cart:50,0,50'}"

# The same, asking for the height alone. An empty slot is "I am not asking for
# that one", and motion_controller holds it where it is.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'move', argument: 'cart:,,50'}"

# Work the fitted gripper. The words are the tool library's: ar4_gripper is what
# declares `open` and `close`.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'tool', argument: 'close'}"

# Latch the stop. The same call releases it afterwards.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'estop', argument: ''}"

# Close the port: Gazebo and MoveIt go down, the layer stays up with no port.
ros2 service call /input_router/ui_action barc_interfaces/srv/TriggerAction \
  "{action: 'disconnect', argument: ''}"
```

Extras go after the coordinates, separated by `;`: `cart:50,0,50;rpy:0,90,0`
holds the tool at an orientation as well, in degrees, and `;lin` asks Pilz for a
straight line instead of the default free path.

The coordinates are counted from the active work origin, not from `base_link`,
so what is typed is what the screen would show. In the absolute work space, which
is where a fresh system is, that origin is the machine zero: `mode_manager`'s
`machine_origin`, `[0.3441, 0.0, 0.426156]`, where forward kinematics puts
`end_efector` with the six joints at zero, the posture `home` goes to. So
`cart:0,0,0` is home's position. With a tool fitted, the TCP reads its offset
there, because the machine origin belongs to the machine and not to the tool.

**`success` means dispatched, not done.** The door does not wait on the calls it
makes, because it runs on the thread that has to keep up with the pad, and
blocking there would cost the next frame of input. The reply says only that the
request was understood. What actually happened arrives where the interface
already reads it:

```sh
ros2 topic echo /execution_state   # activity now, and last_end when it finishes
ros2 topic echo /ui/event_log      # the line the interface would have shown
ros2 topic echo /link_state        # the port, its phase and its detail
```

A call from a terminal is recorded as source `gui`. That costs nothing: the
arbitration of the door is between peripherals and applies to jog alone, while
the other actions are never arbitrated, so a stop sent over ssh works while
somebody is jogging from the screen.

## The same system, other ways in

- **With the interface from the start**: `./launch_barc.sh`, which is what the
  desktop icon runs. The port is chosen in the interface's link panel, or with
  `--port sim` on the command line. Options and details: [scripts.md](scripts.md).
- **The pad** is switched on and off from the interface's Utilities menu as well
  as with `barc_cmd.sh pad on|off`. Both run `gamepad.sh start|stop`.
