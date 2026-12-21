# New pad and button profiles

> **BARC writes this file.** The pad driver (`gamepad_driver`) puts it next to
> `controller_profiles.yaml` on every start, so it matches the installed
> version. Do not edit it here: changes are lost. The source is in the
> repository, at
> `projects/barc/ros2_ws/src/barc_gamepad_driver/NEW_PAD.md`. A Spanish version,
> `NEW_PAD.es.md`, is written beside it.

This folder holds two different things, and it helps not to mix them up:

| What | Where | Change it to |
|------|-------|--------------|
| **Profiles**: what each button does in each state | `controller_profiles.yaml`, right here | rearrange the buttons of any pad |
| **Pad tables**: which index each pad model reports each button on | `barc_gamepad_driver/layouts.py`, in the repository | make BARC read a pad it does not know |

The profiles use **control names** (`A`, `HOME`, `L3+R3`...), never indices.
That is why one profile serves every pad: the table of the connected pad first
turns its indices into those names.

---

## 1. Is a new table needed?

Connect the pad and switch the pad on in BARC (Utilities -> Pad, or
`barc_cmd.sh pad on`). The log says which case it is:

- `pad 'Xbox Wireless Controller', xbox_bt layout` -> **it knows it**. Nothing
  to do.
- `unknown pad 'Name' (0003:1234:abcd); read with the glap layout` ->
  **it does not know it**. It is read with the table of BARC's first pad
  (glap.play p/1), and it may work fully, partly, or with swapped buttons. The
  three numbers are **bus:vendor:product** (0003 = USB, 0005 = Bluetooth). Write
  them down.

To find out whether it works as it is, open **Help -> Pad map** in the
interface and press each control. If each one lights up in its place, no table
is needed. If one lights up in another place, or not at all, go on to step 2.

Tables BARC ships today:

| table | pad | bus:vendor:product |
|-------|-----|--------------------|
| `glap` | glap.play p/1 (and any unknown pad) | - |
| `xbox_bt` | Xbox Wireless Controller (Series X/S) over Bluetooth | `0005:045e:0b13` |

The **same pad over USB and over Bluetooth** may number its controls
differently, because another kernel driver reads it. That is why the bus is
part of the table: the wired Xbox (`xpad`) has not been measured yet and today
falls back to `glap`.

---

## 2. Measure the pad

With BARC down (`scripts/stop.sh`), or in a separate ROS domain so as not to
disturb it, launch `joy_node` and watch `/joy`:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77          # apart from BARC
ros2 run joy joy_node &
ros2 topic echo /joy
```

Move **one control at a time** and write down which index changes, in `axes`
or in `buttons`. For each one, check:

| control | what must happen |
|---------|------------------|
| sticks | left and up give **positive**; at rest, close to 0 |
| triggers (L2/LT, R2/RT) | **+1** at rest, **-1** pressed all the way |
| d-pad | **two axes**: left and up positive |
| buttons | 0 released, 1 pressed |

Finish with `kill %1` (the background `joy_node`).

If something does not meet the table above (the d-pad arrives as four buttons,
the triggers go from 0 to 1, a stick has the sign reversed), **a table alone is
not enough**: `to_canonical()` in `layouts.py` has to be extended. Pads with an
Xbox or PlayStation layout, read through `joy`, normally do meet it.

---

## 3. Write the table

In `projects/barc/ros2_ws/src/barc_gamepad_driver/barc_gamepad_driver/layouts.py`,
add an entry to `LAYOUTS`. On the left goes the **control's name in BARC** and
on the right **the index you measured**:

```python
"my_usb_pad": {
    "title": "Name of the pad",
    "match": [{"bus": "0003", "vendor": "1234", "product": "abcd"}],
    # What is printed on the keys, for the warnings ("arm the pad first (Start)").
    "names": {"SELECT": "Back", "PLAY": "Start", "HOME": "Guide"},
    "axes": {"LX": 0, "LY": 1, "RX": 3, "RY": 4,
             "L2": 2, "R2": 5, "PADX": 6, "PADY": 7},
    "buttons": {"A": 0, "B": 1, "X": 2, "Y": 3,
                "L1": 4, "R1": 5, "SELECT": 6, "PLAY": 7,
                "HOME": 8, "L3": 9, "R3": 10},
},
```

The control names that exist:

| axes | buttons |
|------|---------|
| `LX` `LY` left stick | `A` (bottom) `B` (right) `X` (left) `Y` (top) |
| `RX` `RY` right stick | `L1` `R1` shoulders |
| `L2` `R2` triggers | `L2D` `R2D` digital click of the trigger, if it has one |
| `PADX` `PADY` d-pad | `SELECT` `PLAY` small keys left / right of the centre |
| | `HOME` round key in the centre, `CAPTURE` the capture key |
| | `L3` `R3` stick clicks |

- A control the pad **does not have** is left out: it reads as at rest.
- `A B X Y` go **by position**, not by letter: on a PlayStation pad,
  `A` = cross, `B` = circle, `X` = square, `Y` = triangle.
- If the pad is used over USB and over Bluetooth, those are **two entries**,
  one per bus.

To try a table without waiting for it to match by itself, force its name with
the driver's `pad_layout` parameter.

---

## 4. Test it and keep it

1. Add a short test to `barc_gamepad_driver/test/test_layouts.py`, like
   `test_xbox_home_and_share`, that fixes two or three measured buttons.
   `test_every_layout_is_whole` checks the new entry by itself: no repeated
   indices and only valid names.
2. Build and run the tests:
   ```bash
   cd projects/barc/ros2_ws
   colcon build --symlink-install --packages-select barc_gamepad_driver
   colcon test --packages-select barc_gamepad_driver && colcon test-result
   ```
3. Bring BARC down and up (`scripts/stop.sh`, then the launcher). The log must
   say `pad 'Name', my_usb_pad layout`.
4. In **Help -> Pad map**, each control must light up in its place. Then try it
   in simulation: jog with the sticks, home and the stop.

The map's drawing is the same for every pad. The key marks (− + ⌂, or
⧉ ≡ ⊗ and LB/RB on an Xbox) come from
`glyphFor()` in `barc_gui/src/pad_map.cpp`. A pad of another family is drawn
with the glap's until its own are added there.

---

## 5. The profiles (`controller_profiles.yaml`)

One profile per system state. The pad changes profile by itself:

| profile | when |
|---------|------|
| `idle` | at rest (also during a jog or a move started from there) |
| `teach` | teaching a routine |
| `auto` | running a routine |
| `estop` | with the emergency stop on |
| `alarm` | with an alarm active |

Each line is `CONTROL: {action: ..., label: ...}`:

```yaml
profiles:
  idle:
    A:      {action: tool,      label: Tool}
    HOME:   {action: home,      label: Go home}
    L3+R3:  {action: set_zero,  label: Set zero}
    SELECT: {action: estop,     label: Emergency STOP}
```

- **`action`** is one of three kinds:
  - an `input_router` action, the same one the interface uses (`home`,
    `set_zero`, `pause`...; with `argument: ...` if it takes an argument);
  - a button of the interface: `point_save`, `point_prev`, `point_next`,
    `point_go` (the points of the Goals box; with the interface not open, they
    warn);
  - one of the pad's own: `space_next` (Cartesian / joints), `speed_up` and
    `speed_down`. `PAD_UP`, `PAD_DOWN`, `PAD_LEFT` and `PAD_RIGHT` are the four
    directions of the d-pad.
- **`label`** is what the map shows if the interface does not know the action.
- **Two controls together** are written with `+` (`L3+R3`). Each of the two,
  alone, acts when **released**, and only if the pair was not made.
- The **stop** (`estop`) must be in every profile; in `estop` it is the
  re-arm.
- The **sticks, triggers and shoulders** are not configured here: they are the
  jog, fixed.
- **Arming** the pad is `PLAY` (Menu on an Xbox). Disarmed, everything that
  does not move the arm or the tool works: points, steps, joints/Cartesian,
  speed, spaces and zero, pause, stop, clear alarm and the stop. What moves
  (sticks, go to point, home, tool, continue) asks to be armed and says so in
  the log.

If this profiles file cannot be read, the driver uses the built-in ones and
says so. If you delete it, the driver writes a new starter one on start.
