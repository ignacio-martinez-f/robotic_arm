# calibration

The record of the arm's calibration. The folder is history by nature: nothing in
it is edited, and the recordings are not rewritten. The procedure that produces
it is in [`docs/en/firmware/first_flash.md`](../../../../docs/en/firmware/first_flash.md).

## What it holds

| What | Names | Written by |
|---|---|---|
| Dated logs | `YYYY-MM-DD.md` | the person calibrating: each value, how it was measured, what was changed on the board |
| Recordings of the central's `cal` tests | `<test>_<date>.txt` | `tools/arm_console.py --record`: the console's lines (`[arm] ...`, `cal start ...`, `cal config ...`, then one `cal <t_ms> <set_deg> <meas_deg> <motor_deg>` line per sample) |
| BARC's `/joint_states` during a test | `<test>_barc_<date>.txt` | a recorder on BARC's side, at 20 to 25 Hz: a time stamp and six numbers a line. Recorded together with the test of the same name, without `_barc` |
| `show config` snapshots | `config_<date>_<label>.txt` | the console's `show config` before and after a change |
| `steps_2026-12-15/` | `step1_<label>_<amplitude>_2026-12-15.txt` | the step tests of J1 of that day, in closed loop, with the amplitude in degrees (1, 2 or 5); each file's `cal config` line says what ran |
| `j1_follow_2026-12-14.log` | | a passive recorder of J1's last trajectory sample against its encoder, named in the log of that date |

## How the files are named

The prefix says which test a recording belongs to. Where the log of that date
names the file, the meaning below is the log's; any other prefix is named in the
log of its date.

| Prefix | What |
|---|---|
| `red` | `cal reduction` (the real reduction) |
| `bl` | `cal backlash`; `bl15_3` is the amplitude 15 on J3, `bl1_amp5` the amplitude 5 on J1 |
| `step`, `stepb` | `cal step` |
| `acc` | `cal step` at a fraction of the joints' acceleration (`acc25`, `acc50`, `acc75`), with `config_<date>_accel_<n>.txt` |
| `tune` | tuning rounds of J1 and J2's gains (`tunea` ... `tunef`), with `config_<date>_tune_<x>.txt` |
| `closed` | checks with the closed loop on, all recorded through BARC |
| `fg` | `/joint_states` during the routine `flujo_general` (`fg6400`: with `steps_per_rev` 6400 on J5 and J6) |
| `j1sweep`, `j2sweep`, `j2acc035` | `/joint_states` during sweeps of J1 and J2's range and an acceleration check, named in the log of 2026-12-08 |
| `config_before_<x>`, `config_after_<x>` | `show config` taken before and after the change `<x>` |
| `_barc_` in a name | recorded through BARC (`/joint_states`), next to the same test's console recording |

## Analysis

`tools/cal_analyze.py` reads the console recordings (the files with `cal`
lines) and prints the figures of the test and the `set` commands to apply.
