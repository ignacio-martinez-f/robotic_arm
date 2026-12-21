# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The alarms the watchdog can derive from what it sees, as pure functions.

It holds no ROS node and no rclpy: every function takes plain values and
returns an alarm tuple `(cause, severity, detail, action)` or None. It is
tested on its own in test/test_alarm_rules.py. judging.py calls these
functions with the node's state.
"""

from arm_interfaces.msg import ArmFault
from barc_interfaces.msg import Heartbeat as HeartbeatMsg, SystemState


# ---- The arm's own fault ----
def arm_fault_alarm(fault):
    """Turn what the arm reported into the alarm the system understands.

    A table, not a judgement. The measurement, the threshold and the
    decision all happened at the sensor; repeating any of that here would
    be guessing at a number this node does not have.

    FAULT_TILT_CRITICAL is the only entry that cuts power, and the only one
    in the whole system: past the tipping point the assembly is going over
    on gravity, holding position is a fiction, and the motors being
    back-driven is how they break. Every other fault stops the arm and
    leaves it holding, because a lost encoder endangers the machine and
    nobody else.
    """
    if fault is None:
        return None
    f = fault
    joint = f" (joint_{f.joint})" if f.joint else ""
    table = {
        ArmFault.FAULT_TILT_WARN: (
            SystemState.ALARM_TILT, SystemState.SEVERITY_HALT,
            "the base is off level",
            "level the base and clear the alarm"),
        ArmFault.FAULT_TILT_CRITICAL: (
            SystemState.ALARM_TILT, SystemState.SEVERITY_DEENERGISE,
            "THE BASE IS TIPPING",
            "stand clear, straighten the arm and rearm it"),
        ArmFault.FAULT_ENCODER_LOST: (
            SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT,
            f"no encoder reading{joint}",
            "check that joint's encoder connector"),
        ArmFault.FAULT_ENCODER_BUS: (
            SystemState.ALARM_ENCODER_BUS, SystemState.SEVERITY_HALT,
            "the encoder bus is not answering",
            "check the bus and the node that reads the encoders"),
        ArmFault.FAULT_DRIVER: (
            SystemState.ALARM_DRIVER_FAULT, SystemState.SEVERITY_HALT,
            f"driver de-energised for no reason{joint}",
            "check that driver's power supply and enable"),
        ArmFault.FAULT_FOLLOWING: (
            SystemState.ALARM_ENCODER_MISMATCH, SystemState.SEVERITY_HALT,
            f"a joint does not follow its order{joint}",
            "check that joint's motor, driver and coupling, then rearm"),
    }
    entry = table.get(f.fault)
    if entry is None:
        return (SystemState.ALARM_OTHER, SystemState.SEVERITY_HALT,
                f"the arm reports an unknown fault ({f.fault}){joint}",
                "check the firmware log")
    # The words are this node's: ArmFault carries no text (its fields have
    # fixed sizes for the firmware).
    return entry


# ---- A joint outside its travel ----
def joint_limit_alarm(joints, names, lower, upper, margin):
    """The alarm for the first joint outside its travel plus margin, or None.

    `joints` maps a joint name to its position [rad]; `names` lists the
    joints in the order of `lower` and `upper` [rad]; `margin` widens the
    travel [rad]. A name absent from `joints` is skipped.
    """
    for i, name in enumerate(names):
        if name not in joints:
            continue
        q = joints[name]
        lo = lower[i] - margin
        hi = upper[i] + margin
        if q < lo or q > hi:
            deg = q * 57.29577951308232
            # HALT: where the arm is cannot be trusted now, so it stops
            # where it is rather than carrying on to a point computed from a
            # model that has stopped matching the machine.
            return (SystemState.ALARM_JOINT_LIMIT, SystemState.SEVERITY_HALT,
                    f"{name} outside its travel: {deg:.1f} degrees",
                    "move the joint back inside its travel and clear the "
                    "alarm")
    return None


# ---- Missing or unhappy nodes ----
def nodes_alarm(expected, core, beats, now, hb_timeout, restart_hint,
                restarted=None):
    """Missing or unhappy nodes.

    A node that never appeared is reported differently from one that stopped:
    the first is usually somebody who did not launch it, the second is a
    node that died or wedged, and sending an operator looking for the wrong
    one wastes the time an alarm is supposed to save.

    The detail of a degraded alarm is "<node>: <detail>", one per node
    joined with "; ": mode_manager tells link_manager's own apart by it.

    `restarted` is given while the expect_restart window is open (see
    _check): the nodes seen leaving inside it. Then no node that stopped
    beating is listed, and none of those is listed as degraded.
    """
    silent, missing, degraded, degraded_names = [], [], [], []
    for name in expected:
        beat = beats.get(name)
        if beat is None:
            if name in core:
                missing.append(name)
        elif now - beat[0] > hb_timeout:
            if restarted is None:
                silent.append(name)
        elif beat[1] == HeartbeatMsg.STATUS_DEGRADED:
            if restarted is not None and name in restarted:
                continue
            degraded.append(f"{name}: {beat[2]}")
            degraded_names.append(name)

    # A node going quiet is BLOCK, not HALT. Nothing about the arm has
    # changed -- its position is still trustworthy -- so refusing new work
    # is enough, and clamping it between two taught points because the
    # gripper manager died would be the sort of over-reaction that teaches
    # operators to ignore alarms. The exception is the node that MOVES the
    # arm: with it gone, nothing is driving anything and stopping is moot,
    # but saying HALT keeps the reported state honest.
    #
    # AND LOSING AN OPTIONAL NODE ONLY WARNS, an on-demand one included
    # when it dies without notice. It holds no privilege over the
    # arm: a screen or a pendant that goes away takes nothing with it --
    # closing the interface's window stops nothing. Blocking on it would
    # make closing the GUI leave the arm refusing every command, which is
    # both a lie about the danger and the fastest way to teach an operator
    # that alarms are noise. It is still reported, with the same detail,
    # so the disappearance is never silent.
    restart = "restart the application layer"
    if restart_hint:
        restart += f": {restart_hint}"

    if silent:
        core_silent = [n for n in silent if n in core]
        if "motion_controller" in core_silent:
            severity = SystemState.SEVERITY_HALT
        elif core_silent:
            severity = SystemState.SEVERITY_BLOCK
        else:
            severity = SystemState.SEVERITY_NOTICE
        action = (restart + ", and check its log" if core_silent
                  else "it blocks nothing; launch it again whenever you "
                       "like")
        return (SystemState.ALARM_OTHER, severity,
                "stopped responding: " + ", ".join(silent), action)
    if missing:
        return (SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
                "not running: " + ", ".join(missing),
                restart)
    if degraded:
        # The reporting node judged its own symptom no further than saying
        # it exists, so this is BLOCK: enough to stop new work, not enough
        # to interrupt what is already running on a node's own say-so.
        #
        # UNLESS THEY ARE ALL link_manager's, which is then NOTICE.
        # link_manager only declares itself degraded in LINK_LOST, while it
        # relaunches a piece of the port that died (move_group, with the
        # simulator), and that already blocks by its own path: mode_manager
        # goes to DISCONNECTED and withdraws the permissions until
        # /link_state is CONNECTED again. Making it BLOCK as well would
        # block nothing more and would leave the alarm LATCHED, because
        # this node does not call clear_alarm when the cause goes: on
        # recovering the link the mode would go from DISCONNECTED to ALARM
        # "link_manager: ..." with /active_alarms already empty, a stop
        # with no cause to find. NOTICE still says it, in the same words,
        # and the mode goes back to IDLE on reconnecting.
        #
        # ALL, not some: another node degraded in the same list is a
        # symptom DISCONNECTED does not cover, and still sends BLOCK.
        if all(n == "link_manager" for n in degraded_names):
            severity = SystemState.SEVERITY_NOTICE
        else:
            severity = SystemState.SEVERITY_BLOCK
        return (SystemState.ALARM_OTHER, severity,
                "; ".join(degraded),
                "check the detail from the node reporting it")
    return None
