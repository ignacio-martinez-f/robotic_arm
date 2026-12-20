#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# nodes_common.sh -- How a node of this system is recognised, started and killed.
#
# Sourced with `source`; never run on its own.
#
# It also holds what the launchers and the restart scripts do alike:
# start_node, wait_down, read_tool, read_link (which port and which phase
# link_manager says the system is in), the peripherals' command lines
# (PAD_COMMAND, gui_command, display_env), the LOG_* paths and every process
# pattern the scripts match on. One copy of each, so two scripts cannot drift
# apart on how they look at the same process.
#
# THE PROBLEM IT SOLVES
# `pgrep -f` and `pkill -f` match against the whole command line, and in ROS
# the names of nodes turn up inside the command line of OTHER nodes. Measured:
#
#   ros2 run barc_system_watchdog system_watchdog --ros-args
#       -p optional_nodes:=[routine_manager,tool_manager,barc_gui]
#
# Looking for "routine_manager" finds the watchdog. Killing by that pattern
# takes it down too -- restarting the application layer would kill the very
# node that watches whether the layer comes back. And asking by that pattern
# answers "yes, already up" when routine_manager does not exist, so the launcher
# would skip it.
#
# WHAT DOES TELL THEM APART
# Each node runs from its own install path:
#
#   .../install/barc_routine_manager/lib/barc_routine_manager/routine_manager
#
# `/lib/<package>/` only appears on that node's own line. The ros2 wrapper is
# matched separately, with its verb in front ("run x", "launch x"), which does
# not appear inside a parameter list either.
#
# The same holds for link_manager, the node that opens and closes the ports:
# it runs from .../lib/barc_link_manager/ like the rest, so is_up and kill_node
# cover it with nothing of its own.
#
# None of this works for Gazebo or MoveIt: they come out of no package of this
# repo. They carry patterns of their own, below. barc_link_manager/processes.py
# holds a copy of PATTERN_GZ_SERVER and PATTERN_MOVEIT to watch the SIM stack,
# and of PATTERN_AGENT, PATTERN_REAL_RSP, PATTERN_REAL_MOVEIT and
# PATTERN_ARM_CONTROL to watch the real arm's: if they change here, they change
# there.
#
# THE BRACKETS
# A pattern written as 'launch_bar[c]' matches the process "launch_barc.sh"
# and not a command line that has the pattern itself written out (an
# `ssh host 'pkill -f ...'`, a script that names it): the text "bar[c]" is
# not "barc". Every pattern that could end up on such a line carries them.

# ----------------------------------------------------------------------
# Process patterns
# ----------------------------------------------------------------------
# Mind the space in "gz sim": plain "sim" matches gz sim and also barc_gazebo,
# so a "sim" pattern would match the install path of more processes than
# Gazebo's.
#
# PATTERN_GAZEBO matches the server AND the window, on purpose: it is the one
# for bringing down and listing (sim_stack.sh's stack, whatever is left after
# stop.sh), where the window has to go with the rest. It is NOT the one for
# asking whether the simulator is up: that is the server, below.
PATTERN_GAZEBO="gz sim"
PATTERN_MOVEIT="moveit_ros_move_group/move_group"

# Gazebo's server and window, apart. The window is opened and closed by hand
# (gazebo_gui.sh), and plain "gz sim" matches both, so with that pattern there
# is no asking whether the window is open without it answering yes because the
# server is.
#
# Each has two shapes depending on how the simulator started. On its own it
# shows as `gz sim -s` / `gz sim -g`; when the launch itself brings both, they
# show as child processes called `gz sim server` / `gz sim gui`.
PATTERN_GZ_SERVER="gz sim -s|gz sim server"
PATTERN_GZ_WINDOW="gz sim -g|gz sim gui"

# The real arm's stack, for the USB and WiFi ports: the micro-ROS agent (not
# of this repo either) and, beside it, robot_state_publisher, move_group and
# arm_control from link_manager's real_stack.launch.py. arm_stack.sh raises and
# lowers it, and stop.sh goes through `arm_stack.sh down`.
#
# The agent goes by bare name: any agent is in the way of another on the same
# device or UDP port, whoever started it. robot_state_publisher and move_group
# have the same command line as the simulator's, so the real stack's carry a
# mark, `barc_stack:=real` (real_stack.launch.py says why), and the REAL
# patterns ask for it. PATTERN_RSP is any robot_state_publisher, by its install
# path: it is how arm_stack.sh finds one that is NOT the real stack's.
# arm_control is a node of this repo that only this stack runs, so its install
# path is enough, as is_up does for every node.
PATTERN_AGENT='micro_ros_agen[t]'
PATTERN_REAL_LAUNCH='real_stack\.launch\.p[y]'
PATTERN_RSP='robot_state_publisher/robot_state_publishe[r]'
PATTERN_REAL_RSP='robot_state_publisher/robot_state_publisher .*barc_stack:=rea[l]'
PATTERN_REAL_MOVEIT='moveit_ros_move_group/move_group .*barc_stack:=rea[l]'
PATTERN_ARM_CONTROL='/lib/barc_arm_contro[l]/'

# The pad's joy_node, by its install path. Not of this repo, so it says
# nothing about WHOSE it is: stop_pad narrows it to the pad's own session.
# And the pad's `ros2 launch`, which outlives a driver that died and keeps
# its joy_node alive.
PATTERN_JOY='/lib/joy/joy_nod[e]'
PATTERN_PAD_LAUNCH='ros2 launch barc_gamepad_drive[r]'

# The two scripts link_manager runs in their own session (processes.py), which
# keep working even if link_manager dies: restart_clock_nodes.sh relaunches
# motion_controller and tool_manager when its wait for /clock is over (up to
# 30 s), and a stack script's `up` (sim_stack.sh, arm_stack.sh) keeps raising
# its stack. stop.sh brings them down BEFORE the nodes, and restart_app.sh
# does not run across the first one. "up" and not the bare script: their
# `down` is exactly what stop.sh runs afterwards.
PATTERN_CLOCK_HELPER='restart_clock_node[s]\.sh'
PATTERN_STACK_HELPER='(sim|arm)_stack\.s[h] up'

# The two launchers, launch_barc.sh and restart_app.sh, matched as the PROCESS
# of the script ("bash .../launch_barc.sh"), not as their name anywhere in a
# command line: the desktop icon runs them inside a `bash -c
# ".../launch_barc.sh ...; read -p ..."` wrapper, and killing that wrapper
# would close the terminal before anyone could read how it ended. A launcher
# closed with Ctrl+C turns itself into stop.sh with exec (close_all() in
# launch_barc.sh), and that process is "bash .../stop.sh", which this pattern
# does not match: stop.sh never takes down whoever asked for it.
PATTERN_LAUNCHERS='^[^ ]*bash [^ ]*(launch_bar[c]|restart_ap[p])\.sh'

# stop.sh itself, as the process of the script. A launcher that gets a TERM
# while one is running leaves the close to it (close_all() in launch_barc.sh).
PATTERN_STOP='^[^ ]*bash [^ ]*stop\.s[h]( |$)'

# ----------------------------------------------------------------------
# Logs
# ----------------------------------------------------------------------
# One per writer:
#   LOG_NODES    the nodes: those the launchers start and those the scripts
#                start (Gazebo, move_group, the two clock nodes)
#   LOG_LINK     what the scripts link_manager runs say (sim_stack.sh,
#                restart_clock_nodes.sh), each run under its own header
#   LOG_GUI      the interface, whose toolkit writes hundreds of lines that
#                would bury everyone else's
#   LOG_AGENT    the micro-ROS agent arm_stack.sh starts: the arm's sessions,
#                apart from the nodes
#   LOG_HEADLESS the launcher's own terminal when barc_headless.sh starts it
#                with no terminal: its roll call and the watchdog's lines.
#                barc_headless.sh empties it on every start
# launch_barc.sh empties the first three when it starts, so each holds one
# launch; every other script only appends. The agent's log is not emptied:
# each `arm_stack.sh up` opens its part with a header. barc_link_manager/processes.py
# carries a copy of the first two and of LOG_AGENT: if they change here, they
# change there.
LOG_NODES=/tmp/arm_launch.log
LOG_LINK=/tmp/arm_link_manager.log
LOG_GUI=/tmp/barc_gui.log
LOG_AGENT=/tmp/arm_agent.log
LOG_HEADLESS=/tmp/barc_headless.log

# ----------------------------------------------------------------------
# Is it up
# ----------------------------------------------------------------------
# A node is named here by its NODE name (mode_manager, barc_gui) and found by
# its package's install path. BARC's packages are its nodes with the prefix
# (barc_mode_manager) or already carry it (barc_gui); one pattern takes both,
# so the lists of nodes the scripts walk stay the names the watchdog knows.
lib_of() {   # lib_of <node>   -> the install-path pattern of its package
    echo "/lib/(barc_)?$1/"
}


is_up() {   # is_up <node>   -> 0 if the node is running
    pgrep -f -- "$(lib_of "$1")" >/dev/null 2>&1
}


count_up() {   # count_up <node>   -> how many INSTANCES are running
    # `/lib/<package>/` matches one process per instance, no more and no
    # less: the `ros2 run` wrapper does not carry that path. Measured with two
    # GUIs at once, which is the case that needs counting.
    #
    # Not for Gazebo: there the pattern matches the sh that launches it and
    # the real process, and they are one Gazebo.
    #
    # pgrep -c prints 0 itself when it finds nothing (and exits 1), so nothing
    # is appended to its output: a second 0 would make two lines, and the
    # caller's numeric comparison would break exactly when a node is missing.
    local n
    n=$(pgrep -c -f -- "$(lib_of "$1")" 2>/dev/null)
    echo "${n:-0}"
}


is_sim_up() {   # is_sim_up   -> 0 if Gazebo's server and move_group are up
    # The SERVER of Gazebo, not plain "gz sim": with the window open and the
    # server dead, "gz sim" still matches `gz sim -g`, and the simulator would
    # read as up with nobody publishing /clock. link_manager looks the same way
    # through its copy of the pattern.
    pgrep -f -- "$PATTERN_GZ_SERVER" >/dev/null 2>&1 &&
        pgrep -f -- "$PATTERN_MOVEIT" >/dev/null 2>&1
}

# ----------------------------------------------------------------------
# Starting and stopping
# ----------------------------------------------------------------------
kill_node() {   # kill_node <signal> <node> [run|launch]
    local signal=$1 node=$2 verb=${3:-run}
    pkill "$signal" -f -- "$(lib_of "$node")" 2>/dev/null
    pkill "$signal" -f -- "ros2 $verb (barc_)?$node " 2>/dev/null
    return 0
}


start_node() {   # start_node <package> <seconds> <log> [--same-session] -- <command...>  -> 1 if it was already up
    # Starts <command> in the background, appending to <log>, and waits
    # <seconds> before returning: the margin the NEXT node needs this one to
    # have been running, not a diagnosis (whether it came up is the caller's
    # to check). Nothing is started over a node that is already up: two
    # motion_controller do not fail, they fight, and the symptom looks nothing
    # like the cause. That case returns 1 and says nothing; what it means is
    # the caller's to say.
    #
    # In a session of its own (setsid), out of the caller's terminal process
    # group: a Ctrl+C there must not reach the nodes as a SIGINT to the whole
    # group, where rclpy and ros2 launch set their own handlers and each would
    # fall whenever and however it happened to. Taking them down is stop.sh's
    # job, in order. The install path is still on the command line, so
    # is_up and stop.sh find them the same way.
    #
    # --same-session leaves them in the caller's session. restart_clock_nodes.sh
    # uses it: link_manager already starts that script in a session of its own
    # (processes.py), which is where it runs in normal use.
    local package=$1 margin=$2 log=$3 own_session=1
    shift 3
    if [ "$1" = "--same-session" ]; then
        own_session=""
        shift
    fi
    shift                         # the --
    is_up "$package" && return 1
    if [ -n "$own_session" ]; then
        setsid "$@" >> "$log" 2>&1 &
    else
        "$@" >> "$log" 2>&1 &
    fi
    [ "$margin" = 0 ] || sleep "$margin"
    return 0
}


pad_present() {   # pad_present   -> 0 if the driver, or the launch that holds its joy_node, is up
    is_up gamepad_driver || pgrep -f -- "$PATTERN_PAD_LAUNCH" >/dev/null 2>&1
}


stop_pad() {   # stop_pad   -> 0 once gamepad_driver and ITS joy_node are down, 1 if something survived
    # The pad is two processes under one `ros2 launch`, and killing the
    # launch does not reliably take joy_node with it: measured, a TERM to the
    # launch and the driver left joy_node orphaned and still publishing /joy,
    # and the next pad switched on would add a second one -- duplicated
    # messages and a pad that looks like it sticks. joy_node belongs to no
    # package of this repo and a bare-name kill would reach any workspace's,
    # so it is found by the SESSION the pad runs in: start_node starts it with
    # setsid, and only its own joy_node shares that session. The session is
    # read from the driver, or from the launch if the driver already died.
    local pid sid=""
    pid=$(pgrep -f -- "/lib/barc_gamepad_driver/" 2>/dev/null | head -1)
    [ -z "$pid" ] && pid=$(pgrep -f -- "$PATTERN_PAD_LAUNCH" 2>/dev/null | head -1)
    [ -n "$pid" ] && sid=$(ps -o sid= -p "$pid" 2>/dev/null | tr -d ' ')
    kill_node -TERM gamepad_driver launch
    if ! wait_down 30 gamepad_driver; then
        kill_node -KILL gamepad_driver launch
        wait_down 20 gamepad_driver
    fi
    if [ -n "$sid" ]; then
        pkill -TERM -s "$sid" -f -- "$PATTERN_JOY" 2>/dev/null
        sleep 0.5
        pkill -KILL -s "$sid" -f -- "$PATTERN_JOY" 2>/dev/null
    fi
    ! pad_present
}


wait_down() {   # wait_down <tenths> <package...>  -> 0 once none is up, 1 if time ran out
    # Looks every 0.2 s until none of the packages is up -- the node by its
    # install path, or the `ros2 run`/`ros2 launch` wrapper still holding it --
    # for at most <tenths> tenths of a second. A node on TERM is usually gone
    # in under a second, and a fixed sleep would pay the whole margin every
    # time; the margin stays as the upper bound.
    local tenths=$1 t=0 p up
    shift
    while :; do
        up=""
        for p in "$@"; do
            if is_up "$p" ||
                pgrep -f -- "ros2 (run|launch) $p( |\$)" >/dev/null 2>&1; then
                up=1
                break
            fi
        done
        [ -z "$up" ] && return 0
        [ "$t" -ge "$tenths" ] && return 1
        sleep 0.2
        t=$((t + 2))
    done
}

# ----------------------------------------------------------------------
# The peripherals' command lines
# ----------------------------------------------------------------------
# Each peripheral is started from more than one place -- the pad by the
# launcher, gamepad.sh and restart_app.sh; the interface by the launcher and
# `barc_cmd.sh gui` -- and two copies of a command line drift apart one
# parameter at a time: an interface opened later without restart_command
# would lose its "Restart the layer" button with nothing saying why.
#
# The pad goes with joy_node, from its launch file (gamepad_driver.launch.py
# says why `joy` and never `joy_linux`).
#
# PAD_STATE is where the driver keeps its speed and its jog space, so a pad
# switched off and on again comes back as it was left. It is the SESSION's
# memory: stop.sh, restart_app.sh and launch_barc.sh (when it starts a system
# that was not up) delete it, so restarting the whole network of nodes starts
# from the defaults.
PAD_STATE=/tmp/barc_pad_state.json
PAD_COMMAND=(ros2 launch barc_gamepad_driver gamepad_driver.launch.py joy:=true state_file:="$PAD_STATE")

gui_command() {   # gui_command <script dir>   -> GUI_COMMAND set
    # The interface's buttons run the scripts of THIS installation, handed
    # over as parameters: "Restart the layer" in the alarms dialog, the close
    # dialog, and the Extras menu's Gazebo window and pad. Without one, its
    # control is not offered: an installation that has not said how it stops
    # must not be guessed. The language comes from the environment (BARC_LANG),
    # not from a hidden settings file; it can be switched live from the menu,
    # and this only decides which one it opens in.
    local dir=$1
    # Where the logs go, and which version this is (branch and commit), for
    # the File menu and About. Where the documentation is published is the
    # interface's own default (docs_url). The version is
    # read now, from the tree the interface runs from; outside a git tree it
    # is empty and About says so.
    local root version
    root=$(cd "$dir/../../.." && pwd)
    # The branch and `git describe` (barc_version_of, below), the same pair
    # the launcher's banner shows.
    version=$(barc_version_of "$root")
    # Where the project's repository is, for About: the tree's `origin`, as
    # an https address (an ssh one, git@host:owner/repo.git, is turned into
    # https://host/owner/repo). Empty outside a git tree: About then shows
    # the interface's own default.
    local repo_url
    repo_url=$(git -C "$root" remote get-url origin 2>/dev/null \
        | sed -E 's#^git@([^:]+):#https://\1/#; s#\.git$##')
    GUI_COMMAND=(ros2 run barc_gui barc_gui --ros-args
        -p restart_command:="$dir/restart_app.sh"
        -p language:="${BARC_LANG:-es}"
        -p stop_command:="$dir/stop.sh"
        -p gazebo_gui_command:="$dir/gazebo_gui.sh"
        -p gamepad_command:="$dir/gamepad.sh"
        -p log_folder:="$(dirname "$LOG_NODES")"
        -p version:="$version"
        -p repo_url:="$repo_url")
}


display_env() {   # display_env   -> DISPLAY, XAUTHORITY and QT_QPA_PLATFORM set for the interface
    # The screen the interface opens on: the DISPLAY inherited, or the
    # machine's own (:0), with GNOME's cookie when there is one. Its suffix
    # changes with every graphical login, so it is discovered, not written
    # down. Shared by the launcher and `barc_cmd.sh gui`, so an interface
    # opened later lands where the launcher's would have.
    local xauth
    export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
    xauth=$(ls -t "$XDG_RUNTIME_DIR"/.mutter-Xwaylandauth.* 2>/dev/null | head -1)
    [ -n "$xauth" ] && export XAUTHORITY="$xauth"
    export DISPLAY="${DISPLAY:-:0}"
    export QT_QPA_PLATFORM=xcb
    return 0
}

# ----------------------------------------------------------------------
# Reading the system
# ----------------------------------------------------------------------
read_tool() {   # read_tool <fallback>   -> TOOL set; 1 if <fallback> was used
    # The tool tool_manager has on, in TOOL, so a restart puts back the same
    # one. Needs ROS sourced (it uses the CLI), like its callers.
    #
    # /tool_state is latched, so the last sample arrives at once even when
    # nobody is changing tools. With --field the output is the name and then
    # '---'. The name is the line JUST BEFORE '---', not the first one: other
    # text can come first on standard output (the echo's own "A message was
    # lost!!!", a Fast DDS error), and taken as the name it would bring
    # tool_manager back with that text as its tool, or not at all. No '---'
    # means nothing was read in time; an empty name WITH '---' is a reading:
    # no tool fitted, and it comes back without one.
    local reading
    reading=$(timeout 10 ros2 topic echo /tool_state --once --field name 2>/dev/null)
    if printf '%s\n' "$reading" | grep -q '^---$'; then
        TOOL=$(printf '%s\n' "$reading" |
            awk '/^---$/ { print previous; exit } { previous = $0 }')
        echo "   tool fitted: ${TOOL:-none}"
        return 0
    fi
    TOOL=$1
    echo "   could not read /tool_state; putting back the fallback: ${TOOL:-the one in fitted_tool.yaml}"
    return 1
}


read_link() {   # read_link   -> LINK_PORT, LINK_PHASE, LINK_DETAIL set; 1 if nobody answers
    # What /link_state says, in three variables: LINK_PORT (SIM, USB, WIFI, or
    # empty with no port), LINK_PHASE (NO_PORT, CONNECTING...) and LINK_DETAIL.
    # The launcher uses it for --status and its closing count, restart_app.sh
    # to know which clock to bring the layer back on. It is latched, so the
    # last sample arrives at once; the timeout is only paid when link_manager
    # is not there. Needs ROS sourced (it uses the CLI), like its callers.
    #
    # The numbers are LinkState's PORT_* and PHASE_* constants, copied: bash
    # has no way to read them from the message.
    local text p f
    LINK_PORT=""; LINK_PHASE=""; LINK_DETAIL=""
    text=$(timeout 8 ros2 topic echo /link_state barc_interfaces/msg/LinkState --once \
        --qos-durability transient_local --qos-reliability reliable 2>/dev/null) || return 1
    # Only the top-level keys: those of ports[] are indented or follow '- '.
    p=$(printf '%s\n' "$text" | sed -n 's/^port: //p' | head -1)
    f=$(printf '%s\n' "$text" | sed -n 's/^phase: //p' | head -1)
    LINK_DETAIL=$(printf '%s\n' "$text" | sed -n 's/^detail: //p' | head -1)
    LINK_DETAIL="${LINK_DETAIL#\'}"; LINK_DETAIL="${LINK_DETAIL%\'}"
    case "$p" in 1) LINK_PORT=SIM ;; 2) LINK_PORT=USB ;; 3) LINK_PORT=WIFI ;; esac
    case "$f" in
        0) LINK_PHASE=NO_PORT ;; 1) LINK_PHASE=CONNECTING ;; 2) LINK_PHASE=CONNECTED ;;
        3) LINK_PHASE=LINK_LOST ;; 4) LINK_PHASE=DISCONNECTING ;; 5) LINK_PHASE=FAILED ;;
        *) return 1 ;;
    esac
    return 0
}

# ---------------------------------------------------------------- banner
# barc_version_of ROOT: "branch describe" of the tree, as About shows it:
# the branch, then `git describe` -- the release tag ("v0.3.3"), how far past
# it ("v0.3.3-25-gf8dc320"), "-dirty" with uncommitted changes. Empty outside
# a git tree.
barc_version_of() {
    local root=$1 branch describe
    branch=$(git -C "$root" rev-parse --abbrev-ref HEAD 2>/dev/null) || return 0
    describe=$(git -C "$root" describe --tags --match "v[0-9]*" --always --dirty 2>/dev/null)
    echo "$branch $describe"
}

# barc_banner ROOT: the name in large letters, the version and the branch,
# at the top of the launcher's console. The first thing on screen says WHICH
# BARC is starting: with several checkouts (worktrees, branches) the icon
# and a terminal can start different ones, and the console is where to see
# it. In colour only on a terminal; into a log it goes plain.
barc_banner() {
    local root=$1 info branch describe c="" b="" d="" r=""
    info=$(barc_version_of "$root")
    branch=${info%% *}
    describe=${info#* }
    if [ -t 1 ]; then
        c=$'\e[1;38;5;208m'; b=$'\e[1m'; d=$'\e[2m'; r=$'\e[0m'
    fi
    echo ""
    echo "${c}   ██████╗  █████╗ ██████╗  ██████╗ ${r}"
    echo "${c}   ██╔══██╗██╔══██╗██╔══██╗██╔════╝ ${r}"
    echo "${c}   ██████╔╝███████║██████╔╝██║      ${r}"
    echo "${c}   ██╔══██╗██╔══██║██╔══██╗██║      ${r}"
    echo "${c}   ██████╔╝██║  ██║██║  ██║╚██████╗ ${r}"
    echo "${c}   ╚═════╝ ╚═╝  ╚═╝╚═╝  ╚═╝ ╚═════╝ ${r}"
    echo ""
    if [ -n "$info" ]; then
        echo "   ${b}version${r}     ${describe}"
        echo "   ${b}rama${r}        ${branch}"
    else
        echo "   ${b}version${r}     desconocida (no es un arbol git)"
    fi
    echo "   ${b}creado por${r}  Ignacio Martínez & Sebastián Weith"
    echo "   ${d}${root}${r}"
    echo ""
}
