#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# install.sh -- BARC on this machine, from a fresh clone to the desktop icon.
#
#   ./projects/barc/scripts/install.sh            check, show what is missing, ask once, do it
#   ./projects/barc/scripts/install.sh --check    only check and report; changes nothing
#   ./projects/barc/scripts/install.sh --yes      do not ask (the plan is still printed)
#   ./projects/barc/scripts/install.sh --arm      also the real arm's side: the micro-ROS
#                                        agent and the serial port's group
#   ./projects/barc/scripts/install.sh --test     also run `colcon test` after building
#   ./projects/barc/scripts/install.sh --no-launcher   no desktop icon
#
# It is docs/en/barc/dependencies.md made into one command: the same steps,
# in the same order, each one skipped when it is already done. It can be run
# again at any time: on a machine that has everything it checks, builds and
# leaves.
#
# WHAT IT STARTS
# apt, rosdep, colcon, and (through bootstrap.sh and install_launcher.sh) the
# data folder and the desktop icon. With --arm it also builds the micro-ROS
# agent. It does not start the robot system: launch_barc.sh does that.
#
# WHAT IT DOES NOT DO
# It does not install a graphical session, the GPU driver, the Bluetooth pad
# pairing or the arm's WiFi: it only reports a missing desktop or a software
# renderer. It does not run as root (it asks for sudo itself) and it never
# overwrites a file in the data folder.
#
# WHAT DECIDES WHETHER IT CAN RUN HERE
# Not the distribution's name, nor its desktop: whether ROS 2 Jazzy exists for
# it as binary packages. packages.ros.org builds Jazzy against exactly one
# base, Ubuntu 24.04 "noble" (its Python, Qt, Boost, OGRE), for amd64 and
# arm64. Every distribution built on that base reports it in /etc/os-release
# as UBUNTU_CODENAME=noble -- Ubuntu 24.04 and its flavours, Linux Mint 22,
# Pop!_OS 24.04, Zorin OS 18, elementary OS 8, KDE neon -- and on all of them
# the installation is the native one.
#
# Anywhere else (Debian, Fedora, Arch, another Ubuntu release) there is no
# Jazzy to install, and building ROS, MoveIt and Gazebo from source is hours
# and fragile. There it offers DISTROBOX instead: an Ubuntu 24.04 container
# that shares the home, the screen, the GPU, /dev and the network with this
# machine, so BARC inside it is still an icon on this desktop. The same script
# then runs inside the box, where it finds noble and does the native install.
#
# ONE QUESTION, NOT TWENTY
# Everything is checked first and printed as a plan -- which steps need sudo,
# how many packages -- and confirmed once. Nothing is installed before that.
# `--check` stops after the plan, and exits 1 if something is missing.
#
# AN INSTALLATION SCRIPT: `set -e`
# A step that fails stops it, and the error is the step's own; running it
# again starts over from the first step not done.

set -eu

# ---- Paths and fixed values ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"
EXAMPLES="$REPO_ROOT/projects/barc/config/examples"
ROS_DISTRO_WANTED=jazzy
BASE_CODENAME=noble          # the one base packages.ros.org has Jazzy for
BOX_NAME=barc                # the distrobox, when there is one
BOX_IMAGE=docker.io/library/ubuntu:24.04

# The packages of docs/en/barc/dependencies.md sections 2 and 3. rosdep covers what the
# package.xml files declare; these are what it cannot see (the compiler,
# colcon, rosdep itself) or what has to be asked for by name.
APT_PACKAGES=(
    ros-jazzy-desktop ros-dev-tools
    ros-jazzy-moveit ros-jazzy-ros2-control ros-jazzy-ros2-controllers
    ros-jazzy-ros-gz ros-jazzy-gz-ros2-control
    ros-jazzy-joy ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui
    qtbase5-dev python3-numpy python3-yaml python3-pytest python3-flake8
    python3-colcon-common-extensions python3-rosdep
)
# Needed before the ROS source can be added at all.
BASE_PACKAGES=(curl git ca-certificates)
ROSDEP_SKIP=warehouse_ros_mongo   # see docs/en/barc/dependencies.md section 4

# ---- Options ----
CHECK_ONLY=0; ASSUME_YES=0; WITH_ARM=0; WITH_TEST=0; WITH_LAUNCHER=1; IN_BOX=0
for arg in "$@"; do
    case "$arg" in
        --check)        CHECK_ONLY=1 ;;
        --yes|-y)       ASSUME_YES=1 ;;
        --arm)          WITH_ARM=1 ;;
        --test)         WITH_TEST=1 ;;
        --no-launcher)  WITH_LAUNCHER=0 ;;
        --in-box)       IN_BOX=1 ;;      # set by this script when it re-runs itself in the box
        -h|--help)      sed -n '2,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "unknown option: $arg (see --help)" >&2; exit 2 ;;
    esac
done

# For testing the checks on a machine that is not the one described:
# BARC_OS_RELEASE=/path/to/os-release ./install.sh --check
OS_RELEASE="${BARC_OS_RELEASE:-/etc/os-release}"

# ---- Output and prompt helpers ----
say()  { printf '%s\n' "$*"; }
ok()   { printf '  [ok] %s\n' "$*"; }
todo() { printf '  [--] %s\n' "$*"; }
warn() { printf '  [!!] %s\n' "$*"; }
die()  { printf '\nERROR: %s\n' "$*" >&2; exit 1; }

ask() {   # ask "question" -> 0 for yes. Default yes; --yes answers it.
    [ "$ASSUME_YES" = 1 ] && return 0
    [ -t 0 ] || die "nobody to ask (no terminal). Run it again with --yes to accept the plan above."
    local reply
    read -r -p "$1 [S/n] " reply
    case "$reply" in ""|[sSyY]*) return 0 ;; *) return 1 ;; esac
}

installed() {   # installed <deb package> -> 0 if installed
    dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q "install ok installed"
}

apt_sources() {   # every apt source line or deb822 stanza, flattened
    cat /etc/apt/sources.list /etc/apt/sources.list.d/*.list \
        /etc/apt/sources.list.d/*.sources 2>/dev/null || true
}

# ---- Refuse to run as root ----
[ "$(id -u)" != 0 ] || die "run it as your user, not as root: it asks for sudo itself where it needs it, and the build, the data folder and the icon belong to you."

say "BARC installation"
say "  repo: $REPO_ROOT"
say

# ======================================================================
# Step 1. Can Jazzy be installed here?
# ======================================================================
say "1. This machine"
[ -r "$OS_RELEASE" ] || die "$OS_RELEASE not found: this is not a Linux distribution this script knows."
OS_NAME=$( . "$OS_RELEASE"; echo "${PRETTY_NAME:-${NAME:-unknown}}")
OS_ID=$( . "$OS_RELEASE"; echo "${ID:-}")
OS_LIKE=$( . "$OS_RELEASE"; echo "${ID_LIKE:-}")
# A derivative names its own release in VERSION_CODENAME (Mint 22: "wilma")
# and the Ubuntu it is built on in UBUNTU_CODENAME ("noble"). The second is
# the one ROS cares about.
CODENAME=$( . "$OS_RELEASE"; echo "${UBUNTU_CODENAME:-${VERSION_CODENAME:-}}")
ARCH=$(dpkg --print-architecture 2>/dev/null || uname -m)
say "  $OS_NAME, $ARCH"

NATIVE=1
if [ "$CODENAME" != "$BASE_CODENAME" ]; then
    NATIVE=0
    warn "not built on Ubuntu 24.04 ($BASE_CODENAME): ROS 2 Jazzy has no packages for it"
elif [ "$ARCH" != amd64 ] && [ "$ARCH" != arm64 ]; then
    NATIVE=0
    warn "architecture $ARCH: ROS 2 Jazzy is packaged for amd64 and arm64 only"
else
    ok "built on Ubuntu 24.04 ($BASE_CODENAME): ROS 2 Jazzy installs from its own packages"
fi

# ----------------------------------------------------------------------
# Step 1b. Not noble: the distrobox path
# ----------------------------------------------------------------------
if [ "$NATIVE" = 0 ]; then
    [ "$IN_BOX" = 0 ] || die "inside the box and still not $BASE_CODENAME: the box was not made from $BOX_IMAGE."
    say
    say "  BARC needs ROS 2 Jazzy, which exists only for Ubuntu 24.04 and the"
    say "  distributions built on it. Here it can run inside a DISTROBOX: an"
    say "  Ubuntu 24.04 container that shares your home, screen, GPU, devices"
    say "  and network, so BARC still opens from an icon on this desktop."
    say "  It costs about 4-5 GB more disk than a native install."
    say
    PLAN_BOX=()
    if command -v distrobox >/dev/null 2>&1; then
        ok "distrobox $(distrobox version 2>/dev/null | awk '{print $NF}' | head -1)"
    else
        todo "distrobox"; PLAN_BOX+=(distrobox)
    fi
    if command -v podman >/dev/null 2>&1 || command -v docker >/dev/null 2>&1; then
        ok "container engine: $(command -v podman >/dev/null 2>&1 && echo podman || echo docker)"
    else
        todo "podman"; PLAN_BOX+=(podman)
    fi
    # Which package manager installs them here.
    PM=""
    for candidate in apt-get dnf zypper pacman; do
        command -v "$candidate" >/dev/null 2>&1 && { PM=$candidate; break; }
    done
    if [ "${#PLAN_BOX[@]}" -gt 0 ] && [ -z "$PM" ]; then
        die "no apt, dnf, zypper or pacman to install ${PLAN_BOX[*]} with. Install them by hand and run this again."
    fi
    if distrobox list 2>/dev/null | awk -F'|' '{gsub(/ /,"",$2); print $2}' | grep -qx "$BOX_NAME"; then
        ok "box '$BOX_NAME' exists"; HAVE_BOX=1
    else
        todo "box '$BOX_NAME' ($BOX_IMAGE)"; HAVE_BOX=0
    fi
    NVIDIA_FLAG=""
    command -v nvidia-smi >/dev/null 2>&1 && NVIDIA_FLAG="--nvidia"
    # The serial device is opened with THIS machine's groups, not the box's.
    HOST_DIALOUT=0
    if [ "$WITH_ARM" = 1 ] && ! id -nG | tr ' ' '\n' | grep -qx dialout; then
        todo "you are not in the dialout group (USB serial port)"; HOST_DIALOUT=1
    fi

    say
    say "Plan:"
    [ "${#PLAN_BOX[@]}" -gt 0 ] && say "  [sudo] $PM: install ${PLAN_BOX[*]}"
    [ "$HAVE_BOX" = 0 ] && say "         create the box '$BOX_NAME' from $BOX_IMAGE${NVIDIA_FLAG:+ (with the NVIDIA driver)}"
    [ "$HOST_DIALOUT" = 1 ] && say "  [sudo] add you to the dialout group (takes effect at the next login)"
    say "         run this script inside it: the native installation, in the box"
    [ "$WITH_LAUNCHER" = 1 ] && say "         desktop icon on this machine, opening BARC in the box"
    [ "$CHECK_ONLY" = 1 ] && exit 1
    say
    ask "Go ahead?" || { say "Nothing done."; exit 1; }

    if [ "${#PLAN_BOX[@]}" -gt 0 ]; then
        case "$PM" in
            apt-get) sudo env DEBIAN_FRONTEND=noninteractive apt-get update && sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y "${PLAN_BOX[@]}" ;;
            dnf)     sudo dnf install -y "${PLAN_BOX[@]}" ;;
            zypper)  sudo zypper --non-interactive install "${PLAN_BOX[@]}" ;;
            pacman)  sudo pacman -S --needed --noconfirm "${PLAN_BOX[@]}" ;;
        esac
    fi
    if [ "$HAVE_BOX" = 0 ]; then
        # shellcheck disable=SC2086
        distrobox create --yes --name "$BOX_NAME" --image "$BOX_IMAGE" $NVIDIA_FLAG
    fi
    [ "$HOST_DIALOUT" = 1 ] && sudo usermod -aG dialout "$USER"
    # The repo is under the home, which the box shares at the same path.
    FORWARD=(--in-box)
    [ "$ASSUME_YES" = 1 ] && FORWARD+=(--yes)
    [ "$WITH_ARM" = 1 ] && FORWARD+=(--arm)
    [ "$WITH_TEST" = 1 ] && FORWARD+=(--test)
    FORWARD+=(--no-launcher)    # the icon is this machine's, made below
    distrobox enter "$BOX_NAME" -- "$SCRIPT_DIR/install.sh" "${FORWARD[@]}"
    if [ "$WITH_LAUNCHER" = 1 ]; then
        "$SCRIPT_DIR/install_launcher.sh" --box "$BOX_NAME"
    fi
    say
    say "BARC is installed in the box '$BOX_NAME'. Open it from the icon, or:"
    say "  distrobox enter $BOX_NAME -- $SCRIPT_DIR/launch_barc.sh --port sim"
    say "Pair the pad over Bluetooth and join the arm's WiFi on THIS machine, as"
    say "usual: the box sees them through it."
    exit 0
fi

# ======================================================================
# Step 2. What is missing (nothing is changed yet)
# ======================================================================
say
say "2. What BARC needs"
PLAN=()            # lines of the plan, for the user
NEED_UNIVERSE=0; NEED_ROS_SOURCE=0; NEED_ROSDEP_INIT=0; NEED_ROSDEP_UPDATE=0
NEED_CLEAN=0; NEED_AGENT=0; NEED_DIALOUT=0
MISSING=()

# Ubuntu's "universe": the ROS packages depend on libraries that live there.
# Ubuntu itself ships with it off on some installs; its derivatives have it on.
if apt_sources | grep -Eq '(^deb .*|^Components:.*)\buniverse\b'; then
    ok "Ubuntu's universe component"
else
    todo "Ubuntu's universe component is not enabled"
    NEED_UNIVERSE=1; MISSING+=(software-properties-common)
    PLAN+=("[sudo] enable Ubuntu's universe component")
fi

for p in "${BASE_PACKAGES[@]}"; do installed "$p" || MISSING+=("$p"); done

if apt_sources | grep -q 'packages.ros.org/ros2'; then
    ok "ROS 2 apt source (packages.ros.org)"
    # A hand-written ros2.list next to the official ros2.sources: two keys for
    # one repository, and every apt update fails (docs/en/barc/dependencies.md section 2).
    if [ -e /etc/apt/sources.list.d/ros2.sources ] && \
       grep -qs 'packages.ros.org/ros2' /etc/apt/sources.list.d/*.list; then
        warn "packages.ros.org is declared twice (ros2.sources and a .list): apt update will fail with 'Conflicting values set for option Signed-By'. Remove the .list by hand."
    fi
else
    todo "ROS 2 apt source"
    NEED_ROS_SOURCE=1
    PLAN+=("[sudo] add the ROS 2 apt source (the official ros2-apt-source package)")
fi

for p in "${APT_PACKAGES[@]}"; do installed "$p" || MISSING+=("$p"); done
# BARC_EXTRA_PACKAGES: for testing the plan on a machine that has everything.
for p in ${BARC_EXTRA_PACKAGES:-}; do installed "$p" || MISSING+=("$p"); done
if [ "${#MISSING[@]}" -eq 0 ]; then
    ok "ROS 2 Jazzy, MoveIt, Gazebo, ros2_control, Qt and the build tools"
else
    todo "packages to install (${#MISSING[@]}): ${MISSING[*]}"
    PLAN+=("[sudo] apt install the ${#MISSING[@]} packages above (ROS 2 Jazzy and the rest: about 2-3 GB to download the first time)")
fi

if [ -e /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    ok "rosdep initialised"
else
    todo "rosdep not initialised"; NEED_ROSDEP_INIT=1
    PLAN+=("[sudo] rosdep init")
fi
if [ -d "$HOME/.ros/rosdep/sources.cache" ]; then
    ok "rosdep database"
else
    todo "rosdep database"; NEED_ROSDEP_UPDATE=1
    PLAN+=("       rosdep update")
fi

# A tree copied by hand carries the build of the machine it came from, with
# its absolute paths; a merged install puts barc's share/ one level up, and
# barc_utils.paths derives the repo one directory off (docs/en/barc/dependencies.md
# section 4). Both build without error and run wrong, so both are cleaned.
if [ -d "$WS/build" ]; then
    foreign=$(grep -h '^CMAKE_CACHEFILE_DIR' "$WS"/build/*/CMakeCache.txt 2>/dev/null \
              | cut -d= -f2 | grep -v "^$WS/build/" | head -1 || true)
    if [ -n "$foreign" ]; then
        todo "build/ was made on another machine or in another folder ($foreign)"
        NEED_CLEAN=1
    fi
fi
if [ -d "$WS/install/share/barc_utils" ] && [ ! -d "$WS/install/barc_utils" ]; then
    todo "install/ was built with --merge-install, which BARC's paths do not support"
    NEED_CLEAN=1
fi
[ "$NEED_CLEAN" = 1 ] && PLAN+=("       delete build/, install/ and log/ of the workspace and build from scratch")
PLAN+=("[sudo] rosdep install: what the workspace's package.xml files declare (only if anything is missing)")
PLAN+=("       colcon build --symlink-install (about 2 minutes the first time)")
[ "$WITH_TEST" = 1 ] && PLAN+=("       colcon test")
DATA_DIR="${BARC_DATA_DIR:-${XDG_DATA_HOME:-$HOME/.local/share}/barc}"
if [ -d "$DATA_DIR" ]; then
    ok "data folder $DATA_DIR"
else
    todo "data folder $DATA_DIR (routines, tools, pad profiles)"
fi
PLAN+=("       data folder: create what is missing, with the examples; nothing of yours is overwritten")
[ "$WITH_LAUNCHER" = 1 ] && PLAN+=("       desktop icon (install_launcher.sh)")

if [ "$WITH_ARM" = 1 ]; then
    MICROROS_WS="$HOME/microros_ws"
    # shellcheck disable=SC1091
    source "$REPO_ROOT/projects/barc/config/paths.env"
    AGENT="$MICROROS_WS/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent"
    if [ -x "$AGENT" ]; then
        ok "micro-ROS agent ($MICROROS_WS)"
    else
        todo "micro-ROS agent ($MICROROS_WS)"; NEED_AGENT=1
        PLAN+=("       build the micro-ROS agent in $MICROROS_WS (about 2 minutes, needs the network)")
    fi
    if [ "$IN_BOX" = 1 ]; then
        :   # the group that opens the device is the host's: done outside the box
    elif id -nG | tr ' ' '\n' | grep -qx dialout; then
        ok "you are in the dialout group (USB serial port)"
    else
        todo "you are not in the dialout group (USB serial port)"; NEED_DIALOUT=1
        PLAN+=("[sudo] add you to the dialout group (takes effect at the next login)")
    fi
fi

# Not installed by this script: reported, so a black window is not a surprise.
if [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then
    ok "graphical session"
    if command -v glxinfo >/dev/null 2>&1; then
        renderer=$(glxinfo -B 2>/dev/null | sed -n 's/.*OpenGL renderer string: //p')
        case "$renderer" in
            *llvmpipe*|*softpipe*) warn "OpenGL is software ($renderer): the 3D view and Gazebo will be slow" ;;
            "") ;;
            *) ok "OpenGL: $renderer" ;;
        esac
    fi
else
    warn "no graphical session in this terminal (ssh?): installing works, but BARC's interface needs a desktop logged in on this machine"
fi

say
say "Plan:"
for line in "${PLAN[@]}"; do say "  $line"; done
NOTHING_MISSING=0
[ "$NEED_UNIVERSE$NEED_ROS_SOURCE$NEED_ROSDEP_INIT$NEED_ROSDEP_UPDATE$NEED_CLEAN$NEED_AGENT$NEED_DIALOUT" = 0000000 ] \
    && [ "${#MISSING[@]}" -eq 0 ] && NOTHING_MISSING=1
if [ "$CHECK_ONLY" = 1 ]; then
    say
    if [ "$NOTHING_MISSING" = 1 ]; then say "Everything BARC needs is here."; exit 0; fi
    say "Something is missing: run it without --check to install it."; exit 1
fi
say
ask "Go ahead?" || { say "Nothing done."; exit 1; }
# One password now rather than one in the middle of a 2 GB download.
if [ "$NEED_UNIVERSE$NEED_ROS_SOURCE$NEED_ROSDEP_INIT$NEED_DIALOUT" != 0000 ] \
   || [ "${#MISSING[@]}" -gt 0 ]; then
    sudo -v
fi

# ======================================================================
# Step 3. System packages
# ======================================================================
say
say "3. System packages"
export DEBIAN_FRONTEND=noninteractive
if [ "$NEED_UNIVERSE" = 1 ] || [ "$NEED_ROS_SOURCE" = 1 ] || [ "${#MISSING[@]}" -gt 0 ]; then
    sudo env DEBIAN_FRONTEND=noninteractive apt-get update
fi
if [ "$NEED_UNIVERSE" = 1 ]; then
    sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y software-properties-common
    sudo add-apt-repository -y universe
fi
if [ "$NEED_ROS_SOURCE" = 1 ]; then
    sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y "${BASE_PACKAGES[@]}"
    # The official way (docs/en/barc/dependencies.md section 2).
    # ROS_APT_SOURCE_VERSION, when set, saves the question to GitHub (CI does).
    version=${ROS_APT_SOURCE_VERSION:-}
    [ -n "$version" ] || version=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
              | grep -F '"tag_name"' | awk -F'"' '{print $4}')
    [ -n "$version" ] || die "could not ask GitHub for the ros-apt-source release (no network?)"
    deb=$(mktemp --suffix=.deb)
    curl -fL -o "$deb" \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.${CODENAME}_all.deb"
    sudo dpkg -i "$deb"
    rm -f "$deb"
    sudo env DEBIAN_FRONTEND=noninteractive apt-get update
fi
if [ "${#MISSING[@]}" -gt 0 ]; then
    sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y "${MISSING[@]}"
fi
[ -f /opt/ros/$ROS_DISTRO_WANTED/setup.bash ] || die "/opt/ros/$ROS_DISTRO_WANTED/setup.bash is not there after installing ROS."
if [ "$NEED_ROSDEP_INIT" = 1 ]; then sudo rosdep init; fi
if [ "$NEED_ROSDEP_UPDATE" = 1 ]; then rosdep update; fi
ok "done"

# ======================================================================
# Step 4. The workspace
# ======================================================================
say
say "4. Building BARC"
# ROS's setup files read variables they never set: no `set -u` around them.
set +u
# shellcheck disable=SC1091
source /opt/ros/$ROS_DISTRO_WANTED/setup.bash
set -u
cd "$WS"
if [ "$NEED_CLEAN" = 1 ]; then
    rm -rf build install log
fi
if ! rosdep check --from-paths src --ignore-src --skip-keys "$ROSDEP_SKIP" >/dev/null 2>&1; then
    rosdep install --from-paths src --ignore-src -y --skip-keys "$ROSDEP_SKIP"
fi
colcon build --symlink-install
if [ "$WITH_TEST" = 1 ]; then
    colcon test
    colcon test-result --verbose
fi
ok "built"

# ======================================================================
# Step 5. Data folder, examples, icon
# ======================================================================
say
say "5. Your files and the icon"
"$SCRIPT_DIR/bootstrap.sh" --quiet
if [ "$WITH_LAUNCHER" = 1 ]; then
    "$SCRIPT_DIR/install_launcher.sh"
fi

# ======================================================================
# Step 6. The real arm (--arm)
# ======================================================================
if [ "$WITH_ARM" = 1 ]; then
    say
    say "6. The real arm"
    if [ "$NEED_AGENT" = 1 ]; then
        # The micro-ROS agent build (docs/en/barc/dependencies.md section 7).
        mkdir -p "$MICROROS_WS/src"
        cd "$MICROROS_WS"
        [ -d src/micro_ros_setup ] || \
            git clone -b "$ROS_DISTRO_WANTED" https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
        set +u
        rosdep install --from-paths src --ignore-src -y
        colcon build
        # shellcheck disable=SC1091
        source install/local_setup.bash
        ros2 run micro_ros_setup create_agent_ws.sh
        ros2 run micro_ros_setup build_agent.sh
        set -u
        [ -x "$AGENT" ] || die "the micro-ROS agent did not build: $AGENT is missing"
        ok "micro-ROS agent built"
    fi
    if [ "$NEED_DIALOUT" = 1 ]; then
        sudo usermod -aG dialout "$USER"
        ok "added to dialout: log out and in again before using the USB port"
    fi
fi

say
say "BARC is installed."
if [ "$IN_BOX" = 0 ]; then
    say "Open it from the desktop icon, or with the simulator already connected:"
    say "  $SCRIPT_DIR/launch_barc.sh --port sim"
fi
