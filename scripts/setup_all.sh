#!/bin/bash
# Neoracer - one-shot setup orchestrator.
#
# Usage: bash scripts/setup_all.sh [--from N] [--skip N[,N...]]
#   --from N   start at phase N (resume after a failed phase)
#   --skip N   leave out the listed phases
# Idempotent: re-runs skip completed work inside each phase.
# Target: Jetson Orin Nano, JetPack 6.x / Ubuntu 22.04 (Jammy), ROS2 Humble.
# A sudo password may be prompted once and cached for the rest of the run.

set -eo pipefail

PHASES=9
FROM=1
SKIP=","
usage() {
    echo "usage: bash scripts/setup_all.sh [--from N] [--skip N[,N...]]  (N is 1 to $PHASES)"
}
while [ $# -gt 0 ]; do
    case "$1" in
        --from) FROM="${2:-}"; shift; [ $# -gt 0 ] && shift ;;
        --from=*) FROM="${1#--from=}"; shift ;;
        --skip) SKIP=",${2:-},"; shift; [ $# -gt 0 ] && shift ;;
        --skip=*) SKIP=",${1#--skip=},"; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done
if ! [[ "$FROM" =~ ^[0-9]+$ ]] || [ "$FROM" -lt 1 ] || [ "$FROM" -gt "$PHASES" ]; then
    echo "--from needs a phase number from 1 to $PHASES" >&2
    exit 2
fi
if ! [[ "$SKIP" =~ ^,([0-9]+,)*$ ]]; then
    echo "--skip needs phase numbers separated by commas, e.g. --skip 4,7" >&2
    exit 2
fi

# Run phase N's command unless --from or --skip leaves it out. A failed phase
# stops the run with the command that resumes there.
phase() {
    local n="$1"
    shift
    if [ "$n" -lt "$FROM" ] || [[ "$SKIP" == *",$n,"* ]]; then
        echo "    skipped"
        return 0
    fi
    if ! "$@"; then
        echo >&2
        echo "Phase $n failed. Fix the cause above, then resume:" >&2
        echo "  bash scripts/setup_all.sh --from $n" >&2
        exit 1
    fi
}

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# The systemd units and the sudoers file name the racecar user and
# /home/racecar/ros2_ws; set up anywhere else, every service would fail.
EXPECTED_DIR="/home/racecar/ros2_ws/src/neoracer_ros2_driver/scripts"
if [ "$EUID" -eq 0 ]; then
    echo "Run as the racecar user, not with sudo or as root: bash scripts/setup_all.sh" >&2
    exit 1
fi
if [ "$(id -un)" != "racecar" ]; then
    echo "Run as the racecar user (this is $(id -un))." >&2
    exit 1
fi
if [ "$SCRIPT_DIR" != "$EXPECTED_DIR" ]; then
    echo "The driver must be at /home/racecar/ros2_ws/src/neoracer_ros2_driver" >&2
    echo "(this copy is at ${SCRIPT_DIR%/scripts})." >&2
    exit 1
fi

if [ "$(lsb_release -cs)" != "jammy" ]; then
    echo "WARNING: this script targets Ubuntu 22.04 (Jammy); detected '$(lsb_release -cs)'."
    echo "Continue anyway? [y/N]"
    read -r ans
    [ "$ans" = "y" ] || exit 1
fi

# Keep sudo alive across the whole run.
sudo -v
( while true; do sudo -n true; sleep 60; kill -0 "$$" || exit; done ) 2>/dev/null &
SUDO_KEEPALIVE_PID=$!
trap 'kill $SUDO_KEEPALIVE_PID 2>/dev/null' EXIT

# The phase labels read PHASES, so a new phase is one more block and PHASES
# stepped by one.
echo "==> [1/$PHASES] ROS2 Humble + driver dependencies"
phase 1 bash "$SCRIPT_DIR/setup_ros2.sh"

echo
echo "==> [2/$PHASES] Robotics dev tools"
phase 2 bash "$SCRIPT_DIR/setup_dev_tools.sh"

echo
echo "==> [3/$PHASES] User environment (groups, .bashrc, racecar tool)"
phase 3 bash "$SCRIPT_DIR/setup_user_env.sh"

echo
echo "==> [4/$PHASES] udev rules (stable /dev/osrbot_base, _led_matrix, _usb_cam)"
phase 4 bash "$SCRIPT_DIR/setup_udev.sh"

echo
echo "==> [5/$PHASES] Workspace build (driver + pinned Lakibeam lidar clone)"
# The car profile (~/.config/racecar) holds this car's settings; moving the
# per-car files out of the driver folder needs the built package.
workspace_and_profile() {
    bash "$SCRIPT_DIR/setup_workspace.sh" || return 1
    echo "    moving per-car files into the car profile (~/.config/racecar)"
    (
        set +u
        # shellcheck disable=SC1091
        source /opt/ros/humble/setup.bash
        # shellcheck disable=SC1091
        source "$HOME/ros2_ws/install/setup.bash"
        python3 "$SCRIPT_DIR/neoracer_profile.py" migrate
    )
}
phase 5 workspace_and_profile

echo
echo "==> [6/$PHASES] GPU stack (PyTorch, Ultralytics, TensorRT check)"
phase 6 bash "$SCRIPT_DIR/setup_ml.sh"

echo
echo "==> [7/$PHASES] JupyterLab + workspace"
phase 7 bash "$SCRIPT_DIR/setup_jupyter.sh"

echo
echo "==> [8/$PHASES] systemd services (core stack and map viewer enabled at first install, autonomy and the terminal app on demand, lab dashboards off)"
phase 8 bash "$SCRIPT_DIR/setup_services.sh"

echo
echo "==> [9/$PHASES] Web server (every app at http://<car>/<name>/)"
phase 9 bash "$SCRIPT_DIR/setup_web.sh"

echo
echo "Setup complete."
echo "Networking (WiFi AP + Lakibeam subnet) is configured separately:"
echo "  racecar setup networking        # or: bash scripts/setup_networking.sh"
echo "Log out and back in (or 'newgrp dialout') so group changes apply, then:"
echo "  racecar teleop                  # or: sudo systemctl start neoracer-teleop.service"
