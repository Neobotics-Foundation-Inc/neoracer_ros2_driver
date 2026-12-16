#!/bin/bash
# Install the lab dashboards as neoracer-* systemd units.
#
# The dashboards are the apps in config/apps.yaml with a `dir` under
# scripts/dashboards/ (neoracer_ros2_driver/apps.py). Each unit is rendered
# from scripts/dashboards/neoracer-app.service.in with the app's name, port,
# folder and script. See docs/dashboards.md.
#
# Usage:
#   setup_dashboards.sh                render and install the units, then
#                                      move old checkouts aside
#
# setup_services.sh runs this, so `racecar service install` and setup_all.sh
# both install the dashboards.
#
# A car set up before the dashboards moved in-tree has a checkout of each
# one's repository at scripts/dashboards/<repo>_dashboard/, with the car's
# tuning in it. Once every unit has installed, dashboards/checkouts.py copies
# that tuning into the car profile, moves the logs and camlabel's dataset under
# the data root, and moves the checkout to scripts/dashboards/.migrated/.
# Nothing is deleted. The units go first, so no unit is left pointing at a
# checkout that has moved: when an install fails, the old checkouts and the
# units that run them stay as they are until the next run.
#
# A first install leaves a unit stopped and disabled. Six of the dashboards
# publish /drive and fight the mux if a second one runs, so enabling is per
# unit and deliberate: `racecar service enable wallfollow`. A unit already
# installed keeps its enable state; one that is running when its unit file
# changes is restarted on the new file. On a car set up before the dashboards
# moved into the driver, setup disables each dashboard whose old clone it
# moves aside, because the old setup enabled it at boot.
#
# Set RACECAR_DASHBOARDS=0 to skip entirely.
#
# Test hooks: RACECAR_SYSTEMD_DIR, RACECAR_SYSTEMCTL, RACECAR_SUDO, and
# RACECAR_DASHBOARDS_DIR (a copy of scripts/dashboards/, so a test never moves
# a car's own checkouts).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(dirname "$SCRIPT_DIR")"
DASH_DIR="${RACECAR_DASHBOARDS_DIR:-$SCRIPT_DIR/dashboards}"
# The template comes from this tree: RACECAR_DASHBOARDS_DIR swaps the scripts, not the template.
TEMPLATE="$SCRIPT_DIR/dashboards/neoracer-app.service.in"
APPS_PY="$PKG_DIR/neoracer_ros2_driver/apps.py"
SYSTEMD_DIR="${RACECAR_SYSTEMD_DIR:-/etc/systemd/system}"
SUDO="${RACECAR_SUDO-sudo}"
SYSTEMCTL="$SUDO ${RACECAR_SYSTEMCTL:-systemctl}"

case "${1:-}" in
    "") ;;
    -h|--help)
        awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "${BASH_SOURCE[0]}"
        exit 0
        ;;
    *)
        echo "usage: setup_dashboards.sh" >&2
        exit 2
        ;;
esac

if [[ "${RACECAR_DASHBOARDS:-1}" == "0" ]]; then
    echo "  RACECAR_DASHBOARDS=0: skipping lab dashboards"
    exit 0
fi

# unit, name, port, dir, script; one tab-separated line per dashboard.
mapfile -t DASHBOARDS < <(python3 "$APPS_PY" list --where dir --fields unit,name,port,dir,script)
if [[ ${#DASHBOARDS[@]} -eq 0 ]]; then
    echo "  no dashboards listed by $APPS_PY" >&2
    exit 1
fi

failed=()
changed=0
updated=()

# Render the template for one app. Every token and Environment=HOME= are
# required anchors; a template missing one is not installed.
render_unit() {
    local name="$1" port="$2" dir="$3" script="$4" token
    for token in '@NAME@' '@PORT@' '@DIR@' '@SCRIPT@' 'Environment=HOME='; do
        if ! grep -qF -- "$token" "$TEMPLATE"; then
            echo "  $(basename "$TEMPLATE"): expected '$token' not found; template changed" >&2
            return 1
        fi
    done
    sed -e "s|@NAME@|$name|g" -e "s|@PORT@|$port|g" \
        -e "s|@DIR@|$dir|g" -e "s|@SCRIPT@|$script|g" \
        "$TEMPLATE"
}

# One registry line: unit, name, port, dir, script.
install_unit() {
    local unit_name name port dir script unit rendered
    IFS=$'\t' read -r unit_name name port dir script <<<"$1"
    unit="$unit_name.service"
    if [[ ! -f "$DASH_DIR/$dir/$script" ]]; then
        echo "  $unit: $dir/$script not found; skipping" >&2
        failed+=("$unit_name (no script)")
        return 1
    fi

    rendered="$(mktemp)"
    if ! render_unit "$name" "$port" "$DASH_DIR/$dir" "$script" >"$rendered"; then
        rm -f "$rendered"
        failed+=("$unit_name (render)")
        return 1
    fi

    if cmp -s "$rendered" "$SYSTEMD_DIR/$unit"; then
        echo "  $unit: already up to date"
    elif $SUDO install -m 0644 "$rendered" "$SYSTEMD_DIR/$unit"; then
        echo "  $unit: installed"
        changed=1
        updated+=("$unit")
    else
        # Called under `|| true`, so errexit is off here; test the install
        # explicitly.
        echo "  $unit: install failed (sudo?)" >&2
        failed+=("$unit_name (install)")
        rm -f "$rendered"
        return 1
    fi
    rm -f "$rendered"
}

echo "==> Rendering and installing units"
for line in "${DASHBOARDS[@]}"; do
    install_unit "$line" || true
done

echo "==> Old dashboard checkouts"
if [[ ${#failed[@]} -gt 0 ]]; then
    # An old unit may still run its checkout, so the checkouts stay where
    # they are until every unit has installed.
    echo "  left in place: not every unit installed"
else
    # The driver's Python package is imported from this tree, so the move
    # works before the workspace is built. It runs as the car user: the car
    # profile and the data root are theirs.
    pypath="$PKG_DIR${PYTHONPATH:+:$PYTHONPATH}"
    # The old setup enabled each dashboard at boot. Each one that still has
    # an old checkout is disabled before the checkout moves, because a later
    # run finds no checkout to go by. Disable leaves a running dashboard
    # running until it is stopped or the car reboots.
    disabled=1
    if old_ids="$(PYTHONPATH="$pypath" python3 "$SCRIPT_DIR/dashboards/checkouts.py" --list "$DASH_DIR")"; then
        for name in $old_ids; do
            if $SYSTEMCTL disable "neoracer-$name.service"; then
                echo "  neoracer-$name.service: disabled at boot (the old setup enabled it)"
            else
                echo "  neoracer-$name.service: disable failed" >&2
                disabled=0
            fi
        done
    else
        disabled=0
    fi
    if [[ $disabled -eq 0 ]]; then
        echo "  left in place: not every old dashboard is disabled"
        failed+=("old checkouts")
    elif ! PYTHONPATH="$pypath" python3 "$SCRIPT_DIR/dashboards/checkouts.py" "$DASH_DIR"; then
        failed+=("old checkouts")
    fi
fi

if [[ $changed -eq 1 ]]; then
    # Not fatal: aborting here would skip the summary of the car's state.
    if $SYSTEMCTL daemon-reload; then
        echo "  systemctl daemon-reload"
    else
        echo "  systemctl daemon-reload failed; run it by hand" >&2
        failed+=("daemon-reload")
    fi
    # A dashboard running from an old checkout or an old unit picks up the
    # new one, with the tuning copied above; try-restart leaves a stopped
    # unit stopped.
    for unit in "${updated[@]}"; do
        $SYSTEMCTL try-restart "$unit" 2>/dev/null || true
    done
fi

if [[ ${#failed[@]} -eq 0 ]]; then
    echo
    echo "Dashboards installed. A new one is stopped and disabled. One driving dashboard at a time:"
    for line in "${DASHBOARDS[@]}"; do
        IFS=$'\t' read -r unit _ port _ _ <<<"$line"
        printf '  racecar service start %-12s http://%s:%s\n' \
            "${unit#neoracer-}" "$(hostname).local" "$port"
    done
fi

if [[ ${#failed[@]} -gt 0 ]]; then
    echo
    echo "Incomplete: ${failed[*]}"
    echo "Re-run 'racecar service install' once the problem is resolved."
    exit 1
fi
exit 0
