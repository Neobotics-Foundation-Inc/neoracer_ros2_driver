#!/bin/bash
# JupyterLab - install + workspace setup for racecar student notebooks.
# Idempotent: re-runs skip work already done.
set -eo pipefail

USER_NAME="${SUDO_USER:-$USER}"
USER_HOME="$(getent passwd "$USER_NAME" | cut -d: -f6)"
JUPYTER_WS="$USER_HOME/jupyter_ws"

# Per-user install. --break-system-packages only exists in pip >= 23.0.1 and
# is only needed on PEP 668 images (Pi-OS bookworm/noble, where this script
# came from); Jammy's pip 22.0.2 errors on it. Probe instead of assuming.
PIP_FLAGS=(--user)
# The help text is read whole. Under pipefail, a pipe into `grep -q` can
# fail pip on a closed pipe although the flag was found.
if [[ "$(pip3 install --help 2>/dev/null)" == *--break-system-packages* ]]; then
    PIP_FLAGS+=(--break-system-packages)
fi

# jupyterlab pulls jupyter_server, ipykernel, tornado, et al; ~100 MB on disk.
if ! command -v "$USER_HOME/.local/bin/jupyter" >/dev/null 2>&1; then
    pip3 install "${PIP_FLAGS[@]}" jupyterlab
fi

# jupyterlab's anyio dependency registers a pytest11 plugin that imports
# _pytest.scope, added in pytest 7. Jammy's apt pytest is 6.2.5, so once
# jupyterlab is installed every `colcon test` run dies during plugin loading,
# before collecting a single test. Put a 7.x in the user site to shadow it;
# 8.x is held back because ROS2 Humble's ament_cmake_pytest targets 6/7.
if ! python3 -c "
import sys
from importlib.metadata import version
sys.exit(0 if int(version('pytest').split('.')[0]) >= 7 else 1)
" >/dev/null 2>&1; then
    pip3 install "${PIP_FLAGS[@]}" "pytest>=7,<8"
fi

# Student-library runtime deps for the v2 racecar-neo library / labs:
#   - ipywidgets: live FPS / joystick / detection widgets in
#     labs/tests/test_async_core_real.ipynb. JupyterLab 4.x renders
#     ipywidgets >= 8 natively (no labextension install needed).
#   - pandas: backs telemetry_real.visualize() reading the recorded CSV.
#   - matplotlib-inline<0.2: matplotlib-inline 0.2.x calls
#     matplotlib.rcParams._get(...), which only exists in matplotlib >= 3.10.
#     Pi-OS bookworm/noble ship apt matplotlib 3.6.3, so on Py3.12 the
#     transitive 0.2.x release (pulled in by ipykernel) breaks plt.subplots()
#     inside Jupyter with AttributeError: 'RcParams' object has no attribute
#     '_get'. Pinning <0.2 here keeps the IPython inline backend usable until
#     someone upgrades apt matplotlib or rebases on a newer Python image.
#
# Not installed: nptyping. Earlier v0.0.8 drafts pinned nptyping<2 because
# the v1 library used the deprecated NDArray[(480, 640, 3), np.uint8] form
# (the v2 nptyping release replaced it with Shape["..."]). On Py3.12 both
# nptyping 1.x and 2.x are broken: 2.x raises InvalidArgumentsError at the
# class def, and 1.x triggers a runaway typing._type_repr recursion that
# adds ~30 s to a cold import. MITUavNeo/uav-neo-library hit the same wall
# and resolved it by dropping nptyping entirely - they ship a 2-line inline
# NDArray stub in every module that needs the syntax. The racecar-neo v2
# library v1.2.0 mirrors that pattern, so nptyping is not a dep here.
LIB_DEPS=(ipywidgets pandas 'matplotlib-inline<0.2')
MISSING_DEPS=()
for dep in "${LIB_DEPS[@]}"; do
    # Strip any version specifier (e.g. 'matplotlib-inline<0.2' -> 'matplotlib-inline')
    # for the import probe; pip handles the constraint on install.
    mod="${dep%%[<>=!~ ]*}"
    if ! sudo -u "$USER_NAME" python3 -c "
import importlib, sys
try:
    m = importlib.import_module('${mod//-/_}')
except Exception:
    sys.exit(1)
# matplotlib-inline 0.2.x calls matplotlib.rcParams._get(...), which only
# exists in matplotlib >= 3.10. Pi-OS bookworm/noble ship apt matplotlib
# 3.6.3, so plt.subplots() inside Jupyter raises AttributeError. Treat
# 0.2.x as 'missing' here so pip downgrades to 0.1.x.
if '${mod}' == 'matplotlib-inline':
    parts = m.__version__.split('.')
    major, minor = int(parts[0]), int(parts[1]) if len(parts) > 1 else 0
    sys.exit(0 if (major, minor) < (0, 2) else 1)
" >/dev/null 2>&1; then
        MISSING_DEPS+=("$dep")
    fi
done
if [ ${#MISSING_DEPS[@]} -gt 0 ]; then
    pip3 install "${PIP_FLAGS[@]}" "${MISSING_DEPS[@]}"
fi

# Notebook root. Empty unless we ship example notebooks later.
if [ ! -d "$JUPYTER_WS" ]; then
    mkdir -p "$JUPYTER_WS"
    cat > "$JUPYTER_WS/README.md" <<'EOF'
# Neoracer Jupyter Workspace

JupyterLab serves this directory at http://<robot>:8888 when
neoracer-jupyter.service is running.

Start a notebook and `import rclpy` - the systemd unit pre-sets
PYTHONPATH/AMENT_PREFIX_PATH/LD_LIBRARY_PATH so ROS2 messages and the
racecar driver are importable.
EOF
    echo "Created $JUPYTER_WS"
fi

# The data root (neoracer_ros2_driver/data_root.py) and its saved maps, linked
# into the JupyterLab file browser, which is rooted at ~/jupyter_ws. The links
# are made here because neoracer-installer removes ~/jupyter_ws.
if [ -r /run/racecar/data_root ]; then
    DATA_ROOT="$(cat /run/racecar/data_root)"
else
    DATA_ROOT="$USER_HOME/neoracer_data"
fi
MAP_ROOT="$DATA_ROOT/maps"
mkdir -p "$MAP_ROOT"
for link in data maps; do
    target="$DATA_ROOT"
    [ "$link" = maps ] && target="$MAP_ROOT"
    if [ -L "$JUPYTER_WS/$link" ] || [ ! -e "$JUPYTER_WS/$link" ]; then
        ln -sfn "$target" "$JUPYTER_WS/$link"
        echo "Linked $JUPYTER_WS/$link -> $target"
    fi
done

# The student library and labs (config/student_library.yaml): the library at
# its pinned tag in /opt/neoracer-os, linked into ~/jupyter_ws/neoracer-os;
# the labs installed when there is no labs folder yet. `racecar update --labs`
# sets RACECAR_LABS_REFRESH to 1, and the labs are installed again from their
# tag; the installer moves the present labs folder to ~/backups first. Without
# network, setup goes on and names the command to run later.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ "${RACECAR_LABS_REFRESH:-0}" = 1 ]; then
    INSTALL=(python3 "$SCRIPT_DIR/student_library.py" install)
else
    INSTALL=(python3 "$SCRIPT_DIR/student_library.py" install --labs-if-missing)
fi
if ! sudo -u "$USER_NAME" "${INSTALL[@]}"; then
    echo "  Student library and labs not installed. Run: racecar library install"
fi
