"""
Checks for the setup scripts, the systemd units, the sudoers file and the lab dashboards' install.

Ported from upstream's test_setup_scripts.py at v0.9.0. The Raspberry Pi,
Coral, RealSense, dot matrix, NVMe, Ethernet and polkit tests are left out,
because the NeoRacer has none of those. The udev rules have their own test
file. The sudoers tests are the NeoRacer's: it uses a sudoers drop-in where
upstream uses polkit rules, which Ubuntu 22.04's polkit 0.105 cannot read.

The dashboard install tests come last. Upstream keeps its TestDashboardScript
in the same file. setup_dashboards.sh runs against a temporary unit folder and
a copy of the dashboards, with sudo and systemctl stubbed, so a test on a car
never moves that car's own old checkouts. checkouts.py runs against a temporary
dashboards folder holding checkouts built the way the old setup_services.sh
cloned them, with the car profile and the data root in temporary folders.
"""

from datetime import datetime
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys

from conftest import load_script
from neoracer_ros2_driver import apps
import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
SCRIPTS = ROOT / 'scripts'

PHASE_SCRIPTS = [
    'setup_ros2.sh',
    'setup_dev_tools.sh',
    'setup_user_env.sh',
    'setup_udev.sh',
    'setup_workspace.sh',
    'setup_ml.sh',
    'setup_jupyter.sh',
    'setup_services.sh',
]
ORCHESTRATOR = 'setup_all.sh'
# setup_services.sh runs it, so setup_all.sh does not name it.
DASHBOARD_SETUP = 'setup_dashboards.sh'
# Shipped but never run by setup_all.sh: it reconfigures the car's network and
# can drop the SSH session that runs the setup.
STANDALONE_SCRIPTS = ['setup_networking.sh']
RUNTIME_SCRIPTS = ['launch_teleop.sh', 'launch_autonomy.sh']
ALL_SCRIPTS = [
    *PHASE_SCRIPTS,
    ORCHESTRATOR,
    DASHBOARD_SETUP,
    *STANDALONE_SCRIPTS,
    *RUNTIME_SCRIPTS,
]

PY_SCRIPTS = sorted(
    str(p.relative_to(SCRIPTS))
    for p in [
        *SCRIPTS.glob('*.py'),
        *SCRIPTS.glob('calibration/*.py'),
        *SCRIPTS.glob('validation/*.py'),
    ]
)
# Entry points run by path or by `ros2 run`; the rest are imported siblings.
PY_ENTRY_POINTS = [
    name for name in PY_SCRIPTS if "if __name__ == '__main__':" in (SCRIPTS / name).read_text()
]

# Enabled at boot.
BOOT_UNITS = ['data', 'teleop', 'watchdog', 'dashboard', 'jupyter', 'mapview', 'battery-guard']
# Installed, started on demand: autonomy by `racecar map`, the terminal app by
# its tile on the 8080 page.
ON_DEMAND_UNITS = ['autonomy', 'terminal']
LAB_UNITS = ['wallfollow', 'camlabel', 'pursuit', 'eps', 'smartfollow', 'linefollow', 'webteleop']
# Started and stopped with no password. neoracer-data is a oneshot that runs
# only at boot.
SUDO_UNITS = [
    'teleop',
    'watchdog',
    'dashboard',
    'jupyter',
    'mapview',
    'battery-guard',
    'autonomy',
    'terminal',
    *LAB_UNITS,
]
SUDOERS = SCRIPTS / 'sudoers.d-neoracer'


def read(name):
    return (SCRIPTS / name).read_text()


def bash_array(text, name):
    """Return the words of a bash array assignment such as `SERVICES=( ... )`."""
    return text.split(f'\n{name}=(', 1)[1].split(')', 1)[0].split()


@pytest.mark.parametrize('name', ALL_SCRIPTS)
def test_script_exists(name):
    assert (SCRIPTS / name).is_file(), f'{name} missing from scripts/'


@pytest.mark.parametrize('name', ALL_SCRIPTS)
def test_script_is_executable(name):
    assert os.access(SCRIPTS / name, os.X_OK), f'{name} missing +x bit'


@pytest.mark.parametrize('name', ALL_SCRIPTS)
def test_script_has_bash_hashbang(name):
    first = read(name).splitlines()[0]
    assert first.startswith('#!'), f'{name} missing shebang'
    assert 'bash' in first, f'{name} should use bash (got: {first!r})'


@pytest.mark.parametrize('name', [*ALL_SCRIPTS, 'racecar-tool.sh'])
def test_script_passes_bash_syntax(name):
    result = subprocess.run(
        ['bash', '-n', str(SCRIPTS / name)], capture_output=True, text=True, timeout=10
    )
    assert result.returncode == 0, f'{name} fails bash -n:\n{result.stderr}'


@pytest.mark.parametrize('name', PY_SCRIPTS)
def test_python_script_compiles(name):
    result = subprocess.run(
        [sys.executable, '-m', 'py_compile', str(SCRIPTS / name)],
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize('name', PY_ENTRY_POINTS)
def test_python_entry_point_is_executable(name):
    path = SCRIPTS / name
    assert path.read_text().startswith('#!/usr/bin/env python3\n'), f'{name} missing shebang'
    assert os.access(path, os.X_OK), f'{name} missing +x bit'


def test_python_entry_points_found():
    assert {'dashboard.py', 'diagnose.py', 'watchdog.py', 'mapview.py'} <= set(PY_ENTRY_POINTS)


def test_orchestrator_calls_every_phase_script():
    text = read(ORCHESTRATOR)
    for phase in PHASE_SCRIPTS:
        assert f'"$SCRIPT_DIR/{phase}"' in text, f'{ORCHESTRATOR} does not run {phase}'
    assert f'"$SCRIPT_DIR/{DASHBOARD_SETUP}"' in read('setup_services.sh')


@pytest.mark.parametrize('name', [*PHASE_SCRIPTS, ORCHESTRATOR])
def test_scripts_fail_fast(name):
    # pipefail catches `wget | dpkg -i` style chains where the first command fails.
    assert 'set -eo pipefail' in read(name), f'{name} should `set -eo pipefail`'


@pytest.mark.parametrize('name', [*PHASE_SCRIPTS, ORCHESTRATOR, DASHBOARD_SETUP])
def test_no_grep_q_after_a_pipe(name):
    # Under pipefail, grep -q exiting at the first match can make the writer
    # fail on a closed pipe, and the check then fails although it matched.
    assert '| grep -q' not in read(name)


def test_no_stray_colcon_dirs_in_package():
    """build/, install/ and log/ live in the workspace root, not the package."""
    for d in ('build', 'install', 'log'):
        stray = ROOT / d
        assert not stray.exists(), (
            f'{stray} exists; colcon was run from the wrong folder. '
            f'Run `colcon build` from ~/ros2_ws, or `racecar build`.'
        )


@pytest.mark.parametrize('name', STANDALONE_SCRIPTS)
def test_standalone_scripts_stay_out_of_the_orchestrator(name):
    assert f'"$SCRIPT_DIR/{name}"' not in read(ORCHESTRATOR)


class TestOneShotSetup:
    """What a car flashed fresh with JetPack needs from setup_all.sh."""

    def all_setup_text(self):
        return '\n'.join(read(s) for s in [*PHASE_SCRIPTS, ORCHESTRATOR])

    @pytest.mark.parametrize(
        'package',
        [
            'ros-humble-ros-base',
            'ros-humble-vision-msgs',
            'ros-humble-robot-state-publisher',
            'ros-humble-xacro',
            'ros-humble-slam-toolbox',
            'ros-humble-nav2-amcl',
            'ros-humble-nav2-map-server',
            'ros-humble-nav2-lifecycle-manager',
            'ros-humble-foxglove-bridge',
            'ros-humble-rosbag2-storage-mcap',
            'ros-humble-topic-tools',
            'ros-humble-diagnostic-updater',
            'python3-pil',
            'python3-scipy',
        ],
    )
    def test_runtime_packages_are_installed(self, package):
        assert package in self.all_setup_text(), package

    def test_refuses_the_wrong_user_root_or_folder(self):
        text = read(ORCHESTRATOR)
        assert text.index('EXPECTED_DIR=') < text.index('sudo -v')
        assert '"$EUID" -eq 0' in text and '"$(id -un)" != "racecar"' in text
        assert 'EXPECTED_DIR="/home/racecar/ros2_ws/src/neoracer_ros2_driver/scripts"' in text

    def test_network_installs_are_pinned(self):
        assert 'LAKI_PIN="${LAKI_PIN:-v' in read('setup_workspace.sh')
        jupyter = read('setup_jupyter.sh')
        pin = re.search(r'LIB_PIN="\$\{LIB_PIN:-([^}]+)\}"', jupyter)
        assert pin and pin.group(1) != 'main', 'the student library must be pinned to a tag'
        assert '--branch "$LIB_PIN"' in jupyter
        for pin in ('ruff==0.16.8', 'black==26.5.1', 'mypy==2.3.1'):
            assert pin in read('setup_dev_tools.sh')

    def test_every_unit_the_tools_manage_is_installed(self):
        # The arrays, not the header comment, which names every unit too.
        services = read('setup_services.sh')
        assert bash_array(services, 'SERVICES') == [f'neoracer-{u}.service' for u in BOOT_UNITS]
        assert bash_array(services, 'INSTALL_ONLY') == [
            f'neoracer-{u}.service' for u in ON_DEMAND_UNITS
        ]

    def test_ros_apt_source_lookup_has_a_fallback(self):
        # Under pipefail an empty lookup would stop the script with no message.
        text = read('setup_ros2.sh')
        assert 'curl -fsS --retry 3' in text and 'ROS_APT_SOURCE_FALLBACK=' in text
        assert "awk -F'\"' '{print $4}' || true)" in text
        assert text.index('apt-get update') < text.index('apt-get install')

    def test_udev_trigger_is_scoped(self):
        # A bare trigger replays every device, the network included.
        text = read('setup_udev.sh')
        assert 'sudo udevadm trigger\n' not in text
        assert 'sudo udevadm trigger --subsystem-match="$subsystem"' in text
        rules = (SCRIPTS / 'udev' / '99-racecar.rules').read_text()
        matched = set(re.findall(r'\bSUBSYSTEM=="([a-z0-9_]+)"', rules))
        loop = re.search(r'for subsystem in ([a-z0-9_ ]+); do', text)
        assert loop and matched <= set(loop.group(1).split()), matched

    def test_a_missing_library_pin_says_so(self):
        # The tag is made when the library release merges; until then the
        # clone fails, and setup names the override.
        text = read('setup_jupyter.sh')
        clone = 'if ! git clone --depth 1 --branch "$LIB_PIN" "$LIB_REPO" "$TMP/lib"; then'
        assert clone in text
        assert 'set LIB_PIN' in text.split(clone, 1)[1].split('\nfi\n', 1)[0]

    def test_every_boot_unit_is_a_status_row(self):
        diag = load_script('diagnose')
        for unit in BOOT_UNITS:
            assert f'neoracer-{unit}' in diag.SERVICE_UNITS, unit

    def test_tool_completion_names_every_unit(self):
        text = read('racecar-tool.sh')
        line = re.search(r'start\|stop\|restart\|logs\|enable\|disable\)\n\s+COMPREPLY=.*', text)
        assert line
        names = set(re.search(r'compgen -W "([^"]+)"', line.group(0)).group(1).split())
        for unit in SUDO_UNITS:
            assert unit in names, unit


class TestRerunOnASetUpCar:
    """A second run, such as `racecar update`, on a car set up before."""

    def test_build_clears_dangling_links_first(self):
        # A file deleted since the last --symlink-install build leaves a link,
        # and the build fails when setuptools copies it.
        text = read('setup_workspace.sh')
        assert 'find "$tree" -xtype l -print0' in text
        assert text.index('-xtype l') < text.rindex('colcon build')

    def test_old_autonomy_unit_is_disabled_before_the_new_one_is_installed(self):
        # The pre-0.9.0 unit could be enabled at boot. Its boot link would
        # start the new unit at boot too, so setup stops the old unit and
        # removes the link, even one whose unit file is gone.
        text = read('setup_services.sh')
        assert 'SYSTEMD_DIR="${RACECAR_SYSTEMD_DIR:-/etc/systemd/system}"' in text
        assert 'link="$SYSTEMD_DIR/multi-user.target.wants/$svc"' in text
        assert 'if [[ -L "$link" ]]; then' in text
        remove = text.index('sudo rm -f "$link"')
        assert text.index('sudo systemctl stop "$svc"') < remove
        assert remove < text.index('install_if_changed "$src" "$dst" 0644')

    def test_local_yaml_is_not_installed(self):
        # Per-car files from before the car profile; profile migrate moves them.
        setup_py = (ROOT / 'setup.py').read_text()
        assert "if not f.endswith('.local.yaml')" in setup_py

    def test_a_running_car_starts_what_this_run_enabled(self):
        # `racecar update` from 0.6.x restarts only the units its older tool
        # lists, so the map viewer would otherwise wait for a reboot.
        text = read('setup_services.sh')
        assert 'newly_enabled+=("$svc")' in text
        start = text.index('if systemctl is-active --quiet neoracer-teleop.service; then')
        assert 'for svc in "${newly_enabled[@]}"; do' in text[start:]
        assert text.index('newly_enabled+=("$svc")') < start


SERVICES_SUDO = r"""#!/bin/bash
# Stub: an install, a removal or a comparison in RACECAR_SYSTEMD_DIR runs;
# every other call is logged. Enabling the unit named in RC_ENABLE_FAILS fails.
case "$1" in install|rm|cmp) in_units=1 ;; *) in_units=0 ;; esac
if [[ $in_units == 1 && "${!#}" == "$RACECAR_SYSTEMD_DIR"/* ]]; then
    exec "$@"
fi
echo "sudo $*" >> "$RC_LOG"
[[ "$*" != "systemctl enable ${RC_ENABLE_FAILS:-}" ]]
"""
SERVICES_SYSTEMCTL = r"""#!/bin/bash
# Stub: is-enabled and is-active answer from RC_ENABLED and RC_ACTIVE; every
# other call is logged.
args=()
for a in "$@"; do [[ "$a" == --quiet ]] || args+=("$a"); done
case "${args[0]}" in
    is-enabled) [[ " $RC_ENABLED " == *" ${args[1]} "* ]] ;;
    is-active) [[ " $RC_ACTIVE " == *" ${args[1]} "* ]] ;;
    list-unit-files) ;;
    *) echo "systemctl ${args[*]}" >> "$RC_LOG" ;;
esac
"""


class TestEnableState:
    """
    setup_services.sh enables a unit at its first install and never after.

    The script runs against stub sudo and systemctl commands and a temporary
    unit folder, so a run on a car never installs, enables or starts anything.
    """

    def run(self, tmp_path, installed=(), enabled=(), active=(), code=0, **env_extra):
        units = tmp_path / 'units'
        units.mkdir(exist_ok=True)
        for svc in installed:
            (units / svc).write_text('an older unit file\n')
        stubs = tmp_path / 'bin'
        stubs.mkdir(exist_ok=True)
        for name, body in (('sudo', SERVICES_SUDO), ('systemctl', SERVICES_SYSTEMCTL)):
            (stubs / name).write_text(body)
            (stubs / name).chmod(0o755)
        log = tmp_path / 'calls.log'
        log.write_text('')
        env = {
            **os.environ,
            'PATH': f'{stubs}:{os.environ["PATH"]}',
            'RACECAR_SYSTEMD_DIR': str(units),
            'RACECAR_DASHBOARDS': '0',
            'RC_LOG': str(log),
            'RC_ENABLED': ' '.join(enabled),
            'RC_ACTIVE': ' '.join(active),
            **env_extra,
        }
        result = subprocess.run(
            ['bash', str(SCRIPTS / 'setup_services.sh')],
            capture_output=True,
            text=True,
            timeout=30,
            env=env,
        )
        assert result.returncode == code, result.stdout + result.stderr
        return result.stdout, log.read_text().splitlines()

    def boot_units(self):
        return [f'neoracer-{u}.service' for u in BOOT_UNITS]

    def test_a_first_install_enables_every_boot_unit(self, tmp_path):
        out, calls = self.run(tmp_path)
        enabled = [c.split()[-1] for c in calls if c.startswith('sudo systemctl enable')]
        assert enabled == self.boot_units()
        assert (tmp_path / 'units' / 'neoracer-autonomy.service').is_file()
        assert not any(c.startswith('sudo systemctl start') for c in calls)

    def test_a_unit_disabled_on_the_car_stays_disabled(self, tmp_path):
        units = [*self.boot_units(), 'neoracer-autonomy.service']
        kept_on = [u for u in self.boot_units() if u != 'neoracer-mapview.service']
        out, calls = self.run(tmp_path, installed=units, enabled=kept_on)
        assert not any(c.startswith('sudo systemctl enable') for c in calls)
        assert 'neoracer-mapview.service: installed before; enable state kept' in out
        assert out.count('already enabled') == len(kept_on)

    def test_an_upgrade_enables_and_starts_only_the_new_unit(self, tmp_path):
        # A 0.6.x car has no map viewer unit. Its jupyter unit was disabled
        # by hand, and stays so.
        old = [u for u in self.boot_units() if u != 'neoracer-mapview.service']
        on = [u for u in old if u != 'neoracer-jupyter.service']
        out, calls = self.run(
            tmp_path, installed=old, enabled=on, active=['neoracer-teleop.service']
        )
        changes = [
            c for c in calls if c.startswith(('sudo systemctl enable', 'sudo systemctl start'))
        ]
        assert changes == [
            'sudo systemctl enable neoracer-mapview.service',
            'sudo systemctl start neoracer-mapview.service',
        ]
        assert 'neoracer-jupyter.service: installed before; enable state kept' in out

    def test_a_failed_first_enable_is_retried_on_the_next_run(self, tmp_path):
        # The first run stops at the map viewer's enable. Its new file is
        # removed again, so the next run counts it as a first install. The
        # units enabled before the failure keep their files; the units after
        # it were never enabled, so their new files go too.
        units = tmp_path / 'units'
        self.run(tmp_path, code=1, RC_ENABLE_FAILS='neoracer-mapview.service')
        assert not (units / 'neoracer-mapview.service').exists()
        failed_at = self.boot_units().index('neoracer-mapview.service')
        rest = failed_at + 1
        before, after = self.boot_units()[:failed_at], self.boot_units()[rest:]
        assert all((units / u).is_file() for u in before)
        assert after and not any((units / u).exists() for u in after)
        out, calls = self.run(tmp_path, enabled=before)
        enabled = [c.split()[-1] for c in calls if c.startswith('sudo systemctl enable')]
        assert enabled == ['neoracer-mapview.service', *after]


JUPYTER_GIT = r"""#!/bin/bash
# Stub: `git clone` makes a one-file library or labs tree at its last
# argument, and every call is logged. A clone of a repository named in
# RC_CLONE_FAILS fails.
echo "git $*" >> "$RC_LOG"
[[ "$1" == clone ]] || exit 0
repo="${@: -2:1}"
dest="${!#}"
for name in ${RC_CLONE_FAILS:-}; do
    if [[ "$repo" == */"$name" ]]; then exit 128; fi
done
mkdir -p "$dest/.git"
case "$repo" in
    */racecar-neo-library)
        mkdir -p "$dest/library"
        echo '# library from the pin' > "$dest/library/racecar_core.py" ;;
    */neoracer-labs)
        mkdir -p "$dest/lab_a"
        echo '# shipped lab' > "$dest/lab_a/lab_a.py" ;;
esac
"""
JUPYTER_MKTEMP = """#!/bin/bash
# Stub: `mktemp -d` makes its folder under TMPDIR, as GNU mktemp does on the
# car. The Mac's mktemp ignores TMPDIR.
exec {mktemp} -d "$TMPDIR/tmp.XXXXXXXXXX"
"""
LABS_KEPT = "Labs left unchanged. Run 'racecar update --labs' to refresh them."


class TestStudentLibraryAndLabs:
    """
    setup_jupyter.sh replaces the library on every run and copies the labs only when asked.

    The part of the script from its "Student library + labs." banner to the
    end runs on its own, against a stub git, a temporary HOME and a temporary
    TMPDIR. A run on a car never fetches anything, installs a pip package, or
    touches the car's own labs, library or data root.
    """

    def run(self, tmp_path, **env_extra):
        text = read('setup_jupyter.sh')
        assert 'JUPYTER_WS="$USER_HOME/jupyter_ws"' in text
        part = text.split('\n# Student library + labs.\n', 1)[1]
        script = tmp_path / 'student_side.sh'
        script.write_text('#!/bin/bash\nset -eo pipefail\nJUPYTER_WS="$HOME/jupyter_ws"\n' + part)
        stubs = self.stubs(tmp_path)
        (tmp_path / 'tmp').mkdir(exist_ok=True)
        log = tmp_path / 'calls.log'
        log.write_text('')
        skip = ('RACECAR_LABS_REFRESH', 'LIB_REPO', 'LIB_PIN', 'LABS_REPO', 'LABS_PIN')
        env = {k: v for k, v in os.environ.items() if k not in skip}
        env.update(
            {
                'HOME': str(self.home(tmp_path)),
                'PATH': f'{stubs}:{os.environ["PATH"]}',
                'PYTHONUSERBASE': str(self.home(tmp_path) / '.local'),
                'RC_LOG': str(log),
                'TMPDIR': str(tmp_path / 'tmp'),
                **env_extra,
            }
        )
        result = subprocess.run(
            ['bash', str(script)], capture_output=True, text=True, timeout=30, env=env
        )
        return result, log.read_text().splitlines()

    def stubs(self, tmp_path):
        stubs = tmp_path / 'bin'
        if not stubs.exists():
            stubs.mkdir()
            (stubs / 'git').write_text(JUPYTER_GIT)
            (stubs / 'mktemp').write_text(
                JUPYTER_MKTEMP.format(mktemp=shlex.quote(shutil.which('mktemp')))
            )
            for name in ('git', 'mktemp'):
                (stubs / name).chmod(0o755)
            (stubs / 'python3').symlink_to(sys.executable)
        return stubs

    def home(self, tmp_path):
        home = tmp_path / 'home'
        home.mkdir(exist_ok=True)
        return home

    def neo(self, tmp_path):
        return self.home(tmp_path) / 'jupyter_ws' / 'neoracer-os'

    def pth(self, tmp_path):
        out = subprocess.run(
            [sys.executable, '-c', 'import site; print(site.getusersitepackages())'],
            capture_output=True,
            text=True,
            env=dict(
                os.environ,
                HOME=str(self.home(tmp_path)),
                PYTHONUSERBASE=str(self.home(tmp_path) / '.local'),
            ),
        ).stdout.strip()
        return Path(out) / 'racecar_student.pth'

    def select(self, tmp_path, library):
        pth = self.pth(tmp_path)
        pth.parent.mkdir(parents=True, exist_ok=True)
        pth.write_text(f'{library}\n')
        return pth

    def edited_labs(self, tmp_path):
        """Make the labs folder of a car set up before, with one shipped lab edited."""
        lab = self.neo(tmp_path) / 'labs' / 'lab_a' / 'lab_a.py'
        lab.parent.mkdir(parents=True)
        lab.write_text('# student edit\n')
        return lab

    def fetched_labs(self, calls):
        return any('neoracer-labs' in c for c in calls)

    def backups(self, tmp_path):
        return sorted(self.neo(tmp_path).glob('labs-backup-*'))

    def test_a_first_install_copies_the_labs(self, tmp_path):
        result, calls = self.run(tmp_path)
        assert result.returncode == 0, result.stdout + result.stderr
        labs = self.neo(tmp_path) / 'labs'
        assert (labs / 'lab_a' / 'lab_a.py').read_text() == '# shipped lab\n'
        assert not (labs / '.git').exists()
        assert self.fetched_labs(calls)
        assert not self.backups(tmp_path)
        assert self.pth(tmp_path).read_text() == f'{self.neo(tmp_path) / "library"}\n'
        assert not list((tmp_path / 'tmp').iterdir())

    @pytest.mark.parametrize('pin', [None, 'labs-test-branch'])
    def test_the_labs_are_cloned_at_their_pin(self, tmp_path, pin):
        # The labs are pinned like the library: the tag made for this driver
        # release by default, or the LABS_PIN a test car sets.
        env = {} if pin is None else {'LABS_PIN': pin}
        result, calls = self.run(tmp_path, **env)
        assert result.returncode == 0, result.stdout + result.stderr
        clones = [c for c in calls if c.startswith('git clone') and 'neoracer-labs' in c]
        assert len(clones) == 1
        assert f'--branch {pin or "v0.9.2-neobotics"} ' in clones[0]
        assert f'Fetching labs ({pin or "v0.9.2-neobotics"})...' in result.stdout

    @pytest.mark.parametrize('refresh', [None, '0'])
    def test_a_rerun_leaves_the_labs_alone_and_does_not_fetch_them(self, tmp_path, refresh):
        lab = self.edited_labs(tmp_path)
        env = {} if refresh is None else {'RACECAR_LABS_REFRESH': refresh}
        result, calls = self.run(tmp_path, **env)
        assert result.returncode == 0, result.stdout + result.stderr
        assert lab.read_text() == '# student edit\n'
        assert not self.fetched_labs(calls)
        assert LABS_KEPT in result.stdout.splitlines()
        assert not self.backups(tmp_path)

    def test_a_refresh_backs_up_the_labs_then_replaces_the_shipped_files(self, tmp_path):
        lab = self.edited_labs(tmp_path)
        own = self.neo(tmp_path) / 'labs' / 'my_lab.py'
        own.write_text('# student file\n')
        result, calls = self.run(tmp_path, RACECAR_LABS_REFRESH='1')
        assert result.returncode == 0, result.stdout + result.stderr
        backups = self.backups(tmp_path)
        assert len(backups) == 1
        assert re.fullmatch(r'labs-backup-\d{8}-\d{6}', backups[0].name)
        assert (backups[0] / 'lab_a' / 'lab_a.py').read_text() == '# student edit\n'
        assert (backups[0] / 'my_lab.py').read_text() == '# student file\n'
        assert f'Labs backed up to {backups[0]}' in result.stdout
        assert lab.read_text() == '# shipped lab\n'
        assert own.read_text() == '# student file\n'
        assert LABS_KEPT not in result.stdout

    def test_every_run_replaces_the_library(self, tmp_path):
        self.edited_labs(tmp_path)
        old = self.neo(tmp_path) / 'library'
        old.mkdir()
        (old / 'racecar_core.py').write_text('# old library\n')
        (old / 'stale.py').write_text('')
        result, _ = self.run(tmp_path)
        assert result.returncode == 0, result.stdout + result.stderr
        assert (old / 'racecar_core.py').read_text() == '# library from the pin\n'
        assert not (old / 'stale.py').exists()

    def test_another_selected_library_is_kept(self, tmp_path):
        self.edited_labs(tmp_path)
        mine = self.home(tmp_path) / 'jupyter_ws' / 'my-library' / 'library'
        mine.mkdir(parents=True)
        (mine / 'racecar_core.py').write_text('')
        pth = self.select(tmp_path, mine)
        result, _ = self.run(tmp_path)
        assert result.returncode == 0, result.stdout + result.stderr
        assert pth.read_text() == f'{mine}\n'
        assert f'Library selection kept: {mine}' in result.stdout.splitlines()

    @pytest.mark.parametrize('folder', ['missing', 'without racecar_core.py'])
    def test_a_selection_whose_library_is_gone_is_reset(self, tmp_path, folder):
        # racecar library --select and --list count a folder as a library only
        # when it holds racecar_core.py.
        self.edited_labs(tmp_path)
        gone = self.home(tmp_path) / 'jupyter_ws' / 'old-library' / 'library'
        if folder != 'missing':
            gone.mkdir(parents=True)
        pth = self.select(tmp_path, gone)
        result, _ = self.run(tmp_path)
        assert result.returncode == 0, result.stdout + result.stderr
        assert pth.read_text() == f'{self.neo(tmp_path) / "library"}\n'
        assert 'Library selection kept' not in result.stdout

    @pytest.mark.parametrize('repo', ['racecar-neo-library', 'neoracer-labs'])
    def test_a_failed_fetch_changes_nothing(self, tmp_path, repo):
        lab = self.edited_labs(tmp_path)
        old = self.neo(tmp_path) / 'library'
        old.mkdir()
        (old / 'racecar_core.py').write_text('# old library\n')
        pth = self.select(tmp_path, old)
        result, _ = self.run(tmp_path, RACECAR_LABS_REFRESH='1', RC_CLONE_FAILS=repo)
        assert result.returncode == 1
        assert 'the labs on the car' in result.stderr
        assert lab.read_text() == '# student edit\n'
        assert (old / 'racecar_core.py').read_text() == '# old library\n'
        assert pth.read_text() == f'{old}\n'
        assert not self.backups(tmp_path)
        assert not list((tmp_path / 'tmp').iterdir())

    def test_a_failed_backup_leaves_no_temp_folder(self, tmp_path):
        # A stub date gives the backup the name of a folder already there,
        # as two refreshes in one second would, so its mkdir fails.
        lab = self.edited_labs(tmp_path)
        date = self.stubs(tmp_path) / 'date'
        date.write_text('#!/bin/bash\necho 20260101-000000\n')
        date.chmod(0o755)
        taken = self.neo(tmp_path) / 'labs-backup-20260101-000000'
        taken.mkdir()
        result, _ = self.run(tmp_path, RACECAR_LABS_REFRESH='1')
        assert result.returncode == 1
        assert lab.read_text() == '# student edit\n'
        assert not list(taken.iterdir())
        assert not (self.neo(tmp_path) / 'library').exists()
        assert not list((tmp_path / 'tmp').iterdir())


class TestLaunchWrapper:
    """launch_teleop.sh is what neoracer-teleop.service and `racecar teleop` run."""

    def test_creates_log_dir_and_symlink(self):
        text = read('launch_teleop.sh')
        assert 'mkdir -p "$LOG_DIR"' in text
        assert 'ln -sfn "$LOG_DIR" "$HOME/logs/latest.tmp"' in text
        assert 'mv -Tf "$HOME/logs/latest.tmp" "$HOME/logs/latest"' in text

    def test_log_mirror_starts_before_any_output(self):
        text = read('launch_teleop.sh')
        assert text.index('exec &> >(tee -a "$LOG_DIR/teleop.log")') < text.index('echo ')

    def test_sweeps_fastrtps_shm_orphans(self):
        assert '/dev/shm/fastrtps_port' in read('launch_teleop.sh')

    def test_execs_ros2_launch(self):
        # `exec` lets systemd track the launch PID.
        assert 'exec ros2 launch neoracer_ros2_driver teleop.launch.py' in read('launch_teleop.sh')


class TestSystemdServices:
    @pytest.mark.parametrize('name', [*BOOT_UNITS, *ON_DEMAND_UNITS])
    def test_runs_as_racecar_user(self, name):
        text = read(f'neoracer-{name}.service')
        assert '[Unit]' in text and '[Service]' in text
        assert 'User=racecar' in text and 'Group=racecar' in text

    @pytest.mark.parametrize('name', BOOT_UNITS)
    def test_boot_units_are_wanted_by_multi_user(self, name):
        text = read(f'neoracer-{name}.service')
        assert '[Install]' in text and 'WantedBy=multi-user.target' in text

    def test_autonomy_is_never_started_at_boot(self):
        # Mapping at boot would build an unsaved map and take CPU from every lab.
        text = read('neoracer-autonomy.service')
        assert '[Install]' not in text
        assert 'BindsTo=neoracer-teleop.service' in text
        services = read('setup_services.sh')
        listed = services.split('SERVICES=(', 1)[1].split(')', 1)[0].split()
        assert 'neoracer-autonomy.service' not in listed
        assert 'neoracer-autonomy.service' in bash_array(services, 'INSTALL_ONLY')

    def test_watchdog_bindsto_teleop(self):
        text = read('neoracer-watchdog.service')
        assert 'BindsTo=neoracer-teleop.service' in text
        assert 'After=neoracer-teleop.service' in text
        assert 'watchdog.py' in text

    def test_mapview_independent_of_teleop(self):
        # The page offers "Start mapping" while teleop and autonomy are down.
        text = read('neoracer-mapview.service')
        assert 'teleop' not in text.split('[Service]')[0]
        assert 'scripts/mapview.py' in text

    def test_teleop_wants_watchdog(self):
        # Starting teleop, by hand or at boot, pulls the watchdog along.
        assert 'Wants=neoracer-watchdog.service' in read('neoracer-teleop.service')

    def test_teleop_calls_launch_wrapper(self):
        assert 'launch_teleop.sh' in read('neoracer-teleop.service')

    def test_battery_guard_independent_of_teleop(self):
        # The guard keeps watching across teleop restarts.
        text = read('neoracer-battery-guard.service')
        assert 'teleop' not in text.split('[Service]')[0]
        assert 'scripts/battery_guard.py' in text
        assert 'Restart=always' in text

    def test_battery_guard_enabled_by_setup_services(self):
        services = read('setup_services.sh')
        assert 'neoracer-battery-guard.service' in bash_array(services, 'SERVICES')
        assert 'neoracer-battery-guard.service' not in bash_array(services, 'INSTALL_ONLY')

    def test_battery_guard_unit_fits_the_car(self):
        # ros_exec.sh (Humble's setup file), the data root first for the CSV
        # log, and no discovery range: the car's other units set none either.
        text = read('neoracer-battery-guard.service')
        assert 'scripts/ros_exec.sh python3 ' in text and 'source /opt/ros' not in text
        assert 'Wants=neoracer-data.service' in text and 'After=neoracer-data.service' in text
        assert 'EnvironmentFile=-/run/racecar/environment' in text
        assert 'ROS_AUTOMATIC_DISCOVERY_RANGE' not in text
        assert 'jazzy' not in text


class TestSetupAllPhases:
    """setup_all.sh --from / --skip and the resume hint on a failed phase."""

    def _run(self, *args, body='for n in 3 4 7; do echo "$n:"; phase $n true; done'):
        text = read(ORCHESTRATOR)
        start, end = text.index('PHASES='), text.index('SCRIPT_DIR=')
        head = text[start:end]
        script = f'set -eo pipefail\n{head}\n{body}\n'
        return subprocess.run(
            ['bash', '-c', script, 'setup_all', *args], capture_output=True, text=True
        )

    def test_every_phase_runs_through_phase(self):
        text = read(ORCHESTRATOR)
        assert f'PHASES={len(PHASE_SCRIPTS)}\n' in text
        for n in range(1, len(PHASE_SCRIPTS) + 1):
            assert f'\nphase {n} ' in text, n
            assert f'[{n}/$PHASES]' in text, n

    def test_from_skips_earlier_phases(self):
        out = self._run('--from', '4').stdout
        assert out.split('4:')[0].count('skipped') == 1 and 'skipped' not in out.split('4:')[1]

    def test_skip_list(self):
        out = self._run('--skip', '4,7').stdout
        assert out.count('skipped') == 2 and out.index('3:') < out.index('skipped')

    @pytest.mark.parametrize(
        'args', [('--from',), ('--from', '0'), ('--from', '9'), ('--skip', 'x'), ('--bogus',)]
    )
    def test_bad_options_exit_2(self, args):
        assert self._run(*args).returncode == 2

    def test_help_lists_the_options(self):
        result = self._run('--help')
        assert result.returncode == 0
        assert '--from N' in result.stdout and '--skip N' in result.stdout

    def test_failed_phase_names_the_resume_command(self):
        result = self._run(body='phase 5 false; echo after')
        assert result.returncode == 1 and 'after' not in result.stdout
        assert 'bash scripts/setup_all.sh --from 5' in result.stderr


def test_terminal_app_packages_are_installed_by_setup():
    # A fresh car must get what scripts/terminal.py runs: ttyd, PAM for Python, tmux.
    text = read('setup_dev_tools.sh')
    for package in ('ttyd', 'python3-pampy', 'tmux'):
        assert f' {package}' in text, package


class TestTerminalUnit:
    """neoracer-terminal.service: installed, not enabled, started from the 8080 tile."""

    UNIT = SCRIPTS / 'neoracer-terminal.service'

    def test_installed_not_enabled(self):
        services = read('setup_services.sh')
        assert 'neoracer-terminal.service' in bash_array(services, 'INSTALL_ONLY')
        assert 'neoracer-terminal.service' not in bash_array(services, 'SERVICES')

    def test_private_socket_folder_and_panes_end_with_the_app(self):
        text = self.UNIT.read_text()
        assert 'RuntimeDirectory=neoracer-terminal' in text
        assert 'RuntimeDirectoryMode=0700' in text
        assert 'KillMode=control-group' in text
        assert 'User=racecar' in text and 'scripts/terminal.py' in text

    def test_packaged_ttyd_service_is_turned_off(self):
        text = read('setup_dev_tools.sh')
        assert 'sudo systemctl disable --now ttyd.service' in text
        assert text.index('ttyd python3-pampy') < text.index('disable --now ttyd.service')

    def test_pam_file_installed_by_setup(self):
        pam = read('pam.d-neoracer-terminal')
        assert '@include common-auth' in pam and 'pam_faildelay.so' not in pam
        # The delay after a wrong password is terminal.py's.
        assert 'terminal.py' in pam and '3 s' in pam
        setup = read('setup_user_env.sh')
        assert 'PAM_DST="/etc/pam.d/neoracer-terminal"' in setup
        assert 'PAM_SRC="${SCRIPT_DIR}/pam.d-neoracer-terminal"' in setup
        assert setup.index('SCRIPT_DIR="$(cd') < setup.index('PAM_SRC=')

    def test_unit_fits_the_car(self):
        # ros_exec.sh (Humble's setup file), the data root first for the
        # scrollback exports, the NeoRacer package path, and no discovery
        # range, as the other units.
        text = self.UNIT.read_text()
        assert 'Description=Neoracer Terminal (port 8091)' in text
        assert 'scripts/ros_exec.sh python3 ' in text and 'source /opt/ros' not in text
        assert 'src/neoracer_ros2_driver/scripts/terminal.py' in text
        assert 'Wants=neoracer-data.service' in text and 'After=neoracer-data.service' in text
        assert 'EnvironmentFile=-/run/racecar/environment' in text
        assert 'ROS_AUTOMATIC_DISCOVERY_RANGE' not in text
        assert 'jazzy' not in text and 'racecar-terminal' not in text

    def test_one_name_for_the_unit_the_socket_the_pam_service_and_the_folder(self):
        # From SSH: tmux -L neoracer-terminal attach -t rcn-<id>.
        source = read('terminal.py')
        assert "TMUX_SOCKET = 'neoracer-terminal'" in source
        assert "PAM_SERVICE = 'neoracer-terminal'" in source
        assert "/ 'neoracer-terminal'" in source
        assert 'RuntimeDirectory=neoracer-terminal' in self.UNIT.read_text()
        assert (SCRIPTS / 'pam.d-neoracer-terminal').is_file()

    def test_setup_says_the_tile_starts_it(self):
        text = read('setup_services.sh')
        assert 'neoracer-terminal is installed and starts from the Terminal tile' in text


class TestSudoers:
    """/etc/sudoers.d/neoracer, installed from scripts/sudoers.d-neoracer."""

    RULE = re.compile(r'/usr/bin/systemctl (start|stop|restart) (neoracer-[a-z-]+\.service)')

    def rules(self):
        text = SUDOERS.read_text()
        return {(m.group(1), m.group(2)) for m in self.RULE.finditer(text)}

    def test_every_rule_names_one_unit_and_one_verb(self):
        # In sudoers * also matches spaces, so a wildcard would allow other
        # units and options.
        body = [ln for ln in SUDOERS.read_text().splitlines() if not ln.startswith('#')]
        assert not any('*' in ln for ln in body)
        commands = [
            ln.strip().rstrip(', \\') for ln in body if ln.strip().startswith('/usr/bin/systemctl')
        ]
        assert commands and all(self.RULE.fullmatch(c) for c in commands), commands

    def test_grants_only_the_racecar_user_with_no_password(self):
        grants = [ln for ln in SUDOERS.read_text().splitlines() if 'NOPASSWD' in ln]
        assert grants == ['racecar ALL=(root) NOPASSWD: NEORACER_CORE, NEORACER_LABS']

    def test_every_managed_unit_has_start_stop_and_restart(self):
        rules = self.rules()
        for name in SUDO_UNITS:
            for verb in ('start', 'stop', 'restart'):
                assert (verb, f'neoracer-{name}.service') in rules, (verb, name)

    def test_every_unit_in_the_file_is_installed(self):
        named = {unit for _, unit in self.rules()}
        shipped = {p.name for p in SCRIPTS.glob('neoracer-*.service')}
        # The dashboards' units are rendered from the registry at install.
        shipped |= {f"{a['unit']}.service" for a in apps.all_apps() if a.get('dir')}
        assert named <= shipped, named - shipped

    def test_setup_checks_the_file_before_installing_it(self):
        text = read('setup_services.sh')
        check = text.index('sudo visudo -cf "$SUDOERS_SRC"')
        install = text.index('sudo install -o root -g root -m 0440 "$SUDOERS_SRC" "$SUDOERS_TMP"')
        rename = text.index('sudo mv -f "$SUDOERS_TMP" "$SUDOERS_DST"')
        assert check < install < rename
        assert 'SUDOERS_DST="/etc/sudoers.d/neoracer"' in text
        # sudo skips a file in /etc/sudoers.d whose name has a dot, so it never
        # reads the copy before the rename.
        tmp = re.search(r'SUDOERS_TMP="/etc/sudoers\.d/([^"]+)"', text)
        assert tmp and '.' in tmp.group(1)

    def test_an_installed_file_with_the_wrong_mode_is_replaced(self):
        # A copy made by hand with the same text but another mode or owner is
        # installed again as root, 0440.
        text = read('setup_services.sh')
        mode = '"$(sudo stat -c \'%a %U %G\' "$SUDOERS_DST" 2>/dev/null)" == "440 root root"'
        assert mode in text

    def test_visudo_parses_the_file(self):
        visudo = shutil.which('visudo') or next(
            (p for p in ('/usr/sbin/visudo', '/sbin/visudo') if os.access(p, os.X_OK)), None
        )
        if visudo is None:
            pytest.skip('visudo is not installed')
        result = subprocess.run(
            [visudo, '-cf', str(SUDOERS)], capture_output=True, text=True, timeout=10
        )
        assert result.returncode == 0, result.stdout + result.stderr

    def test_every_unit_the_python_callers_manage_is_in_the_file(self):
        # The 8080 page and `racecar map` run `sudo -n systemctl` with these
        # names; one missing from the file would fail with no password prompt.
        named = {unit for _, unit in self.rules()}
        dashboard = load_script('dashboard')
        map_control = load_script('map_control')
        for script, units in (
            ('dashboard.py', {dashboard.TELEOP_UNIT, dashboard.AUTONOMY_UNIT}),
            ('map_control.py', {map_control.UNIT, map_control.TELEOP_UNIT}),
        ):
            assert all(u.endswith('.service') for u in units), (script, units)
            assert units <= named, (script, units)

    def test_tool_calls_systemctl_one_full_unit_at_a_time(self):
        # A call naming several units, or a unit without .service, would not
        # match a rule and would ask for the password.
        text = read('racecar-tool.sh')
        calls = re.findall(r'sudo systemctl (\S+) (.+)', text)
        assert calls
        for verb, rest in calls:
            assert rest.rstrip().endswith('.service"') or rest.rstrip().endswith(
                '.service" || return'
            ), (verb, rest)
        assert not re.search(r'sudo systemctl \S+ "\$\{[a-z]+\[@\]\}"', text)


DASH = SCRIPTS / 'dashboards'
SETUP = SCRIPTS / 'setup_dashboards.sh'
# The ids, ports and units shared with the 8080 apps page (F32).
TABLE = {
    'wallfollow': 8081,
    'camlabel': 8082,
    'pursuit': 8083,
    'eps': 8084,
    'smartfollow': 8085,
    'linefollow': 8086,
    'webteleop': 8087,
}
# Each dashboard's script and yaml name.
STEMS = {name: name for name in TABLE} | {'webteleop': 'teleop'}
NOW = datetime(2026, 11, 17, 12, 0, 0)


@pytest.fixture(scope='module')
def co():
    return load_script('checkouts')


def tree_copy(tmp_path):
    """Copy the seven dashboard folders, so a test never moves a car's own checkouts."""
    out = tmp_path / 'dashboards'
    if not out.exists():
        for name in TABLE:
            shutil.copytree(DASH / name, out / name, ignore=shutil.ignore_patterns('__pycache__'))
    return out


def run_setup(tmp_path, units, systemctl='true', **env):
    """Run setup_dashboards.sh on a copy of the tree, with every car folder in tmp_path."""
    home = tmp_path / 'home'
    home.mkdir(exist_ok=True)
    full = {
        **os.environ,
        'HOME': str(home),
        'RACECAR_SYSTEMD_DIR': str(units),
        'RACECAR_SUDO': '',
        'RACECAR_SYSTEMCTL': systemctl,
        'RACECAR_CONFIG_DIR': str(tmp_path / 'profile'),
        'RACECAR_DATA_DIR': str(tmp_path / 'data'),
        'RACECAR_DASHBOARDS_DIR': str(tree_copy(tmp_path)),
        **env,
    }
    return subprocess.run(['bash', str(SETUP)], capture_output=True, text=True, env=full)


@pytest.fixture(scope='module')
def text():
    return SETUP.read_text()


class TestSetupScript:

    def test_never_enables_or_starts(self, text):
        # Six publish /drive; enabling them all would put six publishers on
        # the mux at boot.
        assert 'systemctl enable' not in text
        assert 'systemctl start' not in text

    def test_needs_no_network(self, text):
        assert 'git clone' not in text and 'git fetch' not in text

    def test_verifies_every_substitution_token(self, text):
        # A template that stops carrying a token has changed shape; installing
        # the result anyway would point the unit at the wrong directory.
        for token in ('@NAME@', '@PORT@', '@DIR@', '@SCRIPT@', 'Environment=HOME='):
            assert token in text

    def test_does_not_add_a_discovery_range(self, text):
        # Upstream's discovery scope (D6) is not ported.
        assert 'ROS_AUTOMATIC_DISCOVERY_RANGE' not in text

    def test_env_var_skips_the_phase(self, tmp_path):
        r = run_setup(tmp_path, tmp_path / 'units', RACECAR_DASHBOARDS='0')
        assert r.returncode == 0 and 'skipping' in r.stdout

    def test_dashboards_come_from_the_app_registry(self, text):
        assert '"$APPS_PY" list --where dir' in text
        assert 'DASHBOARDS=(' not in text
        assert [a['id'] for a in apps.all_apps() if a.get('dir')] == list(TABLE)

    def test_one_template_for_every_dashboard(self):
        body = (DASH / 'neoracer-app.service.in').read_text()
        assert 'scripts/ros_exec.sh python3 @DIR@/@SCRIPT@' in body
        assert 'source /opt/ros' not in body and 'jazzy' not in body
        assert '(port @PORT@)' in body
        assert body.count('@DIR@') == 2
        assert 'After=neoracer-teleop.service' in body
        # Like the 8080, 8088 and 8091 units: the data root is known at start.
        assert 'Wants=neoracer-data.service' in body
        assert 'After=neoracer-data.service' in body
        assert 'EnvironmentFile=-/run/racecar/environment' in body
        assert not list(DASH.glob('*/neoracer-*.service.in'))

    @pytest.mark.parametrize('name', list(TABLE))
    def test_each_script_reads_its_port_from_the_registry(self, name):
        script = (DASH / name / f'{STEMS[name]}.py').read_text()
        assert re.search(rf"^PORT = apps\.port\('{name}'\)$", script, re.M)
        assert apps.port(name) == TABLE[name]

    def test_installs_rendered_units_and_reruns_quietly(self, tmp_path):
        units = tmp_path / 'units'
        units.mkdir()
        r = run_setup(tmp_path, units)
        assert r.returncode == 0, r.stdout + r.stderr
        tree = tmp_path / 'dashboards'
        for name, port in TABLE.items():
            body = (units / f'neoracer-{name}.service').read_text()
            assert f'WorkingDirectory={tree / name}' in body
            assert f'scripts/ros_exec.sh python3 {tree / name}/{STEMS[name]}.py' in body
            assert f'(port {port})' in body
            assert 'Description=NeoRacer ' in body and '@' not in body
            assert 'ROS_AUTOMATIC_DISCOVERY_RANGE' not in body
            assert f'racecar service start {name}' in r.stdout
        again = run_setup(tmp_path, units)
        assert again.stdout.count('already up to date') == len(TABLE)

    def test_an_old_checkout_moves_once_the_units_install(self, tmp_path):
        units = tmp_path / 'units'
        units.mkdir()
        tree = tree_copy(tmp_path)
        shipped = (tree / 'wallfollow' / 'wallfollow.yaml').read_text()
        old_checkout(
            tree,
            'wallfollow_dashboard',
            'wallfollow',
            shipped,
            shipped.replace('kp: 0.5 ', 'kp: 0.8 '),
        )
        r = run_setup(tmp_path, units)
        assert r.returncode == 0, r.stdout + r.stderr
        profile = yaml.safe_load(
            (tmp_path / 'profile' / 'dashboards' / 'wallfollow.yaml').read_text()
        )
        assert profile['kp'] == 0.8
        assert (tree / '.migrated' / 'wallfollow_dashboard').is_dir()
        assert 'no old checkouts' in run_setup(tmp_path, units).stdout

    def test_a_failed_install_leaves_the_old_checkouts_in_place(self, tmp_path):
        # An old unit still runs its checkout, so the checkout moves only once
        # every unit has installed.
        units = tmp_path / 'units'
        units.mkdir()
        tree = tree_copy(tmp_path)
        shipped = (tree / 'wallfollow' / 'wallfollow.yaml').read_text()
        old_checkout(tree, 'wallfollow_dashboard', 'wallfollow', shipped)
        sudo = tmp_path / 'sudo'
        sudo.write_text('#!/bin/bash\n[[ "$1" == install ]] && exit 1\nexec "$@"\n')
        sudo.chmod(0o755)
        r = run_setup(tmp_path, units, RACECAR_SUDO=str(sudo))
        assert r.returncode == 1
        assert 'left in place' in r.stdout and 'Dashboards installed' not in r.stdout
        assert (tree / 'wallfollow_dashboard' / 'wallfollow.yaml').read_text() == shipped
        assert not (tree / '.migrated').exists()

    def test_a_changed_unit_is_restarted_only_if_it_runs(self, tmp_path):
        units = tmp_path / 'units'
        units.mkdir()
        log = tmp_path / 'systemctl.log'
        stub = tmp_path / 'systemctl'
        stub.write_text(f'#!/bin/bash\necho "$*" >> "{log}"\n')
        stub.chmod(0o755)
        run_setup(tmp_path, units, systemctl=str(stub))
        calls = log.read_text().splitlines()
        assert 'daemon-reload' in calls
        assert sorted(c for c in calls if c.startswith('try-restart')) == sorted(
            f'try-restart neoracer-{name}.service' for name in TABLE
        )
        log.unlink()
        run_setup(tmp_path, units, systemctl=str(stub))
        assert not log.exists()  # nothing changed, so nothing was called

    def test_an_old_dashboard_is_disabled_before_its_checkout_moves(self, tmp_path):
        # The old setup enabled each dashboard at boot, and the new unit keeps
        # that enable state, so setup disables it once, while its old
        # checkout still names it. The stub notes whether the checkout is
        # still there at each call.
        units = tmp_path / 'units'
        units.mkdir()
        tree = tree_copy(tmp_path)
        old = {'wallfollow': 'wallfollow_dashboard', 'webteleop': 'teleop_dashboard'}
        for name, repo in old.items():
            stem = STEMS[name]
            old_checkout(tree, repo, stem, (tree / name / f'{stem}.yaml').read_text())
        log = tmp_path / 'systemctl.log'
        stub = tmp_path / 'systemctl'
        stub.write_text(
            '#!/bin/bash\n'
            f'[[ -d "{tree}/wallfollow_dashboard" ]] && here=present || here=moved\n'
            f'echo "$* $here" >> "{log}"\n'
        )
        stub.chmod(0o755)
        r = run_setup(tmp_path, units, systemctl=str(stub))
        assert r.returncode == 0, r.stdout + r.stderr
        calls = log.read_text().splitlines()
        assert [c for c in calls if c.startswith('disable')] == [
            'disable neoracer-wallfollow.service present',
            'disable neoracer-webteleop.service present',
        ]
        assert not any(c.startswith('stop') for c in calls)
        assert r.stdout.count('disabled at boot (the old setup enabled it)') == 2
        assert (tree / '.migrated' / 'teleop_dashboard').is_dir()
        log.unlink()
        again = run_setup(tmp_path, units, systemctl=str(stub))
        assert again.returncode == 0 and not log.exists()

    def test_a_failed_disable_leaves_the_old_checkouts_in_place(self, tmp_path):
        # The next run finds the checkout and disables the unit again.
        units = tmp_path / 'units'
        units.mkdir()
        tree = tree_copy(tmp_path)
        shipped = (tree / 'pursuit' / 'pursuit.yaml').read_text()
        old_checkout(tree, 'pursuit_dashboard', 'pursuit', shipped)
        stub = tmp_path / 'systemctl'
        stub.write_text('#!/bin/bash\n[[ "$1" == disable ]] && exit 1\nexit 0\n')
        stub.chmod(0o755)
        r = run_setup(tmp_path, units, systemctl=str(stub))
        assert r.returncode == 1
        assert 'not every old dashboard is disabled' in r.stdout
        assert (tree / 'pursuit_dashboard' / 'pursuit.yaml').read_text() == shipped
        assert not (tree / '.migrated').exists()

    def test_a_failed_checkout_listing_leaves_the_old_checkouts_in_place(self, tmp_path):
        # With no list of old checkouts, setup disables no unit and moves no
        # checkout. A stub python3 fails only the `checkouts.py --list` call.
        units = tmp_path / 'units'
        units.mkdir()
        tree = tree_copy(tmp_path)
        shipped = (tree / 'pursuit' / 'pursuit.yaml').read_text()
        old_checkout(tree, 'pursuit_dashboard', 'pursuit', shipped)
        stubs = tmp_path / 'bin'
        stubs.mkdir()
        (stubs / 'python3').write_text(
            '#!/bin/bash\n'
            '[[ "$2" == --list ]] && { echo "checkouts.py: listing failed" >&2; exit 1; }\n'
            f'exec {shlex.quote(sys.executable)} "$@"\n'
        )
        (stubs / 'python3').chmod(0o755)
        log = tmp_path / 'systemctl.log'
        stub = tmp_path / 'systemctl'
        stub.write_text(f'#!/bin/bash\necho "$*" >> "{log}"\n')
        stub.chmod(0o755)
        r = run_setup(tmp_path, units, systemctl=str(stub), PATH=f'{stubs}:{os.environ["PATH"]}')
        assert r.returncode == 1
        assert 'checkouts.py: listing failed' in r.stderr
        assert 'not every old dashboard is disabled' in r.stdout
        assert 'Incomplete: old checkouts' in r.stdout
        assert not any(c.startswith('disable') for c in log.read_text().splitlines())
        assert (tree / 'pursuit_dashboard' / 'pursuit.yaml').read_text() == shipped
        assert not (tree / '.migrated').exists()

    def test_a_failed_install_is_not_reported_as_success(self, text):
        # install_unit runs under `|| true`, which suppresses errexit for its
        # whole body, so the install has to be tested explicitly.
        assert 'if ! install_if_changed "$rendered" "$SYSTEMD_DIR/$unit" 0644; then' in text
        lib = (SCRIPTS / 'setup_lib.sh').read_text()
        assert 'install failed' in lib

    def test_setup_services_installs_the_tree_instead_of_cloning(self):
        text = (SCRIPTS / 'setup_services.sh').read_text()
        assert 'git clone' not in text and 'github.com' not in text
        assert 'bash "$SCRIPT_DIR/setup_dashboards.sh"' in text


class TestTreeAndLint:
    def test_gitignore_tracks_the_dashboards_but_not_old_checkouts(self):
        lines = (ROOT / '.gitignore').read_text().splitlines()
        assert 'scripts/dashboards/' not in lines
        assert 'scripts/dashboards/*_dashboard/' in lines
        assert 'scripts/dashboards/.migrated/' in lines
        assert 'scripts/dashboards/*/*.local.yaml' in lines

    def test_the_linters_skip_only_old_checkouts(self):
        flake8 = (ROOT / 'test' / 'test_flake8.py').read_text()
        pep257 = (ROOT / 'test' / 'test_pep257.py').read_text()
        assert ',dashboards' not in flake8 and '.migrated' in flake8
        assert "'.migrated'" in pep257 and "'teleop'" in pep257
        pyproject = (ROOT / 'pyproject.toml').read_text()
        assert "'scripts/dashboards'," not in pyproject
        assert "'scripts/dashboards/*_dashboard'" in pyproject

    def test_the_linters_exclude_only_the_old_checkouts(self):
        # Upstream's test_linters_exclude_only_the_retired_dashboards, for a
        # tree that lints all seven shipped dashboards: each old checkout
        # (<stem>_dashboard) is named in the two ament tests and matched by
        # pattern in black, ruff and mypy, and no shipped folder is excluded.
        flake8 = (ROOT / 'test' / 'test_flake8.py').read_text()
        pep257 = (ROOT / 'test' / 'test_pep257.py').read_text()
        toml = (ROOT / 'pyproject.toml').read_text().splitlines()
        pyproject = '\n'.join(ln for ln in toml if not ln.startswith('#'))
        for old in STEMS.values():
            assert f"'{old}'" in flake8, old
            assert f"'{old}'" in pep257, old
        for pattern in ('_dashboard', '.migrated'):
            assert pyproject.count(pattern) == 3, pattern  # black, ruff, mypy
        for shipped in TABLE:
            assert f'dashboards/{shipped}' not in flake8 + pep257 + pyproject, shipped

    def test_no_dashboard_page_names_a_licensed_font_or_upstream(self):
        # Only the seven tracked folders. A car that has not run the install yet
        # still holds its old checkouts, and their pages name the licensed fonts.
        pages = [p for name in TABLE for p in (DASH / name).glob('*.html')]
        assert len(pages) == len(TABLE)
        for page in pages:
            text = page.read_text()
            for word in ('Kernel', 'Barlow', 'Akzidenz', 'RACECAR Neo', '--rcn-', 'override.js'):
                assert word not in text, f'{page.name}: {word}'
            assert '/ui/neoracer.css' in text and '/ui/lost.js' in text


def git(cwd, *args):
    subprocess.run(
        ['git', '-c', 'user.name=t', '-c', 'user.email=t@t', *args],
        cwd=cwd,
        check=True,
        capture_output=True,
    )


def old_checkout(dash, repo, name, text, edited=None, history=True):
    """Make an old checkout the way setup_services.sh cloned it, edited after the clone."""
    checkout = dash / repo
    checkout.mkdir(parents=True)
    (checkout / f'{name}.yaml').write_text(text)
    (checkout / f'{name}.py').write_text('# old code\n')
    if history:
        git(checkout, 'init', '-q')
        git(checkout, 'add', '.')
        git(checkout, 'commit', '-q', '-m', 'old')
    if edited is not None:
        (checkout / f'{name}.yaml').write_text(edited)
    return checkout


@pytest.fixture
def dash(tmp_path):
    """Return a dashboards folder holding the shipped yamls, as the driver tree does."""
    out = tmp_path / 'dashboards'
    for name, stem in STEMS.items():
        (out / name).mkdir(parents=True)
        shutil.copy(DASH / name / f'{stem}.yaml', out / name / f'{stem}.yaml')
    return out


@pytest.fixture
def data(data_root_dir):
    yield data_root_dir
    for sub in ('dashboards', 'datasets'):
        shutil.rmtree(data_root_dir / sub, ignore_errors=True)


class TestValues:
    def test_tuned_values_are_the_changed_numbers(self, co):
        shipped = {'kp': 0.5, 'kd': 4.0, 'camera_topic': '/camera/color', 'wall': {'speed': 0.0}}
        current = {'kp': 0.8, 'kd': 4.0, 'camera_topic': '/camera', 'wall': {'speed': 0.3}}
        assert co.tuned_values(current, shipped) == {('kp',): 0.8, ('wall', 'speed'): 0.3}

    def test_a_spelled_out_mode_compares_as_its_number(self, co):
        assert co.tuned_values({'mode': 'static'}, {'mode': 1}) == {('mode',): 0}
        assert co.tuned_values({'mode': 'dynamic'}, {'mode': 1}) == {}

    def test_changed_text_is_named(self, co):
        shipped = {'camera_topic': '/camera/color', 'car': {'label': 'a'}, 'kp': 1}
        current = {'camera_topic': '/camera', 'car': {'label': 'a'}, 'kp': 2}
        assert co.changed_text(current, shipped) == ['camera_topic']

    def test_a_small_number_reads_back_as_a_number(self, co):
        out, _ = co.apply_values('sigma_min: 0.05\n', {('sigma_min',): 1e-05})
        assert yaml.safe_load(out)['sigma_min'] == 1e-05

    def test_keys_deeper_than_one_block_are_left_alone(self, co):
        text = 'a:\n  b:\n    kp: 1\n  kp: 2\n'
        out, missing = co.apply_values(text, {('a', 'kp'): 5})
        assert out == 'a:\n  b:\n    kp: 1\n  kp: 5\n' and missing == []

    def test_apply_values_keeps_comments_and_blocks(self, co):
        text = (
            '# header\nspeed: 0.0   # top\nwall:\n  speed: 0.0  # wall speed\n'
            'car:\n  speed: 0.0\nname: x\n'
        )
        out, missing = co.apply_values(
            text, {('car', 'speed'): 0.4, ('speed',): 0.2, ('gone',): 1}
        )
        assert out == (
            '# header\nspeed: 0.2   # top\nwall:\n  speed: 0.0  # wall speed\n'
            'car:\n  speed: 0.4\nname: x\n'
        )
        assert missing == ['gone']


class TestMigrate:
    def test_tuned_values_move_to_the_profile_over_the_new_defaults(
        self, co, dash, data, car_profile_dir
    ):
        shipped = (dash / 'wallfollow' / 'wallfollow.yaml').read_text()
        old_checkout(
            dash,
            'wallfollow_dashboard',
            'wallfollow',
            shipped,
            shipped.replace('kp: 0.5 ', 'kp: 0.8 '),
        )
        lines, ok = co.migrate(dash, NOW, home=dash.parent)
        assert ok, lines
        profile = car_profile_dir / 'dashboards' / 'wallfollow.yaml'
        saved = yaml.safe_load(profile.read_text())
        assert saved['kp'] == 0.8
        assert saved['kd'] == yaml.safe_load(shipped)['kd']
        assert 'Raise this if the car wobbles' in profile.read_text()
        assert not (dash / 'wallfollow_dashboard').exists()
        assert (dash / '.migrated' / 'wallfollow_dashboard' / 'wallfollow.py').is_file()
        assert co.migrate(dash, NOW, home=dash.parent) == ([], True)  # nothing left to move

    def test_nested_blocks_keep_their_own_keys(self, co, dash, data, car_profile_dir):
        shipped = (dash / 'smartfollow' / 'smartfollow.yaml').read_text()
        edited = shipped.replace('  speed_kp: 0.2 ', '  speed_kp: 0.6 ')  # the car block's
        assert edited != shipped
        old_checkout(dash, 'smartfollow_dashboard', 'smartfollow', shipped, edited)
        co.migrate(dash, NOW, home=dash.parent)
        saved = yaml.safe_load((car_profile_dir / 'dashboards' / 'smartfollow.yaml').read_text())
        assert saved['car']['speed_kp'] == 0.6
        assert saved['wall']['speed_kp'] == 0.0

    def test_a_checkout_without_history_compares_with_the_shipped_defaults(
        self, co, dash, data, car_profile_dir
    ):
        shipped = (dash / 'webteleop' / 'teleop.yaml').read_text()
        old_checkout(
            dash,
            'teleop_dashboard',
            'teleop',
            shipped.replace('angle: 1.0', 'angle: 0.7'),
            history=False,
        )
        lines, ok = co.migrate(dash, NOW, home=dash.parent)
        assert ok and any('no git history' in ln for ln in lines)
        saved = yaml.safe_load((car_profile_dir / 'dashboards' / 'teleop.yaml').read_text())
        assert saved['angle'] == 0.7

    def test_an_existing_profile_file_wins(self, co, dash, data, car_profile_dir):
        shipped = (dash / 'linefollow' / 'linefollow.yaml').read_text()
        old_checkout(
            dash,
            'linefollow_dashboard',
            'linefollow',
            shipped,
            shipped.replace('h_low: 0', 'h_low: 90'),
        )
        profile = car_profile_dir / 'dashboards' / 'linefollow.yaml'
        profile.parent.mkdir(parents=True)
        profile.write_text('h_low: 40\n')
        lines, _ = co.migrate(dash, NOW, home=dash.parent)
        assert profile.read_text() == 'h_low: 40\n'
        assert any('already exists' in ln for ln in lines)
        # The checkout's own values are still on the car, beside its code.
        moved = dash / '.migrated' / 'linefollow_dashboard' / 'linefollow.yaml'
        assert 'h_low: 90' in moved.read_text()

    def test_logs_and_the_eps_ledger_move_to_the_data_root(self, co, dash, data):
        shipped = (dash / 'eps' / 'eps.yaml').read_text()
        checkout = old_checkout(dash, 'eps_dashboard', 'eps', shipped)
        (checkout / 'ledger.jsonl').write_text('{"ep": 1}\n')
        (checkout / 'ledger_20261001_120000.jsonl').write_text('{"ep": 9}\n')
        (checkout / '.init_set').write_text('')
        wf = old_checkout(
            dash,
            'wallfollow_dashboard',
            'wallfollow',
            (dash / 'wallfollow' / 'wallfollow.yaml').read_text(),
        )
        (wf / 'logs').mkdir()
        (wf / 'logs' / 'Log1.csv').write_text('t,error\n')
        co.migrate(dash, NOW, home=dash.parent)
        eps = data / 'dashboards' / 'eps'
        assert (eps / 'ledger.jsonl').read_text() == '{"ep": 1}\n'
        assert (eps / 'ledger_20261001_120000.jsonl').is_file()
        assert (eps / '.init_set').is_file()
        assert (data / 'dashboards' / 'wallfollow' / 'Log1.csv').read_text() == 't,error\n'

    def test_a_log_already_in_the_data_root_is_not_overwritten(self, co, dash, data):
        wf = old_checkout(
            dash,
            'wallfollow_dashboard',
            'wallfollow',
            (dash / 'wallfollow' / 'wallfollow.yaml').read_text(),
        )
        (wf / 'logs').mkdir()
        (wf / 'logs' / 'Log1.csv').write_text('old\n')
        new = data / 'dashboards' / 'wallfollow'
        new.mkdir(parents=True)
        (new / 'Log1.csv').write_text('new\n')
        co.migrate(dash, NOW, home=dash.parent)
        assert (new / 'Log1.csv').read_text() == 'new\n'
        assert (dash / '.migrated' / 'wallfollow_dashboard' / 'logs' / 'Log1.csv').is_file()

    def test_the_camlabel_dataset_moves_to_the_data_root(self, co, dash, data, tmp_path):
        home = tmp_path / 'home'
        old = home / 'data' / 'camlabel'
        (old / 'images').mkdir(parents=True)
        (old / 'images' / 'img1.jpg').write_bytes(b'jpg')
        (old / 'classes.txt').write_text('cone\n')
        # camlabel makes its empty folders when it starts.
        (data / 'datasets' / 'camlabel' / 'unlabeled').mkdir(parents=True)
        lines, ok = co.migrate(dash, NOW, home=home)
        assert ok, lines
        new = data / 'datasets' / 'camlabel'
        assert (new / 'images' / 'img1.jpg').read_bytes() == b'jpg'
        assert (new / 'classes.txt').read_text() == 'cone\n'
        assert not old.exists()

    def test_two_datasets_are_never_merged(self, co, dash, data, tmp_path):
        home = tmp_path / 'home'
        (home / 'data' / 'camlabel').mkdir(parents=True)
        (home / 'data' / 'camlabel' / 'classes.txt').write_text('cone\n')
        (data / 'datasets' / 'camlabel').mkdir(parents=True)
        (data / 'datasets' / 'camlabel' / 'classes.txt').write_text('car\n')
        lines, _ = co.migrate(dash, NOW, home=home)
        assert any('merge them by hand' in ln for ln in lines)
        assert (home / 'data' / 'camlabel' / 'classes.txt').read_text() == 'cone\n'
        assert (data / 'datasets' / 'camlabel' / 'classes.txt').read_text() == 'car\n'

    def test_an_unreadable_yaml_is_reported_and_the_checkout_still_moves(self, co, dash, data):
        old_checkout(dash, 'pursuit_dashboard', 'pursuit', 'speed: [unclosed\n', history=False)
        lines, ok = co.migrate(dash, NOW, home=dash.parent)
        assert ok, lines
        assert any('cannot be read' in ln for ln in lines)
        moved = dash / '.migrated' / 'pursuit_dashboard' / 'pursuit.yaml'
        assert moved.read_text() == 'speed: [unclosed\n'

    def test_tuning_committed_on_the_car_still_counts(
        self, co, dash, data, car_profile_dir, tmp_path
    ):
        # The old setup fast-forwarded the checkouts, so a car that committed
        # its yaml kept a local commit on top of the upstream branch.
        shipped = (dash / 'eps' / 'eps.yaml').read_text()
        origin = tmp_path / 'origin'
        origin.mkdir()
        (origin / 'eps.yaml').write_text(shipped)
        git(origin, 'init', '-q')
        git(origin, 'add', '.')
        git(origin, 'commit', '-q', '-m', 'upstream')
        git(dash, 'clone', '-q', str(origin), 'eps_dashboard')
        checkout = dash / 'eps_dashboard'
        (checkout / 'eps.yaml').write_text(shipped.replace('  kp: 2.0', '  kp: 2.6'))
        git(checkout, 'commit', '-q', '-am', 'tuned on the car')
        lines, ok = co.migrate(dash, NOW, home=dash.parent)
        assert ok, lines
        saved = yaml.safe_load((car_profile_dir / 'dashboards' / 'eps.yaml').read_text())
        assert saved['nominal']['kp'] == 2.6

    def test_text_values_are_reported_not_copied(self, co, dash, data, car_profile_dir):
        shipped = (dash / 'wallfollow' / 'wallfollow.yaml').read_text()
        edited = shipped.replace('mode: 1 ', 'mode: static ') + 'camera_topic: /camera\n'
        old_checkout(dash, 'wallfollow_dashboard', 'wallfollow', shipped, edited)
        lines, _ = co.migrate(dash, NOW, home=dash.parent)
        saved = yaml.safe_load((car_profile_dir / 'dashboards' / 'wallfollow.yaml').read_text())
        assert saved['mode'] == 0
        assert any('text values not copied' in ln and 'camera_topic' in ln for ln in lines)

    def test_the_eps_ledger_stays_when_the_profile_kept_its_own_tuning(
        self, co, dash, data, car_profile_dir
    ):
        checkout = old_checkout(
            dash, 'eps_dashboard', 'eps', (dash / 'eps' / 'eps.yaml').read_text()
        )
        (checkout / 'ledger.jsonl').write_text('{"ep": 1}\n')
        profile = car_profile_dir / 'dashboards' / 'eps.yaml'
        profile.parent.mkdir(parents=True)
        profile.write_text('nominal:\n  kp: 9.0\n')
        lines, _ = co.migrate(dash, NOW, home=dash.parent)
        assert not (data / 'dashboards' / 'eps' / 'ledger.jsonl').exists()
        assert (dash / '.migrated' / 'eps_dashboard' / 'ledger.jsonl').is_file()
        assert any('stays with the old checkout' in ln for ln in lines)

    def test_old_checkouts_lists_each_dashboard_with_one(self, co, dash):
        assert co.old_checkouts(dash) == []
        (dash / 'teleop_dashboard').mkdir()
        (dash / 'camlabel_dashboard').mkdir()
        assert co.old_checkouts(dash) == ['camlabel', 'webteleop']

    def test_a_second_set_aside_does_not_overwrite_the_first(self, co, dash, data):
        (dash / '.migrated' / 'eps_dashboard').mkdir(parents=True)
        old_checkout(dash, 'eps_dashboard', 'eps', (dash / 'eps' / 'eps.yaml').read_text())
        co.migrate(dash, NOW, home=dash.parent)
        assert (dash / '.migrated' / 'eps_dashboard-20261117-120000' / 'eps.py').is_file()


class TestSetupLib:
    """setup_lib.sh: install a file only when it changed; the target user."""

    def _run(self, body, **env):
        lib = SCRIPTS / 'setup_lib.sh'
        script = f'set -eo pipefail\nSUDO=\nsource "{lib}"\n{body}\n'
        return subprocess.run(
            ['bash', '-c', script], capture_output=True, text=True, env=env or None
        )

    def test_installs_then_reports_up_to_date(self, tmp_path):
        src, dst = tmp_path / 'src', tmp_path / 'dst'
        src.write_text('a\n')
        body = f'install_if_changed {src} {dst} 0640; echo "INSTALLED=$INSTALLED"'
        first = self._run(body)
        assert first.returncode == 0 and 'INSTALLED=1' in first.stdout
        assert dst.read_text() == 'a\n' and oct(dst.stat().st_mode & 0o777) == '0o640'
        again = self._run(body)
        assert 'already up to date' in again.stdout and 'INSTALLED=0' in again.stdout

    def test_failed_install_returns_1(self, tmp_path):
        src = tmp_path / 'src'
        src.write_text('a\n')
        r = self._run(
            f'if install_if_changed {src} {tmp_path}/no/such/dir/dst 0644; then echo ok;'
            ' else echo failed; fi'
        )
        assert 'failed' in r.stdout and 'install failed' in r.stderr

    def test_target_user_is_the_sudo_caller(self):
        import getpass

        # HOME is the fallback on a machine without getent (a laptop).
        r = self._run(
            'echo "$TARGET_USER $TARGET_HOME"',
            SUDO_USER=getpass.getuser(),
            PATH='/usr/bin:/bin',
            HOME=str(Path.home()),
        )
        user, home = r.stdout.split()
        assert user == getpass.getuser() and home.startswith('/')

    def test_setup_scripts_source_it(self):
        for name in ('setup_services.sh', 'setup_dashboards.sh', 'setup_user_env.sh'):
            assert 'source "$SCRIPT_DIR/setup_lib.sh"' in read(name), name
        # MIT's eth0 address helper belongs to its eth0 scheme, which the car does not use.
        assert 'eth_static_default' not in read('setup_lib.sh')


class TestRosExec:
    """ros_exec.sh: the units' ROS launcher."""

    SCRIPT = SCRIPTS / 'ros_exec.sh'

    def test_units_start_through_it(self):
        for unit in (
            'neoracer-battery-guard.service',
            'neoracer-dashboard.service',
            'neoracer-mapview.service',
            'neoracer-watchdog.service',
            'neoracer-terminal.service',
        ):
            text = (SCRIPTS / unit).read_text()
            assert 'scripts/ros_exec.sh python3 ' in text and 'source /opt/ros' not in text, unit
        autonomy = (SCRIPTS / 'neoracer-autonomy.service').read_text()
        assert 'ros_exec.sh python3 ' in autonomy and 'autonomy_stop.py $MAINPID' in autonomy

    def test_teleop_jupyter_and_data_keep_their_own_start_lines(self):
        for name in ('teleop', 'jupyter', 'data'):
            assert 'ros_exec.sh' not in read(f'neoracer-{name}.service'), name

    def test_sources_humble_and_sets_no_discovery_range(self):
        # Humble has no ROS_AUTOMATIC_DISCOVERY_RANGE, and the units set no
        # ROS_LOCALHOST_ONLY: the tools on a laptop reach the car's nodes.
        text = self.SCRIPT.read_text()
        code = '\n'.join(ln for ln in text.splitlines() if not ln.startswith('#'))
        assert 'source /opt/ros/humble/setup.bash' in code
        assert 'source "${RACECAR_WS:-/home/racecar/ros2_ws}/install/setup.bash"' in code
        assert 'ROS_AUTOMATIC_DISCOVERY_RANGE' not in code and 'ROS_LOCALHOST_ONLY' not in code
        assert code.rstrip().endswith('exec "$@"')
        assert os.access(self.SCRIPT, os.X_OK)

    @pytest.mark.skipif(not Path('/opt/ros/humble/setup.bash').exists(), reason='no ROS install')
    def test_runs_the_command_under_humble(self):
        env = {'HOME': str(Path.home()), 'PATH': '/usr/bin:/bin'}
        r = subprocess.run(
            [str(self.SCRIPT), 'printenv', 'ROS_DISTRO'], capture_output=True, text=True, env=env
        )
        assert r.returncode == 0, r.stderr
        assert r.stdout.split() == ['humble']
