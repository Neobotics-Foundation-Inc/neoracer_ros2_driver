"""Tests for neoracer_ros2_driver/apps.py and config/apps.yaml, the app registry."""

from pathlib import Path
import re
import subprocess
import sys

from conftest import load_script
from neoracer_ros2_driver import apps, units
import pytest

ROOT = Path(__file__).resolve().parent.parent
SCRIPTS = ROOT / 'scripts'
APPS_PY = ROOT / 'neoracer_ros2_driver' / 'apps.py'
REQUIRED = ('id', 'name', 'icon', 'port', 'group', 'unit', 'exclusive', 'startable', 'desc')
DRIVING = ['wallfollow', 'pursuit', 'eps', 'smartfollow', 'linefollow', 'webteleop', 'planner']


def _cli(*args):
    r = subprocess.run([sys.executable, str(APPS_PY), *args], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return r.stdout.splitlines()


def _bash_array(text, name):
    """Return the words of a bash array assignment such as `SERVICES=( ... )`."""
    return text.split(f'\n{name}=(', 1)[1].split(')', 1)[0].split()


class TestRegistry:
    def test_every_entry_is_complete(self):
        for a in apps.all_apps():
            assert set(REQUIRED) <= set(a), a['id']
            assert a['group'] in ('core', 'tools', 'autonomy'), a['id']
            assert isinstance(a['exclusive'], bool) and isinstance(a['startable'], bool)
            assert a['needs'] in (None, 'camera', 'inference'), a['id']

    def test_ids_ports_and_units_are_unique(self):
        listed = apps.all_apps()
        for key in ('id', 'port', 'unit'):
            values = [a[key] for a in listed]
            assert len(values) == len(set(values)), key
        assert apps.home_port() not in {a['port'] for a in listed}

    def test_units_follow_the_id(self):
        # `racecar service start <id>` starts neoracer-<id>.
        for a in apps.all_apps():
            assert a['unit'] == f"neoracer-{a['id']}", a['id']

    def test_icons_exist(self):
        symbols = set(
            re.findall(r'<symbol id="([^"]+)"', (SCRIPTS / 'web' / 'icons.svg').read_text())
        )
        for a in apps.all_apps():
            assert a['icon'] in symbols, a['id']

    def test_dashboard_entries_point_at_a_script(self):
        dashboards = [a for a in apps.all_apps() if a.get('dir')]
        assert dashboards
        for a in dashboards:
            assert (SCRIPTS / 'dashboards' / a['dir'] / a['script']).is_file(), a['id']

    def test_the_dashboards_are_the_seven_in_port_order(self):
        # The tiles sit in port order, 8081 to 8087, and each folder is its id.
        dashboards = [a for a in apps.all_apps() if a.get('dir')]
        assert [a['port'] for a in dashboards] == list(range(8081, 8088))
        assert all(a['dir'] == a['id'] for a in dashboards)

    def test_driving_apps_are_the_exclusive_ones(self):
        ids = [a['id'] for a in apps.driving_apps()]
        assert ids == DRIVING

    def test_manual_driving_apps_leave_out_autonomy(self):
        # The Planner drives through the autonomy service, so mapping or
        # localizing does not close it.
        ids = [a['id'] for a in apps.manual_driving_apps()]
        assert ids == DRIVING[:-1] and 'planner' not in ids

    def test_inference_apps_turn_the_detections_on(self):
        # pursuit and smartfollow read /edgetpu/inference; the 8080 page turns
        # the detections feature on for them, and the camera with it.
        assert [a['id'] for a in apps.all_apps() if a['needs'] == 'inference'] == [
            'pursuit',
            'smartfollow',
        ]
        assert [a['id'] for a in apps.all_apps() if a['needs'] == 'camera'] == [
            'camlabel',
            'linefollow',
        ]

    def test_callers_get_copies(self):
        apps.all_apps()[0]['name'] = 'changed'
        assert apps.all_apps()[0]['name'] != 'changed'

    def test_unknown_app(self):
        with pytest.raises(KeyError):
            apps.app('nothing')

    def test_ports(self):
        assert apps.home_port() == 8080
        assert apps.port('mapview') == 8088
        assert apps.port('planner') == 8090


class TestSudoers:
    RULE = re.compile(r'/usr/bin/systemctl (start|stop|restart) (neoracer-[a-z-]+)\.service')

    def test_drop_in_grants_start_stop_and_restart_of_every_startable_app(self):
        # sudoers cannot read the registry; this keeps the hand-written list
        # in step. The drop-in also names the core units, which 8080 restarts
        # but never starts from a tile.
        text = (SCRIPTS / 'sudoers.d-neoracer').read_text()
        granted = {(m.group(1), m.group(2)) for m in self.RULE.finditer(text)}
        for a in apps.all_apps():
            if a['startable']:
                for verb in ('start', 'stop', 'restart'):
                    assert (verb, a['unit']) in granted, (verb, a['id'])


class TestBootUnits:
    def test_boot_units_are_units_core(self):
        # setup_services.sh and `racecar status` keep their own unit lists:
        # the boot stack is more than the apps, and diagnose.py runs before
        # the driver is built. units.CORE must agree with them, and Clear
        # apps stops every app whose unit is outside it.
        services = (SCRIPTS / 'setup_services.sh').read_text()
        boot = [u.removesuffix('.service') for u in _bash_array(services, 'SERVICES')]
        on_demand = [u.removesuffix('.service') for u in _bash_array(services, 'INSTALL_ONLY')]
        assert set(boot) == {*units.CORE, units.DATA}
        assert apps.registry()['home']['unit'] in units.CORE
        diag = load_script('diagnose')
        at_boot = [a['id'] for a in apps.all_apps() if a['unit'] in units.CORE]
        assert at_boot == ['profile', 'jupyter', 'files', 'mapview']
        for a in apps.all_apps():
            if a['unit'] in units.CORE:
                assert a['unit'] in diag.SERVICE_UNITS, a['id']
            else:
                assert a['unit'] not in boot, a['id']
        assert apps.app('terminal')['unit'] == units.TERMINAL == diag.TERMINAL_UNIT
        assert units.TERMINAL in on_demand
        assert apps.app('planner')['unit'] in on_demand


class TestMatches:
    @pytest.mark.parametrize(
        'where,expected',
        [
            ([], True),
            (['exclusive=true'], True),
            (['exclusive=false'], False),
            (['group=tools', 'needs=camera'], True),
            (['dir'], True),
            (['missing'], False),
            (['missing='], True),
        ],
    )
    def test_conditions(self, where, expected):
        a = {'exclusive': True, 'group': 'tools', 'needs': 'camera', 'dir': 'x'}
        assert apps.matches(a, where) is expected


class TestCli:
    def test_lists_fields_tab_separated(self):
        rows = _cli('list', '--where', 'exclusive=true', '--fields', 'unit,port')
        assert rows == [
            'neoracer-wallfollow\t8081',
            'neoracer-pursuit\t8083',
            'neoracer-eps\t8084',
            'neoracer-smartfollow\t8085',
            'neoracer-linefollow\t8086',
            'neoracer-webteleop\t8087',
            'neoracer-planner\t8090',
        ]

    def test_apps_beside_the_drivers(self):
        rows = _cli(
            'list', '--where', 'startable=true', '--where', 'exclusive=false', '--fields', 'unit'
        )
        assert rows == ['neoracer-terminal', 'neoracer-camlabel']

    def test_an_empty_value_matches_a_missing_key(self):
        # `racecar service` lists the on-demand apps that are not dashboards
        # this way: startable and no dir.
        rows = _cli('list', '--where', 'startable=true', '--where', 'dir=', '--fields', 'unit')
        assert rows == ['neoracer-terminal', 'neoracer-planner']

    def test_home_gives_the_unit_and_port(self):
        # racecar-tool.sh reads the 8080 page's address from it.
        assert _cli('home') == [f"{apps.registry()['home']['unit']}\t{apps.home_port()}"]

    def test_runs_without_the_package_on_the_path(self, tmp_path):
        # The shell scripts call it by path, before the workspace is built.
        r = subprocess.run(
            [sys.executable, '-I', str(APPS_PY), 'list'],
            capture_output=True,
            text=True,
            cwd=tmp_path,
        )
        assert r.returncode == 0, r.stderr
        assert 'terminal' in r.stdout.split()


class TestRoutes:
    def test_every_app_and_home_has_a_path(self):
        routes = apps.routes()
        assert set(routes) == {'home', *(a['id'] for a in apps.all_apps())}
        paths = [r[0] for r in routes.values()]
        assert len(paths) == len(set(paths))
        assert all(re.fullmatch(r'[a-z0-9-]+', p) for p in paths)

    def test_mapper_and_jupyter(self):
        routes = apps.routes()
        assert routes['mapview'][0] == 'mapper'
        assert routes['jupyter'] == ['jupyter', 8888, True]
        assert routes['home'] == ['home', apps.home_port(), False]

    def test_the_neoracer_paths(self):
        # The NeoRacer's ids and ports, each at its id on port 80; the map viewer is the Mapper.
        routes = apps.routes()
        assert routes['terminal'] == ['terminal', 8091, False]
        assert routes['files'] == ['files', 8089, False]
        assert routes['profile'] == ['profile', 8092, False]
        assert routes['planner'] == ['planner', 8090, False]
        for lab in (
            'wallfollow',
            'camlabel',
            'pursuit',
            'eps',
            'smartfollow',
            'linefollow',
            'webteleop',
        ):
            assert routes[lab][0] == lab and routes[lab][2] is False, lab


class TestNginx:
    def test_one_location_per_route(self):
        site = apps.nginx_site()
        for path, port, prefixed in apps.routes().values():
            upstream = f'/{path}/' if prefixed else '/'
            assert f'location /{path}/ {{' in site
            assert f'proxy_pass http://127.0.0.1:{port}{upstream};' in site
            assert f'location = /{path} {{ return 301 /{path}/; }}' in site

    def test_headers_and_root(self):
        site = apps.nginx_site()
        headers = (
            'X-Forwarded-Prefix',
            'X-Real-IP $remote_addr',
            'Upgrade $http_upgrade',
            'Host $host',
        )
        assert all(h in site for h in headers)
        assert 'listen 80 default_server;' in site
        assert 'location = / { return 302 /home/; }' in site

    def test_cli(self):
        assert '\n'.join(_cli('nginx')) == apps.nginx_site().rstrip('\n')

    def test_any_host_name_or_address(self):
        # One default server with no name: the car's IP and its .local name both reach it.
        site = apps.nginx_site()
        assert site.count('server {') == 1 and 'server_name _;' in site
        assert 'listen [::]:80 default_server;' in site


class TestProfileEntry:
    def test_profile_is_the_first_core_app(self):
        # Port 8092 (upstream's 8088 is the NeoRacer's map viewer), first in
        # Core as upstream's registry; enabled at boot, not started from a tile.
        ids = [a['id'] for a in apps.all_apps()]
        assert ids[0] == 'profile' and ids[1] == 'jupyter'
        profile = apps.app('profile')
        assert profile['port'] == 8092 and profile['group'] == 'core'
        assert profile['unit'] == 'neoracer-profile' and profile['unit'] in units.CORE
        assert profile['startable'] is False and profile['exclusive'] is False
        assert (SCRIPTS / 'neoracer-profile.service').is_file()


class TestFilesEntry:
    def test_files_is_a_core_app_after_jupyter(self):
        # Port 8089 (the NeoRacer's free port), in Core after JupyterLab, where
        # the 8080 page drew its dashed placeholder; not started from a tile.
        ids = [a['id'] for a in apps.all_apps()]
        assert ids.index('files') == ids.index('jupyter') + 1
        files = apps.app('files')
        assert files['port'] == 8089 and files['group'] == 'core'
        assert files['unit'] == 'neoracer-files' and files['unit'] in units.CORE
        assert files['startable'] is False and files['exclusive'] is False
        assert (SCRIPTS / 'neoracer-files.service').is_file()
