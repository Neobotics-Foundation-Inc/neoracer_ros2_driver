"""Unit tests for scripts/dashboard.py, the 8080 apps page and node monitor."""

from collections import deque
import http.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import threading
import time
from types import SimpleNamespace

from conftest import completed, load_script
from neoracer_ros2_driver import apps
import pytest

SCRIPTS = Path(__file__).resolve().parent.parent / 'scripts'
# The payload on /controller/firmware: the board's reply after its prefix.
FIRMWARE = 'ProjectVer=NEORACER_V1.2-20260714-gab06ac4, Proto=1.1'


@pytest.fixture(scope='module')
def dashboard():
    return load_script('dashboard')


class TestMonitoredAndRateTopics:
    EXPECTED_NODES = {
        'controller',
        'throttle',
        'mux',
        'gamepad',
        'odom',
        'joy',
        'lidar',
        'camera',
        'inference',
    }

    def test_monitored_covers_all_subsystems(self, dashboard):
        # Includes nodes the watchdog does not supervise (odom, joy, inference).
        assert set(dashboard.MONITORED) == self.EXPECTED_NODES

    @pytest.mark.parametrize('name', sorted(EXPECTED_NODES))
    def test_monitored_entry_has_label_and_topic(self, dashboard, name):
        cfg = dashboard.MONITORED[name]
        assert 'label' in cfg and cfg['label']
        assert 'topic' in cfg and cfg['topic'].startswith('/')

    def test_rate_topics_subset_of_known_publishers(self, dashboard):
        known = {cfg['topic'] for cfg in dashboard.MONITORED.values()}
        for t in dashboard.DISPLAY_RATE_TOPICS:
            assert t in known, f'{t} in the rates table but no known node publishes it'
        assert set(dashboard.RATE_TOPICS) < set(dashboard.DISPLAY_RATE_TOPICS)

    def test_no_hardware_the_neoracer_lacks(self, dashboard):
        # No depth camera, RealSense IMU, LED strip or dot matrix frame topic.
        topics = set(dashboard.DISPLAY_RATE_TOPICS)
        topics |= {c['topic'] for c in dashboard.MONITORED.values()}
        for gone in ('/camera/depth', '/imu/realsense', '/led/pixels', '/dotmatrix/frame'):
            assert gone not in topics


class TestGetStatus:
    def test_returns_dict_with_required_keys(self, dashboard):
        snapshot = dashboard.get_status()
        for key in (
            'timestamp',
            'nodes',
            'node_list',
            'topic_list',
            'rates',
            'watchdog_log',
            'log_dir',
            'autonomy',
        ):
            assert key in snapshot

    def test_status_is_json_serializable(self, dashboard):
        # /api/status serves this through json.dumps.
        json.dumps(dashboard.get_status())


class _Clock:
    def __init__(self, t: float = 1000.0) -> None:
        self.t = t

    def monotonic(self) -> float:
        return self.t


@pytest.fixture
def sampler(dashboard, monkeypatch):
    """Build a _RateSampler with its bookkeeping but no rclpy node behind it."""
    clock = _Clock()
    monkeypatch.setattr(dashboard, 'time', clock)
    s = dashboard._RateSampler.__new__(dashboard._RateSampler)
    s._window = 3.0
    s._stamps = {'/scan': deque(), '/motor': deque()}
    s._lock = threading.Lock()
    s._battery = None
    s._autonomy = None
    s._estimate = None
    s._firmware = None
    s._diagnostic_rates = {}
    s._diagnostic_last_update = {}
    s._link = None
    s._link_problem_at = None
    return s, clock


class TestRateSampler:
    def test_rate_is_arrivals_over_the_window(self, sampler):
        s, clock = sampler
        for i in range(30):
            clock.t = 1000.0 + i * 0.1
            s._record('/scan')
        clock.t = 1002.95
        assert s.measure_hz('/scan') == pytest.approx(10.0)

    def test_arrivals_older_than_the_window_are_dropped(self, sampler):
        s, clock = sampler
        for _ in range(30):
            s._record('/scan')
        clock.t += 3.5
        assert s.measure_hz('/scan') is None

    def test_a_single_arrival_is_not_a_rate(self, sampler):
        s, _ = sampler
        s._record('/motor')
        assert s.measure_hz('/motor') is None

    def test_unknown_topic_is_none(self, sampler):
        s, _ = sampler
        assert s.measure_hz('/nope') is None

    def test_battery_reading_has_its_age(self, sampler):
        s, clock = sampler
        assert s.battery() is None
        s._battery = (12.1, clock.t)
        clock.t += 4.0
        assert s.battery() == (12.1, 4.0)

    def test_autonomy_status_values_and_age(self, sampler):
        s, clock = sampler
        assert s.autonomy() == (None, None)
        kv = [
            SimpleNamespace(key='mode', value='mapping'),
            SimpleNamespace(key='map', value='hall'),
        ]
        s._record_autonomy(SimpleNamespace(values=kv))
        clock.t += 2.0
        assert s.autonomy() == ({'mode': 'mapping', 'map': 'hall'}, 2.0)

    def test_battery_estimate_values_and_age(self, sampler):
        s, clock = sampler
        assert s.estimate() == (None, None)
        kv = [
            SimpleNamespace(key='level', value='warn'),
            SimpleNamespace(key='volts', value='11.05'),
            SimpleNamespace(key='minutes_left', value=''),
        ]
        s._record_estimate(SimpleNamespace(values=kv))
        clock.t += 1.5
        assert s.estimate() == ({'level': 'warn', 'volts': '11.05', 'minutes_left': ''}, 1.5)

    @staticmethod
    def _link_report(level, rate='200.0', **counts):
        values = [SimpleNamespace(key='Actual frequency (Hz)', value=rate)]
        values += [SimpleNamespace(key=k, value=str(v)) for k, v in counts.items()]
        name = 'controller: esp32 link'
        status = SimpleNamespace(name=name, level=bytes([level]), values=values)
        return SimpleNamespace(status=[status])

    def test_board_rates_come_from_the_link_report(self, sampler):
        s, clock = sampler
        assert s.measure_hz('/imu/fused') is None
        s._record_diagnostics(self._link_report(0, rate='199.5'))
        for topic in ('/imu/fused', '/odom', '/encoder/speed'):
            assert s.measure_hz(topic) == 199.5
        clock.t += s._window + 0.1
        assert s.measure_hz('/imu/fused') is None

    def test_link_report_age_and_problem_age(self, sampler):
        s, clock = sampler
        assert s.link() == (None, None, None)
        s._record_diagnostics(self._link_report(0, frames=400))
        clock.t += 1.0
        report, age, problem = s.link()
        assert (report['rate_hz'], report['frames'], age, problem) == (200.0, 400.0, 1.0, None)
        s._record_diagnostics(self._link_report(1, reconnects=1))
        clock.t += 2.0
        report, age, problem = s.link()
        assert (report['reconnects'], age, problem) == (1.0, 2.0, 2.0)

    def test_other_diagnostics_leave_the_link_alone(self, sampler):
        s, _clock = sampler
        yolo = SimpleNamespace(name='inference: yolo', level=b'\x00', values=[])
        s._record_diagnostics(SimpleNamespace(status=[yolo]))
        assert s.link() == (None, None, None) and s.measure_hz('/odom') is None


class TestMeasureHz:
    def test_no_sampler_reads_as_no_data(self, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, '_sampler', None)
        assert dashboard._measure_hz('/scan') is None

    def test_delegates_to_the_sampler(self, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, '_sampler', SimpleNamespace(measure_hz=lambda t: 7.2))
        assert dashboard._measure_hz('/scan') == 7.2


class TestSystemHealth:
    def test_collect_system_health_keys(self, dashboard):
        # The Jetson's rows: no RTC cell or PMIC under-voltage alarm to read.
        health = dashboard._collect_system_health()
        assert set(health) == {'data', 'temperature', 'throttling'}
        for entry in health.values():
            assert {'label', 'status', 'detail', 'word'} <= set(entry)
            assert entry['status'] in ('healthy', 'stale', 'dead')

    @pytest.mark.parametrize(
        'celsius, status, word',
        [
            (None, 'stale', 'No reading'),
            (45.0, 'healthy', ''),
            (69.9, 'healthy', ''),
            (70.0, 'stale', 'Warm'),
            (84.9, 'stale', 'Warm'),
            (85.0, 'dead', 'HOT'),
        ],
    )
    def test_temperature_bands_match_racecar_status(self, dashboard, celsius, status, word):
        card = dashboard.temperature_health(celsius)
        assert (card['status'], card['word']) == (status, word)

    def test_throttling_since_boot_is_a_check(self, dashboard):
        names = ['over-current throttling oc1 has occurred (3 events)']
        card = dashboard.throttle_health(0x1, names)
        assert (card['status'], card['word']) == ('stale', 'Has occurred') and 'oc1' in card[
            'detail'
        ]
        assert dashboard.throttle_health(0, [])['status'] == 'healthy'
        assert dashboard.throttle_health(None, [])['word'] == 'No reading'

    def test_data_root(self, dashboard, monkeypatch, tmp_path):
        from neoracer_ros2_driver import data_root

        monkeypatch.setattr(data_root, 'current', lambda: (tmp_path, ''))
        monkeypatch.setattr(data_root, 'session_problem', lambda: '')
        assert dashboard.data_root_health()['status'] == 'healthy'
        low = SimpleNamespace(free=2e9)
        monkeypatch.setattr(dashboard.shutil, 'disk_usage', lambda path: low)
        assert dashboard.data_root_health()['word'] == 'Low space'
        monkeypatch.setattr(data_root, 'session_problem', lambda: 'cannot be written')
        assert dashboard.data_root_health()['word'] == 'Not writable'
        monkeypatch.setattr(data_root, 'current', lambda: (tmp_path / 'gone', ''))
        card = dashboard.data_root_health()
        assert (card['status'], card['word']) == ('dead', 'Missing')

    @pytest.mark.parametrize(
        'temp, status, word, tail',
        [
            (None, 'healthy', '', 'GB free'),
            (57.0, 'healthy', '', '57 \u00b0C'),
            (72.0, 'stale', 'Drive hot', '72 \u00b0C'),
            (81.0, 'dead', 'Drive too hot', '81 \u00b0C'),
        ],
    )
    def test_data_drive_temperature(
        self, dashboard, monkeypatch, tmp_path, temp, status, word, tail
    ):
        from neoracer_ros2_driver import data_root

        monkeypatch.setattr(data_root, 'current', lambda: (tmp_path, ''))
        monkeypatch.setattr(data_root, 'session_problem', lambda: '')
        roomy = SimpleNamespace(free=4e11)
        monkeypatch.setattr(dashboard.shutil, 'disk_usage', lambda path: roomy)
        card = dashboard.data_root_health(temp)
        assert (card['status'], card['word']) == (status, word) and card['detail'].endswith(tail)

    def test_the_cars_data_chip_has_no_temperature(self, dashboard, monkeypatch):
        # The car's kernel exposes no hwmon entry for the drive.
        monkeypatch.setattr(dashboard.sysinfo, 'read_nvme_temp', lambda: None)
        called = []
        monkeypatch.setattr(dashboard, 'data_root_health', lambda temp=None: called.append(temp))
        dashboard._collect_system_health()
        assert called == [None]

    def test_health_chips_refresh_every_15_s(self, dashboard):
        assert dashboard.SYSTEM_HEALTH_REFRESH_SEC == 15.0


class TestBattery:
    @pytest.mark.parametrize(
        'volts, age, state, status, word',
        [
            (12.4, 1.0, 'ok', 'healthy', ''),
            (11.0, 1.0, 'low', 'stale', 'Low'),
            (10.7, 1.0, 'charge', 'dead', 'Empty'),
            (12.4, 20.0, 'stale', 'stale', 'No reading'),
        ],
    )
    def test_bands_of_a_3s_pack(self, dashboard, monkeypatch, volts, age, state, status, word):
        monkeypatch.setattr(dashboard, '_sampler', SimpleNamespace(battery=lambda: (volts, age)))
        assert dashboard._battery_host()['state'] == state
        card = dashboard._battery_card()
        assert (card['status'], card['word']) == (status, word)

    def test_no_reading_yet(self, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, '_sampler', SimpleNamespace(battery=lambda: None))
        assert dashboard._battery_host() is None and dashboard._battery_card() is None

    def test_the_page_reads_battery_state(self):
        # /battery, kept one release for this page, is gone; the page
        # reads the topic the library and the guard read, RELIABLE as they do.
        source = (SCRIPTS / 'dashboard.py').read_text()
        call = "create_subscription(BatteryState, '/battery/state', self._record_battery, 10)"
        assert call.replace(' ', '') in re.sub(r'\s+', '', source)
        assert "'/battery'" not in source
        controller = (SCRIPTS.parent / 'neoracer_ros2_driver' / 'controller.py').read_text()
        assert "'/battery'" not in controller and 'battery_pub' not in controller


class TestFirmwareLatch:
    def test_keeps_the_boards_payload(self, sampler):
        s, _ = sampler
        assert s.firmware() is None
        s._record_firmware(SimpleNamespace(data=FIRMWARE))
        assert s.firmware() == FIRMWARE

    def test_an_empty_message_reads_as_no_answer(self, sampler):
        s, _ = sampler
        s._record_firmware(SimpleNamespace(data=''))
        assert s.firmware() is None

    def test_the_page_reads_the_topic_latched(self):
        # The controller publishes once, RELIABLE and TRANSIENT_LOCAL; a server
        # started after teleop only hears it with the same durability.
        source = re.sub(r'\s+', '', (SCRIPTS / 'dashboard.py').read_text())
        call = (
            "create_subscription(String, '/controller/firmware', self._record_firmware, latched)"
        )
        assert call.replace(' ', '') in source
        assert 'latched=LATCHED' in source
        assert 'fromneoracer_ros2_driver.qosimportLATCHED,SENSOR_LATEST' in source
        assert 'from std_msgs.msg import String' in (SCRIPTS / 'dashboard.py').read_text()

    def test_the_card_keeps_the_voltage_and_the_percent(self, dashboard):
        # The 3S card stays beside the guard's words; CHARGE NOW is
        # the guard's stronger level now, so the card below 10.8 V reads Empty.
        for page in ('dashboard.html', 'health.html'):
            html = (SCRIPTS / page).read_text()
            assert "charge: ['err', 'Empty']" in html and 'of a 3S pack (10.8 to 12.6 V)' in html
            assert 'CHARGE NOW' not in html
        assert 'batteryBox(data.battery)' in dashboard.webui.read_page(dashboard._HTML_PATH)


class TestDashboardHTML:
    def test_html_template_present(self, dashboard):
        assert '<!DOCTYPE html>' in dashboard.webui.read_page(dashboard._HTML_PATH)

    def test_html_references_api_endpoint(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "'api/status'" in html and "'api/status?refresh=1'" in html

    def test_title_says_neoracer(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert '<title>NeoRacer</title>' in html
        assert 'RACECAR Neo' not in html and 'UAV Neo' not in html

    def test_system_health_section_present(self, dashboard):
        # The target div and the JS field name must agree.
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'id="system-health"' in html
        assert 'data.system_health' in html

    def test_three_app_rows_in_order(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        rows = [html.index(f'id="apps-{g}"') for g in ('core', 'tools', 'autonomy')]
        assert rows == sorted(rows)
        for word in ('>Core<', '>Tools<', '>Autonomy<'):
            assert word in html, word
        assert "for (const group of ['core', 'tools', 'autonomy'])" in html
        assert "confirm('Stop the running apps?')" in html
        for gone in ('Lab dashboards', 'apps-apps', 'Stop all lab dashboards?'):
            assert gone not in html, gone

    def test_planned_apps_show_as_placeholders(self, dashboard):
        html = (SCRIPTS / 'dashboard.html').read_text()
        for name in ('Files',):
            assert f"name: '{name}'" in html, name
        # No placeholder ships for an app that is not built, as upstream's 0.9.3.
        for name in ('Modules', 'Scripter', 'Planner'):
            assert f"name: '{name}'" not in html, name
        assert '.app.planned .glyph { border-style: dashed;' in html
        assert '!apps.some((a) => a.name === p.name)' in html


class TestConfig:
    def test_port_matches_the_service(self, dashboard):
        assert dashboard.PORT == 8080
        unit = (SCRIPTS / 'neoracer-dashboard.service').read_text()
        assert 'Description=Neoracer Web Dashboard (port 8080)' in unit
        assert 'neoracer_ros2_driver/scripts/dashboard.py' in unit


class TestWatchdogView:
    def test_no_watchdog_state_keeps_the_topic_status(self, dashboard):
        assert dashboard.watchdog_view('dead', None) == ('dead', '')

    def test_healthy_keeps_the_topic_status(self, dashboard):
        assert dashboard.watchdog_view('healthy', {'state': 'healthy'}) == ('healthy', '')

    def test_gave_up_is_dead_with_advice(self, dashboard):
        status, detail = dashboard.watchdog_view('dead', {'state': 'gave_up'})
        assert status == 'dead' and 'gave up' in detail

    def test_no_device_is_amber(self, dashboard):
        assert dashboard.watchdog_view('dead', {'state': 'no_device'})[0] == 'stale'

    def test_restarting_shows_the_count(self, dashboard):
        status, detail = dashboard.watchdog_view('dead', {'state': 'restarting', 'restarts': 3})
        assert status == 'stale' and '3' in detail

    def test_disabled_is_off(self, dashboard):
        # Off, as on System Health; the NeoRacer's unsupervised reads not detected.
        assert dashboard.watchdog_view('dead', {'state': 'disabled'})[0] == 'off'


class TestNodeStatus:
    CAMERA = {'supervised': True}
    INFERENCE = {'supervised': False}

    def test_a_publisher_is_healthy(self, dashboard):
        assert dashboard.node_status(True, self.CAMERA, True, None) == ('healthy', '')

    def test_a_subsystem_launched_off_reads_off(self, dashboard):
        assert dashboard.node_status(False, self.INFERENCE, False, None)[0] == 'off'
        assert dashboard.node_status(False, self.CAMERA, False, None)[0] == 'off'

    def test_missing_reads_dead_or_unsupervised(self, dashboard):
        assert dashboard.node_status(False, self.CAMERA, True, None)[0] == 'dead'
        assert dashboard.node_status(False, self.INFERENCE, True, None)[0] == 'unsupervised'

    def test_the_watchdog_state_wins(self, dashboard):
        watched = {'state': 'disabled'}
        assert dashboard.node_status(False, self.CAMERA, True, watched) == ('off', 'Turned off')


class TestAutonomyView:
    def test_stopped_or_never_started_is_off(self, dashboard):
        for values in (None, {'mode': 'off', 'map': 'room'}):
            view = dashboard.autonomy_view(values, 1.0)
            assert view['status'] == 'off' and view['headline'] == 'Stopped'
            assert view['port'] == 8088

    def test_localized_is_healthy_with_fit_and_spread(self, dashboard):
        values = {
            'mode': 'localization', 'map': 'room', 'localizer': 'amcl', 'localized': 'true',
            'scan_fit': '0.81', 'pose_sd_m': '0.12', 'pose_sd_deg': '5.3',
        }  # fmt: skip
        view = dashboard.autonomy_view(values, 0.5)
        assert view['status'] == 'healthy'
        assert view['headline'] == 'Localization on room (amcl)'
        assert view['lines'] == ['Localized', 'Scan fit 81%', 'Spread 0.12 m, 5 deg']

    def test_not_localized_is_yellow(self, dashboard):
        view = dashboard.autonomy_view({'mode': 'localization', 'localized': 'false'}, 0.5)
        assert view['status'] == 'stale' and view['lines'][0] == 'Not localized'

    def test_mapping_shows_the_save(self, dashboard):
        values = {'mode': 'mapping', 'map': 'hall', 'localized': 'true'}
        view = dashboard.autonomy_view(values, 0.5)
        assert view['headline'] == 'Mapping on hall' and view['lines'][-1] == 'Not saved'
        no_map = dashboard.autonomy_view({'mode': 'mapping', 'localized': 'false'}, 0.5)
        assert no_map['headline'] == 'Mapping. No map'
        late = dashboard.autonomy_view(values, 60.0)
        assert late['lines'] == ['No status for 60 s.']

    def test_old_status_is_red(self, dashboard):
        view = dashboard.autonomy_view({'mode': 'mapping', 'map': 'hall'}, 12.0)
        assert view['status'] == 'dead' and '12 s' in view['lines'][0]

    def test_html_has_the_autonomy_section(self, dashboard):
        html = (Path(dashboard.__file__).parent / 'dashboard.html').read_text()
        assert 'id="autonomy"' in html and 'data.autonomy' in html


def _short(unit):
    return unit.removesuffix('.service')


class FakeRun:
    """subprocess.run stand-in: answers is-active from `states`, records the rest."""

    def __init__(self, states, fail=None, stderr=''):
        self.states = {_short(u): s for u, s in states.items()}
        self.fail, self.stderr, self.calls = fail, stderr, []

    def __call__(self, argv, **_):
        self.calls.append(argv)
        if argv[:2] == ['systemctl', 'is-active']:
            out = '\n'.join(self.states.get(_short(u), 'inactive') for u in argv[2:])
            return completed(stdout=out, returncode=0, stderr='')
        assert argv[:3] == ['sudo', '-n', 'systemctl'], argv
        verb, unit = argv[3], argv[4]
        if self.fail == verb:
            return completed(stdout='', returncode=1, stderr=self.stderr)
        self.states[_short(unit)] = 'inactive' if verb == 'stop' else 'active'
        return completed(stdout='', returncode=0, stderr='')

    def sent(self):
        """Return (verb, unit) for every unit command, in order."""
        return [(c[3], c[4]) for c in self.calls if c[:3] == ['sudo', '-n', 'systemctl']]


NO_SUDOERS = 'sudo: a password is required'
LABS = ['wallfollow', 'camlabel', 'pursuit', 'eps', 'smartfollow', 'linefollow', 'webteleop']


class TestHome:
    def test_apps_and_ports_come_from_the_registry(self, dashboard):
        assert dashboard.APPS == apps.all_apps()
        assert dashboard.PORT == apps.home_port()
        assert dashboard.MAPVIEW_PORT == apps.port('mapview')

    def test_apps_are_the_three_rows(self, dashboard):
        # Core, Tools and Autonomy, as upstream's 8080 page; the three
        # NeoRacer-only dashboards (pursuit, eps, smartfollow) sit in Tools
        # with the four upstream ones.
        by_id = {a['id']: a for a in dashboard.APPS}
        groups = {g: [a['id'] for a in dashboard.APPS if a['group'] == g]
                  for g in ('core', 'tools', 'autonomy')}  # fmt: skip
        assert groups == {
            'core': ['profile', 'jupyter', 'files'],
            'tools': ['terminal', *LABS],
            'autonomy': ['mapview', 'planner'],
        }
        assert by_id['mapview']['name'] == 'Mapper' and by_id['planner']['name'] == 'Planner'
        ports = {a['id']: a['port'] for a in dashboard.APPS}
        assert ports == {
            'profile': 8092, 'terminal': 8091, 'jupyter': 8888, 'files': 8089, 'mapview': 8088,
            'wallfollow': 8081,
            'camlabel': 8082, 'pursuit': 8083, 'eps': 8084, 'smartfollow': 8085,
            'linefollow': 8086, 'webteleop': 8087, 'planner': 8090,
        }  # fmt: skip
        for app_id, app in by_id.items():
            assert app['unit'] == f'neoracer-{app_id}'
        exclusive = [a['id'] for a in dashboard.APPS if a['exclusive']]
        assert exclusive == [
            'wallfollow',
            'pursuit',
            'eps',
            'smartfollow',
            'linefollow',
            'webteleop',
            'planner',
        ]
        startable = [a['id'] for a in dashboard.APPS if a['startable']]
        assert startable == ['terminal', *LABS, 'planner']

    def test_terminal_starts_when_opened(self, dashboard):
        run = FakeRun({})
        assert dashboard.open_app('terminal', run) == (True, 'Terminal started.')
        assert run.states['neoracer-terminal'] == 'active'
        assert dashboard.open_app('terminal', run) == (True, 'Terminal is running.')

    def test_clear_apps_stops_the_terminal_too(self, dashboard):
        run = FakeRun({'neoracer-terminal': 'active', 'neoracer-camlabel': 'active'})
        dashboard.clear_apps(run)
        assert run.states['neoracer-terminal'] == 'inactive'
        assert run.states['neoracer-camlabel'] == 'inactive'

    def test_lab_names_match_racecar_service(self):
        # The tile units are the ones `racecar service` and setup install:
        # the registry's dashboards, which the tool reads by their `dir`.
        tool = (SCRIPTS / 'racecar-tool.sh').read_text()
        assert 'list --where dir --fields unit' in tool
        listed = [a['unit'] for a in apps.all_apps() if a.get('dir')]
        assert listed == [f'neoracer-{lab}' for lab in LABS]

    def test_no_override_or_placeholder_tile(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'override' not in html.lower()
        assert all(a['unit'] for a in dashboard.APPS)

    def test_every_app_icon_exists(self, dashboard):
        icons = (SCRIPTS / 'web' / 'icons.svg').read_text()
        for item in dashboard.APPS + dashboard.FEATURES:
            assert f'id="{item["icon"]}"' in icons, item['icon']

    def test_open_exclusive_stops_the_other_first(self, dashboard):
        run = FakeRun({'neoracer-webteleop': 'active'})
        ok, _ = dashboard.open_app('linefollow', run)
        assert ok
        assert run.sent() == [
            ('stop', 'neoracer-webteleop.service'),
            ('start', 'neoracer-linefollow.service'),
        ]

    @pytest.fixture
    def lease(self, tmp_path, monkeypatch):
        from neoracer_ros2_driver import drive_lease

        monkeypatch.setenv(drive_lease.FOLDER_ENV, str(tmp_path))
        return lambda owner, name: drive_lease.DriveLease(owner, name, tmp_path)

    @pytest.mark.parametrize('owner, name', [('program', 'Program'), ('nav', 'racecar nav'),
                                             ('calibration', 'Calibration')])  # fmt: skip
    def test_a_driving_app_does_not_open_over_a_program(self, dashboard, lease, owner, name):
        lease(owner, name).take()
        run = FakeRun({'neoracer-webteleop': 'active'})
        assert dashboard.open_app('linefollow', run) == (False, f'{name} is driving.')
        assert run.states['neoracer-webteleop'] == 'active'
        assert dashboard.open_app('webteleop', run)[0]
        assert dashboard.open_app('camlabel', run)[0]

    def test_between_apps_the_page_asks_instead(self, dashboard, lease):
        # An app holds the lease: the page asks to stop it first, as before the lease.
        lease('webteleop', 'Web Teleop').take()
        assert dashboard.open_app('linefollow', FakeRun({}))[0]
        assert dashboard.driver_view() == {'name': 'Web Teleop', 'share': False}

    def test_open_running_exclusive_does_nothing(self, dashboard):
        run = FakeRun({'neoracer-wallfollow': 'active'})
        assert dashboard.open_app('wallfollow', run)[0]
        assert not run.sent()

    def test_open_camlabel_leaves_the_driving_app_running(self, dashboard):
        run = FakeRun({'neoracer-webteleop': 'active'})
        ok, message = dashboard.open_app('camlabel', run)
        assert ok and message == 'Camera Label started.'
        assert run.states['neoracer-webteleop'] == 'active'
        assert run.states['neoracer-camlabel'] == 'active'

    def test_open_stopped_core_app_says_it_could_not(self, dashboard):
        run = FakeRun({'neoracer-mapview': 'inactive'})
        ok, message = dashboard.open_app('mapview', run)
        assert not ok and message == 'Could not start Mapper.'
        assert not run.sent()

    def test_clear_apps_leaves_the_boot_apps(self, dashboard):
        run = FakeRun({'neoracer-mapview': 'active', 'neoracer-jupyter': 'active',
                       'neoracer-webteleop': 'active', 'neoracer-camlabel': 'active',
                       'neoracer-dashboard': 'active', 'neoracer-teleop': 'active'})  # fmt: skip
        assert dashboard.clear_apps(run) == (True, '')
        assert run.states['neoracer-webteleop'] == 'inactive'
        assert run.states['neoracer-camlabel'] == 'inactive'
        for unit in (
            'neoracer-mapview',
            'neoracer-jupyter',
            'neoracer-dashboard',
            'neoracer-teleop',
        ):
            assert run.states[unit] == 'active'

    def test_clear_apps_failure_is_one_line(self, dashboard):
        run = FakeRun({'neoracer-linefollow': 'active'}, fail='stop', stderr=NO_SUDOERS)
        assert dashboard.clear_apps(run) == (False, 'Could not stop the apps.')

    def test_clear_apps_with_none_running(self, dashboard):
        assert dashboard.clear_apps(FakeRun({})) == (True, '')

    def test_clear_apps_stops_every_unit_outside_units_core(self, dashboard):
        # The set Clear apps stops is the registry minus units.CORE, not a group.
        stopped = {a['unit'] for a in dashboard.APPS if a['unit'] not in dashboard.CORE_UNITS}
        assert stopped == {f'neoracer-{lab}' for lab in ('terminal', *LABS, 'planner')}
        assert dashboard.CORE_UNITS >= {
            'neoracer-jupyter',
            'neoracer-mapview',
            'neoracer-dashboard',
        }

    def test_clear_log_hides_earlier_lines_and_keeps_the_file(
        self, dashboard, tmp_path, monkeypatch
    ):
        log = tmp_path / 'watchdog.log'
        log.write_text('old 1\nold 2\n')
        monkeypatch.setattr(dashboard, 'WATCHDOG_LOG', log)
        monkeypatch.setattr(dashboard, 'WATCHDOG_CLEARED', tmp_path / 'watchdog.cleared')
        assert dashboard._read_watchdog_tail() == ['old 1', 'old 2']
        assert dashboard.clear_watchdog_log() == (True, 'Log cleared.')
        assert dashboard._read_watchdog_tail() == []
        with log.open('a') as f:
            f.write('new 1\n')
        assert dashboard._read_watchdog_tail() == ['new 1']
        assert log.read_text().startswith('old 1')
        log.write_text('fresh\n')  # a new session's log is shorter than the mark
        assert dashboard._read_watchdog_tail() == ['fresh']

    def test_open_refuses_unknown(self, dashboard):
        assert dashboard.open_app('../x', FakeRun({})) == (False, 'Reload the page.')

    def test_app_ready_needs_an_answer(self, dashboard):
        server = ThreadingHTTPServer(('127.0.0.1', 0), BaseHTTPRequestHandler)
        port = server.server_address[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            assert dashboard.app_ready(port)
        finally:
            server.shutdown()
            server.server_close()
        assert not dashboard.app_ready(port, timeout=0.2)

    def test_app_ready_reads_the_whole_answer(self, dashboard):
        # A probe that closed with the page unread cut the app off mid-write,
        # and Python's http.server printed a traceback in the app's journal.
        errors = []

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):  # noqa: N802
                body = b'x' * (4 << 20)
                self.send_response(200)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                try:
                    self.wfile.write(body)
                except OSError as exc:
                    errors.append(exc)

            def log_message(self, fmt, *args):
                pass

        server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            assert dashboard.app_ready(server.server_address[1], timeout=5)
        finally:
            server.shutdown()
            server.server_close()  # joins the request thread, so errors is complete
        assert errors == []

    def test_launch_page_opens_then_waits(self, dashboard):
        html = dashboard.webui.read_page(dashboard._LAUNCH_PATH)
        assert "NrApi.post('api/open'" in html and 'api/ready?app=' in html
        assert 'location.replace' in html and 'id="cancel"' in html
        assert 'window.close()' in html
        assert 'Try again' not in html

    def test_unit_states_in_order(self, dashboard):
        run = FakeRun({'neoracer-mapview': 'active', 'neoracer-jupyter': 'failed'})
        states = dashboard.unit_states(['neoracer-mapview', 'neoracer-jupyter', 'neoracer-x'], run)
        assert states == {
            'neoracer-mapview': 'active', 'neoracer-jupyter': 'failed', 'neoracer-x': 'inactive'
        }  # fmt: skip
        apps = dashboard.app_list(states)
        by_id = {a['id']: a['state'] for a in apps}
        assert by_id['mapview'] == 'active' and by_id['jupyter'] == 'failed'
        assert by_id['webteleop'] == 'unknown'

    def test_activate_stops_the_running_lab_first(self, dashboard):
        run = FakeRun({'neoracer-webteleop': 'active', 'neoracer-mapview': 'active'})
        ok, message = dashboard.activate('wallfollow', run)
        assert ok and message == 'Wall Follow active.'
        assert run.sent() == [
            ('stop', 'neoracer-webteleop.service'),
            ('start', 'neoracer-wallfollow.service'),
        ]
        assert run.states['neoracer-mapview'] == 'active'  # core services untouched

    def test_activate_none_stops_every_lab(self, dashboard):
        run = FakeRun({'neoracer-linefollow': 'active', 'neoracer-pursuit': 'active'})
        assert dashboard.activate('none', run) == (True, 'Lab dashboards stopped.')
        assert run.states['neoracer-linefollow'] == 'inactive'
        assert run.states['neoracer-pursuit'] == 'inactive'

    def test_activate_failure_names_the_app(self, dashboard):
        run = FakeRun({}, fail='start', stderr=NO_SUDOERS)
        ok, message = dashboard.activate('linefollow', run)
        assert not ok and message == 'Could not start Line Follow.'

    def test_a_systemctl_error_is_one_line(self, dashboard):
        stderr = 'Failed to start neoracer-eps.service: Unit neoracer-eps.service not found.'
        ok, message = dashboard.activate('eps', FakeRun({}, fail='start', stderr=stderr))
        assert not ok and message == 'Could not start Policy Search.'

    def test_activate_refuses_unknown_and_core_units(self, dashboard):
        run = FakeRun({})
        for target in ('mapview', 'jupyter', 'camlabel', '../x', ''):
            ok, _ = dashboard.activate(target, run)
            assert not ok
        assert not run.sent()

    def test_every_command_is_one_the_sudoers_file_allows(self, dashboard, monkeypatch, tmp_path):
        # Plan D9: each neoracer-* unit by its full name; start, stop and
        # restart only; the lab dashboards and teleop's restart from this page.
        monkeypatch.setattr(dashboard.features, 'state_file', lambda: tmp_path / 'f.conf')
        run = FakeRun({})
        for lab in LABS:
            dashboard.open_app(lab, run)
        dashboard.clear_apps(run)
        dashboard.apply_features(dashboard.features.DEFAULTS, run)
        labs = {f'neoracer-{lab}.service' for lab in LABS}
        for argv in run.calls:
            if argv[0] == 'systemctl':
                assert argv[1] == 'is-active', argv
                continue
            assert re.fullmatch(r'sudo -n systemctl (start|stop|restart) neoracer-\w+\.service',
                                ' '.join(argv)), argv  # fmt: skip
            verb, unit = argv[3], argv[4]
            assert (verb in ('start', 'stop') and unit in labs) or (
                verb, unit) == ('restart', 'neoracer-teleop.service'), argv  # fmt: skip

    def test_page_uses_the_shared_assets(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'ui/neoracer.css' in html and 'ui/brand/' in html and 'launch?app=' in html
        assert 'class="for-dark" src="ui/brand/neoracer-logo-reversed.svg"' in html
        assert 'class="for-light" src="ui/brand/neoracer-logo.svg"' in html
        assert 'href="health"' in html

    @pytest.mark.parametrize('page', ['dashboard.html', 'dashboard_launch.html'])
    def test_pages_carry_no_upstream_brand_or_licensed_face(self, page):
        text = (SCRIPTS / page).read_text().lower()
        for banned in ('--rcn-', 'rcn-', 'barlow', 'kernel', 'racecar neo', 'base64'):
            assert banned not in text, (page, banned)


class TestHttp:
    @pytest.fixture
    def server(self, dashboard):
        srv = ThreadingHTTPServer(('127.0.0.1', 0), dashboard.DashboardHandler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()

        def request(method, path, body=None, headers=None):
            conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
            body = None if body is None else json.dumps(body)
            conn.request(method, path, body=body, headers=headers or {})
            resp = conn.getresponse()
            return resp.status, resp.getheader('Content-Type'), resp.read()

        yield request
        srv.shutdown()
        srv.server_close()

    def test_pages(self, server):
        assert server('GET', '/launch?app=wallfollow')[:2] == (200, 'text/html; charset=utf-8')
        assert server('GET', '/')[:2] == (200, 'text/html; charset=utf-8')

    def test_ready_answers_for_known_apps_only(self, server, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, 'app_ready', lambda port: port == 8081)
        status, _, body = server('GET', '/api/ready?app=wallfollow')
        assert status == 200 and json.loads(body) == {'ready': True, 'port': 8081}
        assert server('GET', '/api/ready?app=nope')[0] == 404

    def test_open_an_unknown_app_is_refused(self, server, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, '_refresh_apps', lambda: None)
        status, _, body = server('POST', '/api/open', {'app': 'nope'})
        assert status == 400 and json.loads(body) == {'ok': False, 'message': 'Reload the page.'}

    def test_unknown_post_routes_are_404(self, server):
        assert server('POST', '/api/override', {'action': 'start'})[0] == 404

    def test_a_post_from_another_site_is_refused(self, server, dashboard, monkeypatch):
        opened = []
        monkeypatch.setattr(dashboard, 'open_app', lambda target: (opened.append(target), 'ok'))
        monkeypatch.setattr(dashboard, '_refresh_apps', lambda: None)
        foreign = {'Origin': 'http://evil.example'}
        status, _, body = server('POST', '/api/open', {'app': 'wallfollow'}, foreign)
        assert status == 403 and body == b'Not allowed from this page.'
        assert opened == []

    def test_a_request_for_another_host_is_refused_first(self, server, dashboard, monkeypatch):
        # A name pointed at the car (DNS rebinding) is both the Origin and the
        # Host, so the Origin check would pass; webui.own_host answers 421 before
        # any route.
        opened = []
        monkeypatch.setattr(dashboard, 'open_app', lambda target: (opened.append(target), 'ok'))
        monkeypatch.setattr(dashboard, '_refresh_apps', lambda: None)
        names = frozenset({'localhost', 'car', 'car.local'})
        monkeypatch.setattr(dashboard.webui, 'car_names', lambda: names)
        other = {'Origin': 'http://other.local:8080', 'Host': 'other.local:8080'}
        status, _, body = server('POST', '/api/open', {'app': 'wallfollow'}, other)
        assert status == 421 and body == b'Not allowed from this address.'
        assert server('GET', '/', headers={'Host': 'car.local:8080'})[0] == 200
        assert opened == []


TELEOP, AUTONOMY = 'neoracer-teleop.service', 'neoracer-autonomy.service'


class TestFeatures:
    def test_tiles(self, dashboard):
        assert [f['id'] for f in dashboard.FEATURES] == ['camera', 'detections', 'autonomy']
        camera = [a['id'] for a in dashboard.APPS if a.get('needs') == 'camera']
        assert camera == ['camlabel', 'linefollow']
        # pursuit and smartfollow read /edgetpu/inference.
        inference = [a['id'] for a in dashboard.APPS if a.get('needs') == 'inference']
        assert inference == ['pursuit', 'smartfollow']

    def test_every_need_is_a_feature_the_page_turns_on(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "camera: { feature: 'camera'" in html
        assert "inference: { feature: 'detections'" in html
        assert dashboard.features.NEEDS == {'detections': 'camera'}

    def test_states(self, dashboard):
        wanted = {'camera': True, 'detections': False}
        items = dashboard.feature_list(
            {TELEOP: 'active', AUTONOMY: 'inactive'}, wanted, wanted, False, {}
        )
        assert [i['state'] for i in items] == ['active', 'inactive', 'inactive']

    def test_pending_restart_shows_starting(self, dashboard):
        items = dashboard.feature_list(
            {TELEOP: 'active'},
            {'camera': True, 'detections': True},
            {'camera': True, 'detections': False},
            False,
            {},
        )
        assert items[1]['state'] == 'activating'
        items = dashboard.feature_list(
            {TELEOP: 'active'}, dashboard.features.DEFAULTS, dashboard.features.DEFAULTS, True, {}
        )
        assert items[0]['state'] == items[1]['state'] == 'activating'

    def test_teleop_down_reads_off(self, dashboard):
        items = dashboard.feature_list(
            {TELEOP: 'inactive'},
            dashboard.features.DEFAULTS,
            dashboard.features.DEFAULTS,
            False,
            {},
        )
        assert items[0]['state'] == 'inactive'

    def test_last_run(self, dashboard, tmp_path):
        path = tmp_path / 'autonomy.conf'
        assert dashboard.last_run(path) == {}
        path.write_text('AUTONOMY_MODE=localization\nAUTONOMY_MAP=hall\n')
        assert dashboard.last_run(path) == {'mode': 'localization', 'map': 'hall'}
        path.write_text('AUTONOMY_MODE=off\nAUTONOMY_MAP=hall\n')
        assert dashboard.last_run(path) == {}

    def test_last_run_follows_the_mode_file_override(self, dashboard, tmp_path, monkeypatch):
        path = tmp_path / 'other.conf'
        path.write_text('AUTONOMY_MODE=mapping\nAUTONOMY_MAP=hall\n')
        monkeypatch.setenv('RACECAR_AUTONOMY_CONF', str(path))
        assert dashboard.last_run() == {'mode': 'mapping', 'map': 'hall'}


class _ToolRun(FakeRun):
    """FakeRun that also answers `racecar map` calls."""

    def __init__(self, dashboard, states, codes=None):
        super().__init__(states)
        self.map_tool = list(dashboard.MAP_TOOL)
        self.codes = codes or {}
        self.tool = []

    def __call__(self, argv, **kw):
        if argv[:2] == self.map_tool:
            action = argv[2]
            self.tool.append(action)
            if action == 'stop':
                self.states[_short(AUTONOMY)] = 'inactive'
            if action == 'resume':
                self.states[_short(AUTONOMY)] = 'active'
            code = self.codes.get(action, 0)
            return completed(stdout=f'{action} done\n', stderr='', returncode=code)
        return super().__call__(argv, **kw)


RESTART_TELEOP = ['sudo', '-n', 'systemctl', 'restart', TELEOP]


class TestApplyFeatures:
    @pytest.fixture
    def tool(self, dashboard, monkeypatch, tmp_path):
        monkeypatch.setattr(dashboard.features, 'state_file', lambda: tmp_path / 'f.conf')
        monkeypatch.setattr(dashboard.features, 'boot_id', lambda: 'b')
        return lambda *a, **k: _ToolRun(dashboard, *a, **k)

    def test_restarts_teleop_and_writes_the_choice(self, dashboard, tool):
        run = tool({TELEOP: 'active'})
        message = dashboard.apply_features({'camera': False, 'detections': False}, run)
        assert RESTART_TELEOP in run.calls
        assert run.tool == [] and message == ''
        assert dashboard.features.read() == {'camera': False, 'detections': False}

    def test_autonomy_is_stopped_first_and_resumed(self, dashboard, tool):
        run = tool({TELEOP: 'active', AUTONOMY: 'active'})
        message = dashboard.apply_features(
            {'camera': True, 'detections': True}, run, sleep=lambda s: None
        )
        restart = run.calls.index(RESTART_TELEOP)
        assert run.tool == ['stop', 'resume'] and restart > 0
        assert message == ''

    def test_planner_drives_through_autonomy(self, dashboard, tool, monkeypatch):
        # An Autonomy app opens over a running autonomy unit; the other
        # driving app still closes first.
        monkeypatch.setattr(dashboard, 'last_run', lambda: {'mode': 'localization', 'map': 'hall'})
        run = tool({AUTONOMY: 'active', 'neoracer-webteleop': 'active'})
        assert dashboard.open_app('planner', run)[0] and run.tool == []
        assert run.states['neoracer-planner'] == 'active'
        assert run.states['neoracer-webteleop'] == 'inactive'
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "app.exclusive && app.group !== 'autonomy'" in html

    def test_a_driving_app_opened_meanwhile_keeps_autonomy_stopped(self, dashboard, tool):
        # The apps page turns detections on while Pure Pursuit opens; a resume
        # would stop Pure Pursuit again (racecar map resume stops driving apps).
        run = tool({TELEOP: 'active', AUTONOMY: 'active'})

        def sleep(_sec):
            run.states['neoracer-pursuit'] = 'active'

        message = dashboard.apply_features({'camera': True, 'detections': True}, run, sleep=sleep)
        assert run.tool == ['stop']
        assert message == 'Autonomy stays stopped while Pure Pursuit is open.'

    def test_a_failed_stop_leaves_teleop_alone(self, dashboard, tool):
        run = tool({TELEOP: 'active', AUTONOMY: 'active'}, codes={'stop': 1})
        message = dashboard.apply_features(dashboard.features.DEFAULTS, run)
        assert message == 'Could not stop autonomy.'
        assert not [c for c in run.calls if 'restart' in c]

    def test_a_failed_restart_is_one_line(self, dashboard, tool):
        run = tool({TELEOP: 'active'})
        run.fail, run.stderr = 'restart', NO_SUDOERS
        message = dashboard.apply_features(dashboard.features.DEFAULTS, run)
        assert message == 'Could not restart teleop.'
        failure = dashboard.feature_failure('camera', False)
        assert dashboard.apply_features(dashboard.features.DEFAULTS, run, failure=failure) == (
            'Could not turn off the camera.'
        )

    def test_the_map_tool_is_neoracer_map(self, dashboard):
        # scripts/neoracer_map.py comes with F25 (Names and specs).
        assert Path(dashboard.MAP_TOOL[-1]).name == 'neoracer_map.py'

    def test_autonomy_actions(self, dashboard, tool):
        run = tool({AUTONOMY: 'active'})
        assert dashboard.autonomy_action('save-stop', run) == ''
        assert run.tool == ['save', 'stop']
        run = tool({AUTONOMY: 'active'}, codes={'save': 1})
        assert dashboard.autonomy_action('save-stop', run) == 'Could not stop autonomy.'
        assert run.tool == ['save']
        assert dashboard.autonomy_action('resume', tool({})) == ''
        assert dashboard.autonomy_action('resume', tool({}, codes={'resume': 1})) == (
            'Could not resume autonomy.'
        )
        with pytest.raises(ValueError):
            dashboard.autonomy_action('rm', run)


class TestFeatureEndpoint:
    def test_rejects_unknown_and_busy(self, dashboard, monkeypatch):
        job = dashboard.FeatureJob()
        monkeypatch.setattr(dashboard, '_features_job', job)
        assert dashboard.change_feature('lidar', False) == (False, 'Reload the page.')
        assert dashboard.change_feature('autonomy', True, 'go') == (False, 'Reload the page.')
        assert job.start(lambda: 'x' if __import__('time').sleep(0.3) is None else '', 'x')
        assert dashboard.change_feature('autonomy', True, 'resume') == (
            False,
            'Another change is running.',
        )

    def test_only_a_teleop_restart_marks_camera_and_detections(
        self, dashboard, monkeypatch, tmp_path
    ):
        # Starting or stopping autonomy leaves teleop running, so the camera
        # and detections tiles keep their state; a camera change restarts teleop.
        gate = threading.Event()
        monkeypatch.setattr(dashboard, '_features_job', dashboard.FeatureJob())
        monkeypatch.setattr(dashboard, 'autonomy_action', lambda action: gate.wait(5) and 'done')
        monkeypatch.setattr(dashboard, 'apply_features', lambda values: gate.wait(5) and 'done')
        monkeypatch.setattr(dashboard, 'unit_states', lambda units: dict.fromkeys(units, 'active'))
        monkeypatch.setattr(dashboard, 'last_run', lambda: {})
        monkeypatch.setattr(dashboard.features, 'state_file', lambda: tmp_path / 'f.conf')
        defaults = dict(dashboard.features.DEFAULTS)
        monkeypatch.setattr(dashboard.features, 'running', lambda: defaults)

        def tiles():
            return [i['state'] for i in dashboard.features_view()['items'][:2]]

        def finish():
            gate.set()
            deadline = time.monotonic() + 5
            while dashboard._features_job.state()['busy'] and time.monotonic() < deadline:
                time.sleep(0.01)
            gate.clear()

        assert dashboard.change_feature('autonomy', True, 'resume')[0]
        assert tiles() == ['active', 'inactive']
        finish()
        assert dashboard.change_feature('camera', False)[0]
        assert tiles() == ['activating', 'activating']
        finish()

    def test_a_topic_launched_off_reads_off_in_the_rates(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "if (r.off) return '<span class=\"nr-badge off\">Off</span>';" in html
        source = Path(dashboard.__file__).read_text()
        assert "rates[topic] = {'hz': None, 'stale': False, 'off': True}" in source

    def test_page_has_features(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'id="features"' in html and 'id="autosheet"' in html
        assert '`Turn on ${need.what} and open ${app.name}?`' in html
        assert "what: 'the camera'" in html and "what: 'detections'" in html
        assert 'pause for about 15 seconds' not in html

    def test_camera_and_detections_read_restarting_while_teleop_restarts(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "const RESTARTING = ['starting', 'Restarting', 'Restarting'];" in html
        assert "state === 'activating' && item.restarts ? RESTARTING : APP_STATE[state]" in html
        assert "restarts: f.id !== 'autonomy'" in html

    @pytest.mark.parametrize(('page', 'seconds'), [('dashboard.html', 3), ('health.html', 2)])
    def test_the_live_square_explains_itself_at_the_page_poll_rate(self, page, seconds):
        html = (Path(__file__).resolve().parent.parent / 'scripts' / page).read_text()
        assert f'const POLL_MS = {seconds}000;' in html and 'const MISSES = 2;' in html
        title = f'id="live" title="The page asks the car for its status every {seconds} seconds'
        assert title in html
        assert 'It reads No answer after two requests in a row fail.' in html

    def test_the_title_hides_the_default_host_name(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "const DEFAULT_HOST = 'neoracer';" in html
        assert 'name.toLowerCase() !== DEFAULT_HOST' in html
        assert "$('host').textContent = shownHost(data.host);" in html

    def test_the_badge_names_the_parts_behind_it(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'Every box under System status, except Autonomy, is running or turned off.' in html
        assert "${named('Fault', faults)}${named('Check', checks)}Open System status" in html
        assert "n.status !== 'off' && !faults.includes(n)" in html


class TestDrivingAppsAndAutonomy:
    @pytest.fixture
    def tool(self, dashboard):
        return lambda *a, **k: _ToolRun(dashboard, *a, **k)

    def test_opening_a_driving_app_saves_and_stops_mapping(self, dashboard, tool, monkeypatch):
        monkeypatch.setattr(dashboard, 'last_run', lambda: {'mode': 'mapping', 'map': 'hall'})
        run = tool({AUTONOMY: 'active'})
        ok, _ = dashboard.open_app('webteleop', run)
        assert ok and run.tool == ['save', 'stop']
        assert run.states['neoracer-webteleop'] == 'active'

    def test_opening_a_driving_app_stops_localization(self, dashboard, tool, monkeypatch):
        monkeypatch.setattr(dashboard, 'last_run', lambda: {'mode': 'localization', 'map': 'hall'})
        run = tool({AUTONOMY: 'active'})
        assert dashboard.open_app('linefollow', run)[0] and run.tool == ['stop']

    def test_a_failed_save_keeps_mapping_and_the_app_closed(self, dashboard, tool, monkeypatch):
        monkeypatch.setattr(dashboard, 'last_run', lambda: {'mode': 'mapping', 'map': 'hall'})
        run = tool({AUTONOMY: 'active'}, codes={'save': 1})
        ok, message = dashboard.open_app('wallfollow', run)
        assert not ok and message == 'Could not stop autonomy.'
        assert run.states.get('neoracer-wallfollow', 'inactive') == 'inactive'

    def test_camera_label_leaves_autonomy_running(self, dashboard, tool):
        run = tool({AUTONOMY: 'active'})
        assert dashboard.open_app('camlabel', run)[0] and run.tool == []

    def test_page_asks_before_stopping_autonomy(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert '`Save ${last.map}, stop mapping, and open ${app.name}?`' in html
        assert 'continue mapping ${last.map}?' in html and 'will close.' not in html


class TestOnDemand:
    class FakeGraphNode:
        def __init__(self):
            self.destroyed = []

        def destroy_subscription(self, sub):
            self.destroyed.append(sub)

    def test_rate_subscriptions_detach_and_counts_reset(self, sampler):
        s, _clock = sampler
        node = self.FakeGraphNode()
        s._subs = {'/scan': 'sub-scan', '/motor': 'sub-motor'}
        s.destroy_subscription = node.destroy_subscription
        s.attached_at = 1.0
        s._stamps['/scan'].extend([1.0, 1.1])
        s.detach_subscriptions()
        assert sorted(node.destroyed) == ['sub-motor', 'sub-scan']
        assert s._subs == {} and s.attached_at is None and not s._stamps['/scan']

    def test_warming_until_the_window_fills(self, sampler):
        s, clock = sampler
        s.attached_at = clock.t
        assert s.warming()
        clock.t += s._window + 0.1
        assert not s.warming()

    def test_view_tracking(self, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, '_view', dashboard.webui.IdleGate(dashboard.VIEW_IDLE_SEC))
        dashboard._wake.clear()
        assert dashboard.note_view() is True and dashboard._wake.is_set()
        assert dashboard.viewing()
        assert dashboard.note_view() is False


class TestLink:
    def _report(self, **kw):
        return {'rate_hz': 200.0, 'level': 0.0, **kw}

    def test_clean(self, dashboard):
        v = dashboard.link_view(self._report(), 1.0, None)
        assert (v['status'], v['word']) == ('healthy', '')
        assert (v['label'], v['detail']) == ('ESP32 link', '200 Hz. No parse failures')

    def test_recent_problem_holds_yellow(self, dashboard):
        v = dashboard.link_view(self._report(parse_failures=3, reconnects=1), 1.0, 20.0)
        assert (v['status'], v['word']) == ('stale', 'Frames lost')
        assert v['detail'] == '200 Hz. Since teleop started: 3 parse failures, 1 reconnect'

    def test_old_problem_clears(self, dashboard):
        v = dashboard.link_view(self._report(parse_failures=3), 1.0, 90.0)
        assert v['status'] == 'healthy'

    def test_stale_or_missing_report_is_red(self, dashboard):
        assert dashboard.link_view(None, None, None)['word'] == 'No reading'
        assert dashboard.link_view(self._report(), 10.0, None)['status'] == 'dead'
        down = dashboard.link_view(self._report(level=2.0, rate_hz=0.0), 1.0, 0.5)
        assert (down['status'], down['word']) == ('dead', 'No frames')

    def test_board_rates_come_from_the_link_report(self, dashboard):
        for topic in ('/imu/fused', '/odom'):
            assert topic not in dashboard.RATE_TOPICS
            assert topic in dashboard.DISPLAY_RATE_TOPICS
            assert topic in dashboard.sysinfo.DIAGNOSTIC_RATE_TOPICS
        assert "['health', 'link', 'Link', 'compute']" in dashboard.webui.read_page(
            dashboard._HTML_PATH
        )


# What the battery guard publishes on /battery/estimate, as the NeoRacer's
# guard writes it: no current, so no charge, power or time left.
GUARD_VALUES = {
    'level': 'warn',
    'valid': 'true',
    'volts': '11.05',
    'soc': '',
    'power_w': '',
    'minutes_left': '',
    'capacity_mah': '5200',
    'cells': '3',
    'cells_known': 'true',
}
# Upstream's guard carries the estimate when the current is known.
ESTIMATE_VALUES = {**GUARD_VALUES, 'soc': '3', 'power_w': '17.4', 'minutes_left': '2'}


class TestBatteryEstimate:
    def test_view(self, dashboard):
        view = dashboard.estimate_view(ESTIMATE_VALUES, 0.5)
        assert view == {'level': 'warn', 'minutes_left': 2.0, 'power_w': 17.4, 'soc': 3.0}

    def test_stale_or_missing(self, dashboard):
        assert dashboard.estimate_view(ESTIMATE_VALUES, 6.0) is None
        assert dashboard.estimate_view(None, None) is None

    def test_empty_values_are_none(self, dashboard):
        view = dashboard.estimate_view({'level': 'ok', 'minutes_left': ''}, 0.5)
        assert view['minutes_left'] is None and view['level'] == 'ok'

    def test_the_neoracer_guard_gives_a_level_and_no_estimate(self, dashboard):
        # The board reports no current, so the pills stay hidden and the level
        # alone reaches the page; the JSON holds null, never NaN.
        view = dashboard.estimate_view(GUARD_VALUES, 0.5)
        assert view == {'level': 'warn', 'minutes_left': None, 'power_w': None, 'soc': None}
        assert 'NaN' not in json.dumps(view)

    def test_no_shutdown_fields(self, dashboard):
        # The guard only warns: nothing counts down and nothing is canceled.
        view = dashboard.estimate_view({**GUARD_VALUES, 'level': 'floor'}, 0.5)
        assert view['level'] == 'floor'
        for gone in ('trigger', 'shutdown_in', 'can_cancel', 'cancel_used'):
            assert gone not in view

    def test_the_reading_carries_the_estimate(self, dashboard, monkeypatch):
        monkeypatch.setattr(
            dashboard,
            '_sampler',
            SimpleNamespace(battery=lambda: (11.05, 1.0), estimate=lambda: (GUARD_VALUES, 0.5)),
        )
        battery = dashboard.current_battery()
        assert (battery['volts'], battery['state']) == (11.05, 'low')
        assert battery['estimate']['level'] == 'warn'
        assert dashboard._battery_host()['estimate'] is None


class TestOrigins:
    @pytest.mark.parametrize(
        'origin, allowed',
        [
            ('http://car.local:8081', True),
            ('http://car.local:8087', True),
            ('http://car.local:8088', True),
            ('http://car.local:8888', True),
            ('http://car.local:8089', True),
            ('http://car.local:8099', False),
            ('http://car.local:8080', False),
            ('https://car.local:8081', False),
            ('http://other:8081', False),
        ],
    )
    def test_lab_origin(self, dashboard, origin, allowed):
        assert (dashboard.lab_origin(origin, 'car.local:8080') is not None) is allowed

    def test_no_origin_or_host(self, dashboard):
        assert dashboard.lab_origin(None, 'car.local:8080') is None
        assert dashboard.lab_origin('http://car.local:8081', None) is None

    def test_every_app_port_may_read_the_battery(self, dashboard):
        # The banner script runs on the lab pages and the map viewer.
        for app in dashboard.APPS:
            origin = f"http://car.local:{app['port']}"
            assert dashboard.lab_origin(origin, 'car.local:8080') == origin, app['id']


class TestBatteryEndpoints:
    @pytest.fixture
    def server(self, dashboard, monkeypatch):
        monkeypatch.setattr(
            dashboard,
            '_sampler',
            SimpleNamespace(
                battery=lambda: (11.05, 1.0),
                estimate=lambda: (GUARD_VALUES, 0.5),
                firmware=lambda: FIRMWARE,
            ),
        )
        srv = ThreadingHTTPServer(('127.0.0.1', 0), dashboard.DashboardHandler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()

        def request(method, path, headers=None):
            conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
            conn.request(
                method, path, body=b'{}' if method == 'POST' else None, headers=headers or {}
            )
            resp = conn.getresponse()
            request.cors = resp.getheader('Access-Control-Allow-Origin')
            body = resp.read()
            try:
                return resp.status, json.loads(body)
            except ValueError:
                # send_error answers with an HTML page.
                return resp.status, None

        yield request
        srv.shutdown()
        srv.server_close()

    def test_battery_for_a_lab_page(self, server):
        status, body = server('GET', '/api/battery', {'Origin': 'http://127.0.0.1:8081'})
        assert status == 200 and server.cors == 'http://127.0.0.1:8081'
        assert body['battery']['volts'] == 11.05
        assert body['battery']['estimate'] == {
            'level': 'warn',
            'minutes_left': None,
            'power_w': None,
            'soc': None,
        }

    def test_battery_for_another_site_gets_no_cors_header(self, server):
        status, body = server('GET', '/api/battery', {'Origin': 'http://evil.example'})
        assert status == 200 and server.cors is None
        assert body['battery']['estimate']['level'] == 'warn'

    def test_status_carries_the_estimate(self, server, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, 'note_view', lambda: False)
        status, body = server('GET', '/api/status')
        assert status == 200 and body['battery']['estimate']['level'] == 'warn'

    def test_no_shutdown_and_no_cancel_route(self, server):
        # The Jetson has no power-off privilege, and the guard only warns.
        assert server('POST', '/api/shutdown')[0] == 404
        assert server('POST', '/api/battery/cancel')[0] == 404

    def test_about_for_a_lab_page(self, server, dashboard):
        # The footer on every other port asks this page for the car and the versions.
        status, body = server('GET', '/api/about', {'Origin': 'http://127.0.0.1:8081'})
        assert status == 200 and server.cors == 'http://127.0.0.1:8081'
        assert body == {
            'driver': dashboard.webui.driver_version(),
            'firmware': FIRMWARE,
            'car': dashboard.car_label(dashboard.socket.gethostname(), ''),
        }

    def test_driver_nobody(self, server):
        status, body = server('GET', '/api/driver', {'Origin': 'http://127.0.0.1:8084'})
        assert status == 200 and body == {'driver': None}
        assert server.cors == 'http://127.0.0.1:8084'

    def test_driver_for_another_site_gets_no_cors_header(self, server):
        status, body = server('GET', '/api/driver', {'Origin': 'http://evil.example'})
        assert status == 200 and server.cors is None and body == {'driver': None}

    def test_about_for_another_site_gets_no_cors_header(self, server):
        status, body = server('GET', '/api/about', {'Origin': 'http://evil.example'})
        assert status == 200 and server.cors is None and body['firmware'] == FIRMWARE

    def test_about_before_the_board_answers(self, server, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard._sampler, 'firmware', lambda: None)
        status, body = server('GET', '/api/about')
        assert status == 200 and body['firmware'] is None
        assert body['driver'] == dashboard.webui.driver_version()


class TestAbout:
    def test_footer_versions(self, dashboard):
        about = dashboard.about_view(FIRMWARE)
        assert about['driver'] == dashboard.webui.driver_version()
        assert about['firmware'] == FIRMWARE and about['car']
        # The payload passes through whole; the footer derives the short form.
        assert about['firmware'].startswith('ProjectVer=') and ', Proto=' in about['firmware']
        assert dashboard.about_view(None)['firmware'] is None
        assert dashboard.about_view('')['firmware'] is None

    def test_without_a_sampler_the_firmware_is_unknown(self, dashboard, monkeypatch):
        monkeypatch.setattr(dashboard, '_sampler', None)
        assert dashboard.about_view(None) == {
            'driver': dashboard.webui.driver_version(),
            'firmware': None,
            'car': dashboard.car_label(dashboard.socket.gethostname(), ''),
        }

    def test_footer_names_the_car(self, dashboard, monkeypatch):
        assert dashboard.car_label('neoracer-7', 'Bill') == 'neoracer-7 (Bill)'
        assert dashboard.car_label('neoracer-7', '') == 'neoracer-7'
        footer = (SCRIPTS / 'web' / 'footer.js').read_text()
        assert 'class="nr-car"' in footer and 'about.car' in footer
        # The nickname comes from car.yaml when it has one; a blank one is no nickname.
        monkeypatch.setattr(dashboard.socket, 'gethostname', lambda: 'neoracer-7')
        monkeypatch.setattr(dashboard.car_profile, 'car_info', lambda: {'nickname': ' Bill '})
        assert dashboard.about_view(None)['car'] == 'neoracer-7 (Bill)'
        monkeypatch.setattr(dashboard.car_profile, 'car_info', lambda: {'nickname': None})
        assert dashboard.about_view(None)['car'] == 'neoracer-7'


class TestBatteryPage:
    def test_header_pills_and_the_shared_banner(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        for element in ('batt-time', 'batt-power'):
            assert f'id="{element}"' in html
        # The pills start hidden and show only with minutes and power in the estimate.
        assert 'id="batt-time" role="button" tabindex="0" hidden' in html
        assert 'time.hidden = !(e && e.minutes_left !== null);' in html
        assert 'power.hidden = !(e && e.power_w !== null);' in html
        assert 'renderBattery(data.battery);' in html
        # The shared script draws the banner, fed from this page's poll; the
        # page keeps no copy, and the script loads before the page's own.
        assert 'NrBattery.update(e)' in html
        tag = '<script src="ui/battery.js?v='
        assert tag in html and html.index(tag) < html.index("'use strict';")
        for element in ('battery-banner', 'battery-text'):
            assert f'id="{element}"' not in html
        assert 'renderBatteryBanner' not in html and 'CHARGE_NOW_TEXT' not in html

    def test_time_pill_switches_views(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "const PILL_VIEWS = ['percent', 'time', 'clock'];" in html
        assert 'until ${at.toLocaleTimeString' in html
        assert "store.set('nr-battery-view', pillView)" in html

    def test_badge_and_banner_words_follow_the_guard_levels(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "if (e && e.level === 'floor') [kind, word] = ['err', 'Charge now'];" in html
        assert "[kind === 'err' ? 'err' : 'warn', 'Low battery']" in html
        # The banner's two lines live in the shared script, on this page too.
        charge_now = 'Charge now: the battery is nearly empty. The motor stops below 10.8 V.'
        banner = (SCRIPTS / 'web' / 'battery.js').read_text()
        assert "'Low battery. Charge or swap the battery.'" in banner and charge_now in banner
        assert "if (e && e.level === 'floor') text = CHARGE_NOW;" in banner
        assert "banner.classList.toggle('warn', !!(e && e.level === 'warn'));" in banner

    def test_no_turn_off_tile_and_no_cancel(self, dashboard):
        # No power-off from the Jetson, and the guard only warns.
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        for gone in (
            'poweroff',
            'Turn Off',
            'Turn the car off?',
            '/api/shutdown',
            'battery-cancel',
            '/api/battery/cancel',
            'Shutting down',
            'Turning the car off',
        ):
            assert gone not in html, gone
        source = (SCRIPTS / 'dashboard.py').read_text()
        for gone in ('/api/shutdown', '/api/battery/cancel', 'cancel_shutdown', 'page_origin'):
            assert gone not in source, gone

    def test_hover_tips_end_without_a_period(self, dashboard):
        for item in dashboard.APPS + dashboard.FEATURES:
            assert not item['desc'].endswith('.'), item['id']
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "replace(/\\.$/, '')" in html


# The NeoRacer's usual state: the hotspot on the radio, the router link (the
# board's USB-Ethernet bridge) with its static and DHCP addresses, the lidar
# link and the Jetson's RJ45 port with no cable.
NMCLI_DEVICES = """wlP1p1s0:wifi:connected:neoracer-ap
nr_eth0:ethernet:connected:racecar-eth0
usb0:ethernet:connected:lidar
enP8p1s0:ethernet:unavailable:
lo:loopback:connected (externally):lo
p2p-dev-wlP1p1s0:wifi-p2p:disconnected:
"""
# The radio joined to a lab network instead of running the hotspot.
NMCLI_WIFI_CLIENT = """wlP1p1s0:wifi:connected:Duck
nr_eth0:ethernet:connected:racecar-eth0
"""
IP_ADDR = """1: lo    inet 127.0.0.1/8 scope host lo
3: nr_eth0    inet 192.168.10.100/24 brd 192.168.10.255 scope global noprefixroute nr_eth0
3: nr_eth0    inet 192.168.10.57/24 brd 192.168.10.255 scope global dynamic noprefixroute nr_eth0
4: usb0    inet 192.168.8.1/24 brd 192.168.8.255 scope global usb0
5: wlP1p1s0    inet 10.42.0.1/24 brd 10.42.0.255 scope global noprefixroute wlP1p1s0
"""


def _fake_network(devices=NMCLI_DEVICES):
    def run(argv, **kwargs):
        if argv[:2] == ['ip', '-4']:
            out = IP_ADDR
        elif argv[-2:] == ['show', 'neoracer-ap']:
            out = 'ap\nneoracer-1\n'
        elif argv[-2:] == ['show', 'Duck']:
            out = 'infrastructure\nDuck\n'
        else:
            out = devices
        return completed(returncode=0, stdout=out)

    return run


class TestNetwork:
    def test_rows(self, dashboard):
        # The router link shows the first address `ip` lists, the static one.
        assert dashboard.network_view(_fake_network()) == [
            {
                'device': 'wlP1p1s0',
                'kind': 'Access point',
                'state': 'connected',
                'network': 'neoracer-1',
                'address': '10.42.0.1/24',
            },
            {
                'device': 'nr_eth0',
                'kind': 'Ethernet',
                'state': 'connected',
                'network': 'racecar-eth0',
                'address': '192.168.10.100/24',
            },
            {
                'device': 'usb0',
                'kind': 'Ethernet',
                'state': 'connected',
                'network': 'lidar',
                'address': '192.168.8.1/24',
            },
            {
                'device': 'enP8p1s0',
                'kind': 'Ethernet',
                'state': 'unavailable',
                'network': '',
                'address': '',
            },
        ]

    def test_wifi_client_row(self, dashboard):
        rows = dashboard.network_view(_fake_network(NMCLI_WIFI_CLIENT))
        assert rows[0] == {
            'device': 'wlP1p1s0',
            'kind': 'WiFi',
            'state': 'connected',
            'network': 'Duck',
            'address': '10.42.0.1/24',
        }

    def test_no_networkmanager(self, dashboard):
        def run(argv, **kwargs):
            raise OSError('no nmcli')

        assert dashboard.network_view(run) == []

    @pytest.fixture
    def server(self, dashboard, monkeypatch):
        monkeypatch.setattr(
            dashboard,
            '_sampler',
            SimpleNamespace(battery=lambda: (11.05, 1.0), estimate=lambda: (GUARD_VALUES, 0.5)),
        )
        monkeypatch.setattr(dashboard, '_refresh_apps', lambda: None)
        srv = ThreadingHTTPServer(('127.0.0.1', 0), dashboard.DashboardHandler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()

        def request(path):
            conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
            conn.request('GET', path)
            resp = conn.getresponse()
            return resp.status, json.loads(resp.read())

        yield request
        srv.shutdown()
        srv.server_close()

    def test_the_first_status_after_idle_carries_the_rows(self, dashboard, server, monkeypatch):
        # The monitor loop reads the rows on its first pass after a page wakes
        # it; the request that woke it must not answer without them.
        rows = dashboard.network_view(_fake_network())
        monkeypatch.setattr(dashboard, 'network_view', lambda run=None: rows)
        idle = dashboard.webui.IdleGate(dashboard.VIEW_IDLE_SEC)
        monkeypatch.setattr(dashboard, '_view', idle)
        monkeypatch.setitem(dashboard._latest_status, 'network', [])
        status, body = server('/api/status')
        assert status == 200 and body['network'] == rows
        assert not dashboard.note_view()  # the request counted as a view

    def test_the_rows_are_seeded_empty(self, dashboard):
        assert 'network' in dashboard._latest_status

    def test_clock(self, dashboard):
        clock = dashboard.clock_view(1000.0)
        assert clock['epoch'] == 1000.0
        assert clock['utc_offset'] == time.localtime(1000.0).tm_gmtoff
        assert clock['zone'] == time.localtime(1000.0).tm_zone

    def test_page_has_the_clock_and_network_pill(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        for element in ('clock', 'net-pill', 'net-menu', 'net-table'):
            assert f'id="{element}"' in html
        assert "['Sun', 'Mon', 'Tue', 'Wed', 'Thu', 'Fri', 'Sat']" in html
        assert "'PM'} ${carClock.zone}`" in html
        # The pill is a NeoRacer badge with the wifi symbol, first among the bar's pills.
        assert 'class="nr-badge off" id="net-pill" role="button"' in html
        assert "pill.innerHTML = icon('wifi') + esc(networkLabel(rows));" in html
        assert html.index('id="net-pill"') < html.index('id="batt-time"')
        assert 'setClock(data.clock);' in html and 'renderNetwork(data.network);' in html


class TestBatteryPillsFresh:
    def test_lost_contact_hides_the_pills(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        start = html.index('.catch(() => {\n      if (++misses >= MISSES) {')
        end = start + 500
        catch = html[start:end]
        assert "$('batt-time').hidden = true;" in catch
        assert "$('batt-power').hidden = true;" in catch

    def test_tab_brought_back_updates_at_once(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert "document.addEventListener('visibilitychange'" in html


class TestSetupNote:
    def test_every_row_stays_open_whatever_car_yaml_holds(self, dashboard, car_profile_dir):
        # No setup lock: upstream's page keeps the apps outside Core closed until
        # racecar setup car is done. The NeoRacer's page shows how many are open
        # and opens every row (apps-core, apps-tools, apps-autonomy) regardless.
        car_profile_dir.mkdir(parents=True, exist_ok=True)
        for text in ('', 'name: test\n', 'name: test\nsetup: {identity: {done: now, by: user}}\n'):
            (car_profile_dir / 'car.yaml').write_text(text)
            view = dashboard.setup_view()
            assert view['complete'] is False and 'Car record' in view['open']
            run = FakeRun({'neoracer-mapview': 'active'})
            assert dashboard.open_app('terminal', run) == (True, 'Terminal started.')
            ok, message = dashboard.open_app('wallfollow', run)
            assert ok, message
            assert dashboard.open_app('mapview', run) == (True, 'Mapper is running.')
        import yaml

        car_setup = load_script('car_setup')
        setup = {key: {'done': '2026-11-09 12:00', 'by': 'user'} for key in car_setup.STEP_KEYS}
        (car_profile_dir / 'car.yaml').write_text(yaml.safe_dump({'name': 'test', 'setup': setup}))
        assert dashboard.setup_view() == {'complete': True, 'open': []}
        assert not hasattr(dashboard, 'SETUP_NEEDED')
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'id="setup-note"' in html and 'renderSetup(data.setup)' in html
        assert 'Finish setup with racecar setup car.' in html
        for gone in ('locked', 'unlock', "a.group !== 'core'", 'SETUP_NEEDED'):
            assert gone not in html, gone

    def test_a_broken_car_yaml_shows_no_note_and_opens_every_row(self, dashboard, car_profile_dir):
        # A hand edit that does not parse, or a setup: that is not a mapping,
        # must not stop /api/status, which also carries the apps.
        car_profile_dir.mkdir(parents=True, exist_ok=True)
        for text in ('name: [test\n', 'name: test\nsetup: [identity]\n'):
            (car_profile_dir / 'car.yaml').write_text(text)
            assert dashboard.setup_view() is None
            ok, message = dashboard.open_app('wallfollow', FakeRun({}))
            assert ok, message
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        assert 'const setup = view || { complete: true, open: [] };' in html


GONE_8080 = (
    '>Loading<', 'Stopping lab dashboards...', 'Opening...', 'No watchdog events yet',
    'Lost contact with the car', 'Open it again from the apps page', 'Run: racecar', "'Wi-Fi'",
    'pause for about', 'will have no', 'is open. Close it', "'unknown'", 'Low battery: Charge',
    '>Refresh<', 'Could not open', 'Unknown app',
)  # fmt: skip


@pytest.mark.parametrize(
    'name',
    ['dashboard.html', 'dashboard_launch.html', 'web/battery.js', 'web/lost.js', 'web/footer.js',
     'web/api.js'],
)  # fmt: skip
def test_removed_wordings_stay_out(name):
    text = (SCRIPTS / name).read_text()
    for gone in GONE_8080:
        assert gone not in text, (name, gone)


class TestDriver:
    def test_pill_in_the_header(self, dashboard):
        html = dashboard.webui.read_page(dashboard._HTML_PATH)
        where = [html.index(f'id="{name}"') for name in ('driver', 'net-pill', 'batt-time')]
        assert where == sorted(where)
        assert 'ui/driving.js?v=' in html

    def test_the_sampler_watches_for_a_program(self, dashboard):
        # 8080 holds the lease for a program whose library takes none, while
        # the library's drive_pub node publishes /drive.
        from types import SimpleNamespace

        s = dashboard._RateSampler.__new__(dashboard._RateSampler)
        s._program = SimpleNamespace(ticks=[])
        s._program.tick = s._program.ticks.append
        s.get_publishers_info_by_topic = lambda topic: [SimpleNamespace(node_name='drive_pub')]
        s._find_program()
        s._watch_program()
        s.get_publishers_info_by_topic = lambda topic: [SimpleNamespace(node_name='other')]
        s._find_program()
        s._watch_program()
        assert s._program.ticks == [True, False]
        assert dashboard.PROGRAM_TICK_SEC == dashboard.drive_lease.REFRESH_SEC


def test_camera_routes(dashboard, monkeypatch):
    class Feed:
        def __init__(self):
            self.touched, self.frame = [], b'jpeg'

        def touch_camera(self, name):
            self.touched.append(name)

        def jpeg(self, name):
            return self.frame

        def panel_jpeg(self):
            return self.frame

    feed = Feed()
    monkeypatch.setattr(dashboard, '_overview', feed)
    srv = ThreadingHTTPServer(('127.0.0.1', 0), dashboard.DashboardHandler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    def get(path, headers=None):
        conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
        conn.request('GET', path, headers=headers or {})
        res = conn.getresponse()
        out = res.status, res.read(), res.getheader('Access-Control-Allow-Origin')
        conn.close()
        return out

    try:
        assert get('/api/camera.jpg?t=1') == (200, b'jpeg', None) and feed.touched == ['color']
        assert get('/api/overview/color.jpg')[:2] == (200, b'jpeg')
        assert feed.touched == ['color', 'color']
        # No CORS header: the panel loads the frame with an img element, as upstream's does.
        assert get('/api/camera.jpg', {'Origin': 'http://127.0.0.1:8088'})[2] is None
        feed.frame = None
        assert get('/api/camera.jpg')[0] == 404
    finally:
        srv.shutdown()
        srv.server_close()
