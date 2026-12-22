"""
scripts/profile_app.py: the Car Profile app on port 8092.

Ported from upstream's test_profile_app.py at v0.9.3 (the .20, .21 and .32
cases) with the NeoRacer's parts: no model node list, and no Raspberry Pi,
RealSense or Teensy cases; the drive board, the camera and the Jetson have
their own. The Setup page cases use the NeoRacer's steps and fields; the
Calibration page routes have their own cases. The Checks page cases come
with that page.
"""

import http.client
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import threading

from conftest import load_script
from neoracer_ros2_driver import apps, units
import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
SCRIPTS = ROOT / 'scripts'
# Topics a NeoRacer node publishes (docs/architecture.md, the topic contract).
NEORACER_TOPICS = {
    '/scan', '/camera/color', '/imu/fused', '/encoder/speed', '/battery/voltage',
    '/battery/state', '/motor', '/mux_out', '/odom', '/dotmatrix/text', '/edgetpu/inference',
    '/joy',
}  # fmt: skip
UPSTREAM_ONLY = (
    'RealSense', 'LSM9DS1', 'Raspberry', 'Teensy', 'NEO-PIT', 'Coral', 'RPLIDAR', 'LED strip',
    '/pit/', '/camera/depth', '/imu/realsense', '/imu/lsm9ds1', '/battery/current', '/mag',
)  # fmt: skip
FIRMWARE = 'ProjectVer=V1.2-20260714-gab06ac4, Proto=1.1'


@pytest.fixture
def pa():
    return load_script('profile_app')


class FakeLive:
    def __init__(self):
        self.watched = []
        self.types = {'/scan': 'sensor_msgs/msg/LaserScan'}

    def watch(self, topics):
        self.watched.append(list(topics))
        return dict.fromkeys(topics, 7.0)

    def watch_firmware(self):
        return {'Firmware build': 'V1.2-20260714-gab06ac4', 'Protocol': '1.1'}


@pytest.fixture
def server(pa, car_profile_dir, monkeypatch):
    car_profile_dir.mkdir(parents=True, exist_ok=True)
    (car_profile_dir / 'car.yaml').write_text(
        yaml.safe_dump({'name': 'bill', 'nickname': 'Bill', 'record': {'battery': '3S LiPo'}})
    )
    monkeypatch.setattr(
        pa, 'fetch_about', lambda port_=None: {'driver': '0.9.3', 'firmware': FIRMWARE}
    )
    monkeypatch.setattr(
        pa, 'access_point', lambda run=None: {'ssid': 'neoracer-7', 'ip': '10.42.0.1'}
    )
    pa.Handler.live = FakeLive()
    srv = ThreadingHTTPServer(('127.0.0.1', 0), pa.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield srv
    srv.shutdown()
    srv.server_close()


def request(srv, path, headers=None):
    conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
    conn.request('GET', path, headers=headers or {})
    res = conn.getresponse()
    data = res.read()
    conn.close()
    return res, data


def post(srv, path, body, origin=True):
    conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
    headers = {'Content-Type': 'application/json'}
    if origin:
        headers['Origin'] = f'http://127.0.0.1:{srv.server_address[1]}'
        headers['Host'] = f'127.0.0.1:{srv.server_address[1]}'
    conn.request('POST', path, body=json.dumps(body), headers=headers)
    res = conn.getresponse()
    data = res.read()
    conn.close()
    return res, data


class TestParts:
    def test_every_clickable_id_is_one_thing(self, pa):
        # No model names the nodes yet, so the ids are the parts, the wheel
        # aliases, the structures and the extras, each one id.
        ids = [*pa.PARTS, *pa.ALIASES, *pa.STRUCTURES, *(p['id'] for p in pa.NOT_IN_MODEL)]
        assert len(ids) == len(set(ids))
        assert set(pa.ALIASES.values()) <= set(pa.PARTS)

    def test_parts_are_the_neoracer_hardware(self, pa):
        topics = {t for p in pa.PARTS.values() for t in p.topics}
        topics |= {t for p in pa.NOT_IN_MODEL for t in p['topics']}
        assert topics <= NEORACER_TOPICS
        assert {'/scan', '/camera/color', '/imu/fused', '/controller/firmware'} - topics == {
            '/controller/firmware'
        }
        text = ' '.join(f'{p.label} {p.what} {" ".join(p.topics)}' for p in pa.PARTS.values())
        text += ' '.join(f'{p["label"]} {p["what"]}' for p in pa.NOT_IN_MODEL)
        for word in UPSTREAM_ONLY:
            assert word not in text, word
        assert {'drive_board', 'camera', 'jetson', 'imu', 'lidar'} <= set(pa.PARTS)
        assert pa.FIRMWARE_TOPIC == '/controller/firmware' and pa.POWER_PARTS == ('battery',)

    def test_model_is_any_glb_under_the_data_root(self, pa, tmp_path, monkeypatch):
        from neoracer_ros2_driver import data_root

        monkeypatch.setattr(data_root, 'data_dir', lambda sub=None: tmp_path / (sub or ''))
        folder = tmp_path / 'models' / 'car'
        folder.mkdir(parents=True)
        assert pa.model_path() is None and pa.model_file() is None
        (folder / 'neoracer.glb').write_bytes(b'glTF' + b'\0' * 16)
        assert pa.model_path() == folder / 'neoracer.glb'
        assert pa.model_file().size == 20

    def test_calibration_keys_exist(self, pa):
        import sys

        sys.path.insert(0, str(ROOT / 'scripts' / 'calibration'))
        import calibrate

        keys = {k for p in pa.PARTS.values() for k in p.calibration}
        assert keys <= set(calibrate.STEP_KEYS)
        assert {'lidar', 'odom', 'steering'} <= keys

    def test_record_keys_and_frame_prefixes_exist(self, pa):
        cs = load_script('car_setup')
        record = {key for key, _, _ in cs.RECORD_FIELDS}
        assert {k for p in pa.PARTS.values() for k in p.record} <= record
        frames = (ROOT / 'config' / 'frames.yaml').read_text()
        for p in pa.PARTS.values():
            if p.frames:
                assert f'\n{p.frames}x_mm:' in frames, p.frames

    def test_part_view_filters_frames_and_record(self, pa):
        car = {'frames': {'laser_x_mm': 1.0, 'imu_x_mm': 2.0}, 'calibration': [], 'record': {}}
        view = pa.part_view('lidar', car, {'/scan': 7.2})
        assert view['frames'] == {'laser_x_mm': 1.0}
        assert view['topics'] == [{'topic': '/scan', 'hz': 7.2}]
        assert pa.part_view('wheel_fl', car, {})['id'] == 'wheels'
        assert pa.part_view('top_structure', car, {})['label'] == 'Top deck'
        assert pa.part_view('detection', car, {})['topics'][0]['topic'] == '/edgetpu/inference'
        with pytest.raises(KeyError):
            pa.part_view('nothing', car, {})

    def test_parse_firmware(self, pa):
        # The board's payload: comma-separated key=value fields, labelled for the page.
        assert pa.parse_firmware(FIRMWARE) == {
            'Firmware build': 'V1.2-20260714-gab06ac4',
            'Protocol': '1.1',
        }
        assert pa.parse_firmware('Extra=x, =y, bare') == {'Extra': 'x'}
        # Spaces around the equals sign are dropped, as the controller reads the reply.
        assert pa.parse_firmware('ProjectVer = V1.2 ,Proto= 1.1') == {
            'Firmware build': 'V1.2',
            'Protocol': '1.1',
        }
        assert pa.parse_firmware('') == {}

    def test_access_point_reads_ssid_and_address(self, pa):
        calls = []

        def run(argv):
            calls.append(argv)
            return '802-11-wireless.ssid:neoracer-3\nIP4.ADDRESS[1]:10.42.0.1/24\n'

        assert pa.access_point(run) == {'ssid': 'neoracer-3', 'ip': '10.42.0.1'}
        assert calls[0][-1] == 'neoracer-ap' == load_script('car_setup').AP_CONNECTION


class TestRates:
    def test_window(self, pa):
        now = [0.0]
        rates = pa.Rates(lambda: now[0])
        for i in range(20):
            now[0] = i * 0.1
            rates.add('/scan')
        assert rates.hz('/scan') == pytest.approx(10.0, abs=0.6)
        now[0] = 10.0
        assert rates.hz('/scan') is None


class FakeNode:
    def __init__(self):
        self.subs = {}
        self.topics = {'/scan': ['sensor_msgs/msg/LaserScan']}

    def get_topic_names_and_types(self):
        return list(self.topics.items())

    def create_subscription(self, kind, topic, callback, qos, raw=False):
        self.subs[topic] = (kind, callback, raw)
        return topic

    def destroy_subscription(self, sub):
        del self.subs[sub]


class TestLive:
    @pytest.fixture
    def live(self, pa):
        live = pa.Live.__new__(pa.Live)
        live.node = FakeNode()
        live.rates = pa.Rates()
        live._lock = threading.Lock()
        live._subs, live._diag, live._diag_rates, live._fw_sub = {}, None, {}, None
        live.types, live.firmware = {}, {}
        live.gate = pa.webui.IdleGate(pa.IDLE_SEC, lambda: None, live._close)
        return live

    def test_board_topics_come_from_the_link_report(self, pa, live):
        # The 200 Hz board topics are not subscribed to; /diagnostics carries their rate.
        rates = live.watch(['/odom', '/encoder/speed', '/scan', '/nothing'])
        assert set(live.node.subs) == {'/diagnostics', '/scan'}
        assert live.node.subs['/scan'][2] is True  # raw: counted, never deserialized
        assert rates == {'/odom': None, '/encoder/speed': None, '/scan': None, '/nothing': None}
        live._diag_rates['/odom'] = 200.0
        assert live.watch(['/odom'])['/odom'] == 200.0
        assert '/scan' not in live.node.subs

    def test_firmware_is_the_latched_controller_topic(self, pa, live):
        assert live.watch_firmware() == {}
        kind, callback, _ = live.node.subs[pa.FIRMWARE_TOPIC]
        callback(kind(data=FIRMWARE))
        assert live.watch_firmware()['Protocol'] == '1.1'
        with live._lock:
            live._close()
        assert live.node.subs == {} and live.firmware == {}


class TestHandbookRoutes:
    def test_links_point_at_routes(self, pa):
        assert pa.handbook_link('installation.md#identity') == 'handbook/installation#identity'
        assert pa.handbook_link('#identity', 'installation') == 'handbook/installation#identity'
        assert pa.handbook_link('https://github.com/x') == 'https://github.com/x'

    def test_view_has_pages_and_html(self, pa):
        view = pa.handbook_view('installation')
        assert view['title'] == 'Installation'
        assert 'id="identity"' in view['html']
        assert pa.handbook_view('missing') is None
        # The NeoRacer driver has no troubleshooting document to link.
        assert pa.handbook_view('troubleshooting') is None

    def test_menu_leaves_out_hidden_pages(self, pa):
        names = [p['name'] for p in pa.handbook_menu()]
        assert names[0] == 'index' and 'installation' in names
        assert 'troubleshooting' not in names


def test_power_view(pa):
    # The board reads the pack voltage only, so no current or power row.
    battery = {'volts': 12.1, 'pct': 90, 'state': 'ok', 'estimate': {'minutes_left': 60}}
    assert pa.power_view(battery) == {
        'Voltage (V)': 12.1, 'Charge (%)': 90, 'Time left (min)': 60,
    }  # fmt: skip
    assert pa.power_view({'volts': 12.1, 'pct': 90, 'state': 'ok', 'estimate': None}) == {
        'Voltage (V)': 12.1,
        'Charge (%)': 90,
    }
    assert pa.power_view({'volts': 12.1, 'state': 'stale'}) == {}
    assert pa.power_view(None) == {}


def test_system_view_reads_the_jetson(pa, monkeypatch):
    si = pa.sysinfo
    monkeypatch.setattr(si, 'read_arm_clock', lambda: (1510, 1510))
    monkeypatch.setattr(si, 'read_soc_temp', lambda: 48.5)
    monkeypatch.setattr(
        si, 'read_gpu', lambda: {'load_pct': 3.0, 'cur_mhz': 306.0, 'max_mhz': 624.0}
    )
    monkeypatch.setattr(si, 'read_fan', lambda: {'pwm': 77, 'percent': 30, 'rpm': 2100})
    monkeypatch.setattr(
        si, 'read_power_rails', lambda: {'VDD_IN': {'mv': 5000, 'ma': 1500, 'mw': 7500}}
    )
    monkeypatch.setattr(si, 'read_power_mode', lambda: ('15W', 0))
    monkeypatch.setattr(pa, '_power_mode', {})
    monkeypatch.setattr(
        si, 'read_memory', lambda: {'total': 7620, 'available': 5000, 'used': 2620}
    )
    view = pa.system_view()
    assert view['soc_temp_c'] == 48.5 and view['arm_mhz'] == 1510
    assert view['gpu']['cur_mhz'] == 306.0 and view['fan']['rpm'] == 2100
    assert view['power']['mw'] == 7500 and view['power_mode'] == '15W'
    assert view['memory']['used'] == 2620


def test_power_mode_is_read_once_per_window(pa, monkeypatch):
    # nvpmodel -q starts a process; a page polling the Jetson once a second
    # runs it once per POWER_MODE_SEC.
    calls = []

    def read_power_mode():
        calls.append(1)
        return ('15W', 0)

    monkeypatch.setattr(pa.sysinfo, 'read_power_mode', read_power_mode)
    monkeypatch.setattr(pa, '_power_mode', {})
    now = [100.0]
    assert pa.power_mode(lambda: now[0]) == '15W'
    now[0] += pa.POWER_MODE_SEC - 1
    assert pa.power_mode(lambda: now[0]) == '15W' and len(calls) == 1
    now[0] += 1
    assert pa.power_mode(lambda: now[0]) == '15W' and len(calls) == 2


class TestHttp:
    def test_home_page(self, server):
        res, data = request(server, '/')
        assert res.status == 200 and b'importmap' in data and b'profile_nav.js' in data

    def test_car(self, server):
        car = json.loads(request(server, '/api/car')[1])
        assert car['name'] == 'bill' and car['nickname'] == 'Bill'
        assert car['ap']['ssid'] == 'neoracer-7'
        assert {r['key'] for r in car['calibration']} >= {'lidar', 'odom', 'steering'}
        assert car['about']['firmware'] == FIRMWARE and car['model'] is False
        assert 'id' not in car  # no car number on the NeoRacer

    def test_part_watches_its_topics(self, pa, server):
        part = json.loads(request(server, '/api/part?id=lidar')[1])
        assert part['topics'] == [
            {'topic': '/scan', 'hz': 7.0, 'type': 'sensor_msgs/msg/LaserScan'}
        ]
        assert pa.Handler.live.watched[-1] == ['/scan']
        board = json.loads(request(server, '/api/part?id=drive_board')[1])
        assert board['firmware']['Firmware build'] == 'V1.2-20260714-gab06ac4'
        assert request(server, '/api/part?id=nope')[0].status == 404

    def test_battery_part(self, pa, server, monkeypatch):
        battery = {'battery': {'volts': 11.8, 'pct': 70, 'state': 'ok', 'estimate': None}}
        monkeypatch.setattr(pa, 'fetch_home', lambda path, port_=None: battery)
        part = json.loads(request(server, '/api/part?id=battery')[1])
        assert part['power'] == {'Voltage (V)': 11.8, 'Charge (%)': 70}
        assert part['record'] == {'battery': '3S LiPo'}

    def test_jetson_part(self, pa, server, monkeypatch):
        monkeypatch.setattr(pa, 'system_view', lambda: {'soc_temp_c': 50.0})
        part = json.loads(request(server, '/api/part?id=jetson')[1])
        assert part['system'] == {'soc_temp_c': 50.0} and part['topics'] == []

    def test_parts_route(self, pa, server):
        parts = json.loads(request(server, '/api/parts')[1])
        assert parts['parts']['drive_board'] == 'Drive board'
        assert parts['aliases']['wheel_fl'] == 'wheels'
        assert [p['id'] for p in parts['extra']] == [p['id'] for p in pa.NOT_IN_MODEL]

    def test_handbook_menu_route(self, server):
        pages = json.loads(request(server, '/api/handbook')[1])['pages']
        assert [p['name'] for p in pages][:2] == ['index', 'installation']

    def test_handbook_pages(self, server):
        res, data = request(server, '/handbook/installation')
        assert res.status == 200 and b'api/handbook/' in data
        page = json.loads(request(server, '/api/handbook/health')[1])
        assert page['title'] == 'Health checks'
        assert request(server, '/handbook/nope')[0].status == 404
        res, _ = request(server, '/handbook')
        assert res.status == 302 and res.getheader('Location') == '/handbook/index'

    def test_model_with_etag(self, pa, server, monkeypatch, tmp_path):
        assert request(server, '/model')[0].status == 404
        glb = tmp_path / 'neoracer.glb'
        glb.write_bytes(b'glTF' + b'\0' * 16)
        monkeypatch.setattr(pa, 'model_path', lambda: glb)
        res, data = request(server, '/model')
        assert res.status == 200 and data.startswith(b'glTF')
        tag = res.getheader('ETag')
        res, data = request(server, '/model', {'If-None-Match': tag})
        assert res.status == 304 and data == b''

    def test_vendored_viewer_served(self, server):
        files = (
            'three.module.min.js',
            'loaders/GLTFLoader.js',
            'controls/OrbitControls.js',
            'utils/BufferGeometryUtils.js',
            'environments/RoomEnvironment.js',
        )
        for path in files:
            res, _ = request(server, f'/ui/vendor/three/{path}')
            assert res.status == 200, path

    def test_post_needs_the_page_origin(self, server):
        # Stricter than the other apps: a POST with no Origin header gets 403 too.
        res, data = post(server, '/api/anything', {}, origin=False)
        assert res.status == 403 and json.loads(data)['ok'] is False
        conn = http.client.HTTPConnection('127.0.0.1', server.server_address[1], timeout=5)
        conn.request(
            'POST',
            '/api/anything',
            body='{}',
            headers={'Content-Type': 'application/json', 'Origin': 'http://example.com'},
        )
        assert conn.getresponse().status == 403
        conn.close()
        assert post(server, '/api/anything', {})[0].status == 404


def test_registered_as_a_core_app():
    entry = apps.app('profile')
    assert entry['desc'] == 'View details about the car' and entry['name'] == 'Car Profile'
    assert (
        entry['port'] == 8092 and entry['group'] == 'core' and entry['unit'] == 'neoracer-profile'
    )
    assert apps.routes()['profile'] == ['profile', 8092, False]
    assert 'neoracer-profile' in units.CORE
    services = (SCRIPTS / 'setup_services.sh').read_text()
    boot = services.split('\nSERVICES=(', 1)[1].split(')', 1)[0].split()
    assert 'neoracer-profile.service' in boot
    sudoers = (SCRIPTS / 'sudoers.d-neoracer').read_text()
    for verb in ('start', 'stop', 'restart'):
        assert f'/usr/bin/systemctl {verb} neoracer-profile.service' in sudoers, verb


def test_unit_runs_the_app_through_ros_exec():
    text = (SCRIPTS / 'neoracer-profile.service').read_text()
    assert 'Description=Neoracer Car Profile app (port 8092)' in text
    assert (
        'ros_exec.sh python3 /home/racecar/ros2_ws/src/neoracer_ros2_driver/scripts/profile_app.py'
        in text
    )
    assert 'Wants=neoracer-data.service' in text and 'After=neoracer-data.service' in text
    assert 'EnvironmentFile=-/run/racecar/environment' in text
    assert 'ROS_AUTOMATIC_DISCOVERY_RANGE' not in text
    assert 'jazzy' not in text and 'racecar-profile' not in text
    assert 'WantedBy=multi-user.target' in text


@pytest.mark.parametrize(
    'name, title',
    [
        ('profile.html', 'Car Profile'),
        ('profile_handbook.html', 'Handbook'),
        ('profile_setup.html', 'Setup'),
        ('profile_calibration.html', 'Calibration'),
    ],
)
def test_pages_run_on_the_neoracer_kit(name, title):
    text = (SCRIPTS / name).read_text()
    assert f'<title>{title} · NeoRacer</title>' in text
    for link in (
        'ui/neoracer.css?v={{asset}}',
        'ui/theme.js?v={{asset}}',
        'ui/ui.js?v={{asset}}',
        'ui/profile_nav.js?v={{asset}}',
    ):
        assert f'"{link}"' in text, link
    assert '<script src="ui/battery.js?v={{asset}}" defer></script>' in text
    assert 'class="for-dark" src="ui/brand/neoracer-logo-reversed.svg"' in text
    assert 'data-theme-pick="dark"' in text and 'data-theme-pick="light"' in text
    assert 'NrProfileNav.mount(' in text
    # Upstream's override and stall banners are not on the NeoRacer's pages.
    lower = text.lower()
    for gone in (
        'stall.js',
        'override.js',
        'rcn-',
        '--rcn-',
        'racecar neo',
        '"/ui/',
        'brand/mark.png',
        'teensy',
        'gamepad',
        ' pi.',
    ):
        assert gone not in lower, gone


def test_nav_script_carries_the_tree_names():
    text = (SCRIPTS / 'web' / 'profile_nav.js').read_text()
    assert 'window.NrProfileNav = ' in text and 'Rcn' not in text and 'rcn-' not in text
    assert "href: 'handbook/index'" in text and 'localStorage.getItem(KEY)' in text
    # The Setup and Calibration pages have their addresses; Checks is not here yet.
    assert "href: 'setup'" in text and "href: 'calibration'" in text
    assert "{ id: 'checks', label: 'Checks', icon: 'pulse' }" in text


GONE_PROFILE = (
    'Loading the car model...', 'Tap a part on the car', 'Is teleop running?', "'no data'",
    'Reading the car...', 'Waiting for the car...',
)  # fmt: skip


def test_removed_wordings_stay_out():
    text = (SCRIPTS / 'profile.html').read_text()
    for gone in GONE_PROFILE:
        assert gone not in text, gone


class FakeJob:
    def __init__(self):
        self.started, self.sent, self.busy = [], [], False

    def start(self, argv, label, extra=None):
        if self.busy:
            return False
        self.started.append((argv, label, extra))
        return True

    @property
    def running(self):
        return self.busy

    def send(self, text):
        self.sent.append(text)
        return True

    def stop(self):
        self.busy = False

    def state(self, since=0):
        return {
            'label': '',
            'running': False,
            'code': None,
            'next': 0,
            'lines': [],
            'prompt': None,
        }


class TestSetup:
    def test_argv_checks_step_and_fields(self, pa, car_profile_dir):
        argv = pa.setup_argv('identity', {'name': 'bill', 'nickname': 'Bill'})
        assert argv[-5:] == ['identity', '--set', 'name=bill', '--set', 'nickname=Bill']
        with pytest.raises(ValueError):
            pa.setup_argv('calibration', {})
        with pytest.raises(ValueError):
            pa.setup_argv('identity', {'shell': 'x'})
        with pytest.raises(ValueError):
            pa.setup_argv('record', {'motor': 'a\nb'})

    def test_view_groups(self, pa, car_profile_dir, monkeypatch):
        cs = pa.load_car_setup()
        monkeypatch.setattr(cs, 'evaluate', lambda car, step: (False, '', 'open'))
        view = pa.setup_view()
        assert [g['title'] for g in view['groups']] == [t for t, _ in cs.STEP_GROUPS]
        first = view['groups'][0]['steps'][0]
        assert first['key'] == 'identity' and first['time'] and first['fields']
        record = next(s for g in view['groups'] for s in g['steps'] if s['key'] == 'record')
        assert [f['label'] for f in record['fields']][:2] == ['Drive board', 'Motor (optional)']

    def test_field_label_drops_the_prompt_notes(self, pa):
        # The command line says "(label)" so the operator reads the part's
        # label off the part; the page's field has room for the value alone.
        assert pa.field_label('Drive board (label)') == 'Drive board'
        assert pa.field_label('Motor (label, optional)') == 'Motor (optional)'
        assert pa.field_label('Nickname (optional)') == 'Nickname (optional)'
        assert pa.field_label('IMU above the floor (mm)') == 'IMU above the floor (mm)'

    def test_routes(self, pa, server, monkeypatch):
        job = FakeJob()
        monkeypatch.setattr(pa.Handler, 'job', job)
        assert request(server, '/setup')[0].status == 200
        res, data = post(server, '/api/setup/run', {'step': 'hardware', 'values': {}})
        assert res.status == 200 and job.started[-1][1] == 'hardware'
        job.busy = True
        assert post(server, '/api/setup/run', {'step': 'hardware'})[0].status == 409
        assert post(server, '/api/setup/input', {'text': 'y'})[0].status == 200
        assert job.sent == ['y']
        assert post(server, '/api/setup/run', {'step': 'nope'})[0].status == 400
        assert post(server, '/api/setup/stop', {}, origin=False)[0].status == 403

    def test_api_setup_carries_the_tiles_and_the_job(self, pa, server, monkeypatch):
        cs = pa.load_car_setup()
        monkeypatch.setattr(cs, 'evaluate', lambda car, step: (step.key == 'reboot', '', ''))
        monkeypatch.setattr(pa.Handler, 'job', FakeJob())
        res, data = request(server, '/api/setup')
        view = json.loads(data)
        assert res.status == 200 and set(view) == {'groups', 'complete', 'job'}
        steps = {s['key']: s for g in view['groups'] for s in g['steps']}
        assert steps['reboot']['done'] and not steps['extras']['done']
        assert view['complete'] is False and view['job']['running'] is False
        assert json.loads(request(server, '/api/setup/job?since=0')[1])['lines'] == []

    def test_mark_done(self, pa, server, car_profile_dir):
        assert post(server, '/api/setup/done', {'step': 'measurements'})[0].status == 200
        setup = yaml.safe_load((car_profile_dir / 'car.yaml').read_text())['setup']
        assert setup['measurements']['by'] == 'user'


class TestCalibrationPage:
    def test_routes(self, pa, server, monkeypatch, tmp_path):
        # calibrate.py imports the ROS client; off the car the stand-ins provide it.
        pytest.importorskip('rclpy')
        job = FakeJob()
        monkeypatch.setattr(pa.Handler, 'job', job)
        progress = tmp_path / 'progress.jsonl'
        monkeypatch.setattr(pa, 'progress_path', lambda: progress)
        assert request(server, '/calibration')[0].status == 200
        res, data = request(server, '/api/calibration')
        view = json.loads(data)
        assert res.status == 200 and set(view) == {'steps', 'job'}
        assert [s['key'] for s in view['steps']] == ['lidar', 'odom', 'steering', 'dynamics']
        assert [s['check'] for s in view['steps']] == [True, True, True, False]
        assert all(s['state'] == 'open' for s in view['steps'])
        res, _ = post(server, '/api/calibration/run', {'step': 'lidar', 'mode': 'calibrate'})
        assert res.status == 200
        argv, label, extra = job.started[-1]
        assert argv[-3:] == [str(pa.CALIBRATE), 'lidar', '--verify'] and label == 'calibrate:lidar'
        assert extra == {'RACECAR_CAL_PROGRESS': str(progress)} and progress.read_text() == ''
        progress.write_text('{"kind": "stage", "index": 0, "total": 3}\n')
        got = json.loads(request(server, '/api/calibration/progress?since=0')[1])
        assert got == {'events': [{'kind': 'stage', 'index': 0, 'total': 3}], 'next': 1}
        res, _ = post(server, '/api/calibration/run', {'step': 'steering', 'mode': 'check'})
        assert res.status == 200 and job.started[-1][0][-2:] == ['check', 'steering']
        job.busy = True
        assert post(server, '/api/calibration/run', {'step': 'lidar'})[0].status == 409
        res, body = post(server, '/api/calibration/run', {'step': 'dynamics', 'mode': 'check'})
        assert res.status == 400 and json.loads(body)['message'] == 'dynamics has no check'
