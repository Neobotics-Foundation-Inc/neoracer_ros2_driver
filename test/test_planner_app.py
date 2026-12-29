"""scripts/planner_app.py: the Planner server and its page."""

import gzip
import http.client
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import threading
from types import SimpleNamespace

from conftest import load_script
from neoracer_ros2_driver import missions
import pytest

SCRIPTS = Path(__file__).resolve().parent.parent / 'scripts'
SWITCH = (
    "Flip the handset's mode switch DOWN (autonomy) to let the car drive. "
    'Flip it UP (manual) to stop it.'
)


@pytest.fixture(scope='module')
def pa():
    names = ('sysinfo', 'features', 'map_control', 'webui', 'labkit', 'mapview', 'neoracer_log')
    for name in (*names, 'mission_recorder'):
        load_script(name)
    return load_script('planner_app')


def wp(x, y, heading=None, radius=0.25, speed=None, dwell=0):
    return {'x': x, 'y': y, 'heading_deg': heading, 'radius_m': radius,
            'speed_mps': speed, 'dwell_sec': dwell}  # fmt: skip


def mission(*points, loops=1):
    return missions.parse({'loops': loops, 'waypoints': list(points)})


class FakeNavigator:
    def __init__(self):
        self.touched = 0
        self.started = []
        self.labels = []
        self.controls = []
        self.edits = []
        self.costmap = []
        self.ready = True
        self.rec_summary = {'id': 2, 'text': 'bag'}
        self.map_name = 'hall'

    def touch(self):
        self.touched += 1

    def snapshot(self, trail_from, trail_id):
        return {'status': {'mode': 'localization'}, 'mission': {'state': 'idle'}}

    def start(self, m, label=''):
        if not self.ready:
            return False, 'Load a map first.'
        self.labels.append(label)
        self.started.append(m)
        return True, ''

    def control(self, verb):
        self.controls.append(verb)
        return True, ''

    def edit(self, m):
        self.edits.append(m)
        return (True, '') if self.ready else (False, 'Load a map first.')

    def preview(self, m):
        legs = [[[0.0, 0.0], [w['x'], w['y']]] if w['x'] < 5 else None for w in m['waypoints']]
        return True, legs

    def set_costmap(self, on):
        self.costmap.append(on)

    def costmap_payload(self):
        if not self.costmap or not self.costmap[-1]:
            return None
        info = {'width': 2, 'height': 1, 'resolution': 0.05, 'origin': [0, 0], 'version': 3}
        return info, gzip.compress(bytes([0, 99]))


class Job:
    def __init__(self):
        self.argv = []

    def start(self, argv):
        self.argv.append(argv)
        return True

    def state(self):
        return {'running': False}


@pytest.fixture
def server(pa, tmp_path, monkeypatch):
    monkeypatch.setenv('RACECAR_MAP_ROOT', str(tmp_path))
    pa.Handler.viewer = FakeNavigator()
    pa.Handler.job = Job()
    pa.Handler.checks = Job()
    srv = ThreadingHTTPServer(('127.0.0.1', 0), pa.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield srv
    srv.shutdown()
    srv.server_close()


def request(srv, method, path, body=None, headers=None):
    conn = http.client.HTTPConnection('127.0.0.1', srv.server_address[1], timeout=5)
    data = None if body is None else json.dumps(body)
    conn.request(method, path, body=data, headers=headers or {})
    res = conn.getresponse()
    raw = res.read()
    conn.close()
    is_json = (res.getheader('Content-Type') or '').startswith('application/json')
    return res, json.loads(raw) if raw and is_json else raw


RAW = {'loops': 2, 'waypoints': [wp(1, 2, heading=90), wp(3, 4)]}


class TestHttp:
    def test_page(self, server):
        res, data = request(server, 'GET', '/')
        assert res.status == 200 and b'<title>Planner &middot; NeoRacer</title>' in data

    def test_run(self, pa, server):
        res, data = request(server, 'POST', '/api/run', {'mission': RAW})
        assert res.status == 200 and data['ok']
        assert pa.Handler.viewer.started == [missions.parse(RAW)]
        request(server, 'POST', '/api/run', {'mission': RAW, 'name': 'loop5'})
        request(server, 'POST', '/api/run', {'mission': RAW, 'name': '../x'})
        assert pa.Handler.viewer.labels == ['', 'loop5', '']
        bad = {'loops': 1, 'waypoints': [wp(1, 2, speed=2.0)]}
        res, data = request(server, 'POST', '/api/run', {'mission': bad})
        assert res.status == 400 and data['message'] == 'Reload the page.'
        pa.Handler.viewer.ready = False
        res, data = request(server, 'POST', '/api/run', {'mission': RAW})
        assert res.status == 409 and data['message'] == 'Load a map first.'

    def test_controls_and_edit(self, pa, server):
        for verb in ('pause', 'resume', 'skip', 'stop'):
            assert request(server, 'POST', '/api/control', {'verb': verb})[0].status == 200
        assert request(server, 'POST', '/api/control', {'verb': 'rm'})[0].status == 400
        assert request(server, 'POST', '/api/stop', {})[0].status == 200
        assert pa.Handler.viewer.controls == ['pause', 'resume', 'skip', 'stop', 'stop']
        assert request(server, 'POST', '/api/edit', {'mission': RAW})[0].status == 200
        assert len(pa.Handler.viewer.edits) == 1
        pa.Handler.viewer.ready = False
        res, data = request(server, 'POST', '/api/edit', {'mission': RAW})
        assert res.status == 409 and data['message'] == 'Load a map first.'

    def test_preview(self, server):
        two = {'loops': 1, 'waypoints': [wp(1, 2), wp(9, 0)]}
        res, data = request(server, 'POST', '/api/preview', {'mission': two})
        assert res.status == 200 and data['legs'][0] == [[0.0, 0.0], [1.0, 2.0]]
        assert data['legs'][1] is None

    def test_save_list_open_and_run_saved(self, pa, server, tmp_path):
        save = {'name': 'loop', 'mission': RAW}
        assert request(server, 'POST', '/api/missions/save', save)[0].status == 200
        res, data = request(server, 'POST', '/api/missions/save', save)
        assert res.status == 409 and data['exists']
        res, _ = request(server, 'POST', '/api/missions/save', {**save, 'replace': True})
        assert res.status == 200
        assert len(list((tmp_path / 'hall' / 'missions' / 'previous').iterdir())) == 1
        res, data = request(server, 'GET', '/api/missions')
        assert data['map'] == 'hall' and [m['name'] for m in data['missions']] == ['loop']
        assert all(set(g) == {'id', 'name'} for g in data['groups'])
        res, data = request(server, 'GET', '/api/missions/one?name=loop')
        assert data['mission'] == missions.parse(RAW)
        assert request(server, 'GET', '/api/missions/one?name=none')[0].status == 404
        assert request(server, 'POST', '/api/run_saved', {'name': 'loop'})[0].status == 200
        assert request(server, 'POST', '/api/run_saved', {'name': 'none'})[0].status == 404
        res, data = request(server, 'POST', '/api/missions/save', {'name': 'a b', 'mission': RAW})
        assert data['message'] == 'Mission names use letters, digits, - and _.'

    def test_no_map_no_missions(self, pa, server):
        pa.Handler.viewer.map_name = ''
        assert request(server, 'GET', '/api/missions')[1]['missions'] == []
        res, data = request(server, 'POST', '/api/missions/save', {'name': 'x', 'mission': RAW})
        assert res.status == 409 and data['message'] == 'Load a map first.'

    def test_recording_summary(self, server):
        assert request(server, 'GET', '/api/recording')[1] == {'id': 2, 'text': 'bag'}

    def test_costmap_on_request(self, pa, server):
        assert request(server, 'GET', '/api/costmap')[0].status == 204
        request(server, 'POST', '/api/costmap', {'on': True})
        res, data = request(server, 'GET', '/api/costmap')
        assert json.loads(res.getheader('X-Map-Info'))['version'] == 3
        assert gzip.decompress(data) == bytes([0, 99])

    def test_only_planner_map_actions(self, pa, server):
        res, data = request(server, 'POST', '/api/action', {'action': 'load', 'name': 'hall'})
        assert res.status == 200 and data['argv'][:2] == ['load', 'hall']
        for action in ('start', 'recover', 'resume'):
            res, _ = request(server, 'POST', '/api/action', {'action': action, 'name': 'hall'})
            assert res.status == 400, action

    def test_cross_site_post_refused(self, pa, server):
        res, _ = request(server, 'POST', '/api/run', {'mission': RAW},
                         headers={'Origin': 'http://elsewhere.test'})  # fmt: skip
        assert res.status == 403 and pa.Handler.viewer.started == []

    def test_mapper_routes_still_work(self, server):
        assert request(server, 'GET', '/api/state')[0].status == 200


class TestPage:
    html = (SCRIPTS / 'planner.html').read_text()

    def test_shares_the_map_view(self):
        assert 'ui/mapview_core.js' in self.html and 'NrMapView.create' in self.html
        assert 'mv.pick = ' in self.html

    def test_camera_panel_and_driving_slot(self):
        assert 'ui/camera_panel.js' in self.html and "key: 'nr-planner-camera'" in self.html
        # The banner sits outside the map, where it can be read.
        assert self.html.index('id="driving-slot"') < self.html.index('<main>')
        assert "getElementById('driving-slot')" in (SCRIPTS / 'web' / 'driving.js').read_text()

    def test_camera_panel_stops_when_hidden_and_grays_within_a_second(self):
        js = (SCRIPTS / 'web' / 'camera_panel.js').read_text()
        assert 'shown && enabled && !document.hidden' in js and "store.get(key, '0')" in js
        stale_ms = int(js.split('const STALE_MS = ')[1].split(';')[0])
        assert stale_ms / 1000 + load_script('overview').STALE_SEC <= 1.0

    def test_costmap_is_off_until_asked(self):
        assert 'setCostmap(false);' in self.html
        button = 'id="costmap" title="Costmap" aria-label="Costmap" aria-pressed="false"'
        assert button in self.html

    def test_mission_controls_and_text(self):
        for text in (
            "button('Pause'",
            "button('Resume'",
            "button('Skip'",
            "button('Waypoints'",
            "button('Set goal'",
            "button('Load map'",
            '<h2>Waypoints</h2>',
            '<h2>Save mission</h2>',
            'Until Stop',
            '`Could not reach waypoint ${m.index + 1}`',
            '`Car stalled at waypoint ${m.index + 1}`',
            '--wp-todo: #ff0033; --wp-next: #dfa92b; --wp-done: #22c55e;',
            '`No path to waypoint ${failed + 1}.`',
            'Localization lost. Regain position by driving the car or using Set pose.',
        ):
            assert text in self.html, text

    def test_recording_is_off_until_its_toggle_is_on(self):
        assert 'noRecord = () => ({ on: false' in self.html
        assert '<input type="checkbox" id="recon"> Record' in self.html
        assert "pill('err', 'Recording')" in self.html
        assert "pill('warn', 'Not recording')" in self.html

    def test_colors_replace_the_next_text(self):
        assert "'Next'" not in self.html and 'map-goal' not in self.html
        assert 'wpnum ${wpState(i)}' in self.html and 'paintWps();' in self.html

    def test_ascii_only(self):
        assert all(ord(c) < 128 for c in self.html)

    def test_loading_while_mapping_asks_to_save(self):
        assert '<h2>Unsaved map</h2>' in self.html
        assert 'Save and load' in self.html and 'Load without saving' in self.html

    def test_mapper_uses_the_shared_view(self):
        mapper = (SCRIPTS / 'mapview.html').read_text()
        assert 'ui/mapview_core.js' in mapper and 'NrMapView.create' in mapper
        core = (SCRIPTS / 'web' / 'mapview_core.js').read_text()
        assert 'mv.pick' in core and 'once.once = true' in core


class TestNeoRacer:
    """Where the NeoRacer's Planner differs from upstream's."""

    html = (SCRIPTS / 'planner.html').read_text()

    def test_drives_with_the_mode_switch_and_no_override(self):
        # The handset's mode switch is the hardware gate, so the page has no
        # override toggle and no stall banner; the Drive panel and the banner
        # while a mission runs say what the switch does.
        assert SWITCH in self.html and 'data-app="Planner"' in self.html
        assert f'const SWITCH = "{SWITCH}";' in self.html
        assert "else if (ms() === 'running') msg = { text: SWITCH, kind: 'warn' };" in self.html
        assert 'ui/driving.js?v={{asset}}' in self.html and 'NrDriving.blocked()' in self.html
        for gone in ('override', 'stall.js', 'gamepad', 'controller button', 'RB', 'localStorage'):
            assert gone not in self.html, gone
        # The browser remembers the panel's choices through the kit's store.
        assert 'const store = NrUi.store;' in self.html and "'nr-planner-joystick'" in self.html

    def test_the_server_says_so_too(self, pa):
        doc = ' '.join(pa.__doc__.split())
        assert 'mode switch DOWN (autonomy)' in doc and 'RB' not in doc
        assert 'override.js' not in doc

    def test_speed_field_is_the_bridges_band(self):
        # Mission speeds are in the NeoRacer's m/s, the drive bridge's band.
        low, high = missions.SPEED_MPS
        assert f'const SPEED_MPS = [{low}, {high}];' in self.html
        assert 'clamp(v, SPEED_MPS[0], SPEED_MPS[1])' in self.html
        assert 'min="${SPEED_MPS[0]}" max="${SPEED_MPS[1]}"' in self.html

    def test_neoracer_kit_and_jetson_readings(self):
        # The page is in the NeoRacer look and reads the Jetson as the Mapper does.
        assert 'ui/neoracer.css?v={{asset}}' in self.html
        assert 'ui/theme.js?v={{asset}}' in self.html
        assert 'sys.throttled_this_run' in self.html and 'sys.temp_c >= sys.hot_c' in self.html
        assert 'footprint: FOOTPRINT' in self.html
        mapper = (SCRIPTS / 'mapview.html').read_text()
        outline = next(line for line in mapper.splitlines() if line.startswith('const FOOTPRINT'))
        assert outline in self.html.splitlines()
        for gone in ('rcn', 'Rcn', 'Pi is hot', 'throttled_now'):
            assert gone not in self.html, gone

    @staticmethod
    def navigator(pa, points):
        """Return a Navigator with a fake preview client that answers with `points`."""

        class Future:
            def __init__(self, value):
                self.value = value

            def result(self):
                return self.value

            def add_done_callback(self, callback):
                callback(self)

        class Handle:
            accepted = True

            def __init__(self, result):
                self.result = result

            def get_result_async(self):
                return Future(self.result)

        class Client:
            def __init__(self):
                self.goals = []

            def send_goal_async(self, goal):
                self.goals.append(goal)
                poses = [
                    SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y)))
                    for x, y in points
                ]
                # Humble's result: path and planning_time, no error_code.
                result = SimpleNamespace(path=SimpleNamespace(poses=poses), planning_time=0.0)
                return Future(Handle(SimpleNamespace(result=result)))

        from builtin_interfaces.msg import Time

        nav = pa.Navigator.__new__(pa.Navigator)
        nav._preview = Client()
        clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))
        nav.node = SimpleNamespace(get_clock=lambda: clock)
        return nav

    def test_preview_reads_humbles_result(self, pa):
        # Humble's compute_path_to_pose result carries no error code: a path
        # with two points or more is the preview, anything shorter is none.
        nav = self.navigator(pa, [(0.0, 0.0), (0.5, 0.0), (1.0, 2.0)])
        assert nav._plan(None, (1.0, 2.0, 0.0)) == [[0.0, 0.0], [0.5, 0.0], [1.0, 2.0]]
        assert nav._plan((0.0, 0.0, 0.0), (1.0, 2.0, 0.0)) is not None
        first, second = nav._preview.goals
        assert first.use_start is False and second.use_start is True
        assert second.start.pose.position.x == 0.0 and second.goal.pose.position.y == 2.0
        assert self.navigator(pa, [])._plan(None, (1.0, 2.0, 0.0)) is None
        assert self.navigator(pa, [(1.0, 2.0)])._plan(None, (1.0, 2.0, 0.0)) is None
        assert '.error_code' not in (SCRIPTS / 'planner_app.py').read_text()
