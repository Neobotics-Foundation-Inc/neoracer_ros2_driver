"""
Learner, ledger and settings tests for the episodic policy search dashboard (eps.py).

Runs without a ROS graph or a lidar: the learner and the session are plain
Python, and the node's scan callback and timer are driven by hand with
Node.__init__ and the create_* factories stubbed.
"""

import json
import math
import re
import urllib.error

from conftest import load_dashboard, post_json
import pytest
from sensor_msgs.msg import LaserScan
import yaml


class Recorder:
    """Stands in for the /drive publisher."""

    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


@pytest.fixture(scope='module')
def eps():
    return load_dashboard('eps')


@pytest.fixture(autouse=True)
def shipped_mount(eps, monkeypatch):
    """Use the shipped mount; the module read this car's profile at import."""
    monkeypatch.setattr(eps, 'LASER_YAW', 0.0)


@pytest.fixture
def cfg(eps, monkeypatch, tmp_path):
    """Shipped settings, a temporary car profile file and a temporary ledger."""
    monkeypatch.setattr(eps.TUNING, 'path', tmp_path / 'profile' / 'eps.yaml')
    monkeypatch.setattr(eps, 'LEDGER', tmp_path / 'data' / 'ledger.jsonl')
    monkeypatch.setattr(eps, 'INIT_MARK', tmp_path / 'data' / '.init_set')
    eps._cfg.clear()
    eps._marks.clear()
    eps.TUNING.load()
    return dict(eps._cfg)


def test_the_ledger_lives_under_the_data_root(eps, data_root_dir):
    assert eps.LEDGER == data_root_dir / 'dashboards' / 'eps' / 'ledger.jsonl'
    assert eps.INIT_MARK.parent == eps.LEDGER.parent


def test_the_baseline_run_drives_the_starting_gains(eps, cfg):
    ln = eps.Learner(cfg)
    assert ln.arm(cfg) == {k: cfg['nominal'][k] for k in eps.GAIN_KEYS}


def test_proposals_stay_within_half_and_double(eps, cfg):
    ln = eps.Learner(cfg)
    ln.baselined = True
    ln.sigma = 50.0
    for _ in range(20):
        ln.arm(cfg)
        assert all(eps.NORM_CLAMP[0] <= v <= eps.NORM_CLAMP[1] for v in ln.proposal)


def test_success_keeps_the_proposal_and_grows_sigma(eps, cfg):
    ln = eps.Learner(cfg)
    ln.baselined = True
    ln.arm(cfg)
    proposal, sigma = list(ln.proposal), ln.sigma
    ln.label('success', cfg)
    assert ln.theta == proposal
    assert ln.sigma == pytest.approx(min(sigma * cfg['a_up'], cfg['sigma_max']))


def test_fail_keeps_the_old_gains_and_shrinks_sigma(eps, cfg):
    ln = eps.Learner(cfg)
    ln.baselined = True
    ln.arm(cfg)
    sigma = ln.sigma
    ln.label('fail', cfg)
    assert ln.theta == [1.0, 1.0, 1.0, 1.0]
    assert ln.sigma == pytest.approx(max(sigma * cfg['a_down'], cfg['sigma_min']))


def test_the_staircase_climbs_after_confirm_runs_and_backs_off_after_patience(eps, cfg):
    ln = eps.Learner(cfg)
    start = ln.speed
    for _ in range(int(cfg['confirm_runs'])):
        ln.arm(cfg)
        ln.label('success', cfg)
    assert ln.speed == pytest.approx(start + cfg['speed_step'])
    for _ in range(int(cfg['patience'])):
        ln.arm(cfg)
        ln.label('fail', cfg)
    assert ln.speed == pytest.approx(start)


def test_every_label_is_in_the_ledger_and_a_restart_resumes(eps, cfg):
    s = eps.Session(cfg)
    for result in ('fail', 'success'):
        assert s.arm(cfg) and s.go()
        assert s.label(result, cfg)
    rows = [json.loads(x) for x in eps.LEDGER.read_text().splitlines()]
    assert [r['outcome'] for r in rows] == ['fail', 'success']
    resumed = eps.Session(cfg)
    assert resumed.learner.episode == 2
    assert [h['outcome'] for h in resumed.history] == ['fail', 'success']


def test_undo_takes_back_one_label_across_a_restart(eps, cfg):
    s = eps.Session(cfg)
    s.arm(cfg)
    s.go()
    s.label('fail', cfg)
    assert s.undo()
    assert s.learner.episode == 0
    resumed = eps.Session(cfg)
    assert resumed.learner.episode == 0
    assert resumed.history == []


def test_the_car_profile_loads_over_the_defaults(eps, cfg):
    eps.TUNING.path.parent.mkdir(parents=True)
    eps.TUNING.path.write_text('speed_max: 0.6\nnominal:\n  kp: 3.0\n')
    eps.TUNING.load()
    assert eps._cfg['speed_max'] == 0.6
    assert eps._cfg['nominal']['kp'] == 3.0
    assert eps._cfg['nominal']['kd'] == cfg['nominal']['kd']  # from the defaults


def test_save_and_the_starting_point_write_the_profile(eps, cfg):
    shipped = eps.TUNING.defaults.read_text()
    eps._cfg['speed_max'] = 0.7
    eps.TUNING.save()
    eps.write_init_to_yaml(
        {'kp': 1.5, 'kd': 0.5, 'speed_kp': 0.08, 'speed_kd': 0.03},
        0.2,
        {'width': 60.0, 'window': 10.0, 'side_weight': 0.0, 'lookahead': 8.0},
    )
    assert eps.TUNING.defaults.read_text() == shipped
    saved = yaml.safe_load(eps.TUNING.path.read_text())
    assert saved['speed_max'] == 0.7
    assert saved['nominal']['kp'] == 1.5
    assert saved['speed_floor'] == 0.2 and saved['width'] == 60.0
    assert 'Nominal gain vector' in eps.TUNING.path.read_text()  # comments survive
    # The same keys as the shipped file: nothing appended, nothing lost.
    assert set(saved) == set(yaml.safe_load(shipped))
    eps._cfg.clear()
    eps.TUNING.load()
    assert eps._cfg['speed_max'] == 0.7 and eps._cfg['nominal']['kp'] == 1.5


def test_a_car_file_from_the_previous_release_loads_unchanged(eps, cfg):
    # The previous release saved the shipped text with its numbers rewritten
    # in place: the same keys and the same nominal block, so the kit reads
    # the file whole.
    text = eps.TUNING.defaults.read_text()
    text = re.sub(r'(?m)^speed_max:\s*[-\d.eE+]+', 'speed_max: 0.7', text)
    text = re.sub(r'(?m)^  kp: [-\d.eE+]+', '  kp: 1.5', text)
    eps.TUNING.path.parent.mkdir(parents=True)
    eps.TUNING.path.write_text(text)
    eps.TUNING.load()
    assert eps._cfg['speed_max'] == 0.7 and eps._cfg['nominal']['kp'] == 1.5
    assert eps._cfg['nominal']['kd'] == cfg['nominal']['kd']
    assert eps._cfg['max_mps'] == cfg['max_mps'] and eps._cfg['scan_topic'] == '/scan'


def test_shipped_yaml_starts_at_the_floor_speed(eps, cfg):
    assert yaml.safe_load(eps.TUNING.defaults.read_text())['speed_floor'] == cfg['speed_floor']


def test_a_posted_setting_applies_through_the_kit(eps, cfg, monkeypatch):
    monkeypatch.setattr(eps, 'session', eps.Session(cfg))
    eps.session.learner.sigma = 0.5
    # Floors never exceed ceilings, the counts stay at 1 or more, and the
    # live sigma is pulled back into the allowed range at once.
    body = {'sigma_min': 0.9, 'sigma_max': 0.4, 'patience': 0, 'width': 60.0}
    assert json.loads(post_json(eps.Handler, '/params', body)) == {'ok': True}
    assert eps._cfg['sigma_max'] == 0.4 and eps._cfg['sigma_min'] == 0.4
    assert eps._cfg['patience'] == 1
    assert eps.session.learner.sigma == 0.4
    assert eps._cfg['width'] == cfg['width']  # the plant is set by /init, not here
    assert eps._marks[-1][1].startswith('sigma_min ')


@pytest.fixture
def node(eps, cfg, monkeypatch):
    monkeypatch.setattr(eps.Node, '__init__', lambda self, name: None)
    monkeypatch.setattr(eps.EpsNode, 'create_publisher', lambda *a, **k: Recorder(), raising=False)
    monkeypatch.setattr(eps.EpsNode, 'create_subscription', lambda *a, **k: None, raising=False)
    monkeypatch.setattr(eps.EpsNode, 'create_timer', lambda *a, **k: None, raising=False)
    return eps.EpsNode(eps.Session(cfg))


def corridor_scan(left=1.0, right=3.0):
    """Build a LakiBeam scan between two walls, the right one further away."""
    msg = LaserScan()
    msg.angle_min = -math.pi
    msg.angle_increment = 2 * math.pi / 1440
    msg.range_min, msg.range_max = 0.05, 25.0
    ranges = []
    for i in range(1440):
        raw = math.degrees(msg.angle_min + i * msg.angle_increment)
        ranges.append(left if raw > 0 else right)
    msg.ranges = ranges
    return msg


def place_wedge(msg, raw_deg, half_deg, value):
    """Fill every ray within `half_deg` of `raw_deg` with `value`."""
    n = len(msg.ranges)
    centre = round((math.radians(raw_deg) - msg.angle_min) / msg.angle_increment) % n
    half = round(math.radians(half_deg) / msg.angle_increment)
    for k in range(-half, half + 1):
        msg.ranges[(centre + k) % n] = value


def test_the_car_drives_only_while_an_episode_runs(eps, node, cfg):
    node._scan_cb(corridor_scan())
    assert node._speed == 0.0 and node._steer == 0.0
    node.session.arm(cfg)
    node.session.go()
    node._scan_cb(corridor_scan())
    assert node._speed > 0.0


def test_more_room_on_the_right_steers_right_on_the_wire(eps, node, cfg):
    node.session.arm(cfg)
    node.session.go()
    node._scan_cb(corridor_scan(left=1.0, right=3.0))
    assert node._steer > 0.0  # student convention: positive is right
    node._actuate()
    assert node._pub.msgs[-1].drive.steering_angle == pytest.approx(-node._steer)


def test_outside_a_run_the_wire_carries_zeros(eps, node):
    # A command left from a run that just ended never reaches the car.
    node._speed, node._steer = 0.3, 0.4
    node._actuate()
    msg = node._pub.msgs[-1]
    assert msg.drive.speed == 0.0 and msg.drive.steering_angle == 0.0


def test_the_wire_never_carries_more_than_the_cap(eps, node, cfg):
    node.session.arm(cfg)
    node.session.go()
    node._speed, node._steer = 2.0, 0.1
    node._actuate()
    msg = node._pub.msgs[-1]
    assert msg.drive.speed == eps.labkit.MAX_SPEED
    assert msg.drive.steering_angle == pytest.approx(-0.1)


def test_a_measured_yaw_turns_the_gap_follower(eps, node, monkeypatch):
    # laser_yaw_deg 3: the lidar is turned 3 deg left, so the nose is raw -3.
    msg = corridor_scan(left=5.0, right=5.0)
    place_wedge(msg, -3.0, 1.5, 1.0)
    assert node._mean_at(msg, 0, 2.0) == pytest.approx(5.0, abs=0.01)
    monkeypatch.setattr(eps, 'LASER_YAW', math.radians(3.0))
    assert node._mean_at(msg, 0, 2.0) == pytest.approx(1.0, abs=0.01)


def test_the_profile_skips_a_value_that_is_not_a_finite_number(eps, cfg):
    eps.TUNING.path.parent.mkdir(parents=True)
    eps.TUNING.path.write_text('speed_max: .nan\nnominal:\n  kp: .inf\n  kd: 0.5\n')
    eps.TUNING.load()
    assert eps._cfg['speed_max'] == cfg['speed_max']
    assert eps._cfg['nominal']['kp'] == cfg['nominal']['kp']
    assert eps._cfg['nominal']['kd'] == 0.5


def test_a_posted_value_that_is_not_a_finite_number_is_skipped(eps, cfg, monkeypatch):
    # The clamp alone would turn a NaN start speed into 1.0.
    monkeypatch.setattr(eps, 'session', eps.Session(cfg))
    body = {'kp': math.nan, 'start_speed': math.inf, 'width': 60.0}
    assert json.loads(post_json(eps.Handler, '/init', body)) == {'ok': True}
    assert eps._cfg['nominal']['kp'] == cfg['nominal']['kp']
    assert eps._cfg['speed_floor'] == cfg['speed_floor']
    assert eps._cfg['width'] == 60.0
    reply = json.loads(post_json(eps.Handler, '/params', {'speed_max': math.nan, 'sigma0': 0.5}))
    assert reply == {'ok': True}
    assert eps._cfg['speed_max'] == cfg['speed_max']
    assert eps._cfg['sigma0'] == 0.5


def test_a_post_from_another_site_is_refused(eps, cfg):
    foreign = {'Origin': 'http://evil.example'}
    with pytest.raises(urllib.error.HTTPError) as err:
        post_json(eps.Handler, '/init', {'width': 60.0}, headers=foreign)
    assert err.value.code == 403
    assert eps._cfg['width'] == cfg['width']


def test_an_empty_block_in_the_profile_keeps_the_shipped_one(eps, cfg):
    eps.TUNING.path.parent.mkdir(parents=True)
    eps.TUNING.path.write_text('nominal:\nspeed_max: 0.5\n')
    eps.TUNING.load()
    assert eps._cfg['nominal'] == cfg['nominal']
    assert eps._cfg['speed_max'] == 0.5


def blind_rear_scan():
    """Walls 0.6 m away all round the live span, with the rear 90 degrees blank."""
    msg = corridor_scan(left=0.6, right=0.6)
    for i in range(len(msg.ranges)):
        if abs(math.degrees(msg.angle_min + i * msg.angle_increment)) > 135:
            msg.ranges[i] = float('inf')
    return msg


def test_no_heading_is_taken_from_the_blind_rear(eps, node, cfg):
    eps._cfg['width'] = 170.0
    node.session.arm(cfg)
    node.session.go()
    node._scan_cb(blind_rear_scan())
    # Every live heading is 0.6 m deep, so a heading next to the nose wins.
    assert abs(node._telemetry['error']) < 0.05


def test_a_width_of_zero_does_not_stop_the_scan_callback(eps, node, cfg):
    eps._cfg['width'] = 0.0
    node.session.arm(cfg)
    node.session.go()
    node._scan_cb(blind_rear_scan())
    assert node._speed > 0.0


def test_the_page_runs_on_the_kit(eps):
    text = (eps.BASE / 'eps.html').read_text()
    for script in ('ui.js', 'api.js', 'tune.js'):
        assert f'ui/{script}?v={{{{asset}}}}' in text, script
    # The kit loads after the theme and before the page's own script.
    assert text.index('ui/theme.js') < text.index('ui/ui.js') < text.index('<script>\n')
    assert 'NrApi.poll(' in text and 'NrApi.post(' in text and 'NrTune.sliders(' in text
    # No helpers of its own, no logo line (home.js points every logo home),
    # and no Apply: the sliders apply while dragging.
    for gone in (
        'function post(',
        'function toast(',
        'setInterval(',
        'id="home"',
        "$('home')",
        ':8080/',
        'Apply',
        'nr-info',
    ):
        assert gone not in text, gone
    assert '<a class="nr-logo" href="/"' in text


def test_every_slider_is_a_hyperparameter(eps):
    text = (eps.BASE / 'eps.html').read_text()
    keys = set(re.findall(r"\{ key: '(\w+)'", text))
    assert keys == set(eps.HYPER_KEYS)
    # The two counts are whole numbers on the page as in the tuning.
    for key in eps.TUNING.int_keys:
        assert re.search(rf"key: '{key}'.*int: true", text), key


def test_the_gate_is_built_for_this_app(eps, node):
    # One lease for every /drive publisher: taken as eps, named as
    # config/apps.yaml names the app, and held while the service runs.
    assert node.drive_gate.lease.owner == 'eps'
    assert node.drive_gate.lease.name == 'Policy Search'
    assert node.drive_gate.keep


def test_without_the_lease_nothing_is_published(eps, node, cfg, monkeypatch):
    # The gate is asked before every publish, with whether the command moves
    # the car: zeros outside a run, the speed command during one. Refused,
    # the message is not published.
    asked = []
    monkeypatch.setattr(node.drive_gate, 'allow', lambda moving: asked.append(moving) or False)
    node._speed = 0.3  # a command left from a run that ended
    node._actuate()
    node.session.arm(cfg)
    node.session.go()
    node._scan_cb(corridor_scan())
    node._actuate()
    assert asked == [False, True]
    assert node._pub.msgs == []
