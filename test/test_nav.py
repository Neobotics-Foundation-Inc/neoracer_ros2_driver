"""Tests for Nav2 bringup: nav.py, nav_bridge_node.py, the launch, racecar nav and the configs."""

from pathlib import Path
import xml.etree.ElementTree as ET

from conftest import load_launch, load_script
from neoracer_ros2_driver import nav
from neoracer_ros2_driver.steering import SteeringTable
import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
CONFIG = ROOT / 'config'
TABLE = SteeringTable(
    command=(-1.0, -0.5, 0.0, 0.5, 1.0),
    curvature=(-2.0, -1.0, 0.0, 1.0, 2.0),
    curvature_reverse=(-1.6, -0.8, 0.0, 0.8, 1.6),
)
FRAMES = {
    'footprint_front_x_mm': 287.5,
    'footprint_rear_x_mm': -59.7,
    'footprint_left_y_mm': 104.5,
    'footprint_right_y_mm': -104.5,
}
# The bridge's limits (config/nav_bridge.yaml) and the car's scale (controller.yaml).
FLOOR, CEILING, CEILING_REVERSE, MAX_SPEED = 0.3, 1.02, 0.6, 6.0
# Every node type config/nav2_bt.xml uses. The first three are BehaviorTree.CPP's
# own; the rest are in Humble's bt_navigator default plugin_lib_names
# (nav2_bt_navigator/src/bt_navigator.cpp on the humble branch).
HUMBLE_BT_TAGS = {
    'root', 'BehaviorTree', 'Sequence',
    'RecoveryNode', 'PipelineSequence', 'RateController', 'GoalUpdatedController',
    'ControllerSelector', 'PlannerSelector', 'ComputePathToPose', 'FollowPath',
    'ClearEntireCostmap', 'Wait',
}  # fmt: skip


def nav2_config():
    return yaml.safe_load((CONFIG / 'nav2.yaml').read_text())


def bridge_config():
    return yaml.safe_load((CONFIG / 'nav_bridge.yaml').read_text())['nav_bridge_node'][
        'ros__parameters'
    ]


class TestSpeedMap:
    @pytest.mark.parametrize('mps', [0.0, 0.1, 0.29, -0.29])
    def test_under_the_floor_is_a_stop(self, mps):
        assert nav.SpeedMap().drive_speed(mps) == 0.0

    def test_floor_drives(self):
        m = nav.SpeedMap()
        assert m.drive_speed(FLOOR) == pytest.approx(FLOOR / MAX_SPEED)
        assert m.drive_speed(-FLOOR) == pytest.approx(-FLOOR / MAX_SPEED)

    @pytest.mark.parametrize('mps', [0.3, 0.5, 0.75, 1.0, -0.3, -0.5])
    def test_round_trip_through_the_cars_scale(self, mps):
        m = nav.SpeedMap()
        assert m.speed_of(m.drive_speed(mps)) == pytest.approx(mps, abs=1e-6)

    def test_the_scale_is_linear(self):
        # The board takes any speed target: no deadband and no band to invert,
        # so twice the m/s is twice the /drive speed.
        m = nav.SpeedMap()
        assert m.drive_speed(0.6) == pytest.approx(2 * m.drive_speed(0.3))
        assert m.drive_speed(1.0) == pytest.approx(1.0 / MAX_SPEED)

    def test_ceilings_clamp(self):
        m = nav.SpeedMap()
        assert m.drive_speed(3.0) == pytest.approx(CEILING / MAX_SPEED)
        assert m.drive_speed(-3.0) == pytest.approx(-CEILING_REVERSE / MAX_SPEED)
        assert m.ceiling(reverse=True) <= m.ceiling(reverse=False)

    def test_the_controllers_scale_is_used(self):
        assert nav.SpeedMap(max_speed_mps=4.0).drive_speed(1.0) == pytest.approx(0.25)

    def test_throttle_caps_are_inverted(self):
        m = nav.SpeedMap(cap_forward=0.5, cap_backward=0.8)
        d = m.drive_speed(0.6)
        assert m.speed_of(d) == pytest.approx(0.6) and d > nav.SpeedMap().drive_speed(0.6)
        assert m.drive_speed(-0.6) == pytest.approx(-0.6 / MAX_SPEED / 0.8)
        # A speed the cap cannot reach is the most /drive can ask.
        assert nav.SpeedMap(cap_forward=0.1).drive_speed(1.0) == 1.0


class TestSteering:
    def test_curvature_through_the_table(self):
        # 0.8 m/s at 0.8 rad/s is 1/m: command 0.5 forward.
        assert nav.drive_steering(0.8, 0.8, TABLE) == pytest.approx(0.5)

    def test_reverse_uses_the_reverse_table(self):
        # Curvature 0.8/m in reverse: command 0.5 on the reverse table.
        assert nav.drive_steering(-0.6, -0.48, TABLE) == pytest.approx(0.5)

    def test_standing_still_is_straight(self):
        assert nav.drive_steering(0.0, 1.0, TABLE) == 0.0

    def test_past_full_lock_clamps(self):
        assert nav.drive_steering(0.5, 5.0, TABLE) == 1.0

    def test_turning_radius_holds_in_every_direction(self):
        # Reverse full lock (1.6/m) is the widest of the four: the planner uses it.
        assert nav.min_turning_radius(TABLE) == pytest.approx(0.625)


class TestNav2Params:
    def test_footprint_and_radius_set_base_untouched(self):
        base = nav2_config()
        tree = nav.nav2_params(base, TABLE, FRAMES)
        local = tree['local_costmap']['local_costmap']['ros__parameters']['footprint']
        assert (
            local == '[[0.2875, 0.1045], [0.2875, -0.1045], [-0.0597, -0.1045], [-0.0597, 0.1045]]'
        )
        assert tree['global_costmap']['global_costmap']['ros__parameters']['footprint'] == local
        assert (
            tree['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius']
            == 0.625
        )
        assert 'footprint' not in base['local_costmap']['local_costmap']['ros__parameters']

    def test_merge_is_deep(self):
        out = nav.merge({'a': {'b': 1, 'c': 2}}, {'a': {'c': 3}, 'd': 4})
        assert out == {'a': {'b': 1, 'c': 3}, 'd': 4}


class TestConfigs:
    def test_planner_and_controller(self):
        cfg = nav2_config()
        planner = cfg['planner_server']['ros__parameters']['GridBased']
        assert planner['plugin'] == 'nav2_smac_planner/SmacPlannerHybrid'
        assert planner['motion_model_for_search'] == 'REEDS_SHEPP'
        rpp = cfg['controller_server']['ros__parameters']['FollowPath']
        assert rpp['allow_reversing'] and not rpp['use_rotate_to_heading']
        assert rpp['desired_linear_vel'] == 1.0
        # The slowest moving speeds sit at the bridge's floor.
        assert rpp['min_approach_linear_velocity'] == FLOOR
        assert rpp['regulated_linear_scaling_min_speed'] == FLOOR
        assert (
            cfg['local_costmap']['local_costmap']['ros__parameters']['footprint_padding'] == 0.05
        )

    def test_no_spin_or_backup(self):
        cfg = nav2_config()
        assert cfg['behavior_server']['ros__parameters']['behavior_plugins'] == ['wait']
        tree = ET.parse(CONFIG / 'nav2_bt.xml')
        tags = {el.tag for el in tree.iter()}
        assert {'ComputePathToPose', 'FollowPath', 'Wait'} <= tags
        assert not tags & {'Spin', 'BackUp', 'DriveOnHeading'}

    def test_lifecycle_nodes_match_the_launch(self):
        cfg = nav2_config()
        names = cfg['lifecycle_manager_navigation']['ros__parameters']['node_names']
        pytest.importorskip('launch_ros')
        autonomy = load_launch('autonomy')
        assert names == list(autonomy.NAV2_NODES)

    def test_setup_installs_nav2(self):
        text = (ROOT / 'scripts' / 'setup_ros2.sh').read_text()
        for pkg in ('planner', 'controller', 'bt-navigator', 'behaviors', 'costmap-2d',
                    'smac-planner', 'regulated-pure-pursuit-controller',
                    'simple-commander'):  # fmt: skip
            assert f'ros-humble-nav2-{pkg} \\' in text, pkg

    def test_keys_are_humbles(self):
        # Humble's Nav2 (1.1): bt_navigator has no navigator plugin list and no
        # error code names; the controller server takes one progress checker;
        # the behavior server takes one costmap and footprint topic in its
        # global_frame; the Smac and behavior plugins are named with a slash;
        # Regulated Pure Pursuit has no curvature lookahead keys.
        cfg = nav2_config()
        bt = cfg['bt_navigator']['ros__parameters']
        assert not {'navigators', 'error_code_names', 'navigate_to_pose'} & set(bt)
        # Humble always runs NavigateThroughPoses; its default tree calls spin
        # and backup, so the launch gives it the car's tree.
        assert {'default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'} <= set(bt)
        controller = cfg['controller_server']['ros__parameters']
        assert controller['progress_checker_plugin'] == 'progress_checker'
        assert 'progress_checker_plugins' not in controller
        rpp = controller['FollowPath']
        assert not {'interpolate_curvature_after_goal', 'use_fixed_curvature_lookahead'} & set(rpp)
        behaviors = cfg['behavior_server']['ros__parameters']
        assert behaviors['costmap_topic'] == 'local_costmap/costmap_raw'
        assert behaviors['footprint_topic'] == 'local_costmap/published_footprint'
        assert behaviors['global_frame'] == 'odom'
        assert not {
            'local_costmap_topic', 'global_costmap_topic', 'local_footprint_topic',
            'global_footprint_topic', 'local_frame',
        } & set(behaviors)  # fmt: skip
        assert behaviors['wait']['plugin'] == 'nav2_behaviors/Wait'

    def test_behavior_tree_is_in_the_v3_form(self):
        tree = ET.parse(CONFIG / 'nav2_bt.xml')
        assert 'BTCPP_format' not in tree.getroot().attrib
        assert all('error_code_id' not in el.attrib for el in tree.iter())
        assert {el.tag for el in tree.iter()} <= HUMBLE_BT_TAGS
        # Humble's GoalUpdatedController takes no port; the goal port is Jazzy's.
        assert all(not el.attrib for el in tree.iter('GoalUpdatedController'))

    def test_speeds_match_the_bridge(self):
        from neoracer_ros2_driver import missions

        rpp = nav2_config()['controller_server']['ros__parameters']['FollowPath']
        bridge = bridge_config()
        assert rpp['min_approach_linear_velocity'] == bridge['floor_mps']
        assert rpp['regulated_linear_scaling_min_speed'] == bridge['floor_mps']
        assert bridge['floor_mps'] <= rpp['desired_linear_vel'] <= bridge['ceiling_mps']
        assert missions.SPEED_MPS == (bridge['floor_mps'], bridge['ceiling_mps'])


class TestBridge:
    @pytest.fixture
    def bridge(self):
        from neoracer_ros2_driver import nav_bridge_node

        return nav_bridge_node.Bridge(nav.SpeedMap(), TABLE, timeout=0.5, stop_messages=3)

    def test_quiet_until_nav2_commands(self, bridge):
        assert bridge.tick(0.0) is None

    def test_drives_only_while_localized(self, bridge):
        bridge.on_command(0.8, 0.8, 0.0)
        assert bridge.tick(0.1) is None
        bridge.localized = True
        speed, steer = bridge.tick(0.1)
        assert speed == pytest.approx(nav.SpeedMap().drive_speed(0.8)) and steer == pytest.approx(
            0.5
        )

    def test_stale_command_stops_then_goes_quiet(self, bridge):
        bridge.localized = True
        bridge.on_command(0.8, 0.0, 0.0)
        bridge.tick(0.1)
        assert [bridge.tick(1.0 + i * 0.05) for i in range(4)] == [(0.0, 0.0)] * 3 + [None]

    def test_without_the_navigator_it_stops_and_stays_quiet(self, bridge):
        bridge.localized = True
        bridge.on_command(0.8, 0.0, 0.0)
        assert bridge.tick(0.1, allowed=False) is None
        bridge.tick(0.1)
        out = [bridge.tick(0.2, allowed=False) for _ in range(4)]
        assert out == [(0.0, 0.0)] * 3 + [None]

    def test_lost_localization_stops(self, bridge):
        bridge.localized = True
        bridge.on_command(0.8, 0.0, 0.0)
        bridge.tick(0.1)
        bridge.localized = False
        assert bridge.tick(0.2) == (0.0, 0.0)

    def test_speed_map_from_the_cars_limits(self):
        from neoracer_ros2_driver import nav_bridge_node

        params = {'floor_mps': 0.3, 'ceiling_mps': 1.02, 'ceiling_reverse_mps': 0.6}
        m = nav_bridge_node.speed_map(params, {'max_speed_forward': 0.5}, {'max_speed_mps': 4.0})
        # A cap the file leaves out falls back to the throttle node's own default.
        assert (m.cap_forward, m.cap_backward, m.max_speed_mps) == (0.5, 0.24, 4.0)
        assert (m.floor_mps, m.ceiling_mps, m.ceiling_reverse_mps) == (0.3, 1.02, 0.6)

    def test_bridge_config(self):
        from neoracer_ros2_driver import nav_bridge_node

        p = bridge_config()
        assert (p['floor_mps'], p['ceiling_mps'], p['ceiling_reverse_mps']) == (
            FLOOR,
            CEILING,
            CEILING_REVERSE,
        )
        assert p['ceiling_reverse_mps'] <= p['ceiling_mps']
        # The defaults in nav.py and nav_bridge_node.py are the file's values.
        m = nav.SpeedMap()
        limits = (m.floor_mps, m.ceiling_mps, m.ceiling_reverse_mps)
        assert limits == (FLOOR, CEILING, CEILING_REVERSE)
        assert {key: nav_bridge_node.DEFAULTS[key] for key in p} == p


class TestLaunch:
    @pytest.fixture(scope='class')
    def autonomy(self):
        # The launch imports launch_ros, so these run where ROS is installed.
        pytest.importorskip('launch_ros')
        return load_launch('autonomy')

    def test_localization_adds_nav2_and_the_bridge(self, autonomy):
        specs = autonomy.node_specs(
            'localization', 'amcl', 'room', '', str(CONFIG), nav_params='p.yaml'
        )
        names = [s['name'] for s in specs]
        assert names[-7:] == ['controller_server', 'planner_server', 'behavior_server',
                              'bt_navigator', 'lifecycle_manager_navigation',
                              'nav_bridge_node', 'nav_server_node']  # fmt: skip
        controller = next(s for s in specs if s['name'] == 'controller_server')
        assert controller['remappings'] == [('cmd_vel', '/nav/cmd_vel')]
        assert controller['parameters'] == ['p.yaml']
        navigator = next(s for s in specs if s['name'] == 'nav_server_node')
        assert navigator['package'] == 'neoracer_ros2_driver' and navigator['parameters'] == []

    def test_mapping_and_no_params_leave_nav2_out(self, autonomy):
        for mode, params in (('mapping', 'p.yaml'), ('localization', None)):
            specs = autonomy.node_specs(mode, 'amcl', 'room', '', str(CONFIG), nav_params=params)
            assert 'nav_bridge_node' not in [s['name'] for s in specs]

    def test_param_file_needs_a_steering_table(self, autonomy, tmp_path, monkeypatch):
        from neoracer_ros2_driver import steering

        monkeypatch.setattr(steering, 'load', lambda: None)
        assert autonomy.nav2_param_file(str(CONFIG), str(tmp_path)) is None
        monkeypatch.setattr(steering, 'load', lambda: TABLE)
        path = autonomy.nav2_param_file(str(CONFIG), str(tmp_path))
        assert Path(path).name.startswith('neoracer_nav2_')
        tree = yaml.safe_load(Path(path).read_text())
        assert tree['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'].endswith(
            'nav2_bt.xml'
        )
        navigator = tree['bt_navigator']['ros__parameters']
        assert navigator['default_nav_through_poses_bt_xml'].endswith('nav2_bt.xml')
        assert (
            tree['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius']
            == 0.625
        )


class TestCli:
    @pytest.fixture(scope='class')
    def cli(self):
        return load_script('neoracer_nav')

    @pytest.mark.parametrize(
        'state, text',
        [
            ('idle', 'no goal'),
            ('arrived', 'no goal'),
            ('running', 'Planner is driving'),
            ('paused', 'Planner is paused'),
            ('relocalizing', 'Planner is driving, localization lost'),
        ],
    )
    def test_status(self, cli, state, text):
        assert cli.describe({'state': state, 'name': 'Planner'}) == text

    def test_goal_needs_numbers(self, cli, capsys):
        assert cli.run_goal(None, float('nan'), 0.0, 0.0, True) == 2
        assert 'Not a goal' in capsys.readouterr().err

    def test_goal_endings_cover_the_runner(self, cli):
        from neoracer_ros2_driver import nav_runner

        assert set(cli.ENDINGS) == {'failed', 'stalled', 'stopped'}
        assert set(cli.NOTES) - {'running'} == set(nav_runner.SHARED)

    @pytest.fixture
    def goal(self, cli, monkeypatch):
        """Run a goal against views instead of the navigator; return (code, commands)."""
        import sys
        from types import SimpleNamespace

        def run(views, start=(True, ''), interrupt=False):
            owner = f'cli-{cli.os.getpid()}'
            base = {'owner': owner, 'left': None, 'message': '', 'state': 'running'}
            left = [{**base, **v} for v in views]
            said = []

            def spin(node, timeout_sec):
                if len(left) > 1:
                    left.pop(0)
                elif interrupt:
                    raise KeyboardInterrupt

            link = SimpleNamespace(alive=True, view=lambda: left[0])
            monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace(spin_once=spin))
            monkeypatch.setattr(cli, 'connect', lambda node: link)
            monkeypatch.setattr(
                cli, 'send', lambda n, lk, verb, **f: said.append((verb, f)) or start
            )
            return cli.run_goal(None, 1.0, 2.0, 90.0, True), said

        return run

    def test_goal_arrives(self, goal, capsys):
        code, said = goal([{}, {'state': 'relocalizing'}, {}, {'state': 'arrived'}])
        out = capsys.readouterr().out
        assert code == 0 and out.rstrip().endswith('Arrived.') and 'Localization lost.' in out
        fields = said[0][1]
        assert fields['name'] == 'racecar nav' and 'resumable' not in fields
        assert fields['mission']['waypoints'][0]['heading_deg'] == 90.0

    @pytest.mark.parametrize(
        'view, text',
        [
            ({'state': 'failed'}, 'Could not reach the goal.'),
            ({'state': 'stalled'}, 'Car stalled.'),
            ({'state': 'stopped', 'message': 'Web Teleop is driving.'}, 'Web Teleop is driving.'),
            ({'owner': 'planner'}, 'Stopped before the goal.'),
        ],
    )
    def test_goal_ends(self, goal, capsys, view, text):
        assert goal([{}, view])[0] == 1
        assert text in capsys.readouterr().out

    def test_goal_refused(self, goal, capsys):
        assert goal([{}], start=(False, 'Planner is driving.'))[0] == 1
        assert capsys.readouterr().err == 'Planner is driving.\n'
        assert goal([{}], start=(False, 'Load a map first.'))[0] == 2

    def test_ctrl_c_stops_only_its_own_goal(self, goal):
        code, said = goal([{}], interrupt=True)
        assert code == 130 and [verb for verb, _ in said] == ['start', 'stop']

    def test_parse(self, cli):
        args = cli.parse(['goal', '1.5', '-2', '90', '--no-wait'])
        assert (args.command, args.x, args.y, args.heading, args.no_wait) == (
            'goal',
            1.5,
            -2.0,
            90.0,
            True,
        )
        assert cli.parse(['cancel']).command == 'cancel'
        with pytest.raises(SystemExit):
            cli.parse(['goal', '1'])

    def test_move_is_along_the_heading(self, cli):
        assert cli.ahead_of(1.0, 2.0, 90.0, 3.0) == (pytest.approx(1.0), pytest.approx(5.0))
        assert cli.ahead_of(0.0, 0.0, 0.0, -2.0) == (pytest.approx(-2.0), pytest.approx(0.0))
        args = cli.parse(['move', '-1.5'])
        assert (args.command, args.dist) == ('move', -1.5)

    def test_mission_commands(self, cli, tmp_path, monkeypatch, capsys):
        args = cli.parse(['mission', 'run', 'loop'])
        assert (args.command, args.mission_command, args.name) == ('mission', 'run', 'loop')
        assert cli.parse(['mission', 'list', '--map', 'hall']).map == 'hall'
        with pytest.raises(SystemExit):
            cli.parse(['mission'])
        monkeypatch.setenv('RACECAR_MAP_ROOT', str(tmp_path))
        from neoracer_ros2_driver import missions

        missions.save('hall', 'loop', {'loops': 0, 'waypoints': [{'x': 1, 'y': 2}]})
        assert cli.main(['mission', 'list', '--map', 'hall']) == 0
        out = capsys.readouterr().out
        assert out.startswith('loop') and '1 waypoint ' in out and 'until Stop' in out
        monkeypatch.setattr(cli, 'loaded_map', lambda: '')
        assert cli.main(['mission', 'run', 'loop']) == 2

    def test_mission_run_starts_the_planner_through_sudo(self, cli, monkeypatch, capsys):
        # The Planner's unit starts through `sudo -n systemctl`, as every unit
        # on the NeoRacer (map_control.systemctl and the sudoers drop-in);
        # upstream's polkit rule has no counterpart here. The words printed
        # name the handset's mode switch.
        mc = load_script('map_control')
        started, posted = [], []
        monkeypatch.setattr(mc, 'systemctl', lambda *args: started.append(args))
        monkeypatch.setattr(cli, 'planner_answers', lambda: bool(started))
        monkeypatch.setattr(cli, 'loaded_map', lambda: 'hall')
        monkeypatch.setattr(
            cli, 'planner_post', lambda path, body: (posted.append((path, body)), (200, {}))[1]
        )
        assert cli.main(['mission', 'run', 'loop']) == 0
        assert started == [('start', 'neoracer-planner.service')]
        assert posted == [('api/run_saved', {'name': 'loop'})]
        out = capsys.readouterr().out
        assert out.startswith('Running loop. ') and cli.DRIVE in out and 'RB' not in out
        assert out.rstrip().endswith('Stop: racecar nav mission stop')
        monkeypatch.setattr(cli, 'planner_post', lambda path, body: (409, {'message': 'Busy.'}))
        assert cli.main(['mission', 'run', 'loop']) == 1
        assert capsys.readouterr().err.strip() == 'Busy.'

    def test_in_the_racecar_tool(self):
        text = (ROOT / 'scripts' / 'racecar-tool.sh').read_text()
        assert 'scripts/neoracer_nav.py' in text and 'nav <action>' in text
        assert 'mission list|run|stop' in text

    def test_the_driving_words_are_the_handsets(self, cli, goal, capsys):
        # The NeoRacer has no gamepad: the mode switch sentence stands where
        # upstream's text says to hold a button.
        goal([{}, {'state': 'arrived'}])
        out = capsys.readouterr().out
        assert cli.DRIVE in out and 'RB' not in out
        doc = ' '.join(cli.__doc__.split())
        assert cli.DRIVE in doc and 'RB' not in doc
        assert cli.DRIVE.startswith("Flip the handset's mode switch DOWN (autonomy)")


def test_behavior_tree_plans_again_for_a_new_goal():
    tree = ET.parse(ROOT / 'config' / 'nav2_bt.xml')
    pipeline = tree.find(".//PipelineSequence[@name='NavigateWithReplanning']")
    tags = [child.tag for child in pipeline]
    assert tags.index('GoalUpdatedController') < tags.index('RecoveryNode')
    assert pipeline.find('GoalUpdatedController//ComputePathToPose') is not None
    assert {'Spin', 'BackUp', 'DriveOnHeading'}.isdisjoint({e.tag for e in tree.iter()})


def test_behavior_tree_is_installed():
    text = (ROOT / 'setup.py').read_text()
    assert "glob('config/*.xml')" in text


def test_inflation_covers_the_padded_footprint():
    import math

    cfg = nav2_config()
    frames = yaml.safe_load((CONFIG / 'frames.yaml').read_text())
    for costmap in ('local_costmap', 'global_costmap'):
        p = cfg[costmap][costmap]['ros__parameters']
        radius = max(math.hypot(x, y) for x, y in nav.footprint(frames)) + p['footprint_padding']
        assert p['inflation_layer']['inflation_radius'] >= radius, costmap
        assert p['inflation_layer']['inflation_radius'] == 0.50
        # Nav2 pads each corner by footprint_padding in x and in y (padFootprint).
        pad = p['footprint_padding']
        padded = max(math.hypot(abs(x) + pad, abs(y) + pad) for x, y in nav.footprint(frames))
        assert p['inflation_layer']['inflation_radius'] >= padded, costmap
