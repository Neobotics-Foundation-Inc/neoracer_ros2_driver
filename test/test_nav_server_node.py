"""
nav_server_node.py against a stand-in Nav2: commands in, goals out, the lease held.

Upstream tests the runner and the link on their own. These tests run the node
with the off-car rclpy and a navigate_to_pose server that ends each goal when
the test says so. They run on the car too, where the real rclpy is installed,
in a ROS domain of their own, away from the car's running nodes.
"""

import json
import time

from neoracer_ros2_driver import drive_lease, missions, nav_link
import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs.action')

MISSION = missions.parse(
    {'waypoints': [{'x': 1.0, 'y': 0.0, 'heading_deg': 0.0, 'speed_mps': 0.5}]}
)


class FakeNav2:
    """A navigate_to_pose server that keeps every goal until end() is called."""

    def __init__(self, node):
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionServer, CancelResponse

        self._type = NavigateToPose
        self.goals = []
        self._server = ActionServer(
            node,
            NavigateToPose,
            'navigate_to_pose',
            lambda handle: NavigateToPose.Result(),
            handle_accepted_callback=self.goals.append,
            cancel_callback=lambda handle: CancelResponse.ACCEPT,
        )

    def feedback(self, left: float, recoveries: int = 0) -> None:
        fb = self._type.Feedback()
        fb.distance_remaining = left
        fb.number_of_recoveries = recoveries
        self.goals[-1].publish_feedback(fb)

    def end(self, how: str) -> None:
        """Finish the last goal: 'succeed', 'abort' or 'canceled'."""

        def execute(handle):
            getattr(handle, how)()
            return self._type.Result()

        self.goals[-1].execute(execute)


class Car:
    """The rest of the car: localization, the pose, a stall report and a NavLink."""

    def __init__(self, node, executor):
        from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav2_msgs.msg import SpeedLimit
        from neoracer_ros2_driver.qos import LATCHED
        from std_msgs.msg import String

        self._node, self._executor = node, executor
        self._kv, self._status, self._pose_msg = (
            KeyValue,
            DiagnosticStatus,
            PoseWithCovarianceStamped,
        )
        self._status_pub = node.create_publisher(DiagnosticStatus, '/autonomy/status', LATCHED)
        self._stall_pub = node.create_publisher(DiagnosticStatus, '/pit/stall', LATCHED)
        self._pose_pub = node.create_publisher(PoseWithCovarianceStamped, '/autonomy/pose', 10)
        self.states: list[dict] = []
        self.limits: list[float] = []
        node.create_subscription(
            SpeedLimit, '/speed_limit', lambda m: self.limits.append(m.speed_limit), 1
        )
        self.link = nav_link.NavLink(node)
        node.create_subscription(
            String, nav_link.STATE_TOPIC, lambda m: self.states.append(json.loads(m.data)), LATCHED
        )

    def spin(self, sec: float) -> None:
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self._executor.spin_once(timeout_sec=0.02)

    def until(self, test, sec: float = 2.0) -> None:
        end = time.monotonic() + sec
        while not test() and time.monotonic() < end:
            self._executor.spin_once(timeout_sec=0.02)
        assert test()

    def localized(self, yes: bool = True) -> None:
        msg = self._status()
        msg.values = [
            self._kv(key='mode', value='localization'),
            self._kv(key='localized', value='true' if yes else 'false'),
        ]
        self._status_pub.publish(msg)

    def stalled(self, yes: bool) -> None:
        msg = self._status()
        msg.values = [self._kv(key='state', value='1' if yes else '0')]
        self._stall_pub.publish(msg)

    def at(self, x: float, y: float = 0.0) -> None:
        msg = self._pose_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.w = 1.0
        self._pose_pub.publish(msg)

    def command(self, verb: str, **fields):
        return self.link.command(
            verb, lambda sec: self._executor.spin_once(timeout_sec=sec), **fields
        )

    def start(self, owner: str = 'cli-1'):
        return self.command('start', owner=owner, name='racecar nav', mission=MISSION)


@pytest.fixture
def ros(tmp_path, monkeypatch):
    from rclpy.executors import SingleThreadedExecutor

    monkeypatch.setenv(drive_lease.FOLDER_ENV, str(tmp_path))
    # Away from a running car: its navigator, Nav2 and throttle node read these topics.
    monkeypatch.setenv('ROS_DOMAIN_ID', '92')
    rclpy.init()
    executor = SingleThreadedExecutor()
    try:
        yield executor
    finally:
        executor.shutdown()
        rclpy.try_shutdown()


@pytest.fixture
def navigator(ros):
    from neoracer_ros2_driver.nav_server_node import NavServerNode

    node = NavServerNode()
    ros.add_node(node)
    yield node
    node.destroy_node()


@pytest.fixture
def car(ros, navigator):
    node = rclpy.create_node('the_rest')
    ros.add_node(node)
    car = Car(node, ros)
    car.localized()
    car.at(0.0)
    car.until(lambda: car.link.alive)
    yield car
    node.destroy_node()


@pytest.fixture
def nav2(ros, car):
    node = rclpy.create_node('fake_nav2')
    ros.add_node(node)
    fake = FakeNav2(node)
    car.until(lambda: car.link.view()['ready'])
    yield fake
    node.destroy_node()


def test_state_is_published_idle_and_not_ready_without_nav2(car):
    car.spin(0.6)
    assert len(car.states) >= 2  # five a second
    view = car.link.view()
    assert view['state'] == 'idle' and not view['ready'] and not view['stalled']
    assert car.start() == (False, 'Load a map first.')


def test_a_goal_goes_to_nav2_and_arrives(car, nav2):
    assert car.start() == (True, '')
    car.until(lambda: len(nav2.goals) == 1)
    goal = nav2.goals[0].request.pose
    assert goal.header.frame_id == 'map' and goal.pose.position.x == pytest.approx(1.0)
    found = drive_lease.holder()
    assert found is not None and (found.owner, found.name) == ('nav', 'racecar nav')
    assert car.link.view()['state'] == 'running' and car.link.view()['owner'] == 'cli-1'
    assert car.limits[:1] == [0.5]
    nav2.feedback(0.4, 1)
    car.until(lambda: car.link.view()['left'] == 0.4)
    assert car.link.view()['recoveries'] == 1
    car.at(1.0)
    car.spin(0.2)
    nav2.end('succeed')
    car.until(lambda: car.link.view()['state'] == 'arrived')
    car.until(lambda: drive_lease.holder() is None)
    assert car.limits[-1] == 0.0
    assert car.link.view()['visited'] == [0]


def test_a_cancel_from_outside_reaches_the_goal_and_ends_the_run(car, nav2):
    from action_msgs.srv import CancelGoal

    assert car.start() == (True, '')
    car.until(lambda: len(nav2.goals) == 1)
    # racecar nav cancel sends this after its stop: a zero goal id cancels every goal.
    client = car._node.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
    assert client.wait_for_service(timeout_sec=1.0)
    future = client.call_async(CancelGoal.Request())
    car.until(future.done)
    assert len(future.result().goals_canceling) == 1
    assert nav2.goals[0].is_cancel_requested
    nav2.end('canceled')
    car.until(lambda: car.link.view()['state'] == 'stopped')
    car.until(lambda: drive_lease.holder() is None)


def test_a_stop_command_cancels_the_goal(car, nav2):
    assert car.start() == (True, '')
    car.until(lambda: len(nav2.goals) == 1)
    assert car.command('stop') == (True, '')
    car.until(lambda: nav2.goals[0].is_cancel_requested)
    assert car.link.view()['state'] == 'stopped'
    assert not car.link.underway()


def test_a_start_is_refused_while_something_else_drives(car, nav2, tmp_path):
    other = drive_lease.DriveLease('webteleop', 'Web Teleop', tmp_path)
    assert other.take()
    assert car.start() == (False, 'Web Teleop is driving.')
    other.release()
    car.localized(False)
    car.spin(0.1)
    assert car.start() == (False, 'Wait until the car is localized.')
    car.localized(True)
    car.stalled(True)
    car.spin(0.1)
    # Upstream's stall report. Nothing publishes it on the NeoRacer.
    assert car.start() == (False, 'Car stalled.')
    car.stalled(False)
    car.spin(0.1)
    assert car.start() == (True, '')
    assert car.start('cli-2') == (False, 'racecar nav is driving.')


def test_destroying_the_node_releases_the_lease(ros, car, nav2, navigator):
    assert car.start() == (True, '')
    car.until(lambda: drive_lease.holder() is not None)
    navigator.destroy_node()
    assert drive_lease.holder() is None
