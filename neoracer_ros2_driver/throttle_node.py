"""
Throttle: clamps /mux_out to [-1, 1] and scales by per-direction caps onto /motor.

Single source of truth for actuator caps. +speed = forward, +steering = left.
The controller maps /motor to the firmware's m/s and degrees (max_speed_mps,
max_steering_angle_deg in controller.yaml), and the ESP32's speed loop holds
the m/s it is sent, with no floor. While /autonomy/status reports mode
'mapping', speed is also clipped to mapping_speed_cap and steering to
mapping_steering_cap (1.0, off, by default). The caps lift when the status
reports another mode. With nothing publishing /autonomy/status, the mapping
caps stay off. speed_cap clips speed for every source at all times (1.0, off,
by default); the lowest active cap wins. A NaN or infinite speed or steering
reads as 0, each field on its own, so a bad command stops the car in place of
driving it at full speed. The steering trim lives in the ESP32 firmware
(`trim set`), not here.
"""

import math

from ackermann_msgs.msg import AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticStatus
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from .limits import clamp, finite
from .spin import spin


def scale_speed(speed: float, max_fwd: float, max_back: float) -> float:
    speed = clamp(finite(speed))
    return speed * (max_fwd if speed >= 0 else max_back)


def cap_speed(speed: float, cap: float) -> float:
    """Clip speed to [-cap, cap]; a smaller command passes unchanged."""
    return max(-cap, min(cap, speed))


def status_mode(msg: DiagnosticStatus) -> str:
    return next((kv.value for kv in msg.values if kv.key == 'mode'), '')


def scale_steering(angle: float, max_steer: float, cap: float = 1.0) -> float:
    steer = clamp(finite(angle)) * max_steer
    return max(-cap, min(cap, steer))


class ThrottleNode(Node):
    def __init__(self) -> None:
        super().__init__('throttle_node')

        # Conservative fallbacks for a missing YAML; throttle.yaml ships 1.0.
        self.declare_parameter('max_speed_forward', 0.17)
        self.declare_parameter('max_speed_backward', 0.24)
        self.declare_parameter('max_steering', 0.625)
        self.declare_parameter('mapping_speed_cap', 0.083)
        self.declare_parameter('mapping_steering_cap', 1.0)
        self.declare_parameter('speed_cap', 1.0)

        self._max_fwd = self._positive_param('max_speed_forward', 0.17)
        self._max_back = self._positive_param('max_speed_backward', 0.24)
        self._max_steer = self._positive_param('max_steering', 0.625)
        self._mapping_cap = self._positive_param('mapping_speed_cap', 0.083)
        self._mapping_steer = self._positive_param('mapping_steering_cap', 1.0)
        self._speed_cap = self._positive_param('speed_cap', 1.0)
        self._mapping = False

        qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self._pub = self.create_publisher(AckermannDriveStamped, '/motor', qos)
        self.create_subscription(AckermannDriveStamped, '/mux_out', self._drive_cb, qos)
        latched = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(DiagnosticStatus, '/autonomy/status', self._status_cb, latched)

        self.get_logger().info(
            f'Throttle ready: max_fwd={self._max_fwd}, max_back={self._max_back}, '
            f'max_steer={self._max_steer}, mapping_speed_cap={self._mapping_cap:g}, '
            f'mapping_steering_cap={self._mapping_steer:g}, speed_cap={self._speed_cap:g} '
            '(fractions of /motor, which the controller maps to m/s and degrees)'
        )

    def _positive_param(self, name: str, default: float) -> float:
        """
        Return a cap or scale parameter, or its default when it is not a finite number above 0.

        A negative cap would turn every command, a stop included, into the
        positive cap; a cap of 0 would hold the car still; a NaN cap would
        turn every command into NaN, which the controller reads as a stop;
        an infinite cap is no cap. A NaN scale would turn every command, a
        stop included, into NaN, which cap_speed() turns into the cap.
        """
        value = float(self.get_parameter(name).value)
        if math.isfinite(value) and value > 0.0:
            return value
        self.get_logger().error(
            f'{name} must be a finite number above 0, got {value:g}; using {default:g}'
        )
        return default

    def _drive_cb(self, msg: AckermannDriveStamped) -> None:
        out = AckermannDriveStamped()
        out.header = msg.header
        out.drive.speed = cap_speed(
            scale_speed(msg.drive.speed, self._max_fwd, self._max_back), self._speed_cap
        )
        if self._mapping:
            out.drive.speed = cap_speed(out.drive.speed, self._mapping_cap)
        out.drive.steering_angle = scale_steering(
            msg.drive.steering_angle,
            self._max_steer,
            self._mapping_steer if self._mapping else 1.0,
        )
        self._pub.publish(out)

    def _status_cb(self, msg: DiagnosticStatus) -> None:
        mapping = status_mode(msg) == 'mapping'
        if mapping != self._mapping:
            self.get_logger().info(
                f'Mapping caps (speed {self._mapping_cap:g}, steering {self._mapping_steer:g}) '
                + ('on' if mapping else 'off')
            )
        self._mapping = mapping


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ThrottleNode()
    try:
        spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
