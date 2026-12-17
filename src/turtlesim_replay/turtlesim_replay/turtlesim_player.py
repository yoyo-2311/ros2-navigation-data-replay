# Adapted from the Edges For Training Turtlesim player starter.
import csv
from dataclasses import dataclass
import math
from pathlib import Path

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
from turtlesim.srv import SetPen, TeleportAbsolute


@dataclass(frozen=True)
class Sample:
    time: float
    x: float
    y: float
    yaw: float


def load_path(filename, skip):
    if not math.isfinite(skip) or skip < 0:
        raise ValueError('The skipped interval must be finite and nonnegative.')
    with Path(filename).expanduser().open(newline='', encoding='utf-8-sig') as stream:
        reader = csv.DictReader(stream)
        columns = set(reader.fieldnames or [])
        time_column = 't_sec' if 't_sec' in columns else 'time_s'
        if not {time_column, 'x_m', 'y_m', 'yaw_rad'} <= columns:
            raise ValueError('Expected t_sec (or time_s), x_m, y_m and yaw_rad columns.')
        samples = []
        for row in reader:
            try:
                samples.append(Sample(*(float(row[key]) for key in (
                    time_column, 'x_m', 'y_m', 'yaw_rad'))))
            except (TypeError, ValueError) as error:
                raise ValueError(f'Invalid trajectory sample on line {reader.line_num}.') from error
    if any(not all(map(math.isfinite, (s.time, s.x, s.y, s.yaw))) for s in samples):
        raise ValueError('The CSV contains a non-finite trajectory sample.')
    if not samples or any(a.time >= b.time for a, b in zip(samples, samples[1:])):
        raise ValueError('The CSV must contain strictly increasing timestamps.')
    retained = [s for s in samples if s.time >= skip]
    if len(retained) < 2:
        raise ValueError('The CSV must have at least two samples after the skipped interval.')
    min_x, max_x = min(s.x for s in retained), max(s.x for s in retained)
    min_y, max_y = min(s.y for s in retained), max(s.y for s in retained)
    scale = min(1.0, 9.0 / max(max_x - min_x, max_y - min_y, 0.01))
    center_x, center_y = (min_x + max_x) / 2, (min_y + max_y) / 2
    return [Sample(s.time - retained[0].time, 5.5 + (s.x - center_x) * scale,
                   5.5 + (s.y - center_y) * scale, s.yaw) for s in retained]


def angle_error(target, current):
    return math.remainder(target - current, 2 * math.pi)


class TurtlesimPlayer(Node):
    def __init__(self):
        super().__init__('turtlesim_player')
        self.declare_parameter('input_file', 'path.csv')
        self.declare_parameter('skip_seconds', 5.0)
        self.declare_parameter('csv_file', '')
        self.declare_parameter('skip_first_sec', self.get_parameter('skip_seconds').value)
        self.declare_parameter('startup_delay', 5.0)
        filename = self.get_parameter('csv_file').value or self.get_parameter('input_file').value
        self.path = load_path(filename, self.get_parameter('skip_first_sec').value)
        self.delay = self.get_parameter('startup_delay').value
        if not math.isfinite(self.delay) or self.delay < 0:
            raise ValueError('The startup delay must be finite and nonnegative.')
        self.publisher = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.create_subscription(Pose, '/turtle1/pose', self.on_pose, 10)
        self.teleport = self.create_client(TeleportAbsolute, '/turtle1/teleport_absolute')
        self.pen = self.create_client(SetPen, '/turtle1/set_pen')
        self.pose = None
        self.started = None
        self.index = 1
        self.timer = self.create_timer(1.0 / 30.0, self.tick)
        self.phase = 'waiting'
        self.pending = None

    def on_pose(self, message):
        self.pose = message

    def prepare(self):
        if self.phase == 'waiting' and self.pen.service_is_ready() and self.teleport.service_is_ready():
            self.pending = self.pen.call_async(SetPen.Request(off=1))
            self.phase = 'pen_off'
        elif self.pending is not None and self.pending.done():
            self.pending.result()
            if self.phase == 'pen_off':
                start = self.path[0]
                self.pending = self.teleport.call_async(
                    TeleportAbsolute.Request(x=start.x, y=start.y, theta=start.yaw))
                self.phase = 'teleporting'
            elif self.phase == 'teleporting':
                self.pending = self.pen.call_async(SetPen.Request(r=25, g=210, b=170, width=3))
                self.phase = 'pen_on'
            elif self.phase == 'pen_on':
                self.started = self.get_clock().now()
                self.phase = 'playing'
                self.pending = None

    def tick(self):
        if self.phase != 'playing':
            self.prepare()
            return
        elapsed = (self.get_clock().now() - self.started).nanoseconds / 1e9 - self.delay
        if elapsed < 0 or self.pose is None:
            return
        target = self.path[self.index]
        # Visit waypoints in order, even if the simulated turtle falls behind the recording.
        while self.index < len(self.path) - 1 and target.time <= elapsed:
            if math.hypot(target.x - self.pose.x, target.y - self.pose.y) >= 0.15:
                break
            self.index += 1
            target = self.path[self.index]
        dx, dy = target.x - self.pose.x, target.y - self.pose.y
        distance = math.hypot(dx, dy)
        command = Twist()
        if target.time <= elapsed and distance > 0.04:
            turn = angle_error(math.atan2(dy, dx), self.pose.theta)
            command.linear.x = min(2.0, 3.0 * distance) * max(0.0, math.cos(turn))
            command.angular.z = max(-4.0, min(4.0, 4.0 * turn))
        elif elapsed >= self.path[-1].time:
            turn = angle_error(target.yaw, self.pose.theta)
            command.angular.z = max(-2.0, min(2.0, 3.0 * turn))
            if abs(turn) < 0.04:
                command.angular.z = 0.0
                self.timer.cancel()
                self.get_logger().info('Replay finished.')
        self.publisher.publish(command)


def main(args=None):
    rclpy.init(args=args)
    try:
        try:
            node = TurtlesimPlayer()
        except (OSError, ValueError, KeyError) as error:
            raise SystemExit(f'Cannot replay path: {error}') from error
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            if rclpy.ok():
                node.publisher.publish(Twist())
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
