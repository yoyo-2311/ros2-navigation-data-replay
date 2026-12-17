# Adapted from the Edges For Training recorder starter.
import csv
import math
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import SetBool, Trigger


def quat_to_yaw(x, y, z, w):
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class PathRecorder(Node):
    def __init__(self):
        super().__init__('path_recorder')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('csv_file', '')
        self.declare_parameter('output_file', 'path.csv')
        sample_period = self.declare_parameter('sample_period', 0.1).value
        if not math.isfinite(sample_period) or sample_period <= 0:
            raise ValueError('sample_period must be finite and positive')
        self.declare_parameter('sample_hz', 1.0 / sample_period)
        self.declare_parameter('min_dist', 0.0)
        self.declare_parameter('autostart', True)
        filename = self.get_parameter('csv_file').value or self.get_parameter('output_file').value
        self.output = Path(filename).expanduser().resolve()
        sample_hz = self.get_parameter('sample_hz').value
        self.min_dist = self.get_parameter('min_dist').value
        if not math.isfinite(sample_hz) or sample_hz <= 0:
            raise ValueError('sample_hz must be finite and positive')
        if not math.isfinite(self.min_dist) or self.min_dist < 0:
            raise ValueError('min_dist must be finite and nonnegative')
        self.stream = None
        self.writer = None
        self.latest = None
        self.start_stamp = None
        self.last_stamp = None
        self.last_position = None
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.odom_cb, qos_profile_sensor_data)
        self.create_timer(1.0 / sample_hz, self.timer_cb)
        self.create_service(SetBool, '~/set_recording', self.set_recording)
        self.create_service(Trigger, '~/recording_status', self.recording_status)
        if self.get_parameter('autostart').value:
            self.start()

    def odom_cb(self, message):
        self.latest = message

    def start(self):
        if self.stream is not None:
            return
        self.output.parent.mkdir(parents=True, exist_ok=True)
        stream = self.output.open('w', newline='', encoding='utf-8')
        writer = csv.writer(stream)
        try:
            writer.writerow(['t_sec', 'x_m', 'y_m', 'yaw_rad'])
            stream.flush()
        except OSError:
            stream.close()
            raise
        self.stream, self.writer = stream, writer
        self.latest = None
        self.start_stamp = self.last_stamp = self.last_position = None
        self.get_logger().info(f'Recording to {self.output}')

    def stop(self):
        if self.stream is not None:
            stream = self.stream
            self.stream = self.writer = None
            stream.close()

    def set_recording(self, request, response):
        try:
            if request.data:
                self.start()
            else:
                self.stop()
            response.success = True
            response.message = str(self.output)
        except OSError as error:
            response.message = str(error)
        return response

    def recording_status(self, _request, response):
        response.success = self.stream is not None
        response.message = str(self.output)
        return response

    def timer_cb(self):
        if self.writer is None or self.latest is None:
            return
        stamp = self.latest.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self.last_stamp is not None and stamp_ns <= self.last_stamp:
            return
        pose = self.latest.pose.pose
        q = pose.orientation
        x, y = pose.position.x, pose.position.y
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        if not all(map(math.isfinite, (x, y, yaw))):
            return
        if self.last_position is not None:
            last_x, last_y = self.last_position
            if math.hypot(x - last_x, y - last_y) < self.min_dist:
                return
        if self.start_stamp is None:
            self.start_stamp = stamp_ns
        elapsed = (stamp_ns - self.start_stamp) / 1e9
        try:
            self.writer.writerow([elapsed, x, y, yaw])
            self.stream.flush()
            self.last_stamp = stamp_ns
            self.last_position = (x, y)
        except OSError as error:
            self.get_logger().error(f'Could not write {self.output}: {error}')
            self.stop()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = PathRecorder()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            node.stop()
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
