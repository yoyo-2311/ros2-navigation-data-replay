from collections import deque
import math
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def yaw(quaternion):
    q = quaternion
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


class Telemetry(Node):
    def __init__(self):
        super().__init__('navigation_dashboard')
        defaults = {
            'cmd_topic': '/cmd_vel', 'stamped_commands': False,
            'odom_topic': '/odom', 'plan_topic': '/plan', 'map_topic': '/map',
            'goal_topic': '/goal_pose', 'status_topic': '/navigate_to_pose/_action/status',
            'map_frame': 'map', 'base_frame': 'base_footprint', 'recorder_node': '/path_recorder',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.map = None
        self.plan = None
        self.goal = None
        self.map_pose = None
        self.command = None
        self.measured = None
        self.updated = {}
        self.trail = deque(maxlen=12000)
        self.distance = 0.0
        self.previous_odom = None
        self.state = GoalStatus.STATUS_UNKNOWN
        self.goal_id = None
        self.navigation_started = None
        self.elapsed = 0.0
        self.recording = None
        self.recording_request = None
        self.status_request = None
        self.notice = ''
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        command_type = TwistStamped if self.setting('stamped_commands') else Twist
        self.create_subscription(command_type, self.setting('cmd_topic'), self.on_command,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, self.setting('odom_topic'), self.on_odometry,
                                 qos_profile_sensor_data)
        self.create_subscription(Path, self.setting('plan_topic'), self.on_plan, 10)
        self.create_subscription(OccupancyGrid, self.setting('map_topic'), self.on_map, retained)
        self.create_subscription(PoseStamped, self.setting('goal_topic'), self.on_goal, 10)
        self.create_subscription(GoalStatusArray, self.setting('status_topic'), self.on_status, retained)
        recorder = self.setting('recorder_node').rstrip('/')
        self.record_control = self.create_client(SetBool, f'{recorder}/set_recording')
        self.record_status = self.create_client(Trigger, f'{recorder}/recording_status')
        self.create_timer(0.1, self.update_map_pose, clock=self.get_clock())

    def setting(self, name):
        return self.get_parameter(name).value

    def on_command(self, message):
        twist = message.twist if isinstance(message, TwistStamped) else message
        self.command = twist.linear.x, twist.angular.z
        self.updated['cmd'] = time.monotonic()

    def on_odometry(self, message):
        twist = message.twist.twist
        self.measured = twist.linear.x, twist.angular.z
        point = message.pose.pose.position
        position = point.x, point.y
        if self.previous_odom is not None:
            self.distance += math.dist(position, self.previous_odom)
        self.previous_odom = position
        self.updated['odom'] = time.monotonic()

    def on_map(self, message):
        self.map = message
        self.updated['map'] = time.monotonic()

    def on_plan(self, message):
        self.plan = message
        self.updated['plan'] = time.monotonic()

    def on_goal(self, message):
        if message.header.frame_id == self.setting('map_frame'):
            self.goal = message

    def on_status(self, message):
        if not message.status_list:
            return
        status = max(message.status_list, key=lambda entry: (
            entry.goal_info.stamp.sec, entry.goal_info.stamp.nanosec))
        goal_id = bytes(status.goal_info.goal_id.uuid)
        if goal_id != self.goal_id:
            self.goal_id = goal_id
            self.navigation_started = self.get_clock().now()
            self.elapsed = 0.0
        if status.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                             GoalStatus.STATUS_CANCELING):
            self.elapsed = (self.get_clock().now() - self.navigation_started).nanoseconds / 1e9
        elif self.state in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                            GoalStatus.STATUS_CANCELING):
            self.elapsed = (self.get_clock().now() - self.navigation_started).nanoseconds / 1e9
            self.goal = self.plan = None
        self.state = status.status

    def update_map_pose(self):
        try:
            pose = self.tf.lookup_transform(
                self.setting('map_frame'), self.setting('base_frame'), Time())
        except TransformException:
            return
        t = pose.transform.translation
        self.map_pose = t.x, t.y, yaw(pose.transform.rotation)
        self.updated['TF'] = time.monotonic()
        if not self.trail or math.dist(self.trail[-1], (t.x, t.y)) >= 0.02:
            self.trail.append((t.x, t.y))

    def set_recording(self, enabled):
        if not self.record_control.service_is_ready():
            self.notice = 'Path recorder unavailable'
        elif self.recording_request is None:
            self.recording_request = self.record_control.call_async(SetBool.Request(data=enabled))

    def poll_recorder(self):
        if self.recording_request is not None:
            if self.recording_request.done():
                try:
                    result = self.recording_request.result()
                    self.notice = result.message
                except Exception as error:
                    self.notice = str(error)
                self.recording_request = None
            return
        if not self.record_status.service_is_ready():
            self.recording = None
        elif self.status_request is None:
            self.status_request = self.record_status.call_async(Trigger.Request())
        elif self.status_request.done():
            try:
                self.recording = self.status_request.result().success
            except Exception as error:
                self.notice = str(error)
                self.recording = None
            self.status_request = None

    def age(self, stream):
        stamp = self.updated.get(stream)
        return time.monotonic() - stamp if stamp is not None else math.inf

    def goal_position(self):
        if self.state not in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
            return None
        goal = self.goal
        if goal is None and self.plan is not None and self.plan.poses:
            if self.plan.header.frame_id == self.setting('map_frame'):
                goal = self.plan.poses[-1]
        if goal is not None:
            return goal.pose.position.x, goal.pose.position.y

    def navigation_time(self):
        if self.navigation_started is not None and self.state in (
            GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING,
        ):
            return (self.get_clock().now() - self.navigation_started).nanoseconds / 1e9
        return self.elapsed
