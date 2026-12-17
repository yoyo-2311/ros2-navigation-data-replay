import math

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient


def is_free_cell(grid, x, y):
    origin = grid.info.origin
    q = origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    dx, dy = x - origin.position.x, y - origin.position.y
    resolution = grid.info.resolution
    if resolution <= 0 or not all(map(math.isfinite, (dx, dy, yaw, resolution))):
        return False
    col = math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / resolution)
    row = math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / resolution)
    if not (0 <= col < grid.info.width and 0 <= row < grid.info.height):
        return False
    return grid.data[row * grid.info.width + col] == 0


class GoalControl:
    def __init__(self, node):
        self.node = node
        action = node.declare_parameter('navigate_action', '/navigate_to_pose').value
        self.client = ActionClient(node, NavigateToPose, action)
        self.sending = False
        self.handle = None
        self.canceling = False
        self.distance_remaining = None
        self.notice = ''

    @property
    def busy(self):
        return self.sending or self.handle is not None

    def send(self, x, y, heading):
        if self.busy:
            return
        if not self.client.server_is_ready():
            self.notice = 'Nav2 action server unavailable.'
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.node.setting('map_frame')
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(heading / 2)
        goal.pose.pose.orientation.w = math.cos(heading / 2)
        self.sending = True
        self.notice = 'Sending goal…'
        future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        future.add_done_callback(lambda response: self.on_accept(response, goal.pose))

    def on_accept(self, future, pose):
        self.sending = False
        try:
            handle = future.result()
        except Exception as error:
            self.notice = f'Failed to send goal: {error}'
            return
        if not handle.accepted:
            self.notice = 'Nav2 rejected the goal.'
            return
        self.handle = handle
        self.node.goal = pose
        self.notice = 'Goal accepted.'
        handle.get_result_async().add_done_callback(self.on_result)

    def on_feedback(self, message):
        self.distance_remaining = message.feedback.distance_remaining

    def on_result(self, future):
        self.handle = None
        self.canceling = False
        self.distance_remaining = None
        try:
            status = future.result().status
        except Exception as error:
            self.notice = f'Failed to read goal result: {error}'
            return
        self.notice = {
            GoalStatus.STATUS_SUCCEEDED: 'Goal reached.',
            GoalStatus.STATUS_CANCELED: 'Goal canceled.',
            GoalStatus.STATUS_ABORTED: 'Navigation aborted.',
        }.get(status, 'Navigation ended.')

    def cancel(self):
        if self.handle is None or self.canceling:
            return
        self.canceling = True
        self.notice = 'Requesting cancellation…'
        self.handle.cancel_goal_async().add_done_callback(self.on_cancel)

    def on_cancel(self, future):
        if self.handle is None:
            return
        try:
            if future.result().goals_canceling:
                return
            self.notice = 'Nav2 did not accept cancellation.'
        except Exception as error:
            self.notice = f'Cancellation failed: {error}'
        self.canceling = False
