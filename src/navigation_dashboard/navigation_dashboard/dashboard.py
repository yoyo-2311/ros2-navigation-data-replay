from collections import deque
import csv
import math
import signal
import sys
import time

from action_msgs.msg import GoalStatus
from matplotlib.backends.backend_qtagg import NavigationToolbar2QT
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure
from PyQt5 import QtCore, QtWidgets
import rclpy
from rclpy.executors import SingleThreadedExecutor

from .goal_control import GoalControl, is_free_cell
from .map_view import MapView
from .telemetry import Telemetry


STATES = {
    GoalStatus.STATUS_UNKNOWN: 'Idle', GoalStatus.STATUS_ACCEPTED: 'Accepted',
    GoalStatus.STATUS_EXECUTING: 'Navigating', GoalStatus.STATUS_CANCELING: 'Canceling',
    GoalStatus.STATUS_SUCCEEDED: 'Reached', GoalStatus.STATUS_CANCELED: 'Canceled',
    GoalStatus.STATUS_ABORTED: 'Aborted',
}


class MotionPlots(FigureCanvasQTAgg):
    columns = ('time_s', 'command_m_s', 'measured_m_s', 'command_rad_s',
               'measured_rad_s', 'map_x_m')

    def __init__(self):
        super().__init__(Figure(layout='constrained'))
        self.axes = self.figure.subplots(3, 1, sharex=True)
        self.lines = []
        for axis, title, units, labels in zip(
            self.axes, ('Linear velocity', 'Angular velocity', 'Position on map'),
            ('m/s', 'rad/s', 'm'), (('Commanded', 'Measured'), ('Commanded', 'Measured'), ('Map x',)),
        ):
            axis.set_title(title, loc='left', fontsize=10)
            axis.set_ylabel(units)
            axis.grid(alpha=0.2)
            self.lines.extend(axis.plot([], [], label=label)[0] for label in labels)
            axis.legend(loc='upper right', fontsize=8)
        self.axes[-1].set_xlabel('Time (s)')
        self.samples = deque(maxlen=1800)
        self.started = time.monotonic()

    def add(self, telemetry):
        missing = (math.nan, math.nan)
        command = telemetry.command if telemetry.age('cmd') < 2 else missing
        measured = telemetry.measured if telemetry.age('odom') < 2 else missing
        x = telemetry.map_pose[0] if telemetry.age('TF') < 2 else math.nan
        self.samples.append((time.monotonic() - self.started,
                             command[0], measured[0], command[1], measured[1], x))

    def visible_samples(self, window):
        if not self.samples:
            return []
        cutoff = self.samples[-1][0] - window
        return [sample for sample in self.samples if sample[0] >= cutoff]

    def refresh(self, window):
        samples = self.visible_samples(window)
        columns = list(zip(*samples)) if samples else [()] * len(self.columns)
        for line, data in zip(self.lines, columns[1:]):
            line.set_data(columns[0], data)
        for axis in self.axes:
            axis.relim()
            axis.autoscale_view(scalex=False)
        right = max(window, samples[-1][0]) if samples else window
        self.axes[-1].set_xlim(right - window, right)
        self.draw_idle()


class Dashboard(QtWidgets.QMainWindow):
    def __init__(self, telemetry, executor):
        super().__init__()
        self.telemetry = telemetry
        self.executor = executor
        self.goals = GoalControl(telemetry)
        self.setWindowTitle('Edges Academy Navigation')
        self.resize(1280, 800)
        self.map_view = MapView()
        self.plots = MotionPlots()
        self.status = QtWidgets.QLabel()
        self.connections = QtWidgets.QLabel()
        self.goal_feedback = QtWidgets.QLabel()
        self.pick_goal = QtWidgets.QPushButton('Choose goal on map')
        self.pick_goal.setCheckable(True)
        self.pick_goal.toggled.connect(self.update_goal_prompt)
        self.cancel_goal = QtWidgets.QPushButton('Cancel goal')
        self.cancel_goal.setEnabled(False)
        self.cancel_goal.clicked.connect(self.goals.cancel)
        self.map_view.mpl_connect('button_press_event', self.on_map_click)
        self.window = QtWidgets.QComboBox()
        self.window.addItems(['15 s', '30 s', '60 s', '120 s'])
        self.window.setCurrentIndex(1)
        self.pause = QtWidgets.QPushButton('Pause plots')
        self.pause.setCheckable(True)
        self.pause.toggled.connect(lambda value: self.pause.setText('Resume plots' if value else 'Pause plots'))

        controls = QtWidgets.QHBoxLayout()
        for label, handler in (
            ('Start recording', lambda: telemetry.set_recording(True)),
            ('Stop recording', lambda: telemetry.set_recording(False)),
            ('Clear history', self.clear), ('Export CSV', self.export_csv),
            ('Save plots', self.export_plots),
        ):
            button = QtWidgets.QPushButton(label)
            button.clicked.connect(handler)
            controls.addWidget(button)
        controls.addStretch()
        controls.addWidget(self.pause)
        controls.addWidget(self.window)

        map_panel = QtWidgets.QWidget()
        map_layout = QtWidgets.QVBoxLayout(map_panel)
        self.map_toolbar = NavigationToolbar2QT(self.map_view, map_panel)
        map_controls = QtWidgets.QHBoxLayout()
        map_controls.addWidget(self.map_toolbar, 1)
        map_controls.addWidget(self.pick_goal)
        map_controls.addWidget(self.cancel_goal)
        map_layout.addLayout(map_controls)
        map_layout.addWidget(self.goal_feedback)
        map_layout.addWidget(self.map_view)
        splitter = QtWidgets.QSplitter()
        splitter.addWidget(map_panel)
        splitter.addWidget(self.plots)
        splitter.setSizes([720, 560])
        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.addWidget(self.status)
        layout.addWidget(self.connections)
        layout.addWidget(splitter, 1)
        layout.addLayout(controls)
        self.setCentralWidget(central)

        self.ros_timer = QtCore.QTimer(self)
        self.ros_timer.timeout.connect(self.spin)
        self.ros_timer.start(15)
        self.view_timer = QtCore.QTimer(self)
        self.view_timer.timeout.connect(self.refresh)
        self.view_timer.start(200)

    def update_goal_prompt(self, enabled):
        self.goals.notice = 'Click a free cell on the map.' if enabled else ''

    def on_map_click(self, event):
        if (not self.pick_goal.isChecked() or self.map_toolbar.mode
                or event.button != 1 or event.inaxes is not self.map_view.axes
                or event.xdata is None or event.ydata is None):
            return
        ros = self.telemetry
        grid = ros.map
        if grid is None or grid.header.frame_id != ros.setting('map_frame'):
            self.goals.notice = 'Waiting for an occupancy grid in the configured map frame.'
            return
        x, y = event.xdata, event.ydata
        if not is_free_cell(grid, x, y):
            self.goals.notice = 'Choose a free cell inside the map.'
            return
        if ros.map_pose is None or ros.age('TF') >= 2:
            self.goals.notice = 'Waiting for a recent localized robot pose.'
            return
        heading, confirmed = QtWidgets.QInputDialog.getDouble(
            self, 'Confirm navigation goal',
            f'Send goal to ({x:.2f}, {y:.2f}) m. Set heading (degrees from map +X):',
            math.degrees(ros.map_pose[2]), -180.0, 180.0, 1,
        )
        if not confirmed:
            return
        if (ros.map is None or ros.map.header.frame_id != ros.setting('map_frame')
                or not is_free_cell(ros.map, x, y) or ros.age('TF') >= 2):
            self.goals.notice = 'Map or localization changed. Choose the goal again.'
            return
        self.pick_goal.setChecked(False)
        self.goals.send(x, y, math.radians(heading))

    def spin(self):
        if not rclpy.ok():
            self.close()
            return
        for _ in range(6):
            self.executor.spin_once(timeout_sec=0)

    def window_seconds(self):
        return int(self.window.currentText().split()[0])

    def refresh(self):
        ros = self.telemetry
        ros.poll_recorder()
        self.pick_goal.setEnabled(not self.goals.busy)
        self.cancel_goal.setEnabled(self.goals.handle is not None and not self.goals.canceling)
        notice = self.goals.notice
        if self.goals.distance_remaining is not None:
            notice += f'  {self.goals.distance_remaining:.2f} m remaining'
        self.goal_feedback.setText(notice or 'Choose a goal here or send one from RViz.')
        if not self.pause.isChecked():
            self.plots.add(ros)
            self.plots.refresh(self.window_seconds())
        self.map_view.refresh(ros)
        recording = {True: 'Recording', False: 'Stopped', None: 'Unavailable'}[ros.recording]
        self.status.setText(f'{STATES.get(ros.state, "Unknown")}    |    '
                            f'{ros.distance:.2f} m travelled    |    '
                            f'{ros.navigation_time():.1f} s navigation    |    Recorder {recording}')
        labels = []
        for stream in ('cmd', 'odom', 'map', 'plan', 'TF'):
            age = ros.age(stream)
            text = 'waiting' if math.isinf(age) else f'{age:.1f} s ago'
            labels.append(f'{stream} {text}')
        self.connections.setText('    ·    '.join(labels))
        self.statusBar().showMessage(ros.notice)

    def clear(self):
        self.plots.samples.clear()
        self.telemetry.trail.clear()
        self.plots.refresh(self.window_seconds())
        self.map_view.refresh(self.telemetry)

    def export_csv(self):
        filename, _ = QtWidgets.QFileDialog.getSaveFileName(self, 'Export telemetry', 'telemetry.csv', 'CSV (*.csv)')
        if filename:
            try:
                with open(filename, 'w', newline='', encoding='utf-8') as stream:
                    writer = csv.writer(stream)
                    writer.writerow(self.plots.columns)
                    writer.writerows(self.plots.visible_samples(self.window_seconds()))
            except OSError as error:
                QtWidgets.QMessageBox.warning(self, 'Export failed', str(error))

    def export_plots(self):
        filename, _ = QtWidgets.QFileDialog.getSaveFileName(self, 'Save motion plots', 'motion.png', 'PNG (*.png)')
        if filename:
            try:
                self.plots.figure.savefig(filename, dpi=150)
            except OSError as error:
                QtWidgets.QMessageBox.warning(self, 'Export failed', str(error))


def main(args=None):
    app = QtWidgets.QApplication([sys.argv[0]])
    rclpy.init(args=args)
    try:
        telemetry = Telemetry()
        executor = SingleThreadedExecutor()
        executor.add_node(telemetry)
        window = Dashboard(telemetry, executor)
        signal.signal(signal.SIGINT, lambda *_: app.quit())
        window.show()
        try:
            app.exec()
        finally:
            window.ros_timer.stop()
            window.view_timer.stop()
            executor.shutdown()
            telemetry.destroy_node()
    finally:
        rclpy.try_shutdown()
