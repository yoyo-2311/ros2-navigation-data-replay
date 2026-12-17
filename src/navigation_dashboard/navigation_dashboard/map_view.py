import math

from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.colors import ListedColormap
from matplotlib.figure import Figure
from matplotlib.patches import Patch
from matplotlib.transforms import Affine2D
import numpy as np

from .telemetry import yaw


class MapView(FigureCanvasQTAgg):
    def __init__(self):
        super().__init__(Figure(layout='constrained'))
        self.axes = self.figure.subplots()
        self.axes.set_aspect('equal')
        self.axes.set_xlabel('Map x (m)')
        self.axes.set_ylabel('Map y (m)')
        self.axes.set_title('Edges Academy')
        self.grid = self.axes.imshow(np.zeros((1, 1)), origin='lower', interpolation='nearest',
                                     cmap=ListedColormap(['#9aa5ae', '#eff2f4', '#243744']),
                                     vmin=0, vmax=2, visible=False)
        (self.path,) = self.axes.plot([], [], color='#0073c2', label='Planned', linewidth=2)
        (self.trail,) = self.axes.plot([], [], color='#017b5d', label='Travelled', linewidth=2)
        (self.goal,) = self.axes.plot([], [], '*', color='#c45a02', label='Goal', markersize=13)
        (self.robot,) = self.axes.plot([], [], color='#9e234c', marker='o', markevery=[0],
                                     label='Robot heading', linewidth=2)
        self.axes.legend(handles=[self.path, self.trail, self.goal, self.robot,
                                  Patch(color='#eff2f4', label='Free'),
                                  Patch(color='#243744', label='Occupied'),
                                  Patch(color='#9aa5ae', label='Unknown')],
                         loc='upper center', bbox_to_anchor=(0.5, -0.12), ncol=4, fontsize=8)
        self.map_message = None

    def set_map(self, message):
        info = message.info
        if not info.width or not info.height or info.resolution <= 0:
            return
        raw = np.asarray(message.data).reshape((info.height, info.width))
        cells = np.where(raw < 0, 0, np.where(raw >= 50, 2, 1))
        width, height = info.width * info.resolution, info.height * info.resolution
        p = info.origin.position
        transform = Affine2D().rotate(yaw(info.origin.orientation)).translate(p.x, p.y)
        self.grid.set_data(cells)
        self.grid.set_extent((0, width, 0, height))
        self.grid.set_transform(transform + self.axes.transData)
        corners = transform.transform([(0, 0), (width, 0), (width, height), (0, height)])
        self.axes.set_xlim(corners[:, 0].min(), corners[:, 0].max())
        self.axes.set_ylim(corners[:, 1].min(), corners[:, 1].max())
        self.grid.set_visible(True)
        self.map_message = message

    def refresh(self, telemetry):
        if telemetry.map is not None and self.map_message is not telemetry.map:
            self.set_map(telemetry.map)
        plan = telemetry.plan
        if plan is not None and plan.header.frame_id == telemetry.setting('map_frame'):
            self.path.set_data([p.pose.position.x for p in plan.poses],
                               [p.pose.position.y for p in plan.poses])
        else:
            self.path.set_data([], [])
        self.trail.set_data(*zip(*telemetry.trail) if telemetry.trail else ([], []))
        goal = telemetry.goal_position()
        self.goal.set_data([goal[0]], [goal[1]]) if goal else self.goal.set_data([], [])
        pose = telemetry.map_pose
        if pose and telemetry.age('TF') < 2:
            x, y, heading = pose
            self.robot.set_data([x, x + 0.45 * math.cos(heading)],
                                [y, y + 0.45 * math.sin(heading)])
        else:
            self.robot.set_data([], [])
        self.draw_idle()
