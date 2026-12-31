"""Show the task geometry on the map, and define it with clicks in RViz ("Publish Point") or Lichtblick.

    python3 draw_geometry.py --ros-args -p task:=dock -p origin:="[4.3, 1.25, 0.0]"    show a task
    python3 draw_geometry.py --ros-args -p task:=dock -p draw:=origin                  click to define

task:  lap | dock | follow     what is shown, from geometry.py, on the topic /project/geometry
draw:  origin   two clicks: the task origin, and any point on its x axis
       path     click the corners in order (positions in the task frame, like LAP_CORNERS)
       box      two opposite corners: x_min, x_max, y_min, y_max in the task frame, like a wall or a zone

Every result is printed as a line for geometry.py or for the command line. A click is as exact as the map,
about 5 cm. Measure walls and the bay with a tape.
"""
import math

import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

import geometry as G
from project_node import compose, inverse

BLUE, ORANGE, GREY = (0.15, 0.5, 0.9), (0.95, 0.4, 0.1), (0.35, 0.4, 0.45)


def corners(b):
    return [(b[0], b[2]), (b[1], b[2]), (b[1], b[3]), (b[0], b[3]), (b[0], b[2])]


class DrawGeometry(Node):
    def __init__(self):
        super().__init__('draw_geometry')
        self.task = self.declare_parameter('task', 'lap').value
        self.draw = self.declare_parameter('draw', '').value
        self.origin = tuple(self.declare_parameter('origin', [0.0, 0.0, 0.0]).value)
        self.width = self.declare_parameter('bay_width', 0.45).value
        self.room = self.declare_parameter('follow_room', 0.35).value
        if self.task not in ('lap', 'dock', 'follow') or self.draw not in ('', 'origin', 'path', 'box'):
            raise SystemExit(__doc__)
        self.clicks = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/project/geometry', latched)
        self.create_subscription(PointStamped, '/clicked_point', self.on_click, 10)
        self.show()

    def on_click(self, msg):
        if not self.draw:
            return
        if msg.header.frame_id != 'map':
            self.get_logger().error(f"click in frame '{msg.header.frame_id}': set the fixed frame to 'map'")
            return
        if len(self.clicks) == 2 and self.draw != 'path':
            self.clicks = []
        self.clicks.append((msg.point.x, msg.point.y))
        if self.draw == 'origin' and len(self.clicks) == 2:
            (x, y), (a, b) = self.clicks
            self.origin = (x, y, math.atan2(b - y, a - x))
            print(f'-p origin:="[{x:.3f}, {y:.3f}, {self.origin[2]:.4f}]"', flush=True)
        points = [compose(inverse(self.origin), (*p, 0.0))[:2] for p in self.clicks]
        points = [(round(x, 2) + 0.0, round(y, 2) + 0.0) for x, y in points]     # + 0.0 turns -0.0 into 0.0
        if self.draw == 'path':
            print('LAP_CORNERS = [' + ', '.join(f'({x:.2f}, {y:.2f})' for x, y in points) + ']', flush=True)
        if self.draw == 'box' and len(points) == 2:
            (a, b), (c, d) = points
            print(f'({min(a, c):.2f}, {max(a, c):.2f}, {min(b, d):.2f}, {max(b, d):.2f})', flush=True)
        self.show()

    def show(self):
        lines = {'lap': [(G.LAP_CORNERS + G.LAP_CORNERS[:1], BLUE)],
                 'dock': [(corners(b), GREY) for b in G.dock_walls(self.width)],
                 'follow': [(corners(G.keep_out_zone(self.room)), GREY),
                            ([G.leader_position(0.1 * i) for i in range(101)], BLUE)]}[self.task]
        lines = [([compose(self.origin, (*p, 0.0))[:2] for p in pts], c) for pts, c in lines]
        o = self.origin
        tip = compose(o, (0.3, 0.0, 0.0))[:2]
        lines.append(([o[:2], tip], ORANGE))           # x axis of the task frame
        if len(self.clicks) > 1 and self.draw != 'origin':
            (a, b), (c, d) = self.clicks[:2]
            box = self.draw == 'box'
            pts = corners((min(a, c), max(a, c), min(b, d), max(b, d))) if box else self.clicks + self.clicks[:1]
            lines.append((pts, ORANGE))
        out = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        out.markers[0].header.frame_id = 'map'
        for i, (pts, colour) in enumerate(lines):
            out.markers.append(self.marker(i, Marker.LINE_STRIP, pts, colour, 0.03))
        if self.clicks:
            out.markers.append(self.marker(len(lines), Marker.SPHERE_LIST, self.clicks, ORANGE, 0.1))
        self.pub.publish(out)

    def marker(self, i, kind, pts, colour, size):
        m = Marker(type=kind, id=i, ns='task')
        m.header.frame_id = 'map'
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = size
        m.color.r, m.color.g, m.color.b = colour
        m.color.a = 1.0
        m.points = [Point(x=float(x), y=float(y), z=0.02) for x, y in pts]
        return m


if __name__ == '__main__':
    rclpy.init()
    try:
        rclpy.spin(DrawGeometry())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
