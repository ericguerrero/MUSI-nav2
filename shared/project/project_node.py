"""Control node skeleton for the project (simulated or real ROSbot 2R).

Same node as Lab 3, with the ROSbot topics, the true pose in simulation, and a log.
Write your controller in compute_command. In the course container:

    python3 project_node.py --ros-args -p use_sim_time:=true -p pose:=gazebo -p out:=run.csv

pose:=gazebo    true pose from Gazebo (simulation only; start the bridge, see README)
pose:=odometry  /odometry/filtered: starts at zero where the robot was switched on, and drifts
pose:=map       pose in a saved map (simulation and real robot; start the localisation, see README)

origin:=[x, y, theta]   where your task frame lies in the source frame. Example: the bay in the map.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

V_MAX, W_MAX = 0.9, 3.0     # limits of the drive controller; use lower ones on the real robot
TRUE_POSE = '/world/empty/dynamic_pose/info'
POSE_AGE = 0.5              # seconds without a pose before the robot is stopped
MAP_AGE = 1.0               # seconds without a correction from the localisation


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """Pose b, given in frame a, expressed in the frame in which a is given."""
    c, s = math.cos(a[2]), math.sin(a[2])
    th = a[2] + b[2]
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.atan2(math.sin(th), math.cos(th))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def predict(pose, twist, age):
    """Where the robot is now, when the pose is `age` seconds old."""
    age = max(0.0, min(0.2, age))      # a clock error between robot and computer must not move the pose far
    a = pose[2] + twist[1] * age / 2
    return (pose[0] + twist[0] * age * math.cos(a), pose[1] + twist[0] * age * math.sin(a),
            pose[2] + twist[1] * age)


class ProjectNode(Node):
    def __init__(self):
        super().__init__('project_node')
        source = self.declare_parameter('pose', 'odometry').value
        if source not in ('gazebo', 'odometry', 'map'):
            raise SystemExit(f"pose must be 'gazebo', 'odometry' or 'map', not {source!r}")
        self.source = source
        self.to_task = inverse(self.declare_parameter('origin', [0.0, 0.0, 0.0]).value)
        self.pose_time = self.stamp = 0.0      # when the pose arrived, and the time it belongs to
        self.pose = self.twist = self.last = self.t0 = None
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        if source == 'map':
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
        if source == 'gazebo':
            self.create_subscription(TFMessage, TRUE_POSE, self.on_true, qos_profile_sensor_data)
        self.create_timer(0.1, self.step)    # 10 Hz
        self.log = open(self.declare_parameter('out', 'run.csv').value, 'w')
        self.log.write('t,x,y,theta,v,w,v_cmd,w_cmd,solve_ms\n')

    def on_odom(self, msg):
        self.twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        p = msg.pose.pose
        pose = (p.position.x, p.position.y, yaw(p.orientation))
        if self.source == 'odometry':
            self.set_pose(pose, stamp)
        elif self.source == 'map':
            # The localisation publishes where the odometry frame lies in the map. Combined with the
            # latest odometry, the pose is as recent as the odometry.
            try:
                t = self.tf.lookup_transform('map', 'odom', Time())
            except TransformException:
                return
            if self.now() - Time.from_msg(t.header.stamp).nanoseconds * 1e-9 < MAP_AGE:
                p, q = t.transform.translation, t.transform.rotation
                self.set_pose(compose((p.x, p.y, yaw(q)), pose), stamp)

    def on_true(self, msg):
        for t in msg.transforms:
            if t.child_frame_id == 'rosbot':
                p = t.transform
                self.set_pose((p.translation.x, p.translation.y, yaw(p.rotation)), self.now())

    def set_pose(self, pose, stamp):
        self.pose, self.stamp, self.pose_time = compose(self.to_task, pose), stamp, self.now()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def step(self):
        now = self.now()
        last, self.last = self.last, now
        if self.pose is None or self.twist is None or last is None or now <= last:
            return
        if now - self.pose_time > POSE_AGE:
            self.pub.publish(Twist())
            self.get_logger().warn('no recent pose: robot stopped', throttle_duration_sec=2.0)
            return
        self.t0 = now if self.t0 is None else self.t0
        pose = predict(self.pose, self.twist, now - self.stamp)
        start = time.perf_counter()
        v, w = compute_command(now - self.t0, pose, self.twist, now - last)
        ms = 1e3 * (time.perf_counter() - start)     # over 100 ms the loop is late
        cmd = Twist()
        cmd.linear.x = float(max(-V_MAX, min(V_MAX, v)))
        cmd.angular.z = float(max(-W_MAX, min(W_MAX, w)))
        self.pub.publish(cmd)
        self.log.write(','.join(f'{a:.4f}' for a in (
            now - self.t0, *pose, *self.twist, cmd.linear.x, cmd.angular.z, ms)) + '\n')


def compute_command(t, pose, twist, dt):
    # t: seconds since the first call; pose (x, y, theta); twist (v, w); dt in seconds
    return 0.0, 0.0   # (v, w): your controller


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl-C still sends the stop
    node = ProjectNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.log.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
