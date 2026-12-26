"""Records what the robot does as JSON lines [time, name, values]. Only listens, and reads servo positions while the arm is commanded.

    python3 tools/record_run.py data/put_into_runs/<new file>.jsonl <max seconds>
"""
import json
import os
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy as R
from ros_robot_controller_msgs.msg import GetBusServoCmd, MotorsState
from ros_robot_controller_msgs.srv import GetBusServoState
from sensor_msgs.msg import Imu, LaserScan
from servo_controller_msgs.msg import ServosPosition
from std_msgs.msg import UInt16

IDS = (1, 2, 3, 4, 5, 10)


def r(values, n=4):
    return [round(float(v), n) for v in values]


class Recorder(Node):
    def __init__(self, path):
        super().__init__('put_into_recorder')
        self.f, self.n = open(path, 'x', encoding='utf8'), {}
        self.last_cmd, self.busy, self.next = 0.0, None, 0.0

        def sub(kind, topic, name, values, reliability=R.RELIABLE, depth=50):
            self.create_subscription(kind, topic, lambda m: self.put(name, values(m)),
                                     QoSProfile(depth=depth, reliability=reliability))

        def twist(t):
            return r((t.linear.x, t.linear.y, t.angular.z))

        def odom(m):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            return [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, *r((p.x, p.y, q.z, q.w), 5), *twist(m.twist.twist)]

        def command(m):
            self.last_cmd = time.time()
            return [round(m.duration, 3), {p.id: round(p.position, 1) for p in m.position}]

        def imu(m):
            a, w = m.linear_acceleration, m.angular_velocity
            return r((a.x, a.y, a.z, w.x, w.y, w.z), 3)

        def scan(m):
            return [round(m.angle_min, 4), round(m.angle_increment, 6),
                    [round(v, 3) if v == v and v < 1e3 else None for v in m.ranges]]

        sub(ServosPosition, '/servo_controller', 'servo_cmd', command)
        sub(Twist, '/controller/cmd_vel', 'cmd_vel', twist)
        sub(MotorsState, '/ros_robot_controller/set_motor', 'motors', lambda m: r(s.rps for s in m.data))
        sub(Odometry, '/odom', 'odom', odom)
        sub(Odometry, '/odom_raw', 'odom_raw', odom)
        sub(Imu, '/ros_robot_controller/imu_raw', 'imu', imu, R.BEST_EFFORT)
        sub(LaserScan, '/scan', 'scan', scan, R.BEST_EFFORT, 5)
        sub(UInt16, '/ros_robot_controller/battery', 'battery', lambda m: m.data)
        sub(Log, '/rosout', 'log', lambda m: [m.level, m.name, m.msg[:4000]])
        self.client = self.create_client(GetBusServoState, '/ros_robot_controller/bus_servo/get_state')
        self.request = GetBusServoState.Request(cmd=[GetBusServoCmd(id=i, get_position=1) for i in IDS])
        self.create_timer(0.02, self.poll)
        self.create_timer(3.0, self.save)
        self.create_timer(30.0, self.tell)

    def put(self, name, values, t=None):
        self.n[name] = self.n.get(name, 0) + 1
        self.f.write(json.dumps([round(t or time.time(), 4), name, values], ensure_ascii=False) + '\n')

    def save(self):
        self.f.flush()
        os.fsync(self.f.fileno())

    def tell(self):
        print(time.strftime('%H:%M:%S'), self.n, flush=True)

    def poll(self):
        now = time.time()
        if self.busy is not None and now - self.busy > 2.0:
            self.busy = None
        if self.busy is not None or now < self.next or now - self.last_cmd > 1.5 or not self.client.service_is_ready():
            return
        self.busy = now

        def got(future):
            end = time.time()
            took, self.busy = end - now, None
            self.next = now + max(0.12, 4 * took)          # at most a quarter of the driver's time
            at = {i: (s.position[0] if s.position else None) for i, s in zip(IDS, future.result().state)}
            self.put('servo_at', [round(took, 4), at], (now + end) / 2)
        self.client.call_async(self.request).add_done_callback(got)


def stop(*_):
    raise KeyboardInterrupt


rclpy.init()
signal.signal(signal.SIGTERM, stop)
node, end = Recorder(sys.argv[1]), time.time() + float(sys.argv[2])
try:
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.5)
except KeyboardInterrupt:
    pass
finally:
    node.save()
    node.tell()
