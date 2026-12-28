"""ROS side of "Move to pose": the goal for Nav2, the path it plans and the heartbeat for the relay (nav_relay.py)."""
import json
import math
import threading

from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger

from jetauto_panel.navigation.map_cleaner import THINGS
from jetauto_panel.navigation.map_source import MAP
from jetauto_panel.navigation.nav_relay import HEARTBEAT

ARRIVED = 'arrived'
SUCCEEDED = 4                  # action_msgs/GoalStatus.STATUS_SUCCEEDED


class NavClient(Node):
    def __init__(self):
        super().__init__('nav_client')
        self.lock = threading.Lock()
        self.action = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.heartbeat = self.create_publisher(Float32MultiArray, HEARTBEAT, 10)
        self.create_subscription(Path, '/plan', self.on_path, 10)
        self.speeds = self.create_publisher(Twist, 'nav/cmd_vel', 10)      # for the final step, as Nav2 does it
        self.things = self.create_publisher(String, THINGS, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.number = 0            # of the goal that counts, replies for older ones are dropped
        self.goal_handle = None
        self.result = None         # None while it drives, ARRIVED or what went wrong
        self.route = []            # [(x, y), ...] in the map
        self.left = None           # m to go
        # The action server answers before Nav2 is active and then rejects every goal: its manager knows better
        self.manager = self.create_client(Trigger, 'lifecycle_manager_navigation/is_active')
        self.active = False
        self.asked = None          # the question that is not answered yet
        self.create_timer(0.5, self.ask)

    def ready(self):
        return self.active and self.action.server_is_ready()

    def ask(self):
        if not self.manager.service_is_ready():
            self.active, self.asked = False, None       # Nav2 is not there
        elif self.asked is None:
            self.asked = self.manager.call_async(Trigger.Request())
            self.asked.add_done_callback(self.on_answer)

    def on_answer(self, future):
        self.active, self.asked = future.result().success, None

    def send(self, pose):
        """pose: x, y, yaw in the map."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = MAP
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose.x), float(pose.y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(pose.yaw / 2), math.cos(pose.yaw / 2)
        with self.lock:
            self.number += 1
            number = self.number
            self.goal_handle, self.result, self.route, self.left = None, None, [], None
        self.action.send_goal_async(goal, feedback_callback=lambda msg: self.on_feedback(number, msg)) \
            .add_done_callback(lambda future: self.on_accepted(number, future))

    def status(self):
        return self.result

    def cancel(self):
        with self.lock:
            self.number += 1
            handle, self.goal_handle, self.route, self.left = self.goal_handle, None, [], None
        if handle is not None:
            handle.cancel_goal_async()

    def drive(self, vx, vy, wz):
        """To the relay."""
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(wz)
        self.speeds.publish(msg)

    def avoid(self, outlines):
        """Things on the floor that the lidar does not see, [[[x, y], ...], ...] in the map: Nav2 plans around them."""
        self.things.publish(String(data=json.dumps(outlines)))

    def beat(self, data):
        self.heartbeat.publish(Float32MultiArray(data=[float(v) for v in data]))

    def on_accepted(self, number, future):
        handle = future.result()
        with self.lock:
            current = number == self.number
            if current and handle.accepted:
                self.goal_handle = handle
            elif current:
                self.result = 'Nav2 did not take the goal'
        if not current:
            if handle.accepted:
                handle.cancel_goal_async()             # it was cancelled before Nav2 had answered
        elif handle.accepted:
            handle.get_result_async().add_done_callback(lambda done: self.on_result(number, done))

    def on_result(self, number, future):
        with self.lock:
            if number == self.number:
                self.result = ARRIVED if future.result().status == SUCCEEDED else 'Nav2 found no way there'

    def on_feedback(self, number, msg):
        if number == self.number:
            self.left = msg.feedback.distance_remaining

    def on_path(self, msg):
        if self.goal_handle is not None:
            self.route = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
