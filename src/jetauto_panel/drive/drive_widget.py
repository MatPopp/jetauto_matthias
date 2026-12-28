#!/usr/bin/env python3
# encoding: utf-8
import json
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist

import panel as pn
from jetauto_panel.panels.joystick import Joystick


class DriveNode(Node):
    def __init__(self):
        super().__init__('drive_widget')
        self.mecanum_pub = self.create_publisher(Twist, '/controller/cmd_vel', 1)
        self.get_logger().info('Drive widget node started')

    def publish_velocity(self, linear_x, linear_y, angular_z):
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.linear.y = float(linear_y)
        twist.angular.z = float(angular_z)
        self.mecanum_pub.publish(twist)


class DriveWidget:
    def __init__(self, ros_node: DriveNode, lin_vel=0.4, ang_vel=1.0, lin_dec=0.8, ang_dec=2, joystick_size=300):
        self.joystick_size = joystick_size
        self.node = ros_node
        self.lin_vel = lin_vel  # m/s at full joystick deflection
        self.ang_vel = ang_vel  # rad/s at full joystick deflection
        self.lin_dec = lin_dec
        self.ang_dec = ang_dec
        self.paused = False       # an automatic drive publishes the speeds: publish nothing from here
        self.touched_at = 0.0     # when a joystick was last touched
        self.interrupt = None     # called when the user touches a joystick while paused: ends the automatic drive

        self.build_panel()

    def build_panel(self):
        self.linear_move_joystick = Joystick(size=self.joystick_size)
        self.rotate_joystick = Joystick(size=self.joystick_size)

        self.stick_row = pn.Row(self.rotate_joystick, pn.Spacer(sizing_mode="stretch_width"), self.linear_move_joystick)
        self.col = pn.Column(self.stick_row)

        # Publish from a thread of our own, at a fixed rate, independent of any browser session
        self._stop_event = threading.Event()
        self.periodic_thread = threading.Thread(target=self.periodic_loop, daemon=True)
        self.periodic_thread.start()

    def periodic_loop(self):
        period = 0.05  # 20 Hz
        next_t = time.monotonic()
        while not self._stop_event.is_set() and rclpy.ok():
            self.periodic_callback()
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))

        self.stop_robot()

    def periodic_callback(self):
        try:
            lin_dict = json.loads(self.linear_move_joystick.value)
            rot_dict = json.loads(self.rotate_joystick.value)

            clamp = lambda v: max(-1.0, min(1.0, v))
            touched = max(abs(float(lin_dict["x"])), abs(float(lin_dict["y"])), abs(float(rot_dict["x"]))) > 10
            if touched:
                self.touched_at = time.monotonic()
            if self.paused:
                if self.interrupt and touched:
                    self.interrupt()
                return
            self.node.publish_velocity(
                self.lin_vel * clamp(float(lin_dict["y"]) / 100.0),
                -self.lin_vel * clamp(float(lin_dict["x"]) / 100.0),
                -self.ang_vel * clamp(float(rot_dict["x"]) / 100.0),
            )
        except Exception as e:
            # Never keep driving on a stale or broken command
            self.stop_robot()
            self.node.get_logger().warn(f'Drive loop error: {e}', throttle_duration_sec=5.0)

    def pause(self):
        """The joysticks publish nothing until resume(), and a touch calls `interrupt`."""
        self.paused = True

    def resume(self):
        self.paused = False

    def stop_robot(self):
        try:
            self.node.publish_velocity(0.0, 0.0, 0.0)
        except Exception:
            pass  # the node may already be shutting down

    def panel(self):
        return self.col


def main(args=None):
    rclpy.init(args=args)
    drive_node = DriveNode()
    executor = MultiThreadedExecutor()
    executor.add_node(drive_node)
    drive_widget = DriveWidget(drive_node)
    server = pn.serve(
        drive_widget.panel(),
        port=22221,
        allow_websocket_origin=["*"],
        threaded=True,
        show=False
    )

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        # Let the loop send its final zero command before the node goes away
        drive_widget._stop_event.set()
        drive_widget.periodic_thread.join(timeout=1.0)
        server.stop()
        drive_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    from jetauto_panel.robot.services import ensure_robot_services
    ensure_robot_services()  # chassis controller
    main()
