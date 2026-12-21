#!/usr/bin/env python3
# encoding: utf-8
import io
import signal
import subprocess
import sys

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import Image

import panel as pn

from jetauto_panel.arm.joints_widget import HiwonderArmNode, JointsWidget
from jetauto_panel.drive.drive_widget import DriveNode, DriveWidget
from jetauto_panel.grip.grip_widget import GripWidget
from jetauto_panel.arm.looker import ArmLooker
from jetauto_panel.drive.approach_driver import ApproachDriver
from jetauto_panel.grip.grip_object import GripObject
from jetauto_panel.tracking.click_target_widget import ClickTargetWidget
# from lidar_widget import ScanNode, LidarWidget
from jetauto_panel.panels.camera_stream import HtmlCameraPanel, robot_host, stream_url
from jetauto_panel.robot.camera_topics import RGB_TOPIC, DEPTH_TOPIC, DEPTH_OPTIONS, GRIP_TOPIC
from jetauto_panel.robot.depth_colorizer import DepthColorizer


class RobotApp:
    def __init__(self, port=22222):
        self.port = port

        rclpy.init()
        # One executor for all nodes. MultiThreadedExecutor is required so the async
        # service callbacks of the joints widget are processed while spinning.
        self.executor = MultiThreadedExecutor()
        self.arm_node = HiwonderArmNode()
        self.drive_node = DriveNode()
        self.depth_node = DepthColorizer()  # colored depth image for the camera pane
        self.executor.add_node(self.arm_node)
        self.executor.add_node(self.drive_node)
        self.executor.add_node(self.depth_node)

        self.build_panel()

        # Grip suggestions need more than a second of calculation per image. They run in a process
        # of their own (not stopped by Ctrl+C in this terminal, shutdown() does that).
        self.grip_process = subprocess.Popen(
            [sys.executable, '-m', 'jetauto_panel.grip.suggestion_node',
             '--no-service-check'],  # already done for the panel
            start_new_session=True)

        try:
            self.executor.spin()
        except KeyboardInterrupt:
            pass
        finally:
            self.shutdown()

    def build_panel(self):
        # The widgets publish and read from threads of their own, so they are created
        # once here and not once per browser page.
        self.stop_app_button = pn.widgets.Button(name="stop App")
        self.stop_app_button.on_click(self.stop_app_callback)
        self.app_functions_row = pn.Row(self.stop_app_button)

        # self.scan_node = ScanNode()
        # self.executor.add_node(self.scan_node)
        # self.lidar_widget = LidarWidget(self.scan_node).panel()
        # self.astra_image_panel = VideoWidget(self.drive_node, RGB_TOPIC).panel()
        # the RGB pane: a click shows where the spot is (see feature_definitions/click_to_grip.md)
        self.click_target_widget = ClickTargetWidget(self.arm_node, stream_url(robot_host(), "8080", RGB_TOPIC))
        self.drive_widget = DriveWidget(self.drive_node)
        self.drive_column = pn.Column(self.click_target_widget.panel(), self.drive_widget.panel())

        # self.usb_image_panel = VideoWidget(self.drive_node, DEPTH_TOPIC).panel()
        self.usb_image_panel = HtmlCameraPanel(robot_host(), "8080", DEPTH_TOPIC, DEPTH_OPTIONS).panel()
        self.joints_widget = JointsWidget(self.arm_node)
        self.gripper_column = pn.Column(self.usb_image_panel, self.joints_widget.panel())

        self.grip_image_panel = HtmlCameraPanel(robot_host(), "8080", GRIP_TOPIC, DEPTH_OPTIONS).panel()
        self.grip_widget = GripWidget(self.arm_node, self.joints_widget)
        # "Look Here": the arm keeps the camera on the clicked object, ends with STOP, grip actions or arm input
        looker = ArmLooker(self.arm_node, self.joints_widget, self.click_target_widget.follower,
                           self.grip_widget.config['imaging_pose'], self.grip_widget)
        looker.on_end = lambda reason: setattr(self.click_target_widget.status, 'object', f'arm stopped looking: {reason}')
        self.click_target_widget.looker = looker
        # "Move Here": the robot drives to the object (STOP, joysticks, lidar and a watchdog end it)
        driver = ApproachDriver(self.arm_node, self.drive_node, self.drive_widget, self.click_target_widget.follower, looker)
        driver.on_text = lambda text: None
        driver.on_end = lambda reason, ok: setattr(self.click_target_widget.status, 'object',
                                                   ('Move Here: ' if ok else 'Move Here stopped: ') + reason)
        self.click_target_widget.driver = driver
        # "Grip Object": drive there, find the grips, grip the clicked object
        grip_object = GripObject(self.grip_widget, driver, self.click_target_widget.follower)
        grip_object.on_text = lambda text: setattr(self.click_target_widget.status, 'object', text)
        self.click_target_widget.grip_object = grip_object
        self.grip_widget.stop_hooks.append(driver.stop)
        self.grip_widget.stop_hooks.append(looker.stop)
        self.grip_column = pn.Column(self.grip_image_panel, self.grip_widget.panel())

        self.operator_row = pn.Row(self.gripper_column,
                                   # self.lidar_widget,
                                   self.drive_column,
                                   self.grip_column)

        self.col = pn.Column(self.app_functions_row, self.operator_row)

        self.app = pn.serve(self.col, threaded=True, port=self.port,
                            allow_websocket_origin=["*"], show=False)

    def stop_app_callback(self, event):
        print("stop app")
        self.executor.shutdown()  # ends executor.spin() in __init__, which then cleans up

    def shutdown(self):
        # Let the drive loop send its final zero command while the node still exists
        self.drive_widget._stop_event.set()
        self.drive_widget.periodic_thread.join(timeout=1.0)
        self.joints_widget._stop_event.set()
        self.grip_widget.stop()
        self.app.stop()
        self.grip_process.send_signal(signal.SIGINT)
        try:
            self.grip_process.wait(timeout=8.0)
        except subprocess.TimeoutExpired:
            self.grip_process.kill()
        self.arm_node.destroy_node()
        self.drive_node.destroy_node()
        self.depth_node.destroy_node()
        rclpy.try_shutdown()


class VideoWidget:
    """Shows a ROS image topic by encoding every frame as JPEG. Currently unused, the
    HtmlCameraPanel streams from the web video server instead."""

    def __init__(self, ros_node, image_topic, streaming=True):
        self.node = ros_node
        self.image_topic = image_topic
        self.streaming = streaming
        self.node.create_subscription(Image, self.image_topic, self.process_image, 1)
        self.build_panel()

    def process_image(self, msg):
        if self.streaming:
            try:
                # convert sensor_msgs/Image to OpenCV Image
                rgb_image = np.ndarray(shape=(msg.height, msg.width, 3), dtype=np.uint8, buffer=msg.data)  # raw RGB frame
                image = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2BGR)
                is_success, buffer = cv2.imencode(".jpg", image)
                self.usb_image_io = io.BytesIO(buffer)
                self.update_image()

            except Exception as err:
                self.node.get_logger().warn(f'Image error: {err}', throttle_duration_sec=5.0)

    def start_callback(self, event):
        self.streaming = True

    def stop_callback(self, event):
        self.streaming = False

    def build_panel(self):
        self.start_button = pn.widgets.Button(name="Start")
        self.start_button.on_click(self.start_callback)

        self.stop_button = pn.widgets.Button(name="Stop")
        self.stop_button.on_click(self.stop_callback)

        self.row = pn.Row(self.start_button, self.stop_button)
        self.image_pane = pn.pane.image.PNG(width=640, height=480)
        self.col = pn.Column(self.row, self.image_pane)

    def update_image(self):
        try:
            self.image_pane.object = self.usb_image_io

        except Exception as e:
            self.node.get_logger().warn(f'Image update error: {e}', throttle_duration_sec=5.0)

    def panel(self):
        return self.col


def main():
    from jetauto_panel.robot.services import ensure_robot_services
    ensure_robot_services(kinematics=True)  # controller, camera stream, lidar, IK / FK
    RobotApp()


if __name__ == '__main__':
    main()
