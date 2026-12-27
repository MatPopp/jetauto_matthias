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
from jetauto_panel.drive.keyboard_actions import KeyboardActions
from jetauto_panel.drive.keyboard_mode import KeyboardMode
from jetauto_panel.drive.spot_driver import SpotDriver
from jetauto_panel.grip.plan import arm_and_object
from jetauto_panel.grip.planner import Planner
from jetauto_panel.grip.put_here import PutHere
from jetauto_panel.grip.put_into import PutInto
from jetauto_panel.drive.keyboard_widget import KeyboardWidget
from jetauto_panel.grip.drive_closer import DriveCloser
from jetauto_panel.grip.grip_object import GripObject
from jetauto_panel.tracking.click_target_widget import ClickTargetWidget
from jetauto_panel.arm.mover import MotionError, Refused as ArmRefused
from jetauto_panel.navigation.map_files import MapFiles, Refused
from jetauto_panel.navigation.map_source import MapSource
from jetauto_panel.navigation.mapping_services import IDLE, Mapping
from jetauto_panel.navigation.mapping_widget import MappingWidget
from jetauto_panel.navigation.world_widget import URL, RobotModel, WorldWidget
from jetauto_panel.robot import robot_model
from jetauto_panel.robot.board_watch import BoardWatch, ask_driver
from jetauto_panel.navigation.map_widget import MapWidget
# from lidar_widget import ScanNode, LidarWidget
from jetauto_panel.panels.camera_stream import robot_host, stream_url
from jetauto_panel.panels.slide_view import SlideView
from jetauto_panel.robot.camera_topics import RGB_TOPIC, DEPTH_TOPIC, DEPTH_OPTIONS
from jetauto_panel.robot.depth_colorizer import DepthColorizer


# Servos 1 - 5: the camera looks straight ahead (the vendor's action "horizontal", used for its 3D mapping, too)
MAPPING_POSE = (500, 750, 0, 375, 500)


SIDE_WIDTH = 450           # px, the controls beside the view (two joysticks of 200 px fit)


class RobotApp:
    def __init__(self, port=22222):
        self.port = port
        self.closing = False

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
        self.map_source = MapSource()  # map, lidar and robot position for the navigation page
        self.executor.add_node(self.map_source)

        self.build_panel()

        self.start_grip_suggestions()

        try:
            self.executor.spin()
        except KeyboardInterrupt:
            pass
        finally:
            self.shutdown()

    def start_grip_suggestions(self):
        # They need a lot of calculation, so they run in a process of their own (not stopped by Ctrl+C in this
        # terminal, shutdown() does that). While a mapping runs they are stopped, it needs the computer's power.
        if self.closing:
            return
        self.grip_process = subprocess.Popen(
            [sys.executable, '-m', 'jetauto_panel.grip.suggestion_node',
             '--no-service-check'],  # already done for the panel
            start_new_session=True)

    def stop_grip_suggestions(self):
        self.grip_process.send_signal(signal.SIGINT)
        try:
            self.grip_process.wait(timeout=8.0)
        except subprocess.TimeoutExpired:
            self.grip_process.kill()

    def take_arm_for_mapping(self):
        try:
            return self.grip_widget.park(MAPPING_POSE, '3D mapping')
        except (MotionError, ArmRefused) as e:
            raise Refused(str(e))

    def build_panel(self):
        # The widgets publish and read from threads of their own, so they are created
        # once here and not once per browser page.
        self.stop_app_button = pn.widgets.Button(name="stop App")
        self.stop_app_button.on_click(self.stop_app_callback)
        # At the top of the page
        self.board_alert = pn.pane.Alert('', alert_type='danger', visible=False)
        self.board_watch = BoardWatch(ask_driver(self.arm_node), self.show_board_state).start()

        # self.scan_node = ScanNode()
        # self.executor.add_node(self.scan_node)
        # self.lidar_widget = LidarWidget(self.scan_node).panel()
        # self.astra_image_panel = VideoWidget(self.drive_node, RGB_TOPIC).panel()
        # the RGB pane: a click shows where the spot is (see feature_definitions/click_to_grip.md)
        rgb_url = stream_url(robot_host(), "8080", RGB_TOPIC)
        depth_url = stream_url(robot_host(), "8080", DEPTH_TOPIC, DEPTH_OPTIONS)
        self.click_target_widget = ClickTargetWidget(self.arm_node, rgb_url, depth_src=depth_url)
        self.drive_widget = DriveWidget(self.drive_node, joystick_size=200)

        self.joints_widget = JointsWidget(self.arm_node, joystick_size=200)

        self.grip_widget = GripWidget(self.arm_node, self.joints_widget)
        # "Look Here": the arm keeps the camera on the clicked object, ends with STOP, grip actions or arm input
        looker = ArmLooker(self.arm_node, self.joints_widget, self.click_target_widget.follower,
                           self.grip_widget.config['imaging_pose'], self.grip_widget)
        tell = lambda text: setattr(self.click_target_widget.status, 'object', text)
        looker.on_end = lambda reason: tell(f'arm stopped looking: {reason}')
        self.click_target_widget.looker = looker
        # "Move Here": the robot drives to the object (STOP, joysticks, lidar and a watchdog end it)
        driver = ApproachDriver(self.arm_node, self.drive_node, self.drive_widget, self.click_target_widget.follower, looker)
        driver.on_text = lambda text: None
        driver.arm_points = lambda pulses: arm_and_object(self.grip_widget.held, pulses)      # no obstacles for the lidar
        driver.on_end = lambda reason, ok: tell(('Move Here: ' if ok else 'Move Here stopped: ') + reason)
        self.click_target_widget.driver = driver
        # "Grip Object": drive there, find the grips, grip the clicked object
        grip_object = GripObject(self.grip_widget, driver, self.click_target_widget.follower)
        grip_object.on_text = tell
        self.click_target_widget.grip_object = grip_object
        # "Put down here": drive to the spot around obstacles and set the held object down there
        spot_driver = SpotDriver(self.drive_node, self.drive_widget, self.click_target_widget.follower, driver)
        # "Grip" of something out of reach drives there first
        self.grip_widget.drive_closer = DriveCloser(self.grip_widget, spot_driver, self.click_target_widget.follower)
        put_here = PutHere(self.grip_widget, spot_driver, self.click_target_widget.follower, looker)
        put_here.on_text = lambda text: tell(f'{PutHere.NAME}: {text}')
        self.click_target_widget.put_here = put_here
        # "Put into / behind": drive up to a container and over its rim
        put_into = PutInto(self.grip_widget, spot_driver, self.click_target_widget.follower, looker)
        put_into.planner = self.planner = Planner(processes=True).warm_up()
        put_into.on_text = lambda text: tell(f'{PutInto.NAME}: {text}')
        self.click_target_widget.put_into = put_into
        self.grip_widget.stop_hooks.append(driver.stop)
        self.grip_widget.stop_hooks.append(looker.stop)

        # Keyboard control (feature_definitions/keyboard_control.md). STOP and grip actions end it, too
        self.keyboard = KeyboardMode(
            self.drive_node, self.drive_widget, self.arm_node, self.joints_widget, arm_lock=self.grip_widget.busy,
            arm_locked_for_driving=lambda: self.mapping.mode == '3D' and self.mapping.state != IDLE,
            busy_driving=lambda: driver.running, before=lambda: looker.stop('keyboard control'),
            floor_z=self.grip_widget.floor_z, on_manual=self.grip_widget.moved_by_hand,
            actions=KeyboardActions(self.click_target_widget, driver, grip_object, looker, self.grip_widget,
                                    {PutHere.NAME: put_here, PutInto.NAME: put_into}),
            holding=lambda: self.grip_widget.held is not None,
            looking=lambda: looker.running, stop_looking=lambda: looker.stop('keyboard input', wait=False))
        self.grip_widget.stop_hooks.append(self.keyboard.end_manual)
        self.grip_widget.on_stop.append(self.keyboard.stop)
        self.click_target_widget.keyboard = self.keyboard

        self.robot_model = RobotModel(self.map_source)
        robot_model.FOLDER.mkdir(parents=True, exist_ok=True)
        self.mapping = Mapping(self.map_source, MapFiles(), take_arm=self.take_arm_for_mapping, stop_arm=self.grip_widget.stop,
                               before=self.stop_grip_suggestions, after=self.start_grip_suggestions)

        self.app = pn.serve({'/': self.page},
                            static_dirs={URL: str(robot_model.FOLDER)}, threaded=True, port=self.port,
                            allow_websocket_origin=["*"], show=False)

    def show_board_state(self, text):
        self.board_alert.param.update(object=text, visible=bool(text))

    def page(self):
        """The page of the panel, called for every browser that opens it (feature_definitions/gui_rework.md).

        The camera pictures and controls are the same objects on every page, so there is still only one sender of drive
        commands. The maps and the keyboard control belong to the page.
        """
        stop_button = pn.widgets.Button(name='STOP robot and arm', button_type='danger', width=300)
        stop_button.on_click(lambda event: (self.grip_widget.stop(), self.click_target_widget.stop_all()))
        keyboard = KeyboardWidget(self.keyboard, stream_url(robot_host(), "8080", RGB_TOPIC))
        depth_keyboard = KeyboardWidget(self.keyboard, stream_url(robot_host(), "8080", DEPTH_TOPIC, DEPTH_OPTIONS))
        keyboard.sensitivity.link(depth_keyboard.sensitivity, value='value')     # shown once, in the side bar
        pn.state.on_session_destroyed(lambda context: (keyboard.close(), depth_keyboard.close()))

        rgb = pn.Column(keyboard.panel(), self.click_target_widget.panel(), sizing_mode='stretch_width')
        slides = SlideView(titles=['RGB camera', 'Depth camera', '2D map', '3D map'], side_width=SIDE_WIDTH)
        map_2d = MapWidget(self.map_source, width=600, height=600, shown=lambda: slides.selected == 2).start()
        map_3d = WorldWidget(self.robot_model, width=600, height=560, shown=lambda: slides.selected == 3).start()
        depth = pn.Column(depth_keyboard.panel(), self.click_target_widget.depth_panel(), sizing_mode='stretch_width')
        slides.views = [rgb, depth, map_2d.panel(), map_3d.panel()]
        slides.previews = [
            self.preview_image(stream_url(robot_host(), "8080", RGB_TOPIC, '&width=240&height=150&quality=50')),
            self.preview_image(stream_url(robot_host(), "8080", DEPTH_TOPIC, DEPTH_OPTIONS)),
            MapWidget(self.map_source, width=230, height=170, preview=True).start().panel(),
            WorldWidget(self.robot_model, width=230, height=170, preview=True).start().panel()]

        cameras = pn.Column(keyboard.sensitivity, self.joints_widget.panel(), self.grip_widget.panel())
        maps = pn.Column(MappingWidget(self.mapping).start_updates().panel(), visible=False)

        def choose(event):
            cameras.visible, maps.visible = event.new < 2, event.new >= 2
        slides.param.watch(choose, 'selected')
        slides.side = [self.drive_widget.panel(), cameras, maps]

        top = pn.Row(stop_button, self.stop_app_button, self.board_alert, sizing_mode='stretch_width')
        return pn.Column(top, slides, sizing_mode='stretch_width')

    @staticmethod
    def preview_image(url):
        return pn.pane.HTML(f'<img src="{url}" style="width:230px; display:block" alt="no picture">', width=230, height=150)

    def stop_app_callback(self, event):
        print("stop app")
        self.executor.shutdown()  # ends executor.spin() in __init__, which then cleans up

    def shutdown(self):
        self.closing = True
        self.board_watch.stop()
        self.keyboard.stop('the panel ends')
        # Let the drive loop send its final zero command while the node still exists
        self.drive_widget._stop_event.set()
        self.drive_widget.periodic_thread.join(timeout=1.0)
        self.joints_widget._stop_event.set()
        self.grip_widget.stop()
        if self.mapping.state != IDLE:
            print('Stopping the mapping. For a large 3D map this can take up to a minute ...', flush=True)
        self.mapping.stop(wait=True)
        self.app.stop()
        self.stop_grip_suggestions()
        self.planner.close()
        self.arm_node.destroy_node()
        self.drive_node.destroy_node()
        self.depth_node.destroy_node()
        self.map_source.destroy_node()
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
