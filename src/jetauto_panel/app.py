#!/usr/bin/env python3
# encoding: utf-8
import math
import os
import signal
import subprocess
import sys
import threading

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

import panel as pn

from jetauto_panel.arm.joints_widget import HiwonderArmNode, JointsWidget
from jetauto_panel.drive.drive_widget import DriveNode, DriveWidget
from jetauto_panel.grip.grip_widget import GripWidget
from jetauto_panel.arm.looker import ArmLooker
from jetauto_panel.drive import approach as ap
from jetauto_panel.drive.approach_driver import ApproachDriver
from jetauto_panel.drive.keyboard_actions import KeyboardActions
from jetauto_panel.drive.keyboard_mode import KeyboardMode
from jetauto_panel.drive.page_alive import PageAlive, PageLine, alive_route
from jetauto_panel.drive.drive_process import DriveProcess
from jetauto_panel.drive.spot_driver import SpotDriver
from jetauto_panel.grip.plan import arm_and_object
from jetauto_panel.grip.planner import Planner
from jetauto_panel.grip.put_here import PutHere
from jetauto_panel.grip.put_into import PutInto
from jetauto_panel.drive.keyboard_socket import PATH as KEYBOARD_SOCKET, keyboard_route
from jetauto_panel.drive.keyboard_widget import KeyboardWidget
from jetauto_panel.grip.drive_closer import DriveCloser
from jetauto_panel.grip.grip_object import GripObject
from jetauto_panel.tracking.click_target_widget import ClickTargetWidget
from jetauto_panel.arm.mover import MotionError, Refused as ArmRefused
from jetauto_panel.navigation.annotations import AnnotationStore
from jetauto_panel.navigation.map_editor import MapDrawings, MapEditor
from jetauto_panel.navigation.into_closest import NAME as INTO_CLOSEST, IntoClosest
from jetauto_panel.navigation.locate import locate
from jetauto_panel.navigation.map_files import MapFiles, Refused
from jetauto_panel.navigation.map_memory import MapMemory
from jetauto_panel.navigation.map_source import ODOM, MapSource
from jetauto_panel.navigation.mapping_services import IDLE, Mapping
from jetauto_panel.navigation.mapping_widget import MappingWidget
from jetauto_panel.navigation.nav_client import NavClient
from jetauto_panel.navigation.nav_driver import NavDriver
from jetauto_panel.navigation.nav_services import NavServices
from jetauto_panel.navigation.route_drawing import RouteDrawing
from jetauto_panel.navigation.slam_client import SlamClient
from jetauto_panel.navigation.tidy import NAME as TIDY, Tidy
from jetauto_panel.navigation.world_widget import URL, RobotModel, WorldWidget
from jetauto_panel.robot import robot_model
from jetauto_panel.robot.run_log import RunLog
from jetauto_panel.robot.board_watch import BoardWatch, ask_driver
from jetauto_panel.robot.lidar_watch import LidarWatch
from jetauto_panel.navigation.map_widget import MapWidget
from jetauto_panel.search.search_control import SearchControl
from jetauto_panel.search.search_link import SearchLink
from jetauto_panel.search.search_widget import SearchWidget
from jetauto_panel.panels.camera_stream import robot_host, stream_url
from jetauto_panel.panels.slide_view import SlideView
from jetauto_panel.robot.camera_topics import RGB_TOPIC, DEPTH_TOPIC, DEPTH_OPTIONS


# Servos 1 - 5: the camera looks straight ahead (the vendor's action "horizontal", used for its 3D mapping, too)
MAPPING_POSE = (500, 750, 0, 375, 500)


SIDE_WIDTH = 450           # px, the controls beside the view (two joysticks of 200 px fit)


class StateNode(Node):
    """Receives the small messages that come very often (transforms, odometry, servo positions, speeds: 240 a second) in a
    thread of its own. An executor goes through everything it listens to for each message: with only these few that takes a
    fraction of the time (measured: 28 % of a core less), and they do not wait for the others."""

    def __init__(self):
        super().__init__('panel_state')
        self.own_executor = SingleThreadedExecutor()
        self.own_executor.add_node(self)
        self.thread = threading.Thread(target=self.work, daemon=True)

    def start(self):
        """After all subscriptions are made."""
        self.thread.start()

    def work(self):
        try:
            self.own_executor.spin()
        except ExternalShutdownException:
            pass

    def close(self):
        self.own_executor.shutdown(timeout_sec=1.0)
        self.thread.join(1.0)
        self.destroy_node()


class RobotApp:
    def __init__(self, port=22222):
        self.port = port
        self.closing = False

        # ROS must not end on Ctrl+C by itself: the map is saved and the wheels are stopped first, shutdown()
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        for number in (signal.SIGINT, signal.SIGTERM):
            signal.signal(number, signal.default_int_handler)      # KeyboardInterrupt ends spin()
        # One executor for all nodes. MultiThreadedExecutor is required so the async
        # service callbacks of the joints widget are processed while spinning.
        self.executor = MultiThreadedExecutor()
        self.arm_node = HiwonderArmNode()
        self.drive_node = DriveNode()
        self.executor.add_node(self.arm_node)
        self.executor.add_node(self.drive_node)
        self.state_node = StateNode()
        self.map_source = MapSource(self.state_node)  # map, lidar and robot position for the maps
        self.executor.add_node(self.map_source)
        self.nav_client = NavClient()  # goals for Nav2 ("Move to pose")
        self.executor.add_node(self.nav_client)

        self.build_panel()
        self.state_node.start()

        # Messages and response times in logs/panel.log
        self.run_log = RunLog(self.port, own=[n.get_name() for n in self.executor.get_nodes()] +
                              ['grip_suggestion', 'depth_colorizer']).start()
        self.executor.add_node(self.run_log)

        self.start_grip_suggestions()
        # The colored depth image for the camera pane, in a process of its own: it is work for every picture
        self.depth_process = subprocess.Popen(
            [sys.executable, '-m', 'jetauto_panel.robot.depth_colorizer', '--no-service-check',
             '--parent', str(os.getpid())], start_new_session=True)
        # The map and "Move to pose" are there without a click
        self.mapping.start_when_ready('2D')

        try:
            self.executor.spin()
        except KeyboardInterrupt:
            pass
        finally:
            self.shutdown()

    def start_grip_suggestions(self):
        # They need a lot of calculation, so they run in a process of their own (not stopped by Ctrl+C in this
        # terminal, shutdown() does that). While a 3D mapping runs they are stopped, it needs the computer's power.
        if self.closing:
            return
        self.grip_process = subprocess.Popen(
            [sys.executable, '-m', 'jetauto_panel.grip.suggestion_node',
             '--no-service-check'],  # already done for the panel
            start_new_session=True)

    def stop_grip_suggestions(self):
        self.end(self.grip_process)

    @staticmethod
    def end(process):
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=8.0)
        except subprocess.TimeoutExpired:
            process.kill()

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
        self.alerts = {}
        self.board_watch = BoardWatch(ask_driver(self.arm_node), lambda text: self.show_alert('board', text)).start()
        self.lidar_watch = LidarWatch(self.map_source.has_scan, lambda text: self.show_alert('lidar', text)).start()

        # the RGB pane: a click shows where the spot is (see feature_definitions/click_to_grip.md)
        rgb_url = stream_url(robot_host(), "8080", RGB_TOPIC)
        depth_url = stream_url(robot_host(), "8080", DEPTH_TOPIC, DEPTH_OPTIONS)
        self.click_target_widget = ClickTargetWidget(self.arm_node, rgb_url, depth_src=depth_url, state_node=self.state_node)
        self.drive_widget = DriveWidget(self.drive_node, joystick_size=200)

        self.joints_widget = JointsWidget(self.arm_node, joystick_size=200)

        self.grip_widget = GripWidget(self.arm_node, self.joints_widget, state_node=self.state_node)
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
        spot_driver.process = self.drive_process = DriveProcess().warm_up()

        def arm_now():
            pulses = self.click_target_widget.follower.pulses
            return None if pulses is None else driver.arm_points(pulses)
        spot_driver.arm_points = arm_now
        # "Grip" of something out of reach drives there first
        self.grip_widget.drive_closer = DriveCloser(self.grip_widget, spot_driver, self.click_target_widget.follower)
        put_here = PutHere(self.grip_widget, spot_driver, self.click_target_widget.follower, looker)
        put_here.on_text = lambda text: tell(f'{PutHere.NAME}: {text}')
        self.click_target_widget.put_here = put_here
        # "Put into / behind": drive up to a container and over its rim
        put_into = PutInto(self.grip_widget, spot_driver, self.click_target_widget.follower, looker)
        put_into.planner = self.grip_widget.planner = self.planner = Planner(processes=True).warm_up()
        put_into.on_text = lambda text: tell(f'{PutInto.NAME}: {text}')
        self.click_target_widget.put_into = put_into
        self.grip_widget.stop_hooks.append(driver.stop)
        self.grip_widget.stop_hooks.append(looker.stop)

        actions = KeyboardActions(self.click_target_widget, driver, grip_object, looker, self.grip_widget,
                                  {PutHere.NAME: put_here, PutInto.NAME: put_into})
        # Keyboard control (feature_definitions/keyboard_control.md). STOP and grip actions end it, too
        self.keyboard = KeyboardMode(
            self.drive_node, self.drive_widget, self.arm_node, self.joints_widget, arm_lock=self.grip_widget.busy,
            arm_locked_for_driving=lambda: self.mapping.mode == '3D' and self.mapping.state != IDLE,
            busy_driving=lambda: driver.running,
            # a "Move to pose" drive ends, and its arm is free, before the keys take over
            before=lambda: (self.tidy.stop('keyboard control', wait=True), self.into_closest.stop('keyboard control', wait=True),
                            self.nav_driver.stop('keyboard control', wait=True), looker.stop('keyboard control')),
            floor_z=self.grip_widget.floor_z, on_manual=self.grip_widget.moved_by_hand,
            actions=actions,
            holding=lambda: self.grip_widget.held is not None,
            looking=lambda: looker.running, stop_looking=lambda: looker.stop('keyboard input', wait=False))
        self.grip_widget.stop_hooks.append(self.keyboard.end_manual)
        self.grip_widget.on_stop.append(self.keyboard.stop)
        self.click_target_widget.keyboard = self.keyboard

        self.robot_model = RobotModel(self.map_source)
        robot_model.FOLDER.mkdir(parents=True, exist_ok=True)
        # What is drawn into the 2D map (feature_definitions/map_annotations.md): saved with the map
        files = MapFiles()
        self.annotations = AnnotationStore(files.maps, files.annotation_backups)
        memory = MapMemory(files.maps)
        if memory.load() is None:            # else they come back with the last map
            self.annotations.warn_restarted()
        # "Search" (feature_definitions/search_mode.md): notes objects and containers in the map while somebody drives
        self.search = SearchControl(self.annotations)
        self.search_link = SearchLink(self.search)
        self.executor.add_node(self.search_link)
        self.map_source.detections = self.search.take
        self.mapping = Mapping(self.map_source, files, take_arm=self.take_arm_for_mapping, stop_arm=self.grip_widget.stop,
                               before=self.before_mapping, after=self.after_mapping,
                               annotations=self.annotations, memory=memory, slam=SlamClient(), find=self.find_in_map)
        # "Move to pose" (feature_definitions/move_to_pose.md): Nav2 and its relay run as long as a mapping does
        self.nav_services = NavServices()
        self.nav_driver = NavDriver(
            self.drive_node, self.drive_widget, self.nav_client, self.nav_services, self.mapping, self.map_source,
            self.grip_widget, self.click_target_widget.follower, MAPPING_POSE,
            drawn_in=lambda: self.annotations.map_info['frame'],
            busy=[(lambda: driver.running, 'The robot drives by itself ("Move Here"), STOP it first'),
                  (lambda: self.keyboard.driving_by_hand, 'Keyboard control is on')])
        # "Put into closest container" on an object of the map (feature_definitions/put_into_closest.md)
        self.into_closest = IntoClosest(self.annotations, self.map_source, self.nav_driver, self.grip_widget,
                                        self.click_target_widget, actions, self.mapping)
        self.into_closest.spot_driver = spot_driver
        self.into_closest.planner, self.into_closest.put_into = self.planner, put_into
        # "Tidy area" (feature_definitions/tidy_area.md). It drives only while a page is open
        self.page_alive = PageAlive()
        self.tidy = Tidy(self.into_closest, self.annotations, start_search=self.search_for_tidying,
                         no_page=self.page_alive.problem, broken=lambda: self.board_watch.text,
                         touched=lambda: self.drive_widget.touched_at)
        self.grip_widget.on_stop.append(lambda: (self.tidy.stop('STOP'), self.into_closest.stop('STOP'), self.nav_driver.stop('STOP')))

        self.app = pn.serve({'/': self.page},
                            static_dirs={URL: str(robot_model.FOLDER)}, threaded=True, port=self.port,
                            allow_websocket_origin=["*"], show=False, extra_patterns=[keyboard_route(self.keyboard), alive_route(self.page_alive)])

    def find_in_map(self, stored, thorough=False):
        """The robot's place (x, y, yaw) in a stored map, from what the lidar sees now; None if it is not sure."""
        scan, before = self.map_source.scan, self.map_source.robot(ODOM)
        if scan is None or before is None or not self.map_source.has_scan():
            return None
        points = ap.lidar_points(scan.ranges, scan.angle_min, scan.angle_increment, max(scan.range_min, 0.1), 8.0)
        points = ap.without_robot(points)
        pulses = self.click_target_widget.follower.pulses
        if pulses is not None:
            points = ap.without_arm(points, arm_and_object(self.grip_widget.held, pulses))
        found = locate(stored.grid, stored.resolution, stored.origin, points, thorough)
        after = self.map_source.robot(ODOM)
        if found is None or not found.sure or after is None:
            return None
        moved = math.hypot(*(after[:2, 3] - before[:2, 3]))
        turned = math.acos(max(-1.0, min(1.0, float(after[:2, 0] @ before[:2, 0]))))
        return found.pose if moved < 0.05 and turned < math.radians(5) else None      # it was driven meanwhile

    def search_for_tidying(self):
        """Switches the search on. Returns why not."""
        why = self.why_no_search()
        if not why and not self.search.on:
            self.search.start()
        return why

    def put_into_closest(self, marker):
        if self.tidy.running:
            raise Refused(f'"{TIDY}" is running, stop it first')
        self.into_closest.start(marker)

    def driving_text(self):
        """The line above the map, '' if "Move to pose" has more to say."""
        return self.tidy.status() or self.into_closest.status()

    def move_to_pose(self, pose):
        if self.tidy.running:
            raise Refused(f'"{TIDY}" is running, stop it first')
        if self.into_closest.running:
            raise Refused(f'"{INTO_CLOSEST}" is running, stop it first')
        self.nav_driver.move(pose)

    def stop_driving(self):
        self.tidy.stop()
        self.into_closest.stop()
        self.nav_driver.stop()

    def before_mapping(self):
        if self.mapping.mode == '3D':        # a 2D mapping runs all the time, gripping has to work then
            self.stop_grip_suggestions()
            self.search.stop(self.why_no_search())
        self.nav_services.start(lidar_map=self.mapping.mode == '2D')

    def why_no_search(self):
        in_3d = self.mapping.mode == '3D' and self.mapping.state != IDLE
        return 'Not during a 3D mapping: it needs the computer\'s power' if in_3d else ''

    def after_mapping(self):
        self.nav_driver.stop('the mapping has ended')
        self.nav_services.stop()
        if self.mapping.mode == '3D':
            self.start_grip_suggestions()

    def show_alert(self, who, text):
        self.alerts[who] = text
        text = '. '.join(filter(None, self.alerts.values()))
        self.board_alert.param.update(object=text, visible=bool(text))

    def page(self):
        """The page of the panel, called for every browser that opens it (feature_definitions/gui_rework.md).

        The camera pictures and controls are the same objects on every page, so there is still only one sender of drive
        commands. The maps and the keyboard control belong to the page.
        """
        stop_button = pn.widgets.Button(name='STOP robot and arm', button_type='danger', width=300)
        stop_button.on_click(lambda event: (self.grip_widget.stop(), self.click_target_widget.stop_all()))
        keyboard = KeyboardWidget(self.keyboard, stream_url(robot_host(), "8080", RGB_TOPIC), KEYBOARD_SOCKET)
        depth_keyboard = KeyboardWidget(self.keyboard, stream_url(robot_host(), "8080", DEPTH_TOPIC, DEPTH_OPTIONS), KEYBOARD_SOCKET)
        keyboard.sensitivity.link(depth_keyboard.sensitivity, value='value')     # shown once, in the side bar
        pn.state.on_session_destroyed(lambda context: (keyboard.close(), depth_keyboard.close()))

        rgb = pn.Column(keyboard.panel(), self.click_target_widget.panel(), sizing_mode='stretch_width')
        slides = SlideView(titles=['RGB camera', 'Depth camera', '2D map', '3D map'], side_width=SIDE_WIDTH)
        map_2d = MapWidget(self.map_source, fill=True, shown=lambda: slides.selected == 2).start()
        map_3d = WorldWidget(self.robot_model, width=600, height=560, shown=lambda: slides.selected == 3).start()
        editor = MapEditor(map_2d, self.annotations, move=self.move_to_pose, stop=self.stop_driving,
                           files=False, put_away=self.put_into_closest, tidy=self.tidy.start).start()
        route = RouteDrawing(map_2d.plot, self.nav_driver, self.driving_text).start()
        small_map = MapWidget(self.map_source, width=230, height=170, preview=True).start()
        MapDrawings(small_map.plot, self.annotations, small=True).start()
        depth = pn.Column(depth_keyboard.panel(), self.click_target_widget.depth_panel(), sizing_mode='stretch_width')
        slides.views = [rgb, depth, pn.Column(route.text, editor.view(), sizing_mode='stretch_width'), map_3d.panel()]
        slides.previews = [
            self.preview_image(stream_url(robot_host(), "8080", RGB_TOPIC, '&width=240&height=150&quality=50')),
            self.preview_image(stream_url(robot_host(), "8080", DEPTH_TOPIC, DEPTH_OPTIONS)),
            small_map.panel(),
            WorldWidget(self.robot_model, width=230, height=170, preview=True).start().panel()]

        cameras = pn.Column(keyboard.sensitivity, self.joints_widget.panel(), self.grip_widget.panel())
        maps = pn.Column(MappingWidget(self.mapping, width=SIDE_WIDTH - 30).start_updates().panel(), editor.side, visible=False)
        search = SearchWidget(self.search, self.why_no_search, width=SIDE_WIDTH - 30).start_updates().panel()
        maps.insert(1, search)
        editor.side.visible = search.visible = False

        def choose(event):
            cameras.visible, maps.visible = event.new < 2, event.new >= 2
            editor.side.visible = search.visible = event.new == 2
        slides.param.watch(choose, 'selected')
        slides.side = [self.drive_widget.panel(), cameras, maps]

        top = pn.Row(stop_button, self.stop_app_button, self.board_alert, PageLine(), sizing_mode='stretch_width')
        return pn.Column(top, slides, sizing_mode='stretch_width')

    @staticmethod
    def preview_image(url):
        return pn.pane.HTML(f'<img src="{url}" style="width:230px; display:block" alt="no picture">', width=230, height=150)

    def stop_app_callback(self, event):
        print("stop app")
        self.executor.shutdown()  # ends executor.spin() in __init__, which then cleans up

    def shutdown(self):
        self.closing = True
        self.run_log.close()
        self.board_watch.stop()
        self.lidar_watch.stop()
        self.keyboard.stop('the panel ends')
        self.tidy.stop('the panel ends')
        self.into_closest.stop('the panel ends')
        self.nav_driver.close()
        self.search.stop()                   # needs a moment, close() below waits for it
        # Let the drive loop send its final zero command while the node still exists
        self.drive_widget._stop_event.set()
        self.drive_widget.periodic_thread.join(timeout=1.0)
        self.joints_widget._stop_event.set()
        self.grip_widget.stop()
        if self.mapping.state != IDLE:
            print('Stopping the mapping. For a large 3D map this can take up to a minute ...', flush=True)
        self.mapping.stop(wait=True)
        self.nav_services.stop()
        self.app.stop()
        self.stop_grip_suggestions()
        self.end(self.depth_process)
        self.search.close()
        self.planner.close()
        self.drive_process.close()
        self.state_node.close()
        self.arm_node.destroy_node()
        self.drive_node.destroy_node()
        self.map_source.destroy_node()
        self.nav_client.destroy_node()
        self.search_link.destroy_node()
        self.run_log.destroy_node()
        rclpy.try_shutdown()


def main():
    from jetauto_panel.robot.services import ensure_robot_services, stop_unused_in_background
    ensure_robot_services(kinematics=True)  # controller, camera stream, lidar, IK / FK
    stop_unused_in_background()
    RobotApp()


if __name__ == '__main__':
    main()
