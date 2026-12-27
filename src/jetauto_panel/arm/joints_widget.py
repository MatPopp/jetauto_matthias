#!/usr/bin/env python3
# encoding: utf-8
import math
import json
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from servo_controller_msgs.msg import ServosPosition
from servo_controller.bus_servo_control import set_servo_position
from ros_robot_controller_msgs.srv import GetBusServoState
from ros_robot_controller_msgs.msg import GetBusServoCmd
from kinematics_msgs.srv import SetRobotPose, SetJointValue
from kinematics.kinematics_control import set_pose_target, set_joint_value_target
from kinematics.transform import qua2rpy

import panel as pn
from jetauto_panel.panels.joystick import Joystick


class HiwonderArmNode(Node):
    def __init__(self):
        super().__init__('servo_widget')
        self.cb_group = ReentrantCallbackGroup()

        # 1. Servo command publisher (replaces MultiRawIdPosDur)
        self.joints_pub = self.create_publisher(
            ServosPosition,
            'servo_controller',
            1
        )

        # 2. Service client to read initial servo positions
        self.get_servo_client = self.create_client(
            GetBusServoState,
            '/ros_robot_controller/bus_servo/get_state',
            callback_group=self.cb_group
        )

        # 3. Service client for Hiwonder ROS 2 Inverse Kinematics
        self.ik_client = self.create_client(
            SetRobotPose,
            '/kinematics/set_pose_target',
            callback_group=self.cb_group
        )

        # 4. Service client for forward kinematics (servo pulses -> gripper pose)
        self.fk_client = self.create_client(
            SetJointValue,
            '/kinematics/set_joint_value_target',
            callback_group=self.cb_group
        )

        self.get_logger().info('Hiwonder ROS 2 arm widget node started')

    def send_servos(self, duration_sec: float, servo_tuples):
        """Wrapper around Hiwonder's ROS 2 set_servo_position helper."""
        set_servo_position(self.joints_pub, duration_sec, servo_tuples)

    def query_servo_positions(self, servo_ids, callback):
        """Asynchronously fetches current positions of the given servo IDs."""
        if not self.get_servo_client.service_is_ready():
            self.get_logger().warn('get_state service not ready yet')
            return

        req = GetBusServoState.Request()
        for sid in servo_ids:
            cmd = GetBusServoCmd()
            cmd.id = sid
            cmd.get_position = 1
            req.cmd.append(cmd)

        future = self.get_servo_client.call_async(req)
        future.add_done_callback(callback)

    def solve_ik_async(self, position, pitch_deg, pitch_range_deg, callback):
        """Asynchronously calls Hiwonder's /kinematics/set_pose_target service."""
        if not self.ik_client.service_is_ready():
            self.get_logger().warn('Kinematics service not ready yet')
            return False

        # Hiwonder helper builds the SetRobotPose request cleanly
        req = set_pose_target(position, pitch_deg, pitch_range_deg, 1.0)
        future = self.ik_client.call_async(req)
        future.add_done_callback(callback)
        return True


    def solve_fk_async(self, pulses, callback):
        """Asynchronously calls the forward kinematics service for servos 1-5."""
        if not self.fk_client.service_is_ready():
            self.get_logger().warn('Forward kinematics service not ready yet')
            return

        future = self.fk_client.call_async(set_joint_value_target(pulses))
        future.add_done_callback(callback)


class JointsWidget:
    def __init__(self, ros_node: HiwonderArmNode, joystick_size=300):
        self.joystick_size = joystick_size
        self.node = ros_node
        self.lin_vel = 0.3  # m per second
        self.ang_vel = 30.0  # degrees per second

        self.last_t = time.time()
        self.last_IK = time.time()
        self.ik_in_flight = False
        self.ik_pending = False  # a pose change arrived while a request was in flight
        self.ik_lock = threading.Lock()
        self.last_good_pose = None  # last (y, z, alpha) that IK could solve
        self.mirror_targets = None  # servo values waiting to be shown on the servo sliders
        self.last_mirror = 0.0
        # Set while the code (not the user) moves sliders, separately for each thread
        self.sync = threading.local()
        self.paused = False  # an automatic arm motion is running: command nothing from here
        self.interrupt = None  # called when the user touches a joystick or slider while paused: ends that motion

        self.servo_id_list = list(range(1, 6))
        self.servo_goal_dict = {sid: 500 for sid in self.servo_id_list}
        self.servo_pos_dict = {sid: 500 for sid in self.servo_id_list}
        self.slider_dict = {}
        self.pos_indicator_dict = {}

        self.build_panel()

        # Fetch initial servo states once services are available. This runs in its own
        # thread, because the replies only arrive while the node is spinning.
        threading.Thread(target=self.init_from_robot, daemon=True).start()

    def init_from_robot(self):
        """Reads the real servo positions, retrying until every servo has answered."""
        for client in (self.node.get_servo_client, self.node.fk_client):
            while not client.wait_for_service(timeout_sec=1.0):
                self.node.get_logger().info(f'Waiting for {client.srv_name} ...')

        missing = list(self.servo_id_list)
        while missing and rclpy.ok():
            done = threading.Event()
            futures = []

            def on_reply(future):
                futures.append(future)
                done.set()

            self.node.query_servo_positions(missing, on_reply)
            if done.wait(timeout=2.0):
                missing = self.apply_servo_states(missing, futures[0])
            if missing:
                self.node.get_logger().warn(f'No position yet from servos {missing}, retrying')
                time.sleep(0.5)

        if not missing:
            self.update_pose_sliders()

    def apply_servo_states(self, servo_ids, future):
        """Shows the positions from a get_state reply. Returns the IDs still missing."""
        missing = list(servo_ids)
        try:
            response = future.result()
            if not (response and response.success):
                return missing

            self.sync.active = True  # show the positions, do not command them
            try:
                # The reply holds one state per requested ID, in the same order
                for sid, state in zip(servo_ids, response.state):
                    if not state.position:
                        continue
                    pos = min(999, max(0, int(state.position[0])))
                    self.servo_goal_dict[sid] = pos
                    self.servo_pos_dict[sid] = pos
                    self.slider_dict[sid].value = pos
                    self.pos_indicator_dict[sid].value = str(pos)
                    missing.remove(sid)
            finally:
                self.sync.active = False
        except Exception as e:
            self.node.get_logger().error(f'Failed to read initial servo states: {e}')
        return missing

    def build_panel(self):
        self.linear_move_joystick = Joystick(size=self.joystick_size)
        self.rotate_joystick = Joystick(size=self.joystick_size)
        self.joystick_row = pn.Row(self.rotate_joystick, self.linear_move_joystick)

        self.y_slider = pn.widgets.FloatSlider(name="y in m", width=195, start=-0.1, end=0.6, value=0.2, step=0.001)
        self.y_slider.param.watch(self.IK_callback, "value")

        self.z_slider = pn.widgets.FloatSlider(name="z in m", width=195, start=-0.05, end=0.6, value=0.4, step=0.001)
        self.z_slider.param.watch(self.IK_callback, "value")

        self.phi_slider = pn.widgets.FloatSlider(name="phi left / right", width=195, start=-90, end=90, value=0, direction="rtl")
        self.phi_slider.param.watch(self.IK_callback, "value")

        self.alpha_slider = pn.widgets.FloatSlider(name="alpha / down", width=195, start=-90, end=90, value=0, step=0.1)
        self.alpha_slider.param.watch(self.IK_callback, "value")

        self.gripper_slider = pn.widgets.IntSlider(name="grip", start=0, end=999, value=500)
        self.gripper_slider.param.watch(self.IK_callback, "value")

        self.angle_col = pn.Column(self.alpha_slider, self.phi_slider)
        self.lin_col = pn.Column(self.z_slider, self.y_slider)
        self.arm_row = pn.Row(self.angle_col, self.lin_col)
        self.IK_col = pn.Column(self.gripper_slider, self.arm_row)
        self.col = pn.Column(self.joystick_row, self.IK_col)

        # Build individual servo sliders immediately (updated once get_state returns)
        self.init_sliders()

        # Start joystick polling thread
        self._stop_event = threading.Event()
        self.periodic_thread = threading.Thread(target=self.periodic_loop, daemon=True)
        self.periodic_thread.start()

    def periodic_loop(self):
        while not self._stop_event.is_set() and rclpy.ok():
            self.periodic_callback()
            self.flush_mirror()
            time.sleep(0.05)  # 20 Hz, matching the 0.05 s servo duration

    def periodic_callback(self):
        try:
            if not self.linear_move_joystick.value or not self.rotate_joystick.value:
                return

            lin_dict = json.loads(self.linear_move_joystick.value)
            ang_dict = json.loads(self.rotate_joystick.value)

            now = time.time()
            dt = now - self.last_t
            self.last_t = now
            if self.paused:
                if self.interrupt and max(abs(float(lin_dict["x"])), abs(float(lin_dict["y"])),
                                          abs(float(ang_dict["x"])), abs(float(ang_dict["y"]))) > 10:
                    self.interrupt()
                return

            v_up = self.lin_vel * float(lin_dict["y"]) / 100.0
            v_forward = self.lin_vel * float(lin_dict["x"]) / 100.0
            omega_alpha = self.ang_vel * float(ang_dict["y"]) / 100.0
            omega_phi = -self.ang_vel * float(ang_dict["x"]) / 100.0

            alpha_rad = math.radians(self.alpha_slider.value)
            new_values = (
                (self.y_slider, self.y_slider.value + dt * (self.lin_vel * v_forward * math.cos(alpha_rad) - self.lin_vel * v_up * math.sin(alpha_rad))),
                (self.z_slider, self.z_slider.value + dt * (self.lin_vel * v_forward * math.sin(alpha_rad) + self.lin_vel * v_up * math.cos(alpha_rad))),
                (self.alpha_slider, self.alpha_slider.value + omega_alpha * dt),
                (self.phi_slider, self.phi_slider.value + omega_phi * dt),
            )

            # Apply all four at once and ask IK once, not once per slider
            changed = False
            self.sync.active = True
            try:
                for slider, value in new_values:
                    value = min(slider.end, max(slider.start, value))
                    if value != slider.value:
                        slider.value = value
                        changed = True
            finally:
                self.sync.active = False
            if changed:
                self.request_ik()

        except Exception as e:
            self.node.get_logger().warn(f'Joystick loop error: {e}', throttle_duration_sec=5.0)

    def flush_mirror(self):
        """Shows the latest IK servo values on the servo sliders, at most 5 times per second."""
        if self.mirror_targets is None or time.time() - self.last_mirror < 0.2:
            return
        targets, self.mirror_targets = self.mirror_targets, None
        self.last_mirror = time.time()
        self.sync.active = True
        try:
            for sid, pos in targets.items():
                if sid in self.slider_dict:
                    self.servo_goal_dict[sid] = pos
                    self.slider_dict[sid].value = pos
        finally:
            self.sync.active = False

    def IK_callback(self, event):
        # The pose sliders are only following the servos: do not command anything
        if getattr(self.sync, 'active', False):
            return
        self.request_ik()

    def pause(self):
        """Sliders and joysticks command nothing until resume(), for automatic arm motions."""
        self.paused = True
        self.ik_pending = False
        self.mirror_targets = None

    def resume(self, targets):
        """Shows the servo values {id: position} that were commanded meanwhile and takes over from there."""
        self.mirror_targets = None
        self.sync.active = True
        try:
            for sid, pos in targets.items():
                pos = min(999, max(0, int(pos)))
                if sid == 10:
                    self.gripper_slider.value = pos
                elif sid in self.slider_dict:
                    self.servo_goal_dict[sid] = pos
                    self.slider_dict[sid].value = pos
        finally:
            self.sync.active = False
            self.paused = False
        self.update_pose_sliders()

    def request_ik(self):
        if self.paused:
            return
        with self.ik_lock:
            # A reply that has not come back for a second is treated as lost
            if self.ik_in_flight and time.time() - self.last_IK < 1.0:
                self.ik_pending = True  # send the newest pose as soon as the reply arrives
                return
            self.ik_in_flight = True
            self.ik_pending = False
            self.last_IK = time.time()

        target = (float(self.y_slider.value), float(self.z_slider.value), float(self.alpha_slider.value))

        # Note: Hiwonder ROS 2 kinematics uses [x, y, z] in meters and pitch in degrees
        sent = self.node.solve_ik_async(
            [0.0, target[0], target[1]],
            target[2],
            [-90.0, 90.0],
            lambda future: self.on_ik_result(future, target)
        )
        if not sent:
            with self.ik_lock:
                self.ik_in_flight = False

    def on_ik_result(self, future, target):
        try:
            res = future.result()
            if self.paused:
                pass  # an automatic motion has started since the request
            elif res and res.success and res.pulse:
                self.last_good_pose = target
                # res.pulse returns calculated pulse widths [joint1, joint2, joint3, joint4, ...]
                pulses = [max(0, int(p)) for p in res.pulse]
                phi_servo_val = int((self.phi_slider.value + 90.0) / 180.0 * 1000.0)

                targets = {
                    1: phi_servo_val,
                    2: pulses[1],
                    3: pulses[2],
                    4: pulses[3],
                    10: int(self.gripper_slider.value),
                }
                # Stay within the slider range, so sliders and servos get the same values
                targets = {sid: min(999, max(0, pos)) for sid, pos in targets.items()}

                # Duration in ROS 2 set_servo_position is in SECONDS (e.g., 0.05s), not ms
                self.node.send_servos(0.05, tuple(targets.items()))

                # The servo sliders follow later (flush_mirror), to keep the browser traffic low
                self.mirror_targets = targets
            elif res and res.success and self.last_good_pose is not None:
                # No solution: the pose is out of reach. Put the sliders back on the last
                # reachable pose, otherwise they keep winding up while the arm stands still.
                self.sync.active = True
                try:
                    self.y_slider.value, self.z_slider.value, self.alpha_slider.value = self.last_good_pose
                finally:
                    self.sync.active = False
        except Exception as e:
            self.node.get_logger().error(f'IK service call failed: {e}')
        finally:
            with self.ik_lock:
                self.ik_in_flight = False
                again = self.ik_pending
            if again:
                self.request_ik()

    def init_sliders(self):
        for sid in self.servo_id_list:
            goal = self.servo_goal_dict[sid]
            slider = pn.widgets.IntSlider(name=f"Servo {sid}", start=0, end=999, step=1, value=goal)
            slider.param.watch(self.slider_callback, "value")
            self.slider_dict[sid] = slider

            pos_indicator = pn.widgets.StaticText(name=f"curr pos {sid}", value=str(self.servo_pos_dict[sid]))
            self.pos_indicator_dict[sid] = pos_indicator
            self.col.append(pn.Row(slider, pos_indicator))

    def slider_callback(self, event):
        try:
            # Command only the servo whose slider changed, so the others do not move
            sid = next(s for s, slider in self.slider_dict.items() if slider is event.obj)
            pos = int(event.new)
            self.servo_goal_dict[sid] = pos
            self.pos_indicator_dict[sid].value = str(pos)

            # The servo slider is only following IK or the initial read: nothing to send
            if self.paused and self.interrupt and not getattr(self.sync, 'active', False):
                self.interrupt()
            if self.paused or getattr(self.sync, 'active', False):
                return

            # Duration in seconds (0.05s = 50ms)
            self.node.send_servos(0.05, ((sid, pos),))
            self.update_pose_sliders()
        except Exception as e:
            self.node.get_logger().error(f'Slider publish error: {e}')
	    
    def update_pose_sliders(self):
        """Move y, z, alpha and phi to the pose given by the servo positions."""
        pulses = [self.servo_goal_dict[sid] for sid in self.servo_id_list]
        self.node.solve_fk_async(pulses, lambda future: self.on_fk_result(future, pulses[0]))

    def on_fk_result(self, future, base_pulse):
        try:
            res = future.result()
            if not (res and res.success and res.solution):
                return

            # Reach is measured along the direction the base servo points to (240 deg per 1000 pulses)
            yaw = math.radians((base_pulse - 500) * 0.24)
            reach = res.pose.position.x * math.cos(yaw) + res.pose.position.y * math.sin(yaw)
            pitch = qua2rpy(res.pose.orientation)[1]
            phi = base_pulse * 180.0 / 1000.0 - 90.0  # inverse of the mapping in on_ik_result

            self.last_good_pose = (round(reach, 3), round(res.pose.position.z, 3), round(pitch, 1))
            self.sync.active = True
            try:
                for slider, value in (
                    (self.y_slider, round(reach, 3)),
                    (self.z_slider, round(res.pose.position.z, 3)),
                    (self.alpha_slider, round(pitch, 1)),
                    (self.phi_slider, round(phi, 1)),
                ):
                    slider.value = min(slider.end, max(slider.start, value))
            finally:
                self.sync.active = False
        except Exception as e:
            self.node.get_logger().error(f'FK service call failed: {e}')

    def panel(self):
        return self.col
        
def main(args=None):
    rclpy.init(args=args)
    arm_node = HiwonderArmNode()
    # MultiThreadedExecutor is required so async service callbacks resolve while spinning
    executor = MultiThreadedExecutor()
    executor.add_node(arm_node)
    wid = JointsWidget(arm_node).panel()
    server = pn.serve(
        wid,
        port=22222,
        allow_websocket_origin=["*"],
        threaded=True,
        show=True
        )
    print(wid)
      
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()
        arm_node.destroy_node()
        rclpy.shutdown()
if __name__ == '__main__':
    from jetauto_panel.robot.services import ensure_robot_services
    ensure_robot_services(kinematics=True)  # servo controller and IK / FK
    main()
