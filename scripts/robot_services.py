#!/usr/bin/env python3
# encoding: utf-8
"""Checks that the ROS 2 services a widget depends on are running, and starts them if not.

    from robot_services import ensure_robot_services
    ensure_robot_services(kinematics=True)   # bringup is always needed

What is started here is stopped again when the script ends. What was already running
(started by hand or by start_app_node.service) is never touched.
"""
import atexit
import os
import signal
import subprocess
import tempfile
import time

SPECS = {
    'bringup': dict(
        # servo / chassis controller and the servo state service
        services=['/controller_manager/init_finish', '/ros_robot_controller/bus_servo/get_state'],
        command=['ros2', 'launch', 'bringup', 'bringup.launch.py'],
        process=r'ros2 launch bringup bringup\.launch\.py',
        systemd='start_app_node.service',  # starts the same launch file at boot
        start_timeout=120.0,
    ),
    'kinematics': dict(
        services=['/kinematics/set_pose_target', '/kinematics/set_joint_value_target'],
        command=['ros2', 'launch', 'kinematics', 'kinematics_node.launch.py'],
        process=r'ros2 launch kinematics kinematics_node\.launch\.py|search_kinematics_solutions',
        systemd=None,
        start_timeout=60.0,
    ),
}

_started = []  # (name, process) of everything started by this script, in start order


def _log(message):
    print(f'[robot_services] {message}', flush=True)


def _services_available(names, timeout):
    """True once all service names show up in the ROS graph, False after timeout seconds."""
    from rclpy.context import Context
    import rclpy

    # Own context, so this does not interfere with the rclpy.init() of the widget itself
    context = Context()
    context.init()
    try:
        node = rclpy.create_node('robot_services_check', context=context)
        try:
            deadline = time.monotonic() + timeout
            while True:
                present = {name for name, _ in node.get_service_names_and_types()}
                if all(name in present for name in names):
                    return True
                if time.monotonic() >= deadline:
                    return False
                time.sleep(0.2)
        finally:
            node.destroy_node()
    finally:
        if context.ok():
            context.shutdown()


def _already_launching(spec):
    """True if somebody else is bringing the service up right now (it is just not finished)."""
    if spec['systemd']:
        state = subprocess.run(['systemctl', 'is-active', spec['systemd']],
                               capture_output=True, text=True).stdout.strip()
        if state in ('active', 'activating'):
            return True
    return subprocess.run(['pgrep', '-f', spec['process']], capture_output=True).returncode == 0


def _tail(path, lines=15):
    try:
        with open(path) as f:
            return ''.join(f.readlines()[-lines:])
    except OSError:
        return ''


def _wait_until_available(name, spec, process=None):
    deadline = time.monotonic() + spec['start_timeout']
    next_report = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if process is not None and process.poll() is not None:
            return False
        if _services_available(spec['services'], timeout=1.0):
            return True
        if time.monotonic() >= next_report:
            _log(f'{name}: waiting for {spec["services"]} ...')
            next_report += 5.0
    return False


def _start(name, spec):
    log_path = os.path.join(tempfile.gettempdir(), f'jetauto_{name}.log')
    _log(f'{name}: not running, starting "{" ".join(spec["command"])}" (output in {log_path})')
    try:
        log_file = open(log_path, 'w')
        # own session: Ctrl+C in this terminal must not reach it, we stop it ourselves
        process = subprocess.Popen(spec['command'], stdout=log_file, stderr=subprocess.STDOUT,
                                   start_new_session=True)
    except FileNotFoundError:
        raise RuntimeError(f'{name}: command "{spec["command"][0]}" not found. '
                           'Is ROS 2 sourced in this shell?')
    _started.append((name, process))

    if not _wait_until_available(name, spec, process):
        if process.poll() is not None:
            raise RuntimeError(f'{name}: launch ended with code {process.returncode}:\n{_tail(log_path)}')
        raise RuntimeError(f'{name}: not available after {spec["start_timeout"]:.0f} s, see {log_path}')
    _log(f'{name}: running')


def _ensure(name):
    spec = SPECS[name]
    if _services_available(spec['services'], timeout=3.0):  # a few seconds for ROS discovery
        _log(f'{name}: already running')
        return

    if _already_launching(spec):
        _log(f'{name}: is starting up (started elsewhere), waiting for it')
        if not _wait_until_available(name, spec):
            raise RuntimeError(f'{name}: still not available after {spec["start_timeout"]:.0f} s')
        _log(f'{name}: running')
        return

    _start(name, spec)


def _stop_started():
    # last started is stopped first
    for name, process in reversed(_started):
        if process.poll() is not None:
            continue
        _log(f'{name}: stopping')
        for sig, wait_s in ((signal.SIGINT, 20.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
            try:
                os.killpg(process.pid, sig)  # the launch file and everything it started
                process.wait(timeout=wait_s)
                break
            except subprocess.TimeoutExpired:
                continue
            except ProcessLookupError:
                break
    _started.clear()


def ensure_robot_services(bringup=True, kinematics=False):
    """Makes sure the needed ROS 2 services run, starting what is missing.

    bringup:    servo / chassis controller, lidar, cameras, web video server
    kinematics: inverse / forward kinematics for the arm (needs bringup)
    Raises RuntimeError if something is neither running nor startable.
    """
    try:
        import rclpy  # noqa: F401
    except ImportError:
        _log('rclpy not available (is ROS 2 sourced?), cannot check the services')
        return

    atexit.register(_stop_started)
    if bringup or kinematics:  # the kinematics node waits for the controller
        _ensure('bringup')
    if kinematics:
        _ensure('kinematics')
