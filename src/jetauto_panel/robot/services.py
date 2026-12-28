#!/usr/bin/env python3
# encoding: utf-8
"""Checks that the ROS 2 services a widget depends on are running, and starts them if not.

    from jetauto_panel.robot.services import ensure_robot_services
    ensure_robot_services(kinematics=True)   # bringup is always needed

What is started here is stopped again when the script ends. What was already running
(started by hand) is never touched. The exception is the stack that the robot starts at boot
(start_app_node.service): it is stopped first (`sudo -n systemctl stop`, which needs passwordless sudo,
the scripts themselves run as a normal user), and then our own stack is started. If that is not
possible, the boot stack is used as it is.
"""
import atexit
import os
import signal
import subprocess
import tempfile
import threading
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

# Programs of the vendor's bringup that the panel does not use. They take a core and part of the GPU
UNUSED = r'/lib/example/(yolo_node|self_driving)( |$)'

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
        if _systemd_state(spec['systemd']) in ('active', 'activating'):
            return True
    return subprocess.run(['pgrep', '-f', spec['process']], capture_output=True).returncode == 0


def _systemd_state(unit):
    return subprocess.run(['systemctl', 'is-active', unit], capture_output=True, text=True).stdout.strip()


def _stop_autostart(spec):
    """Stops the stack that the robot starts at boot, so that this script runs its own.

    Returns True if it is stopped (or was not running). False: it still runs, use it as it is.
    """
    unit = spec['systemd']
    if not unit or _systemd_state(unit) not in ('active', 'activating'):
        return True
    _log(f'{unit} is running (started at boot), stopping it: sudo -n systemctl stop {unit}')
    try:
        result = subprocess.run(['sudo', '-n', 'systemctl', 'stop', unit], capture_output=True, text=True,
                                timeout=120)
    except (OSError, subprocess.TimeoutExpired) as e:
        _log(f'{unit} could not be stopped ({e}), using it as it is')
        return False
    if result.returncode != 0:
        _log(f'{unit} could not be stopped ({result.stderr.strip()}), using it as it is. '
             f'Stop it by hand with "sudo systemctl stop {unit}" or allow passwordless sudo.')
        return False
    # the old services must be gone from the ROS graph, otherwise they would count as "already running"
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline and _services_available(spec['services'], timeout=1.0):
        time.sleep(0.5)
    return True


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
    _stop_autostart(spec)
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


def _unused():
    found = subprocess.run(['pgrep', '-f', UNUSED], capture_output=True, text=True).stdout
    return [int(pid) for pid in found.split()]


def stop_unused(seconds=60.0, find=_unused, kill=os.kill, clock=time.monotonic, sleep=time.sleep):
    """Ends the programs in UNUSED, also those that bringup starts within the next seconds.

    The vendor's software is not changed: the next start of bringup without the panel has them again.
    """
    first = {}                                 # process id -> time of its SIGINT
    end = clock() + seconds
    while clock() < end:
        for pid in find():
            try:
                if pid not in first:
                    _log(f'stopping process {pid} of the vendor, the panel does not use it')
                    first[pid] = clock()
                    kill(pid, signal.SIGINT)
                elif clock() - first[pid] > 5.0:
                    kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass                           # has just ended
            except PermissionError:
                _log(f'process {pid} belongs to another user, it goes on')
                return
        sleep(1.0)


def stop_unused_in_background():
    threading.Thread(target=stop_unused, name='stop_unused', daemon=True).start()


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
