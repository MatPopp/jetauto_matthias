"""Starts and stops what driving to a pose needs: Nav2 (launch/nav2.launch.py), the relay (nav_relay.py) and the
map cleaner (map_cleaner.py).

They run as long as a mapping does, so that "Move to pose" drives at once. No ROS in here.
"""
import os
import signal
import subprocess
import sys
import tempfile
import threading

from jetauto_panel.paths import ROOT

LAUNCH = ROOT / 'launch' / 'nav2.launch.py'
LOG = os.path.join(tempfile.gettempdir(), 'jetauto_nav2.log')


class NavServices:
    COMMANDS = {'relay': [sys.executable, '-m', 'jetauto_panel.navigation.nav_relay'],
                'map cleaner': [sys.executable, '-m', 'jetauto_panel.navigation.map_cleaner'],
                'Nav2': ['ros2', 'launch', str(LAUNCH)]}
    # seconds for each signal. Nav2's behavior_server sometimes ignores the first two
    ENDING = ((signal.SIGINT, 5.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 2.0))

    def __init__(self, popen=subprocess.Popen, killpg=os.killpg, log=LOG):
        self.popen, self.killpg, self.log = popen, killpg, log
        self.lock = threading.Lock()
        self.processes = {}

    def start(self, lidar_map=True):
        """lidar_map: the map is made from the lidar alone, the map cleaner may take out what it looks through."""
        with self.lock:
            if self.processes:
                return
            with open(self.log, 'w') as log:
                for name, command in self.COMMANDS.items():
                    if name == 'map cleaner' and not lidar_map:
                        command = command + ['--keep']
                    self.processes[name] = self.popen(command, stdout=log, stderr=subprocess.STDOUT,
                                                      start_new_session=True)     # not ended by Ctrl+C here

    def problem(self):
        """'' while both run, else what does not."""
        with self.lock:
            if not self.processes:
                return 'Nav2 is not running'
            ended = [name for name, process in self.processes.items() if process.poll() is not None]
        return f'{" and ".join(ended)} has ended, see {self.log}' if ended else ''

    def stop(self):
        """The relay first: it sends the wheels a last zero."""
        with self.lock:
            processes, self.processes = self.processes, {}
        for process in processes.values():
            for sig, seconds in self.ENDING:
                try:
                    self.killpg(process.pid, sig)
                    process.wait(timeout=seconds)
                    break
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue
