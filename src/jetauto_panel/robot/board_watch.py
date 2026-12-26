"""Watches whether the board driver (ros_robot_controller) still answers.

It handles one message after the other. If it hangs, neither the arm nor the wheels get commands, STOP included, while
camera, lidar and odometry go on as if nothing had happened.
"""
import threading
import time

SERVICE = '/ros_robot_controller/init_finish'      # only answers "ready"
NO_ANSWER = 'The board driver does not answer. Arm, wheels and STOP do not work: restart the robot services (bringup)'


class BoardWatch:
    PERIOD = 1.0           # s between two questions
    PATIENCE = 3.0         # s without an answer until it is reported

    def __init__(self, ask, on_change):
        """ask(answered): sends one question, calls answered() when the answer comes.
        on_change(text): NO_ANSWER, or '' when the driver answers again."""
        self.ask, self.on_change = ask, on_change
        self.last = time.monotonic()
        self.text = ''
        self._stop_event = threading.Event()

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()
        return self

    def stop(self):
        self._stop_event.set()

    def answered(self):
        self.last = time.monotonic()

    def _run(self):
        while not self._stop_event.is_set():
            self.ask(self.answered)
            self._stop_event.wait(self.PERIOD)
            text = NO_ANSWER if time.monotonic() - self.last > self.PATIENCE else ''
            if text != self.text and not self._stop_event.is_set():
                self.text = text
                self.on_change(text)


def ask_driver(node):
    """ask() for BoardWatch over ROS."""
    from std_srvs.srv import Trigger
    client = node.create_client(Trigger, SERVICE, callback_group=node.cb_group)
    waiting = []

    def ask(answered):
        while waiting:                              # unanswered questions must not pile up
            client.remove_pending_request(waiting.pop())
        if client.service_is_ready():
            future = client.call_async(Trigger.Request())
            waiting.append(future)
            future.add_done_callback(lambda f: answered())
    return ask
