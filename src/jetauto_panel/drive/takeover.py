"""What every part that drives by itself does with the chassis ("Move Here", "Put down here").

While it has the chassis, the joysticks are paused and a touch of one is reported. The chassis keeps its last speed
command, so a watchdog thread sends zero speeds if the loop does not keep setting `cycle_time`; at the end zero speeds
are sent. (Neither helps if the whole panel process dies.)
"""
import threading
import time

JOYSTICK = 'a joystick was touched'


class Takeover:
    WATCHDOG = 0.25          # s without a cycle: zero speed

    def __init__(self, drive_node, drive_widget):
        self.drive_node, self.drive_widget = drive_node, drive_widget
        self.driving = False
        self.cycle_time = 0.0

    def take_chassis(self, touched):
        """touched(): called when a joystick is touched meanwhile."""
        self.driving = True
        self.cycle_time = time.monotonic()
        self.drive_widget.pause()
        self.drive_widget.interrupt = touched
        threading.Thread(target=self.watchdog, daemon=True).start()

    def give_back_chassis(self):
        self.driving = False
        self.stop_robot()
        self.drive_widget.interrupt = None
        self.drive_widget.resume()

    def stop_robot(self):
        for _ in range(3):
            try:
                self.drive_node.publish_velocity(0.0, 0.0, 0.0)
            except Exception:
                pass
            time.sleep(0.02)

    def watchdog(self):
        while self.driving:
            if time.monotonic() - self.cycle_time > self.WATCHDOG:
                self.stalled()
                self.stop_robot()
            time.sleep(0.05)

    def stalled(self):
        """The loop has not run for WATCHDOG."""
