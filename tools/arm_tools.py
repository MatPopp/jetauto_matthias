"""What floor_test.py and ball_calibration.py share: the arm alone, without the panel."""
import fcntl
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

IMAGING = np.array([521.0, 361.0, 310.0, 72.0, 515.0])          # servos 1 - 5, the camera looks straight down
LOCK = '/tmp/jetauto_arm_test.lock'


def real_arm():
    """The node that moves the servos. Ends the program if another test has the arm: on 2026-12-29 three moved it at once."""
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from jetauto_panel.arm.joints_widget import HiwonderArmNode
    lock = open(LOCK, 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        sys.exit('Another test is moving the arm')
    rclpy.init()
    node = HiwonderArmNode()
    node.lock = lock                                             # held until the program ends
    executor = MultiThreadedExecutor(3)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    if not node.get_servo_client.wait_for_service(15.0):
        sys.exit('The board driver does not run: tools/arm_only.sh start')
    time.sleep(1.0)
    return node


class Camera:
    def __init__(self, node):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
        self.image = self.K = None
        self.check_stop = lambda: None
        node.create_subscription(Image, '/depth_cam/rgb0/image_raw', self.on_image, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, '/depth_cam/rgb0/camera_info', self.on_info, qos_profile_sensor_data)

    def on_image(self, m):
        self.image = time.monotonic(), m

    def on_info(self, m):
        self.K = np.array(m.k, float).reshape(3, 3)

    def picture(self):
        """BGR, taken from now on."""
        import cv2
        asked, end = time.monotonic() + 0.25, time.monotonic() + 20
        while self.K is None or self.image is None or self.image[0] < asked:
            self.check_stop()
            if time.monotonic() > end:
                raise RuntimeError('no picture from the camera')
            time.sleep(0.02)
        m = self.image[1]
        im = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        return im if m.encoding == 'bgr8' else cv2.cvtColor(im, cv2.COLOR_RGB2BGR)


def hurry(times=25.0):
    """For the simulated arm: the clock of this program runs faster."""
    now, sleep, wait, start = time.monotonic, time.sleep, threading.Event.wait, time.monotonic()
    time.monotonic = lambda: start + (now() - start) * times
    time.sleep = lambda s: sleep(s / times)
    threading.Event.wait = lambda self, timeout=None: wait(self, None if timeout is None else timeout / times)
