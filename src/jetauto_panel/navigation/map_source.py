"""ROS side of the maps: the newest map (2D and 3D), the lidar scan and where the robot is. Only listens, it moves nothing.

While a mapping program runs (slam_toolbox or RTAB-Map), everything is shown in the frame `map`. Without one the
transform map -> odom is missing or old, then the frame is `odom`: where the robot thinks it is since it was started.
"""
import threading
import time
from collections import deque

from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from jetauto_panel.navigation import conversions as conv
from jetauto_panel.navigation.map_files import Refused

MAP, ODOM, BASE = 'map', 'odom', 'base_footprint'
OBJECTS_TOPIC = '/jetauto_panel/map_objects'       # containers and floor objects of a detector, see annotations.py


class MapSource(Node):
    MAX_AGE = 2.0              # s, an older transform or scan does not count: its sender has ended
    SCANS = 15                 # kept, 1.5 s: the pose for the newest ones may not be here yet

    def __init__(self, state_node=None):
        """state_node: receives the transforms, default: this node."""
        super().__init__('map_source')
        self.lock = threading.Lock()
        self.map_msg, self.map_number = None, 0
        self.cleaned_at = 0.0
        self.hold_map = False          # no map is taken: a stored one is being loaded
        self.maps_received = 0         # also those not taken
        self._image, self._image_number = None, 0
        self.raw_cloud, self.cloud_number = None, 0
        self._cloud, self._cloud_number = None, 0
        self.scan, self.scan_time = None, 0.0
        self.scans = deque(maxlen=self.SCANS)
        self.detections = None             # takes (text, frame) of a detector's message, see OBJECTS_TOPIC
        self.refused = None                # the last message of that kind that was logged
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, state_node or self, spin_thread=False)
        # transient local: also get a map that was sent before this node started
        kept = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                          durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, kept)
        # The same without what the lidar looks through (map_cleaner.py, runs with a mapping): shown and saved instead
        self.create_subscription(OccupancyGrid, '/map_nav', self.on_cleaned_map, kept)
        # Only RTAB-Map sends it. raw: some MB each time, decoded only if a page shows it
        self.create_subscription(PointCloud2, '/cloud_map', self.on_cloud, kept, raw=True)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, OBJECTS_TOPIC, self.on_objects, 10)

    def on_map(self, msg):
        if time.monotonic() - self.cleaned_at > self.MAX_AGE:
            self.take_map(msg)

    def on_cleaned_map(self, msg):
        self.cleaned_at = time.monotonic()
        self.take_map(msg)

    def take_map(self, msg):
        self.maps_received += 1
        if self.hold_map:
            return
        with self.lock:
            self.map_msg, self.map_number = msg, self.map_number + 1

    def on_cloud(self, raw):
        with self.lock:
            # The first 12 bytes are format and time: the same points again are no new cloud
            if self.raw_cloud is None or raw[12:] != self.raw_cloud[12:]:
                self.raw_cloud, self.cloud_number = raw, self.cloud_number + 1

    def on_scan(self, msg):
        self.scan, self.scan_time = msg, time.monotonic()
        self.scans.append(msg)

    def on_objects(self, msg):
        if self.detections is None:
            return
        frame = self.frame()
        if frame != MAP and self.map_msg is not None:
            frame = None                       # the map of an ended mapping is shown
        try:
            self.detections(msg.data, frame)
            self.refused = None
        except Refused as e:
            if str(e) != self.refused:         # a detector sends often
                self.refused = str(e)
                self.get_logger().warning(self.refused)

    def forget_map(self):
        """A new mapping starts: the old map is not shown any more."""
        self.cleaned_at = 0.0
        with self.lock:
            self.map_msg, self.map_number = None, self.map_number + 1
            self.raw_cloud, self.cloud_number = None, self.cloud_number + 1

    def has_scan(self):
        return self.scan is not None and time.monotonic() - self.scan_time <= self.MAX_AGE

    def map_image(self):
        """(number, MapImage or None). The number changes with every new map."""
        with self.lock:
            if self._image_number != self.map_number:
                self._image = None if self.map_msg is None else conv.grid_image(self.map_msg)
                self._image_number = self.map_number
            return self._image_number, self._image

    def cloud(self):
        """(number, conversions.Cloud or None), like map_image()."""
        with self.lock:
            if self._cloud_number != self.cloud_number:
                self._cloud, self._cloud_number = None, self.cloud_number
                if self.raw_cloud is not None:
                    self._cloud = conv.cloud(deserialize_message(self.raw_cloud, PointCloud2))
            return self._cloud_number, self._cloud

    def lookup(self, target, source, stamp=None):
        """Pose of `source` in `target` as a 4 x 4 matrix, None if unknown or too old."""
        try:
            t = self.tf.lookup_transform(target, source, stamp or Time())
        except TransformException:
            return None
        sent = Time.from_msg(t.header.stamp)
        if sent.nanoseconds and (self.get_clock().now() - sent).nanoseconds > self.MAX_AGE * 1e9:
            return None                        # (0 = never changes)
        return conv.pose_matrix(t.transform.translation, t.transform.rotation)

    def frame(self):
        """The frame to show: MAP while a mapping program runs, else ODOM."""
        return ODOM if self.lookup(MAP, ODOM) is None else MAP

    def robot(self, frame):
        return self.lookup(frame, BASE)

    def correction(self):
        """map -> odom (4 x 4) as the mapping program sends it, None without one."""
        return self.lookup(MAP, ODOM)

    def scan_in(self, frame, flat=True):
        """Lidar points in the frame, None if there is no current scan. n x 2 seen from above, or n x 3 if not flat."""
        if not self.has_scan():
            return None
        # The newest scan for whose time the pose is known. A newer one with an older pose would be turned against the
        # map while the robot turns: by the angle it has turned in between
        for scan in reversed(list(self.scans)):
            pose = self.lookup(frame, scan.header.frame_id, Time.from_msg(scan.header.stamp))
            if pose is not None:
                break
        else:        # none, e.g. right after the start: where the lidar is now
            scan = self.scan
            pose = self.lookup(frame, scan.header.frame_id)
        if pose is None:
            return None
        return conv.place(conv.scan_points(scan), pose) if flat else conv.scan_points_3d(scan, pose)
