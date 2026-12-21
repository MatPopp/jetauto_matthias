#!/usr/bin/env python3
# encoding: utf-8
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import panel as pn
import numpy as np
from bokeh.plotting import figure
from bokeh.models import ColumnDataSource
from functools import partial


class ScanNode(Node):
    def __init__(self):
        super().__init__('scan_widget')
        self.ranges = np.array([])
        self.angles = np.array([])

        # Use qos_profile_sensor_data for compatibility with Best Effort LiDAR drivers
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_msg_callback,
            qos_profile_sensor_data
        )
        self.get_logger().info('scan_widget node started')

    def scan_msg_callback(self, scan_msg):
        self.get_logger().debug('bin in callback')
        angle_min = scan_msg.angle_min
        angle_max = scan_msg.angle_max
        self.ranges = np.array(scan_msg.ranges)
        self.angles = np.linspace(angle_min, angle_max, len(self.ranges))


class LidarWidget:
    def __init__(self, ros_node: ScanNode, update_time_ms=200):
        self.ros_node = ros_node
        self.update_time_ms = update_time_ms
        self.source = ColumnDataSource(data=dict(x=[], y=[]))
        self.line_source = ColumnDataSource(data=dict(x=[], y=[]))
        self.add_source = ColumnDataSource(data=dict(x=[], y=[]))
        self.coord_list = []
        self.build_panel()

    def update_plot(self, source, line_source):
        # Grab current arrays safely from the ROS node
        ranges = self.ros_node.ranges
        angles = self.ros_node.angles

        if len(ranges) == 0 or len(ranges) != len(angles):
            return

        # Filter out 'inf' or 'nan' values common in ROS 2 LaserScan messages
        valid = np.isfinite(ranges)
        ranges = ranges[valid]
        angles = angles[valid]

        x = -np.sin(angles) * ranges
        y = np.cos(angles) * ranges
        source.data = dict(x=x, y=y)

        x_line = np.array([np.zeros(len(x)), x]).flatten(order="F")
        y_line = np.array([np.zeros(len(y)), y]).flatten(order="F")
        line_source.data = dict(x=x_line, y=y_line)

    def build_panel(self):
        plot = figure()
        self.plot = pn.pane.Bokeh(plot, width=500, height=480)
        plot.scatter('x', 'y', source=self.source)
        plot.line('x', 'y', source=self.line_source)
        self.col = pn.Column(self.plot)

        pn.state.add_periodic_callback(
            partial(self.update_plot, self.source, self.line_source),
            self.update_time_ms
        )

    def panel(self):
        return self.col


def main(args=None):
    rclpy.init(args=args)
    scan_node = ScanNode()

    def app_wrapper():
        wid = LidarWidget(scan_node).panel()
        return pn.Column(wid)

    # Start Panel server in a background thread
    server = pn.serve(app_wrapper, threaded=True, port=22221, show=False)

    try:
        rclpy.spin(scan_node)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()
        scan_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    from jetauto_panel.robot.services import ensure_robot_services
    ensure_robot_services()  # lidar driver
    main()

