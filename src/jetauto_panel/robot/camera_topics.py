#!/usr/bin/env python3
# encoding: utf-8
"""Image topics of the robot's depth camera, as streamed by the web video server (port 8080)."""

RGB_TOPIC = "/depth_cam/rgb0/image_raw"
# Colored depth image (1 mm per color step) from robot/depth_colorizer.py. The raw depth image
# (/depth_cam/depth0/image_raw) is 16 bit and comes out of the web video server almost black.
DEPTH_TOPIC = "/depth_cam/depth0/image_colorized"
# ros_compressed: the web video server forwards the JPEGs of robot/depth_colorizer.py (topic + "/compressed")
# as they are, without decoding and encoding them again. That keeps the delay low.
DEPTH_OPTIONS = "&type=ros_compressed"
# Camera image with the suggested grips from grip/suggestion_node.py, streamed in the same way
GRIP_TOPIC = "/grip_suggestion/image"
