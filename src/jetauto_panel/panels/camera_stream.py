#!/usr/bin/env python3
# encoding: utf-8

"""Shows the MJPEG stream of a ROS web video server (http://<host>:<port>/stream?topic=...) in Panel."""
import os
import socket

import panel as pn

def robot_host():
    """Address the browser uses to reach a server on this computer (e.g. the web video server).

    The browser loads the images itself, so this must be an address it can reach, not localhost.
    Set JETAUTO_HOST to override, e.g. when the panel is opened through another interface.
    """
    if os.environ.get("JETAUTO_HOST"):
        return os.environ["JETAUTO_HOST"]
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("10.255.255.255", 1))  # UDP: sends nothing, only picks the outgoing interface
        return probe.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        probe.close()


def stream_url(ip_address, port, topic, options=""):
    """URL of the stream of an image topic on the web video server."""
    return "http://" + ip_address + ":" + port + "/stream?topic=" + topic + options


class HtmlCameraPanel:
    def __init__(self,ip_address,port,topic,options=""):
        self.src = stream_url(ip_address, port, topic, options)
        self.build_panel()

    def build_panel(self):
        self.html_panel = pn.pane.HTML(width=640, height=480)
        self.html_panel.object = '<img src="'+self.src+'" alt="video source not reachable: '+self.src+'">'
        self.col = pn.Column(self.html_panel)
    def panel(self):
        return(self.col)

if __name__ == "__main__":
    # Shows one stream of a web video server on this computer, e.g.
    #   python -m jetauto_panel.panels.camera_stream /depth_cam/rgb0/image_raw
    import sys
    topic = sys.argv[1] if len(sys.argv) > 1 else "/image_raw"
    pn.serve(HtmlCameraPanel(robot_host(), "8080", topic).panel(), port=22222, allow_websocket_origin=["*"])
