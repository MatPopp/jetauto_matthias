"""Connects SearchControl to the search process (search_node.py). Its finds come through MapSource."""
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

KNOWN_TOPIC = '/search/known'          # what is in the map, JSON, see SearchControl.inform()
STATE_TOPIC = '/search/state'          # what the search does, as text
# transient local: whoever starts later gets the last message, too
KEPT = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class SearchLink(Node):
    def __init__(self, control):
        super().__init__('search_link')
        self.known = self.create_publisher(String, KNOWN_TOPIC, KEPT)
        self.create_subscription(String, STATE_TOPIC, lambda msg: setattr(control, 'state', msg.data), KEPT)
        control.send = lambda text: self.known.publish(String(data=text))
        self.create_timer(0.3, control.check)
