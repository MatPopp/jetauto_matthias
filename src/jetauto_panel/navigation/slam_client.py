"""slam_toolbox's services to save its state and to go on with a saved one. A node of its own with its own executor, so
that it also works while the panel is ending."""
import threading

from geometry_msgs.msg import Pose2D
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from slam_toolbox.srv import DeserializePoseGraph, SerializePoseGraph


class SlamClient:
    def __init__(self):
        self.node = Node('slam_client')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.lock = threading.Lock()
        self.save_client = self.node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        self.load_client = self.node.create_client(DeserializePoseGraph, '/slam_toolbox/deserialize_map')

    def call(self, client, request, seconds):
        """The answer, or None."""
        with self.lock:
            if not client.wait_for_service(timeout_sec=seconds):
                return None
            future = client.call_async(request)
            self.executor.spin_until_future_complete(future, timeout_sec=seconds)
            return future.result() if future.done() else None

    def serialize(self, path):
        response = self.call(self.save_client, SerializePoseGraph.Request(filename=str(path)), 10.0)
        return response is not None and response.result == SerializePoseGraph.Response.RESULT_SUCCESS

    def deserialize(self, path, pose, only_find=False):
        """Goes on in the map saved at `path`, the robot standing at pose (x, y, yaw) in it. only_find: the program
        runs in its localization mode."""
        request = DeserializePoseGraph.Request(filename=str(path),
                                               match_type=DeserializePoseGraph.Request.LOCALIZE_AT_POSE if only_find
                                               else DeserializePoseGraph.Request.START_AT_GIVEN_POSE,
                                               initial_pose=Pose2D(x=pose[0], y=pose[1], theta=pose[2]))
        # asked again if there is no answer: the question may have gone to a program that has just ended
        return any(self.call(self.load_client, request, 15.0) is not None for _ in range(3))
