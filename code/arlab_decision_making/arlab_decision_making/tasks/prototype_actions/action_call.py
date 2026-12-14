"""Non-blocking ROS action lifecycle shared by the prototype actions."""
from py_trees.common import Status
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient


class ActionCall:
    def __init__(self, client):
        self.client = client
        self.goal = None
        self.handle = None
        self.result = None
        self.response = None

    def tick(self, goal):
        if self.goal is None:
            if not self.client.server_is_ready():
                return Status.RUNNING
            self.goal = self.client.send_goal_async(goal)
        if not self.goal.done():
            return Status.RUNNING
        if self.handle is None:
            self.handle = self.goal.result()
            if not self.handle.accepted:
                return Status.FAILURE
            self.result = self.handle.get_result_async()
        if not self.result.done():
            return Status.RUNNING
        self.response = self.result.result()
        return (Status.SUCCESS if self.response.status == GoalStatus.STATUS_SUCCEEDED
                else Status.FAILURE)

    def cancel(self):
        if self.goal is None or (self.result is not None and self.result.done()):
            return
        def cancel_accepted(future):
            try:
                handle = future.result()
                if handle.accepted:
                    handle.cancel_goal_async()
            except Exception:
                pass
        if self.goal.done():
            cancel_accepted(self.goal)
        else:
            self.goal.add_done_callback(cancel_accepted)


def ros_client(node, interface, topic, *, action=False):
    if node is None:
        return None  # graph export only
    if not hasattr(node, '_decision_clients'):
        node._decision_clients = {}
    key = (interface, topic, action)
    if key not in node._decision_clients:
        node._decision_clients[key] = (ActionClient(node, interface, topic) if action
                                       else node.create_client(interface, topic))
    return node._decision_clients[key]
