import py_trees
from py_trees.common import Access, Status
from action_msgs.msg import GoalStatus
from arlab_common_interfaces.action import ManipulationAction
from arlab_common_interfaces.msg import ManipulationCommand, ManipulationResponse
from rclpy.action import ActionClient


class Place(py_trees.behaviour.Behaviour):
    def __init__(self, name, process_id, action_id, node, entity_id=None):
        super().__init__(name=name)
        self.PROCESS_ID = process_id
        self.ACTION_ID = action_id
        self.entity_id = entity_id
        self.action_client = ActionClient(
            node, ManipulationAction, '/manipulation/action')

        self.bb = self.attach_blackboard_client(name=action_id)
        self.bb.register_key('memory_process_name', access=Access.WRITE)
        self.bb.register_key('memory_action_name', access=Access.WRITE)
        self.bb.register_key('held_entity_id', access=Access.WRITE)

    def initialise(self):
        self.goal_future = None
        self.result_future = None

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID

        try:
            if self.goal_future is None:
                entity_id = self.entity_id
                if entity_id is None:
                    if not self.bb.exists('held_entity_id'):
                        return Status.FAILURE
                    entity_id = self.bb.held_entity_id
                if entity_id is None:
                    return Status.FAILURE

                if not self.action_client.server_is_ready():
                    return Status.RUNNING
                goal = ManipulationAction.Goal()
                goal.command.command_type = ManipulationCommand.COMMAND_PLACE
                goal.command.target_entityid = entity_id
                self.goal_future = self.action_client.send_goal_async(goal)

            if not self.goal_future.done():
                return Status.RUNNING

            if self.result_future is None:
                handle = self.goal_future.result()
                if not handle.accepted:
                    return Status.FAILURE
                self.result_future = handle.get_result_async()

            if not self.result_future.done():
                return Status.RUNNING

            result = self.result_future.result()
            if (result.status != GoalStatus.STATUS_SUCCEEDED or
                    result.result.response.error_code != ManipulationResponse.SUCCESS):
                return Status.FAILURE

            self.bb.held_entity_id = None
            self.logger.info(f'{self.ACTION_ID} Succeeded')
            return Status.SUCCESS
        except Exception as exc:
            self.logger.error(str(exc))
            return Status.FAILURE
