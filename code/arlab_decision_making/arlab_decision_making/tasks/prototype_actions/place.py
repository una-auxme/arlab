import py_trees
from py_trees.common import Access, Status
from arlab_common_interfaces.action import ManipulationAction
from arlab_common_interfaces.msg import ManipulationCommand, ManipulationResponse
from .action_call import ActionCall, ros_client


class Place(py_trees.behaviour.Behaviour):
    def __init__(self, name, process_id, action_id, node, entity_id=None):
        super().__init__(name=name)
        self.PROCESS_ID = process_id
        self.ACTION_ID = action_id
        self.entity_id = entity_id
        self.action_client = ros_client(node, ManipulationAction, '/manipulation/action', action=True)

        self.bb = self.attach_blackboard_client(name=action_id)
        self.bb.register_key('memory_process_name', access=Access.WRITE)
        self.bb.register_key('memory_action_name', access=Access.WRITE)
        self.bb.register_key('held_entity_id', access=Access.WRITE)

    def initialise(self):
        self.call = ActionCall(self.action_client)

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID
        if self.action_client is None:
            self.logger.error('ROS node required for execution')
            return Status.FAILURE
        try:
            entity_id = self.entity_id if self.entity_id is not None else self.bb.held_entity_id
            if entity_id is None:
                return Status.FAILURE
            goal = ManipulationAction.Goal()
            goal.command.command_type = ManipulationCommand.COMMAND_PLACE
            goal.command.target_entityid = entity_id
            status = self.call.tick(goal)
            if status != Status.SUCCESS:
                return status
            if self.call.response.result.response.error_code != ManipulationResponse.SUCCESS:
                return Status.FAILURE
            self.bb.held_entity_id = None
            self.logger.info(f'{self.ACTION_ID} Succeeded')
            return Status.SUCCESS
        except Exception as exc:
            self.logger.error(str(exc))
            return Status.FAILURE

    def terminate(self, new_status):
        if new_status == Status.INVALID:
            self.call.cancel()
