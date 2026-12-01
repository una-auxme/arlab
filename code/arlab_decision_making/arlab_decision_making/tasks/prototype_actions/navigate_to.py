import py_trees
from py_trees.common import Access, Status
from action_msgs.msg import GoalStatus
from arlab_common_interfaces.action import MovementAction
from arlab_knowledge_interfaces.msg import Result
from arlab_knowledge_interfaces.srv import GetEntities
from rclpy.action import ActionClient


class NavigateTo(py_trees.behaviour.Behaviour):
    def __init__(self, name, process_id, action_id, entity_type, node):
        super().__init__(name=name)
        self.PROCESS_ID = process_id
        self.ACTION_ID = action_id
        self.entity_type = entity_type
        self.entity_id = None
        self.entities_client = node.create_client(
            GetEntities, '/arlab/knowledge/get_entities')
        self.action_client = ActionClient(
            node, MovementAction, '/movement/action')

        self.bb = self.attach_blackboard_client(name=action_id)
        self.bb.register_key('memory_process_name', access=Access.WRITE)
        self.bb.register_key('memory_action_name', access=Access.WRITE)

    def initialise(self):
        self.entity_id = None
        self.entities_future = None
        self.goal_future = None
        self.result_future = None

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID

        try:
            if self.entities_future is None:
                if not self.entities_client.service_is_ready():
                    return Status.RUNNING
                request = GetEntities.Request()
                request.entity_type.id = self.entity_type
                self.entities_future = self.entities_client.call_async(request)

            if not self.entities_future.done():
                return Status.RUNNING

            if self.goal_future is None:
                response = self.entities_future.result()
                if response.result.result_type != Result.SUCCESS or not response.entities:
                    return Status.FAILURE
                self.entity_id = response.entities[0]

                # The existing prototype targets the 291-move-to-entity interface.
                goal = MovementAction.Goal()
                if not hasattr(goal, 'entityid'):
                    self.logger.error('MovementAction has no entityid field')
                    return Status.FAILURE

                if not self.action_client.server_is_ready():
                    return Status.RUNNING
                goal.cmd = 'move_to_entity'
                goal.entityid = self.entity_id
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
                    not result.result.success):
                return Status.FAILURE

            self.logger.info(f'{self.ACTION_ID} Succeeded')
            return Status.SUCCESS
        except Exception as exc:
            self.logger.error(str(exc))
            return Status.FAILURE

    def terminate(self, new_status):
        if new_status != Status.SUCCESS and self._result is not None:
            self._client.cancel(self._result)
