import py_trees
from py_trees.common import Access, Status
from arlab_common_interfaces.action import ManipulationAction
from arlab_common_interfaces.msg import ManipulationCommand, ManipulationResponse
from arlab_knowledge_interfaces.msg import EntityType, Result
from arlab_knowledge_interfaces.srv import GetEntities
from .action_call import ActionCall, ros_client


class Pick(py_trees.behaviour.Behaviour):
    def __init__(self, name, process_id, action_id, entity_type, node, labels=()):
        super().__init__(name=name)
        self.PROCESS_ID = process_id
        self.ACTION_ID = action_id
        self.entity_type = entity_type
        self.labels = tuple(labels)
        self.entities_client = ros_client(node, GetEntities, '/arlab/knowledge/get_entities')
        self.action_client = ros_client(node, ManipulationAction, '/manipulation/action', action=True)
        self.bb = self.attach_blackboard_client(name=action_id)
        for key in ('memory_process_name', 'memory_action_name', 'held_entity_id'):
            self.bb.register_key(key, access=Access.WRITE)
        self.bb.register_key('snapshot_entities', access=Access.READ)

    def initialise(self):
        self.entities_future = None
        self.entity_id = None
        self.call = ActionCall(self.action_client)

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID
        if self.action_client is None:
            self.logger.error('ROS node required for execution')
            return Status.FAILURE
        try:
            if self.bb.held_entity_id is not None:
                self.logger.error('Already holding an entity')
                return Status.FAILURE
            if self.entity_id is None:
                if self.entities_future is None:
                    if not self.entities_client.service_is_ready():
                        return Status.RUNNING
                    req = GetEntities.Request()
                    req.entity_type.id = self.entity_type
                    self.entities_future = self.entities_client.call_async(req)
                if not self.entities_future.done():
                    return Status.RUNNING
                res = self.entities_future.result()
                if res.result.result_type != Result.SUCCESS:
                    return Status.FAILURE
                candidates = list(res.entities)
                if self.entity_type == EntityType.PICKABLE:
                    snapshot = self.bb.snapshot_entities
                    candidates = [i for i in candidates if i in snapshot and
                                  (not self.labels or snapshot[i] in self.labels)]
                if not candidates:
                    self.logger.error('No matching entity in knowledge base/current snapshot')
                    return Status.FAILURE
                self.entity_id = candidates[0]
            goal = ManipulationAction.Goal()
            goal.command.command_type = ManipulationCommand.COMMAND_PICK
            goal.command.target_entityid = self.entity_id
            status = self.call.tick(goal)
            if status != Status.SUCCESS:
                return status
            if self.call.response.result.response.error_code != ManipulationResponse.SUCCESS:
                return Status.FAILURE
            self.bb.held_entity_id = self.entity_id
            self.logger.info(f'{self.ACTION_ID} Succeeded')
            return Status.SUCCESS
        except Exception as exc:
            self.logger.error(str(exc))
            return Status.FAILURE

    def terminate(self, new_status):
        if new_status == Status.INVALID:
            self.call.cancel()
