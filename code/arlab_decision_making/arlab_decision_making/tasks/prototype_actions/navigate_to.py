import py_trees
from py_trees.common import Access, Status
from math import isfinite
from arlab_common_interfaces.action import MovementAction
from arlab_knowledge_interfaces.msg import Result
from arlab_knowledge_interfaces.srv import GetEntities, GetEntity
from .action_call import ActionCall, ros_client


class NavigateTo(py_trees.behaviour.Behaviour):
    def __init__(self, name, process_id, action_id, entity_type, node):
        super().__init__(name=name)
        self.PROCESS_ID = process_id
        self.ACTION_ID = action_id
        self.entity_type = entity_type
        self.entities_client = ros_client(node, GetEntities, '/arlab/knowledge/get_entities')
        self.entity_client = ros_client(node, GetEntity, '/arlab/knowledge/get_entity')
        self.action_client = ros_client(node, MovementAction, '/movement/action', action=True)
        self.bb = self.attach_blackboard_client(name=action_id)
        for key in ('memory_process_name', 'memory_action_name'):
            self.bb.register_key(key, access=Access.WRITE)

    def initialise(self):
        self.entities_future = None
        self.entity_future = None
        self.entity_id = None
        self.candidates = None
        self.goal = None
        self.call = ActionCall(self.action_client)

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID
        if self.action_client is None:
            self.logger.error('ROS node required for execution')
            return Status.FAILURE
        try:
            if self.entities_future is None:
                if not self.entities_client.service_is_ready():
                    return Status.RUNNING
                req = GetEntities.Request()
                req.entity_type.id = self.entity_type
                self.entities_future = self.entities_client.call_async(req)
            if not self.entities_future.done():
                return Status.RUNNING
            if self.candidates is None:
                res = self.entities_future.result()
                if res.result.result_type != Result.SUCCESS:
                    return Status.FAILURE
                self.candidates = list(res.entities)
            if self.goal is None:
                if self.entity_future is None:
                    if not self.candidates:
                        self.logger.error('No annotated approach pose in map')
                        return Status.FAILURE
                    if not self.entity_client.service_is_ready():
                        return Status.RUNNING
                    self.entity_id = self.candidates.pop(0)
                    self.entity_future = self.entity_client.call_async(
                        GetEntity.Request(entityid=self.entity_id))
                if not self.entity_future.done():
                    return Status.RUNNING
                res = self.entity_future.result()
                data = res.data
                q = data.pose.orientation
                # The RViz-annotated approach pose is in map and has a valid orientation.
                # Vision centroids do not have an orientation and are not nav goals.
                norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
                if (res.result.result_type != Result.SUCCESS or
                        data.pose_reference_frame != 'map' or not isfinite(norm) or
                        abs(norm - 1.) > 0.01 or not all(isfinite(v) for v in
                        (data.pose.position.x, data.pose.position.y, data.pose.position.z))):
                    self.entity_future = None
                    return Status.RUNNING
                self.goal = MovementAction.Goal(cmd='move_to_entity', entityid=self.entity_id)
            status = self.call.tick(self.goal)
            if status == Status.SUCCESS:
                result = self.call.response.result
                if not result.success:
                    self.logger.error(f'{self.ACTION_ID} failed ({result.error_code}): {result.message}')
                    return Status.FAILURE
                self.logger.info(f'{self.ACTION_ID} Succeeded')
            return status
        except Exception as exc:
            self.logger.error(str(exc))
            return Status.FAILURE

    def terminate(self, new_status):
        if new_status == Status.INVALID:
            self.call.cancel()
