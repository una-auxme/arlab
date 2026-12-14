import py_trees
from py_trees.common import Access, Status
from rclpy.time import Time
from tf2_ros import TransformException
from arlab_common_interfaces.action import ManipulationAction, VisionSnapshotAction
from arlab_common_interfaces.msg import (ManipulationCommand, ManipulationResponse,
                                         VisionSnapshotCommand, VisionSnapshotResponse)
from arlab_knowledge_interfaces.msg import EntityType
from .action_call import ActionCall, ros_client
from .snapshot_poses import table, dishwasher, washing_machine
from .snapshot_poses.geometry import tool_pose


class LocalizeEntity(py_trees.behaviour.Behaviour):
    POSES = {
        EntityType.TABLE: (table.calculate_pose, [VisionSnapshotCommand.MODEL_GENERAL_OBJECTS]),
        EntityType.DISHWASHER: (dishwasher.calculate_pose, [VisionSnapshotCommand.MODEL_DISHWASHER]),
        EntityType.WASHER: (washing_machine.calculate_pose, [VisionSnapshotCommand.MODEL_LAUNDRY]),
    }

    def __init__(self, name, process_id, action_id, entity_type, node, expected_labels=()):
        super().__init__(name=name)
        self.PROCESS_ID = process_id
        self.ACTION_ID = action_id
        self.node = node
        self.entity_type = entity_type
        self.expected_labels = tuple(expected_labels)
        self.move_client = ros_client(node, ManipulationAction, '/manipulation/action', action=True)
        self.vision_client = ros_client(node, VisionSnapshotAction, '/vision/snapshot', action=True)
        self.bb = self.attach_blackboard_client(name=action_id)
        for key in ('memory_process_name', 'memory_action_name', 'snapshot_entities'):
            self.bb.register_key(key, access=Access.WRITE)

    def initialise(self):
        self.move = ActionCall(self.move_client)
        self.snapshot = ActionCall(self.vision_client)
        self.move_goal = None
        self.moved = False
        self.bb.snapshot_entities = {}

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID
        if self.move_client is None:
            self.logger.error('ROS node required for execution')
            return Status.FAILURE
        try:
            calculate_pose, models = self.POSES[self.entity_type]
            if not self.moved:
                if self.move_goal is None:
                    position, pitch = calculate_pose()
                    tf = self.node.tf_buffer
                    arm = self.node.get_parameter('arm_frame').value
                    base = self.node.get_parameter('robot_base_frame').value
                    camera = self.node.get_parameter('snapshot_camera_frame').value
                    pose = tool_pose(
                        tf.lookup_transform(arm, 'map', Time()).transform,
                        tf.lookup_transform('map', base, Time()).transform,
                        tf.lookup_transform('tool0', camera, Time()).transform,
                        position, pitch)
                    self.move_goal = ManipulationAction.Goal()
                    self.move_goal.command.command_type = ManipulationCommand.COMMAND_MOVE
                    self.move_goal.command.target_pose = pose
                status = self.move.tick(self.move_goal)
                if status != Status.SUCCESS:
                    return status
                if self.move.response.result.response.error_code != ManipulationResponse.SUCCESS:
                    return Status.FAILURE
                self.moved = True
            goal = VisionSnapshotAction.Goal()
            # Never delete an entity that another action may still be holding.
            goal.command.clear_database = False
            goal.command.mask_hand = False
            goal.command.extra_models = models
            status = self.snapshot.tick(goal)
            if status != Status.SUCCESS:
                return status
            response = self.snapshot.response.result.response
            if response.result != VisionSnapshotResponse.SUCCESS or not response.entity_ids:
                return Status.FAILURE
            if len(response.entity_ids) != len(response.entity_labels):
                return Status.FAILURE
            entities = dict(zip(response.entity_ids, response.entity_labels))
            self.bb.snapshot_entities = entities
            if self.expected_labels and not any(label in self.expected_labels for label in entities.values()):
                return Status.FAILURE
            self.logger.info(f'{self.ACTION_ID} Succeeded')
            return Status.SUCCESS
        except TransformException:
            return Status.RUNNING  # TF callbacks are processed between BT ticks.
        except Exception as exc:
            self.logger.error(str(exc))
            return Status.FAILURE

    def terminate(self, new_status):
        if new_status == Status.INVALID:
            self.move.cancel()
            self.snapshot.cancel()
