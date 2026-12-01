import py_trees
from py_trees.common import Access, Status
from arlab_common_interfaces.msg import TtsOutput


class Text_to_speech(py_trees.behaviour.Behaviour):
    def __init__(self, name, process_id, action_id, text_output):
        super().__init__(name=name)
        self.PROCESS_ID = process_id
        self.ACTION_ID = action_id
        self.OUTPUT = text_output

        self.publisher = self.create_publisher(TtsOutput, 'tts_output', 10)

        self.bb = self.attach_blackboard_client(name=action_id)
        self.bb.register_key('memory_process_name', access=Access.WRITE)
        self.bb.register_key('memory_action_name', access=Access.WRITE)

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID
        self.publisher.publish(self.OUTPUT)
        return Status.SUCCESS

