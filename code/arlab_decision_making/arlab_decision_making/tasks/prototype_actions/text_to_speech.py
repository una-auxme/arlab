import py_trees
from py_trees.common import Access, Status
from arlab_common_interfaces.msg import TtsOutput


class Text_to_speech(py_trees.behaviour.Behaviour):
    def __init__(self, name, process_id, action_id, text_output):
        super().__init__(name=name)
        self.PROCESS_ID = process_id
        self.ACTION_ID = action_id
        self.OUTPUT = text_output

        self.publisher = None

        self.bb = self.attach_blackboard_client(name=action_id)
        self.bb.register_key('memory_process_name', access=Access.WRITE)
        self.bb.register_key('memory_action_name', access=Access.WRITE)

    def setup(self, **kwargs):
        self.publisher = kwargs.get("tts_publisher")

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID
        if self.publisher is None:
            self.logger.info(self.OUTPUT)  # Offline demo without ROS.
        else:
            msg = TtsOutput()
            msg.output = self.OUTPUT
            try:
                self.publisher.publish(msg)
            except Exception as exc:
                self.logger.error(f"TTS publish failed: {exc}")
                return Status.FAILURE
        return Status.SUCCESS

