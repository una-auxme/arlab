import re
import py_trees
from py_trees.common import Access, Status
from arlab_common_interfaces.msg import TtsOutput, WhisperTranscript


def normalize(text):
    return ' '.join(re.findall(r'\w+', text.casefold()))


class AskForHelp(py_trees.behaviour.Behaviour):
    def __init__(self, name, process_id, action_id, text_output, expected_response, node):
        super().__init__(name=name)
        self.PROCESS_ID = process_id
        self.ACTION_ID = action_id
        self.node = node
        self.text_output = text_output
        self.expected_response = normalize(expected_response)
        if not self.expected_response:
            raise ValueError('Expected response must not be empty')
        self.bb = self.attach_blackboard_client(name=action_id)
        self.bb.register_key('memory_process_name', access=Access.WRITE)
        self.bb.register_key('memory_action_name', access=Access.WRITE)
        self.publisher = None
        self.subscription = None
        self.active = False
        self.confirmed = False

    def setup(self, **kwargs):
        self.publisher = kwargs.get('tts_publisher')

    def initialise(self):
        self.confirmed = False
        self.active = False
        self.prompt_sent = False

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID
        if self.publisher is None:
            self.logger.error('No TTS publisher')
            return Status.FAILURE
        if not self.prompt_sent:
            # Do not publish into a disconnected TTS topic.
            if self.publisher.get_subscription_count() == 0:
                return Status.RUNNING
            self.subscription = self.node.create_subscription(
                WhisperTranscript, '/whisper/transcript', self.on_transcript, 10)
            self.publisher.publish(TtsOutput(output=self.text_output))
            self.prompt_sent = True
            self.active = True
        if not self.confirmed:
            return Status.RUNNING
        self.logger.info(f'{self.ACTION_ID} Succeeded')
        return Status.SUCCESS

    def on_transcript(self, msg):
        if self.active and normalize(msg.transcript) == self.expected_response:
            self.confirmed = True

    def terminate(self, new_status):
        self.active = False
        if self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
            self.subscription = None
