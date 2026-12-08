"""Announce task completion after the preceding processes succeed."""
"""Announce task completion after the preceding processes succeed."""

import py_trees
from py_trees.common import Access, Status
from ...resume_conditions import (
    with_action_resume, with_process_resume,
)

PROCESS_ID = 'laundry.complete'

class Completion(py_trees.behaviour.Behaviour):
    """PDF state: Completion."""

    PROCESS_ID = PROCESS_ID
    ACTION_ID = 'laundry.enter.completion_state'

    def __init__(self):
        super().__init__(name='Completion')
        self.bb = py_trees.blackboard.Client(name='laundry:Completion')
        self.bb.register_key("memory_process_name", access=Access.WRITE)
        self.bb.register_key("memory_action_name", access=Access.WRITE)

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID
        return Status.SUCCESS


def create_process():
    sequence = py_trees.composites.Sequence(
        name='Completion',
        memory=True,
        children=[
            with_action_resume(
                Completion()
            ),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
