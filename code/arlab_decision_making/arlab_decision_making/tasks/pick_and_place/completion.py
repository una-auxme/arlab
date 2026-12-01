"""Completion (PDF): editable per-action py_trees behaviours.
Each update() writes the current process/action to the shared Blackboard.
This is a non-driving prototype; every real ROS step must be implemented."""

import py_trees
from py_trees.common import Access, Status
from ..prototype_actions.text_to_speech import Text_to_speech
from ...resume_conditions import with_action_resume, with_process_resume

PROCESS_ID = 'pick.complete'


def create_process():
    """Build Completion as an ordered py_trees sequence."""
    sequence = py_trees.composites.Sequence(
        name='Completion',
        memory=True,
        children=[
            with_action_resume(Text_to_speech(
                name = "Announce Task Completion",
                process_id = PROCESS_ID,
                action_id = PROCESS_ID + ".announce_task_completion",
                text_output = "The task pick and place is completed"
                )
            )
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)

