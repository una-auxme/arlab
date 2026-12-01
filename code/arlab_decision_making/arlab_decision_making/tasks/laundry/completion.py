"""Announce task completion after the preceding processes succeed."""
"""Announce task completion after the preceding processes succeed."""

import py_trees
from ..prototype_actions.text_to_speech import Text_to_speech
from ...resume_conditions import (
    ACTION_DESCRIPTIONS, with_action_resume, with_process_resume,
)

PROCESS_ID = 'laundry.complete'


def create_process():
    sequence = py_trees.composites.Sequence(
        name='Completion',
        memory=True,
        children=[
            with_action_resume(
                Text_to_speech(
                    name="Announce Task Completion",
                    process_id=PROCESS_ID,
                    action_id=PROCESS_ID + ".announce_task_completion",
                    text_output=ACTION_DESCRIPTIONS[
                        PROCESS_ID + ".announce_task_completion"
                    ],
                )
            ),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
