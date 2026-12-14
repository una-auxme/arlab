"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from ..prototype_actions.text_to_speech import Text_to_speech

PROCESS_ID = 'pick.complete'


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Completion',
        memory=True,
        children=[
            with_action_resume(Text_to_speech(
                name='Announce task completion', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.announce_task_completion',
                text_output='The task pick and place is completed.',
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
