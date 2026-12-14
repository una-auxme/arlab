"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from arlab_knowledge_interfaces.msg import EntityType
from ..prototype_actions.ask_for_help import AskForHelp
from ..prototype_actions.localize_entity import LocalizeEntity
from ..prototype_actions.navigate_to import NavigateTo

PROCESS_ID = 'laundry.enter'


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Entering And Localization',
        memory=True,
        children=[
            with_action_resume(AskForHelp(
                name='Waiting state', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.waiting_state',
                text_output='Say start laundry when I may begin.',
                expected_response='start laundry', node=node,
            )),
            with_action_resume(NavigateTo(
                name='Navigation to laundry room', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.navigation_to_laundry_room',
                entity_type=EntityType.WASHER, node=node,
            )),
            with_action_resume(LocalizeEntity(
                name='Localize washing machine', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.localize_washing_machine',
                entity_type=EntityType.WASHER, node=node,
                expected_labels=('washer', 'washing_machine', 'washing-machine'),
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
