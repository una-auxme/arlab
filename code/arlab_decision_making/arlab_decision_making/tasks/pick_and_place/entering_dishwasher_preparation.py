"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from arlab_knowledge_interfaces.msg import EntityType
from ..prototype_actions.ask_for_help import AskForHelp
from ..prototype_actions.localize_entity import LocalizeEntity
from ..prototype_actions.navigate_to import NavigateTo

PROCESS_ID = 'pick.prepare'


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Entering Dishwasher Preparation',
        memory=True,
        children=[
            with_action_resume(AskForHelp(
                name='Waiting state', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.waiting_state',
                text_output='Say start kitchen task when I may begin.',
                expected_response='start kitchen task', node=node,
            )),
            with_action_resume(NavigateTo(
                name='Navigation to kitchen', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.navigation_to_kitchen',
                entity_type=EntityType.DISHWASHER, node=node,
            )),
            with_action_resume(AskForHelp(
                name='Request opening of dishwasher', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.request_opening_of_dishwasher',
                text_output='Please open the dishwasher and say dishwasher open.',
                expected_response='dishwasher open', node=node,
            )),
            with_action_resume(AskForHelp(
                name='Request pulling out dishwasher rack', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.request_pulling_out_dishwasher_rack',
                text_output='Please pull out the dishwasher rack and say rack ready.',
                expected_response='rack ready', node=node,
            )),
            with_action_resume(LocalizeEntity(
                name='Localize dishwasher', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.localize_dishwasher',
                entity_type=EntityType.DISHWASHER, node=node,
                expected_labels=('dishwasher-rack',),
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
