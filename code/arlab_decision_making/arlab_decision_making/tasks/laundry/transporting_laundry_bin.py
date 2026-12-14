"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from arlab_knowledge_interfaces.msg import EntityType
from ..prototype_actions.ask_for_help import AskForHelp
from ..prototype_actions.navigate_to import NavigateTo
from ..prototype_actions.pick import Pick
from ..prototype_actions.place import Place

PROCESS_ID = 'laundry.transport'


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Transporting Laundry Bin',
        memory=True,
        children=[
            with_action_resume(AskForHelp(
                name='Request laundry bin transport', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.request_laundry_bin_transport',
                text_output='Please say transport confirmed when I may move the laundry bin.',
                expected_response='transport confirmed', node=node,
            )),
            with_action_resume(Pick(
                name='Pick up laundry bin', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.pick_up_laundry_bin',
                entity_type=EntityType.LAUNDRY_BASKET, node=node,
            )),
            with_action_resume(NavigateTo(
                name='Navigation to table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.navigation_to_table',
                entity_type=EntityType.TABLE, node=node,
            )),
            with_action_resume(Place(
                name='Place laundry bin', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.place_laundry_bin',
                node=node,
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
