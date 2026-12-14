"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from arlab_knowledge_interfaces.msg import EntityType
from ..prototype_actions.ask_for_help import AskForHelp
from ..prototype_actions.localize_entity import LocalizeEntity
from ..prototype_actions.pick import Pick
from ..prototype_actions.place import Place

PROCESS_ID = 'laundry.unload'


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Unloading Washing Machine',
        memory=True,
        children=[
            with_action_resume(AskForHelp(
                name='Request opening of washing machine', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.request_opening_of_washing_machine',
                text_output='Please open the washing machine and say washing machine open.',
                expected_response='washing machine open', node=node,
            )),
            with_action_resume(LocalizeEntity(
                name='Localize shirt in washing machine', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.localize_shirt_in_washing_machine',
                entity_type=EntityType.WASHER, node=node,
                expected_labels=('shirt', 'tshirt', 't-shirt', 'T-shirt', 't_shirt'),
            )),
            with_action_resume(Pick(
                name='Grab at least one tshirt', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.grab_at_least_one_tshirt',
                entity_type=EntityType.PICKABLE, node=node,
                labels=('shirt', 'tshirt', 't-shirt', 'T-shirt', 't_shirt'),
            )),
            with_action_resume(Place(
                name='Place shirts in laundry bin', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.place_shirts_in_laundry_bin',
                node=node,
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
