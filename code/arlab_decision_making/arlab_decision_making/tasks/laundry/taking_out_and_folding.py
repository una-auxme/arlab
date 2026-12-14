"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from arlab_knowledge_interfaces.msg import EntityType
from ..prototype_actions.ask_for_help import AskForHelp
from ..prototype_actions.localize_entity import LocalizeEntity
from ..prototype_actions.pick import Pick
from ..prototype_actions.place import Place

PROCESS_ID = 'laundry.fold'


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Taking Out And Folding',
        memory=True,
        children=[
            with_action_resume(LocalizeEntity(
                name='Localize shirt in laundry bin', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.localize_shirt_in_laundry_bin',
                entity_type=EntityType.TABLE, node=node,
                expected_labels=('shirt', 'tshirt', 't-shirt', 'T-shirt', 't_shirt'),
            )),
            with_action_resume(Pick(
                name='Robot takes one shirt', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.robot_takes_one_shirt',
                entity_type=EntityType.PICKABLE, node=node,
                labels=('shirt', 'tshirt', 't-shirt', 'T-shirt', 't_shirt'),
            )),
            with_action_resume(Place(
                name='Robot places shirt on table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.robot_places_shirt_on_table',
                node=node,
            )),
            with_action_resume(AskForHelp(
                name='Request folding assistance', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.request_folding_assistance',
                text_output='Please fold the shirt and say shirt folded.',
                expected_response='shirt folded', node=node,
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
