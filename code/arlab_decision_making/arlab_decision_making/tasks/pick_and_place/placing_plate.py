"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from arlab_knowledge_interfaces.msg import EntityType
from ..prototype_actions.localize_entity import LocalizeEntity
from ..prototype_actions.navigate_to import NavigateTo
from ..prototype_actions.pick import Pick
from ..prototype_actions.place import Place

PROCESS_ID = 'pick.plate'


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Placing Plate',
        memory=True,
        children=[
            with_action_resume(NavigateTo(
                name='Navigate to table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.navigate_to_table',
                entity_type=EntityType.TABLE, node=node,
            )),
            with_action_resume(LocalizeEntity(
                name='Localize plate on table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.localize_plate_on_table',
                entity_type=EntityType.TABLE, node=node,
                expected_labels=('029_plate',),
            )),
            with_action_resume(Pick(
                name='Grab plate on table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.grab_plate_on_table',
                entity_type=EntityType.PICKABLE, node=node,
                labels=('029_plate',),
            )),
            with_action_resume(NavigateTo(
                name='Navigate to dishwasher', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.navigate_to_dishwasher',
                entity_type=EntityType.DISHWASHER, node=node,
            )),
            with_action_resume(Place(
                name='Place plate in dishwasher rack', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.place_plate_in_dishwasher_rack',
                node=node,
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
