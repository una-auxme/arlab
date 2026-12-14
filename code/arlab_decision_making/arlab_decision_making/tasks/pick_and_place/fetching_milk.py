"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from arlab_knowledge_interfaces.msg import EntityType
from ..prototype_actions.localize_entity import LocalizeEntity
from ..prototype_actions.navigate_to import NavigateTo
from ..prototype_actions.pick import Pick
from ..prototype_actions.place import Place

PROCESS_ID = 'pick.milk'


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Fetching Milk',
        memory=True,
        children=[
            with_action_resume(NavigateTo(
                name='Navigate to table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.navigate_to_table',
                entity_type=EntityType.TABLE, node=node,
            )),
            with_action_resume(LocalizeEntity(
                name='Localize milk', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.localize_milk',
                entity_type=EntityType.TABLE, node=node,
                expected_labels=('milk',),
            )),
            with_action_resume(Pick(
                name='Grab milk', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.grab_milk',
                entity_type=EntityType.PICKABLE, node=node,
                labels=('milk',),
            )),
            with_action_resume(Place(
                name='Place milk on table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.place_milk_on_table',
                node=node,
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
