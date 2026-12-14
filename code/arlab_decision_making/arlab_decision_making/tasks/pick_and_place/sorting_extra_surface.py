"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from arlab_knowledge_interfaces.msg import EntityType
from ..prototype_actions.localize_entity import LocalizeEntity
from ..prototype_actions.navigate_to import NavigateTo
from ..prototype_actions.pick import Pick
from ..prototype_actions.place import Place

PROCESS_ID = 'pick.extra'


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Sorting Extra Surface',
        memory=True,
        children=[
            with_action_resume(NavigateTo(
                name='Navigate to extra surface', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.navigate_to_extra_surface',
                entity_type=EntityType.TABLE, node=node,
            )),
            with_action_resume(LocalizeEntity(
                name='Localize other object on extra surface', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.localize_other_object_on_extra_surface',
                entity_type=EntityType.TABLE, node=node,
                expected_labels=('other_object',),
            )),
            with_action_resume(Pick(
                name='Grab other object on extra surface', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.grab_other_object_on_extra_surface',
                entity_type=EntityType.PICKABLE, node=node,
                labels=('other_object',),
            )),
            with_action_resume(NavigateTo(
                name='Navigate to shelf', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.navigate_to_shelf',
                entity_type=EntityType.SHELF, node=node,
            )),
            with_action_resume(Place(
                name='Sort other object into shelf', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.sort_other_object_into_shelf',
                node=node,
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
