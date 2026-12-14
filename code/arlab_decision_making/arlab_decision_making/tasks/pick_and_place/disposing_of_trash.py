"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from arlab_knowledge_interfaces.msg import EntityType
from ..prototype_actions.localize_entity import LocalizeEntity
from ..prototype_actions.navigate_to import NavigateTo
from ..prototype_actions.pick import Pick
from ..prototype_actions.place import Place

PROCESS_ID = 'pick.trash'


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Disposing Of Trash',
        memory=True,
        children=[
            with_action_resume(NavigateTo(
                name='Navigate to table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.navigate_to_table',
                entity_type=EntityType.TABLE, node=node,
            )),
            with_action_resume(LocalizeEntity(
                name='Localize trash object on table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.localize_trash_object_on_table',
                entity_type=EntityType.TABLE, node=node,
                expected_labels=('trash', 'trash_object'),
            )),
            with_action_resume(Pick(
                name='Grab trash object on table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.grab_trash_object_on_table',
                entity_type=EntityType.PICKABLE, node=node,
                labels=('trash', 'trash_object'),
            )),
            with_action_resume(NavigateTo(
                name='Navigate to trash bin', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.navigate_to_trash_bin',
                entity_type=EntityType.TRASH_BIN, node=node,
            )),
            with_action_resume(Place(
                name='Dispose trash object', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.dispose_trash_object',
                node=node,
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
