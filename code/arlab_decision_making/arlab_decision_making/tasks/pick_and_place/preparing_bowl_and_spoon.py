"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from arlab_knowledge_interfaces.msg import EntityType
from ..prototype_actions.localize_entity import LocalizeEntity
from ..prototype_actions.navigate_to import NavigateTo
from ..prototype_actions.pick import Pick
from ..prototype_actions.place import Place

PROCESS_ID = 'pick.bowl'


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Preparing Bowl And Spoon',
        memory=True,
        children=[
            with_action_resume(NavigateTo(
                name='Navigate to table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.navigate_to_table',
                entity_type=EntityType.TABLE, node=node,
            )),
            with_action_resume(LocalizeEntity(
                name='Localize spoon', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.localize_spoon',
                entity_type=EntityType.TABLE, node=node,
                expected_labels=('031_spoon',),
            )),
            with_action_resume(Pick(
                name='Grab spoon', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.grab_spoon',
                entity_type=EntityType.PICKABLE, node=node,
                labels=('031_spoon',),
            )),
            with_action_resume(Place(
                name='Place spoon in bowl', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.place_spoon_in_bowl',
                node=node,
            )),
            with_action_resume(LocalizeEntity(
                name='Localize bowl', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.localize_bowl',
                entity_type=EntityType.TABLE, node=node,
                expected_labels=('024_bowl',),
            )),
            with_action_resume(Pick(
                name='Grab bowl', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.grab_bowl',
                entity_type=EntityType.PICKABLE, node=node,
                labels=('024_bowl',),
            )),
            with_action_resume(Place(
                name='Place bowl on table', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.place_bowl_on_table',
                node=node,
            )),
            with_action_resume(LocalizeEntity(
                name='Localize spoon again', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.localize_spoon_again',
                entity_type=EntityType.TABLE, node=node,
                expected_labels=('031_spoon',),
            )),
            with_action_resume(Pick(
                name='Grab spoon again', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.grab_spoon_again',
                entity_type=EntityType.PICKABLE, node=node,
                labels=('031_spoon',),
            )),
            with_action_resume(Place(
                name='Place spoon next to bowl', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.place_spoon_next_to_bowl',
                node=node,
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
