"""Task process using reusable prototype actions."""

import py_trees
from ...resume_conditions import with_action_resume, with_process_resume
from ..prototype_actions.place import Place
from py_trees.common import Access, Status

PROCESS_ID = 'pick.shelf'


class IdentifyObjectCategory(py_trees.behaviour.Behaviour):
    PROCESS_ID = PROCESS_ID
    ACTION_ID = PROCESS_ID + '.identify_object_category'

    def __init__(self):
        super().__init__(name='Identify Object Category')
        self.bb = self.attach_blackboard_client(name=self.ACTION_ID)
        self.bb.register_key("memory_process_name", access=Access.WRITE)
        self.bb.register_key("memory_action_name", access=Access.WRITE)

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID
        self.logger.error('No object-category selection prototype yet.')
        return Status.FAILURE


class DetermineCorrectShelfPosition(py_trees.behaviour.Behaviour):
    PROCESS_ID = PROCESS_ID
    ACTION_ID = PROCESS_ID + '.determine_correct_shelf_position'

    def __init__(self):
        super().__init__(name='Determine Correct Shelf Position')
        self.bb = self.attach_blackboard_client(name=self.ACTION_ID)
        self.bb.register_key("memory_process_name", access=Access.WRITE)
        self.bb.register_key("memory_action_name", access=Access.WRITE)

    def update(self):
        self.bb.memory_process_name = self.PROCESS_ID
        self.bb.memory_action_name = self.ACTION_ID
        self.logger.error('No shelf-position selection interface yet.')
        return Status.FAILURE


def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name='Sorting Into Shelf',
        memory=True,
        children=[
            with_action_resume(IdentifyObjectCategory()),
            with_action_resume(DetermineCorrectShelfPosition()),
            with_action_resume(Place(
                name='Sort object into shelf', process_id=PROCESS_ID,
                action_id=PROCESS_ID + '.sort_object_into_shelf',
                node=node,
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
