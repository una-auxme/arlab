"""Resume condition nodes inspired by CheckMemoryTop/CheckMemoryUnder.

A selector returns SUCCESS for a *skip*, FAILURE for *execute child*.
Memory is only consumed at the exact interrupted action: all preceding
processes and actions are skipped, while later ones execute normally.
"""

import py_trees
from py_trees.common import Access, Status
from .tasks.prototype_actions.text_to_speech import Text_to_speech
from .tasks.prototype_actions.ask_for_help import AskForHelp


ACTION_DESCRIPTIONS = {
    'laundry.enter.waiting_state': 'I am waiting for the door to open.',
    'laundry.enter.navigation_to_laundry_room': 'I am going to the laundry room.',
    'laundry.enter.localize_washing_machine': 'I am locating the washing machine.',
    'laundry.unload.request_opening_of_washing_machine': 'Please open the washing machine.',
    'laundry.unload.wait_for_opening_confirmation': 'I am waiting for confirmation that the washing machine is open.',
    'laundry.unload.grab_at_least_one_tshirt': 'I am picking up a shirt from the washing machine.',
    'laundry.unload.place_shirts_in_laundry_bin': 'I am placing the shirts in the laundry bin.',
    'laundry.transport.request_laundry_bin_transport': 'Please confirm that I may transport the laundry bin.',
    'laundry.transport.wait_for_transport_confirmation': 'I am waiting for transport confirmation.',
    'laundry.transport.pick_up_laundry_bin': 'I am picking up the laundry bin.',
    'laundry.transport.navigation_to_table': 'I am going to the table.',
    'laundry.transport.place_laundry_bin': 'I am placing the laundry bin at the table.',
    'laundry.fold.robot_takes_one_shirt': 'I am taking a shirt from the laundry bin.',
    'laundry.fold.robot_places_shirt_on_table': 'I am placing the shirt on the table.',
    'laundry.fold.request_folding_assistance': 'Please help me fold the shirt.',
    'laundry.fold.wait_for_folding_confirmation': 'I am waiting for confirmation that the shirt is folded.',
    'laundry.complete.announce_task_completion': 'The laundry task is completed.',
    'pick.prepare.waiting_state': 'I am waiting to enter the kitchen.',
    'pick.prepare.navigation_to_kitchen': 'I am going to the kitchen.',
    'pick.prepare.request_opening_of_dishwasher': 'Please open the dishwasher.',
    'pick.prepare.wait_for_opening_confirmation': 'I am waiting for confirmation that the dishwasher is open.',
    'pick.prepare.request_pulling_out_dishwasher_rack': 'Please pull out the dishwasher rack.',
    'pick.prepare.wait_for_rack_confirmation': 'I am waiting for confirmation that the rack is pulled out.',
    'pick.plate.localize_plate_on_table': 'I am locating the plate on the table.',
    'pick.plate.grab_plate_on_table': 'I am picking up the plate.',
    'pick.plate.place_plate_in_dishwasher_rack': 'I am placing the plate in the dishwasher rack.',
    'pick.cutlery.localize_cutlery_on_table': 'I am locating the cutlery on the table.',
    'pick.cutlery.grab_cutlery_on_table': 'I am picking up the cutlery.',
    'pick.cutlery.place_cutlery_in_dishwasher_rack': 'I am placing the cutlery in the dishwasher rack.',
    'pick.shelf.identify_object_category': 'I am identifying the object category.',
    'pick.shelf.determine_correct_shelf_position': 'I am determining the correct shelf position.',
    'pick.shelf.sort_object_into_shelf': 'I am placing the object on the shelf.',
    'pick.trash.localize_trash_object_on_table': 'I am locating the trash on the table.',
    'pick.trash.grab_trash_object_on_table': 'I am picking up the trash.',
    'pick.trash.dispose_trash_object': 'I am disposing of the trash.',
    'pick.extra.localize_other_object_on_extra_surface': 'I am locating the object on the extra surface.',
    'pick.extra.grab_other_object_on_extra_surface': 'I am picking up the object from the extra surface.',
    'pick.extra.sort_other_object_into_shelf': 'I am placing the object on the shelf.',
    'pick.bowl.grab_spoon': 'I am picking up the spoon.',
    'pick.bowl.place_spoon_in_bowl': 'I am placing the spoon in the bowl.',
    'pick.bowl.grab_bowl': 'I am picking up the bowl.',
    'pick.bowl.place_bowl_on_table': 'I am placing the bowl on the table.',
    'pick.bowl.place_spoon_next_to_bowl': 'I am placing the spoon next to the bowl.',
    'pick.cereal.localize_cereal': 'I am locating the cereal.',
    'pick.cereal.grab_cereal': 'I am picking up the cereal.',
    'pick.cereal.place_cereal_on_table': 'I am placing the cereal on the table.',
    'pick.milk.localize_milk': 'I am locating the milk.',
    'pick.milk.grab_milk': 'I am picking up the milk.',
    'pick.milk.place_milk_on_table': 'I am placing the milk on the table.',
}


class CheckResumeProcess(py_trees.behaviour.Behaviour):
    """Skip other processes while the resume pointer is still active."""

    def __init__(self, process_id: str):
        super().__init__(name=f"Skip process? {process_id}")
        self.process_id = process_id
        self.bb = py_trees.blackboard.Client(name=f"CheckProcess:{process_id}")
        self.bb.register_key("retry_flag", access=Access.READ)
        self.bb.register_key("memory_process_name", access=Access.READ)

    def update(self):
        if self.bb.retry_flag and self.bb.memory_process_name != self.process_id:
            return Status.SUCCESS  # not the interrupted process: skip
        return Status.FAILURE      # run the process subtree


class CheckResumeAction(py_trees.behaviour.Behaviour):
    """Skip earlier actions and consume retry only at the matching one."""

    def __init__(self, process_id: str, action_id: str):
        super().__init__(name=f"Skip action? {action_id}")
        self.process_id = process_id
        self.action_id = action_id
        self.bb = py_trees.blackboard.Client(name=f"CheckAction:{action_id}")
        self.bb.register_key("retry_flag", access=Access.WRITE)
        self.bb.register_key("memory_process_name", access=Access.READ)
        self.bb.register_key("memory_action_name", access=Access.READ)

    def update(self):
        if not self.bb.retry_flag:
            return Status.FAILURE  # normal execution
        if self.bb.memory_process_name != self.process_id:
            return Status.FAILURE  # process condition handles this case
        if self.bb.memory_action_name != self.action_id:
            return Status.SUCCESS  # earlier action -> skip
        self.bb.retry_flag = False  # exact target reached; resume normal BT
        return Status.FAILURE


class AnnounceAction(Text_to_speech):
    def __init__(self, action):
        super().__init__(
            name=f"Announce: {action.name}",
            process_id=action.PROCESS_ID,
            action_id=action.ACTION_ID,
            text_output=ACTION_DESCRIPTIONS.get(action.ACTION_ID, action.name),
        )

    def update(self):
        super().update()
        return Status.FAILURE  # Selector continues with the actual action.


def with_action_resume(action: py_trees.behaviour.Behaviour):
    """Check resume, announce the action, then execute it."""
    children = [CheckResumeAction(action.PROCESS_ID, action.ACTION_ID)]
    if not isinstance(action, (Text_to_speech, AskForHelp)):
        children.append(AnnounceAction(action))
    children.append(action)

    return py_trees.composites.Selector(
        name=f"Resume action: {action.name}",
        memory=True,
        children=children,
    )


def with_process_resume(process_id: str, subtree):
    """Research thesis: Selector(CheckMemoryTop, process subtree)."""
    return py_trees.composites.Selector(
        name=f"Resume process: {process_id}",
        memory=True,
        children=[CheckResumeProcess(process_id), subtree],
    )
