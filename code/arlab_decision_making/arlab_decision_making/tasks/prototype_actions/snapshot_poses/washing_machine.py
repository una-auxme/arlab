"""Front view: camera centred in front of the drum opening."""


def calculate_pose():
    drum_forward = 0.75
    drum_height = 0.65
    viewing_distance = 0.35
    return (drum_forward - viewing_distance, 0.0, drum_height), 0.0
