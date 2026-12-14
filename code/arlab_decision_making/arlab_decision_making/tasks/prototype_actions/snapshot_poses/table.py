"""Top view: camera above the centre of the accessible tabletop."""


def calculate_pose():
    forward_to_centre = 0.60  # relative to stopped mobile base [m]
    table_height = 0.75
    viewing_distance = 0.40
    return (forward_to_centre, 0.0, table_height + viewing_distance), 90.0
