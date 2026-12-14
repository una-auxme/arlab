"""Oblique view: camera above and in front of the rack."""
from math import cos, sin, radians


def calculate_pose():
    rack_forward = 0.75
    rack_height = 0.70
    viewing_distance = 0.35
    pitch = 45.0
    return (rack_forward - viewing_distance * cos(radians(pitch)), 0.0,
            rack_height + viewing_distance * sin(radians(pitch))), pitch
