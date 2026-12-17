#!/usr/bin/env python3
"""
Grasp pose utilities.

Turns a desired grasp (object point, approach direction, object axis) into the
pose of the flange frame ``tool0`` that MoveIt plans for, taking the measured
TCP offset of the selected grip type into account.

Frames used here:
    base_link  Robot base; all inputs and outputs are expressed in it.
    tool0      Robot flange; MoveIt's end effector link for pick/place.
    grasp      Frame spanned by the grasp geometry (in base_link):
                   x = approach direction (hand moves along it into the object)
                   z = object axis, made orthogonal to x
                   y = z cross x

Per grip type, ``GRIP_CONFIGS`` states:
    tcp_offset     Vector flange -> TCP, in tool0 coordinates, in metres.
    approach_axis  tool0 axis that must point along the approach direction.
    object_axis    tool0 axis that must lie parallel to the object axis.
                   The hand is then planar to the plane spanned by approach
                   direction and object axis.

Pure math, no ROS dependency: positions are (x, y, z) tuples, quaternions are
(x, y, z, w) tuples.
"""

import math
from typing import Dict, Optional, Sequence, Tuple

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]  # x, y, z, w
Mat3 = Tuple[Vec3, Vec3, Vec3]  # rows


GRIP_CONFIGS: Dict[str, Dict[str, Vec3]] = {
    # approach_axis / object_axis: NOT VERIFIED YET, placeholders until the
    # hand axes are determined for each grip type.
    "cylindrical": {
        "tcp_offset": (0.060, 0.000, 0.135),
        "approach_axis": (0.0, 0.0, 1.0),
        "object_axis": (0.0, 1.0, 0.0),
    },
    # approach_axis / object_axis guessed from the taught pinch orientation
    # (w=0.532, x=-0.543, y=0.195, z=-0.619), assuming the test object stood
    # upright: tool0 z pointed roughly forward, tool0 -y roughly up.
    "pinch": {
        "tcp_offset": (0.1069, 0.01896, 0.13057),
        "approach_axis": (0.0, 0.0, 1.0),
        "object_axis": (0.0, -1.0, 0.0),
    },
    "lateral": {
        "tcp_offset": (0.07494, 0.03024, 0.14197),
        "approach_axis": (0.0, 0.0, 1.0),
        "object_axis": (0.0, 1.0, 0.0),
    },
    # Not measured yet.
    "spherical": {
        "tcp_offset": (0.0, 0.0, 0.0),
        "approach_axis": (0.0, 0.0, 1.0),
        "object_axis": (0.0, 1.0, 0.0),
    },
    "tridigital": {
        "tcp_offset": (0.0, 0.0, 0.0),
        "approach_axis": (0.0, 0.0, 1.0),
        "object_axis": (0.0, 1.0, 0.0),
    },
}

# Used as object axis when none is given (upright objects).
DEFAULT_OBJECT_AXIS: Vec3 = (0.0, 0.0, 1.0)

_EPS = 1e-6


# --------------------------------------------------------------------------- #
# Small vector / matrix helpers
# --------------------------------------------------------------------------- #
def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _scale(a: Sequence[float], s: float) -> Vec3:
    return (a[0] * s, a[1] * s, a[2] * s)


def _sub(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _norm(a: Sequence[float]) -> float:
    return math.sqrt(_dot(a, a))


def _normalize(a: Sequence[float]) -> Vec3:
    n = _norm(a)
    if n < _EPS:
        raise ValueError(f"Vector {tuple(a)} has (near) zero length")
    return _scale(a, 1.0 / n)


def _from_columns(c0: Vec3, c1: Vec3, c2: Vec3) -> Mat3:
    return ((c0[0], c1[0], c2[0]), (c0[1], c1[1], c2[1]), (c0[2], c1[2], c2[2]))


def _transpose(m: Mat3) -> Mat3:
    return _from_columns(m[0], m[1], m[2])


def _matmul(a: Mat3, b: Mat3) -> Mat3:
    bt = _transpose(b)
    return tuple(tuple(_dot(row, col) for col in bt) for row in a)  # type: ignore[return-value]


def _matvec(m: Mat3, v: Sequence[float]) -> Vec3:
    return (_dot(m[0], v), _dot(m[1], v), _dot(m[2], v))


def quat_to_matrix(q: Quat) -> Mat3:
    """Quaternion (x, y, z, w) -> rotation matrix."""
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def matrix_to_quat(m: Mat3) -> Quat:
    """Rotation matrix -> quaternion (x, y, z, w), w >= 0."""
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (m[2][1] - m[1][2]) / s
        y = (m[0][2] - m[2][0]) / s
        z = (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        w = (m[2][1] - m[1][2]) / s
        x = 0.25 * s
        y = (m[0][1] + m[1][0]) / s
        z = (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        w = (m[0][2] - m[2][0]) / s
        x = (m[0][1] + m[1][0]) / s
        y = 0.25 * s
        z = (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        w = (m[1][0] - m[0][1]) / s
        x = (m[0][2] + m[2][0]) / s
        y = (m[1][2] + m[2][1]) / s
        z = 0.25 * s
    if w < 0:
        x, y, z, w = -x, -y, -z, -w
    return (x, y, z, w)


# --------------------------------------------------------------------------- #
# Grasp frame construction
# --------------------------------------------------------------------------- #
def frame_from_axes(primary: Sequence[float], secondary: Sequence[float]) -> Mat3:
    """Right-handed frame with x = primary, z = secondary made orthogonal to x.

    Columns of the returned matrix are the frame axes.

    Raises:
        ValueError: if a vector is zero or both are (nearly) parallel.
    """
    x = _normalize(primary)
    z_raw = _sub(secondary, _scale(x, _dot(secondary, x)))
    if _norm(z_raw) < 1e-3 * max(_norm(secondary), _EPS):
        raise ValueError("Approach direction and object axis are (nearly) parallel")
    z = _normalize(z_raw)
    y = _cross(z, x)
    return _from_columns(x, y, z)


def compute_tool0_pose(
    object_point: Sequence[float],
    grip_type: str,
    approach_dir: Optional[Sequence[float]] = None,
    object_axis: Optional[Sequence[float]] = None,
    fallback_orientation: Optional[Quat] = None,
) -> Tuple[Vec3, Quat]:
    """Compute the tool0 pose that puts the grip type's TCP on object_point.

    Orientation:
        - approach_dir given: tool0 is aligned so that the grip type's
          approach_axis points along approach_dir and its object_axis lies
          parallel to object_axis (DEFAULT_OBJECT_AXIS if None).
        - approach_dir None: fallback_orientation is used as tool0 orientation.

    Position:
        p_tool0 = object_point - R_base_tool0 * tcp_offset

    Args:
        object_point: Point the TCP should reach, base_link, metres.
        grip_type: Key of GRIP_CONFIGS.
        approach_dir: Direction the hand moves into the object, base_link.
        object_axis: Main axis of the object, base_link.
        fallback_orientation: tool0 orientation (x, y, z, w) if no approach_dir.

    Returns:
        (position, orientation) of tool0 in base_link.

    Raises:
        KeyError: unknown grip type.
        ValueError: degenerate vectors, or neither approach_dir nor
            fallback_orientation given.
    """
    cfg = GRIP_CONFIGS[grip_type]

    if approach_dir is not None:
        axis = object_axis if object_axis is not None else DEFAULT_OBJECT_AXIS
        r_base_grasp = frame_from_axes(approach_dir, axis)
        r_tool0_grasp = frame_from_axes(cfg["approach_axis"], cfg["object_axis"])
        r_base_tool0 = _matmul(r_base_grasp, _transpose(r_tool0_grasp))
    elif fallback_orientation is not None:
        r_base_tool0 = quat_to_matrix(fallback_orientation)
    else:
        raise ValueError("Need approach_dir or fallback_orientation")

    position = _sub(object_point, _matvec(r_base_tool0, cfg["tcp_offset"]))
    return position, matrix_to_quat(r_base_tool0)
