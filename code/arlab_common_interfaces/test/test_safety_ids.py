"""Consistency tests for the safety chain IDs (arlab_safety).

Checks the constants in SafetyModule.msg, SafetyNode.msg and SafetyState.msg
against the number ranges documented in those files. The CentralSafetyNode
receives SafetyNode IDs and SafetyState codes in the same `state` field on
`/global_heartbeat`, so every value must be unique and lie inside the range of
its owner. The owning module of a constant is taken from its name prefix,
e.g. MOVEMENT_ORCHESTRATOR belongs to SafetyModule.MOVEMENT.

The .msg files are parsed as text instead of importing the generated message
classes, so the tests run without a ROS 2 installation or colcon build.
"""

import re
from collections import Counter
from pathlib import Path

MSG_DIR = Path(__file__).resolve().parents[1] / "msg"

# Constant line of a .msg file, e.g. "int32 MOVEMENT=1"
CONSTANT_PATTERN = re.compile(r"^\s*[\w/]+\s+(\w+)\s*=\s*(-?\d+)", re.MULTILINE)

# Module IDs above 9 would move SafetyNode IDs into the SafetyState module error range
MAX_MODULE_ID = 9


def constants(msg_name: str) -> list[tuple[str, int]]:
    """Return the constants of a .msg file in this package.

    Args:
        msg_name: Name of the message without extension, e.g. "SafetyNode".

    Returns:
        list[tuple[str, int]]: (name, value) of each constant, in file order.
    """
    text = (MSG_DIR / f"{msg_name}.msg").read_text()
    return [(name, int(value)) for name, value in CONSTANT_PATTERN.findall(text)]


def assert_unique(msg_name: str, entries: list[tuple[str, int]]) -> None:
    """Fail if two constants of a .msg file share the same value.

    Args:
        msg_name: Name of the message, used in the failure message.
        entries: (name, value) pairs from constants().
    """
    counts = Counter(value for _, value in entries)
    duplicates = {value: [name for name, v in entries if v == value] for value, count in counts.items() if count > 1}
    assert not duplicates, f"Duplicate IDs in {msg_name}.msg: {duplicates}"


def owning_module(name: str, modules: dict[str, int]) -> str | None:
    """Return the SafetyModule constant whose name prefixes the given constant.

    Args:
        name: Constant name from SafetyNode or SafetyState.
        modules: SafetyModule constants as {name: module_id}.

    Returns:
        str | None: Longest matching module name, or None if no module matches.
    """
    matches = [module for module in modules if name.startswith(f"{module}_")]
    return max(matches, key=len, default=None)


def test_module_ids() -> None:
    """Module IDs are unique and between 1 and MAX_MODULE_ID."""
    modules = constants("SafetyModule")
    assert modules, "No constants found in SafetyModule.msg"
    assert_unique("SafetyModule", modules)

    for name, module_id in modules:
        assert 1 <= module_id <= MAX_MODULE_ID, f"SafetyModule.{name}={module_id} is outside 1-{MAX_MODULE_ID}"


def test_node_ids() -> None:
    """Node IDs are unique and inside module_id * 100 to module_id * 100 + 99 of their module."""
    modules = dict(constants("SafetyModule"))
    nodes = constants("SafetyNode")
    assert_unique("SafetyNode", nodes)

    for name, node_id in nodes:
        module = owning_module(name, modules)
        assert module is not None, f"SafetyNode.{name} does not start with a SafetyModule name"

        low = modules[module] * 100
        high = low + 99
        assert low <= node_id <= high, f"SafetyNode.{name}={node_id} is outside the {module} range {low}-{high}"


def test_state_ids() -> None:
    """States are unique, module errors are inside their module range, all others are central states."""
    modules = dict(constants("SafetyModule"))
    states = constants("SafetyState")
    assert_unique("SafetyState", states)

    state_values = dict(states)
    assert state_values.get("REGISTERING") == -1, "SafetyState.REGISTERING must be -1"
    assert state_values.get("OK") == 0, "SafetyState.OK must be 0"

    for name, state in states:
        if name in ("REGISTERING", "OK"):
            continue

        module = owning_module(name, modules)
        if module is None:
            # States without module prefix are found by the CentralSafetyNode itself
            assert 1 <= state <= 99, f"SafetyState.{name}={state} has no module prefix and is outside the central range 1-99"
        else:
            low = 1000 + modules[module] * 100
            high = low + 99
            assert low <= state <= high, f"SafetyState.{name}={state} is outside the {module} range {low}-{high}"
