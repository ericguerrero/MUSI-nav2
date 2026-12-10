"""Unit tests for the spawn helper of simulation.launch.py (TurtleBot3).

Runs inside the nav2_student:humble container. See tests/run_unit_tests.sh.
"""

import importlib.util

LAUNCH_FILE = "/ros2_ws/src/simulation.launch.py"

# The file name holds dots, so it cannot be imported by module name.
_spec = importlib.util.spec_from_file_location("simulation_launch", LAUNCH_FILE)
assert _spec is not None and _spec.loader is not None
launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(launch)

WORLDS = {
    "worlds": {
        "park_bay": {"path": "/x.world", "default_spawn": {"x": 0.0, "y": 0.0, "z": 0.01}},
        "landmark": {"path": "/y.world"},
    }
}
PARAMS = {"spawn": {"x": -1.0, "y": 2.0, "z": 0.1}}


def test_spawn_comes_from_the_world_when_not_given():
    assert launch.resolve_spawn("park_bay", "", "", "", WORLDS, PARAMS) == ("0.0", "0.0", "0.01")


def test_world_without_spawn_uses_the_simulation_params():
    assert launch.resolve_spawn("landmark", "", "", "", WORLDS, PARAMS) == ("-1.0", "2.0", "0.1")


def test_given_values_win():
    assert launch.resolve_spawn("park_bay", "2.0", "", "0.2", WORLDS, PARAMS) == ("2.0", "0.0", "0.2")


def test_no_params_falls_back_to_the_built_in_spawn():
    assert launch.resolve_spawn("landmark", "", "", "", WORLDS, {}) == ("-1.0", "2.0", "0.1")
