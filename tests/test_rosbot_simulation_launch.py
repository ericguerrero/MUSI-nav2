"""Unit tests for the pure helpers of rosbot_simulation.launch.py.

Runs inside the nav2_student:humble container. See tests/run_unit_tests.sh.
"""

import importlib.util

import pytest

LAUNCH_FILE = "/ros2_ws/src/rosbot_simulation.launch.py"

# The file name holds dots, so it cannot be imported by module name.
_spec = importlib.util.spec_from_file_location("rosbot_simulation_launch", LAUNCH_FILE)
assert _spec is not None and _spec.loader is not None
launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(launch)


@pytest.fixture
def worlds_dir(tmp_path):
    for name in ("husarion_world", "husarion_office"):
        (tmp_path / f"{name}.sdf").write_text("<sdf/>")
    (tmp_path / "notes.txt").write_text("not a world")
    return tmp_path


def test_world_name_resolves_to_sdf_in_worlds_dir(worlds_dir):
    assert launch.resolve_world("husarion_office", str(worlds_dir)) == str(
        worlds_dir / "husarion_office.sdf"
    )


def test_absolute_sdf_path_is_used_as_given(worlds_dir, tmp_path_factory):
    own = tmp_path_factory.mktemp("own") / "landmark_world.sdf"
    own.write_text("<sdf/>")
    assert launch.resolve_world(str(own), str(worlds_dir)) == str(own)


def test_world_name_resolves_to_sdf_in_local_dir(worlds_dir, tmp_path_factory):
    local = tmp_path_factory.mktemp("local")
    (local / "park_bay.sdf").write_text("<sdf/>")
    assert launch.resolve_world("park_bay", str(worlds_dir), str(local)) == str(
        local / "park_bay.sdf"
    )


def test_missing_local_dir_is_not_an_error(worlds_dir):
    assert launch.resolve_world("husarion_world", str(worlds_dir), "/nowhere") == str(
        worlds_dir / "husarion_world.sdf"
    )


def test_unknown_world_names_the_available_ones(worlds_dir):
    with pytest.raises(launch.WorldNotFoundError) as err:
        launch.resolve_world("turtlebot3_world", str(worlds_dir))
    message = str(err.value)
    assert "turtlebot3_world" in message
    assert "husarion_office, husarion_world" in message
    assert "notes" not in message


def test_missing_absolute_path_is_an_error(worlds_dir):
    with pytest.raises(launch.WorldNotFoundError):
        launch.resolve_world("/nowhere/world.sdf", str(worlds_dir))


@pytest.mark.parametrize(
    "value, expected",
    [("true", "True"), ("True", "True"), ("false", "False"), ("FALSE", "False")],
)
def test_flags_become_the_capitalised_form_husarion_expects(value, expected):
    assert launch.gz_flag(value) == expected


def test_flag_other_than_true_or_false_is_rejected():
    with pytest.raises(launch.InvalidFlagError):
        launch.gz_flag("yes")


WORLDS_YAML = """
worlds:
  park_bay:
    path: /shared/worlds/park_bay.world
    default_spawn: {x: 0.0, y: 0.0, z: 0.01}
    camera: "-1.5 0.5 2.2 0 0.97 0"
  landmark:
    path: /shared/worlds/landmark_world.world
"""


@pytest.fixture
def worlds_yaml(tmp_path):
    path = tmp_path / "worlds.yaml"
    path.write_text(WORLDS_YAML)
    return str(path)


def test_world_entry_is_found_by_name(worlds_yaml):
    assert launch.world_entry("park_bay", worlds_yaml)["camera"] == "-1.5 0.5 2.2 0 0.97 0"


def test_world_without_entry_gives_empty_entry(worlds_yaml):
    assert launch.world_entry("husarion_world", worlds_yaml) == {}
    assert launch.world_entry("/abs/park_bay.sdf", worlds_yaml) == {}
    assert launch.world_entry("park_bay", "/nowhere/worlds.yaml") == {}


def test_spawn_comes_from_the_world_when_not_given(worlds_yaml):
    entry = launch.world_entry("park_bay", worlds_yaml)
    assert launch.spawn_pose("", "", entry) == ("0.0", "0.0")


def test_given_spawn_wins_over_the_world(worlds_yaml):
    entry = launch.world_entry("park_bay", worlds_yaml)
    assert launch.spawn_pose("1.5", "", entry) == ("1.5", "0.0")


def test_spawn_height_comes_from_the_world(worlds_yaml):
    assert launch.spawn_height(launch.world_entry("park_bay", worlds_yaml)) == "0.01"


def test_spawn_height_defaults_to_the_ground_plane():
    assert launch.spawn_height({}) == "0.0"
    assert launch.spawn_height({"default_spawn": {"x": 1.0}}) == "0.0"


def test_spawn_falls_back_to_the_husarion_default():
    assert launch.spawn_pose("", "", {}) == ("0.0", "-2.0")


def test_gui_config_gets_the_world_camera():
    text = "<a>\n    <camera_pose>-6 0 6 0 0.5 0</camera_pose>\n</a>\n"
    out = launch.gui_config_with_camera(text, "-1.5 0.5 2.2 0 0.97 0")
    assert "<camera_pose>-1.5 0.5 2.2 0 0.97 0</camera_pose>" in out
    assert "-6 0 6" not in out


def test_gui_config_without_camera_pose_is_an_error():
    with pytest.raises(ValueError):
        launch.gui_config_with_camera("<a/>", "0 0 1 0 0 0")


def test_fortress_only_world_is_found_in_its_own_section(tmp_path):
    path = tmp_path / "worlds.yaml"
    path.write_text(WORLDS_YAML + """
fortress_worlds:
  husarion_office:
    default_spawn: {x: 0.0, y: -2.0}
    camera: "-0.8 -2 5 0 1.4 0"
""")
    assert launch.world_entry("husarion_office", str(path))["camera"] == "-0.8 -2 5 0 1.4 0"
    assert launch.world_entry("park_bay", str(path))["camera"] == "-1.5 0.5 2.2 0 0.97 0"


def test_spawn_fallback_can_be_another_robots():
    assert launch.spawn_pose("", "", {}, default=("0.0", "0.0")) == ("0.0", "0.0")
