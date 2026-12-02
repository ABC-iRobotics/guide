"""Every LIBERO task's Episode.yaml loads with its task-local recipes and its real values, and the solver's context
gives each skill the keys it reads (offline: no sim). Also the task-local skills (Push, OpenDoor, CloseDoor) and the
PutOn call sites that were the PutIn / PutOnTilted aliases (guide-ex-node-gate 2026-12-02)."""
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from guide_core.scene.robot_profile import resolve
from guide_ex.core.states import Layer
from guide_ex.recipe import load
from guide_ex.recipe.solve import context, recipe_values

LIBERO = Path(__file__).resolve().parents[1]
EPISODES = sorted(LIBERO.glob("*/*/config/recipes/Episode.yaml"))
STEP = ("target", "top", "support", "pick", "place", "subtask", "joint_body")  # solve.STEP_DEFAULTS: what a skill reads


def task_dir(suite, name):
    return LIBERO / suite / name / "config"


def episode(cfg: Path):
    init = yaml.safe_load((cfg / "init.yaml").read_text())
    entry = resolve(init["robots"]["franka"])
    tree = load(cfg / "recipes/Episode.yaml", values=recipe_values(entry, init), search_paths=[cfg / "recipes"])
    return tree, entry


def child(node, name):
    return next(c for c in node.children if c.name == name)


def pose(node, name):
    p = child(node, name).static_args["r_pose"]
    return p.position.to_numpy(), p.orientation.rot.as_matrix()


@pytest.mark.parametrize("ep", EPISODES, ids=lambda p: f"{p.parents[3].name}/{p.parents[2].name}")
def test_the_episode_loads_and_the_context_feeds_every_skill(ep):
    cfg = ep.parents[1]
    tree, entry = episode(cfg)
    doc = yaml.safe_load((cfg / "task.yaml").read_text())
    goal = [{"on" if k is True else k: v for k, v in g.items()} for g in doc["goal"]]  # YAML 1.1 reads `on:` as True (RecipeScene's fix)
    reply = {"task": doc["language"]["task"], "target": doc["target"], "goal": goal, "subtasks": doc["language"]["subtasks"]}
    ctx = context("/Sim_0/Scene_0", None, entry, "", json.dumps(reply))
    read = {v for c in tree.children for v in c.dynamic_map.values() if v.rsplit("_", 1)[0] in STEP or v in STEP}
    assert read, "no skill reads the goal"
    assert {k: ctx.get(k) for k in read if not ctx.get(k)} == {}


def test_push_is_task_local_and_a_stalled_push_lifts_away():
    tree, _ = episode(task_dir("goal", "push_the_plate_to_the_front_of_the_stove"))
    push = child(tree, "Push")
    assert push.level == Layer.SUBTASK and {"top", "support", "push"} <= set(push.dynamic_map)
    assert push.children[0].dynamic_map["subtask"] == "push"
    assert child(push, "PushPoses").static_args["reach"] == pytest.approx(0.07 + 0.01)  # the plate's radius + 1 cm
    end_stop = push.recover["PushToGoal"][0].node
    names = [c.name for c in push.children]
    assert end_stop.resume_target == "FromObject" and names.index("FromObject") == names.index("PushToGoal") + 1


def test_open_door_pulls_by_the_handle_from_above_then_pushes_the_inner_face_round_the_hinge():
    tree, _ = episode(task_dir("90", "KITCHEN_SCENE7_open_the_microwave"))
    door = child(tree, "OpenDoor")
    assert door.level == Layer.SUBTASK and door.static_args["direction"] == -1.0
    pos, rot = pose(child(door, "ToHandle"), "GoalPose")
    np.testing.assert_allclose(pos, [0.2375, -0.054, 0.04])
    np.testing.assert_allclose(rot[:, 2], [0, 0, -1], atol=1e-9)  # fingers down
    np.testing.assert_allclose(rot[:, 1], [-1, 0, 0], atol=1e-9)  # closing along x, across the vertical bar
    pull = child(door, "PullUntilAjar")
    assert pull.condition_expr == "angle >= 0.7" and pull.dynamic_map["about"] == "part_start"
    assert child(pull, "TurnPose").static_args["angle"] == pytest.approx(0.4) and "Step" in pull.recover
    # the push: the hand at the closed door's inner face, turned to the measured angle, fingers along -y of the part and 63 deg down
    pos, rot = pose(door, "ClosedPushPose")
    np.testing.assert_allclose(rot[:, 2], [0, -np.cos(1.1), -np.sin(1.1)], atol=1e-9)
    assert child(door, "PushPose").dynamic_map["angle"] == "ajar_angle"
    push = child(door, "PushUntilOpen")
    assert push.condition_expr == "angle >= 1.45" and child(push, "TurnPose").static_args["angle"] == pytest.approx(0.2)
    names = [c.name for c in door.children]
    assert names.index("PullUntilAjar") < names.index("FromHandle") < names.index("MoveToPushHigh") < names.index("PushUntilOpen")


def test_close_door_pushes_the_outer_face_shut_round_the_hinge_and_measures_it_against_the_body():
    tree, _ = episode(task_dir("90", "KITCHEN_SCENE6_close_the_microwave"))
    door = child(tree, "CloseDoor")
    assert door.level == Layer.SUBTASK and door.static_args["direction"] == 1.0
    assert door.static_args["body"].endswith("microwave_1/Geometry/Body/object")
    assert door.children[0].dynamic_map["subtask"] == "close" and child(door, "GetClosedPose").dynamic_map["prim_path"] == "body"
    pos, rot = pose(child(door, "ToFace"), "GoalPose")
    np.testing.assert_allclose(pos, [0.12, -0.04, 0.0])  # in front of the outer face (y -0.025), on the mid-height line
    np.testing.assert_allclose(rot[:, 2], [0, np.cos(np.radians(80)), -np.sin(np.radians(80))], atol=1e-9)  # down, 10 deg toward the push (+y)
    np.testing.assert_allclose(rot[:, 1], [1, 0, 0], atol=1e-9)  # the wide axis along the door
    push = child(door, "PushUntilShut")
    assert push.condition_expr == "angle <= 0.004" and push.dynamic_map["reference"] == "closed_pose"
    assert child(push, "TurnPose").static_args["angle"] == pytest.approx(0.2) and "Step" in push.recover
    names = [c.name for c in door.children]
    assert names.index("ToFace") < names.index("PushUntilShut") < names.index("FromFace")


def test_put_in_is_put_on_releasing_into_the_drawer_where_the_lowering_stops():
    """PutOn under the name PutIn: the drawer-floor release 1.85 cm over the region centre, a 20 cm carry, and a lowering
    stalled on the container's floor lets go there (PutOn's LowerViaHome would carry it back out)."""
    tree, _ = episode(task_dir("90", "KITCHEN_SCENE10_put_the_black_bowl_in_the_top_drawer_of_the_cabinet"))
    put_in = child(tree, "PutIn")
    assert (put_in.node_type, put_in.level) == ("PutOn", Layer.TASK)
    place_on = child(put_in, "PlaceOn")
    assert child(child(place_on, "CarryToSupport"), "OverSupportPose").static_args["l_pose"].position.to_numpy()[2] == pytest.approx(0.20)
    release = child(place_on, "Release")
    assert child(release, "PlacePose").static_args["l_pose"].position.to_numpy()[2] == pytest.approx(0.0185)
    on_floor = release.recover["LowerOntoSupport"][0].node
    assert (on_floor.name, on_floor.resume_target, on_floor.max_retries) == ("ReleaseOnContact", "OpenGripper", 1)


def test_put_on_tilted_is_put_on_keeping_the_slots_tilt():
    tree, _ = episode(task_dir("goal", "put_the_wine_bottle_on_the_rack"))
    tilted = child(tree, "PutOnTilted")
    assert (tilted.node_type, tilted.level) == ("PutOn", Layer.TASK)
    measure = child(child(tilted, "PlaceOn"), "MeasureSupport")
    for name in ("Flatten", "Symmetrise"):  # identity: the tilt is kept
        assert child(measure, name).node_type == "TransformPose"
        np.testing.assert_allclose(child(measure, name).static_args["r_pose"].position.to_numpy(), 0.0)
