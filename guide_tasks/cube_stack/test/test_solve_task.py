"""The real episode tree against a fake world: wiring, prompts and every recovery route.

Each motion, gripper, sensing and recording node is replaced by a few lines of fake
physics (cubes follow a closed gripper, fall onto whatever is below when let go), so
the tree runs exactly as built for Isaac, minus Isaac.
"""

from types import SimpleNamespace

import numpy as np
import pytest
from cube_stack import solve_task as st
from cube_stack.scene import plan

from guide_core.types.geometry import Point, Pose
from guide_ex.core.states import DemoStatus, ExecutionResult, Layer
from guide_ex.recipe import solve
from guide_ex.steps.end_effector.gripper_control import SetGripperState
from guide_ex.steps.manipulation.cartesian_move import MoveToCartesianPose
from guide_ex.steps.manipulation.joint_move import MoveToJointConfiguration
from guide_ex.steps.simulation.isaac.prim import GetPrimPose, IsPrimClashing
from guide_ex.steps.simulation.success import IsTaskSuccessful
from guide_ex.utility import recording
from guide_ex.utility.pose import is_at_offset
from guide_ex.utility.wait import WaitForSeconds

COLOURS = ["blue", "red", "green", "yellow"]  # this episode's order, bottom first
GRASP = CLOSED = 0.01  # config/recipes: the TCP over a cube's centre at the grasp, the closed finger target
ORDER = [f"/blocks/{c}_block" for c in COLOURS]
PERFECT = ExecutionResult(DemoStatus.PERFECT)


class World:
    def __init__(self):
        spots = [(0.0, -0.2), (0.15, 0.2), (-0.1, 0.1), (0.2, -0.05)]
        self.cubes = {p: np.array([x, y, 0.025]) for p, (x, y) in zip(ORDER, spots)}
        self.tcp, self.held = np.array([0.0, 0.0, 0.5]), None
        self.misses = self.slips = self.slides = 0
        self.failing_moves = []
        self.prompts, self.moves, self.saved = [], [], None
        self.flags = []  # (move, perturb, precise_end, aim) per arm move, home joints included; ("wait",) per wait
        self.yaws = []  # (move, heading of the hand's x in degrees)
        self.scattered = 0  # cubes let go of from height
        self.grips = []  # (width, arm moves before it) per gripper command

    def landing(self, cube, x, y):
        below = [
            c[2] for p, c in self.cubes.items() if p != cube and np.hypot(*(c[:2] - (x, y))) < 0.03
        ]
        return max(below, default=-0.025) + 0.05

    def settle(self, cube):
        """Let go of `cube`: it lands on the highest cube under it, or the table. Slid
        off, or dropped from more than 2 cm, it ends up 8 cm aside."""
        x, y, z = self.cubes[cube]
        if z - self.landing(cube, x, y) > 0.02:
            self.scattered += 1
        if self.slides or z - self.landing(cube, x, y) > 0.02:
            self.slides = max(0, self.slides - 1)
            x += 0.08
        self.cubes[cube] = np.array([x, y, self.landing(cube, x, y)])

    def tower(self):
        poses = [Pose(position=Point(self.cubes[p])) for p in ORDER]
        return all(is_at_offset(u, lo, (0, 0, 0.05), (0.02, 0.02, 0.01)) for lo, u in zip(poses, poses[1:]))


@pytest.fixture
def world(monkeypatch):
    w = World()

    def get_pose(self, robot, sim_namespace, scene_namespace, prim_path):
        position = w.cubes[prim_path] if prim_path in w.cubes else np.zeros(3)  # the scene frame: the origin
        return ExecutionResult(DemoStatus.PERFECT, outputs={"pose": Pose(position=Point(position))})

    def move(self, robot, target_pose, speed=1.0, cartesian=False, perturb=False, precise_end=True, aim=False):
        w.moves.append(self.name)
        w.flags.append((self.name, perturb, precise_end, aim))
        x = target_pose.orientation.to_scipy().as_matrix()[:2, 0]
        w.yaws.append((self.name, round(float(np.degrees(np.arctan2(x[1], x[0]))) % 360, 3)))
        if self.name in w.failing_moves:
            w.failing_moves.remove(self.name)
            return ExecutionResult(DemoStatus.FAILURE, error_message="no path")
        w.tcp = target_pose.position.to_numpy()
        if w.held:
            w.cubes[w.held] = w.tcp - (0, 0, GRASP)
            if w.slips and self.name == "MoveOverSupport":
                w.slips -= 1
                w.cubes[w.held] = w.cubes[w.held] + (0.1, 0.0, 0.0)
                w.settle(w.held)
                w.held = None
        return PERFECT

    def home(self, robot, target_configuration, speed=1.0):
        w.moves.append(self.name)
        w.flags.append((self.name, False, True, False))
        w.tcp = np.array([0.0, 0.0, 0.5])
        if w.held:
            w.cubes[w.held] = w.tcp - (0, 0, GRASP)
        return PERFECT

    def grip(self, robot, width):
        w.grips.append((width, len(w.moves)))
        if width == CLOSED:
            under = [p for p, c in w.cubes.items() if np.allclose(c + (0, 0, GRASP), w.tcp)]
            if under and not w.misses:
                w.held = under[0]
            w.misses = max(0, w.misses - 1)
        elif w.held:
            w.settle(w.held)
            w.held = None
        return PERFECT

    def clashing(self, robot, sim_namespace, scene_namespace, prim1_path, prim2_path):
        return ExecutionResult(DemoStatus.PERFECT, outputs={"has_collided": w.held == prim2_path})

    def prompt(self, robot, sim_namespace, scene_id, task="", subtask="", timeout_sec=30.0):
        w.prompts += [(level, p) for level, p in (("task", task), ("subtask", subtask)) if p]
        return PERFECT

    def stop(self, robot, sim_namespace, scene_id, save_episode=True, timeout_sec=60.0):
        w.saved = save_episode
        return PERFECT

    patches = {
        GetPrimPose: get_pose,
        MoveToCartesianPose: move,
        MoveToJointConfiguration: home,
        SetGripperState: grip,
        IsPrimClashing: clashing,
        WaitForSeconds: lambda self, seconds, timer=None: w.flags.append(("wait",)) or PERFECT,
        recording.SetPrompt: prompt,
        recording.StartRecording: lambda self, *a, **k: PERFECT,
        recording.StopRecording: stop,
        IsTaskSuccessful: lambda self, *a, **k: ExecutionResult(
            DemoStatus.PERFECT, outputs={"success": w.tower(), "reason": ""}
        ),
    }
    for cls, run in patches.items():
        monkeypatch.setattr(cls, "run", run)
    return w


ROBOT = SimpleNamespace(config=SimpleNamespace(arm_joint_names=[f"fr3_joint{i}" for i in range(1, 8)], gripper_joint_names=["fr3_finger_joint1"]))


INIT = solve.init_yaml(st)


def tree(drawn, miss=None, v=None, rng=None):
    return solve.build_tree(st, INIT, drawn, miss, v, rng)


def context(drawn):
    return solve.episode_context(st, {"franka": ROBOT}, "/Sim_0", 0, drawn)


def run(world):
    drawn = plan(COLOURS)
    return tree(drawn).execute(context(drawn))


def test_builds_the_tower_announcing_each_layer(world):
    result = run(world)

    assert result.status == DemoStatus.PERFECT
    assert world.tower() and world.saved is True
    drawn = plan(COLOURS)
    tasks, sub = drawn["tasks"], drawn["subtasks"]
    # PutOn sets its task and first subtask in one call; Pick then announces itself (a
    # no-op here, but it is what puts the pick back after a set-down recovery).
    placements = [
        prompt
        for k in range(len(tasks))
        for prompt in (("task", tasks[k]), ("subtask", sub["pick"][k]),
                       ("subtask", sub["pick"][k]), ("subtask", sub["place"][k]))
    ]
    assert world.prompts == [
        ("task", tasks[0]), ("subtask", sub["pick"][0]),  # before the first frame
        *placements,
        ("task", "Return home."), ("subtask", "Return home."),  # the closing task, never the procedure
    ]


def test_the_layers_are_guide_exs():
    """The procedure stacks, each placement is a task, the pick and the place its subtasks."""
    root = tree(plan(COLOURS))
    found = {}

    def walk(node):
        found[getattr(node, "name", None)] = getattr(node, "level", None)
        for child in [*getattr(node, "children", []), getattr(node, "true_branch", None),
                      getattr(node, "false_branch", None), *(r.node for items in getattr(node, "recover", {}).values() for r in items)]:
            if child is not None:
                walk(child)

    walk(root)
    L = Layer
    assert {k: found[k] for k in ("StackingDemonstration", "BuildTower", "NextCube", "PutOn", "Pick",
                                  "PlaceOn", "Regrasp", "RepickDropped", "Finish", "GoHome", "LocateCube",
                                  "CarryToSupport", "Release")} == {
        "StackingDemonstration": L.PROCEDURE, "BuildTower": L.PROCEDURE, "NextCube": L.TASK,
        "PutOn": L.TASK, "Pick": L.SUBTASK, "PlaceOn": L.SUBTASK, "Regrasp": L.SUBTASK,
        "RepickDropped": L.SUBTASK, "Finish": L.TASK, "GoHome": L.SUBTASK, "LocateCube": L.SEQUENCE,
        "CarryToSupport": L.SEQUENCE, "Release": L.SEQUENCE,
    }


def test_route_1_a_missed_grasp_is_regrasped(world):
    world.misses = 1

    assert run(world).status == DemoStatus.PERFECT
    assert world.tower() and world.moves.count("MoveToGrasp") == 4
    # the regrasp turns the hand 90 deg; the carry keeps that turn (place.free_yaw): no wrist turn in the air
    assert len({y for n, y in world.yaws if n == "MoveToGrasp"}) == 2
    for i, (n, y) in enumerate(world.yaws):
        if n == "MoveOverSupport":
            assert y == next(g for m, g in reversed(world.yaws[:i]) if m == "MoveToGrasp")


def test_route_2_a_failed_move_detours_through_home(world):
    world.failing_moves = ["LowerOntoSupport", "MoveOverCube"]

    assert run(world).status == DemoStatus.PERFECT
    assert world.tower()
    # Pick's and Release's fallbacks are all RetryViaHome (its MoveHome is ToHome).
    assert "ToHome" in world.moves


def test_route_3_a_cube_dropped_on_the_way_is_picked_up_again(world):
    world.slips = 1

    assert run(world).status == DemoStatus.PERFECT
    assert world.tower() and world.moves.count("MoveToGrasp") == 4


def test_route_3_with_no_way_to_the_tower_the_cube_is_set_down_not_dropped(world):
    world.failing_moves = ["MoveOverSupport"] * 3  # the move and both its detours

    assert run(world).status == DemoStatus.PERFECT
    assert world.tower() and "SetDown" in world.moves
    assert world.scattered == 0


def test_route_4_a_placement_that_slides_off_is_redone(world):
    world.slides = 2

    assert run(world).status == DemoStatus.PERFECT
    assert world.tower() and world.moves.count("LowerOntoSupport") == 5


def test_route_5_beyond_recovery_the_episode_fails(world):
    world.misses = 99

    assert run(world).status == DemoStatus.FAILURE
    assert world.saved is None  # never stopped by the tree: generation discards it


@pytest.mark.parametrize("trouble", [{"misses": 1}, {"slips": 1}, {"failing_moves": ["MoveOverCube"]}])
def test_with_recoveries_off_a_failure_ends_the_episode_unsaved(world, trouble):
    for k, v in trouble.items():
        setattr(world, k, v)
    drawn = plan(COLOURS)
    root = solve.without_recoveries(tree(drawn))

    assert root.execute(context(drawn)).status == DemoStatus.FAILURE
    assert world.saved is None


@pytest.mark.parametrize("trouble", [{}, {"misses": 1}, {"slips": 1}, {"slides": 2}])
def test_the_oracle_names_the_task_and_subtask_the_demonstration_announces(world, monkeypatch, trouble):
    """Asked from the scene alone, the oracle agrees with the tree at both levels: at every
    announcement (re-announcements after a regrasp or a cube that slid off included) and
    all the while a cube is carried. The set-down recovery is a decision the scene does
    not show; the oracle is not asked to see it."""
    from cube_stack.oracle import SceneOracle

    for name, value in trouble.items():
        setattr(world, name, value)
    drawn = plan(COLOURS)
    oracle = SceneOracle(ROBOT, "/Sim_0", 0, drawn)
    announced, carried = [], []
    announce, move = recording.SetPrompt.run, MoveToCartesianPose.run

    def announce_and_ask(self, robot, sim_namespace, scene_id, task="", subtask="", timeout_sec=30.0):
        for level, prompt in (("task", task), ("subtask", subtask)):
            if prompt and prompt not in drawn["subtasks"]["set_down"]:
                announced.append((prompt, oracle()[level]))
        return announce(self, robot, sim_namespace, scene_id, task, subtask, timeout_sec)

    def move_and_ask(self, robot, target_pose, speed=1.0, cartesian=False, **noise):
        result = move(self, robot, target_pose, speed, cartesian)
        subtask = next((p for level, p in reversed(world.prompts) if level == "subtask"), None)
        # The lift ends Pick: Place is announced right after it, with no motion between.
        if world.held and self.name != "LiftCube" and subtask not in drawn["subtasks"]["set_down"]:
            carried.append((subtask, oracle()["subtask"]))
        return result

    grip = SetGripperState.run

    def grip_and_ask(self, robot, width):
        result = grip(self, robot, width=width)
        if world.held:  # just closed on it, still on the table: that is the pick
            carried.append((world.prompts[-1][1], oracle()["subtask"]))
        return result

    monkeypatch.setattr(recording.SetPrompt, "run", announce_and_ask)
    monkeypatch.setattr(MoveToCartesianPose, "run", move_and_ask)
    monkeypatch.setattr(SetGripperState, "run", grip_and_ask)

    assert run(world).status == DemoStatus.PERFECT
    assert announced and all(said == asked for said, asked in announced)
    assert carried and all(said == asked for said, asked in carried)
    said = {s for s, _ in carried}
    assert said >= set(drawn["subtasks"]["place"]) and said & set(drawn["subtasks"]["pick"])
    assert oracle() == {"task": "Return home.", "subtask": "Return home."} and oracle.done


def test_the_oracle_counts_a_cube_the_open_fingers_still_touch_as_placed(world):
    from cube_stack.oracle import SceneOracle

    drawn = plan(COLOURS)
    world.cubes[ORDER[1]] = world.cubes[ORDER[0]] + (0.0, 0.0, 0.05)  # red on blue
    world.held = ORDER[1]  # the fingers clash with it
    fingers = SimpleNamespace(name=["fr3_finger_joint1"], position=[0.04])
    robot = SimpleNamespace(config=ROBOT.config, joint_state=fingers)
    assert SceneOracle(robot, "/Sim_0", 0, drawn)() == {"task": drawn["tasks"][1], "subtask": drawn["subtasks"]["pick"][1]}
    fingers.position = [0.025]  # closed on it: still being placed
    assert SceneOracle(robot, "/Sim_0", 0, drawn)() == {"task": drawn["tasks"][0], "subtask": drawn["subtasks"]["place"][0]}


def test_the_tree_works_in_the_robot_base_frame():
    """OSCBF takes poses in the robot's base frame only (S2b Ruling 4): LocateScene measures the
    base itself, so the scene conversion is the identity, and rest is 0.3 m in front of the base."""
    ctx = context(plan(COLOURS))

    assert ctx["scene_path"] == "/fr3/fr3_link0"
    assert np.allclose(ctx["rest_pose"].position.to_numpy(), [0.3, 0.0, 0.5])


@pytest.mark.parametrize("name", ["flawless", "light_fail", "hard_fail"])
def test_each_stacking_recipe_still_builds_the_tower(world, name):
    """Every miss of the recipe on (p = 1), the recoveries kept when it plans misses (solve_episode's rule):
    a first grasp closes on air and is regrasped, a first release is picked again, and the tower stands."""
    drawn = plan(COLOURS)
    v = {**solve.variant(st, name), "grasp": {"tilt_deg": 3.0}}
    m = {k: {**x, "p": 1.0} for k, x in v["miss"].items()}
    root = tree(drawn, {**m, "seed": 3}, v, np.random.default_rng(0))
    if not m:
        solve.without_recoveries(root)

    assert root.execute(context(drawn)).status == DemoStatus.PERFECT
    assert world.tower() and world.saved is True
    if "place" in m:  # misplaced cubes are picked again
        assert world.moves.count("MoveToGrasp") > len(ORDER) - 1


def test_planned_misses_draw_distinct_cells_keyed_on_the_right_cube():
    v = solve.variant(st, "retry")
    for seed in range(50):
        miss, cells = solve.planned_misses(v, st.slots({"order": ORDER}), np.random.default_rng(seed))
        assert 1 <= len(cells) <= 3 and len(set(cells)) == len(cells)
        for cell in cells:
            stage, i = cell.split("@")
            for target, spec in v["stages"][stage].items():
                key = ORDER[int(i)] if target in ("pre_grasp", "grasp") else ORDER[int(i) - 1]
                assert miss[target]["at"][key] == spec
        assert sum(len(t["at"]) for t in miss.values()) == sum(len(v["stages"][c.split("@")[0]]) for c in cells)


def test_retry_mixed_draws_noise_only_episodes_and_no_aim_misses():
    v = solve.variant(st, "retry_mixed")
    counts = [len(solve.planned_misses(v, st.slots({"order": ORDER}), np.random.default_rng(s))[1]) for s in range(400)]
    assert min(counts) == 0 and max(counts) == 3 and 0.3 < counts.count(0) / 400 < 0.5
    assert not {"pick_aim", "place_aim"} & set(v["stages"])


@pytest.mark.parametrize("seed", range(6))
def test_a_retry_episode_recovers_from_its_failures_and_builds_the_tower(world, seed):
    drawn = plan(COLOURS)
    v = solve.variant(st, "retry")
    v["failures"] = {"counts": [3], "weights": [1.0]}
    miss, cells = solve.planned_misses(v, st.slots(drawn), np.random.default_rng(seed))

    assert tree(drawn, {**miss, "seed": seed}, v).execute(context(drawn)).status == DemoStatus.PERFECT, cells
    assert world.tower() and world.saved is True


def test_the_unclutch_offset_and_grasp_tilt_are_drawn_values_none_without_rng():
    v = {"grasp": {"tilt_deg": 5.0}}
    drawn = st.values(INIT, plan(COLOURS), {}, v, np.random.default_rng(1))
    still = st.values(INIT, plan(COLOURS), {}, v, None)

    assert still["unclutch"] == {"offset": [0.0, 0.0, -0.1], "yaw": 0.0} and still["grasp"]["tilt"] == 0.0
    assert np.all(np.abs(np.subtract(drawn["unclutch"]["offset"], [0, 0, -0.1])) <= st.UNCLUTCH[:3])
    assert 0 < abs(drawn["grasp"]["tilt"]) <= np.radians(5.0) and drawn["unclutch"]["yaw"] != 0.0


FREE = {"MoveOverCube", "LiftCube", "MoveToPrePlace", "BackOverCube"}  # every free end of the tree


@pytest.mark.parametrize("trouble", [{}, {"misses": 1}, {"slips": 1}, {"slides": 2},
                                     {"failing_moves": ["MoveOverSupport"] * 3},
                                     {"failing_moves": ["MoveToPrePlace", "LowerOntoSupport", "MoveToHome"]}])
def test_the_motion_rules_hold_on_every_route(world, trouble):
    """Free space blends (precise_end false), contact ends and the grasp and place hovers end precise, only
    the descent to the pre-place is aimed, and no free end follows another unless a wait lies between (the
    free tail has run out by then: the regrasp opens the hand first)."""
    for k, x in trouble.items():
        setattr(world, k, x)

    assert run(world).status == DemoStatus.PERFECT
    moves = [f for f in world.flags if f[0] != "wait"]
    assert {n for n, _, precise, _ in moves if not precise} <= FREE
    assert {n for n, _, precise, _ in moves if precise} & FREE == set()
    assert {n for n, *_, aim in moves if aim} == {"MoveToPrePlace"}
    assert all(perturb for n, perturb, *_ in moves if n in FREE | {"MoveToPreGrasp", "MoveOverSupport", "MoveToHome"})
    ends = [f[2] if f[0] != "wait" else "wait" for f in world.flags]
    assert not any(a is False and b is False for a, b in zip(ends, ends[1:])), world.flags


class Arm(SimpleNamespace):
    """The expert's robot for solve.takeover: its own service calls and waits, logged."""

    def callService(self, client, request, timeout_sec=None):
        self.calls.append((client, request))
        return SimpleNamespace(success=True, message="")

    def sleep(self, seconds):
        self.calls.append(("sleep", seconds))

    def hold_off(self):
        self.calls.append(("hold_off",))


def test_a_takeover_finishes_the_tower_from_where_the_policy_left_it(world):
    """DAgger, hand_back off: one layer stands and the hand is open over the table; the expert builds the rest with no
    unclutch or first prompt before the frame, after the policy's prompt and a still second, then lets go."""
    drawn = plan(COLOURS)
    world.cubes[ORDER[1]] = world.cubes[ORDER[0]] + (0.0, 0.0, 0.05)  # red on blue
    world.tcp = np.array([0.3, 0.1, 0.2])
    arm = Arm(config=ROBOT.config, calls=[], set_prompt="set_prompt", stop_recording="stop_recording")

    saved, info = solve.takeover(st, {"franka": arm}, "/Sim_0", 0, drawn, "/tmp/d", ("policy task", "policy sub"),
                                 hand_back=False)

    assert saved and world.tower() and world.saved is True and info["recipe"] == "flawless"
    assert "MoveHome" not in world.moves and "MoveToUnclutch" not in world.moves
    assert world.prompts[:2] == [("task", drawn["tasks"][1]), ("subtask", drawn["subtasks"]["pick"][1])]
    (c0, r0), c1 = arm.calls[0], arm.calls[1]
    assert c0 == "set_prompt" and (r0.task, r0.subtask) == ("policy task", "policy sub") and c1 == ("sleep", 1.0)
    assert arm.calls[-1] == ("hold_off",)


def hand_back(world, monkeypatch, drawn, subtask, hand=None, record=True):
    """solve.takeover with red on blue standing, the policy told the green cube's `subtask`; `hand`: the
    TCP the policy left (its pose given to the expert, gripper down); `record` False: inside the rollout's
    own episode."""
    monkeypatch.setattr(recording, "_call_recording_service",
                        lambda robot, name, srv, ns, request, *a: robot.calls.append((name, request)) or PERFECT)
    world.cubes[ORDER[1]] = world.cubes[ORDER[0]] + (0.0, 0.0, 0.05)
    world.tcp = np.array([0.3, 0.1, 0.2]) if hand is None else hand
    pose = {"position": [float(v) for v in world.tcp], "orientation": {"euler": ["x", np.pi]}}
    arm = Arm(config=ROBOT.config, calls=[], set_prompt="set_prompt", stop_recording="stop_recording")
    prompt = (drawn["tasks"][1], drawn["subtasks"][subtask][1])
    saved, info = solve.takeover(st, {"franka": arm}, "/Sim_0", 0, drawn, "/tmp/d", prompt, hand_pose=pose,
                                 record=record)
    stops = [r.save_episode for c, r in arm.calls[:-1] if c == "stop_recording"]
    if record:
        assert saved and stops[0] is True and world.saved is None, stops  # saved at the hand-back, not the tree's end
    else:  # the rollout's episode goes on: nothing started, saved or discarded
        assert saved and not stops and not [c for c, *_ in arm.calls if c == "start_recording"], arm.calls
    assert arm.calls[-1] == ("hold_off",)
    sent = [r.event for c, r in arm.calls[:-1] if c == "set_prompt" and getattr(r, "event", "")]
    assert sent[0] == "dagger:takeover" and sent[-1] == f"dagger:hand_back:{info['handed_back']}", sent
    return info


def test_a_hand_back_takeover_solves_the_policys_pick_and_hands_back(world, monkeypatch):
    drawn = plan(COLOURS)
    info = hand_back(world, monkeypatch, drawn, "pick")
    assert info["handed_back"] == "Pick" and world.held == ORDER[2]
    assert ("subtask", drawn["subtasks"]["place"][1]) not in world.prompts


def test_a_takeover_inside_the_rollouts_episode_hands_back_without_touching_the_recording(world, monkeypatch):
    drawn = plan(COLOURS)
    info = hand_back(world, monkeypatch, drawn, "pick", record=False)
    assert info["handed_back"] == "Pick" and info["episode_index"] is None and world.held == ORDER[2]


def test_a_takeover_into_pick_with_the_hand_closed_opens_it_before_moving(world, monkeypatch):
    drawn = plan(COLOURS)
    world.grips.append((CLOSED, 0))  # the policy left the hand closed on air
    hand_back(world, monkeypatch, drawn, "pick")
    first = world.moves.index("MoveOverCube")
    assert [w for w, before in world.grips[1:] if before <= first] == [0.04], world.grips


def test_a_hand_back_takeover_places_the_held_cube_from_the_hand_without_picking(world, monkeypatch):
    drawn = plan(COLOURS)
    hand = world.cubes[ORDER[2]] + (0.1, 0.0, 0.15 + GRASP)  # green carried 15 cm up, 10 cm aside
    world.cubes[ORDER[2]], world.held = hand - (0, 0, GRASP), ORDER[2]
    info = hand_back(world, monkeypatch, drawn, "place", hand)
    assert info["handed_back"] == "PlaceOn" and world.held is None
    assert not {"MoveOverCube", "MoveToGrasp", "LiftCube"} & set(world.moves), world.moves
    assert np.allclose(world.cubes[ORDER[2]], world.cubes[ORDER[1]] + (0.0, 0.0, 0.05))
    assert ("subtask", drawn["subtasks"]["pick"][1]) not in world.prompts
    assert world.prompts[0] == ("task", drawn["tasks"][1])


def test_a_hand_back_takeover_told_to_place_a_dropped_cube_repicks_it_through_the_recovery(world, monkeypatch):
    drawn = plan(COLOURS)
    info = hand_back(world, monkeypatch, drawn, "place")
    assert info["handed_back"] == "PlaceOn" and world.held is None
    assert world.moves.index("SetDown") < world.moves.index("MoveToGrasp"), world.moves
    assert np.allclose(world.cubes[ORDER[2]], world.cubes[ORDER[1]] + (0.0, 0.0, 0.05))
