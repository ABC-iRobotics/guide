"""The real episode tree against a fake world: robot routing, prompts, the misses and their recoveries.

Motion, jaw, sensing and recording nodes are replaced by fake physics in the scene frame: two PSMs
on tilted bases (poses in and out in each one's base, as GetPrimPose and the moves use them), a block
that follows the jaws holding it and sits on the peg top when lowered off the peg's axis.
"""
from types import SimpleNamespace

import numpy as np
import pytest
from peg_transfer import solve_task as st
from peg_transfer import targets as tg
from peg_transfer.scene import BLOCK_HALF_H, PEG_H, draw_plan, seated
from scipy.spatial.transform import Rotation as R

from guide_core.types.geometry import Point, Pose, Rotation
from guide_core.types.randomization import RandomizationRecord, Randomizer, SeedTree
from guide_ex.core.states import DemoStatus, ExecutionResult
from guide_ex.recipe import solve
from guide_ex.steps.end_effector.gripper_control import SetGripperState
from guide_ex.steps.manipulation.cartesian_move import MoveToCartesianPose
from guide_ex.steps.manipulation.joint_move import MoveToJointConfiguration
from guide_ex.steps.simulation.isaac.prim import GetPrimPose
from guide_ex.steps.simulation.success import IsTaskSuccessful
from guide_ex.utility import recording
from guide_ex.utility.wait import WaitForSeconds
from guide_motion.model import Model

PSM = Model.load("psm")

PERFECT = ExecutionResult(DemoStatus.PERFECT)
BASES = {  # davinci_sim's RCMs, each base tilted toward the board (measured; handover IK needs them)
    "psm1": Pose(Point([-0.13, 0.82, 0.95]), Rotation(R.from_quat([-0.1297, -0.3817, -0.2945, 0.8664]))),
    "psm2": Pose(Point([0.13, 0.82, 0.95]), Rotation(R.from_quat([-0.1297, 0.3817, 0.2945, 0.8664]))),
    "ecm": Pose(Point([0.0, 0.9, 1.0])),
}
HOME = Pose(Point([0.0, 0.0, -0.177]))  # the tip at the home joints, base frame
MARKER = Pose(Point([0.005, 0.72, 0.85]), Rotation(R.from_euler("x", 20, degrees=True)))
WORLD = {}  # the running World, for the arms' joint_state


class Arm(SimpleNamespace):
    def send_action(self, *args, **kwargs):  # a robot to ParallelExecuter's claims (the moves are faked)
        raise AssertionError("faked")

    @property
    def joint_state(self):  # the fake world's joints of this arm (robots/psm order)
        return SimpleNamespace(name=PSM.arm_joints, position=list(WORLD["w"].q[self.id]))


def make_plan(seed, giver):
    for s in range(seed, seed + 100):
        rng, _ = SeedTree.create(1).generator(s)
        plan = draw_plan(Randomizer(rng, RandomizationRecord(seed=s)))
        if plan["giver"] == giver:
            return plan


class World:
    def __init__(self, plan):
        sx = -1 if plan["giver"] == "psm1" else 1  # the giver's pegs are on its side
        self.pegs = {plan["source_peg"]: np.array([sx * 0.035, 0.83, 0.7958 + PEG_H / 2]),
                     plan["target_peg"]: np.array([-sx * 0.035, 0.82, 0.7958 + PEG_H / 2])}
        self.plan, self.target = plan, self.pegs[plan["target_peg"]]
        self.block = self.pegs[plan["source_peg"]] + [0, 0, BLOCK_HALF_H - PEG_H / 2]
        self.yaw = R.from_euler("z", plan["yaw"][plan["layout"].index(plan["name"])], degrees=True)  # turns with a holder
        self.tips = {k: BASES[k] * HOME for k in ("psm1", "psm2")}
        self.holders, self.prompts, self.calls, self.saved = {}, [], [], None  # arm: the block in its tip (Pose)
        self.flags = {}  # a Cartesian move's (perturb, precise_end, aim), by name
        self.q = {k: np.array(r["default_joint_states"][:6]) for k, r in solve.init_yaml(st)["robots"].items() if k != "ecm"}
        WORLD["w"] = self

    def world(self, prim):
        if prim == self.plan["block"]:
            return Pose(Point(self.block), Rotation(self.yaw))
        if prim in self.pegs:
            return Pose(Point(self.pegs[prim]))
        return MARKER if prim == "/PegTransfer/handover" else Pose()  # /PegTransfer: identity

    def move_tip(self, arm, tip):
        self.tips[arm] = tip
        if arm in self.holders:
            held = tip * self.holders[arm]
            self.yaw = R.from_matrix(held.orientation.to_numpy())
            centre = held.position.to_numpy()
            off_axis = np.hypot(*(centre[:2] - self.target[:2])) > 0.0025
            on_top = self.target[2] + PEG_H / 2 + BLOCK_HALF_H
            if off_axis and np.hypot(*(centre[:2] - self.target[:2])) < 0.0065 and centre[2] < on_top:
                centre[2] = on_top  # the hole missed the peg: the block rests on its top
            self.block = centre


@pytest.fixture
def world(monkeypatch):
    holder = {}

    def arm(robot):
        return robot.id

    def get_pose(self, robot, sim_namespace, scene_namespace, prim_path):
        w = holder["w"]
        w.calls.append((self.name, arm(robot)))
        tip = next((k for k in w.tips if prim_path == f"/{k.upper()}/psm/psm_tool_tip_link"), None)
        world_pose = w.tips[tip] if tip else w.world(prim_path)
        return ExecutionResult(DemoStatus.PERFECT, outputs={"pose": BASES[arm(robot)].inv() * world_pose})

    def move(self, robot, target_pose, speed=1.0, cartesian=False, perturb=False, precise_end=True, jitter=None, aim=False):
        w = holder["w"]
        w.calls.append((self.name, arm(robot)))
        w.flags[self.name] = (perturb, precise_end, aim)
        assert 0.05 <= speed <= 0.2, (self.name, speed)
        w.move_tip(arm(robot), BASES[arm(robot)] * target_pose)
        try:  # the joints there, on the branch the arm is on
            w.q[arm(robot)] = np.array(list(tg.joints_for(target_pose, dict(zip(
                [f"{j}.pos" for j in PSM.arm_joints], w.q[arm(robot)]))).values()))
        except ValueError:
            pass  # out of the fake's reach (its home tip is not the model's)
        return PERFECT

    def joints(self, robot, target_configuration, speed=1.0):
        w = holder["w"]
        w.calls.append((self.name, arm(robot)))
        if arm(robot) != "ecm":  # the tip where robots/psm's forward kinematics put it
            w.q[arm(robot)] = np.array([target_configuration[f"{j}.pos"] for j in PSM.arm_joints])
            p, rot_ = PSM.ee_pose(w.q[arm(robot)])
            w.move_tip(arm(robot), BASES[arm(robot)] * Pose.from_numpy(p, R.from_matrix(rot_)))
        return PERFECT

    def grip(self, robot, gripper_goal_pos):
        w = holder["w"]
        w.calls.append((self.name, arm(robot)))
        ((joint, q),) = gripper_goal_pos.items()
        assert joint == "psm_tool_gripper1_joint" and q in (-0.5 * st.OPEN_RAD, -0.5 * st.WIDE_RAD, 0.5 * st.SQUEEZE_RAD)  # description.json's scale
        tip = w.tips[arm(robot)]
        if q > 0 and tg.holds(tip, Pose(Point(w.block))):
            w.holders[arm(robot)] = tip.inv() * w.world(w.plan["block"])
        elif q < 0:
            w.holders.pop(arm(robot), None)
            threaded = np.hypot(*(w.block[:2] - w.target[:2])) <= 0.0025 and w.block[2] - BLOCK_HALF_H < w.target[2] + PEG_H / 2
            if threaded and not w.holders:  # let go on the peg: it slides down to the board
                w.block = w.target + [0, 0, BLOCK_HALF_H - PEG_H / 2]
        return PERFECT

    def prompt(self, robot, sim_namespace, scene_id, task="", subtask="", timeout_sec=30.0):
        def send(task, subtask):  # through the executer's join, as the real SetPrompt
            holder["w"].prompts += [(level, p) for level, p in (("task", task), ("subtask", subtask)) if p]
            return PERFECT

        return recording.prompt(task, subtask, send)

    def stop(self, robot, sim_namespace, scene_id, save_episode=True, timeout_sec=60.0):
        holder["w"].saved = save_episode
        return PERFECT

    def success(self, robot, sim_namespace, scene_id):
        w = holder["w"]
        ok = seated(Pose(Point(w.block)), Pose(Point(w.target))) and not w.holders
        return ExecutionResult(DemoStatus.PERFECT, outputs={"success": ok, "reason": "" if ok else "not seated"})

    for cls, run in {GetPrimPose: get_pose, MoveToCartesianPose: move, MoveToJointConfiguration: joints,
                     SetGripperState: grip, WaitForSeconds: lambda self, seconds, timer=None: PERFECT,
                     recording.SetPrompt: prompt, recording.StartRecording: lambda self, *a, **k: PERFECT,
                     recording.StopRecording: stop, IsTaskSuccessful: success}.items():
        monkeypatch.setattr(cls, "run", run)
    return holder


ROBOTS = {k: Arm(id=k) for k in ("psm1", "psm2", "ecm")}


def run(holder, plan, miss=None, recoveries=True):
    holder["w"] = w = World(plan)
    tree = solve.build_tree(st, solve.init_yaml(st), plan, miss)
    if not recoveries:
        solve.without_recoveries(tree)
    result = tree.execute(solve.episode_context(st, ROBOTS, "/Sim_0", 0, plan))
    return w, result


@pytest.mark.parametrize("giver", ["psm1", "psm2"])
def test_both_directions_transfer_the_block_each_node_on_its_arm(world, giver):
    plan = make_plan(0, giver)
    w, result = run(world, plan)

    assert result.status == DemoStatus.PERFECT and result.outputs["task_success"] and w.saved
    receiver = plan["receiver"]
    by = dict(w.calls)  # the last arm each node ran on
    for name in ("LocateBlock", "MoveOverBlock", "MoveToGrasp", "CloseOnBlock", "Lift", "TurnLevel",
                 "GiverLetsGo", "GiverBacksOff", "GiverHome"):
        assert by[name] == giver, name
    for name in ("ToExchange", "ReceiverOpens", "ApproachReceive", "MoveToReceive", "ReceiverCloses", "LocatePeg",
                 "TurnDownOverPeg", "DownOverPeg", "LowerOntoPeg", "Lower", "Release", "Retreat", "ReceiverHome"):
        assert by[name] == receiver, name
    assert by["HoldCamera"] == "ecm"
    # each arm's moves in the user's flow, every point a target, an approach to one or a clearance
    moves = [(n, a) for n, a in w.calls if a != "ecm" and n not in ("GetPrimPose",) and not n.startswith("Locate")
             and n not in ("GiverScene", "ReceiverScene") and "Starts" not in n]
    assert [n for n, a in moves if a == giver] == ["OpenForPick", "MoveOverBlock", "MoveToGrasp", "CloseOnBlock", "Lift",
                                                   "TurnLevel", "GiverLetsGo", "GiverBacksOff", "GiverHome"]
    assert [n for n, a in moves if a == receiver] == ["ToExchange", "ReceiverOpens", "ApproachReceive", "MoveToReceive",
                                                      "ReceiverCloses", "TurnDownOverPeg", "DownOverPeg", "LowerOntoPeg", "Lower",
                                                      "Release", "Retreat", "ReceiverHome"]
    names = [n for n, _ in w.calls]
    assert names.index("ApproachReceive") > names.index("TurnLevel") and names.index("GiverBacksOff") > names.index("ReceiverCloses")
    assert names.index("GiverLetsGo") < names.index("GiverBacksOff") < names.index("GiverHome")


def test_free_space_moves_are_perturbed_and_blend_into_the_next_pose_move(world):
    plan = make_plan(0, "psm1")
    w, _ = run(world, plan)

    free = {n for n, (_, precise, _) in w.flags.items() if not precise}
    assert free == {"ApproachReceive", "GiverBacksOff", "DownOverPeg", "Retreat"}  # the grasp hover ends precise
    assert {n for n, (perturb, _, _) in w.flags.items() if perturb} == {
        "MoveOverBlock", "ToExchange", "ApproachReceive", "DownOverPeg", "GiverHome", "ReceiverHome"}
    assert {n for n, (_, _, aim) in w.flags.items() if aim} == {"DownOverPeg"}  # the hover over the peg (+-2.6 mm); the grasp (+-0.42 mm) is not aimed
    for arm in ("psm1", "psm2"):  # a free end hands over to the arm's next Cartesian move, not a joint move or a jaw
        names = [n for n, a in w.calls if a == arm and (n in w.flags or n.startswith(("Turn", "Open", "Close", "Receiver", "Giver")))]
        assert all(names[names.index(n) + 1] in w.flags for n in free if n in names), names
    home = st.values(solve.init_yaml(st), plan, {}, {}, None)["psm"]["home_pose"]["giver"]
    p, _ = PSM.ee_pose(np.array(solve.init_yaml(st)["robots"]["psm1"]["default_joint_states"][:6]))
    assert np.allclose(home["position"], p)


def test_the_prompts_at_three_levels(world):
    plan = make_plan(0, "psm1")
    w, _ = run(world, plan)

    assert plan["task"] == "Transfer the block to the other side."  # the procedure, recorded by the scene
    assert [p for level, p in w.prompts if level == "task"] == plan["tasks"]
    subtasks = [p for level, p in w.prompts if level == "subtask"]
    s = st.SUBTASKS
    # the parallel blocks' prompts joined, each part prefixed with its arm's image side (PSM1 right, giver here)
    reach, finish = f"Right: {s['reach']} Left: {s['exchange']}", f"Right: {s['return']} Left: {s['place']}"
    assert subtasks[0] == reach == st.values(solve.init_yaml(st), plan, {}, {}, None)["prompts"]["first"]
    full = [p for p in dict.fromkeys(subtasks) if ": " not in p or p in (reach, finish)]  # a block's first part alone aside
    assert full == [reach, s["pick"], s["lift"], s["handover"], finish, s["return"]]  # no miss, no recovery's
    assert all(": " not in p or p in (reach, finish) or p in (f"Right: {s['reach']}", f"Left: {s['exchange']}",
                                                             f"Right: {s['return']}", f"Left: {s['place']}") for p in subtasks)


@pytest.mark.parametrize("stage,recovery,retry", [("grasp", "UpFromMiss", "regrasp"),
                                                  ("handover", "BackOutOfMiss", "rereceive"),
                                                  ("place", "LiftOffPegTop", "replace")])
def test_each_planned_miss_fails_once_and_its_recovery_finishes_the_transfer(world, stage, recovery, retry):
    plan = make_plan(3, "psm2")
    miss, stages = solve.planned_misses({"failures": {"counts": [1], "weights": [1.0]},
                                         "stages": {stage: solve.variant(st, "light_fail")["stages"][stage]}},
                                        st.slots(plan), np.random.default_rng(0))
    w, result = run(world, plan, miss={**miss, "seed": 5})

    assert stages == [stage] and result.outputs["task_success"] and w.saved
    names = [n for n, _ in w.calls]
    assert names.count(recovery) == 1
    for arm in ("psm1", "psm2"):  # no free end runs into another: the robot's queue handover can't chain two
        seq = [n for n, a in w.calls if a == arm and n in w.flags]
        assert not any(not w.flags[a][1] and not w.flags[b][1] for a, b in zip(seq, seq[1:])), seq
    # the subtask timeline shows the retry, then the subtask it retries again
    subtasks = [p for level, p in w.prompts if level == "subtask"]
    i = next(k for k, p in enumerate(subtasks) if st.SUBTASKS[retry] in p)  # in a parallel block: joined
    assert st.SUBTASKS[{"grasp": "pick", "handover": "handover", "place": "place"}[stage]] in subtasks[i + 1]

    w, result = run(world, plan, miss={**miss, "seed": 5}, recoveries=False)
    assert result.status == DemoStatus.FAILURE and recovery not in [n for n, _ in w.calls]


@pytest.mark.parametrize("descent,then", [("MoveToGrasp", "CloseOnBlock"), ("MoveToReceive", "ReceiverCloses"),
                                          ("LowerOntoPeg", "LocatePlaced"), ("Lower", "Release")])
def test_a_descent_stalled_on_contact_closes_where_it_stopped(world, monkeypatch, descent, then):
    move = MoveToCartesianPose.run

    def stalls_once(self, robot, target_pose, **kw):
        result = move(self, robot, target_pose, **kw)  # the fake arm gets there; the real one stalled 1-2 mm short
        if self.name == descent and not world.get("stalled"):
            world["stalled"] = True
            return ExecutionResult(DemoStatus.FAILURE)
        return result
    monkeypatch.setattr(MoveToCartesianPose, "run", stalls_once)
    w, result = run(world, make_plan(0, "psm1"))

    arm = "psm1" if descent == "MoveToGrasp" else "psm2"  # the giver's, the receiver's (parallel blocks interleave)
    names = [n for n, a in w.calls if a == arm]
    assert result.outputs["task_success"] and names[names.index(descent) + 1] == then


def test_a_regrasp_stalled_on_contact_closes_where_it_stopped(world, monkeypatch):
    move = MoveToCartesianPose.run

    def stalls(self, robot, target_pose, **kw):
        result = move(self, robot, target_pose, **kw)
        return ExecutionResult(DemoStatus.FAILURE) if self.name == "DownToGrasp" else result
    monkeypatch.setattr(MoveToCartesianPose, "run", stalls)
    plan = make_plan(3, "psm2")
    miss, _ = solve.planned_misses({"failures": {"counts": [1], "weights": [1.0]},
                                    "stages": {"grasp": solve.variant(st, "light_fail")["stages"]["grasp"]}},
                                   st.slots(plan), np.random.default_rng(0))
    w, result = run(world, plan, miss={**miss, "seed": 5})

    names = [n for n, a in w.calls if a == "psm2"]
    assert result.outputs["task_success"] and names[names.index("DownToGrasp") + 1] == "CloseOnBlock"


def test_light_fail_plans_exactly_one_miss_and_retry_mixed_one_or_two():
    light, mixed = solve.variant(st, "light_fail"), solve.variant(st, "retry_mixed")
    assert solve.variant(st, "flawless") == {"miss": {}} and solve.planned_misses(solve.variant(st, "flawless"), [{"*": "red"}], None) == ({}, [])
    counts = set()
    for seed in range(60):
        rng = np.random.default_rng(seed)
        miss, stages = solve.planned_misses(light, [{"*": "red"}], rng)
        assert len(stages) == 1 and stages[0] in ("grasp", "handover", "place")
        assert miss == {t: {"at": {"red": s}} for t, s in light["stages"][stages[0]].items()}
        miss, stages = solve.planned_misses(mixed, [{"*": "red"}], rng)
        assert len(stages) == len(set(stages)) == len(miss) and set(miss) <= {"grasp", "receive", "place"}
        counts.add(len(stages))
    assert counts == {1, 2}


def test_mixed_plans_none_one_or_two_misses_sixty_thirty_ten():
    v = solve.variant(st, "mixed")
    rng = np.random.default_rng(0)
    counts = [len(solve.planned_misses(v, [{"*": "red"}], rng)[1]) for _ in range(1000)]
    assert [counts.count(n) for n in (0, 1, 2)] == pytest.approx([600, 300, 100], abs=50)


def test_the_psm_start_is_home_jittered_and_the_return_goes_back_to_it():
    from guide_core.scene.robot_profile import resolve

    init = solve.init_yaml(st)
    entry = resolve(init["robots"]["psm1"])
    home = np.asarray(entry["default_joint_states"])
    n = len(st.PSM_START_JITTER)
    for seed in range(20):
        q = np.asarray(st.psm_start(entry, np.random.default_rng(seed))["default_joint_states"])
        assert np.all(np.abs(q[:n] - home[:n]) <= st.PSM_START_JITTER) and np.array_equal(q[n:], home[n:])  # jaws stay
    assert st.psm_start(entry, None) is entry
    v = st.values(init, make_plan(0, "psm1"), {}, {}, np.random.default_rng(3))
    start = [v["psm"]["home"]["giver"][f"{j}.pos"] for j in entry["joint_names"][:n]]
    assert not np.allclose(start, home[:n])
    assert v["psm"]["home_pose"]["giver"] == solve.home_pose({**entry, "default_joint_states": start})


def test_without_recoveries_strips_every_fallback_but_the_contact_closes_and_home_by_joints():
    tree = solve.without_recoveries(solve.build_tree(st, solve.init_yaml(st), make_plan(0, "psm1")))
    stack, kept = [tree], set()
    while stack:
        node = stack.pop()
        kept |= {r.node.name for items in getattr(node, "recover", {}).values() for r in items}
        stack += [c for c in [*getattr(node, "children", []), *getattr(node, "branches", []), getattr(node, "true_branch", None),
                              getattr(node, "false_branch", None)] if c is not None]
    assert kept == {"MoveToGraspContact", "MoveToReceiveContact", "LowerContact", "SeatContact", "ReceiverHomeByJoints",
                    "TurnLevelContact", "TurnDownContact", "ApproachReceiveByJoints", "GiverBacksOffContact"}


def test_the_ecm_hold_is_a_jittered_joint_target():
    from guide_core.scene.robot_profile import resolve

    entry = resolve(solve.init_yaml(st)["robots"]["ecm"])
    for seed in range(20):
        hold = st.ecm_hold(entry, np.random.default_rng(seed))
        q = np.array(list(hold.values()))
        assert list(hold) == [f"{j}.pos" for j in entry["joint_names"]]
        assert np.all(np.abs(q - entry["default_joint_states"]) <= st.ECM_JITTER)
        assert q[2] >= 0.0  # insertion stays off its lower limit
    assert st.ecm_hold(entry, None) == dict(zip(hold, map(float, entry["default_joint_states"])))


@pytest.mark.parametrize("recipe", ["flawless", "light_fail", "retry_mixed", "mixed"])
def test_solve_task_randomizes_draws_the_variant_and_saves(world, recipe):
    import json

    plan = make_plan(7, "psm1")
    world["w"] = World(plan)
    logger = SimpleNamespace(info=lambda m: None, error=lambda m: None)
    robots = {k: Arm(id=k, randomize="randomize", node=SimpleNamespace(get_logger=lambda: logger),
                                 callService=lambda client, request, **kw: SimpleNamespace(success=True, message=json.dumps(plan)),
                                 motion_episode=lambda *key, clean=False: None, sleep=lambda s: None)
              for k in ("psm1", "psm2", "ecm")}

    saved, info = solve.solve_episode(st, 0, robots, "/Sim_0", solve.init_yaml(st), draw=3, scene_seed=11, recipe=recipe)

    assert saved and info["recipe"] == recipe and info["giver"] == "psm1" and info["failed"] == []
    assert {"flawless": 0, "light_fail": 1}.get(recipe, len(info["misses"])) == len(info["misses"]) <= 2
