import itertools
import json

import numpy as np
from scipy.spatial.transform import Rotation as R

from guide_core.scene.scene_orchestrator import SceneOrchestrator
from guide_core.types.geometry import Point, Pose, Rotation
from guide_core.types.randomization import Categorical, UniformVec

# The lab board (assets/peg_transfer_openh.usd, tools/openh_scene.py): 12 pegs (d 3.6 mm, 26.5 mm over the
# board), 3 red and 3 blue triangular ring blocks (15 mm tall).
PEG_H = 0.0265
BLOCK_HALF_H = 0.0075  # a block resting on the board has its origin this far above the board top
BLOCKS = "/PegTransfer/Blocks"
BOARD = "/PegTransfer/Board"
NAMES = ("red_0", "red_1", "red_2", "blue_0", "blue_1", "blue_2")
# Pegs 0-5 are the hexagon, at scene x < 0: PSM1's side (its base at x -0.13), image RIGHT in both cameras;
# pegs 6-11 the 2 x 3 grid, PSM2's, image left (test_scene pins this against the USD). Their names in the
# prompts (colours repeat), as the image shows them: inner is toward the board's centre.
SIDE_PEGS = {"psm1": tuple(range(6)), "psm2": tuple(range(6, 12))}
IMAGE_SIDE = {"psm1": "right", "psm2": "left"}
PEG_NAMES = ("bottom", "lower inner", "lower outer", "upper inner", "upper outer", "top",
             "bottom outer", "middle outer", "top outer", "bottom inner", "middle inner", "top inner")
# Every peg to every peg on the other side and back: (i, j) then (j, i). Episode e of a run (scene seed
# seed_base + e * PAIR_STRIDE + attempt, guide_ex.recipe.solve's SEED_BLOCK) moves PAIRS[seed // PAIR_STRIDE % 72].
PAIRS = tuple(p for i in SIDE_PEGS["psm1"] for j in SIDE_PEGS["psm2"] for p in ((i, j), (j, i)))
PAIR_STRIDE = 1000
# Seated: the block's centre within this of the peg's axis, and at most this above the board top
# (a block caught on the peg top sits a peg height higher). The hole (inradius 3.4 mm, corners 4.5) lets
# the 1.8 mm peg sit up to 1.6-2.7 mm off the block's centre; a block down beside the peg sits >= 7.4 mm
# off (outer face 5.59 mm + the peg's radius).
SEATED_XY = 0.0035
SEATED_Z = BLOCK_HALF_H + 0.003
BLOCK_YAW = 120.0  # deg; the triangular ring repeats every 120
WALLS = np.radians([60.0, 180.0, 300.0])  # the block's wall normals in its own frame (corners at 0, +-120)
# The moved block rests leaning on its peg (as a real one does), LEAN off the peg's axis along the normal of
# the wall the giver will grasp: the inner jaw (its collider 1.8 mm thick) then fits between peg and wall
# (1.6 + LEAN mm; under 1.8 mm the open jaw's back reaches the peg: test_targets). That wall faces the
# giver's bend-free closing axis (targets.bend_free_x: horizontal, across the line from its RCM) within
# LEAN_TURN, so targets.grasp_pose picks it (it takes walls within 30 deg). The other blocks sit centred.
LEAN = 0.002
LEAN_TURN = 12.0  # deg
# The D435i mount's error about its calibrated pose (tools/openh_scene.py; d435i_mount, ecm_tool_link axes: z is
# the view axis): +- m along x, y, z, then +- deg about x, y (where it looks), z (roll). Drawn per episode and held.
MOUNT = "/ECM/ecm/ecm_tool_link/d435i_mount"
# A quarter of the first box (6 mm, 4 deg, 5 deg): in the square image (taller than the 4:3 stream) a mount
# error from 0.3 of it lets the endoscope in, and the board must stay in view (test_scene).
MOUNT_JITTER = np.array([0.0015, 0.0015, 0.0015, 1.0, 1.0, 1.25])

PROCEDURE = "Transfer the block to the other side."


def peg(i: int) -> str:
    return f"{BOARD}/peg_{i:02d}"


def draw_plan(randomizer, seed=None) -> dict:
    """The episode's draws, all recorded: the (source, target) peg pair (from the scene seed when given, else
    drawn), which block sits on each of the giver's six pegs (all six start there; the moved block is the
    source peg's), each block's yaw on its peg and the camera mount's error."""
    pair = (seed // PAIR_STRIDE) % len(PAIRS) if seed is not None else randomizer.draw("pair", Categorical(tuple(range(len(PAIRS)))))
    src, dst = PAIRS[pair]
    giver, receiver = ("psm1", "psm2") if src in SIDE_PEGS["psm1"] else ("psm2", "psm1")
    layout = list(randomizer.draw("layout", Categorical(tuple(itertools.permutations(NAMES)))))
    name = layout[SIDE_PEGS[giver].index(src)]
    colour = name.split("_")[0]
    yaw = randomizer.draw("block_yaw", UniformVec(np.zeros(6), np.full(6, BLOCK_YAW)))
    mount = randomizer.draw("camera_mount", UniformVec(-MOUNT_JITTER, MOUNT_JITTER))
    # the moved block's lean: which wall (0-2), which way along the closing axis (+-1), turned how far off it
    wall = randomizer.draw("lean_wall", Categorical((0, 1, 2)))
    side = randomizer.draw("lean_side", Categorical((1, -1)))
    turn = randomizer.draw("lean_turn", UniformVec(np.array([-LEAN_TURN]), np.array([LEAN_TURN])))
    side_from, side_to = IMAGE_SIDE[giver], IMAGE_SIDE[receiver]
    return {
        "task": PROCEDURE,
        "tasks": [f"Move the {colour} block from the {PEG_NAMES[src]} peg on the {side_from} "
                  f"to the {PEG_NAMES[dst]} peg on the {side_to}."],
        "pair": int(pair),
        "direction": f"{giver}_to_{receiver}",
        "giver": giver,
        "receiver": receiver,
        "colour": colour,
        "name": name,
        "block": f"{BLOCKS}/{name}",
        "source_peg": peg(src),
        "target_peg": peg(dst),
        "side_from": side_from,
        "side_to": side_to,
        # placement: layout[k] on the giver's k-th peg at yaw[k] degrees (the moved block's yaw is replaced by
        # Scene.randomize from its lean, once the board is placed)
        "layout": layout,
        "lean": {"wall": int(wall), "side": int(side), "turn": float(turn[0]), "offset": LEAN},
        "source_pegs": [peg(i) for i in SIDE_PEGS[giver]],
        "yaw": [float(y) for y in yaw],
        # the camera mount's local pose: m, then deg (Euler xyz)
        "camera_mount": [float(m) for m in mount],
    }


def on_peg(peg_position, yaw_deg, offset=(0.0, 0.0)) -> Pose:
    """A block resting on the board around a peg (its world position: the cylinder's centre), its centre
    `offset` (m, horizontal) off the peg's axis."""
    position = np.asarray(peg_position, float) + [*offset, BLOCK_HALF_H - PEG_H / 2]
    return Pose(Point(position), Rotation(R.from_euler("z", yaw_deg, degrees=True)))


def lean(peg_position, rcm, lean_draw) -> tuple[float, np.ndarray]:
    """(yaw deg, horizontal offset) of the moved block: its drawn wall's normal along the bend-free closing
    axis of an arm whose RCM is at `rcm` (side and turn as drawn), the block LEAN off the peg toward that wall."""
    free = np.cross(np.asarray(peg_position, float) - np.asarray(rcm, float), [0.0, 0.0, -1.0])[:2]
    a = np.arctan2(free[1], free[0]) + np.radians(lean_draw["turn"]) + (0.0 if lean_draw["side"] > 0 else np.pi)
    return float(np.degrees(a - WALLS[lean_draw["wall"]])), lean_draw["offset"] * np.array([np.cos(a), np.sin(a)])


def mount_pose(mount) -> Pose:
    """The camera mount's local pose from the plan's draw (m, then deg Euler xyz)."""
    return Pose(Point(np.asarray(mount[:3], float)), Rotation(R.from_euler("xyz", mount[3:], degrees=True)))


def seated(block: Pose, peg_pose: Pose) -> bool:
    b, p = block.position.to_numpy(), peg_pose.position.to_numpy()
    return bool(np.hypot(*(b[:2] - p[:2])) <= SEATED_XY and b[2] <= p[2] - PEG_H / 2 + SEATED_Z)


class Scene(SceneOrchestrator):
    """Peg transfer: one PSM lifts the drawn block off its peg, hands it to the other PSM, which
    seats it on the drawn peg of its own side. randomize.yaml moves the board, the handover marker
    and the lights; the blocks then go onto the giver's pegs where the board put them, and the camera
    mount takes the plan's error."""

    def randomize(self, *, seed=None, inject=None, zone=None, arrangement=None, zones=None):
        self.randomize_instructions = []
        self._seed = seed
        context = super().randomize(seed=seed, inject=inject, zone=zone, arrangement=arrangement, zones=zones)
        # The executor runs this next (_cmd_randomize_scene): a USD write, so PhysX teleports the blocks.
        poses = self._peg_positions(self.plan["source_pegs"])
        k = self.plan["source_pegs"].index(self.plan["source_peg"])
        rcm = self._peg_positions([f"{self._config['robots'][self.plan['giver']]['path']}/psm_base_link"])[0]
        self.plan["yaw"][k], offset = lean(poses[k], rcm, self.plan["lean"])  # recorded: postprocess runs after
        offsets = [offset if i == k else (0.0, 0.0) for i in range(len(poses))]
        self.randomize_instructions = [{"cmd": "set_world_poses", "kwargs": {
            "prim_path": [f"/Scene_{self._scene_id}{BLOCKS}/{c}" for c in self.plan["layout"]],
            "pose": [on_peg(p, y, o) for p, y, o in zip(poses, self.plan["yaw"], offsets)],
        }}, {"cmd": "set_local_poses", "kwargs": {
            "prim_path": f"/Scene_{self._scene_id}{MOUNT}", "pose": mount_pose(self.plan["camera_mount"]),
        }}]
        return context

    def _peg_positions(self, pegs):
        """Where the pegs (or other scene prims) are now: Replicator has already moved the board."""
        from isaacsim.core.prims import XFormPrim

        paths = [f"/Scene_{self._scene_id}{p}" for p in pegs]
        positions, _ = XFormPrim(paths, reset_xform_properties=False).get_world_poses()
        return positions

    def randomize_preprocess(self, randomizer):
        self.plan = draw_plan(randomizer, getattr(self, "_seed", None))
        self.task = PROCEDURE
        return randomizer

    def randomize_postprocess(self, result):
        return json.dumps(self.plan)

    def is_success_preprocess(self, instructions):
        poses, clash = instructions
        scene = f"/Scene_{self._scene_id}"
        block = scene + self.plan["block"]
        jaws = [f"{scene}{self._config['robots'][r]['path']}/psm_tool_gripper{k}_link"
                for r in ("psm1", "psm2") for k in (1, 2)]
        return [
            {**poses, "kwargs": {"prim_path": block}},
            {**poses, "kwargs": {"prim_path": scene + self.plan["target_peg"]}},
            *({**clash, "kwargs": {**clash["kwargs"], "prim_path": block, "scope": jaw}} for jaw in jaws),
        ]

    def is_success_postprocess(self, result):
        block, peg_pose, *touching = result
        ok = seated(block, peg_pose) and not any(touching)
        if not ok:  # which half failed: the block off its peg, or a jaw still on it
            b, p = block.position.to_numpy(), peg_pose.position.to_numpy()
            self._logger.info(f"Not a success: block {np.hypot(*(b[:2] - p[:2])) * 1e3:.1f} mm off the peg's axis, "
                              f"{(b[2] - p[2] + PEG_H / 2) * 1e3:.1f} mm over its foot; jaws touching {list(touching)}")
        return ok

    def reset_preprocess(self, instructions):
        return instructions

    def reset_postprocess(self, result):
        return True  # the Reset service answers a bool; the commands raise on failure

    def check_warmup(self):
        return True
