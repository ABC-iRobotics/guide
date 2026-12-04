import logging
from pathlib import Path

import numpy as np
import pytest
from peg_transfer.scene import (
    BLOCK_HALF_H,
    LEAN,
    MOUNT,
    MOUNT_JITTER,
    NAMES,
    PAIR_STRIDE,
    PAIRS,
    PEG_H,
    SIDE_PEGS,
    Scene,
    draw_plan,
    mount_pose,
    on_peg,
    peg,
    seated,
)

from guide_core.scene.scene_orchestrator import SceneOrchestrator
from guide_core.types.geometry import Point, Pose
from guide_core.types.randomization import RandomizationRecord, Randomizer, SeedTree

USD = Path(__file__).resolve().parents[1] / "assets/peg_transfer_openh.usd"
D435I = USD
PEG = Pose(position=Point([-0.043, 0.69, 0.80 + PEG_H / 2]))  # peg 0's cylinder centre, board top 0.80


def plan(seed, scene_seed=None):
    rng, _ = SeedTree.create(1).generator(seed)
    return draw_plan(Randomizer(rng, RandomizationRecord(seed=seed)), scene_seed)


def test_episodes_walk_every_peg_to_every_peg_across_and_back():
    assert len(set(PAIRS)) == 72 == len(PAIRS)
    assert all(PAIRS[k + 1] == PAIRS[k][::-1] for k in range(0, 72, 2))  # each pair, then its way back
    walked = [plan(0, 5000 + e * PAIR_STRIDE + attempt) for e in range(72) for attempt in (0, 3)]
    pegs = {(int(p["source_peg"][-2:]), int(p["target_peg"][-2:])) for p in walked}
    assert pegs == set(PAIRS)
    assert walked[0]["pair"] == walked[1]["pair"] == 5  # a retry keeps the episode's pair


def test_the_plan_is_deterministic_per_seed():
    assert plan(3) == plan(3)
    assert any(plan(3) != plan(s) for s in range(4, 10))


def test_the_block_starts_on_the_giver_side_and_goes_to_the_receiver_side():
    for s in range(50):
        p = plan(s)
        source, target = (int(p[k][-2:]) for k in ("source_peg", "target_peg"))
        assert source in SIDE_PEGS[p["giver"]] and target in SIDE_PEGS[p["receiver"]]
        assert {p["giver"], p["receiver"]} == {"psm1", "psm2"}
        # all six blocks on the giver's six pegs; the drawn one on the source peg
        assert sorted(p["layout"]) == sorted(NAMES)
        assert p["source_pegs"][p["layout"].index(p["name"])] == p["source_peg"]
        assert p["name"].startswith(p["colour"]) and p["block"].endswith(p["name"])
        assert p["tasks"][0].startswith(f"Move the {p['colour']} block from the ")
        assert all(0 <= y <= 120 for y in p["yaw"])
        # image sides: PSM1's side is the right of the ECM image
        assert p["side_from"] == {"psm1": "right", "psm2": "left"}[p["giver"]] != p["side_to"]


def test_the_direction_is_fifty_fifty():
    assert 80 <= sum(plan(s)["giver"] == "psm1" for s in range(200)) <= 120


def test_success_is_the_block_seated_on_the_target_peg_and_let_go():
    scene = Scene.__new__(Scene)
    scene._logger = logging.getLogger("test")
    on_board = 0.80 + BLOCK_HALF_H

    assert scene.is_success_postprocess([Pose(position=Point([-0.043, 0.69, on_board])), PEG, False, False])
    assert scene.is_success_postprocess([Pose(position=Point([-0.040, 0.69, on_board])), PEG, False])  # peg on the hole's wall
    assert not scene.is_success_postprocess([Pose(position=Point([-0.039, 0.69, on_board])), PEG, False])  # 4 mm off
    assert not scene.is_success_postprocess([Pose(position=Point([-0.043, 0.69, 0.80 + PEG_H + BLOCK_HALF_H])), PEG])
    assert not scene.is_success_postprocess([Pose(position=Point([-0.043, 0.69, on_board])), PEG, False, True])  # held


def test_randomize_puts_the_blocks_on_the_giver_pegs_where_the_board_left_them(monkeypatch):
    def randomize(self, *, seed=None, inject=None, zone=None, arrangement=None, zones=None):
        rng, _ = SeedTree.create(1).generator(seed)
        self.randomize_preprocess(Randomizer(rng, RandomizationRecord(seed=seed)))
        return "context"

    monkeypatch.setattr(SceneOrchestrator, "randomize", randomize)
    pegs = np.array([[0.01 * i, 0.7, 0.80 + PEG_H / 2] for i in range(6)])
    monkeypatch.setattr(Scene, "_peg_positions", lambda self, names: pegs)
    scene = Scene.__new__(Scene)
    scene._scene_id = 1
    scene._config = {"robots": {"psm1": {"path": "/PSM1/psm"}, "psm2": {"path": "/PSM2/psm"}}}

    assert scene.randomize(seed=5) == "context"
    place, mount = scene.randomize_instructions
    k = scene.plan["layout"].index(scene.plan["name"])
    assert place["cmd"] == "set_world_poses"
    assert place["kwargs"]["prim_path"][k] == f"/Scene_1/PegTransfer/Blocks/{scene.plan['name']}"
    # the moved block leans LEAN off its peg (Scene.lean); the others sit centred
    for i, block in enumerate(place["kwargs"]["pose"]):
        off = block.position.to_numpy() - pegs[i] - [0, 0, BLOCK_HALF_H - PEG_H / 2]
        assert off[2] == pytest.approx(0) and np.hypot(*off[:2]) == pytest.approx(LEAN if i == k else 0)
        assert seated(block, Pose(position=Point(pegs[i])))
    # the camera mount takes the plan's error, within MOUNT_JITTER, under this scene
    assert mount["cmd"] == "set_local_poses" and mount["kwargs"]["prim_path"] == f"/Scene_1{MOUNT}"
    assert np.all(np.abs(scene.plan["camera_mount"]) <= MOUNT_JITTER)
    assert np.allclose(mount["kwargs"]["pose"].position.to_numpy(), scene.plan["camera_mount"][:3])


def test_success_queries_the_block_the_target_peg_and_each_jaw():
    scene = Scene.__new__(Scene)
    scene._scene_id = 0
    scene._config = {"robots": {"psm1": {"path": "/PSM1/psm"}, "psm2": {"path": "/PSM2/psm"}}}
    scene.plan = {"block": "/PegTransfer/Blocks/red", "target_peg": peg(7)}
    templates = [{"cmd": "get_world_poses", "kwargs": {}}, {"cmd": "is_prim_clashing", "kwargs": {"scope": "x"}}]

    out = scene.is_success_preprocess(templates)

    assert [i["kwargs"]["prim_path"] for i in out[:2]] == ["/Scene_0/PegTransfer/Blocks/red", "/Scene_0/PegTransfer/Board/peg_07"]
    assert [i["kwargs"]["scope"] for i in out[2:]] == [
        f"/Scene_0/PSM{n}/psm/psm_tool_gripper{k}_link" for n in (1, 2) for k in (1, 2)]


def test_peg_sides_match_the_scene_usd():
    """Pegs 0-5 are on PSM1's side of the board (world x < 0, like PSM1's base), 6-11 on PSM2's."""
    pytest.importorskip("pxr")
    if not USD.exists():
        pytest.skip(f"{USD} absent")
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(str(USD))
    x = lambda path: UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(0).ExtractTranslation()[0]  # noqa: E731
    for arm, pegs in SIDE_PEGS.items():
        base = x(f"/World/{arm.upper()}/psm/psm_base_link")
        assert all(np.sign(x(f"/World{peg(i)}")) == np.sign(base) for i in pegs), arm
    assert x("/World/PSM1/psm/psm_base_link") < 0
    top = 0.789 + 0.0135 / 2  # the lab board's top (tools/openh_scene.py)
    assert x(f"/World{peg(0)}") < 0 and UsdGeom.Xformable(stage.GetPrimAtPath(f"/World{peg(0)}")).ComputeLocalToWorldTransform(
        0).ExtractTranslation()[2] == pytest.approx(top + PEG_H / 2, abs=1e-6)
    assert on_peg([0, 0, top + PEG_H / 2], 0).position.to_numpy()[2] == pytest.approx(top + BLOCK_HALF_H)


def test_no_mount_error_lets_the_endoscope_into_the_d435i_image():
    """No point of any rendered ECM mesh face (a barycentric grid on every triangle within 10 cm; collision
    meshes are purpose guide, never rendered) enters the D435i's view frustum, with a 10 % margin and no
    near-clip allowance, on a 3-level grid of the MOUNT_JITTER box (its corners alone keep x, y off the
    scope's axis) and at 2000 draws inside it. Pilot 2026-11-29: a mount drawn >6 mm back put the camera
    inside the endoscope's shell (5 of 50 episodes white)."""
    pytest.importorskip("pxr")
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(str(D435I))
    cache = UsdGeom.XformCache()
    cam_prim = stage.GetPrimAtPath(f"/World{MOUNT}/d435i")
    tool_inv = np.linalg.inv(np.array(cache.GetLocalToWorldTransform(cam_prim.GetParent().GetParent())).T)
    w = np.array([(a, b, 8 - a - b) for a in range(9) for b in range(9 - a)]) / 8  # barycentric grid
    pts = []  # ECM face points in the mount's parent frame (ecm_tool_link)
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/ECM")):
        mesh = UsdGeom.Mesh(prim)
        if not prim.IsA(UsdGeom.Mesh) or not mesh.GetPointsAttr().Get():
            continue
        if UsdGeom.Imageable(prim).ComputePurpose() not in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render):
            continue
        M = tool_inv @ np.array(cache.GetLocalToWorldTransform(prim)).T
        v = (M @ np.c_[np.array(mesh.GetPointsAttr().Get()), np.ones(len(mesh.GetPointsAttr().Get()))].T)[:3].T
        idx, k = np.array(mesh.GetFaceVertexIndicesAttr().Get()), 0
        for n in mesh.GetFaceVertexCountsAttr().Get():  # fan-triangulate each polygon
            tris = [(idx[k], idx[k + j], idx[k + j + 1]) for j in range(1, n - 1)]
            k += n
            for t in tris:
                if np.linalg.norm(v[list(t)], axis=1).min() < 0.1:
                    pts.append(w @ v[list(t)])
    pts = np.vstack(pts)
    pts = np.c_[pts, np.ones(len(pts))].T
    cam = UsdGeom.Camera(cam_prim)
    f = cam.GetFocalLengthAttr().Get()
    half = np.array([cam.GetHorizontalApertureAttr().Get(), cam.GetVerticalApertureAttr().Get()]) / 2 / f  # tan
    local = np.array(cache.GetLocalTransformation(cam_prim)[0]).T  # USD rows -> columns
    rng = np.random.default_rng(0)
    grid = np.array(np.meshgrid(*[(-j, 0, j) for j in MOUNT_JITTER])).reshape(6, -1).T
    for m in np.r_[grid, rng.uniform(-MOUNT_JITTER, MOUNT_JITTER, (2000, 6))]:
        X = np.linalg.solve(mount_pose(m).to_numpy() @ local, pts)  # a USD camera looks down its -z
        front = X[2] < 0
        reach = np.max(np.abs(X[:2, front] / X[2, front]) / half[:, None], axis=0)  # < 1: inside the image
        assert not front.any() or reach.min() > 1.1, (m, reach.min())


def test_the_whole_board_stays_in_the_d435i_image_under_the_camera_and_board_jitter():
    """Every point of the board (its rendered mesh's hull and the 12 peg tops) lies inside the D435i's square
    image, 5 % in from the edge, at the ECM's home joints moved within solve_task.ECM_JITTER, its mount within
    MOUNT_JITTER and the board moved within randomize.yaml's range: at every corner of that 13-axis box and at 1000
    draws inside it. The USD carries the ECM at zero joints: the tool link at q is
    base . FK(q) . FK(0)^-1 . (its authored pose in the base). The endoscope's left image is not held to it: since
    the D435i took its view (2026-12-04, tools/openh_scene.py ECM_SHIFT) it rides 7.7 cm closer and sees part.
    The riser (the rig's green cloth) fills the D435i's corners, 5 % in from its edge: no table past it in view."""
    pytest.importorskip("pxr")
    pytest.importorskip("pinocchio")
    import itertools

    import yaml
    from pxr import Usd, UsdGeom
    from scipy.spatial import ConvexHull
    from scipy.spatial.transform import Rotation

    from guide_motion.model import Model
    from peg_transfer.solve_task import ECM_JITTER

    stage = Usd.Stage.Open(str(USD))
    cache = UsdGeom.XformCache()
    T = lambda p: np.array(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(p))).T  # USD rows -> columns
    ecm = Model.load("ecm")

    def fk(q):
        p, rot = ecm.ee_pose(q)
        X = np.eye(4)
        X[:3, :3], X[:3, 3] = rot, p
        return X

    base, tool0 = T("/World/ECM/ecm/ecm_base_link"), T("/World/ECM/ecm/ecm_tool_link")
    authored = np.linalg.inv(fk(np.zeros(4))) @ np.linalg.inv(base) @ tool0
    visual = "/World/PegTransfer/Board/Visual"
    v = np.array(UsdGeom.Mesh(stage.GetPrimAtPath(visual)).GetPointsAttr().Get())
    pts = np.r_[(T(visual) @ np.c_[v, np.ones(len(v))].T)[:3].T,
                [T(f"/World{peg(i)}")[:3, 3] + [0, 0, PEG_H / 2] for i in range(12)]]
    pts = pts[ConvexHull(pts).vertices]
    pts = np.c_[pts, np.ones(len(pts))].T
    root = USD.parents[1] / "config"
    config = yaml.safe_load((root / "init.yaml").read_text())
    board = yaml.safe_load((root / "randomize.yaml").read_text())["place"]["randomizer.register"]["place"]["with.board"]["modify.pose"]
    lo = np.r_[board["position"]["distribution.uniform"]["lower"][:2], board["rotation"]["distribution.uniform"]["lower"][2]]
    hi = np.r_[board["position"]["distribution.uniform"]["upper"][:2], board["rotation"]["distribution.uniform"]["upper"][2]]
    B = T("/World/PegTransfer/Board")
    authored_board = np.r_[B[:2, 3], np.degrees(np.arctan2(B[1, 0], B[0, 0]))]

    def board_moved(b):  # the board's world pose drawn at b (x, y, yaw deg), applied to its authored points
        X = np.eye(4)
        X[:3, :3] = Rotation.from_euler("z", b[2] - authored_board[2], degrees=True).as_matrix() @ B[:3, :3]
        X[:3, 3] = np.r_[B[:2, 3] + b[:2] - authored_board[:2], B[2, 3]]
        return X @ np.linalg.inv(B)

    assert np.all(lo <= authored_board + 1e-6) and np.all(authored_board <= hi + 1e-6)
    home = np.asarray(config["robots"]["ecm"]["default_joint_states"])
    rng = np.random.default_rng(0)
    unit = np.r_[np.array(list(itertools.product((-1, 1), repeat=13)), float), rng.uniform(-1, 1, (1000, 13))]
    assert config["cameras"]["d435i"]["width"] == config["cameras"]["d435i"]["height"]  # square: one half-angle
    prim = stage.GetPrimAtPath(f"/World{MOUNT}/d435i")
    cam = UsdGeom.Camera(prim)
    assert cam.GetVerticalApertureAttr().Get() == pytest.approx(cam.GetHorizontalApertureAttr().Get())
    half = cam.GetHorizontalApertureAttr().Get() / 2 / cam.GetFocalLengthAttr().Get()  # tan
    local = np.array(cache.GetLocalTransformation(prim)[0]).T
    R = T("/World/PegTransfer/Riser")
    size = np.linalg.norm(R[:3, :3], axis=0)  # its unit cube scaled
    corners = np.array([[x * half, y * half, -1] for x in (-1, 1) for y in (-1, 1)]).T  # the image corners' rays
    worst = cloth = 0.0
    for a in unit:
        mount = mount_pose(a[4:10] * MOUNT_JITTER).to_numpy()
        camera = base @ fk(home + a[:4] * ECM_JITTER) @ authored @ mount @ local
        X = np.linalg.solve(camera, board_moved((lo + hi) / 2 + a[10:] * (hi - lo) / 2) @ pts)
        assert (X[2] < 0).all(), a  # a USD camera looks down its -z
        worst = max(worst, np.abs(X[:2] / X[2]).max() / half)
        d = camera[:3, :3] @ corners
        hit = camera[:3, 3:4] + d * (R[2, 3] + size[2] / 2 - camera[2, 3]) / d[2]  # on the riser's top plane
        cloth = max(cloth, (np.abs(hit[:2] - R[:2, 3:4]) / (size[:2, None] / 2)).max())
    assert worst <= 0.95, worst
    assert cloth <= 0.95, cloth
