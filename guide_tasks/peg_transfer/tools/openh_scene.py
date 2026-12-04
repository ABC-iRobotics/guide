"""Build assets/peg_transfer_openh.usd: peg_transfer.usd with the lab's peg board (assets/pegboardstl.zip, the
Open-H PegTransfer rig: 101.4 x 63 x 13.5 mm board, 12 pegs of 3.6 mm, 3 red and 3 blue triangular blocks) and the
D435i on the ECM, placed as calibrated against the Open-H demos (dvrkDesktop/Open-H-Vol2-OE-Sample, PegTransfer).

A binary overlay that references ./peg_transfer.usd. It moves the board and riser, swaps the board's mesh and
collider, sets the 12 pegs, deactivates the six SurRoL blocks and adds red_0..2, blue_0..2 (copies of the red/blue
SurRoL blocks: their CCD and materials, contact stiffened: BLOCK_PHYSICS) with the lab block's mesh and SECTORS convex sector colliders, recolours
the riser as the rig's green cloth, and adds /ECM/ecm/ecm_tool_link/d435i_mount/d435i.

Calibration (2026-12-01, one frame of episode 0, hand-picked board corners): PnP of the endoscope's left image
(focal self-calibrated from the board homography: 763 px at 720x576, the stereo pair's own 772) and of the
RealSense colour image (fx 920 at 1280x720). The ECM home joints and the board's x, y, yaw are fitted so
stereo_left sits where the endoscope was relative to the board (init.yaml, randomize.yaml carry the numbers);
the D435i keeps the RealSense's pose relative to the endoscope, cleared of the ECM shell (D435I_IN_LEFT).

    ~/ros2_ws/.venv/bin/python -I guide_tasks/peg_transfer/tools/openh_scene.py
"""
import io
import sys
import zipfile
from pathlib import Path

import numpy as np
import trimesh
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, Vt

ASSETS = Path(__file__).resolve().parents[1] / "assets"
BASE, OUT = ASSETS / "peg_transfer.usd", ASSETS / "peg_transfer_openh.usd"

# board pose (scene frame, its centre; randomize.yaml jitters around it) and the riser under it
BOARD_XY, BOARD_Z, BOARD_YAW = (0.0, 0.813), 0.789, 103.4
BOARD_T = 0.0135
RISER = (0.40, 0.64)  # m, the cloth-covered table top around the board: fills the D435i image (test_scene)
PEG_R, PEG_H = 0.0018, 0.0265  # the lab peg (40 mm) through the 13.5 mm board
# holes, CAD mm (origin at a top corner, x the long side toward the hexagon): the hexagon is PSM1's side
HEXAGON = [(76.05, 5.95), (59.2, 20.55), (92.9, 20.55), (59.2, 42.45), (92.9, 42.45), (76.05, 57.05)]
GRID = [(12.5, 13.75), (12.5, 31.5), (12.5, 49.25), (41.7, 13.75), (41.7, 31.5), (41.7, 49.25)]
HOLE_CENTRE = (8.08, 5.6)  # block.STL: the hole's centre (its flat side on y = 0)
BLOCKS = {f"{c}_{i}": c for c in ("red", "blue") for i in range(3)}
SECTORS = 12  # convex sector hulls of the ring: each chord fills 0.12 mm of the hole (7 filled 0.33)
BLOCK_PHYSICS = {"physxRigidBody:maxDepenetrationVelocity": 1.0, "physxRigidBody:solverPositionIterationCount": 64}
CLOTH = (0.40, 0.51, 0.30)  # linear rgb of the rig's green cloth
# the D435i (optical, USD axes) in stereo_left's frame. The two PnPs put it 5.5 cm behind the endoscope and 2 cm
# off its axis: inside the sim ECM shell's view (test_scene's occlusion test; the shell is bulkier than a scope).
# Moved 4 cm up its own y and re-tilted 8.6 deg down to keep the board centre on its image row: the smallest
# shift clear of the shell under the whole MOUNT_JITTER box.
D435I_IN_LEFT = np.array([[0.99006, -0.11092, -0.08648, 0.00421], [0.12985, 0.9571, 0.25907, 0.05855],
                          [0.05403, -0.26772, 0.96198, 0.04988], [0, 0, 0, 1.0]])
# The D435i sees the board as the Open-H endoscope's left image did (2026-12-04): it sits where stereo_left sat at
# the old ECM home (0.17 m off the board, 61 deg down; same pose, so its 54.2 deg view frames the endoscope's
# 50.5 deg one at 0.92 of the width). Four ECM joints about a fixed RCM cannot place a 6-DoF camera, so the ECM
# base moves too, translated only (gravity in its base frame unchanged): ECM_SHIFT (world m) with the new home in
# init.yaml, least squares, 0 residual. The cart's ECM setup joints (J0 m, J1-J3 deg) follow it, its SUJ_ECM_RCM
# on the moved base.
ECM_SHIFT = (-0.00159, 0.03417, -0.05713)
SUJ_ECM = (0.41559, -63.16378, 126.79874, 116.36504)


def cad_to_board(x, y):
    """CAD hole (mm) -> board-local xy (m): local x is the short side (CAD -y), local y the long one (CAD x)."""
    return -(y - 31.5) / 1000, (x - 50.7) / 1000


def cluster(mesh: trimesh.Trimesh, cell: float) -> trimesh.Trimesh:
    """Vertex clustering to a `cell` grid: the CAD's dense hole tessellation down to a renderable size."""
    key = np.round(mesh.vertices / cell).astype(np.int64)
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    f = inv.reshape(-1)[mesh.faces]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    out = trimesh.Trimesh(mesh.vertices[first], f, process=False)
    out.remove_unreferenced_vertices()
    return out


def stl(name: str) -> trimesh.Trimesh:
    with zipfile.ZipFile(ASSETS / "pegboardstl.zip") as z:
        return trimesh.load(io.BytesIO(z.read(name)), file_type="stl")


def set_mesh(prim, mesh):
    m = UsdGeom.Mesh(prim)
    m.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(mesh.vertices.astype(np.float32)))
    m.GetFaceVertexCountsAttr().Set(Vt.IntArray([3] * len(mesh.faces)))
    m.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(mesh.faces.reshape(-1).astype(np.int32)))
    m.GetExtentAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*mesh.bounds[0]), Gf.Vec3f(*mesh.bounds[1])]))
    for name in ("normals", "primvars:normals", "primvars:st"):  # the SurRoL mesh's, wrong for these points
        if prim.HasAttribute(name):
            prim.GetAttribute(name).Block()


def resample(loop, n=720):
    """A closed loop at n points evenly along its length: the section has vertices only where the faces bend, so a
    sector cut through a straight outer face would get none of it and its hull would be a sliver."""
    closed = np.vstack([loop, loop[:1]])
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(closed, axis=0), axis=1))]
    t = np.linspace(0, s[-1], n, endpoint=False)
    return np.c_[np.interp(t, s, closed[:, 0]), np.interp(t, s, closed[:, 1])]


def block_meshes():
    """The lab block in its frame (origin the hole's centre at mid-height, metres; turned -90 deg so its walls face
    60, 180, 300 deg as scene.WALLS has them) and SECTORS convex pieces: the ring cut in sectors about the hole."""
    m = stl("block.STL")
    m.apply_translation([-HOLE_CENTRE[0], -HOLE_CENTRE[1], -7.5])
    m.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [0, 0, 1]))
    m.apply_scale(1e-3)
    loops = [resample(L[:, :2]) for L in m.section([0, 0, 1], [0, 0, 0]).discrete]  # the ring is a prism: outer, inner
    z = m.bounds[:, 2]
    pieces = []
    width = 2 * np.pi / SECTORS
    for k in range(SECTORS):  # each sector's loop points, one step past either cut so neighbours overlap
        a0 = width * (k - 0.5)  # cuts half a sector off the walls (60, 180, 300 deg): each grasped wall is the middle
        pts = []               # of one hull, not a seam whose two chords push the jaws off-axis and spin the block
        for L in loops:
            step = 2 * np.pi / len(L) * 3
            a = (np.arctan2(L[:, 1], L[:, 0]) - a0 + step) % (2 * np.pi)
            pts.append(L[a <= width + 2 * step])
        xy = np.vstack(pts)
        pieces.append(trimesh.Trimesh(np.vstack([np.c_[xy, np.full(len(xy), z[0])], np.c_[xy, np.full(len(xy), z[1])]])).convex_hull)
    return cluster(m, 2e-4), pieces


def move_joint(joint, q):
    """Set a prismatic (m) or revolute (deg) joint's state and drive target to q, and its child body's local
    transform to match: body1 in body0 = localPose0 . motion(q) . localPose1^-1 (body0 is body1's USD parent)."""
    kind = "linear" if joint.IsA(UsdPhysics.PrismaticJoint) else "angular"
    joint.GetAttribute(f"state:{kind}:physics:position").Set(q)
    joint.GetAttribute(f"drive:{kind}:physics:targetPosition").Set(q)
    axis = Gf.Vec3d(*np.eye(3)["XYZ".index(joint.GetAttribute("physics:axis").Get())])
    j = UsdPhysics.Joint(joint)
    pose = lambda pos, rot: Gf.Matrix4d(Gf.Rotation(Gf.Quatd(rot)), Gf.Vec3d(pos))
    motion = Gf.Matrix4d(1).SetTranslate(axis * q) if kind == "linear" else Gf.Matrix4d(Gf.Rotation(axis, q), Gf.Vec3d(0))
    # USD row vectors: the product reads right to left
    local = (pose(j.GetLocalPos1Attr().Get(), j.GetLocalRot1Attr().Get()).GetInverse() * motion
             * pose(j.GetLocalPos0Attr().Get(), j.GetLocalRot0Attr().Get()))
    body = joint.GetStage().GetPrimAtPath(j.GetBody1Rel().GetTargets()[0])
    assert body.GetParent().GetPath() == j.GetBody0Rel().GetTargets()[0], joint.GetPath()
    xf = UsdGeom.Xformable(body)
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(local)


def main():
    layer = Sdf.Layer.CreateNew(str(OUT))
    stage = Usd.Stage.Open(layer)
    stage.SetMetadata("metersPerUnit", 1.0)
    stage.SetMetadata("upAxis", "Z")
    world = stage.DefinePrim("/World", "Xform")
    world.GetReferences().AddReference("./peg_transfer.usd")
    stage.SetDefaultPrim(world)
    layer.documentation = __doc__.split("\n\n")[0]
    P = "/World/PegTransfer"

    board = UsdGeom.Xformable(stage.GetPrimAtPath(f"{P}/Board"))
    board.ClearXformOpOrder()
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), BOARD_YAW).GetQuat()
    board.AddTranslateOp().Set(Gf.Vec3d(*BOARD_XY, BOARD_Z))
    board.AddOrientOp().Set(Gf.Quatf(q))
    bm = stl("peg_board_original.STL")
    bm.apply_translation([-50.7, -31.5, -BOARD_T * 500])
    bm.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1]))  # CAD x -> local y
    bm.apply_scale(1e-3)
    set_mesh(stage.GetPrimAtPath(f"{P}/Board/Visual"), cluster(bm, 4e-4))
    stage.GetPrimAtPath(f"{P}/Board/Collider").GetAttribute("xformOp:scale").Set(Gf.Vec3f(0.063, 0.1014, BOARD_T))
    for i, (x, y) in enumerate(HEXAGON + GRID):
        peg = stage.GetPrimAtPath(f"{P}/Board/peg_{i:02d}")
        peg.GetAttribute("radius").Set(PEG_R)
        peg.GetAttribute("height").Set(PEG_H)
        peg.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*cad_to_board(x, y), BOARD_T / 2 + PEG_H / 2))
        peg.GetAttribute("extent").Set(Vt.Vec3fArray([Gf.Vec3f(-PEG_R, -PEG_R, -PEG_H / 2), Gf.Vec3f(PEG_R, PEG_R, PEG_H / 2)]))

    riser = stage.GetPrimAtPath(f"{P}/Riser")
    top, bottom = BOARD_Z - BOARD_T / 2, 0.75
    riser.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*BOARD_XY, (top + bottom) / 2))
    riser.GetAttribute("xformOp:scale").Set(Gf.Vec3f(*RISER, top - bottom))
    stage.GetPrimAtPath("/World/Looks/riser/Shader").GetAttribute("inputs:diffuseColor").Set(Gf.Vec3f(*CLOTH))

    src = Sdf.Layer.FindOrOpen(str(BASE))
    visual, pieces = block_meshes()
    for old in ("red", "green", "blue", "yellow", "orange", "purple"):
        stage.GetPrimAtPath(f"{P}/Blocks/{old}").SetActive(False)
    for k, (name, colour) in enumerate(BLOCKS.items()):
        path = f"{P}/Blocks/{name}"
        Sdf.CopySpec(src, f"{P}/Blocks/{colour}", layer, path)
        prim = stage.GetPrimAtPath(path)
        prim.SetActive(True)
        prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(BOARD_XY[0] + 0.02 * k, BOARD_XY[1] + 0.3, 0.80))  # parked
        set_mesh(prim.GetChild("Visual"), visual)
        # Stiffer than SurRoL's (0.05 m/s, 32): squeezed by the 20 g jaws at their 0.05 N m drive limit, the 2 g
        # block let them sink through its 2.2 mm wall and close on nothing (SurRoL's 0.7 mm wall still held friction).
        # A heavier block (10 g) held too, but sagged the OSC-held tool 0.8 mm off its handover goal.
        for attr, value in BLOCK_PHYSICS.items():
            prim.GetAttribute(attr).Set(value)
        for j, piece in enumerate(pieces):
            if not prim.GetChild(f"collider_{j}"):  # the SurRoL block has 7: more are copies of the first
                Sdf.CopySpec(layer, f"{path}/collider_0", layer, f"{path}/collider_{j}")
            set_mesh(prim.GetChild(f"collider_{j}"), piece)

    tool = "/World/ECM/ecm/ecm_tool_link"
    mount = UsdGeom.Xform.Define(stage, f"{tool}/d435i_mount")
    mount.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0))
    mount.AddOrientOp().Set(Gf.Quatf(1, 0, 0, 0))
    cam = UsdGeom.Camera.Define(stage, f"{tool}/d435i_mount/d435i")
    # Datasheet colour FOV 69 x 42 deg is the 16:9 sensor; the 640x480 stream its 4:3 centre crop, so the 42 deg
    # vertical FOV holds with square pixels: fx = fy = 240 / tan(21 deg) = 625.2 px (54.2 deg across). The render
    # is square (init.yaml, 512x512): the calibrated 54.2 deg across, the same up (more than the sensor's 42).
    cam.GetFocalLengthAttr().Set(6.252)
    cam.GetHorizontalApertureAttr().Set(6.4)
    cam.GetVerticalApertureAttr().Set(6.4)
    # the endoscope's left image square too: its horizontal FOV, the same up
    left_cam = UsdGeom.Camera(stage.GetPrimAtPath(f"{tool}/stereo_left"))
    left_cam.GetVerticalApertureAttr().Set(left_cam.GetHorizontalApertureAttr().Get())
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.005, 10))
    left = np.array(stage.GetPrimAtPath(f"{tool}/stereo_left").GetAttribute("xformOp:transform").Get()).T
    cam.AddTransformOp().Set(Gf.Matrix4d((left @ D435I_IN_LEFT).T.tolist()))

    ecm = stage.GetPrimAtPath("/World/ECM").GetAttribute("xformOp:transform")
    m = ecm.Get()
    m.SetTranslateOnly(m.ExtractTranslation() + Gf.Vec3d(*ECM_SHIFT))
    ecm.Set(m)
    anchor = stage.GetPrimAtPath("/World/ECM/ecm/root_joint").GetAttribute("physics:localPos0")  # the physics anchor
    anchor.Set(anchor.Get() + Gf.Vec3f(*ECM_SHIFT))
    for i, q in enumerate(SUJ_ECM):
        move_joint(stage.GetPrimAtPath(f"/World/Cart/Physics/SUJ_ECM_J{i}"), q)
    layer.Save()
    print(OUT, OUT.stat().st_size // 1024, "KiB; board faces", len(bm.faces), "-> visual",
          len(UsdGeom.Mesh(stage.GetPrimAtPath(f"{P}/Board/Visual")).GetFaceVertexCountsAttr().Get()),
          "; block faces", len(visual.faces))


if __name__ == "__main__":
    sys.exit(main())
