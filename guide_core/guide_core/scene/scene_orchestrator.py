from __future__ import annotations

import csv
import logging
import os
from abc import ABC, abstractmethod
from importlib import resources
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

from guide_core.scene import robot_profile
from guide_core.scene.extra_features import (
    CARTESIAN, POSE, TWIST, WRENCH, bare, cartesian_robots, check_layout, listed, per_robot, pose_names, tcp_wrench,
)
from guide_core.scene.predicates import PREDICATE_PATHS
from guide_core.scene.scene_recorder import DEFAULT_FPS, SceneRecorder, camera_transition, indicators
from guide_core.types.geometry import Point, Pose, Rotation
from guide_core.types.randomization import replicator_guide
from guide_core.types.randomization import (
    RandomizationRecord,
    Randomizer,
    SeedTree,
    draw_instructions,
    grid_from_yaml,
    pose_from_yaml,
    single_grid,
)
from guide_core.types.randomization._quat import as_range
from guide_core.types.scene_context import SceneContext
from guide_core.types.scene_state import SceneState

logger = logging.getLogger("SceneOrchestrator")


def depth_to_uint16_mm(depth: np.ndarray) -> np.ndarray:
    """Isaac's float32 metres -> the (H, W, 1) uint16 millimetres lerobot records.

    Not our convention -- lerobot's. ``hw_to_dataset_features`` flags a 1-channel
    camera as ``is_depth_map``, which routes the stream through ``DepthEncoderConfig``
    (HEVC Main 12, lossless), and ``quantize_depth`` reads a non-floating dtype as
    millimetres (``lerobot/datasets/depth_utils.py``). Handing it uint16 mm means no
    conversion happens anywhere between here and the encoder.

    ``distance_to_image_plane`` returns +inf where the ray hit nothing. Those become 0
    -- the value the quantizer treats as "no reading" -- rather than saturating to
    65.5 m and dragging the depth range with them.
    """
    metres = np.nan_to_num(np.asarray(depth, dtype=np.float32), nan=0.0, posinf=0.0, neginf=0.0)
    millimetres = np.clip(metres * 1000.0, 0.0, 65535.0).astype(np.uint16)
    return millimetres.reshape(millimetres.shape[0], millimetres.shape[1], 1)


def eased_pose(p0, q0, p1, q1, u: float, way=None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The pose a fraction ``u`` of the way from (p0, q0) to (p1, q1), eased in and out:
    ``s = smoothstep(u) = 3u^2 - 2u^3``, position ``lerp(p0, p1, s)``, orientation
    ``slerp(q0, q1, s)``, and the turn taken (a rotation vector in q0's frame). Quaternions are
    Isaac's [w, x, y, z]; ``u`` is clipped to [0, 1].

    ``way``: an earlier call's turn, whose side this one keeps. Near 180 degrees the shortest
    turn flips side when q1 moves a little (a wrist camera's mount as the arm moves), and the
    camera swings back and forth; keeping the first turn's side goes the long way round instead."""
    u = min(max(float(u), 0.0), 1.0)
    s = u * u * (3.0 - 2.0 * u)
    p = (1.0 - s) * np.asarray(p0, float) + s * np.asarray(p1, float)
    r0 = R.from_quat(q0, scalar_first=True)
    turn = (r0.inv() * R.from_quat(q1, scalar_first=True)).as_rotvec()
    if way is not None and np.dot(turn, way) < 0:
        turn -= 2 * np.pi * turn / np.linalg.norm(turn)
    return p, (r0 * R.from_rotvec(s * turn)).as_quat(scalar_first=True), turn


#: dataset.segmentation's keys. Without the section the instance stream is tab10 on black.
SEGMENTATION_KEYS = ("tables", "colors", "background")


def as_rgb(value, where: str) -> tuple:
    """``value`` as an (r, g, b) tuple of three ints in 0..255; a ValueError naming ``where``
    otherwise."""
    if not (
        isinstance(value, (list, tuple))
        and len(value) == 3
        and all(isinstance(v, int) and not isinstance(v, bool) and 0 <= v <= 255 for v in value)
    ):
        raise ValueError(f"{where} must be [r, g, b], three ints in 0..255; got {value!r}")
    return tuple(value)


def load_color_table(path) -> list[dict]:
    """A colour table CSV -> one {idx, name, tokens, rgb} per row. Its ``Name`` column holds
    ';'-joined synonyms, its ``Color_Code (R,G,B)`` column a colour written "(0, 255, 20)" --
    the layout of the ADE20K sheet in guide_core/config/segmentation_colors."""
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        missing = {"Name", "Color_Code (R,G,B)"} - set(reader.fieldnames or ())
        if missing:
            raise ValueError(f"{path} has no {' or '.join(sorted(missing))} column")
        return [
            {
                "idx": row.get("Idx") or str(i),
                "name": row["Name"].strip(),
                "tokens": [t.strip() for t in row["Name"].split(";")],
                "rgb": as_rgb(
                    [int(v) for v in row["Color_Code (R,G,B)"].strip("() ").split(",")],
                    f"{path} row {i}",
                ),
            }
            for i, row in enumerate(reader, 1)
        ]


def lookup_color(table: list[dict], name: str) -> tuple:
    """``name``'s colour in a load_color_table table. The first rule any row meets decides:
    the whole Name cell is ``name``, its first ';' token is, any of its tokens is. Several
    rows under the deciding rule, or none under any, is a ValueError."""
    for rule, hit in (
        ("as the whole Name cell", lambda row: row["name"] == name),
        ("on the first ';' token", lambda row: row["tokens"][0] == name),
        ("on any ';' token", lambda row: name in row["tokens"]),
    ):
        rows = [row for row in table if hit(row)]
        if len(rows) == 1:
            return rows[0]["rgb"]
        if rows:
            candidates = "; ".join(f"{row['idx']} {row['name']!r}" for row in rows)
            raise ValueError(f"{name!r} matches several rows {rule}: {candidates}")
    raise ValueError(f"no row names {name!r}")


def segmentation_colors(config: dict, task_dir) -> dict | None:
    """``dataset.segmentation`` of a task config, checked: {background, colors: {label:
    {source, rgb}}}, or None without the section.

    Each ``colors`` key is a ``dataset.tracked_objects`` label, its value an ``[r, g, b]`` or
    ``<table>:<name>``, the name looked up (lookup_color) in that CSV of ``tables``. A table
    given by bare name is guide_core's ``config/segmentation_colors/<name>.csv``; a path is
    absolute or relative to the task directory. Raises ValueError on anything else, so a bad
    section fails the scene's registration.
    """
    dataset = config.get("dataset") or {}
    section = dataset.get("segmentation")
    if section is None:
        return None
    where = "dataset.segmentation"
    if not isinstance(section, dict) or set(section) - set(SEGMENTATION_KEYS):
        raise ValueError(f"{where} takes {', '.join(SEGMENTATION_KEYS)}; got {section!r}")

    tables = {}
    for table, ref in (section.get("tables") or {}).items():
        ref = str(ref)
        if "/" in ref or Path(ref).suffix:
            path = Path(str(task_dir)) / ref  # an absolute ref replaces task_dir
        else:
            from ament_index_python.packages import get_package_share_directory

            share = Path(get_package_share_directory("guide_core"))
            path = share / "config" / "segmentation_colors" / f"{ref}.csv"
        if not path.is_file():
            raise ValueError(f"{where}.tables.{table}: no file {path}")
        tables[table] = load_color_table(path)

    tracked = dataset.get("tracked_objects") or {}
    colors = {}
    for label, source in (section.get("colors") or {}).items():
        at = f"{where}.colors.{label}"
        if label not in tracked:
            raise ValueError(f"{at}: {label!r} is not a dataset.tracked_objects label "
                             f"({', '.join(tracked) or 'none'})")
        if isinstance(source, str) and ":" in source:
            table, _, name = source.partition(":")
            if table not in tables:
                raise ValueError(f"{at}: unknown table {table!r} "
                                 f"(dataset.segmentation.tables: {', '.join(tables) or 'none'})")
            try:
                color = lookup_color(tables[table], name)
            except ValueError as e:
                raise ValueError(f"{at}: {table} {e}") from None
        elif isinstance(source, str):
            raise ValueError(f"{at} must be [r, g, b] or '<table>:<name>'; got {source!r}")
        else:
            color = as_rgb(source, at)
        colors[label] = {"source": source, "rgb": list(color)}

    background = as_rgb(section.get("background", [0, 0, 0]), f"{where}.background")
    return {"background": list(background), "colors": colors}


def _pose(matrix) -> tuple[np.ndarray, np.ndarray]:
    """(position, [w, x, y, z]) of a USD transform matrix, its scale divided out."""
    m = np.array(matrix).T  # USD's row-vector matrix -> column vectors
    rotation = m[:3, :3] / np.linalg.norm(m[:3, :3], axis=0)
    return m[:3, 3], R.from_matrix(rotation).as_quat(scalar_first=True)


class SceneOrchestrator(ABC):

    _config: dict
    _usd_path: str
    bounding_box: dict
    origin: list

    reset_instructions: list[dict] = []
    randomize_instructions: list[dict] = []

    state: SceneState
    recorder: SceneRecorder

    #: dataset.camera_transition, checked (scene_recorder.camera_transition); None: off.
    camera_transition: Optional[dict] = None
    #: The top-level indicators, checked (scene_recorder.indicators); update_indicators adds its view state.
    indicators: list = []
    #: config/scene.yaml where the task has one (set by __init__; None for scenes built without it).
    scene_recipe: Optional[Path] = None
    #: The transition under way: the cameras it moves, their mounts, the step of frame 0.
    _transition: Optional[dict] = None

    def __init__(
        self,
        scene_id: int,
        sim_id: int = 0,
        path: Optional[str] = None,
        config_path: str = "/config/init.yaml",
        reset_path: str = "/config/reset.yaml",
        randomize_path: str = "/config/randomize.yaml",
        success_path: str = "/config/success.yaml",
        logger: Any = None,
        master_seed: Optional[int] = None,
    ):
        self._scene_id = scene_id
        self._sim_id = sim_id
        if logger is None:
            import logging

            self._logger = logging.getLogger("SceneOrchestrator")
        else:
            self._logger = logger

        # The procedure-level prompt, drawn at randomization.
        self.task = ""
        # {robot name: OscbfHost} of the robots under controller: oscbf (set at registration)
        self.motion_hosts = {}
        # The GUIDE-EX task and subtask being worked on, set through
        # SceneManager.set_prompt; "" = none. The task is each frame's LeRobot task.
        self.prompts = {"task": "", "subtask": ""}
        # Events (SceneManager.set_prompt) not yet stamped on a recorded frame.
        self.events = []
        # DAgger's per-frame intervention flag (SceneManager.set_prompt): None until a dagger:* event
        # in this episode, then True from dagger:takeover to the next dagger:* event.
        self.intervention = None

        # Getting init.yaml
        package_name = self.__class__.__module__.split(".")[0]

        if path is None:
            self._path = resources.files(package_name)
            config_file = resources.files(package_name).joinpath(config_path)
        else:
            self._path = Path(path)
            config_file = Path(f"{path}/{config_path}")

        with config_file.open("r") as f:
            self._config = yaml.safe_load(f)

        # robots.<name>.profile / mount: the robot comes from guide_motion's profile (robot_profile); an
        # entry with neither is a robot inside the scene USD and stays as written.
        if self._config.get("robots"):
            self._config["robots"] = {name: robot_profile.resolve(entry) for name, entry in self._config["robots"].items()}
        # dataset.camera_transition, checked here: a bad section fails the registration.
        self.camera_transition = camera_transition(self._config)
        # indicators, the same: a prim shown while a joint is past a position.
        self.indicators = indicators(self._config)
        # dataset.segmentation, the same: an unknown table, name or label, or a bad RGB.
        self.segmentation = segmentation_colors(self._config, self._path)

        self._get_usd_params(package_name)

        self._get_limits()
        self._get_origin()

        # Each instruction file is either the instruction list or the Replicator dialect
        # (spike: see types/randomization/replicator_guide.py). Replicator files parse into a
        # graph once the scene's USD is on the stage (build_replicator); their instruction
        # lists stay empty so the hooks and the executor see nothing to run.
        self.replicator_files: dict[str, Path] = {}
        self.replicator: dict[str, dict] = {}

        def instructions(phase: str, rel: str) -> list:
            file = Path(f"{path}/{rel}")
            if replicator_guide.is_replicator_yaml(file):
                self.replicator_files[phase] = file
                return []
            return self.parse_instruction(file)

        # Getting reset.yaml
        self.reset_instructions = instructions("reset", reset_path)

        # Getting randomize.yaml
        self.randomize_instructions = instructions("randomize", randomize_path)

        # config/scene.yaml, the scene recipe: create.* calls build_stage runs once at registration.
        recipe = Path(str(self._path)) / "config" / "scene.yaml"
        self.scene_recipe = recipe if recipe.is_file() else None
        if self.scene_recipe is not None:
            replicator_guide.check_scene_recipe(yaml.safe_load(recipe.read_text()) or {}, recipe)

        # At most one grid-enabled instruction per scene (raises on a second).
        self._grid = single_grid(self.randomize_instructions)

        # Getting success.yaml (a query; stays on the executor -- see docs/design)
        self.success_instructions = self.parse_instruction(Path(f"{path}/{success_path}"))

        # Single RNG authority for this scene: the ``master_seed`` argument if given
        # (SceneManager.add_scene passes none), else auto from system entropy --
        # captured + logged.
        self._seed_tree = SeedTree.create(master_seed)
        self._episode_index = 0
        self._last_context: Optional[SceneContext] = None
        self._logger.info(
            f"[SceneOrchestrator] scene {self._scene_id} master seed = {self._seed_tree.master}"
        )

        self.state = SceneState.IDLE

        # Get this scene's recorder from the separate RecorderServer process
        dataset_name = f"dataset_{self._sim_id}_{self._scene_id}"
        from guide_core.core.recorder_manager import RecorderServer

        # The scene module loads via spec_from_file_location as "scene", so
        # self.__class__.__module__ ("scene") is not the real package. The scene
        # directory name is the actual package (e.g. "block_bin").
        self._package_name = Path(str(self._path)).name or package_name

        try:
            client = RecorderServer.get_client()
            self.recorder = client.get_recorder(self._package_name, dataset_name, self._config)
            # Seed the metadata sidecar with run-level constants (master seed, ids,
            # and the zone-grid layout so a dataset is self-describing).
            try:
                run_meta = {
                    "master_seed": self._seed_tree.master,
                    "scene_id": self._scene_id,
                    "sim_id": self._sim_id,
                }
                if self._grid is not None:
                    g = self._grid
                    run_meta["grid"] = {
                        "region_low": [float(x) for x in g.low],
                        "region_high": [float(x) for x in g.high],
                        "resolution": g.resolution,
                        "ncols": g.ncols,
                        "nrows": g.nrows,
                        "num_zones": g.num_zones,
                    }
                run_meta["instance_colors"] = {k: list(v) for k, v in self.instance_colors.items()}
                if self.segmentation is not None:
                    run_meta["segmentation"] = self.instance_legend
                self.recorder.set_run_meta(run_meta)
            except Exception as e:
                self._logger.debug(f"Could not set run meta on recorder: {e}")
        except ConnectionRefusedError:
            self._logger.error(
                "RecorderServer not running! Ensure it was started in the Main Process."
            )
            self.recorder = None

    def _get_usd_params(self, package_name):
        usd_path = self._config["usd_path"]
        # 'package://<pkg>/<path>' loads another package's installed asset (the ROS
        # convention), so a task can reuse a scene without copying it.
        if usd_path.startswith("package://"):
            from ament_index_python.packages import get_package_share_directory

            pkg, _, rel = usd_path.removeprefix("package://").partition("/")
            self._usd_path = Path(get_package_share_directory(pkg)) / rel
        else:
            self._usd_path = self._path.joinpath(usd_path.lstrip("/"))

    def _get_limits(self):
        # limits: [[x_min, x_max], [y_min, y_max], [z_min, z_max]] around the origin
        limits = self._config.get("limits", None)

        assert limits is not None

        low, high = as_range(limits)
        # Creating bounding box; *n entries are distances on the negative side
        self.bounding_box = {
            "xp": float(high[0]),
            "xn": float(-low[0]),
            "yp": float(high[1]),
            "yn": float(-low[1]),
            "zp": float(high[2]),
            "zn": float(-low[2]),
        }

    def _get_origin(self):
        self.origin = self._config.get("origin", [0.0, 0.0, 0.0])

        assert self.origin is not None

    def _named_xform(self, robot_path: str, name: str | None):
        """XFormPrim view of the prim called `name` under `robot_path` (the robot prim itself
        for ""), or None (logged) if there is no such prim. None for a None name."""
        if name is None:
            return None
        import omni.usd
        from isaacsim.core.prims import XFormPrim
        from pxr import Usd

        stage = omni.usd.get_context().get_stage()
        path = f"{robot_path}/{name}" if name else robot_path
        if not stage.GetPrimAtPath(path).IsValid():
            root = stage.GetPrimAtPath(robot_path)
            prims = Usd.PrimRange(root) if root.IsValid() else []
            matches = [p for p in prims if p.GetName() == name]
            if not matches:
                self._logger.warning(f"No prim named '{name}' under '{robot_path}'")
                return None
            path = str(matches[0].GetPath())
        view = XFormPrim(prim_paths_expr=path, name=f"{path.replace('/', '_')}_view")
        view.initialize()
        self._logger.info(f"Created XFormPrim view for {path}")
        return view

    def create_robot_graphs(self):
        robot_list: List[Dict] = []
        for name, data in self._config.get("robots", {}).items():
            path = data["path"]
            assert path is not None
            default_joint_states = data["default_joint_states"]
            assert default_joint_states is not None
            robot_list.append(
                {
                    "namespace": f"/{name}",
                    "articulation_root": f"{path}",
                    "path": f"/{name}",
                    "default_joint_states": default_joint_states,
                    # Motion layer (S2b): "moveit" (the joint_command graph) or "oscbf"
                    "controller": data.get("controller", "moveit"),
                    "oscbf": data.get("oscbf", {}),
                }
            )
        return robot_list

    def create_camera_graphs(self):
        # ROS 2 camera publisher graphs are optional and OFF by default. Each one is a
        # second render product for a camera the recorder already renders, and it
        # publishes raw images every rendered frame: three 640x480 rgb8 streams at 60 Hz
        # is ~166 MB/s of reliable traffic over the localhost DDS transport, which both
        # doubles the renderer's per-frame work and starves small service replies
        # (e.g. PoseRequest). Dataset generation never reads them -- the recorder
        # captures GUIDE-side via render-product annotators.
        #
        # Turn them on only for inference, where a deployed policy does need live images
        # over ROS. Either switch does it, so an eval run does not have to edit the
        # task's YAML and a task that always needs them does not have to remember a
        # launch argument:
        #   ros2 launch guide_core bringup.launch.py camera_topics:=true
        #   publish_camera_topics: true   (task config/init.yaml)
        env_flag = os.environ.get("GUIDE_CAMERA_TOPICS", "")
        publish = bool(self._config.get("publish_camera_topics", False)) or (
            env_flag.strip().lower() in ("1", "true", "yes", "on")
        )

        if not publish:
            self._logger.info(
                "[SceneOrchestrator] publish_camera_topics=false: skipping ROS 2 camera "
                "publisher graphs (recorder still captures images via annotators)."
            )
            return []

        return self.resolve_cameras()

    #: Appended to a dataset feature key to keep a camera's depth stream apart from its
    #: own rgb stream. Only used when the camera publishes both -- see resolve_cameras.
    DEPTH_SUFFIX = "_depth"
    #: Same, for a camera's instance-segmentation stream.
    INSTANCE_SUFFIX = "_instance"
    #: Colour of each tracked object in the instance stream, in ``dataset.tracked_objects``
    #: order (tab10), unless ``dataset.segmentation`` gives it one; everything untracked is
    #: black (or the section's ``background``). The legend goes into guide_info.json.
    INSTANCE_PALETTE = [
        (31, 119, 180), (255, 127, 14), (44, 160, 44), (214, 39, 40), (148, 103, 189),
        (140, 86, 75), (227, 119, 194), (127, 127, 127), (188, 189, 34), (23, 190, 207),
    ]

    def resolve_cameras(self) -> List[Dict]:
        """The camera plan: one entry per configured camera, derived once from the config.

        Everything downstream reads this instead of walking ``config/init.yaml`` again --
        the recorder's render products and annotators, the dataset feature names, and the
        ROS 2 publisher graphs. Two of those three used to derive their own answer
        separately, which is how a camera could be recorded at one resolution and
        published at another.

        A camera carries up to three streams, ``rgb`` (default on), ``depth`` and
        ``instance`` (both default off). Only ``rgb`` reaches ROS 2; depth and instance
        segmentation are captured in-process by the render product's annotators and only
        ever land in the dataset. The rgb and depth feature names follow from the pair:

        ======  ======  ==============  ======================
        rgb     depth   rgb feature     depth feature
        ======  ======  ==============  ======================
        true    false   ``<key>``       --
        true    true    ``<key>``       ``<key>_depth``
        false   true    --              ``<key>``
        ======  ======  ==============  ======================

        ``instance`` follows the same rule: ``<key>_instance`` beside another stream,
        ``<key>`` alone. A camera whose only stream is depth keeps the plain key: the
        suffix is there to keep one camera's streams apart, not to label the modality.
        ``<key>`` is the ``dataset.images`` key rather than the camera name -- the two are
        free to differ, and a camera absent from ``dataset.images`` gets no features at
        all, because it is published for a live policy but never recorded.
        """
        # dataset.images is a list of single-entry dicts: {feature key: camera name}.
        feature_key: Dict[str, str] = {}
        for img_item in self._config.get("dataset", {}).get("images", []):
            for ds_key, cam_name in img_item.items():
                feature_key[cam_name] = ds_key

        encoding = self._config.get("camera_encoding", "rgb")

        cameras: List[Dict] = []
        for name, data in self._config.get("cameras", {}).items():
            path = data["path"]
            assert path is not None
            width = data["width"]
            assert width is not None
            height = data["height"]
            assert height is not None
            topic = data["topic"]
            assert topic is not None

            rgb = bool(data.get("rgb", True))
            depth = bool(data.get("depth", False))
            instance = bool(data.get("instance", False))
            if not (rgb or depth or instance):
                self._logger.warning(
                    f"[SceneOrchestrator] camera '{name}' has every stream off; "
                    f"skipping it entirely."
                )
                continue

            ds_key = feature_key.get(name)
            cameras.append(
                {
                    "name": f"{name}",
                    "camera_path": f"{path}",
                    "path": f"/{name}",
                    "width": width,
                    "height": height,
                    "frame": f"{name}",
                    "topic": f"{topic}",
                    "rgb": rgb,
                    "depth": depth,
                    "encoding": encoding,
                    # The topics publish at the rate the dataset was recorded at; the
                    # runtime turns it into a frame-skip count, since only it knows the
                    # render rate. See _set_publish_rate.
                    "fps": self.record_frequency,
                    "rgb_feature": ds_key if (rgb and ds_key) else None,
                    "depth_feature": (
                        (f"{ds_key}{self.DEPTH_SUFFIX}" if rgb else ds_key)
                        if (depth and ds_key)
                        else None
                    ),
                    "instance_feature": (
                        (f"{ds_key}{self.INSTANCE_SUFFIX}" if (rgb or depth) else ds_key)
                        if (instance and ds_key)
                        else None
                    ),
                }
            )
        return cameras

    def parse_instruction(self, path: Path):

        relative_path_keywords = ["prim_path", "articulation_root", "scope"]

        with path.open("r") as f:
            file = yaml.safe_load(f) or {}
        instructions = file.get("instructions") or []
        instruction_list = []
        for instruction in instructions:
            paths = PREDICATE_PATHS.get(instruction.get("cmd"), ())  # a success predicate's prim kwargs
            for key, value in instruction.get("kwargs", {}).items():
                if key in relative_path_keywords or key in paths:
                    if isinstance(value, list):
                        instruction["kwargs"][key] = [f"/Scene_{self._scene_id}{v}" for v in value]
                    else:
                        instruction["kwargs"][key] = f"/Scene_{self._scene_id}{value}"
                if key == "pose":
                    # The randomization spec (PoseDist) is owned by the
                    # randomization package; the Randomizer draws it in
                    # randomize(). We attach the spec to the instruction and put
                    # a concrete *base* Pose in kwargs for immediate execution.
                    instruction["pose_dist"] = pose_from_yaml(instruction["kwargs"]["pose"])
                    # Optional zone grid over the position range (grid_from_yaml
                    # returns None unless the position carries grid.enabled).
                    instruction["grid"] = grid_from_yaml(
                        (instruction["kwargs"]["pose"] or {}).get("position")
                    )

                    pose_spec = instruction["kwargs"]["pose"]
                    position_base = np.array(
                        (pose_spec.get("position") or {}).get("value", [0.0, 0.0, 0.0])
                    )
                    orientation_base = np.array(
                        (pose_spec.get("orientation") or {}).get("value", [0.0, 0.0, 0.0])
                    )
                    instruction["kwargs"][key] = Pose(
                        Point(position_base),
                        Rotation(R.from_euler("xyz", orientation_base, degrees=True)),
                    )
            instruction_list.append(instruction)

        assert instruction_list is not None

        return instruction_list

    @abstractmethod
    def reset_preprocess(self, instructions):
        raise NotImplementedError("Reset preprocess function is not implemented for this scene.")

    @abstractmethod
    def reset_postprocess(self, result):
        raise NotImplementedError("Reset postprocess function is not implemented for this scene.")

    @abstractmethod
    def randomize_preprocess(self, randomizer):
        raise NotImplementedError(
            "Randomize preprocess function is not implemented for this scene."
        )

    @abstractmethod
    def randomize_postprocess(self, result):
        raise NotImplementedError(
            "Randomize postprocess function is not implemented for this scene."
        )

    @abstractmethod
    def is_success_preprocess(self, instructions):
        raise NotImplementedError("Success preprocess function is not implemented for this scene.")

    @abstractmethod
    def is_success_postprocess(self, result):
        raise NotImplementedError("Success postprocess function is not implemented for this scene.")

    @abstractmethod
    def check_warmup(self):
        raise NotImplementedError("Check warmup function is not implemented for this scene.")

    def _recorded_annotators(self) -> Dict[str, Any]:
        return {
            **getattr(self, "rgb_annotators", {}),
            **getattr(self, "depth_annotators", {}),
            **getattr(self, "instance_annotators", {}),
        }


    def zone_target(self) -> Optional[str]:
        """Prim path to place in the requested zone (e.g. the selected target).

        Scenes with a zoned target (see docs/design/zoned-randomization.md) override
        this to return the scene-prefixed prim path chosen this episode (typically
        after ``randomize_preprocess`` picks it). Default: no zoned target.
        """
        return None

    def arrangement_values(self, arrangement: str) -> dict:
        """The values ``config/arrangements.yaml`` pins under ``arrangement``: {named distribution: value}.
        A task may override this to compute an arrangement instead of reading one."""
        if not arrangement or Path(arrangement).name != arrangement:
            raise ValueError(f"arrangement {arrangement!r} must be a plain id, a key of config/arrangements.yaml")
        path = Path(str(self._path)) / "config" / "arrangements.yaml"
        if not path.is_file():
            raise FileNotFoundError(f"no arrangement {arrangement!r}: {path} does not exist")
        doc = yaml.load(path.read_text(), Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))
        values = doc.get(arrangement) if isinstance(doc, dict) else None
        if not isinstance(values, dict) or not values:
            raise ValueError(f"{path} has no arrangement {arrangement!r}: a non-empty mapping {{named distribution: value}}")
        return values

    def randomize(self, *, seed=None, inject=None, zone=None, arrangement=None, zones=None) -> SceneContext:
        """Draw this episode's randomization deterministically and capture it.

        Order: the scene's discrete/selection draws (``randomize_preprocess``) run
        FIRST so the scene can declare the zone target (e.g. the color-picked block)
        before the pose draws that place it; then every randomize instruction's
        PoseDist is drawn into a concrete Pose (kwargs['pose']). ``zone`` (>=0)
        restricts the ``zone_target`` prim to that grid cell; ``zones`` ({object: zone}, -1 = anywhere)
        places each named object in its own cell instead (Replicator dialect); everything else is
        free. Each draw ``inject`` names takes its recorded value instead of the RNG's.
        A Replicator-dialect randomize file fires last, seeded with the same seed; its
        named samples are recorded as ``replicator/<name>``. ``inject`` does not replay
        them; ``arrangement`` (arrangement_values) pins them instead, a fixed start.
        """
        values = None
        if arrangement:
            if zone is not None or zones:
                raise ValueError(f"arrangement {arrangement!r} fixes the layout; a zone cannot be asked for too")
            if "randomize" not in self.replicator:
                raise ValueError("arrangements pin Replicator distributions; this task's randomize.yaml "
                                 "is not Replicator YAML")
            values = self.arrangement_values(arrangement)

        if seed is not None:
            rng, used = self._seed_tree.generator(int(seed))
        else:
            rng, used = self._seed_tree.generator(self._scene_id, self._episode_index)

        record = RandomizationRecord(seed=used)
        randomizer = Randomizer(rng, record, inject=inject)

        # Discrete/selection draws first -> the scene can declare its zone target.
        try:
            self.randomize_preprocess(randomizer)
        except NotImplementedError:
            pass

        draw_instructions(
            self.randomize_instructions,
            randomizer,
            self._pose_from_vec7,
            self._resolve_prims,
            zone=zone,
            zone_target=self.zone_target(),
        )

        if zones and "randomize" not in self.replicator:
            raise ValueError("per-object zones need a Replicator-dialect randomize.yaml with guide.zone")
        if "randomize" in self.replicator:
            samples = replicator_guide.fire(self.replicator["randomize"], used, zone, self.zone_target(),
                                            values=values, zones=zones)
            record.values.update({f"replicator/{k}": v for k, v in samples.items()})

        self._last_context = SceneContext(
            scene_id=self._scene_id,
            episode_index=self._episode_index,
            record=record,
            zone=zone,
            arrangement=arrangement or None,
            zones=dict(zones) if zones else None,
        )
        self._episode_index += 1
        return self._last_context

    def build_stage(self) -> None:
        """At registration, once the scene USD is referenced and placed: each profile robot at its
        mount with its wrist camera (robot_profile.mount), then config/scene.yaml
        (replicator_guide.run_scene_recipe). Waits for what they reference to load."""
        profiled = [r for r in (self._config.get("robots") or {}).values() if "profile" in r]
        if not profiled and self.scene_recipe is None:  # no omni import for legacy tasks
            return
        import omni.kit.app
        import omni.usd
        from isaacsim.core.utils.stage import is_stage_loading

        stage = omni.usd.get_context().get_stage()
        prefix = f"/Scene_{self._scene_id}"
        for robot in profiled:
            robot_profile.mount(stage, prefix, robot)
        if self.scene_recipe is not None:
            replicator_guide.run_scene_recipe(self.scene_recipe, prefix)
        app = omni.kit.app.get_app()
        app.update()
        while is_stage_loading():
            app.update()

    def build_replicator(self) -> None:
        """Parse every Replicator-dialect file once the scene's USD is on the stage."""
        for phase, file in self.replicator_files.items():
            self.replicator[phase] = replicator_guide.build(file, f"/Scene_{self._scene_id}")
        if "randomize" in self.replicator:
            self._grid = self.replicator["randomize"].get("grid")

    def reset_fire(self) -> None:
        """Run the Replicator reset file, if the task ships one."""
        if "reset" in self.replicator:
            replicator_guide.fire(self.replicator["reset"])

    @staticmethod
    def _pose_from_vec7(vec) -> Pose:
        v = np.asarray(vec, dtype=float).reshape(7)
        # vec is [x, y, z, w, x, y, z]; SciPy wants quat [x, y, z, w]
        return Pose(Point(v[:3]), Rotation(R.from_quat([v[4], v[5], v[6], v[3]])))

    def _resolve_prims(self, expr: str) -> list:
        """Concrete prim paths matching an Isaac prim-path pattern.

        Resolves with the SAME mechanism ``_cmd_set_local_poses`` uses —
        ``XFormPrim`` — so the set matches exactly what the command targets:
        only *xformable* prims (the object Xforms), NOT their meshes/materials.
        (``find_matching_prim_paths`` regex-matches every prim under the pattern,
        which both over-selects non-xformable prims and diverges from the command.)
        Sorted for a deterministic, reproducible draw order.
        """
        try:
            from isaacsim.core.prims import XFormPrim

            view = XFormPrim(prim_paths_expr=expr, reset_xform_properties=False)
            return sorted(str(p) for p in view.prim_paths)
        except Exception as e:
            self._logger.warning(f"Could not resolve prims for pattern '{expr}': {e}")
            return []

    def get_start_state(self) -> dict:
        """Per-robot starting joint configuration: ``{robot_name: {dof_name: value}}``.

        Read live from each robot's articulation view. The robot is not reset to a
        fixed home between episodes, so this captures the configuration the episode
        actually starts from.
        """
        state: dict = {}
        views = getattr(self, "robots_views", None) or {}
        for r_name, view in views.items():
            try:
                names = list(view.dof_names)
                pos = view.get_joint_positions()
                if hasattr(pos, "ndim") and pos.ndim > 1:
                    pos = pos[0]
                state[r_name] = {n: float(v) for n, v in zip(names, pos)}
            except Exception as e:
                self._logger.debug(f"Could not read start state for robot '{r_name}': {e}")
        return state

    def create_render_products(self, rep):
        self.rgb_annotators = {}
        self.depth_annotators = {}
        self.instance_annotators = {}
        self.render_products = []
        # Label the tracked prims before any annotator renders.
        self.apply_semantics()

        for camera in self.resolve_cameras():
            if not (camera["rgb_feature"] or camera["depth_feature"] or camera["instance_feature"]):
                continue  # published for a live policy, but not part of the dataset

            # One render product per camera, shared by its annotators: rgb and depth
            # come off the same RTX pass, so a depth camera costs no extra render.
            res = (camera["width"], camera["height"])
            rp = rep.create.render_product(f"/Scene_{self._scene_id}{camera['camera_path']}", res)
            self.render_products.append(rp)

            if camera["rgb_feature"]:
                annotator = rep.AnnotatorRegistry.get_annotator("rgb")
                annotator.attach([rp])
                self.rgb_annotators[camera["rgb_feature"]] = annotator

            if camera["depth_feature"]:
                # distance_to_image_plane, not distance_to_camera: the plane distance is
                # what a depth sensor reports and what a pinhole unprojection expects.
                annotator = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
                annotator.attach([rp])
                self.depth_annotators[camera["depth_feature"]] = annotator

            if camera["instance_feature"]:
                # Per-object masks of the tracked objects. Every tracked object carries
                # its own label (apply_semantics), so the label segmentation separates
                # exactly the tracked instances; record_step paints each label in a fixed
                # colour across frames, episodes and cameras. Not the instance AOVs: on
                # this scene (Isaac 6.0.1) both instance_segmentation_fast and
                # instance_id_segmentation_fast segfault in rtx.syntheticdata
                # (Sdf_PathNode::GetPathToken) as soon as a frame is rendered, gated or
                # not. This one works -- provided the render product is never gated
                # (SceneManager.gate_render keeps it on).
                # device="cuda": the ids stay a warp array on the render GPU and
                # colorize_instances copies them with that array's own device. The
                # default host copy goes through Warp's device numbering, which on a
                # two-GPU host is not Kit's, and fails (wp_memcpy_d2h invalid argument).
                annotator = rep.AnnotatorRegistry.get_annotator(
                    "semantic_segmentation", init_params={"colorize": False}, device="cuda"
                )
                annotator.attach([rp])
                self.instance_annotators[camera["instance_feature"]] = annotator

        self.setup_dataset()

    def set_render_products_enabled(self, enabled: bool) -> None:
        """Switch the recorder's camera render products on or off.

        Once created, a render product renders its camera every rendered frame for the
        life of the stage, whether or not anything reads it. Three 640x480 RTX passes
        per frame is most of this scene's frame budget, and the recorder consumes them
        ten times a second -- while idle, between episodes, and after a run has
        finished it consumes them not at all. So gate_render keeps them off except on
        the frame before a capture (SceneManager.step), while the runtime is not
        stepping, and for a scene with an instance stream, which renders every frame.

        Since f5048ea every scene with a render product records, so gate_render keeps its
        products on and this switch is effectively off in production.
        ponytail: gate only while the recorder is idle, if Isaac allows it without starving
        the annotators.

        Isaac's own code drives render products this way; see
        ``omni/replicator/core/scripts/annotators.py`` and
        ``isaacsim/replicator/nurec_utils/render.py``.
        """
        # Idempotent: gate_render calls this once per rendered frame and most frames
        # change nothing.
        if getattr(self, "_render_products_enabled", None) == enabled:
            return
        self._render_products_enabled = enabled

        for rp in getattr(self, "render_products", []):
            try:
                rp.hydra_texture.set_updates_enabled(enabled)
            except Exception as e:  # a render product destroyed with its stage
                self._logger.debug(f"Could not toggle render product updates: {e}")

    @property
    def record_frequency(self) -> float:
        """Hz at which the recorder captures and the ROS 2 camera topics publish.

        One key, ``dataset.fps``, drives all three of the rates that describe a
        dataset: the interval SceneManager samples on, the rate the camera topics are
        gated to, and the ``fps`` stamped into the dataset metadata. They used to be
        independent -- SceneManager read a ``getattr(scene, "record_frequency", 10)``
        that nothing in the repo ever assigned, the metadata said 30, and the topics
        published every rendered frame -- so the number a dataset reported was not the
        number it was recorded at. See ``scene_recorder.DEFAULT_FPS``.
        """
        return float(self._config.get("dataset", {}).get("fps", DEFAULT_FPS))

    def resolve_semantics(self) -> Dict[str, str]:
        """Identifier -> scene-scoped prim-path pattern, from ``dataset.tracked_objects``.

        These are the labels an instance-segmentation mask is keyed by. Each value is an
        Isaac prim-path pattern in the same syntax ``reset.yaml`` and ``randomize.yaml``
        use for ``prim_path`` -- written relative to the scene root, so one task config
        works whichever ``Scene_N`` it is instantiated into.

        A pattern may match several prims (``/blocks/*``), in which case they all carry
        the same identifier: the segmentation annotator still separates them as
        instances, it just reports them under one name. Give a prim its own key when it
        needs its own name.
        """
        tracked = self._config.get("dataset", {}).get("tracked_objects", {}) or {}
        return {str(label): f"/Scene_{self._scene_id}{expr}" for label, expr in tracked.items()}

    @property
    def instance_colors(self) -> Dict[str, tuple]:
        """Tracked-object label -> RGB in the instance stream: tab10 in config order, except
        where ``dataset.segmentation.colors`` gives the label its own colour."""
        labels = list(self.resolve_semantics())
        palette = self.INSTANCE_PALETTE
        colors = {label: palette[i % len(palette)] for i, label in enumerate(labels)}
        for label, entry in (self.segmentation or {"colors": {}})["colors"].items():
            colors[label] = tuple(entry["rgb"])
        return colors

    @property
    def instance_legend(self) -> Optional[dict]:
        """guide_info.json's record of ``dataset.segmentation`` (None without it): the
        background and, per tracked object, its prim path, colour source (``<table>:<name>``,
        the ``[r, g, b]`` given, or ``tab10`` for a label the section leaves out) and RGB."""
        if self.segmentation is None:
            return None
        tracked = self._config["dataset"].get("tracked_objects") or {}
        given = self.segmentation["colors"]
        return {
            "background": self.segmentation["background"],
            "colors": {
                label: {
                    "path": tracked[label],
                    "source": given.get(label, {"source": "tab10"})["source"],
                    "rgb": list(color),
                }
                for label, color in self.instance_colors.items()
            },
        }

    def colorize_instances(self, data: dict) -> np.ndarray:
        """Paint a semantic_segmentation frame: each tracked object in its colour,
        everything else black (or ``dataset.segmentation.background``).

        ``idToLabels`` maps each id to its labels, e.g. {"class": "red_block"}; labels a
        prim inherits arrive comma-joined ("robot, camera"), so any part naming a
        tracked object claims the id. One lookup-table pass per frame.
        """
        ids = data["data"]
        ids = ids.numpy() if hasattr(ids, "numpy") else np.asarray(ids)  # warp array on GPU
        ids = ids.reshape(ids.shape[:2])
        colors = self.instance_colors
        background = (self.segmentation or {}).get("background", (0, 0, 0))
        lut = np.full((int(ids.max()) + 1 if ids.size else 1, 3), background, np.uint8)
        for label_id, labels in data.get("info", {}).get("idToLabels", {}).items():
            names = labels.get("class", "") if isinstance(labels, dict) else labels
            parts = [p.strip() for p in str(names).split(",")]
            label = next((p for p in parts if p in colors), None)
            if label is not None and int(label_id) < len(lut):
                lut[int(label_id)] = colors[label]
        return lut[ids]

    def apply_semantics(self) -> Dict[str, list]:
        """Stamp the configured identifiers onto the stage. Returns {label: [prim paths]}.

        A prim carrying no label is invisible to the instance-segmentation annotator, so
        this is what makes a mask addressable by name instead of by whatever id the
        renderer happened to hand out. Labels go on the ``class`` taxonomy, which is the
        one the segmentation annotators read, and USD resolves them down to descendants
        -- so labelling an asset's root Xform covers its meshes.

        Applied once, when the scene is prepared: it needs the stage populated, and
        ``_resolve_prims`` needs the simulation backend up.
        """
        from isaacsim.core.experimental.utils.semantics import add_labels

        labelled: Dict[str, list] = {}
        for label, expr in self.resolve_semantics().items():
            paths = self._resolve_prims(expr)
            if not paths:
                self._logger.warning(
                    f"[SceneOrchestrator] semantics: '{expr}' matched no prims, so "
                    f"nothing in the scene will carry the identifier '{label}'."
                )
                continue
            for path in paths:
                try:
                    add_labels(path, labels=[label])
                except Exception as e:
                    self._logger.warning(f"Could not label '{path}' as '{label}': {e}")
                    continue
                labelled.setdefault(label, []).append(path)

        if labelled:
            self._logger.info(
                f"[SceneOrchestrator] semantic identifiers: "
                f"{ {k: len(v) for k, v in labelled.items()} }"
            )
        return labelled

    def setup_dataset(self):
        # Deferred import: Isaac Sim extension modules only become importable
        # after SimulationApp has started and enabled the extension.
        from isaacsim.core.prims import SingleArticulation

        self.robots_views = {}
        self.ee_views = {}
        self.base_views = {}
        self.obs_masks = {}  # robot_name -> attr -> { 'indices': [], 'keys': [] }
        self.act_masks = {}  # robot_name -> attr -> { 'indices': [], 'keys': [] }

        dataset_cfg = self._config.get("dataset", {})
        obs_cfg = dataset_cfg.get("observations", [])
        act_cfg = dataset_cfg.get("action", [])

        def parse_mapping(cfg_list):
            mapping = {}
            for item in cfg_list:
                for ds_key, target in item.items():
                    if bare(ds_key) in CARTESIAN:
                        continue
                    parts = target.split(".")
                    if len(parts) >= 3:
                        r_name = parts[0]
                        attr = parts[-1]
                        j_name = ".".join(parts[1:-1])
                        mapping[ds_key] = (r_name, j_name, attr)
            return mapping

        obs_mapping = parse_mapping(obs_cfg)
        act_mapping = parse_mapping(act_cfg)

        required_robots = {r for r, _, _ in obs_mapping.values()}
        prim_paths = {}
        # Create views for robots strictly found in config using SingleArticulation
        for r_name in required_robots:
            if r_name in self._config.get("robots", {}):
                robot_cfg = self._config["robots"][r_name]
                robot_path = robot_cfg.get("path", f"/{r_name}")
                prim_path = f"/Scene_{self._scene_id}{robot_path}"
                try:
                    view = SingleArticulation(
                        prim_path=prim_path, name=f"{r_name}_view_{self._scene_id}"
                    )
                except TypeError:
                    view = SingleArticulation(
                        prim_paths_expr=prim_path, name=f"{r_name}_view_{self._scene_id}"
                    )
                if not view.handles_initialized:
                    view.initialize()
                self.robots_views[r_name] = view
                prim_paths[r_name] = prim_path
                self._logger.info(f"Robot view '{r_name}': dof_names={view.dof_names}")

                # The end effector, and the base its pose is recorded in (base_name; the
                # robot prim itself when unset), each as an XFormPrim view.
                ee_view = self._named_xform(prim_path, robot_cfg.get("end_effector_name"))
                if ee_view is not None:
                    self.ee_views[r_name] = ee_view
                    self.base_views[r_name] = self._named_xform(
                        prim_path, robot_cfg.get("base_name")
                    ) or self._named_xform(prim_path, "")

        def find_dof_index(dof_names, j_name):
            """Find DOF index by exact match or suffix match (e.g. 'joint1' matches 'fr3_joint1')."""
            if j_name in dof_names:
                return dof_names.index(j_name)
            for idx, dof in enumerate(dof_names):
                if dof.endswith(j_name):
                    return idx
            return None

        def build_mask(mapping, mask_dict):
            for ds_key, (r_name, j_name, attr) in mapping.items():
                target_robot = r_name
                if target_robot not in self.robots_views:
                    # the robot that has the joint; with several, the config must say which
                    owners = [n for n, rv in self.robots_views.items() if find_dof_index(rv.dof_names, j_name) is not None]
                    if len(owners) > 1:
                        raise ValueError(f"{ds_key}: joint {j_name} is in {sorted(owners)}; name the robot")
                    target_robot = owners[0] if owners else target_robot

                if target_robot in self.robots_views:
                    dof_names = self.robots_views[target_robot].dof_names
                    dof_idx = find_dof_index(dof_names, j_name)
                    if dof_idx is not None:
                        if target_robot not in mask_dict:
                            mask_dict[target_robot] = {}
                        if attr not in mask_dict[target_robot]:
                            mask_dict[target_robot][attr] = {"indices": [], "keys": []}

                        mask_dict[target_robot][attr]["indices"].append(dof_idx)
                        mask_dict[target_robot][attr]["keys"].append(ds_key)
                    else:
                        self._logger.warning(
                            f"Joint '{j_name}' not found in dof_names of robot '{target_robot}'. Available: {dof_names}"
                        )
                else:
                    self._logger.warning(
                        f"Robot '{target_robot}' not found in robots_views for ds_key='{ds_key}'"
                    )

        build_mask(obs_mapping, self.obs_masks)
        build_mask(act_mapping, self.act_masks)
        self._logger.info(f"obs_masks: {self.obs_masks}")
        self._logger.info(f"act_masks: {self.act_masks}")

        # Joint keys of prismatic joints (the PSM's insertion) are in m, m/s and N in the dataset's info.
        import omni.usd
        from pxr import Usd, UsdPhysics

        stage = omni.usd.get_context().get_stage()
        prismatic = set()
        for masks in (self.obs_masks, self.act_masks):
            for r_name, attrs in masks.items():
                slide = {p.GetName() for p in Usd.PrimRange(stage.GetPrimAtPath(prim_paths[r_name])) if p.IsA(UsdPhysics.PrismaticJoint)}
                dofs = self.robots_views[r_name].dof_names
                prismatic |= {k for m in attrs.values() for i, k in zip(m["indices"], m["keys"]) if dofs[i] in slide}
        if getattr(self, "recorder", None) is not None:
            try:
                self.recorder.set_prismatic(sorted(prismatic))
            except Exception as e:  # an adopted recorder server started by an older GUIDE has no set_prismatic
                self._logger.warning(f"prismatic joint units not passed to the recorder: {e}")

        check_layout(dataset_cfg)
        twist, wrench = listed(dataset_cfg, TWIST), listed(dataset_cfg, WRENCH)
        if (twist or wrench) and len(cartesian_robots(dataset_cfg)) > 1:
            raise ValueError("dataset vx..wz / fx..tz keys record one robot; dataset.cartesian_robots lists several")
        self._extras = self._setup_extras(dataset_cfg, bool(twist), bool(wrench)) if twist or wrench else None
        if self._extras:
            # the keys each of observation.state and action takes from this tick's extras
            self._extras.update(obs=listed({"observations": obs_cfg}, TWIST + WRENCH), act=listed({"action": act_cfg}, TWIST + WRENCH))

    def _setup_extras(self, dataset_cfg: dict, twist: bool, wrench: bool) -> dict:
        """The readers behind the vx..wz / fx..tz keys (extra_features.py): the robot they read,
        guide_motion's model of it, and, for the wrench, the hand link and the bodies below it."""
        from guide_motion.model import Model

        r = (cartesian_robots(dataset_cfg) or [next(iter(self.ee_views), None)])[0]
        if r not in self.robots_views or r not in self.ee_views:
            raise ValueError(f"dataset vx..wz / fx..tz keys: robot {r!r} has no articulation view and end_effector_name")
        cfg = self._config["robots"][r]
        model = Model.load((cfg.get("oscbf") or {}).get("robot") or cfg.get("profile") or "fr3")
        view = self.robots_views[r]
        ex = {"robot": r, "model": model, "arm": [view.dof_names.index(j) for j in model.arm_joints], "twist": twist}
        if wrench:
            from isaacsim.core.experimental.prims import Articulation

            prefix = model.arm_joints[0].rsplit("_joint", 1)[0]
            path = f"/Scene_{self._scene_id}{cfg.get('path', f'/{r}')}"
            art = Articulation(path)
            names = list(art.link_names)
            hand = cfg["end_effector_name"].removesuffix("_tcp")
            if hand not in names:
                raise ValueError(f"dataset fx..tz keys: no link {hand!r} in {path}; links: {names}")
            # the hand and everything below it: every link but the arm's own chain
            below = [n for n in names if n not in {f"{prefix}_link{i}" for i in range(8)}]
            idx = art.get_link_indices(below).numpy().astype(int).reshape(-1).tolist()
            ex.update(
                art=art, path=path, hand=names.index(hand), hand_i=below.index(hand), link_idx=idx,
                mass=art.get_link_masses(link_indices=idx).numpy()[0],
                com=art.get_link_coms(link_indices=idx)[0].numpy()[0],
            )
            self._logger.info(f"tcp wrench: joint force at {hand}, tare from {below}, {ex['mass'].sum():.3f} kg")
        return ex

    def _record_extras(self) -> dict:
        """This tick's TCP twist (vx..wz) and wrench (fx..tz), by key; only those the config lists are computed."""
        ex = self._extras
        view, out = self.robots_views[ex["robot"]], {}
        flat = lambda v: np.asarray(v, float).reshape(-1)  # noqa: E731
        if ex["twist"]:
            q = flat(view.get_joint_positions(joint_indices=ex["arm"]))
            qd = flat(view.get_joint_velocities(joint_indices=ex["arm"]))
            out.update(zip(TWIST, ex["model"].tcp_twist(q, qd)))
        if "art" in ex:
            art = ex["art"]
            if not art.is_physics_tensor_entity_valid():  # physics was stopped and replayed: rebuild the view
                from isaacsim.core.experimental.prims import Articulation

                art = ex["art"] = Articulation(ex["path"])
            f, tau = (flat(a.numpy()[0, 0]) for a in art.get_link_incoming_joint_force(link_indices=[ex["hand"]]))
            world = lambda v: tuple(np.asarray(x, float).reshape(-1) for x in v.get_world_poses())  # noqa: E731
            # link poses from the physics tensor, the same step as the force. ponytail: the experimental
            # Articulation (6.0.1) has no get_link_poses, so read the tensor view under it (x y z qx qy qz qw).
            tf = art._physics_articulation_view.get_link_transforms().numpy().reshape(-1, 7)[ex["link_idx"]].astype(float)
            poses = [(t[:3], np.r_[t[6], t[3:6]]) for t in tf]  # quaternion to wxyz
            rots = [R.from_quat(q, scalar_first=True) for _, q in poses]
            coms = np.array([p + r.apply(c) for (p, _), r, c in zip(poses, rots, ex["com"])])
            m = ex["mass"]
            wrench = tcp_wrench(
                f, tau, rots[ex["hand_i"]].as_matrix(), poses[ex["hand_i"]][0], world(self.ee_views[ex["robot"]])[0],
                R.from_quat(world(self.ee_views[ex["robot"]])[1], scalar_first=True).as_matrix(),
                m.sum(), (m[:, None] * coms).sum(0) / m.sum(),
            )
            out.update(zip(WRENCH, wrench))
        return {k: float(v) for k, v in out.items()}

    def record_step(self, current_step: int):
        # The cartesian robots (dataset.cartesian_robots, else the first with an end effector) and their
        # pose keys: x .. rz for one robot, <robot>.x .. for each of several.
        dataset_cfg = self._config.get("dataset", {})
        robots = cartesian_robots(dataset_cfg) or list(getattr(self, "ee_views", {}))[:1]
        poses = pose_names(robots)
        observation = dict.fromkeys([k for ks in poses.values() for k in ks] or POSE, 0.0)
        action = dict.fromkeys(observation, 0.0)

        # ~~~~~~~~~~~~~~ Observations ~~~~~~~~~~~~~ #
        # Images
        if hasattr(self, "rgb_annotators"):
            for ds_key, annotator in self.rgb_annotators.items():
                data = annotator.get_data()
                if data is not None and getattr(data, "size", 0):
                    # Isaac Sim annotators return RGBA (4 channels), strip alpha for RGB
                    if data.ndim == 3 and data.shape[2] == 4:
                        data = data[:, :, :3]
                    observation[ds_key] = data

        if hasattr(self, "depth_annotators"):
            for ds_key, annotator in self.depth_annotators.items():
                data = annotator.get_data()
                if data is not None and getattr(data, "size", 0):
                    observation[ds_key] = depth_to_uint16_mm(data)

        for ds_key, annotator in getattr(self, "instance_annotators", {}).items():
            data = annotator.get_data()
            if data is not None and getattr(data.get("data"), "size", 0):
                observation[ds_key] = self.colorize_instances(data)

        # A frame missing a stream is dropped, not recorded: the recorder builds the
        # dataset's features from the first frame and every later one must match them.
        missing = [k for k in self._recorded_annotators() if k not in observation]
        if missing:
            self._logger.warning(f"[SceneOrchestrator] dropping frame, no data yet for {missing}")
            return None

        # The episode's first frame is the camera transition's t = 0; its frames carry its label.
        transition = getattr(self, "_transition", None)
        if transition is not None and transition["start"] is None:
            transition["start"] = current_step

        # Joint states
        measured = {}  # (robot, attr, dof index) -> value of this frame's read; the action's .vel / .eff copy it
        if hasattr(self, "obs_masks"):
            for r_name, attr_masks in self.obs_masks.items():
                view = self.robots_views[r_name]
                for attr, mask in attr_masks.items():
                    joint_indices = mask["indices"]
                    if attr == "pos":
                        vals = view.get_joint_positions(joint_indices=joint_indices)
                    elif attr == "vel":
                        vals = view.get_joint_velocities(joint_indices=joint_indices)
                    elif attr == "acc":
                        vals = view.get_joint_accelerations(joint_indices=joint_indices)
                    elif attr == "eff":
                        vals = view.get_measured_joint_efforts(joint_indices=joint_indices)  # SingleArticulation has no get_joint_efforts
                    else:
                        continue

                    if vals is not None:
                        if hasattr(vals, "ndim") and vals.ndim > 1:
                            vals = vals[0]
                        elif not hasattr(vals, "__iter__"):
                            vals = [vals]
                        for val, key, i in zip(vals, mask["keys"], joint_indices):
                            observation[key] = float(val)
                            measured[(r_name, attr, i)] = float(val)

        # ~~~~~~~~~~~~~~~~ Actions ~~~~~~~~~~~~~~~~ #
        if hasattr(self, "act_masks"):
            for r_name, attr_masks in self.act_masks.items():
                view = self.robots_views[r_name]
                for attr, mask in attr_masks.items():
                    joint_indices = mask["indices"]

                    vals = None
                    # .vel and .eff copy the measured value, as x y z rx ry rz copy the measured delta below
                    if attr in ("vel", "eff"):
                        # the observation's read of this frame, not a second Isaac call; only a joint it did not list is read here
                        new = [i for i in joint_indices if (r_name, attr, i) not in measured]
                        if new:
                            got = (view.get_joint_velocities if attr == "vel" else view.get_measured_joint_efforts)(joint_indices=new)
                            got = np.asarray(got, dtype=float).reshape(-1)
                            measured.update({(r_name, attr, i): float(v) for i, v in zip(new, got)})
                        vals = [measured[(r_name, attr, i)] for i in joint_indices]
                    elif hasattr(view, "get_applied_action"):
                        action_obj = view.get_applied_action()
                        if action_obj is not None:
                            if attr == "pos":
                                vals = action_obj.joint_positions

                            if vals is not None:
                                vals = np.asarray(vals)
                                if joint_indices is not None and len(joint_indices) > 0:
                                    vals = vals[joint_indices]

                    if vals is not None:
                        if hasattr(vals, "ndim") and vals.ndim > 1:
                            vals = vals[0]
                        elif not hasattr(vals, "__iter__"):
                            vals = [vals]
                        host = getattr(self, "motion_hosts", {}).get(r_name)
                        if attr == "pos" and joint_indices and host is not None and host.joint_target is not None:
                            # An OSCBF arm runs on efforts: its position drives keep the home targets, so the
                            # action is the posture the controller tracks (the fingers stay on their drives).
                            planned = dict(zip(host.model.arm_joints, host.joint_target))
                            vals = [planned.get(view.dof_names[i], v) for i, v in zip(joint_indices, vals)]
                        for val, key in zip(vals, mask["keys"]):
                            action[key] = float(val)

        # Cartesian Pose Delta from End Effector View, per cartesian robot
        dart = {}
        last = getattr(self, "_last_recorded_obs_pose", None) or {}  # robot -> (position, rotation) of its last frame
        for cartesian_robot in robots:
            ee_view = getattr(self, "ee_views", {}).get(cartesian_robot)
            if ee_view is None:
                continue
            # Get world pose of the end effector directly
            curr_pos, curr_rot = ee_view.get_world_poses()
            if curr_pos is None:
                continue
            if curr_pos.ndim > 1:
                curr_pos = curr_pos[0]
                curr_rot = curr_rot[0]

            # In the robot's base frame, wherever the scene or the robot sits in the
            # world (Isaac quaternions are [w, x, y, z]).
            base_pos, base_rot = self.base_views[cartesian_robot].get_world_poses()
            r_base = R.from_quat(np.asarray(base_rot).reshape(-1, 4)[0], scalar_first=True)
            curr_pos = r_base.inv().apply(np.asarray(curr_pos, float) - np.ravel(base_pos))
            r_curr = r_base.inv() * R.from_quat(curr_rot, scalar_first=True)
            abs_rotvec = r_curr.as_rotvec()

            # Calculate deltas based on last recorded data; for the first frame, delta is zero
            if cartesian_robot not in last:
                obs_delta_pos = np.zeros(3)
                obs_delta_rotvec = np.zeros(3)
            else:
                last_curr_pos, r_last_curr = last[cartesian_robot]
                # Observation Delta (current - last_current)
                obs_delta_pos = curr_pos - last_curr_pos
                obs_delta_rotvec = (r_curr * r_last_curr.inv()).as_rotvec()

            # Store current for the next step
            last[cartesian_robot] = (curr_pos.copy(), r_curr)

            # The absolute pose into the observation; the executed delta into the action. With an
            # OSCBF host's clean target (`dart` below) the recorder replaces it by the DART label c[t+1] (-) s[t].
            keys = poses[cartesian_robot]
            observation.update(zip(keys, map(float, [*curr_pos, *abs_rotvec])))
            action.update(zip(keys, map(float, [*obs_delta_pos, *obs_delta_rotvec])))

            # DART's label needs the unperturbed target the OSCBF host tracks now (the recorder
            # pairs the next frame's with this frame's pose); both in the robot base frame.
            host = getattr(self, "motion_hosts", {}).get(cartesian_robot)
            if host is not None and host.clean_target is not None:
                dart[cartesian_robot] = {
                    "clean": [*map(float, host.clean_target), *map(float, R.from_matrix(host.clean_rotation).as_rotvec())],
                    "measured": [*map(float, curr_pos), *map(float, abs_rotvec)]}
        self._last_recorded_obs_pose = last
        if len(robots) > 1:  # per robot: its joints .pos .vel .eff, then its TCP pose
            observation = per_robot(observation, robots, getattr(self, "obs_masks", {}), poses)
            action = per_robot(action, robots, getattr(self, "act_masks", {}), poses)

        ex = getattr(self, "_extras", None)
        if ex:
            extras = self._record_extras()
            observation.update({k: extras[k] for k in ex["obs"]})
            action.update({k: extras[k] for k in ex["act"]})
        # Events set since the last frame go on this one (under the scene lock, like the prompts).
        # ponytail: a frame dropped on a full recorder queue drops its events too.
        events, self.events = getattr(self, "events", []), []
        return {
            "timestamp": current_step,
            "events": events,
            "intervention": getattr(self, "intervention", False),
            "observation": observation,
            "action": action,
            # The frame's LeRobot task is the GUIDE-EX task under way; a tree that announces
            # no task (block_bin) leaves the scene's own prompt. The procedure and the subtask
            # go in as language prompts; a camera transition's frames carry its label as subtask.
            # One robot: its {"clean", "measured"}; several: robot -> that, keyed like the pose keys' prefix.
            "dart": (dart if len(robots) > 1 else next(iter(dart.values()))) if dart else None,
            "task": self.prompts["task"] or self.task,
            "prompts": {
                "procedure": self.task,
                "subtask": (
                    self.camera_transition["label"] if transition is not None
                    else self.prompts["subtask"]
                ),
            },
        }

    def clear_recording_history(self):
        self._last_recorded_obs_pose = None

    # ---- camera transition: main thread only (SceneManager.step's physics callback) ----

    def check_camera_transition(self) -> None:
        """At registration, once the scene's USD is on the stage: every camera the transition
        moves has the xformOp:translate and xformOp:orient it is moved by. A ValueError here
        fails the registration, so the physics step that opens an episode never raises."""
        import omni.usd

        self._transition_ops(omni.usd.get_context().get_stage())

    def _transition_ops(self, stage) -> list:
        """(prim, [translate op, orient op]) of every camera but ``from``; a ValueError naming
        the first camera without a prim or without either op."""
        moved = []
        for name, data in self._config["cameras"].items():
            prim = stage.GetPrimAtPath(f"/Scene_{self._scene_id}{data['path']}")
            if not prim:
                raise ValueError(f"camera_transition: camera '{name}' has no prim at {prim.GetPath()}")
            if name == self.camera_transition["from"]:
                continue
            ops = [prim.GetAttribute("xformOp:translate"), prim.GetAttribute("xformOp:orient")]
            if not all(ops):
                raise ValueError(f"camera_transition: camera '{name}' ({prim.GetPath()}) has no "
                                 f"xformOp:translate and xformOp:orient to move it by")
            moved.append((prim, ops))
        return moved

    def begin_camera_transition(self) -> None:
        """As an episode opens, every camera but ``from`` jumps onto ``from``'s world pose.

        Its own pose (its authored local transform, under its parent as the parent stands)
        stays the target; the authored translate/orient values are kept and put back as
        they were at the end. Until the episode's first frame, which is t = 0, the cameras
        stay on ``from`` (step_camera_transition)."""
        import omni.usd
        from pxr import UsdGeom

        self.end_camera_transition()  # a camera still on its way has no mount to keep
        stage = omni.usd.get_context().get_stage()
        cameras, source = self._config["cameras"], self.camera_transition["from"]
        moved = [
            (prim, ops, [op.Get() for op in ops], UsdGeom.Xformable(prim).GetLocalTransformation())
            for prim, ops in self._transition_ops(stage)  # checked at registration
        ]
        self._transition = {
            "from": stage.GetPrimAtPath(f"/Scene_{self._scene_id}{cameras[source]['path']}"),
            "cameras": moved,
            "start": None,  # the physics step of the episode's first frame (record_step)
        }
        self._place_cameras(0.0)
        self._logger.info(
            f"[SceneOrchestrator] camera transition: {[str(c[0].GetPath()) for c in moved]} from "
            f"'{source}' onto their mounts over {self.camera_transition['duration']} s"
        )

    def step_camera_transition(self, step: int, hz: float) -> None:
        """Each physics step of a recording and its warm-up: the cameras on ``from`` until
        the episode's first frame, then ``(step - frame 0's step) / hz`` s into the transition,
        and back on their mounts once ``duration`` has passed."""
        transition = self._transition
        if transition is None:
            return
        if transition["start"] is None:  # under their parents as they stand: the arm may drift
            self._place_cameras(0.0)
            return
        t = (step - transition["start"]) / hz
        if t >= self.camera_transition["duration"]:
            self.end_camera_transition()
        else:
            self._place_cameras(t / self.camera_transition["duration"])

    def end_camera_transition(self) -> None:
        """Every moved camera back on its mount, its authored translate/orient values as is."""
        if self._transition is None:
            return
        for _prim, ops, mount, _local in self._transition["cameras"]:
            for op, value in zip(ops, mount):
                op.Set(value)
        self._transition = None

    def update_indicators(self) -> None:
        """Each indicator's prim visible while its joint is >= ``above``, else invisible; USD is
        written on a change only. Runs in the physics callback, so it never raises: an indicator that
        fails (no prim, no articulation, unreadable joint) is logged once and switched off."""
        import omni.usd
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.simulation_manager import SimulationManager
        from pxr import UsdGeom

        from guide_core.types.randomization import fixtures

        if SimulationManager.get_physics_sim_view() is None:  # just registered, physics not up: next time
            return
        stage = omni.usd.get_context().get_stage()
        for i, ind in enumerate(self.indicators):
            if ind.get("dead"):
                continue
            try:
                if "view" not in ind:  # lazily, once physics is up: initialize() needs its sim view
                    prim = stage.GetPrimAtPath(f"/Scene_{self._scene_id}{ind['joint']}")
                    root = fixtures.articulation_root(prim) if prim.IsValid() else None
                    if root is None or not stage.GetPrimAtPath(f"/Scene_{self._scene_id}{ind['prim']}").IsValid():
                        raise ValueError(f"{ind['joint']} is not a joint of an articulation, or {ind['prim']} is no prim")
                    view = SingleArticulation(prim_path=str(root.GetPath()), name=f"indicator_{self._scene_id}_{i}")
                    view.initialize()
                    ind["dof"] = list(view.dof_names).index(prim.GetName())
                    ind["view"], ind["shown"] = view, None
                q = ind["view"].get_joint_positions()
                if q is None:  # view not (or no longer) valid, e.g. physics restarted: rebuild it next time
                    del ind["view"]
                    continue
                shown = bool(np.ravel(q)[ind["dof"]] >= ind["above"])
                if shown != ind["shown"]:
                    imageable = UsdGeom.Imageable(stage.GetPrimAtPath(f"/Scene_{self._scene_id}{ind['prim']}"))
                    imageable.MakeVisible() if shown else imageable.MakeInvisible()
                    ind["shown"] = shown
            except Exception as e:
                ind["dead"] = True
                self._logger.error(f"indicator {ind['prim']} off: {e!r}")

    def _place_cameras(self, u: float) -> None:
        """Each moved camera at fraction ``u`` of its eased way from ``from`` to its mount,
        written as the local pose that puts it there under its parent's current pose."""
        from pxr import Usd, UsdGeom

        def world(prim):
            return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

        p0, q0 = _pose(world(self._transition["from"]))
        ways = self._transition.setdefault("ways", {})  # each camera's first turn: its side is kept
        for prim, (translate, orient), mount, local in self._transition["cameras"]:
            parent = world(prim.GetParent())
            p, q, ways[prim] = eased_pose(p0, q0, *_pose(local * parent), u, ways.get(prim))
            position = np.linalg.solve(np.array(parent).T, [*p, 1.0])[:3]
            turn = R.from_quat(_pose(parent)[1], scalar_first=True)
            rotation = turn.inv() * R.from_quat(q, scalar_first=True)
            translate.Set(type(mount[0])(*position))
            orient.Set(type(mount[1])(*rotation.as_quat(scalar_first=True)))
