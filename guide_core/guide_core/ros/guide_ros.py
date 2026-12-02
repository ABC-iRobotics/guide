from __future__ import annotations

# Before rclpy: its cyclonedds loads the system libcrypto (OpenSSL 3.0), after which the pixi
# python's _ssl (needs OPENSSL_3.3.0) can't load, and with it huggingface_hub, LeRobotDataset in
# the forked recorder and Kit's registry client. Loaded first, the pixi OpenSSL serves them all.
import ssl  # noqa: F401  isort: skip
import argparse
import json
import re
import signal
import traceback
from threading import Lock, Thread
from typing import Optional

import rclpy
import rclpy.logging


class _RosLoggerAdapter:
    """Make GUIDE's Python-logging-style calls safe on ROS 2 Jazzy's rclpy logger.

    Jazzy's rclpy logger requires a **string** message and rejects unknown
    keyword arguments. GUIDE (written for older rclpy) passes exception objects
    (``logger.error(e)``) and Python-logging kwargs (``exc_info=True``), which
    raise ``TypeError`` on Jazzy — turning a simple error into a crash cascade.
    This wrapper coerces the message to ``str`` and drops unsupported kwargs.
    """

    _ALLOWED = {"throttle_duration_sec", "throttle_time_source_type", "skip_first", "once"}

    def __init__(self, logger) -> None:
        self._logger = logger

    def _kw(self, kwargs: dict) -> dict:
        return {k: v for k, v in kwargs.items() if k in self._ALLOWED}

    def debug(self, msg, **kw) -> None:
        self._logger.debug(str(msg), **self._kw(kw))

    def info(self, msg, **kw) -> None:
        self._logger.info(str(msg), **self._kw(kw))

    def warning(self, msg, **kw) -> None:
        self._logger.warning(str(msg), **self._kw(kw))

    warn = warning

    def error(self, msg, **kw) -> None:
        self._logger.error(str(msg), **self._kw(kw))

    def fatal(self, msg, **kw) -> None:
        self._logger.fatal(str(msg), **self._kw(kw))

    critical = fatal

    def __getattr__(self, name):
        # Delegate anything else (e.g. set_level, get_child) to the real logger.
        return getattr(self._logger, name)
import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from std_srvs.srv import Trigger

from guide_core.core.guide_simulator import GUIDESimulator
from guide_core.core.recorder_manager import RecorderServer
from guide_core.ros.task_bringup import TaskBringup
from guide_core.types.geometry import Pose
from guide_motion.targets import JOINTS, POSE, TWIST, Target
from guide_msgs.msg import MotionTarget
from guide_msgs.srv import Attribute, CheckSuccess, Collision, FinalizeRecording
from guide_msgs.srv import Pose as PoseSrv
from guide_msgs.srv import (
    PauseRecording,
    Randomize,
    RegisterScene,
    SetPrompt,
    StartRecording,
    StopRecording,
)

# Writing a long dataset's videos takes minutes; past this, finalize reports a stuck recorder.
FINALIZE_TIMEOUT_S = 600.0


class GUIDEROS2Interface(Node):
    def __init__(
        self,
        backend: GUIDESimulator,
        node_name: Optional[str],
        namespace: Optional[str],
        tasks=None,
    ):
        super().__init__(node_name=node_name, namespace=namespace)

        self._backend = backend
        # Fetches, builds and launches tasks for Register (guide_core.ros.task_bringup).
        self._tasks = tasks
        self._shutdown_lock = Lock()  # taken once, never released: shutdown runs once
        self._announced = set()  # dataset dirs already on dataset_finalized

        self._has_clock = False
        self._reentrant_group = ReentrantCallbackGroup()
        self._mutually_exclusive_group = MutuallyExclusiveCallbackGroup()

        # Randomize Scene
        self._randomize_scene = self.create_service(
            srv_type=Randomize,
            srv_name="Randomize",
            callback=self._randomize_callback,
            callback_group=self._reentrant_group,
        )

        # Reset Scene
        self._reset_scene = self.create_service(
            srv_type=Randomize,
            srv_name="Reset",
            callback=self._reset_callback,
            callback_group=self._reentrant_group,
        )

        # Register Scene
        self._register_scene = self.create_service(
            srv_type=RegisterScene,
            srv_name="Register",
            callback=self._register_callback,
            callback_group=self._mutually_exclusive_group,
        )

        # Pose
        self._pose_request = self.create_service(
            srv_type=PoseSrv,
            srv_name="PoseRequest",
            callback=self._pose_request_callback,
            callback_group=self._reentrant_group,
        )

        # Attribute
        self._attribute_request = self.create_service(
            srv_type=Attribute,
            srv_name="AttributeRequest",
            callback=self._attribute_request_callback,
            callback_group=self._reentrant_group,
        )

        # Collision
        self._collision_request = self.create_service(
            srv_type=Collision,
            srv_name="CollisionRequest",
            callback=self._collision_request_callback,
            callback_group=self._reentrant_group,
        )

        # Success
        self._is_success_request = self.create_service(
            srv_type=CheckSuccess,
            srv_name="IsSuccess",
            callback=self._is_success_callback,
            callback_group=self._reentrant_group,
        )

        # Start Recording
        self._start_recording = self.create_service(
            srv_type=StartRecording,
            srv_name="start_recording",
            callback=self._start_recording_callback,
            callback_group=self._reentrant_group,
        )

        # Stop Recording
        self._stop_recording = self.create_service(
            srv_type=StopRecording,
            srv_name="stop_recording",
            callback=self._stop_recording_callback,
            callback_group=self._reentrant_group,
        )

        # Pause Recording (resume = start_recording)
        self._pause_recording = self.create_service(
            srv_type=PauseRecording,
            srv_name="pause_recording",
            callback=self._pause_recording_callback,
            callback_group=self._reentrant_group,
        )

        # Task / subtask prompt: stamped on every frame recorded after it
        self._set_prompt = self.create_service(
            srv_type=SetPrompt,
            srv_name="set_prompt",
            callback=self._set_prompt_callback,
            callback_group=self._reentrant_group,
        )

        # Finalize Recording
        self._finalize_recording = self.create_service(
            srv_type=FinalizeRecording,
            srv_name="finalize_recording",
            callback=self._finalize_recording_callback,
            callback_group=self._reentrant_group,
        )

        # Every dataset GUIDE finalizes, for whoever drives this simulator (a master, a
        # script): {"scene": id, "path": dir}; path "" when the scene recorded nothing.
        self._finalized_pub = self.create_publisher(
            String,
            "dataset_finalized",
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        # Stop this simulator. Ctrl-C and SIGTERM take the same path (ros_entry_point).
        self._shutdown_service = self.create_service(
            srv_type=Trigger,
            srv_name="shutdown",
            callback=self._shutdown_callback,
            callback_group=self._reentrant_group,
        )

    def shutdown(self) -> None:
        """The one way this simulator stops -- /shutdown, Ctrl-C and SIGTERM alike: finalize
        every scene (announcing what was written), stop the task launches, close Isaac, end ROS."""
        if not self._shutdown_lock.acquire(blocking=False):
            return
        self._logger.info("Shutting down: finalizing every scene...")
        try:
            for scene_id, path in self._backend._scene_manager.finalize_all_recordings():
                if path:
                    self._announce_finalized(scene_id, path)
            if self._tasks:
                self._tasks.shutdown()
            self._backend.stop()  # no physics step may poll the recorder once it is gone
            RecorderServer.stop()
        except Exception as e:  # Isaac must still close and ROS end, or only SIGKILL stops us
            self._logger.error(f"Shutdown: finalizing or stopping tasks failed: {e}")
        try:
            # Closes Isaac, which under the default fast_shutdown ends the process there and then;
            # try_shutdown only runs when close() returns (fast_shutdown off, or close failing).
            self._backend.call("shutdown", 60.0)
        finally:
            rclpy.try_shutdown()

    def _shutdown_callback(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        Thread(target=self.shutdown).start()  # answer first: the shutdown ends this node
        response.success = True
        response.message = "Shutting down."
        return response

    def _bringup_ended(self, scene_id: int, code: int) -> None:
        """A scene's task launch ended while GUIDE runs: its solver is gone, so nothing will finish
        the scene's dataset. Finish it here, so whoever waits for it (the container runner) moves on."""
        self._logger.error(f"Scene {scene_id}: its task launch exited (code {code}); finalizing the scene.")
        try:
            self._backend._scene_manager.finalize_recording(scene_id)
            path = self._backend._scene_manager.wait_finalized(scene_id, FINALIZE_TIMEOUT_S)
        except RuntimeError:
            return  # shutting down: finalize_all_recordings announces the scene
        except Exception as e:  # noqa: BLE001  a watcher thread: a raise here is lost and the runner waits forever
            self._logger.error(f"Scene {scene_id}: finalizing after the launch exit failed: {e!r}")
            path = None
        # None = finalize failed or timed out: announce "nothing recorded" so the waiter still moves on.
        self._announce_finalized(scene_id, path or "")

    def _announce_finalized(self, scene_id: int, path: str) -> None:
        if path in self._announced:
            return
        if path:  # "nothing recorded" is announced every time
            self._announced.add(path)
        self._finalized_pub.publish(String(data=json.dumps({"scene": scene_id, "path": path})))

    def _randomize_callback(
        self, request: Randomize.Request, response: Randomize.Response
    ) -> Randomize.Response:
        response = Randomize.Response()
        try:
            id = request.id

            output = self._backend.randomize_scene(
                scene_id=id,
                use_zone=request.use_zone,
                zone=request.zone,
                seed=request.seed if request.use_seed else None,
                arrangement=request.arrangement or None,
                zones=zone_map(request.zone_objects, request.object_zones),
            )

            response.message = output if isinstance(output, str) else ""
            response.success = output is not None
        except Exception as e:
            response.message = str(e)
            response.success = False
        finally:
            return response

    def _reset_callback(
        self, request: Randomize.Request, response: Randomize.Response
    ) -> Randomize.Response:
        response = Randomize.Response()
        try:
            id = request.id

            success = self._backend.reset_scene(scene_id=id)

            response.message = ""
            response.success = success
        except Exception as e:
            response.message = str(e)
            response.success = False
        finally:
            return response

    def _register_callback(
        self, request: RegisterScene.Request, response: RegisterScene.Response
    ) -> RegisterScene.Response:
        response = RegisterScene.Response()
        try:
            # A task given as a directory or an s3://….tar.gz is fetched and built with its
            # dependencies first: that can take minutes, and the other scenes keep stepping.
            path, package = (
                self._tasks.prepare(request.path) if self._tasks else (request.path, None)
            )
            if request.bringup and package is None:
                raise ValueError(f"{request.path} has no launch/bringup.launch.py to start")

            self._backend.stop()

            id, offset = self._backend.register_scene(path)
            hosts = self._backend.motion_hosts(id)
            for host in hosts:
                self._subscribe_motion_target(host)
            # a robot refused at registration stays position-driven; success keeps its meaning (the scene loaded)
            refused = [f"{host.topic.rsplit('/', 1)[0]}: {host.diagnostics['refused']}" for host in hosts if host.diagnostics["refused"]]

            self._logger.info(f"Registered scene with id {id} at offset {offset}")

            if not self._has_clock:
                # /Sim_N/clock: every simulator runs at its own speed. Task launches remap
                # their nodes' /clock to it (SetRemap in <task>/launch/bringup.launch.py).
                self._backend.call("create_clock", namespace=self.get_namespace().strip("/"))
                self._has_clock = True

            self._backend.play()
            if request.bringup:
                self._tasks.launch(package, id, on_exit=self._bringup_ended)  # the task's MoveIt + solver for this scene
            response.id = id
            response.offset = list(offset)
            response.package = package or ""
            response.message = f"OSCBF control refused for {'; '.join(refused)}" if refused else ""
            response.success = True

        except Exception as e:
            err_msg = f"{e}\n{traceback.format_exc()}"
            self._logger.error(f"Failed to register scene: {err_msg}")
            response.id = -1
            response.offset = [0.0, 0.0, 0.0]
            response.message = str(e)
            response.success = False
        finally:
            return response

    def _subscribe_motion_target(self, host) -> None:
        """Depth 1, KEEP_LAST: the newest target wins (the OmniGraph subscriber served the oldest
        of 10, 110 ms stale at 100 Hz). Each message is one lock-protected slot write."""

        def put(msg: MotionTarget) -> None:
            # ponytail: check-then-put is not atomic with home(); a target racing it by microseconds can still win
            if host.reset_time is not None and msg.stamp.sec * 10**9 + msg.stamp.nanosec <= round(host.reset_time * 1e9):
                self._logger.warning(f"{host.topic}: target stamped before the last Reset: dropped", throttle_duration_sec=5.0)
                return
            own = host.topic.rsplit('/', 2)[-2]  # <namespace>/<robot>/motion_target
            if msg.frame_id and msg.frame_id not in (host.model.base_link, f"{own}/{host.model.base_link}"):
                self._logger.warning(
                    f"{host.topic}: target in '{msg.frame_id}', expected '{host.model.base_link}'; dropped",
                    throttle_duration_sec=5.0,
                )
                return
            # Controller.step reads an unknown mode as POSE, raises every substep on a wrong-length q, and raises
            # on a pose or twist for an arm under 6 DOF (the ECM): the host would then refuse the robot for good
            n = len(host.model.arm_joints)
            if msg.mode not in (POSE, TWIST, JOINTS) or (msg.mode == JOINTS and len(msg.joints) != n) or (msg.mode != JOINTS and n < 6):
                self._logger.warning(
                    f"{host.topic}: mode {msg.mode} with {len(msg.joints)} joints is not a target for "
                    f"{n} arm joints; dropped",
                    throttle_duration_sec=5.0,
                )
                return
            try:
                target = target_from_msg(msg)
            except ValueError as error:  # a zero or NaN quaternion: scipy refuses to normalise it
                self._logger.warning(f"{host.topic}: invalid target dropped: {error}", throttle_duration_sec=5.0)
                return
            if not all(np.all(np.isfinite(v)) for v in (target.position, target.rotation, target.twist, target.joints)):
                self._logger.warning(f"{host.topic}: non-finite target dropped", throttle_duration_sec=5.0)
                return
            host.holder.put(target)

        self.create_subscription(
            MotionTarget, host.topic, put, QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST),
            callback_group=self._reentrant_group,
        )

    def _pose_request_callback(
        self, request: PoseSrv.Request, response: PoseSrv.Response
    ) -> PoseSrv.Response:
        response = PoseSrv.Response()
        try:
            path = request.path

            pose: Pose = self._backend.call("get_world_poses", prim_path=path)
            if isinstance(pose, bool):
                raise Exception("Getting pose failed!")
            if request.frame_id:  # Ruling 4: GUIDE converts into the requesting robot's frame, per scene
                frame = pose_frame(self._backend._scene_manager._scenes, path, request.frame_id)
                base = self._backend.call("get_world_poses", prim_path=frame)
                if not isinstance(base, Pose):  # None: no such prim
                    raise ValueError(f"{frame.split('/')[1]} has no prim {frame}")
                pose = base.inv() * pose

            response.pose = pose.to_ros()
            response.message = ""
            response.success = True
        except Exception as e:
            response.message = str(e)
            response.success = False
        finally:
            return response

    def _attribute_request_callback(
        self, request: Attribute.Request, response: Attribute.Response
    ) -> Attribute.Response:
        response = Attribute.Response()
        try:
            path = request.path
            attribute = request.attribute
            value = request.value

            success = self._backend.call(
                "set_prim_attribute_value", prim_path=path, attribute_name=attribute, value=value
            )

            response.result = str(success)
        except Exception as e:
            response.result = str(e)
        finally:
            return response

    def _collision_request_callback(
        self, request: Collision.Request, response: Collision.Response
    ) -> Collision.Response:
        response = Collision.Response()
        try:
            prim1 = request.prim1
            prim2 = request.prim2

            collision = self._backend.call(
                "check_bounding_box_collision", prim_path=prim1, target_scope=prim2
            )

            response.collision = collision
        except Exception:
            response.collision = False
        finally:
            return response

    def _is_success_callback(
        self, request: CheckSuccess.Request, response: CheckSuccess.Response
    ) -> CheckSuccess.Response:
        try:
            id = request.id
            self.get_logger().info(f"[TRACE] _is_success_callback: ENTER, scene_id={id}")

            success = self._backend.is_success(id)

            self.get_logger().info(f"[TRACE] _is_success_callback: is_success returned {success}")
            response.message = ""
            response.success = success
        except Exception as e:
            self.get_logger().warn(
                f"[TRACE] _is_success_callback: EXCEPTION: {type(e).__name__}: {e}"
            )
            response.message = str(e)
            response.success = False
        self.get_logger().info(
            f"[TRACE] _is_success_callback: EXIT, response.success={response.success}"
        )
        return response

    def _start_recording_callback(
        self, request: StartRecording.Request, response: StartRecording.Response
    ) -> StartRecording.Response:
        response = StartRecording.Response()
        try:
            id = request.id
            self._logger.info(f"Starting recording for scene {id}...")

            self._backend._scene_manager.start_recording(id, request.path)

            # Block until warmup is done and state is RECORDING
            self._backend._scene_manager.wait_start_recording_event(id)

            response.message = "Recording started successfully."
            response.success = True
        except Exception as e:
            response.message = str(e)
            response.success = False
        finally:
            return response

    def _stop_recording_callback(
        self, request: StopRecording.Request, response: StopRecording.Response
    ) -> StopRecording.Response:
        response = StopRecording.Response()
        try:
            id = request.id
            save_episode = request.save_episode
            self._logger.info(f"Stopping recording for scene {id}... (Save: {save_episode})")

            if self._backend._scene_manager.stop_recording(id, save_episode):
                # Block until the SceneRecorder thread has saved or discarded the episode
                # (it sets the stop event on FINALIZE_EPISODE / DISCARD_EPISODE)
                self._backend._scene_manager.wait_stop_recording_event(id)
                response.message = "Recording stopped."
            else:
                # Idempotent: a caller cleaning up after a failed run may stop a scene
                # that never started, or already stopped.
                response.message = "Not recording; nothing to stop."
            response.success = True
        except Exception as e:
            response.message = str(e)
            response.success = False
        finally:
            return response

    def _pause_recording_callback(
        self, request: PauseRecording.Request, response: PauseRecording.Response
    ) -> PauseRecording.Response:
        response = PauseRecording.Response()
        try:
            self._logger.info(f"Pausing recording for scene {request.id}...")
            self._backend._scene_manager.pause_recording(request.id)
            response.message = "Recording paused; start_recording resumes it."
            response.success = True
        except Exception as e:
            response.message = str(e)
            response.success = False
        finally:
            return response

    def _set_prompt_callback(
        self, request: SetPrompt.Request, response: SetPrompt.Response
    ) -> SetPrompt.Response:
        response = SetPrompt.Response()
        try:
            event = getattr(request, "event", "")  # guide_msgs built before the field: none
            self._logger.info(f"Prompts of scene {request.id}: task {request.task!r}, subtask {request.subtask!r}, "
                              f"event {event!r}")
            self._backend._scene_manager.set_prompt(request.id, request.task, request.subtask, event)
            response.success = True
        except Exception as e:
            response.message = str(e)
            response.success = False
        return response

    def _finalize_recording_callback(
        self, request: FinalizeRecording.Request, response: FinalizeRecording.Response
    ) -> FinalizeRecording.Response:
        response = FinalizeRecording.Response()
        try:
            id = request.id
            self._logger.info(f"Finalizing recording for scene {id}...")

            self._backend._scene_manager.finalize_recording(id)
            # Answer once the recorder has written the dataset: it adds the language columns
            # after LeRobot's finalize, and only then is the dataset complete.
            path = self._backend._scene_manager.wait_finalized(id, FINALIZE_TIMEOUT_S)
            if path is None:
                raise TimeoutError(f"the recorder did not finish scene {id} in {FINALIZE_TIMEOUT_S:.0f} s")
            self._announce_finalized(id, path)

            response.message = path or "Nothing was recorded."
            response.success = True
        except Exception as e:
            response.message = str(e)
            response.success = False
        finally:
            return response


def pose_frame(scenes, path: str, frame_id: str) -> str:
    """The prim whose frame a PoseRequest for `path` answers in (S2b Ruling 4), looked up in the
    scene `path` lies in: the scene root for frame_id "Scene_<i>", else the robot of that scene
    whose base_name (init.yaml, directly under the robot's path) is frame_id."""
    match = re.match(r"/(Scene_(\d+))(/|$)", path)
    if match is None:
        raise ValueError(f"PoseRequest path must be under /Scene_<i>/, got '{path}'")
    scene = match.group(1)
    if frame_id == scene:
        return f"/{scene}"
    robots = scenes[int(match.group(2))]._config.get("robots", {})
    name, _, base = frame_id.rpartition("/")  # "<robot>/<base_name>" or a bare base_name
    if name:
        found = [r for k, r in robots.items() if k == name and r.get("base_name") == base]
    else:
        found = [r for r in robots.values() if r.get("base_name") == base]
    if len(found) != 1:
        hint = "; use " + " or ".join(f"'{k}/{base}'" for k, r in robots.items() if r.get("base_name") == base) if found else ""
        raise ValueError(f"{scene} has {'no robot' if not found else 'more than one robot'} with base_name '{frame_id}'{hint}")
    return f"/{scene}{found[0]['path']}/{base}"


def zone_map(objects, zones) -> dict | None:
    """Randomize's parallel zone_objects/object_zones -> {object: zone}, None when empty."""
    if len(objects) != len(zones):
        raise ValueError(f"Randomize: {len(objects)} zone_objects but {len(zones)} object_zones")
    return dict(zip(objects, (int(z) for z in zones))) or None


def target_from_msg(msg: MotionTarget) -> Target:
    """guide_msgs/MotionTarget -> guide_motion Target (the pose is read for MODE_POSE only)."""
    p, o, v, w, c = msg.pose.position, msg.pose.orientation, msg.twist.linear, msg.twist.angular, msg.clean
    rotation = Rotation.from_quat([o.x, o.y, o.z, o.w]).as_matrix() if msg.mode == POSE else np.eye(3)
    clean = np.array([c.x, c.y, c.z])
    if not clean.any():
        clean[:] = np.nan  # exactly (0, 0, 0) is the msg default = unset: a base-frame EE at the base origin is impossible
    return Target(
        mode=int(msg.mode),
        position=np.array([p.x, p.y, p.z]),
        rotation=rotation,
        twist=np.array([v.x, v.y, v.z, w.x, w.y, w.z]),
        joints=np.asarray(msg.joints, float),
        gripper_width=float(msg.gripper_width),
        clean=clean,
    )


def launch_ros_interface(node: GUIDEROS2Interface):
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except ExternalShutdownException:
        pass  # GUIDEROS2Interface.shutdown ended ROS after finalizing every scene


def str2bool(v):
    if isinstance(v, bool):
        return v
    if str(v).lower() in ("yes", "true", "t", "y", "1"):
        return True
    elif str(v).lower() in ("no", "false", "f", "n", "0"):
        return False
    else:
        raise argparse.ArgumentTypeError("Boolean value expected.")


def create_arguments(parser: argparse.ArgumentParser):
    parser.add_argument(
        "--id",
        type=int,
        help="Id number of the initialized simulation. Used for namespacing.",
        default=0,
    )
    parser.add_argument("-d", "--debug", type=str2bool, help="Debug simulator.", default=False)


def ros_entry_point():
    parser = argparse.ArgumentParser(
        description="GUIDE synthetic data generator framework ROS 2 entry point."
    )
    create_arguments(parser)
    args = parser.parse_args()

    NAMESPACE = f"Sim_{args.id}"

    # 1. Initialize Isaac Sim BEFORE ROS 2 to prevent deadlocks with ROS 2 bridge
    sim = GUIDESimulator(sim_id=args.id, namespace=NAMESPACE)
    sim.init_runtime(debug=args.debug, logger=None)
    sim.init_scene_manager()

    # 2. Initialize ROS 2. GUIDE handles the signals itself so that Ctrl-C, SIGTERM (docker stop,
    #    ros2 launch) and /shutdown all take ros_interface.shutdown: rclpy's own handler interrupts
    #    Isaac's loop mid-frame on SIGINT and never ends it on SIGTERM.
    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)

    ros_interface = GUIDEROS2Interface(
        sim, node_name="GUIDE", namespace=NAMESPACE, tasks=TaskBringup(args.id)
    )

    # Dynamically set ROS 2 node logger severity based on debug CLI flag
    from rclpy.logging import LoggingSeverity

    severity = LoggingSeverity.DEBUG if args.debug else LoggingSeverity.INFO
    ros_interface.get_logger().set_level(severity)

    # Update loggers to use the ROS 2 logger (wrapped so exception/kwarg-style
    # calls from the backend are Jazzy-rclpy safe).
    backend_logger = _RosLoggerAdapter(ros_interface.get_logger())
    sim._logger = backend_logger
    sim._runtime._logger = backend_logger
    sim._scene_manager._logger = backend_logger

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: Thread(target=ros_interface.shutdown).start())

    ros_t = Thread(target=launch_ros_interface, args=(ros_interface,))
    ros_t.start()

    ros_interface.get_logger().info("Running simulation loop...")
    sim.run_runtime_loop()

    ros_t.join()


if __name__ == "__main__":
    ros_entry_point()
