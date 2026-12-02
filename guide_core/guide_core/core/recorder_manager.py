import os
import threading
import time
from multiprocessing.managers import BaseManager

from guide_core.scene.scene_recorder import SceneRecorder


class RecorderManagerSingleton:
    """A wrapper class to manage multiple scene recorders safely within the manager."""

    def __init__(self):
        self.recorders = {}

    def get_recorder(self, package_name: str, task_name: str, config: dict):
        # We uniquely identify the recorder by task_name
        if task_name not in self.recorders:
            recorder = SceneRecorder(package_name, task_name, config)
            recorder.start()
            self.recorders[task_name] = recorder
        return self.recorders[task_name]

    def claim(self, pid: int) -> bool:
        """Make GUIDE ``pid`` this server's owner, if its current owner is gone (or is ``pid`` already)."""
        with _OWNER["lock"]:
            if _OWNER["pid"] != pid and _alive(_OWNER["pid"]):
                return False
            _OWNER["pid"] = pid
            return True


# Server-process state: the GUIDE that owns this server. A server whose owner died without shutting it
# down (killed) is adopted by the next GUIDE that starts, or exits once unclaimed for IDLE_EXIT_S.
_OWNER = {"pid": None, "lock": threading.Lock()}
IDLE_EXIT_S = float(os.environ.get("GUIDE_RECORDER_IDLE_S", 600))
PORTS = range(50050, 50070)  # where GUIDEs look for a server to adopt, or start one


def _alive(pid) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except (TypeError, ProcessLookupError):
        return False
    except PermissionError:
        return True


def _serve_for(owner: int) -> None:
    """Server-process initializer: owned by the GUIDE that started it; exit after IDLE_EXIT_S orphaned."""
    _OWNER["pid"] = owner

    def watch():
        orphaned = None
        while True:
            time.sleep(10)
            if _alive(_OWNER["pid"]):
                orphaned = None
            elif orphaned is None:
                orphaned = time.monotonic()
            elif time.monotonic() - orphaned > IDLE_EXIT_S:
                print(f"[RecorderServer] unclaimed for {IDLE_EXIT_S:.0f} s, exiting")
                os._exit(0)

    threading.Thread(target=watch, daemon=True).start()


class RecorderBaseManager(BaseManager):
    pass


RecorderBaseManager.register("SceneRecorder", callable=None)
RecorderBaseManager.register(
    "RecorderManagerSingleton",
    RecorderManagerSingleton,
    method_to_typeid={"get_recorder": "SceneRecorder"},
)


class RecorderServer:
    _manager = None
    _singleton_proxy = None

    @classmethod
    def start_server(cls, host="127.0.0.1", authkey=b"isaac_sim_recorder"):
        """Adopt an orphaned recorder server on PORTS, else start one on the first free port, so several GUIDEs
        run side by side. The port goes to GUIDE_RECORDER_PORT, where get_client (and child processes) find it."""
        if cls._singleton_proxy is not None:
            return cls._singleton_proxy
        for port in PORTS:
            try:  # a server is there: adopt it if its GUIDE is gone
                proxy = cls.get_client((host, port), authkey)
                if not proxy.claim(os.getpid()):
                    continue
                verb = "Adopted orphaned server"
            except ConnectionRefusedError:  # nothing there: start ours
                try:
                    cls._manager = RecorderBaseManager(address=(host, port), authkey=authkey)
                    cls._manager.start(_serve_for, (os.getpid(),))
                except (OSError, EOFError):  # lost the port to another GUIDE starting at the same time
                    cls._manager = None
                    continue
                proxy, verb = cls._manager.RecorderManagerSingleton(), "Started"
            except Exception:  # a server of an older GUIDE (no claim), or not a recorder server at all
                continue
            cls._singleton_proxy = proxy
            os.environ["GUIDE_RECORDER_PORT"] = str(port)
            print(f"[RecorderServer] {verb} on {host}:{port}")
            return proxy
        raise RuntimeError(f"[RecorderServer] no port free or adoptable in {PORTS.start}..{PORTS.stop - 1}")

    @classmethod
    def stop(cls):
        """Stop the recorder process. Kit ends GUIDE with a hard exit inside close(), which skips
        BaseManager's own cleanup and would leave this process holding the port."""
        if cls._manager is not None:
            cls._manager.shutdown()
            cls._manager = cls._singleton_proxy = None

    @classmethod
    def get_client(cls, address=None, authkey=b"isaac_sim_recorder"):
        address = address or ("127.0.0.1", int(os.environ.get("GUIDE_RECORDER_PORT", PORTS.start)))  # no server started here (tests): the first port
        class ClientRecorderManager(BaseManager):
            pass

        ClientRecorderManager.register("SceneRecorder")
        ClientRecorderManager.register("RecorderManagerSingleton")

        manager = ClientRecorderManager(address=address, authkey=authkey)
        manager.connect()
        return manager.RecorderManagerSingleton()
