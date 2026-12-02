"""Recorder servers: one per GUIDE, a killed GUIDE's server is adopted by the next one, else it exits idle."""
import os
import subprocess
import sys
import time

from guide_core.core.recorder_manager import RecorderServer

# a GUIDE that starts (or adopts) a server, prints its port and the server pid it started (0: adopted), then dies
GUIDE = ("import os\nfrom guide_core.core.recorder_manager import RecorderServer as R\nR.start_server()\n"
         "m = R._manager\nprint(os.environ['GUIDE_RECORDER_PORT'], m._process.pid if m else 0, flush=True)\nos._exit(0)")


def killed_guide(out):
    # stdout to a file: a pipe would stay open in the orphaned server and block run()
    with open(out, "w") as f:
        subprocess.run([sys.executable, "-c", GUIDE], stdout=f, stderr=subprocess.DEVNULL,
                       env={**os.environ, "GUIDE_RECORDER_IDLE_S": "3"})
    time.sleep(1)
    return [int(x) for x in open(out).read().split()[-2:]]


def test_adopt_and_idle_exit(tmp_path):
    RecorderServer.start_server()
    mine = int(os.environ["GUIDE_RECORDER_PORT"])
    port, pid = killed_guide(tmp_path / "a")
    assert port != mine and pid  # this GUIDE is alive: the next one gets a server of its own
    assert killed_guide(tmp_path / "b") == [port, 0]  # that one was killed: its server is adopted
    for _ in range(40):  # adopter killed too: the orphan exits after 3 s unclaimed (checked every 10 s)
        time.sleep(1)
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            break
    else:
        raise AssertionError("orphaned server did not exit")
    assert RecorderServer.get_client().claim(os.getpid())  # ours still serves us
