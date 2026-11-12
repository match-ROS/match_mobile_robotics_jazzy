"""Stop a GUI-owned local process session, including CLI/helper descendants."""
import os
import signal
from match_mur_gui.processes import stop_ros_process


def stop_owned_process(process):
    if process.state()==0:return
    pid=int(process.processId())
    try:
        if os.getpgid(pid)!=pid:
            stop_ros_process(process);return
        os.killpg(pid,signal.SIGINT)
        if not process.waitForFinished(8000):
            os.killpg(pid,signal.SIGTERM)
            if not process.waitForFinished(2000):
                os.killpg(pid,signal.SIGKILL);process.waitForFinished(1000)
    except ProcessLookupError:return
