import ctypes
from pathlib import Path
import os
import signal
import subprocess
import sys
import tempfile
import time

mode = sys.argv[1]
source = Path("/candidate") if mode == "after" else Path("/evidence")
observer = source / ("observe_frame_bridge.py" if mode == "after" else "observer-before.py")

def run_observer(label, signum=None):
    with tempfile.TemporaryDirectory() as temp:
        target = Path(temp) / "observer"
        proc = subprocess.Popen([sys.executable, "-B", str(observer), "--directory",
                                 str(target), "--duration", "15" if signum else ".2"],
                                start_new_session=True)
        try:
            if signum:
                deadline = time.monotonic() + 6
                while not (target / "output.jsonl").exists():
                    assert proc.poll() is None and time.monotonic() < deadline
                    time.sleep(.02)
                time.sleep(.3)
                proc.send_signal(signum)
                if label == "repeated TERM" and proc.poll() is None:
                    try:
                        proc.send_signal(signum)
                    except ProcessLookupError:
                        pass
            rc = proc.wait(timeout=8)
            print(label, "exit", rc, flush=True)
            return rc
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait(timeout=3)

# Adopt only orphaned descendants of this isolated test, so they can be reaped.
assert ctypes.CDLL(None, use_errno=True).prctl(36, 1, 0, 0, 0) == 0

def group_members(pgid):
    output = subprocess.check_output(["ps", "-eo", "pid=,ppid=,pgid=,stat=,comm="], text=True)
    return [line.split(None, 4) for line in output.splitlines() if int(line.split()[2]) == pgid]

def run_bridge():
    prefix = (["ros2", "run", "ros_gz_bridge", "parameter_bridge"] if mode == "before"
              else ["/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge"])
    proc = subprocess.Popen(prefix + ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
                            start_new_session=True)
    try:
        deadline = time.monotonic() + 6
        while not any(row[4].startswith("parameter_bridg") for row in group_members(proc.pid)):
            assert proc.poll() is None and time.monotonic() < deadline
            time.sleep(.05)
        time.sleep(.3)
        print("before stop:", group_members(proc.pid), flush=True)
        proc.terminate()
        status = proc.wait(timeout=6)
        time.sleep(.15)
        remaining = group_members(proc.pid)
        print("leader exit", status, "after wait:", remaining, flush=True)
        return remaining
    finally:
        if group_members(proc.pid):
            os.killpg(proc.pid, signal.SIGKILL)
        if proc.poll() is None:
            proc.wait(timeout=4)
        while group_members(proc.pid):
            os.waitpid(-proc.pid, 0)
        assert not group_members(proc.pid)
        print("fixture process group empty", flush=True)

results = [run_observer("normal"), run_observer("TERM", signal.SIGTERM)]
if mode == "after":
    results += [run_observer("repeated TERM", signal.SIGTERM), run_observer("INT", signal.SIGINT)]
remaining = run_bridge()
assert results == ([0, 1] if mode=="before" else [0, 0, 0, 0]), results
assert bool(remaining) == (mode=="before"), remaining
