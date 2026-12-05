"""Container-only reproduction. No ROS endpoints or simulator executables."""
import json
import multiprocessing as mp
from multiprocessing import resource_tracker
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


def snapshot(pid):
    path = Path("/proc") / str(pid)
    try:
        raw = (path / "stat").read_text().rsplit(")", 1)[1].split()
        command = (path / "cmdline").read_bytes().replace(b"\0", b" ").decode()
    except FileNotFoundError:
        return None
    return dict(pid=pid, ppid=int(raw[1]), pgid=int(raw[2]), sid=int(raw[3]), state=raw[0], cmd=command)


def fixture_worker(stop):
    stop.wait(8)


def source(path, mode):
    context = mp.get_context("spawn")
    stop = context.Event()
    child = context.Process(target=fixture_worker, args=(stop,))
    child.start()
    tracker = resource_tracker._resource_tracker._pid  # Test evidence only.
    requested = False
    def request_stop(*_):
        nonlocal requested
        requested = True
    signal.signal(signal.SIGTERM, request_stop)
    (path / "ready").write_text(json.dumps([child.pid, tracker]))
    end = time.monotonic() + (5 if mode == "signal" else 1.0)
    while not requested and time.monotonic() < end:
        time.sleep(.02)
    assert mode != "signal" or requested
    stop.set()
    child.join(2)
    assert child.exitcode == 0
    print("after explicit worker join", snapshot(child.pid), snapshot(tracker), flush=True)
    raise SystemExit(7 if mode == "failure" else 0)


def wait_for(condition, secs=4):
    limit = time.monotonic() + secs
    while time.monotonic() < limit:
        value = condition()
        if value:
            return value
        time.sleep(.02)
    raise AssertionError("bounded wait expired")


def run(mode, init):
    with tempfile.TemporaryDirectory() as temp:
        path = Path(temp)
        proc = subprocess.Popen([sys.executable, __file__, "source", temp, mode],
                                start_new_session=True)
        try:
            ready = wait_for(lambda: (path / "ready").read_text() if (path / "ready").exists() else None)
            worker, tracker = json.loads(ready)
            print("before stop", mode, snapshot(proc.pid), snapshot(worker), snapshot(tracker), flush=True)
            assert snapshot(tracker)["ppid"] == proc.pid
            assert "multiprocessing.resource_tracker" in snapshot(tracker)["cmd"]
            if mode == "signal":
                proc.terminate()
            code = proc.wait(timeout=12)
            assert code == (7 if mode == "failure" else 0), code
            assert snapshot(proc.pid) is None and snapshot(worker) is None
            if init:
                wait_for(lambda: snapshot(tracker) is None)
                try:
                    os.killpg(proc.pid, 0)
                except ProcessLookupError:
                    pass
                else:
                    raise AssertionError("owned group still exists after reaping")
                print("after exit", code, "source, worker and tracker reaped; group absent", flush=True)
            else:
                def adopted_zombie():
                    state = snapshot(tracker)
                    return state if state and state["ppid"] == 1 and state["state"] == "Z" else None
                stuck = wait_for(adopted_zombie)
                os.killpg(proc.pid, 0)
                print("after exit", code, stuck, "kill -0 succeeds for zombie-only group", flush=True)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait(timeout=4)


if __name__ == "__main__":
    if sys.argv[1] == "source":
        source(Path(sys.argv[2]), sys.argv[3])
    else:
        print("container PID 1", snapshot(1), flush=True)
        for mode in ("normal", "signal", "failure"):
            run(mode, init=sys.argv[1]=="after")
