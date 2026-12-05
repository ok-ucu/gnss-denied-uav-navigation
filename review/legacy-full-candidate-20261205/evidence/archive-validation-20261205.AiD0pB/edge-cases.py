import multiprocessing as mp
import queue
import subprocess
import sys

from isolated_imu import FaultLatch, Outbox

ctx = mp.get_context("fork")
q = queue.Queue(maxsize=1)
q.put("occupied")
fault = FaultLatch(ctx)
outbox = Outbox(q, fault, ctx.Value("Q", 0))
packet = {"sent_monotonic_s": 100., "sequence": 0}
assert outbox.send(packet, now=100.)
q.get_nowait()
result = outbox.send(now=102.)
print("expired pending at t=102:", result, fault.first(), q.get_nowait(), flush=True)
assert result is True and fault.first() is None

program = """
import multiprocessing as mp, os
from isolated_imu import FaultLatch
ctx = mp.get_context('fork')
latch = FaultLatch(ctx)
def child():
    latch.source.get_lock().acquire()
    os._exit(17)
p = ctx.Process(target=child)
p.start()
p.join(2)
assert p.exitcode == 17
latch.set('parent_saw_worker_exit')
print('event_set', latch.is_set(), flush=True)
latch.first()
raise AssertionError('expected stuck reader')
"""
try:
    subprocess.run([sys.executable, "-B", "-c", program], capture_output=True, timeout=2, check=True)
except subprocess.TimeoutExpired as exc:
    assert exc.stdout == b"event_set True\n"
    print("diagnostic read exceeded 2-second bound:", exc.stdout)
else:
    raise AssertionError("abandoned-lock read returned")
