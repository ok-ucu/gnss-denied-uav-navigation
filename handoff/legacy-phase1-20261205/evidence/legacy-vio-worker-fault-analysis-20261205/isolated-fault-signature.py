"""Show whether the saved counters identify the first fault branch."""
import queue
from isolated_imu import IsolatedImuReceiver, QUEUE_BATCHES, put_batch

for trigger in ("put_nowait raises queue.Full", "worker fault latch before another put"):
    receiver = IsolatedImuReceiver({}, "/fixture")
    try:
        # Use a deterministic queue with the production capacity and put/accept logic.
        pending = queue.Queue(maxsize=QUEUE_BATCHES)
        for seq in range(QUEUE_BATCHES):
            assert put_batch(pending, receiver.fault, receiver.produced, {"sequence": seq})
        print(trigger, "before", pending.qsize(), receiver.fault.is_set())
        if trigger.startswith("put_nowait"):
            assert not put_batch(pending, receiver.fault, receiver.produced, {"sequence": QUEUE_BATCHES})
        else:
            # Models the same shared fault bit raised by the worker exception handler.
            receiver.fault.set()
        try:
            receiver.accept(pending.get_nowait())
        except ValueError as error:
            receiver.reason = str(error)  # Same latch fallback as _drain.
        actual = (receiver.fault.is_set(), receiver.produced.value-receiver.sequence, receiver.reason)
        print("export signature", actual)
        assert actual == (True, 32, "isolated IMU receiver closed/failed")
    finally:
        receiver.close()
