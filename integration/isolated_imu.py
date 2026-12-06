"""Bounded, ordered ROS IMU/clock ingestion in a spawned interpreter.

Sensor acquisition and callback receipt timestamps are never replaced by IPC
receipt time. Queue overflow, worker exit and protocol errors latch unhealthy.
This module imports ROS only inside the real worker; offline tests need no ROS.
"""
import math
import multiprocessing
import os
import queue
import threading
import time
import uuid
from collections import deque

QUEUE_BATCHES = 32
MAX_BATCH_ROWS = 128
FLUSH_TARGET_S = .003
# Worker-side ordered backlog while the consumer process is stalled (vioprobe4:
# a 154 ms GIL stall in the source overflowed 32 batches). Expiry is a fault.
MAX_BACKLOG_S = 1.0


class SharedFlag:
    """Cross-process flag with no shared lock (one byte, written as a whole).

    multiprocessing.Event takes a shared lock in set() and is_set(); a worker
    killed (SIGKILL/OOM) while holding it blocks every later caller, including
    close(). Here a dead process can leave nothing held.
    """
    def __init__(self, context):
        self._value = context.RawValue('b', 0)

    def set(self):
        self._value.value = 1

    def is_set(self):
        return self._value.value == 1

    def wait(self, timeout=None):
        deadline = None if timeout is None else time.monotonic()+timeout
        while not self.is_set():
            if deadline is not None and time.monotonic() >= deadline:
                return False
            time.sleep(.005)
        return True


class SharedCounter:
    """Counter with ONE writer process and lock-free readers (aligned 64-bit)."""
    def __init__(self, context):
        self._value = context.RawValue('Q', 0)

    @property
    def value(self):
        return self._value.value

    def increment(self):
        self._value.value += 1


class FaultRecord:
    """First fault seen by ONE writer process; written fields before `written`."""
    def __init__(self, context):
        self.written = context.RawValue('b', 0)
        self.source = context.RawArray('c', 96)
        self.monotonic_s = context.RawValue('d', -1.)
        self.sequence = context.RawValue('q', -1)

    def write(self, source, sequence):
        if self.written.value:
            return
        self.source.value = str(source).encode('ascii', 'replace')[:95]
        self.monotonic_s.value = time.monotonic()
        self.sequence.value = -1 if sequence is None else int(sequence)
        self.written.value = 1

    def read(self, writer):
        if not self.written.value:
            return None
        return dict(source=self.source.value.decode('ascii', 'replace'),
                    monotonic_s=self.monotonic_s.value, sequence=self.sequence.value, writer=writer)


class FaultLatch:
    """Event-compatible fault latch that keeps the FIRST fault for diagnostics.

    Several paths (queue.Full, backlog expiry, worker exception/exit, IPC
    validation, drain, health check) raise the same symptom; this records which
    fired first, when (host CLOCK_MONOTONIC, comparable across processes) and
    at which IPC sequence. Later set() calls never overwrite the first record.

    No cross-process lock (reviewer repro 2026-12-05: first() blocked after the
    lock owner died). The receiver process and the worker each own one record,
    so every shared field has a single writer; threads of one process serialize
    on a process-local lock. first() returns the earlier of the two records.
    Fields are read after the worker has exited (diagnostics), so a record is
    never observed half written; a record of a writer that died mid-write is
    ignored (`written` is stored last).
    """
    def __init__(self, context):
        self.flag = SharedFlag(context)
        self.receiver_pid = os.getpid()
        self.records = dict(receiver=FaultRecord(context), worker=FaultRecord(context))
        # Written only by the worker.
        self.backlog_peak_batches = context.RawValue('Q', 0)
        self.backlog_peak_age_s = context.RawValue('d', 0.)
        self.backlog_unsent_batches = context.RawValue('Q', 0)
        self._local = threading.Lock()

    def __getstate__(self):
        state = dict(self.__dict__)
        state.pop('_local')
        return state

    def __setstate__(self, state):
        self.__dict__.update(state)
        self._local = threading.Lock()   # process-local; never shared or inherited held

    def note_backlog(self, batches, age_s):
        self.backlog_peak_batches.value = max(self.backlog_peak_batches.value, batches)
        self.backlog_peak_age_s.value = max(self.backlog_peak_age_s.value, age_s)

    def set(self, source='unspecified', sequence=-1):
        writer = 'receiver' if os.getpid() == self.receiver_pid else 'worker'
        try:
            with self._local:
                self.records[writer].write(source, sequence)
        finally:
            self.flag.set()   # the latch never fails open, even if recording raised

    def is_set(self):
        return self.flag.is_set()

    def backlog(self):
        return dict(peak_batches=self.backlog_peak_batches.value,
                    peak_age_s=self.backlog_peak_age_s.value,
                    unsent_batches_at_exit=self.backlog_unsent_batches.value)

    def first(self):
        records = [r for r in (record.read(writer) for writer, record in self.records.items()) if r]
        if not records:
            return None
        records.sort(key=lambda r: r['monotonic_s'])
        first = dict(records[0])
        if len(records) > 1:
            first['later'] = records[1:]
        return first


def isolated_imu_args(enabled):
    return ['--isolated-imu'] if enabled else []


def put_batch(output, fault, produced, packet):
    """No blocking producer I/O or silent drop when the consumer falls behind."""
    try:
        output.put_nowait(packet)
    except queue.Full:
        fault.set('queue_full', packet.get('sequence') if isinstance(packet, dict) else None)
        return False
    produced.increment()
    return True


class Outbox:
    """Ordered, bounded producer side of the IPC queue.

    The IPC queue keeps its 32-batch bound; packets that do not fit wait here,
    in the worker process, which a GIL stall of the source does not pause.
    They are sent strictly in sequence order once the consumer drains; none is
    dropped or reordered. When the oldest waiting packet is older than
    max_age_s (host monotonic), the latch fires as before for queue.Full.
    """
    def __init__(self, output, fault, produced, max_age_s=MAX_BACKLOG_S):
        self.output, self.fault, self.produced = output, fault, produced
        self.max_age_s = max_age_s
        self.waiting = deque()

    def send(self, packet=None, now=None):
        """Queue packet (if any) and deliver waiting packets in order.

        The age of EVERY packet is checked before it is handed to the IPC queue
        (reviewer repro 2026-12-05: a 2 s old packet was delivered once the queue
        freed). An expired packet is never delivered: fault, return False.
        """
        if packet is not None:
            self.waiting.append(packet)
        now = time.monotonic() if now is None else now
        while self.waiting:
            head = self.waiting[0]
            age = now-head['sent_monotonic_s']
            if age > self.max_age_s:
                self.fault.note_backlog(len(self.waiting), age)
                self.fault.set('queue_full_backlog_expired', head['sequence'])
                return False
            try:
                self.output.put_nowait(head)
            except queue.Full:
                self.fault.note_backlog(len(self.waiting), age)
                return True
            self.waiting.popleft()
            self.produced.increment()
        return True


def ros_imu_clock_worker(output, stop, fault, produced, session, imu_topic, profile):
    node = executor = outbox = None
    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from sensor_msgs.msg import Imu
        from rosgraph_msgs.msg import Clock

        rclpy.init()
        node = rclpy.create_node('vio_isolated_imu_clock_receiver')
        qos = QoSProfile(depth=4096, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        pending = {'imu': [], 'clocks': []}

        def imu_cb(msg):
            arrived = time.monotonic()
            cpu = time.thread_time_ns() if profile else None
            a, g, q = msg.linear_acceleration, msg.angular_velocity, msg.orientation
            row = dict(t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
                       stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                       arrival_monotonic_s=arrived, frame=msg.header.frame_id,
                       # Tuples, not lists: flat records become GC-untracked (see runtime_gc).
                       f=(a.x, a.y, a.z), gyro=(g.x, g.y, g.z), q=(q.x, q.y, q.z, q.w))
            row['callback_build_s'] = time.monotonic()-arrived
            if profile:
                row['callback_thread_cpu_ns'] = time.thread_time_ns()-cpu
            pending['imu'].append(row)

        def clock_cb(msg):
            pending['clocks'].append(dict(t=msg.clock.sec+msg.clock.nanosec*1e-9,
                stamp_ns=msg.clock.sec*10**9+msg.clock.nanosec,
                arrival_monotonic_s=time.monotonic()))

        node.create_subscription(Imu, imu_topic, imu_cb, qos)
        node.create_subscription(Clock, '/clock', clock_cb, qos)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        outbox = Outbox(output, fault, produced)
        sequence = 0
        sent = time.monotonic()
        while not stop.is_set():
            executor.spin_once(timeout_sec=.002)
            now = time.monotonic()
            size = sum(map(len, pending.values()))
            # FLUSH_TARGET_S is a flush target, NOT a guaranteed delivery bound.
            # Batch all acquired samples without dropping or replacing timestamps.
            if size and (now-sent >= FLUSH_TARGET_S or size >= MAX_BATCH_ROWS):
                packet = dict(session=session, sequence=sequence, sent_monotonic_s=now, **pending)
                if not outbox.send(packet, now):
                    break
                sequence += 1
                pending = {'imu': [], 'clocks': []}
                sent = now
            elif outbox.waiting and not outbox.send(now=now):
                break
    except BaseException as exc:
        if not stop.is_set():
            fault.set('worker_exception:'+type(exc).__name__)
        raise
    finally:
        # Shutdown never blocks trying to flush a full IPC channel. No unconsumed
        # tail is represented as an accepted sample or silently resumed later.
        if not stop.is_set():
            fault.set('worker_exit_without_stop')
        if outbox is not None:
            fault.backlog_unsent_batches.value = len(outbox.waiting)
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if 'rclpy' in locals() and rclpy.ok():
            rclpy.shutdown()
        output.cancel_join_thread()
        output.close()


class IsolatedImuReceiver:
    def __init__(self, buffers, imu_topic, profile=False, *, target=ros_imu_clock_worker, duration_s=None):
        self.buffers = buffers
        self.session = str(uuid.uuid4())
        self.sequence = 0
        self.last = {}
        self.reason = None
        self.closed = False
        self.profile = profile
        # One profile record per batch (~1 per FLUSH_TARGET_S): >= 90 s, or 1.5x the requested run.
        self.metrics = deque(maxlen=max(40000, math.ceil(1.5*(duration_s or 0)/FLUSH_TARGET_S)))
        self.metric_overflows = 0
        self.row_counts = dict(imu=0, clocks=0)
        self.context = multiprocessing.get_context('spawn')
        self.output = self.context.Queue(maxsize=QUEUE_BATCHES)
        self.stop = SharedFlag(self.context)
        self.fault = FaultLatch(self.context)
        self.produced = SharedCounter(self.context)
        self.process = self.context.Process(target=target, args=(self.output, self.stop, self.fault,
            self.produced, self.session, imu_topic, profile), daemon=True)
        self.thread = None
        self.last_drain_get_monotonic_s = None

    def start(self):
        self.process.start()
        self.thread = threading.Thread(target=self._drain, daemon=True)
        self.thread.start()

    def check(self):
        if (not self.closed and not self.stop.is_set() and self.process.pid is not None
                and not self.process.is_alive()):
            # Recorded here too: the drain thread may be unable to (blocked on a torn message).
            self.fault.set('check_saw_worker_exit', self.sequence)
        if self.reason or self.closed or self.fault.is_set() or not self.process.is_alive():
            self.reason = self.reason or 'isolated IMU worker failed/exited/overflowed'
            raise ValueError(self.reason)

    def accept(self, packet, received=None):
        if self.reason or self.fault.is_set() or self.closed:
            raise ValueError(self.reason or 'isolated IMU receiver closed/failed')
        received = time.monotonic() if received is None else received
        expired = False
        try:
            if packet['session'] != self.session or packet['sequence'] != self.sequence:
                raise ValueError('isolated IMU IPC sequence/session mismatch')
            sent = packet['sent_monotonic_s']
            if not all(math.isfinite(v) for v in (sent,received)) or min(sent,received)<0 or sent > received:
                raise ValueError('isolated IMU IPC receipt clock mismatch')
            # The age bound holds end to end: packets also wait INSIDE the IPC queue
            # while the consumer is stalled (independent review 2026-12-06).
            if received-sent > MAX_BACKLOG_S:
                expired = True
                raise ValueError('isolated IMU IPC packet older than %.1f s' % MAX_BACKLOG_S)
            if not 0 < len(packet['imu'])+len(packet['clocks']) <= MAX_BATCH_ROWS:
                raise ValueError('isolated IMU malformed/oversize batch')
            latest = dict(self.last)
            for kind in ('imu', 'clocks'):
                for row in packet[kind]:
                    t, arrived = row['t'], row['arrival_monotonic_s']
                    if not all(math.isfinite(v) for v in (t, arrived)) or min(t, arrived)<0 or arrived > sent:
                        raise ValueError('isolated IMU malformed timestamp')
                    if kind in latest:
                        previous_t, previous_arrival = latest[kind]
                        # /clock duplicates are retained for audit, not promoted
                        # into new acquisition labels. Reset/out-of-order is fatal.
                        if t < previous_t or (kind == 'imu' and t == previous_t) or arrived < previous_arrival:
                            raise ValueError('isolated IMU/clock reset or unordered samples')
                    latest[kind] = (t, arrived)
            for kind in ('imu', 'clocks'):
                for row in packet[kind]:
                    self.buffers[kind].append(dict(row, ipc_received_monotonic_s=received,
                                                  ipc_sequence=self.sequence))
                    self.row_counts[kind] += 1
            self.last = latest
            if self.profile:
                if len(self.metrics) == self.metrics.maxlen:
                    self.metric_overflows += 1
                self.metrics.append(dict(sequence=self.sequence, received_monotonic_s=received,
                    sent_monotonic_s=sent, ipc_delivery_s=received-sent,
                    oldest_callback_age_s=received-min(r['arrival_monotonic_s'] for kind in ('imu','clocks') for r in packet[kind]),
                    rows=len(packet['imu'])+len(packet['clocks']),
                    pending_batches=max(0,self.produced.value-self.sequence-1)))
            self.sequence += 1
        except (KeyError, TypeError, ValueError) as exc:
            self.reason = 'isolated IMU IPC invalid: '+str(exc)
            self.fault.set('receiver_packet_expired' if expired else 'receiver_invalid', self.sequence)
            raise ValueError(self.reason) from exc

    def _drain(self):
        while not self.stop.is_set():
            try:
                packet=self.output.get(timeout=.05)
                self.last_drain_get_monotonic_s = time.monotonic()
                if self.stop.is_set():
                    return
                self.accept(packet)
            except queue.Empty:
                if self.stop.is_set():   # close() asked the worker to exit
                    return
                if not self.process.is_alive():
                    self.reason = 'isolated IMU worker exited'
                    self.fault.set('drain_saw_worker_exit', self.sequence)
                    return
            except (ValueError, EOFError, OSError) as exc:
                if self.stop.is_set():
                    return
                self.reason = self.reason or str(exc)
                self.fault.set('drain_error:'+type(exc).__name__, self.sequence)
                return

    def diagnostics(self):
        """First-fault record and worker exit status. Never blocks.

        Read it after close(): the worker's record is only guaranteed complete
        once the worker has exited (exit and reaping order the memory writes,
        which matters on weakly ordered CPUs such as the Pi 5's aarch64).
        """
        return dict(first_fault=self.fault.first(), worker_exitcode=self.process.exitcode,
                    worker_backlog=self.fault.backlog(), backlog_max_age_s=MAX_BACKLOG_S,
                    last_drain_get_monotonic_s=self.last_drain_get_monotonic_s)

    def close(self):
        if self.closed:
            return
        if self.process.pid is not None and not self.process.is_alive() and not self.stop.is_set():
            # The worker ended before close() asked it to (e.g. killed < 1 drain iteration ago).
            self.fault.set('close_saw_worker_exit', self.sequence)
        self.closed = True
        self.stop.set()
        if self.process.pid is not None:
            self.process.join(timeout=3)
            if self.process.is_alive():
                self.process.terminate()
                self.process.join(timeout=2)
            if self.process.is_alive():
                self.process.kill()
                self.process.join(timeout=2)
        if self.thread is not None:
            self.thread.join(timeout=1)
        self.output.close()
        self.output.cancel_join_thread()
        if self.process.pid is not None and self.process.is_alive():
            raise RuntimeError('isolated IMU worker did not stop')
        if self.thread is not None and self.thread.is_alive():
            raise RuntimeError('isolated IMU drain did not stop; source must exit')
