"""Dedicated ROS IMU executor plus independent native IMU witness. No output VIO."""
from collections import deque
import json
import os
import queue
import signal
import subprocess
import threading
import time
from stage_timing import sample,stage,mark,critical_stage,trace_span,FrameQueueLock
from isolated_imu import QUEUE_BATCHES, FLUSH_TARGET_S


STREAMED = ('imu', 'native_imu', 'poses', 'clocks')


def frame_record(frame):
    """(stamp, wall, age) of a polled (gray, stamp, wall, age) frame, without the image.

    The frames buffer is only counted (overflow is a fault) and never read back,
    so it must not keep each image alive.
    """
    return tuple(frame[1:])


class RecordSink:
    """Streams every appended record to a JSONL file from a background thread.

    The capture keeps only a short window in memory; the evidence file holds the
    whole run and needs no end-of-run export burst. Records must not be mutated
    after append (callers build them completely first). put() never blocks or
    serializes on the caller's (time-critical) thread.
    """
    def __init__(self, path, period_s=.2):
        self.path = path; self.period = period_s
        self.queue = queue.SimpleQueue(); self.written = 0; self.error = None
        self.file = open(path, 'x'); self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name='record-sink:'+str(path), daemon=True)
        self.thread.start()

    def put(self, item):
        self.queue.put(item)

    def _drain(self):
        lines = []
        while True:
            try:
                lines.append(json.dumps(self.queue.get_nowait())+'\n')
            except queue.Empty:
                break
        if lines:
            self.file.write(''.join(lines)); self.written += len(lines)

    def _run(self):
        try:
            while not self.stop.wait(self.period):
                self._drain()
            self._drain()
        except Exception as exc:  # reported by close(); the run's evidence is then incomplete
            self.error = exc

    def close(self):
        """Write everything queued, close the file; raise if the sink failed."""
        self.stop.set(); self.thread.join()
        if self.error is None:
            try:
                self._drain()
            except Exception as exc:
                self.error = exc
        self.file.close()
        if self.error is not None:
            raise RuntimeError('evidence sink %s failed: %s' % (self.path, self.error))
        return self.written


class BoundedRecords:
    """Bounded record buffer with absolute indices (base = index of items[0]).

    Default: a full buffer is an overflow (dropped), a fault for consumers.
    rolling=True: a full buffer evicts its oldest record (evicted), so a run is
    not limited by capacity. Eviction is still a loss (dropped) when consumer()
    returns an index <= the evicted record's, i.e. it was not yet consumed.
    consumer() returns None when no record is needed (warmup, reset).
    """
    def __init__(self, capacity, label=None, rolling=False, sink=None):
        if capacity <= 0:
            raise ValueError('capacity must be positive')
        self.items = deque(maxlen=capacity)
        self.dropped = 0
        self.evicted = 0
        self.base = 0
        self.rolling = rolling
        self.consumer = None
        self.lock = threading.Lock()
        self.label=label
        self.check_health = None
        self.sink = sink

    def append(self, item):
        with self.lock:
            if len(self.items) == self.items.maxlen:
                needed = self.consumer() if self.rolling and self.consumer is not None else None
                if self.rolling and (needed is None or needed > self.base):
                    self.evicted += 1
                else:
                    self.dropped += 1
                self.base += 1
            self.items.append(item)
            if self.sink is not None:
                self.sink.put(item)

    def window(self):
        """(base, records): one consistent copy with the absolute index of its first record."""
        if self.check_health is not None:
            self.check_health()
        with self.lock:
            return self.base, list(self.items)

    def snapshot(self):
        if self.check_health is not None:
            self.check_health()
        with critical_stage('source_buffer_snapshot',buffer=self.label) as metrics:
            before=time.monotonic_ns() if metrics else None
            with self.lock:
                if metrics:metrics.update(lock_wait_ns=time.monotonic_ns()-before,size=len(self.items))
                return list(self.items)

    def latest(self):
        if self.check_health is not None:
            self.check_health()
        with self.lock:
            return self.items[-1] if self.items else None

    def tail_from(self, index, limit=None):
        """Items at absolute index >= index, without copying the whole buffer.

        Absolute indices: window() base + position. An index before the
        window raises ValueError (fail closed). Cost is O(new items), so the
        between-frame IMU pre-integration can call it every loop iteration.
        """
        if self.check_health is not None:
            self.check_health()
        with self.lock:
            start = max(0, index)-self.base
            if start < 0:
                raise ValueError('index before buffer window')
            n = len(self.items) if limit is None else min(len(self.items), start+limit)
            return [self.items[i] for i in range(start, n)]


def recovery_ready(samples, now, not_before, stable_span=.25, max_gap=.02):
    import math
    if not all(math.isfinite(v) for v in (now,not_before,stable_span,max_gap)) or stable_span<=0 or max_gap<=0:
        raise ValueError('Invalid recovery timing')
    if now<not_before:
        return False
    recent=[m['t'] for m in samples if now-stable_span-max_gap<=m['t']<=now]
    return (len(recent)>=2 and recent[-1]-recent[0]>=stable_span-1e-9
            and now-recent[-1]<=.005
            and all(0<b-a<=max_gap+1e-9 for a,b in zip(recent,recent[1:])))


def start_sensor_bridge(command, log, probe_owned=False):
    """Only the bounded launcher opts into its retained source PGID."""
    if probe_owned and (os.getpgrp()!=os.getpid() or os.getsid(0)!=os.getpid()):
        raise RuntimeError('Probe bridge requires a dedicated source session/process group leader')
    return subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,
                            start_new_session=not probe_owned)


def stop_sensor_bridge(bridge, probe_owned=False):
    if not probe_owned:
        # Preserve the existing lifecycle of all other capture modes.
        os.killpg(bridge.pid,signal.SIGTERM)
        bridge.wait(timeout=5)
        return
    # Never signal our own shared group here: it includes the source process.
    # The bounded launcher retains that PGID and cleans all surviving children,
    # including if this source is killed before entering its finally block.
    if bridge.poll() is None:
        bridge.terminate()
    try:
        status = bridge.wait(timeout=5)
    except subprocess.TimeoutExpired:
        bridge.kill()
        bridge.wait(timeout=5)
        raise
    if status not in (0, -signal.SIGTERM):
        raise subprocess.CalledProcessError(status, bridge.args)


def capture(camera, imu_topic, duration, output_dir, frame_handler=None, tick_handler=None,
            profile=False, async_diagnostics=False, reliable_camera=False, isolated_imu=False,
            probe_owned_bridge=False, superseded_handler=None, imu_consumer=None):
    import cv2
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import Imu, Image
    from rosgraph_msgs.msg import Clock
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.imu_pb2 import IMU
    from vio_ros_source import RosFrameSource
    cv2.setNumThreads(1)
    # Rolling windows: old records are evicted, so a run is not limited by capacity;
    # only an unconsumed IMU record lost is an overflow. Consumers read only the tail
    # (IMU from the last consumed index, the latest clock, a pose <= 0.05 s old), so
    # ~10 s at 1 kHz is ample. Every record is streamed to <key>.jsonl as it arrives:
    # the files hold the whole run, memory stays flat and no export burst follows.
    # (Was 120 s in memory and an end-of-run export: ~1.5 GB and ~170 MB written at
    # the end of a 300 s run, which starved the shared physics container.)
    sinks = {key: RecordSink(output_dir/(key+'.jsonl')) for key in STREAMED}
    buffers = {key: BoundedRecords(size,key,rolling=True,sink=sinks.get(key)) for key, size in
               [('imu',10000),('native_imu',10000),('poses',10000),('clocks',10000),('frames',1500)]}
    buffers['imu'].consumer=imu_consumer
    dedicated_topic='/integration/vio_imu'
    bridge_config=output_dir/'sensor_bridge.yaml'
    bridge_config.write_text(f"""- ros_topic_name: {dedicated_topic}
  gz_topic_name: {imu_topic}
  ros_type_name: sensor_msgs/msg/Imu
  gz_type_name: gz.msgs.IMU
  direction: GZ_TO_ROS
  publisher_queue: 4096
  subscriber_queue: 4096
- ros_topic_name: /clock
  gz_topic_name: /clock
  ros_type_name: rosgraph_msgs/msg/Clock
  gz_type_name: gz.msgs.Clock
  direction: GZ_TO_ROS
  publisher_queue: 4096
  subscriber_queue: 4096
""")
    bridge_log=(output_dir/'clock_bridge.log').open('x')
    # In the probe, own the bridge itself so wait() reaps it, not a ros2 run wrapper.
    bridge_command = (['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge'] if probe_owned_bridge
                      else ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge'])
    bridge_command += ['--ros-args', '-r', '__node:=vio_sensor_bridge', '-p', 'config_file:=' + str(bridge_config)]
    bridge = start_sensor_bridge(bridge_command, bridge_log, probe_owned=probe_owned_bridge)
    source=None; receiver=None; executor=None; thread=None; isolated=None
    from vio_frame_slot import SlotAccounting
    slot=SlotAccounting()
    # Frame handlers may read which frame is waiting (IMU pre-integration bound).
    buffers['frames'].slot=slot
    load_records=[]; next_load=0.; endpoints=[];camera_endpoints=[];clock_endpoints=[];clock_graph=[]
    buffers['clocks'].publishers=[]
    native=Node()
    camera_records=BoundedRecords(10000)
    native_camera_records=BoundedRecords(10000)
    class MeasuredSource(RosFrameSource):
        def _cb(self, msg):
            begin=time.monotonic()
            ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            mark('camera_callback_entry',source_ns=ns)
            with sample(ns),critical_stage('source_camera_callback'),stage('camera_callback'):
                super()._cb(msg)
            camera_records.append(dict(t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
                                       arrival_monotonic_s=begin,callback_end_monotonic_s=time.monotonic()))
    class ReliableSource(MeasuredSource if profile else RosFrameSource):
        def __init__(self,topic,node_name='vio_camera_capture',use_sim_time=True):
            # RosFrameSource starts spin() inside its constructor. Destroying its
            # subscription afterwards races the active wait-set (InvalidHandle).
            # Construct our ROS endpoint before starting its OWN executor; reuse
            # teammate _cb/image conversion/poll unchanged. No global monkeypatch.
            from rclpy.parameter import Parameter
            self._rclpy=rclpy
            if not rclpy.ok():rclpy.init()
            overrides=[Parameter('use_sim_time',Parameter.Type.BOOL,use_sim_time)]
            self.node=rclpy.create_node(node_name,parameter_overrides=overrides)
            self._latest=None
            self._lock=FrameQueueLock(self) if profile else threading.Lock()
            self.n_frames=self.n_unsupported=self.n_bad_age=0
            self.node.create_subscription(Image,topic,self._cb,
                QoSProfile(depth=32,reliability=ReliabilityPolicy.RELIABLE))
            self._executor=SingleThreadedExecutor();self._executor.add_node(self.node)
            self._thread=threading.Thread(target=self._executor.spin,daemon=True)
            self._thread.start()

        def close(self):
            self._executor.shutdown();self._thread.join(timeout=3)
            self.node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
    if profile:
        from gz.msgs10.image_pb2 import Image as NativeImage
        def camera_cb(msg):
            mark('native_camera_arrival',source_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nsec)
            native_camera_records.append(dict(t=msg.header.stamp.sec+msg.header.stamp.nsec*1e-9,
                                               arrival_monotonic_s=time.monotonic()))
        native.subscribe(NativeImage,camera,camera_cb)
    sampler_stop=threading.Event();sampler_thread=None;stack_thread=None
    def sample_load():
        begin=time.monotonic();ticks=[]
        from pathlib import Path
        for entry in Path('/proc').iterdir():
            if entry.name.isdigit():
                try:
                    fields=(entry/'stat').read_text().rsplit(')',1)[1].split()
                    ticks.append({'pid':int(entry.name),'utime':int(fields[11]),'stime':int(fields[12]),'rss_pages':int(fields[21])})
                except (OSError,ValueError,IndexError):pass
        proc=subprocess.run(['ps','-eo','pid,pcpu,pmem,rss,args'],capture_output=True,text=True,timeout=3)
        load_records.append(dict(cpu_ticks=ticks,clock_ticks_per_second=os.sysconf('SC_CLK_TCK'),
                                 arrival_monotonic_s=begin,processes=proc.stdout,
                                 sampling_wall_s=time.monotonic()-begin))
    def background_load():
        while not sampler_stop.is_set():
            try:sample_load()
            except (OSError,subprocess.TimeoutExpired) as exc:
                load_records.append(dict(error=str(exc),arrival_monotonic_s=time.monotonic()))
            sampler_stop.wait(1.)

    def consumer_stacks(tid):
        import sys
        while not sampler_stop.wait(.02):
            frame=sys._current_frames().get(tid)
            stack=[]
            for _ in range(10):
                if frame is None:break
                stack.append([frame.f_code.co_filename.rsplit('/',1)[-1],frame.f_code.co_name,frame.f_lineno])
                frame=frame.f_back
            mark('source_consumer_stack',stack=stack)

    # Tuples, not lists: buffered records hold only immutable atoms, so CPython
    # untracks them before the old generation and a full GC need not walk them.
    def q(q):return (q.x,q.y,q.z,q.w)
    def vec(v):return (v.x,v.y,v.z)
    def pose_cb(msg):
        buffers['poses'].append({'t':msg.header.stamp.sec+msg.header.stamp.nsec*1e-9,
                                'arrival_monotonic_s':time.monotonic(),
                                'poses':tuple({'name':p.name,'id':p.id,'p':vec(p.position),
                                               'q':q(p.orientation)} for p in msg.pose)})
    def native_cb(msg):
        buffers['native_imu'].append({'t':msg.header.stamp.sec+msg.header.stamp.nsec*1e-9,
                                      'arrival_monotonic_s':time.monotonic(),
                                      'f':vec(msg.linear_acceleration),
                                      'gyro':vec(msg.angular_velocity),'q':q(msg.orientation)})
    def imu_cb(msg):
        start=time.monotonic()
        cpu_start=time.thread_time_ns() if profile else None
        row={'t':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
             'arrival_monotonic_s':start,'frame':msg.header.frame_id,
             'f':vec(msg.linear_acceleration),'gyro':vec(msg.angular_velocity),'q':q(msg.orientation)}
        row['callback_build_s']=time.monotonic()-start
        if profile:  # complete the record before append: the sink serializes it asynchronously
            row.update(callback_end_host_ns=time.monotonic_ns(),callback_thread_cpu_ns=time.thread_time_ns()-cpu_start,
                       receipt_thread_id=threading.get_native_id())
        buffers['imu'].append(row)
    def clock_cb(msg):
        buffers['clocks'].append({'t':msg.clock.sec+msg.clock.nanosec*1e-9,
                                  'arrival_monotonic_s':time.monotonic()})
    native.subscribe(Pose_V,'/world/iris_runway/dynamic_pose/info',pose_cb)
    native.subscribe(IMU,imu_topic,native_cb)
    try:
        base=(ReliableSource if reliable_camera else MeasuredSource if profile else RosFrameSource)
        class AccountedSource(base):
            # Latest-only slot policy unchanged; only record which stamps entered it.
            def _cb(self, msg):
                before=self.n_frames
                super()._cb(msg)
                if self.n_frames!=before:
                    slot.arrived(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec)
        source=AccountedSource(camera,node_name='vio_camera_capture',use_sim_time=True)
        receiver=rclpy.create_node('vio_dedicated_imu_receiver')
        qos=QoSProfile(depth=4096,reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE)
        if isolated_imu:
            from isolated_imu import IsolatedImuReceiver
            isolated=IsolatedImuReceiver(buffers,dedicated_topic,profile,duration_s=duration)
            isolated.start()
            for name in ('imu','clocks'):
                buffers[name].check_health=isolated.check
        else:
            sub=receiver.create_subscription(Imu,dedicated_topic,imu_cb,qos)
            clock_sub=receiver.create_subscription(Clock,'/clock',clock_cb,qos)
            executor=SingleThreadedExecutor();executor.add_node(receiver)
            thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
        if async_diagnostics:
            sampler_thread=threading.Thread(target=background_load,daemon=True);sampler_thread.start()
        if profile:
            stack_thread=threading.Thread(target=consumer_stacks,args=(threading.get_ident(),),daemon=True)
            stack_thread.start()
        start=time.monotonic()
        mark('sensor_capture_started')
        while time.monotonic()-start<duration:
            with trace_span('source_poll') as poll_trace:
                frame=source.poll()
                if frame is not None:poll_trace['source_ns']=round(frame[1]*1e9)
            if frame is not None:
                buffers['frames'].append(frame_record(frame))
                replaced=slot.consumed(round(frame[1]*1e9))
                if replaced and superseded_handler is not None:
                    superseded_handler(replaced, frame)
                if frame_handler is not None:
                    frame_handler(frame, buffers)
            if tick_handler is not None:
                with trace_span('source_tick'):
                    tick_handler(buffers)
            if time.monotonic()>=next_load:
                observed_clock=[dict(node=e.node_name,namespace=e.node_namespace,
                    gid=bytes(e.endpoint_gid).hex(),qos=str(e.qos_profile))
                    for e in receiver.get_publishers_info_by_topic('/clock')]
                if observed_clock!=clock_endpoints:
                    clock_endpoints=observed_clock
                    clock_graph.append(dict(host_monotonic_s=time.monotonic(),publishers=clock_endpoints))
                    buffers['clocks'].publishers=clock_endpoints
                if not endpoints:
                    endpoints=[{'node':e.node_name,'qos':str(e.qos_profile),'depth':e.qos_profile.depth,
                                'reliability':str(e.qos_profile.reliability)}
                               for e in receiver.get_publishers_info_by_topic(dedicated_topic)]
                if not camera_endpoints:
                    camera_endpoints=[dict(node=e.node_name,reliability=str(e.qos_profile.reliability))
                                      for e in receiver.get_publishers_info_by_topic(camera)]
                if not async_diagnostics:sample_load()
                next_load=time.monotonic()+1.
            with trace_span('source_loop_sleep',slow_ns=10_000_000):
                time.sleep(.002)
    finally:
        mark('sensor_capture_finished')
        shutdown_error=None
        sampler_stop.set()
        if sampler_thread:sampler_thread.join(timeout=5)
        if stack_thread:stack_thread.join(timeout=2)
        if isolated is not None:
            try:
                isolated.close()
            except RuntimeError as exc:
                # Still stop the owned ROS/bridge resources below. The failed
                # worker session remains unhealthy and cannot publish again.
                isolated.reason=str(exc)
                isolated.fault.set('close_error:'+type(exc).__name__)
                shutdown_error=exc
            finally:
                # Capture has finished: evidence export only.
                for name in ('imu','clocks'):
                    buffers[name].check_health=None
        if executor:executor.shutdown()
        if thread:thread.join(timeout=3)
        if receiver:receiver.destroy_node()
        if source:source.close()
        stop_sensor_bridge(bridge,probe_owned=probe_owned_bridge);bridge_log.close()
        streamed={};sink_error=None
        for key,sink in sinks.items():  # producers have stopped: flush the whole-run evidence
            try:
                streamed[key]=sink.close()
            except RuntimeError as exc:
                sink_error=sink_error or exc
        if shutdown_error is not None:
            with (output_dir/'isolated_shutdown_error.txt').open('x') as error:
                error.write(str(shutdown_error)+'\n')
                # diagnostics() never blocks: keep the first fault and exit status.
                error.write(json.dumps(dict(isolated.diagnostics(),worker_fault=isolated.fault.is_set()),default=str)+'\n')
            raise shutdown_error
        if sink_error is not None:
            raise sink_error
    (output_dir/'process_load.json').write_text(json.dumps(load_records,indent=2)+'\n')
    if profile:
        for name,buffer in [('ros_camera',camera_records),('native_camera',native_camera_records)]:
            with (output_dir/(name+'.jsonl')).open('x') as f:
                for row in buffer.snapshot():f.write(json.dumps(row)+'\n')
    result={name:buffer.snapshot() for name,buffer in buffers.items()}
    result['buffer_overflows']={name:buffer.dropped for name,buffer in buffers.items()}
    result['buffer_evicted']={name:buffer.evicted for name,buffer in buffers.items()}
    result['streamed_rows']=streamed
    result['qos']={'depth':4096,'reliability':'RELIABLE','publisher_endpoints':endpoints,'imu_topic':dedicated_topic,'publisher_queue':4096,'subscriber_queue':4096,'executor':'dedicated IMU+clock, separate from image conversion'}
    result['qos']['isolated_imu_process']=isolated_imu
    result['camera_slot']=dict(policy='latest-only (older frames superseded)',superseded=slot.superseded,
                               accounting_overflowed=slot.overflowed)
    result['qos']['clock_publishers']=clock_graph
    result['isolated_imu']=None if isolated is None else dict(
        worker_pid=isolated.process.pid,batches=isolated.sequence,rows=isolated.row_counts,
        failure=isolated.reason,worker_fault=isolated.fault.is_set(),
        produced_batches=isolated.produced.value,
        queued_unconsumed_batches=max(0,isolated.produced.value-isolated.sequence),
        shutdown_tail_flushed=False,
        queue_batch_bound=QUEUE_BATCHES,flush_target_s=FLUSH_TARGET_S,delivery_bound_established=False,
        **isolated.diagnostics(),
        ipc_metrics=list(isolated.metrics),metric_overflows=isolated.metric_overflows,
        worker_stopped=not isolated.process.is_alive())
    result['camera_profile']=dict(enabled=profile,ros_callbacks=source.n_frames,
        unsupported=source.n_unsupported,bad_age=source.n_bad_age,
        reader_reliability='RELIABLE' if reliable_camera else 'BEST_EFFORT',reader_depth=32 if reliable_camera else 5,
        publisher_endpoints=camera_endpoints,
        ros_record_overflows=camera_records.dropped,native_record_overflows=native_camera_records.dropped)
    return result
