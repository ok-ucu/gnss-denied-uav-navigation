"""Offline synthetic IPC/spawn regressions, NOT ROS or live VIO acceptance."""
import os
import queue
import signal
import subprocess
import sys
import time
import unittest
from pathlib import Path

from isolated_imu import IsolatedImuReceiver, Outbox, put_batch, isolated_imu_args, FLUSH_TARGET_S, MAX_BACKLOG_S
from vio_sensor_capture import BoundedRecords
from run_vio_stream import clock_status


def ordered_fixture(output, stop, fault, produced, session, topic, profile):
    for sequence in range(10):
        now = time.monotonic()
        packet = dict(session=session, sequence=sequence, sent_monotonic_s=now,
            imu=[dict(t=1+sequence*.001, stamp_ns=10**9+sequence*10**6,
                      arrival_monotonic_s=now, f=[0,0,-9.8], gyro=[0,0,0], q=[0,0,0,1])],
            clocks=[dict(t=1+sequence*.001, arrival_monotonic_s=now)])
        if not put_batch(output,fault,produced,packet):return
    stop.wait(10)
    output.cancel_join_thread()


def init_failure_fixture(output, stop, fault, produced, session, topic, profile):
    fault.set()


def exited_fixture(output, stop, fault, produced, session, topic, profile):
    # Unexpected exit without sending an EOF/sentinel must still block.
    return


def outbox_fixture(output, stop, fault, produced, session, topic, profile):
    # Production Outbox at the probe4 cadence (~3 ms per batch), 200 batches.
    outbox = Outbox(output, fault, produced)
    try:
        for sequence in range(200):
            if stop.is_set():
                return
            time.sleep(.003)
            now = time.monotonic()
            packet = dict(session=session, sequence=sequence, sent_monotonic_s=now,
                imu=[dict(t=1+sequence*.001, stamp_ns=10**9+sequence*10**6, arrival_monotonic_s=now,
                          f=(0., 0., -9.8), gyro=(0., 0., 0.), q=(0., 0., 0., 1.))],
                clocks=[dict(t=1+sequence*.001, arrival_monotonic_s=now)])
            if not outbox.send(packet, now):
                return
        while outbox.waiting and not stop.is_set():
            if not outbox.send():
                return
            time.sleep(.003)
        stop.wait(10)
    finally:
        output.cancel_join_thread()


def raising_fixture(output, stop, fault, produced, session, topic, profile):
    # Mirrors ros_imu_clock_worker's exception path without ROS.
    try:
        raise RuntimeError('offline fixture failure')
    except BaseException as exc:
        if not stop.is_set():
            fault.set('worker_exception:'+type(exc).__name__)
        raise


def shared_locks(objects):
    """Every cross-process Lock/RLock reachable from objects (Event, Value, ...)."""
    from multiprocessing import synchronize
    found, seen = [], set()
    def visit(value, depth):
        if id(value) in seen or depth > 4:
            return
        seen.add(id(value))
        if isinstance(value, (synchronize.Lock, synchronize.RLock)):
            found.append(value)
            return
        children = value.values() if isinstance(value, dict) else getattr(value, '__dict__', {}).values()
        for child in list(children):
            visit(child, depth+1)
    for value in objects:
        visit(value, 0)
    return found


def die_holding_shared_locks(objects):
    # As a worker killed (SIGKILL/OOM) inside set()/is_set(): locks never released.
    for lock in shared_locks(objects):
        lock.acquire()
    os._exit(0)


def fault_then_sigkill_fixture(output, stop, fault, produced, session, topic, profile):
    fault.set('fixture_fault_before_kill', 3)
    os.kill(os.getpid(), signal.SIGKILL)


class IsolatedImuTests(unittest.TestCase):
    def receiver(self, target=ordered_fixture, profile=False):
        buffers={name:BoundedRecords(100) for name in ('imu','clocks')}
        receiver=IsolatedImuReceiver(buffers,'/offline_fixture_only',profile,target=target)
        self.addCleanup(receiver.close)
        return receiver,buffers

    def packet(self, receiver, sequence=0, t=1.):
        return dict(session=receiver.session,sequence=sequence,sent_monotonic_s=2.,
                    imu=[dict(t=t,stamp_ns=round(t*1e9),arrival_monotonic_s=1.5,
                              f=[0,0,-9.8],gyro=[0,0,0],q=[0,0,0,1])],
                    clocks=[dict(t=t,arrival_monotonic_s=1.6)])

    def wait_for(self, predicate):
        deadline=time.monotonic()+5
        while not predicate():
            if time.monotonic()>deadline:self.fail('bounded spawned-worker test timed out')
            time.sleep(.01)

    def test_actual_spawn_preserves_order_stamps_and_shuts_down(self):
        receiver,buffers=self.receiver(profile=True)
        receiver.start()
        self.wait_for(lambda:receiver.sequence==10)
        receiver.check()
        rows=buffers['imu'].snapshot()
        self.assertEqual([row['stamp_ns'] for row in rows],[10**9+i*10**6 for i in range(10)])
        self.assertEqual([row['ipc_sequence'] for row in rows],list(range(10)))
        self.assertTrue(all(row['arrival_monotonic_s']<=row['ipc_received_monotonic_s'] for row in rows))
        self.assertEqual(receiver.row_counts,dict(imu=10,clocks=10))
        receiver.close()
        self.assertFalse(receiver.process.is_alive())
        self.assertFalse(receiver.thread.is_alive())
        with self.assertRaises(ValueError):receiver.check()

    def test_original_callback_age_is_not_refreshed_by_ipc(self):
        receiver,buffers=self.receiver(profile=True)
        packet=self.packet(receiver)
        # Delivered 0.9 s after sending (within MAX_BACKLOG_S; 8 s is now a fault).
        receiver.accept(packet,received=2.9)
        row=buffers['imu'].latest()
        self.assertEqual(row['arrival_monotonic_s'],1.5)
        self.assertEqual(row['ipc_received_monotonic_s'],2.9)
        self.assertEqual(row['stamp_ns'],10**9)
        self.assertAlmostEqual(receiver.metrics[0]['ipc_delivery_s'],.9)
        self.assertAlmostEqual(receiver.metrics[0]['oldest_callback_age_s'],1.4)

    def test_sequence_session_reset_nonfinite_and_bad_batch_latch(self):
        for change in ('sequence','session','clock_reset','imu_duplicate','nonfinite','oversize','future'):
            with self.subTest(change=change):
                receiver,buffers=self.receiver()
                receiver.accept(self.packet(receiver),received=3.)
                packet=self.packet(receiver,sequence=1,t=1.01)
                if change=='sequence':packet['sequence']=2
                elif change=='session':packet['session']='retired-session'
                elif change=='clock_reset':packet['clocks'][0]['t']=.5
                elif change=='imu_duplicate':packet['imu'][0]['t']=1.
                elif change=='nonfinite':packet['imu'][0]['t']=float('nan')
                elif change=='oversize':packet['imu']*=129
                elif change=='future':packet['clocks'][0]['arrival_monotonic_s']=4.
                with self.assertRaises(ValueError):receiver.accept(packet,received=3.)
                self.assertEqual(len(buffers['imu'].snapshot()),1)
                with self.assertRaises(ValueError):receiver.accept(self.packet(receiver,1,1.02),received=3.)

    def test_clock_duplicates_are_preserved_without_invented_stamps(self):
        receiver,buffers=self.receiver()
        receiver.accept(self.packet(receiver),received=3.)
        packet=self.packet(receiver,1,1.01);packet['clocks'][0]['t']=1.
        receiver.accept(packet,received=3.)
        self.assertEqual([row['t'] for row in buffers['clocks'].snapshot()],[1.,1.])

    def test_queue_full_is_a_fault_never_silent_drop_or_block(self):
        receiver,_=self.receiver()
        output=queue.Queue(maxsize=1)
        self.assertTrue(put_batch(output,receiver.fault,receiver.produced,{'fixture':1}))
        self.assertFalse(put_batch(output,receiver.fault,receiver.produced,{'fixture':2}))
        self.assertTrue(receiver.fault.is_set())
        self.assertEqual(receiver.produced.value,1)
        self.assertEqual(output.get_nowait(),{'fixture':1})
        with self.assertRaises(ValueError):receiver.check()

    def outbox_packet(self, sequence, sent):
        return dict(session='s', sequence=sequence, sent_monotonic_s=sent, imu=[], clocks=[])

    def test_outbox_keeps_order_without_fault_while_consumer_is_stalled(self):
        receiver,_=self.receiver()
        output=queue.Queue(maxsize=2)
        outbox=Outbox(output,receiver.fault,receiver.produced,max_age_s=1.)
        for sequence in range(5):
            self.assertTrue(outbox.send(self.outbox_packet(sequence,10.),now=10.2))
        self.assertEqual((output.qsize(),len(outbox.waiting),receiver.produced.value),(2,3,2))
        self.assertFalse(receiver.fault.is_set())
        received=[output.get_nowait()['sequence'] for _ in range(2)]
        self.assertTrue(outbox.send(now=10.3))
        received+=[output.get_nowait()['sequence'] for _ in range(2)]
        self.assertTrue(outbox.send(now=10.4))
        received.append(output.get_nowait()['sequence'])
        self.assertEqual(received,[0,1,2,3,4])
        self.assertEqual(receiver.produced.value,5)
        self.assertEqual(receiver.fault.backlog()['peak_batches'],3)

    def test_outbox_expiry_is_a_first_fault_never_a_silent_drop(self):
        receiver,_=self.receiver()
        output=queue.Queue(maxsize=1)
        outbox=Outbox(output,receiver.fault,receiver.produced,max_age_s=1.)
        self.assertTrue(outbox.send(self.outbox_packet(0,10.),now=10.))
        self.assertTrue(outbox.send(self.outbox_packet(1,10.),now=10.5))
        self.assertFalse(outbox.send(now=11.01))
        first=receiver.diagnostics()['first_fault']
        self.assertEqual((first['source'],first['sequence']),('queue_full_backlog_expired',1))
        self.assertEqual(len(outbox.waiting),1)
        self.assertEqual(receiver.produced.value,1)

    def stalled_receiver(self, stall_s):
        buffers={name:BoundedRecords(1000) for name in ('imu','clocks')}
        receiver=IsolatedImuReceiver(buffers,'/offline_fixture_only',target=outbox_fixture)
        self.addCleanup(receiver.close)
        accept=receiver.accept
        stalled=[]
        def stalled_accept(packet, received=None):
            # Consumer-side stall (as a GIL pause) after the first packet; the worker is not paused.
            if not stalled:
                stalled.append(True)
                time.sleep(stall_s)
            return accept(packet, received)
        receiver.accept=stalled_accept
        return receiver,buffers

    def test_spawned_worker_survives_consumer_stall_longer_than_queue(self):
        receiver,buffers=self.stalled_receiver(.3)   # > 32 batches at ~3 ms
        receiver.start()
        self.wait_for(lambda:receiver.sequence==200 or receiver.fault.is_set())
        self.assertFalse(receiver.fault.is_set(),receiver.diagnostics())
        self.assertGreater(receiver.fault.backlog()['peak_batches'],0)
        stamps=[row['t'] for row in buffers['imu'].snapshot()]
        self.assertEqual(stamps,sorted(stamps));self.assertEqual(len(stamps),200)

    def test_spawned_worker_faults_when_stall_exceeds_backlog_age(self):
        receiver,_=self.stalled_receiver(1.6)
        receiver.start()
        self.wait_for(lambda:not receiver.process.is_alive())
        with self.assertRaises(ValueError):receiver.check()
        self.assertEqual(receiver.diagnostics()['first_fault']['source'],'queue_full_backlog_expired')

    @unittest.skipIf(sys.version_info >= (3, 14),
                     'CPython 3.14 incremental GC has no stop-the-world old-generation pass; the VIO runtime '
                     'runs on the container Python 3.12, where this test applies')
    def test_accepted_records_leave_gc_tracking_before_old_generation(self):
        # A full GC must not walk the IMU/clock buffers (vioprobe4: 154 ms GIL stall).
        import gc
        receiver,buffers=self.receiver()
        now=time.monotonic()
        packet=dict(session=receiver.session,sequence=0,sent_monotonic_s=now,
            imu=[dict(t=1.,stamp_ns=10**9,arrival_monotonic_s=now,frame='imu',
                      f=(0.,0.,-9.8),gyro=(0.,0.,0.),q=(0.,0.,0.,1.))],
            clocks=[dict(t=1.,stamp_ns=10**9,arrival_monotonic_s=now)])
        receiver.accept(packet,received=now+.001)
        gc.collect(0);gc.collect(1)
        for kind in ('imu','clocks'):
            self.assertFalse(gc.is_tracked(buffers[kind].latest()),kind)

    def test_first_fault_records_queue_full_and_is_not_overwritten(self):
        receiver,_=self.receiver()
        output=queue.Queue(maxsize=1)
        self.assertIsNone(receiver.diagnostics()['first_fault'])
        self.assertTrue(put_batch(output,receiver.fault,receiver.produced,{'sequence':7}))
        before=time.monotonic()
        self.assertFalse(put_batch(output,receiver.fault,receiver.produced,{'sequence':8}))
        receiver.fault.set('worker_exit_without_stop')
        first=receiver.diagnostics()['first_fault']
        self.assertEqual((first['source'],first['sequence']),('queue_full',8))
        self.assertGreaterEqual(first['monotonic_s'],before)

    def bounded(self, call, limit=2.):
        """Run call in a thread; fail if it does not return within limit seconds."""
        import threading
        box={}
        def run():
            try:box['value']=call()
            except BaseException as exc:box['error']=exc
        thread=threading.Thread(target=run,daemon=True);thread.start();thread.join(limit)
        self.assertFalse(thread.is_alive(),'blocked > %s s: %s'%(limit,call))
        if 'error' in box:raise box['error']
        return box.get('value')

    def test_fault_state_has_no_cross_process_lock(self):
        # A process that dies holding a shared lock blocks every later user of it.
        receiver,_=self.receiver()
        self.assertEqual(shared_locks([receiver.fault,receiver.stop,receiver.produced]),[])

    def test_fault_state_never_blocks_after_a_lock_holder_dies(self):
        # Reviewer repro (2026-12-05): owner exits holding the shared lock; first()
        # did not return within 2 s. Every call must stay bounded.
        import multiprocessing
        receiver,_=self.receiver()
        shared=[receiver.fault,receiver.stop,receiver.produced]
        holder=multiprocessing.get_context('spawn').Process(target=die_holding_shared_locks,args=(shared,))
        holder.start();holder.join(10)
        self.assertEqual(holder.exitcode,0)
        self.bounded(lambda:receiver.fault.set('after_holder_death',7))
        self.assertTrue(self.bounded(receiver.fault.is_set))
        first=self.bounded(receiver.fault.first)
        self.assertEqual((first['source'],first['sequence']),('after_holder_death',7))
        self.bounded(receiver.fault.backlog)
        self.bounded(lambda:receiver.produced.value)
        self.bounded(receiver.stop.is_set)
        self.bounded(receiver.stop.set)
        self.bounded(receiver.diagnostics)

    def test_worker_killed_after_fault_keeps_first_fault_and_exit_status(self):
        receiver,_=self.receiver(target=fault_then_sigkill_fixture)
        receiver.start()
        self.wait_for(lambda:not receiver.process.is_alive())
        with self.assertRaises(ValueError):receiver.check()
        self.bounded(receiver.close,10.)
        diagnostics=self.bounded(receiver.diagnostics)
        self.assertEqual((diagnostics['first_fault']['source'],diagnostics['first_fault']['sequence']),
                         ('fixture_fault_before_kill',3))
        self.assertEqual(diagnostics['worker_exitcode'],-signal.SIGKILL)

    def test_health_check_records_a_silent_worker_exit(self):
        # If the drain thread cannot report (e.g. blocked on a torn IPC message),
        # the health check itself records the first fault.
        receiver,_=self.receiver(target=exited_fixture)
        receiver.process.start()          # no drain thread
        self.wait_for(lambda:not receiver.process.is_alive())
        with self.assertRaises(ValueError):receiver.check()
        self.assertEqual(receiver.diagnostics()['first_fault']['source'],'check_saw_worker_exit')

    def test_outbox_never_delivers_a_packet_older_than_the_limit(self):
        # Reviewer repro (2026-12-05): the queue freed after 2 s and a 2 s old
        # packet was delivered with a 1 s limit and no fault.
        receiver,_=self.receiver()
        output=queue.Queue(maxsize=1);output.put('consumer stalled')
        outbox=Outbox(output,receiver.fault,receiver.produced,max_age_s=1.)
        self.assertTrue(outbox.send(self.outbox_packet(0,0.),now=0.))
        output.get_nowait()               # consumer resumes after 2 s
        self.assertFalse(outbox.send(now=2.))
        self.assertEqual(output.qsize(),0)
        self.assertEqual(receiver.produced.value,0)
        first=receiver.fault.first()
        self.assertEqual((first['source'],first['sequence']),('queue_full_backlog_expired',0))

    def test_receiver_never_accepts_a_packet_older_than_the_limit(self):
        # Independent review (2026-12-06): packets also age INSIDE the 32-slot IPC
        # queue while the consumer is stalled; the 1 s bound must hold end to end.
        receiver,buffers=self.receiver()
        receiver.accept(self.packet(receiver,0,1.),received=2.+MAX_BACKLOG_S)   # exactly at the limit
        late=self.packet(receiver,1,1.001)
        with self.assertRaises(ValueError):receiver.accept(late,received=2.+MAX_BACKLOG_S+.01)
        self.assertEqual(len(buffers['imu'].snapshot()),1)
        first=receiver.fault.first()
        self.assertEqual((first['source'],first['sequence']),('receiver_packet_expired',1))

    def test_spawned_consumer_stall_just_over_the_limit_is_a_fault(self):
        receiver,_=self.stalled_receiver(1.05)   # Outbox head < 1 s; packets in the IPC queue itself > 1 s
        receiver.start()
        self.wait_for(lambda:receiver.fault.is_set())
        self.assertIn(receiver.diagnostics()['first_fault']['source'],
                      ('receiver_packet_expired','queue_full_backlog_expired'))

    def test_fault_flag_is_set_even_if_recording_fails(self):
        receiver,_=self.receiver()
        with self.assertRaises(ValueError):receiver.fault.set('bad_sequence','not-a-number')
        self.assertTrue(receiver.fault.is_set())

    def test_close_records_a_worker_that_already_exited(self):
        # Killed less than one drain iteration before close(): still latched.
        receiver,_=self.receiver(target=exited_fixture)
        receiver.process.start()
        self.wait_for(lambda:not receiver.process.is_alive())
        receiver.close()
        self.assertEqual(receiver.diagnostics()['first_fault']['source'],'close_saw_worker_exit')

    def test_outbox_checks_age_before_every_delivery(self):
        receiver,_=self.receiver()
        output=queue.Queue(maxsize=1);output.put('consumer stalled')
        outbox=Outbox(output,receiver.fault,receiver.produced,max_age_s=1.)
        self.assertTrue(outbox.send(self.outbox_packet(0,0.),now=0.))
        output.get_nowait()
        self.assertTrue(outbox.send(now=1.))        # exactly at the limit: delivered
        self.assertEqual(output.get_nowait()['sequence'],0)
        output.put('consumer stalled')
        self.assertTrue(outbox.send(self.outbox_packet(1,1.),now=1.))
        output.get_nowait()
        # A new packet arrives while the older one has expired: neither is sent.
        self.assertFalse(outbox.send(self.outbox_packet(2,2.5),now=2.5))
        self.assertEqual(output.qsize(),0)
        self.assertEqual(receiver.fault.first()['sequence'],1)
        self.assertGreaterEqual(receiver.fault.backlog()['peak_age_s'],1.5)

    def test_flush_target_keeps_clock_level_with_frames(self):
        # The source rejects a frame whose newest received /clock is behind its
        # stamp. At 10 ms batching /clock lagged frames by 1-6 ms and 108-145 of
        # ~580 frames were rejected (rog, 2026-12-05); at 3 ms none were.
        # A source stall no longer overflows the queue: the Outbox absorbs it.
        self.assertLessEqual(FLUSH_TARGET_S,.003)

    def test_ipc_metric_records_cover_a_probe_with_margin(self):
        # One metric per accepted batch, about one batch per FLUSH_TARGET_S:
        # 17.9k in the 60 s probe at 3 ms (rog). Require room for 90 s.
        receiver,_=self.receiver()
        self.assertGreaterEqual(receiver.metrics.maxlen,90/FLUSH_TARGET_S)

    def test_ipc_metric_records_scale_with_run_duration(self):
        # A 200 s rog run overflowed the fixed 40k records (no_record_overflow).
        buffers={name:BoundedRecords(100) for name in ('imu','clocks')}
        receiver=IsolatedImuReceiver(buffers,'/offline_fixture_only',True,target=ordered_fixture,duration_s=600)
        self.addCleanup(receiver.close)
        self.assertGreaterEqual(receiver.metrics.maxlen,1.5*600/FLUSH_TARGET_S)

    def test_requested_stop_is_not_reported_as_worker_exit(self):
        # close() sets stop while the drain thread waits in get(); the worker then
        # exits normally before get() times out. That is shutdown, not a fault.
        receiver,_=self.receiver()
        class StoppingQueue:
            def get(self, timeout):
                receiver.stop.set();raise queue.Empty
        class Exited:
            def is_alive(self):return False
        output,process=receiver.output,receiver.process
        receiver.output,receiver.process=StoppingQueue(),Exited()
        try:
            receiver._drain()
        finally:
            receiver.output,receiver.process=output,process
        self.assertFalse(receiver.fault.is_set())
        self.assertIsNone(receiver.reason)
        self.assertIsNone(receiver.fault.first())

    def test_first_fault_distinguishes_worker_exception_from_exit(self):
        for target,source,code in ((raising_fixture,'worker_exception:RuntimeError',1),
                                   (exited_fixture,'drain_saw_worker_exit',0)):
            with self.subTest(target=target.__name__):
                receiver,_=self.receiver(target)
                receiver.start()
                self.wait_for(lambda:not receiver.process.is_alive() and receiver.fault.is_set())
                receiver.close()
                diagnostics=receiver.diagnostics()
                self.assertEqual(diagnostics['first_fault']['source'],source)
                self.assertEqual(diagnostics['worker_exitcode'],code)

    def test_worker_death_and_startup_failure_block_snapshot_and_latest(self):
        for target in (init_failure_fixture,exited_fixture):
            with self.subTest(target=target.__name__):
                receiver,buffers=self.receiver(target)
                receiver.start()
                self.wait_for(lambda:not receiver.process.is_alive())
                for buf in buffers.values():buf.check_health=receiver.check
                with self.assertRaises(ValueError):buffers['imu'].snapshot()
                with self.assertRaises(ValueError):buffers['clocks'].latest()
                receiver.close()
                self.assertFalse(receiver.thread.is_alive())

    def test_flag_opt_in_and_all_entry_points_parse_without_ros(self):
        self.assertEqual(isolated_imu_args(False),[])
        self.assertEqual(isolated_imu_args(True),['--isolated-imu'])
        integration=Path(__file__).resolve().parents[1]
        for name in ('launch_phase1.py','run_phase1_validation.py','run_latency_matrix.py','run_vio_stream.py'):
            result=subprocess.run([sys.executable,'-B',str(integration/name),'--help'],capture_output=True,text=True,timeout=10)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertIn('--isolated-imu',result.stdout)

    def test_clock_diagnostic_distinguishes_receipt_delay_and_clock_lag(self):
        self.assertTrue(clock_status(1.,dict(t=1.02,arrival_monotonic_s=9.99),10.)['valid'])
        lag=clock_status(1.,dict(t=.999,arrival_monotonic_s=9.99),10.)
        self.assertEqual(lag['reasons'],['simulation clock behind frame'])
        stale=clock_status(1.,dict(t=1.02,arrival_monotonic_s=9.),10.)
        self.assertEqual(stale['reasons'],['callback receipt stale/future/nonfinite'])
        late_ipc=clock_status(1.,dict(t=1.02,arrival_monotonic_s=9.,ipc_received_monotonic_s=10.),10.)
        self.assertFalse(late_ipc['valid'])
        self.assertEqual(late_ipc['ipc_delivery_s'],1.)
        self.assertFalse(clock_status(1.,dict(t=1.181,arrival_monotonic_s=9.99),10.,limit=.18)['valid'])
        self.assertTrue(clock_status(1.,dict(t=1.181,arrival_monotonic_s=9.99),10.,limit=.2)['valid'])



class ClockDeferralTests(unittest.TestCase):
    """fixB1: frames 1 ms sim ahead of /clock were rejected and restarted readiness."""
    class Clocks:
        def __init__(self, values): self.values = list(values)
        def latest(self):
            value = self.values.pop(0) if len(self.values) > 1 else self.values[0]
            return None if value is None else dict(t=value)

    def run_wait(self, values, stamp=1., poses=None):
        from run_vio_stream import wait_for_clock
        clock = [0.]
        def sleep(s): clock[0] += s
        return wait_for_clock(self.Clocks(values), stamp, None if poses is None else self.Clocks(poses),
                              now=lambda: clock[0], sleep=sleep)

    def test_waits_for_late_pose_within_window(self):
        # fixC2 78.0 s: clock in time, newest pose older than the 50 ms height window.
        waited = self.run_wait([1.01], poses=[.94, .94, .96])
        self.assertAlmostEqual(waited, .002)
        self.assertIsNone(self.run_wait([1.01], poses=[.96]))   # pose already fresh enough
        self.assertIsNone(self.run_wait([1.01], poses=[.9]))    # 50 ms beyond window: not a race
        self.assertIsNone(self.run_wait([1.01], poses=[None]))

    def test_waits_until_clock_reaches_frame(self):
        waited = self.run_wait([.999, .999, .999, 1.])
        self.assertAlmostEqual(waited, .003)

    def test_wait_is_bounded_and_checks_still_decide(self):
        waited = self.run_wait([.999])
        self.assertGreaterEqual(waited, .05)
        self.assertLess(waited, .052)
        self.assertEqual(clock_status(1., dict(t=.999, arrival_monotonic_s=9.99), 10.)['reasons'],
                         ['simulation clock behind frame'])

    def test_no_deferral_when_clock_ahead_missing_or_far_behind(self):
        self.assertIsNone(self.run_wait([1.]))
        self.assertIsNone(self.run_wait([1.05]))
        self.assertIsNone(self.run_wait([None]))
        self.assertIsNone(self.run_wait([.97]))   # 30 ms lag: not a delivery race


if __name__=='__main__':
    unittest.main()
