"""Garbage-collection policy for the long-running VIO sources (SITL and Pi 5).

Host stalls of 100-250 ms recurred 43, 54.5, 69.5 and 88 s after source start
in every SITL run (ratio about 1.27: CPython runs a full collection when the
number of long-lived objects grows by 25 %). The IMU/clock buffers hold about
120k records, so each full pass grows; in fixG2/G3/H2/I1/I3 the 88 s pass
restarted readiness (610-707 ms gap). With full collection deferred (fixJ1-3)
the longest gap in the whole run was 110.6-111.7 ms and no young-generation
pause reached 10 ms. The records hold no reference cycles, so reference
counting frees them without a full pass.

Safety owner decision (2026-11-25): always on, SITL and hardware.
"""
import gc
import time

FULL_GC_THRESHOLD = 10**9


def defer_full_gc():
    """Collect once, freeze what exists, and stop automatic generation-2 collections."""
    gc.collect()
    gc.freeze()
    young, middle, _ = gc.get_threshold()
    gc.set_threshold(young, middle, FULL_GC_THRESHOLD)


def watch_gc_pauses(mark, minimum_s=.01):
    """Diagnostics: call mark('gc_pause', ...) for every collection of at least minimum_s."""
    started = {}

    def callback(phase, info):
        if phase == 'start':
            started['t'] = time.monotonic()
        elif 't' in started:
            duration = time.monotonic()-started.pop('t')
            if duration >= minimum_s:
                mark('gc_pause', generation=info.get('generation'), duration_s=duration,
                     collected=info.get('collected'))
    gc.callbacks.append(callback)
    return callback
