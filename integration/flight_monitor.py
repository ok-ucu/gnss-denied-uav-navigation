"""Host-side F1 flight monitor. Its ONLY action is stopping the owned VIO process.

GT stays out of the transport/interlock: the monitor reads files the VIO and the
transport already write, and on a breach stops the VIO. The interlock then
closes (VIO watchdog / producer reset) and the flight automaton lands at once,
the same path E5 proved live. It never sends anything to the FCU.

* loss scenario: stop the VIO vio_loss_after_hover_s after HOVER starts.
* GT abort: |VIO - GT| horizontal (relative to the pose at ARM) > gt_abort_m
  while airborne. The VIO estimate is what the FCU receives as vision.
* monitor failure: stop the VIO (fail closed).
"""
import json
import math
from pathlib import Path
import threading
import time

AIRBORNE = ('ARM', 'CLIMB', 'HOVER', 'TRANSIT', 'HOVER_B', 'LAND', 'EMERGENCY_LAND')
# GT abort before LAND only: near touchdown the downward VIO may lose features by design
# (the automaton's near-ground LAND rule); a LAND is already the abort action.
GT_ABORT_STATES = ('ARM', 'CLIMB', 'HOVER', 'TRANSIT', 'HOVER_B')  # route states watched too


def finite(value):
    """JSON-safe copy: non-finite floats at any depth become None."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite(v) for v in value]
    return value


class Tail:
    """Complete JSON lines appended since the last read; partial lines wait."""
    def __init__(self, path):
        self.path = Path(path); self.offset = 0

    def rows(self):
        if not self.path.exists():
            return []
        with self.path.open('rb') as f:
            f.seek(self.offset); data = f.read()
        end = data.rfind(b'\n')
        if end < 0:
            return []
        self.offset += end + 1
        return [json.loads(line) for line in data[:end].split(b'\n') if line.strip()]


def horizontal_error(row, reference):
    s, g = row['state'], row['gt_ned']
    return math.hypot((s[0]-reference[0][0])-(g[0]-reference[1][0]),
                      (s[1]-reference[0][1])-(g[1]-reference[1][1]))


class FlightMonitor:
    def __init__(self, run, scenario, stop_vio, *, clock=time.monotonic_ns, period_s=.05):
        run = Path(run)
        self.flight = Tail(run/'evidence/flight-transport/flight.jsonl')
        self.stream = Tail(run/'evidence/flight-source/stream.jsonl')
        self.log = (run/'evidence/flight-monitor.jsonl').open('x')
        self.scenario = scenario; self.stop_vio = stop_vio; self.clock = clock; self.period = period_s
        self.state = None; self.hover_ns = None; self.reference = None
        self.max_error = 0.0; self.samples = 0; self.stopped = None; self.errors = []
        self._halt = threading.Event(); self._thread = None
        self.write(event='monitor_started', scenario=scenario)

    def write(self, **row):
        """Evidence row; never raises (a logging failure must not keep the VIO running)."""
        try:
            row = finite(row)
            self.log.write(json.dumps(dict({'host_ns': self.clock()}, **row), allow_nan=False)+'\n'); self.log.flush()
        except Exception as exc:
            self.errors.append('monitor log: '+str(exc))

    def airborne(self):
        return self.state in AIRBORNE

    def stop(self, reason=None, **detail):
        """With a reason: stop the VIO once. Without: end the monitor thread."""
        if reason is None:
            self._halt.set()
            if self._thread is not None and self._thread is not threading.current_thread():
                self._thread.join(timeout=5)
            if not self.log.closed:
                self.write(event='monitor_stopped', **self.summary()); self.log.close()
            return
        if self.stopped is not None:
            return
        self.stopped = dict(reason=reason, host_ns=self.clock(), state=self.state, **detail)
        sent = False
        for attempt in range(3):  # stop first; evidence rows after
            try:
                self.stop_vio(reason); sent = True; break
            except Exception as exc:
                self.errors.append('VIO stop failed (attempt %d): %s' % (attempt+1, exc))
                time.sleep(.2)
        self.write(event='vio_stop_requested', **self.stopped)
        self.write(event='vio_stop_sent' if sent else 'vio_stop_failed', reason=reason)

    def step(self):
        now = self.clock()
        for row in self.flight.rows():
            if row.get('event') == 'flight_transition':
                self.state = row['state']
                if row['state'] == 'HOVER':
                    self.hover_ns = row['host_ns']
        for row in self.stream.rows():
            # Only estimates the VIO declared ready (what the FCU can receive).
            if not row.get('state') or not row.get('gt_ned') or row.get('ready') is not True:
                continue
            if self.reference is None:
                if self.state in AIRBORNE:  # pose at ARM, still on the ground
                    self.reference = (row['state'][:2], row['gt_ned'][:2])
                    self.write(event='gt_reference', t=row['t'])
                continue
            error = horizontal_error(row, self.reference)
            self.samples += 1
            if math.isfinite(error):
                self.max_error = max(self.max_error, error)
            if self.state in GT_ABORT_STATES and not error <= self.scenario['gt_abort_m']:  # NaN aborts
                self.stop('GT deviation', error_m=error, t=row['t'])
        loss = self.scenario.get('vio_loss_after_hover_s')
        if loss is not None and self.hover_ns is not None and self.state == 'HOVER' and now >= self.hover_ns+int(loss*1e9):
            self.stop('planned VIO loss')

    def run(self):
        while not self._halt.is_set():
            try:
                self.step()
            except Exception as exc:
                # Fail closed in any state: without VIO the automaton never arms or lands at once.
                self.errors.append('monitor: '+str(exc))
                self.stop('monitor failure', error=str(exc))
                break
            self._halt.wait(self.period)

    def start(self):
        self._thread = threading.Thread(target=self.run, name='flight-monitor', daemon=True)
        self._thread.start()

    def summary(self):
        return dict(max_vio_gt_error_m=self.max_error, gt_samples=self.samples, stopped=self.stopped,
                    errors=list(self.errors), gt_abort_m=self.scenario['gt_abort_m'])
