"""Always-on flight log for swarm_hil_bridge.py (live mode).

One folder per bridge session, hardware/flight_logs/<YYYYmmdd_HHMMSS>/:
- commands.csv : every command the bridge sends to a drone (takeoff, go_to, land, setpoints, arming...),
                 recorded by wrapping the cflib commander objects, so no call site can be missed
- poses.csv    : every pose/status sample received from each drone, tripod included
                 (Lighthouse frame: x, y, z up; varPX, vbat, lighthouse.status, bsActive)
- twins.csv    : SwarmLab twins as received by the bridge, converted to the Lighthouse frame (10 Hz)
- events.csv   : phase changes, landings, guards, warnings
- session.json : bridge options, fleet, git commit

All times are wall-clock seconds (t) and seconds since the session started (t_rel).
"""
import csv
import functools
import json
import os
import subprocess
import threading
import time
from datetime import datetime

COMMANDER_CALLS = ('send_setpoint', 'send_stop_setpoint', 'send_notify_setpoint_stop',
                   'send_position_setpoint', 'send_velocity_world_setpoint', 'send_hover_setpoint',
                   'send_full_state_setpoint')
HIGH_LEVEL_CALLS = ('takeoff', 'land', 'go_to', 'stop', 'start_trajectory')
SUPERVISOR_CALLS = ('send_arming_request',)
POSE_FIELDS = ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z', 'kalman.varPX', 'pm.vbat',
               'lighthouse.status', 'lighthouse.bsActive')


def _fmt(v):
    if isinstance(v, float):
        return f"{v:.4f}"
    return str(v)


class FlightLog:
    def __init__(self, root, enabled=True, meta=None):
        self.enabled = enabled
        self.lock = threading.Lock()
        self.t0 = time.time()
        self.dir = None
        self._files = {}
        self._writers = {}
        if not enabled:
            return
        self.dir = os.path.join(root, datetime.now().strftime('%Y%m%d_%H%M%S'))
        os.makedirs(self.dir, exist_ok=True)
        heads = {
            'commands': ['t', 't_rel', 'uri', 'call', 'args'],
            'poses': ['t', 't_rel', 'uri', 'x', 'y', 'z', 'varPX', 'vbat', 'lh_status', 'bs_active', 'fw_ts_ms'],
            'twins': ['t', 't_rel', 'sim_id', 'type', 'x', 'y', 'z', 'mir', 'cvx', 'cvy', 'cvz'],
            'events': ['t', 't_rel', 'uri', 'event'],
        }
        for name, head in heads.items():
            f = open(os.path.join(self.dir, f'{name}.csv'), 'w', newline='', buffering=1)
            w = csv.writer(f)
            w.writerow(head)
            self._files[name] = f
            self._writers[name] = w
        info = dict(meta or {})
        info['started'] = datetime.now().isoformat(timespec='seconds')
        try:
            here = os.path.dirname(os.path.abspath(__file__))
            info['git_commit'] = subprocess.run(['git', '-C', here, 'rev-parse', 'HEAD'], capture_output=True,
                                                text=True, timeout=2).stdout.strip()
        except Exception:
            pass
        with open(os.path.join(self.dir, 'session.json'), 'w') as f:
            json.dump(info, f, indent=1, default=str)

    def _row(self, name, values):
        if not self.enabled:
            return
        now = time.time()
        with self.lock:
            w = self._writers.get(name)
            if w is not None:
                w.writerow([f"{now:.3f}", f"{now - self.t0:.3f}"] + [_fmt(v) for v in values])

    def command(self, uri, call, args):
        self._row('commands', [uri, call, ' '.join(_fmt(a) for a in args)])

    def pose(self, uri, data, fw_ts_ms=None):
        self._row('poses', [uri] + [data.get(k, '') for k in POSE_FIELDS] + [fw_ts_ms if fw_ts_ms is not None else ''])

    def twin(self, sim_id, dtype, xyz_lh, mir, cmd_lh):
        c = cmd_lh if cmd_lh is not None else ('', '', '')
        self._row('twins', [sim_id, dtype, xyz_lh[0], xyz_lh[1], xyz_lh[2], mir, c[0], c[1], c[2]])

    def event(self, uri, text):
        self._row('events', [uri or '', text])

    def instrument(self, scf):
        """Wrap the cflib command objects of one connected drone so every call is logged before it is sent."""
        if not self.enabled:
            return
        cf = scf.cf
        uri = cf.link_uri
        for obj_name, calls in (('commander', COMMANDER_CALLS), ('high_level_commander', HIGH_LEVEL_CALLS),
                                ('supervisor', SUPERVISOR_CALLS)):
            obj = getattr(cf, obj_name, None)
            if obj is None:
                continue
            for name in calls:
                fn = getattr(obj, name, None)
                if fn is None or getattr(fn, '_flight_logged', False):
                    continue

                def make(fn=fn, name=name):
                    @functools.wraps(fn)
                    def logged(*args, **kwargs):
                        self.command(uri, name, list(args) + [f"{k}={_fmt(v)}" for k, v in kwargs.items()])
                        return fn(*args, **kwargs)
                    logged._flight_logged = True
                    return logged
                setattr(obj, name, make())

    def close(self):
        with self.lock:
            for f in self._files.values():
                try:
                    f.close()
                except Exception:
                    pass
            self._files.clear()
            self._writers.clear()
