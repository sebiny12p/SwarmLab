"""Simulated cage behind the fake cflib (test only, Lighthouse ENU frame, metres, seconds, real time).

Configured by the JSON file named in the FAKE_CF_WORLD environment variable:
{
  "drones": {"<uri>": {"type": "CF" | "BOLT" | "TRIPOD", "pos": [x, y, z]}, ...},
  "cmd_delay_s": 0.25,          # radio + firmware latency before a command takes effect
  "log_delay_s": 0.15,          # age of the pose reported by the 10 Hz log block
  "wind": {"A_down": 4.0, "A_out": 2.0, "R": 0.35},   # HEAVY_QUAD downwash while the tripod thrust is > 0
  "lh_loss": [{"uri": "<uri>", "t0": 12.0, "t1": 14.5}],  # Lighthouse lost, seconds after the first takeoff
  "truth_csv": "truth.csv", "events_json": "events.json"
}

Modelled firmware behaviour (simplified, the parts that matter for the bridge):
- High-level takeoff / go_to / land: 7th-order polynomial from the current setpoint state to rest (as the firmware).
- Low-level position setpoints: tracked by a PD position loop (speed capped at 1 m/s like posCtl xVelMax).
  No low-level setpoint for 0.5 s -> stops holding position (drifts); for 2 s -> motors cut (it falls).
- stop setpoint / hl stop -> motors off. A drone whose propellers touch HEAVY_QUAD's crashes (motors off).
"""
import heapq
import json
import math
import os
import threading
import time

_WORLD = None
_WLOCK = threading.Lock()


def world():
    global _WORLD
    with _WLOCK:
        if _WORLD is None:
            _WORLD = World(os.environ.get('FAKE_CF_WORLD', ''))
        return _WORLD


def _poly7(p0, v0, a0, p1, T):
    # Solve the 8 coefficients (zero jerk at both ends, rest at the end) with a small Gaussian elimination.
    f = math.factorial
    A = [[0.0] * 8 for _ in range(8)]
    b = [p0, v0, a0, 0.0, p1, 0.0, 0.0, 0.0]
    for d in range(4):
        A[d][d] = float(f(d))
        for k in range(d, 8):
            A[4 + d][k] = f(k) / f(k - d) * T ** (k - d)
    n = 8
    M = [A[i] + [b[i]] for i in range(n)]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(M[r][c]))
        M[c], M[piv] = M[piv], M[c]
        for r in range(n):
            if r != c and M[c][c] != 0.0:
                k = M[r][c] / M[c][c]
                M[r] = [M[r][j] - k * M[c][j] for j in range(n + 1)]
    return [M[i][n] / M[i][i] for i in range(n)]


def _eval7(c, t):
    p = sum(c[k] * t ** k for k in range(8))
    v = sum(k * c[k] * t ** (k - 1) for k in range(1, 8))
    a = sum(k * (k - 1) * c[k] * t ** (k - 2) for k in range(2, 8))
    return p, v, a


class Drone:
    def __init__(self, uri, typ, pos):
        self.uri = uri
        self.type = typ
        self.p = list(pos)
        self.v = [0.0, 0.0, 0.0]
        self.armed = False
        self.motors = False
        self.crashed = False
        self.hl_seg = None          # (t0, T, coeffs[3])
        self.ll_sp = None
        self.ll_last = -1e9
        self.ll_used = False
        self.thrust = 0
        self.history = []           # (t, pos) for delayed logs
        self.loggers = []
        self.next_log = 0.0
        self.frozen_pose = None

    def hl_state(self, t):
        if self.hl_seg is None:
            return list(self.p), [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        t0, T, cs = self.hl_seg
        tau = min(max(t - t0, 0.0), T)
        out = [_eval7(c, tau) for c in cs]
        p = [o[0] for o in out]
        v = [o[1] if t - t0 < T else 0.0 for o in out]
        a = [o[2] if t - t0 < T else 0.0 for o in out]
        return p, v, a

    def hl_plan(self, t, target, T):
        if self.ll_used and (t - self.ll_last) < 2.0:
            p, v, a = list(self.p), list(self.v), [0.0, 0.0, 0.0]  # firmware "tell state": start from estimate
        else:
            p, v, a = self.hl_state(t)
        self.hl_seg = (t, max(0.05, T), [_poly7(p[i], v[i], a[i], target[i], max(0.05, T)) for i in range(3)])
        self.ll_used = False


class World:
    def __init__(self, cfg_path):
        cfg = {}
        if cfg_path and os.path.exists(cfg_path):
            with open(cfg_path) as f:
                cfg = json.load(f)
        self.cfg = cfg
        self.cmd_delay = float(cfg.get('cmd_delay_s', 0.25))
        self.log_delay = float(cfg.get('log_delay_s', 0.15))
        w = cfg.get('wind', {})
        self.A_down = float(w.get('A_down', 4.0))
        self.A_out = float(w.get('A_out', 2.0))
        self.R = float(w.get('R', 0.35))
        self.lh_loss = cfg.get('lh_loss', [])
        self.drones = {}
        for uri, d in cfg.get('drones', {}).items():
            self.drones[uri] = Drone(uri, d.get('type', 'CF'), d.get('pos', [0.0, 0.0, 0.05]))
        self.tripod = next((d for d in self.drones.values() if d.type == 'TRIPOD'), None)
        self.queue = []
        self.seq = 0
        self.lock = threading.RLock()
        self.t_takeoff = None
        self.events = []
        self.truth_path = cfg.get('truth_csv')
        self.events_path = cfg.get('events_json')
        self.truth = None
        self.running = False

    # ---- API used by the fake cflib objects -------------------------------------------------------------
    def start(self):
        with self.lock:
            if self.running:
                return
            self.running = True
            if self.truth_path:
                self.truth = open(self.truth_path, 'w')
                self.truth.write('t,uri,type,x,y,z,vx,vy,vz,mode,crashed\n')
        threading.Thread(target=self._loop, daemon=True).start()

    def attach(self, uri):
        with self.lock:
            if uri not in self.drones:
                self.drones[uri] = Drone(uri, 'CF', [0.0, 0.0, 0.05])

    def add_logger(self, uri, lg):
        with self.lock:
            self.drones[uri].loggers.append(lg)

    def is_armed(self, uri):
        with self.lock:
            return self.drones[uri].armed

    def command(self, uri, kind, args):
        with self.lock:
            if kind == 'takeoff' and self.t_takeoff is None:
                self.t_takeoff = time.time()
            self.seq += 1
            heapq.heappush(self.queue, (time.time() + self.cmd_delay, self.seq, uri, kind, args))

    # ---- simulation ------------------------------------------------------------------------------------
    def _event(self, t, uri, what):
        rel = (t - self.t_takeoff) if self.t_takeoff else 0.0
        self.events.append({'t_after_takeoff': round(rel, 2), 'uri': uri, 'event': what})
        print(f"[FAKE WORLD] t+{rel:5.2f}s {uri.split('/')[-1]}: {what}", flush=True)
        if self.events_path:
            with open(self.events_path, 'w') as f:
                json.dump(self.events, f, indent=1)

    def _apply(self, t, d, kind, args):
        if kind == 'arm':
            d.armed = args[0]
            if not d.armed:
                d.motors = False
        elif kind == 'raw':
            d.thrust = int(args[0])
        elif kind in ('stop', 'hl_stop'):
            d.motors = False
            d.hl_seg = None
            d.ll_used = False
            d.thrust = 0
        elif kind == 'notify_stop':
            d.ll_last = -1e9
        elif kind == 'pos':
            if d.armed and not d.crashed:
                d.motors = True
            d.ll_sp = list(args[:3])
            d.ll_last = t
            d.ll_used = True
        elif kind == 'takeoff':
            if d.armed and not d.crashed:
                d.motors = True
                d.hl_plan(t, [d.p[0], d.p[1], args[0]], args[1])
        elif kind == 'go_to':
            x, y, z, T, rel = args
            if rel:
                x, y, z = d.p[0] + x, d.p[1] + y, d.p[2] + z
            d.hl_plan(t, [x, y, z], T)
        elif kind == 'land':
            d.hl_plan(t, [d.p[0], d.p[1], args[0]], args[1])

    def _wind(self, d):
        tr = self.tripod
        if tr is None or tr.thrust <= 0 or d.type == 'TRIPOD':
            return [0.0, 0.0, 0.0]
        scale = (tr.thrust / 20000.0) * (0.4 if d.type == 'BOLT' else 1.0)
        dx, dy = d.p[0] - tr.p[0], d.p[1] - tr.p[1]
        r = math.hypot(dx, dy)
        dz = d.p[2] - tr.p[2]
        a = [0.0, 0.0, 0.0]
        if -2.0 < dz < 0.05:  # downwash below the rotor plane, widening with depth
            rr = self.R + 0.2 * (-dz)
            g = math.exp(-(r / rr) ** 2)
            a[2] -= self.A_down * scale * g
            if r > 1e-3:
                a[0] += self.A_out * scale * g * dx / r
                a[1] += self.A_out * scale * g * dy / r
        elif 0.0 <= dz < 0.25:  # suction just above the rotors
            a[2] -= 2.0 * scale * math.exp(-(r / 0.30) ** 2)
        return a

    def _step(self, t, dt):
        for d in self.drones.values():
            if d.type == 'TRIPOD':
                continue
            on_ground = d.p[2] <= 0.051
            ll_age = t - d.ll_last
            if d.crashed or not d.armed or not d.motors:
                if not on_ground:
                    d.v[2] -= 9.81 * dt
                    d.v[0] *= 0.99
                    d.v[1] *= 0.99
            else:
                wind = self._wind(d)
                if d.ll_used and ll_age < 0.5:
                    sp, vff, aff = d.ll_sp, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
                    mode = 'pd'
                elif d.ll_used and ll_age < 2.0:
                    mode = 'drift'
                elif d.ll_used:
                    d.motors = False
                    self._event(t, d.uri, 'FIRMWARE WATCHDOG: no setpoint for 2 s -> motors cut')
                    continue
                elif d.hl_seg is not None:
                    sp, vff, aff = d.hl_state(t)
                    mode = 'pd'
                else:
                    sp, vff, aff, mode = list(d.p), [0.0] * 3, [0.0] * 3, 'pd'
                if mode == 'pd':
                    a = [16.0 * (sp[i] - d.p[i]) + 7.2 * (vff[i] - d.v[i]) + aff[i] for i in range(3)]
                    axy = math.hypot(a[0], a[1])
                    if axy > 6.0:
                        a[0], a[1] = a[0] * 6.0 / axy, a[1] * 6.0 / axy
                    a[2] = max(-6.0, min(6.0, a[2]))
                else:  # stopped holding position: attitude levelled, thrust kept, slow drift with the air
                    a = [-0.3 * d.v[0], -0.3 * d.v[1], -2.0 * d.v[2]]
                for i in range(3):
                    d.v[i] += (a[i] + wind[i]) * dt
                vxy = math.hypot(d.v[0], d.v[1])
                if vxy > 1.0 and mode == 'pd':
                    d.v[0], d.v[1] = d.v[0] / vxy, d.v[1] / vxy
            for i in range(3):
                d.p[i] += d.v[i] * dt
            if d.p[2] < 0.05:
                d.p[2] = 0.05
                d.v = [0.0, 0.0, 0.0]
            tr = self.tripod
            if tr is not None and not d.crashed and d.p[2] > 0.15:
                # Physical contact: propeller tips overlap (HEAVY_QUAD 0.30 m + CF 0.069 m / Bolt 0.123 m, SwarmLab
                # profiles) while the two rotor planes are within 0.10 m of each other.
                r_tips = 0.423 if d.type == 'BOLT' else 0.369
                if math.hypot(d.p[0] - tr.p[0], d.p[1] - tr.p[1]) < r_tips and abs(d.p[2] - tr.p[2]) < 0.10:
                    d.crashed = True
                    d.motors = False
                    self._event(t, d.uri, f'CRASH into HEAVY_QUAD at ({d.p[0]:+.2f},{d.p[1]:+.2f},{d.p[2]:.2f})')

    def _lh_lost(self, uri, t):
        if self.t_takeoff is None:
            return False
        rel = t - self.t_takeoff
        return any(w['uri'] == uri and w['t0'] <= rel < w['t1'] for w in self.lh_loss)

    def _publish_logs(self, t):
        for d in self.drones.values():
            d.history.append((t, list(d.p)))
            while len(d.history) > 2 and d.history[1][0] < t - self.log_delay - 0.2:
                d.history.pop(0)
            due = [lg for lg in d.loggers if lg.started and t >= getattr(lg, '_next_t', 0.0)]
            if not due:
                continue
            for lg in due:  # each log block at its own period (period_in_ms)
                lg._next_t = t + max(0.01, lg.period_in_ms / 1000.0)
            pose = d.history[0][1]
            for (th, ph) in d.history:
                if th <= t - self.log_delay:
                    pose = ph
            lost = self._lh_lost(d.uri, t)
            if lost:
                if d.frozen_pose is None:
                    d.frozen_pose = pose
                    self._event(t, d.uri, 'Lighthouse lost')
                pose = d.frozen_pose
            elif d.frozen_pose is not None:
                d.frozen_pose = None
                self._event(t, d.uri, 'Lighthouse back')
            data = {'stateEstimate.x': pose[0], 'stateEstimate.y': pose[1], 'stateEstimate.z': pose[2],
                    'kalman.varPX': 0.5 if lost else 0.001, 'pm.vbat': 4.0,
                    'lighthouse.status': 0 if lost else 2, 'lighthouse.bsActive': 0 if lost else 0xF}
            for lg in due:
                lg.data_received_cb.call(int(t * 1000), data, lg)

    def _loop(self):
        dt = 0.005
        next_truth = 0.0
        last = time.time()
        while True:
            time.sleep(dt)
            now = time.time()
            with self.lock:
                while self.queue and self.queue[0][0] <= now:
                    _, _, uri, kind, args = heapq.heappop(self.queue)
                    if uri in self.drones:
                        self._apply(now, self.drones[uri], kind, args)
                step = min(now - last, 0.02)
                self._step(now, step)
                if self.truth and now >= next_truth:
                    next_truth = now + 0.05
                    rel = (now - self.t_takeoff) if self.t_takeoff else -1.0
                    for d in self.drones.values():
                        mode = 'll' if (d.ll_used and now - d.ll_last < 0.5) else ('hl' if d.hl_seg else '-')
                        self.truth.write(f"{rel:.3f},{d.uri},{d.type},{d.p[0]:.4f},{d.p[1]:.4f},{d.p[2]:.4f},"
                                         f"{d.v[0]:.4f},{d.v[1]:.4f},{d.v[2]:.4f},{mode},{int(d.crashed)}\n")
                    self.truth.flush()
            self._publish_logs(now)
            last = now
