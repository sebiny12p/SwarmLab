#!/usr/bin/env python3
"""
SwarmLab / SwarmLab Lyon Swarm Hardware-in-the-Loop (HIL) Flight Bridge
Heterogeneous fleet dispatcher between SwarmLab and:
  1. Crazyflie 2.1 (27g micro quadrotors) via cflib & Lighthouse
  2. Crazyflie Bolt (200g medium quadrotor) via cflib
  3. HEAVY_QUAD (2kg heavy leader) via MAVLink/PX4 or Virtual Lead/Pilot mode
"""

import socket
import json
import time
import threading
import math
import sys
import argparse
import os
import signal
import logging
from datetime import datetime
from utils.stream_tracker import StreamTracker, LAND_NO_POSE
logging.getLogger("cflib.crazyflie.log").setLevel(logging.ERROR)
from utils.flight_log import FlightLog

# Operator messages ("[LAND] ...", "[GAP GUARD] ...", "[E-STOP] ...") are also written to the session's
# events.csv while a flight log is open. The 2 Hz status lines ("... | SIM=...") are not.
_EVENT_LOG = None
_builtin_print = print


def print(*args, **kwargs):  # noqa: A001
    _builtin_print(*args, **kwargs)
    if _EVENT_LOG is not None and args:
        msg = ' '.join(str(a) for a in args).strip()
        if msg.startswith('[') and '| SIM=' not in msg:
            _EVENT_LOG.event('', msg)

try:
    import yaml
    YAML_AVAILABLE = True
except ImportError:
    YAML_AVAILABLE = False

# Optional cflib import for Bitcraze hardware flight execution
CFLIB_AVAILABLE = False
try:
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    from cflib.crazyflie.log import LogConfig
    from cflib.utils.reset_estimator import reset_estimator
    CFLIB_AVAILABLE = True

    # Guard against cflib bug where SyncCrazyflie._disconnected never sets _connect_event in state [2]
    _orig_scf_disc = SyncCrazyflie._disconnected
    def _safe_scf_disconnected(self, link_uri):
        _orig_scf_disc(self, link_uri)
        if getattr(self, "_connect_event", None) is not None:
            if not getattr(self, "_error_message", None):
                self._error_message = "Link lost during connection (state [2])"
            self._connect_event.set()
    SyncCrazyflie._disconnected = _safe_scf_disconnected
except ImportError:
    CFLIB_AVAILABLE = False

# Optional pymavlink import for HEAVY_QUAD heavy quadrotor
MAVLINK_AVAILABLE = False
try:
    from pymavlink import mavutil
    MAVLINK_AVAILABLE = True
except ImportError:
    MAVLINK_AVAILABLE = False

# Default configurations
DEFAULT_PORT = 9090
DEFAULT_FEEDBACK_PORT = 9092
DEFAULT_IP = "127.0.0.1"
WATCHDOG_HOVER_TIMEOUT_S = 0.150   # 150 ms
WATCHDOG_LAND_TIMEOUT_S = 1.000    # 1.00 s
MAX_SAFE_VELOCITY = 0.40           # 0.40 m/s default speed clamp
DEFAULT_TAKEOFF_ALTITUDE = 0.65    # 65 cm initial hover (above ground effect)

# Indoor Flight Cage Flight Cage limits [min_x, max_x, min_y, max_y, min_z, max_z]
# SwarmLab cage dimensions: length_x = 4.6m, length_y = 3.46m, height = 1.9m
CAGE_LIMITS = {
    'min_x': -2.10, 'max_x': 2.10,
    'min_y': -1.55, 'max_y': 1.55,
    'min_z': 0.10,  'max_z': 1.75
}

class SwarmHILBridge:
    def __init__(self, ip=DEFAULT_IP, port=DEFAULT_PORT, dry_run=False, no_takeoff=False, auto_takeoff=False, force_takeoff=False, skip_offline=False, config_file="config.yaml", vmax=MAX_SAFE_VELOCITY, tripod_thrust=20000, max_goto_gap=1.0, stream=False, keep_out_cf=0.60, keep_out_bolt=0.65, flight_log=True, flight_log_dir=None):
        self.ip = ip
        self.flight_log_enabled = flight_log
        self.flight_log_dir = flight_log_dir or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'flight_logs')
        self.flog = FlightLog('', enabled=False)
        # --stream: stream short-leash position setpoints from SwarmLab's mirror-mode commanded velocity
        # (SwarmLab --mirror-stream) instead of go_to toward the twin's position. Off by default.
        self.stream = stream
        self.sim_mirror = False
        self.keep_out_cf = keep_out_cf
        self.keep_out_bolt = keep_out_bolt
        self.port = port
        self.dry_run = dry_run or (not CFLIB_AVAILABLE)
        self.no_takeoff = no_takeoff
        self.auto_takeoff = auto_takeoff
        self.force_takeoff = force_takeoff
        self.skip_offline = skip_offline
        self.vmax = vmax
        self.max_goto_gap = max_goto_gap
        self.tripod_thrust = max(0, min(38000, int(tripod_thrust)))
        self.config_file = config_file

        # Load fleet configuration (supports last_fleet.json override when present or config.yaml)
        self.fleet_config = self.load_config(config_file)

        self.cf_uris = {
            item['id']: item['uri']
            for item in self.fleet_config.get('crazyflies', [])
            if item.get('enabled', True) and item.get('uri')
        }

        # Support single 'bolt' dict OR list 'bolts' in config.yaml
        self.bolt_uris = {}
        for item in self.fleet_config.get('bolts', []):
            if item.get('enabled', True) and item.get('uri'):
                self.bolt_uris[item['id']] = item['uri']
        bolt_cfg = self.fleet_config.get('bolt', {})
        if isinstance(bolt_cfg, dict) and bolt_cfg.get('enabled', False) and bolt_cfg.get('uri'):
            bid = bolt_cfg.get('id', 10)
            if bid not in self.bolt_uris:
                self.bolt_uris[bid] = bolt_cfg['uri']
        self.bolt_id = next(iter(self.bolt_uris), 10)
        self.bolt_uri = next(iter(self.bolt_uris.values()), None)

        # Anchored Tripod HEAVY_QUAD (motors spin at fixed safe open-loop thrust; never runs takeoff/go_to)
        self.tripod_uris = []
        for item in self.fleet_config.get('tripods', []):
            if item.get('enabled', True) and item.get('uri'):
                if item['uri'] not in self.tripod_uris:
                    self.tripod_uris.append(item['uri'])

        self.bitcraze_uris = list(self.cf_uris.values())
        for bu in self.bolt_uris.values():
            if bu not in self.bitcraze_uris:
                self.bitcraze_uris.append(bu)
        for tu in self.tripod_uris:
            if tu not in self.bitcraze_uris:
                self.bitcraze_uris.append(tu)

        # HEAVY_QUAD heavy drone config
        self.heavy_quad_cfg = self.fleet_config.get('heavy_quad', {})
        self.heavy_quad_enabled = bool(self.heavy_quad_cfg.get('enabled', False))
        self.heavy_quad_mode = self.heavy_quad_cfg.get('mode', 'virtual')
        self.mavlink_conn = None

        self.sock = None
        self.running = False
        self.last_packet_time = 0.0
        self.total_packets_received = 0
        self.packet_rate = 0.0
        self.watchdog_state = "OK"  # "OK", "HOVER", "LANDING"

        # Latest decoded state per drone id:
        # id -> { 'type': str, 'sim_pos': (x,y,z), 'sim_vel': (vx,vy,vz), 'cmd_vel': (vx,vy,vz), 'in_wake': bool }
        self.drone_states = {}
        self.real_states = {}
        self._active_log_confs = []   # uri -> {x, y, z, vbat, lighthouse, flow}
        self.hil_cmd = "FLY" if auto_takeoff else "GROUND"
        self.hil_seq = 0
        self.rth_land = True
        self.land_one_label = ""
        self.land_one_seq = 0
        self.lock = threading.Lock()
        self.swarm_instance = None

    def load_config(self, filepath):
        target_path = filepath
        if not os.path.exists(target_path):
            alt_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), filepath)
            if os.path.exists(alt_path):
                target_path = alt_path

        if YAML_AVAILABLE and os.path.exists(target_path):
            try:
                with open(target_path, 'r') as f:
                    cfg = yaml.safe_load(f) or {}
                    if 'fleet' in cfg:
                        return cfg['fleet']
            except Exception as e:
                print(f"[BRIDGE] Warning: Could not parse {target_path}: {e}")
        
        # Fallback default fleet mapping
        return {
            'crazyflies': [
                {'id': 1, 'uri': 'radio://0/80/2M/1'},
                {'id': 2, 'uri': 'radio://0/80/2M/2'},
                {'id': 3, 'uri': 'radio://0/80/2M/3'}
            ],
            'bolt': {'id': 10, 'uri': 'radio://0/80/2M/10'},
            'heavy_quad': {'id': 0, 'mode': 'virtual'}
        }

    def start_socket(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if os.name != "nt":
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.ip, self.port))
        self.sock.settimeout(0.05)
        print(f"[BRIDGE] UDP Socket listening on {self.ip}:{self.port}")

    def coordinate_transform(self, vx_sim, vy_sim, vz_sim):
        """
        Transforms OpenGL Sim coordinates to Indoor Flight Cage Lighthouse ENU coordinates:
        - Sim frame:        +X right (4.6m),  +Y up (1.9m),   +Z toward viewer (3.46m)
        - Lighthouse frame: +X right (4.6m),  +Y forward (-Z, 3.46m), +Z up (1.9m)
        """
        vx_world = vx_sim
        vy_world = -vz_sim
        vz_world = vy_sim

        # Clamp speed magnitude to safety maximum
        mag = math.sqrt(vx_world**2 + vy_world**2 + vz_world**2)
        if mag > self.vmax and mag > 1e-4:
            scale = self.vmax / mag
            vx_world *= scale
            vy_world *= scale
            vz_world *= scale

        return vx_world, vy_world, vz_world

    def lighthouse_to_sim(self, x_lh, y_lh, z_lh):
        """Inverse of coordinate_transform: Lighthouse ENU (X, Y, Z_up) -> OpenGL Sim (X, Y_up, -Y_lh)."""
        x_sim = x_lh
        y_sim = max(0.05, z_lh)
        z_sim = -y_lh
        return x_sim, y_sim, z_sim

    def receive_loop(self):
        packet_count_second = 0
        last_rate_calc = time.time()

        while self.running:
            try:
                data, _ = self.sock.recvfrom(4096)
                now = time.time()
                self.last_packet_time = now
                self.total_packets_received += 1
                packet_count_second += 1

                if now - last_rate_calc >= 1.0:
                    self.packet_rate = packet_count_second / (now - last_rate_calc)
                    packet_count_second = 0
                    last_rate_calc = now

                payload = json.loads(data.decode('utf-8'))
                drones = payload.get('drones', [])
                rx_cmd = payload.get('hil_cmd', None)
                rx_seq = payload.get('hil_seq', None)
                rx_tr_thr = payload.get('tripod_thrust', None)
                rx_rth = payload.get('rth_land', None)
                rx_land_one = payload.get('land_one', None)
                rx_land_one_seq = payload.get('land_one_seq', None)
                rx_mirror = payload.get('mirror', None)

                with self.lock:
                    if rx_cmd == "RESTART":
                        print("\n[BRIDGE] Restart requested from SwarmLab -> releasing Crazyradio links cleanly...")
                        self.running = False
                        break
                    if rx_mirror is not None:
                        self.sim_mirror = bool(int(rx_mirror))
                    if rx_tr_thr is not None:
                        self.tripod_thrust = max(0, min(38000, int(rx_tr_thr)))
                    if rx_rth is not None:
                        self.rth_land = bool(int(rx_rth))
                    if rx_land_one_seq is not None and int(rx_land_one_seq) != self.land_one_seq:
                        self.land_one_seq = int(rx_land_one_seq)
                        self.land_one_label = str(rx_land_one or "").strip().upper()
                    if rx_cmd in ("GROUND", "FLY", "LAND", "ESTOP"):
                        if rx_seq is None or rx_seq != self.hil_seq or rx_cmd != self.hil_cmd:
                            self.hil_cmd = rx_cmd
                            if rx_seq is not None:
                                self.hil_seq = int(rx_seq)
                    for d in drones:
                        d_id = d.get('id', 0)
                        d_type = d.get('type', 'CF')
                        vx_s = float(d.get('vx', 0.0))
                        vy_s = float(d.get('vy', 0.0))
                        vz_s = float(d.get('vz', 0.0))
                        in_wake = bool(d.get('in_wake', False))

                        vx_w, vy_w, vz_w = self.coordinate_transform(vx_s, vy_s, vz_s)
                        # Mirror mode: velocity commanded on the drone's real pose (sim frame -> Lighthouse frame)
                        mirror_cmd = None
                        if 'cvx' in d:
                            mirror_cmd = self.coordinate_transform(float(d.get('cvx', 0.0)), float(d.get('cvy', 0.0)), float(d.get('cvz', 0.0)))

                        self.drone_states[d_id] = {
                            'type': d_type,
                            'sim_pos': (d.get('x', 0.0), d.get('y', 0.0), d.get('z', 0.0)),
                            'sim_vel': (vx_s, vy_s, vz_s),
                            'cmd_vel': (vx_w, vy_w, vz_w),
                            'in_wake': in_wake,
                            'mir': int(d.get('mir', 0)),
                            'mirror_cmd_vel': mirror_cmd,
                            'last_update': now
                        }

            except socket.timeout:
                pass
            except json.JSONDecodeError:
                pass
            except Exception as e:
                if self.running:
                    print(f"[BRIDGE ERROR] receive_loop: {e}")

    def watchdog_check(self):
        if self.last_packet_time == 0.0:
            return "WAITING_FOR_SIM"

        time_since_last = time.time() - self.last_packet_time

        if time_since_last > WATCHDOG_LAND_TIMEOUT_S:
            self.watchdog_state = "LANDING"
        elif time_since_last > WATCHDOG_HOVER_TIMEOUT_S:
            self.watchdog_state = "HOVER"
        else:
            self.watchdog_state = "OK"

        return self.watchdog_state

    def run_dry_run(self):
        print("=" * 82)
        print("  SwarmLab SWARM BRIDGE — HETEROGENEOUS DRY-RUN MOCK MODE (Desktop Test)")
        print(f"  Listening on: {self.ip}:{self.port}")
        print(f"  Fleet Support: Crazyflie (cflib), Crazyflie Bolt (cflib), HEAVY_QUAD ({self.heavy_quad_mode})")
        print("  Press Ctrl+C to terminate.")
        print("=" * 82)

        last_print = 0.0
        while self.running:
            state = self.watchdog_check()
            now = time.time()

            if now - last_print >= 0.20:
                last_print = now
                time_since_pkt = (now - self.last_packet_time) if self.last_packet_time > 0 else 999.0

                sys.stdout.write("\033[H\033[J")
                print("=" * 82)
                print(f"  HIL BRIDGE STATUS: [{state}] | Rate: {self.packet_rate:4.1f} Hz | Pkts: {self.total_packets_received}")
                print(f"  Watchdog: {time_since_pkt:4.2f}s since last packet (Max allowed: 0.15s)")
                print("-" * 82)
                print(f"  {'ID':<4} {'TYPE':<8} {'INTERFACE':<16} {'SIM_VEL (m/s)':<20} {'CMD_VEL (m/s)':<20} {'WAKE'}")
                print("-" * 82)

                with self.lock:
                    if not self.drone_states:
                        print("  [Waiting for SwarmLab... Enable BRIDGE (hotkey 'B')]")
                    for d_id, info in sorted(self.drone_states.items()):
                        dtype = info['type']
                        if dtype == "CF":
                            iface = f"cflib [{self.cf_uris.get(d_id, 'CF-Radio')}]"
                        elif dtype == "BOLT":
                            iface = f"cflib [{self.bolt_uri}]"
                        elif dtype == "HEAVY_QUAD":
                            iface = f"HEAVY_QUAD [{self.heavy_quad_mode.upper()}]"
                        else:
                            iface = "Unknown"

                        sv = info['sim_vel']
                        cv = info['cmd_vel'] if state == "OK" else (0.0, 0.0, 0.0)
                        wake_str = "INCURSION!" if info['in_wake'] else "CLEAR"
                        print(f"  #{d_id:<3} {dtype:<8} {iface:<16} "
                              f"({sv[0]:+4.2f},{sv[1]:+4.2f},{sv[2]:+4.2f})   "
                              f"({cv[0]:+4.2f},{cv[1]:+4.2f},{cv[2]:+4.2f})   "
                              f"{wake_str}")

                print("=" * 82)
                if state == "HOVER":
                    print("  [FAIL-SAFE ACTIVE] Watchdog triggered (>150ms): Hovering fleet.")
                elif state == "LANDING":
                    print("  [FAIL-SAFE ACTIVE] Watchdog timeout (>1.0s): Initiating emergency landing.")
                else:
                    print("  [STREAM HEALTHY] Broadcasting 30Hz velocity setpoints to heterogeneous swarm.")
                sys.stdout.flush()

            time.sleep(0.02)

    def _start_cf_telemetry(self, scf):
        uri = scf.cf.link_uri
        cf = scf.cf
        lh = 0
        flow = 0
        # Fast timeout (1.5s) instead of cflib's 60s default so multi-drone param download never hangs startup
        param_ready = True
        try:
            lh = int(cf.param.get_value('deck.bcLighthouse4', timeout=1.5))
        except Exception:
            param_ready = False
            # Fallback: if lighthouse log TOC exists and param fetch timed out on a busy link, infer from HilLH updates
            if cf.log.toc.get_element_by_complete_name('lighthouse.status') is not None:
                lh = 1
        if param_ready:
            try:
                flow = int(cf.param.get_value('deck.bcFlow2', timeout=1.5))
            except Exception:
                pass

        # Clear any stale log blocks from a previous crashed/restarted session
        try:
            cf.log.reset()
            time.sleep(0.20)
        except Exception:
            pass

        # Reset Kalman estimator cleanly on connect using cflib reset_estimator
        if param_ready and (lh == 1 or flow == 1):
            try:
                cf.param.set_value('commander.enHighLevel', '1')
            except Exception:
                pass
            try:
                reset_estimator(cf)
            except Exception:
                try:
                    cf.param.set_value('kalman.resetEstimation', '1')
                    time.sleep(0.08)
                    cf.param.set_value('kalman.resetEstimation', '0')
                except Exception:
                    pass

        with self.lock:
            self.real_states[uri] = {
                'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0,
                'vbat': 0.0, 'varPX': 99.0,
                'lighthouse': lh, 'flow': flow,
                'lh_status': 0, 'bs_active': 0, 'bs_geo': 0
            }

        print(f"[DECKS {uri}] Lighthouse={lh} | Flow2={flow}")
        if lh == 0 and flow == 0:
            print(f"[WARNING {uri}] Neither Lighthouse nor Flow2 deck detected! Position/velocity hold will drift.")

        # Single 23-byte LogConfig (<=26B max) so position & Lighthouse status never split or collide
        lg = LogConfig(name='HilState', period_in_ms=100)
        lg.add_variable('stateEstimate.x', 'float')
        lg.add_variable('stateEstimate.y', 'float')
        lg.add_variable('stateEstimate.z', 'float')
        lg.add_variable('kalman.varPX', 'float')
        lg.add_variable('pm.vbat', 'float')
        lg.add_variable('lighthouse.status', 'uint8_t')
        lg.add_variable('lighthouse.bsActive', 'uint16_t')

        def on_log(ts, data, logconf):
            self.flog.pose(uri, data, ts)
            with self.lock:
                st = self.real_states.get(uri)
                if st is not None:
                    st['x'] = float(data.get('stateEstimate.x', 0.0))
                    st['y'] = float(data.get('stateEstimate.y', 0.0))
                    st['z'] = float(data.get('stateEstimate.z', 0.0))
                    st['varPX'] = float(data.get('kalman.varPX', 99.0))
                    st['vbat'] = float(data.get('pm.vbat', 0.0))
                    st['lh_status'] = int(data.get('lighthouse.status', 0))
                    st['bs_active'] = int(data.get('lighthouse.bsActive', 0))
                    st['t_log'] = time.time()  # age of the pose, used by --stream to detect a stale Lighthouse pose
                    if st['lh_status'] > 0 and st['bs_active'] > 0:
                        st['lighthouse'] = 1

        try:
            cf.log.add_config(lg)
            lg.data_received_cb.add_callback(on_log)
            lg.start()
            self._active_log_confs.append(lg)
        except Exception as e:
            print(f"[LOG WARNING {uri}] Could not start HilState logger: {e}")

    def _lookup_sim_drone(self, uri):
        """Matches a physical CF or BOLT URI 1-to-1 by (DroneType, type_slot) against simulator drones."""
        is_bolt = uri in self.bolt_uris.values()
        target_type = 'BOLT' if is_bolt else 'CF'
        if is_bolt:
            uri_list = [u for _, u in sorted(self.bolt_uris.items())]
            cfg_id = next((bid for bid, bu in self.bolt_uris.items() if bu == uri), self.bolt_id)
        else:
            uri_list = [u for _, u in sorted(self.cf_uris.items())]
            cfg_id = next((cid for cid, cu in self.cf_uris.items() if cu == uri), 0)

        type_drones = sorted((did, st) for did, st in self.drone_states.items() if st.get('type') == target_type)
        if uri in uri_list and type_drones:
            slot = uri_list.index(uri)
            if slot < len(type_drones):
                return type_drones[slot][0], type_drones[slot][1]

        return cfg_id, self.drone_states.get(cfg_id)

    def _check_takeoff_safety(self):
        """Prevents blind takeoff flips if Lighthouse deck has no base-station lock."""
        if self.force_takeoff:
            return True, ""
        with self.lock:
            for uri, rs in self.real_states.items():
                if uri in self.tripod_uris:
                    continue  # Anchored tripod drone does not fly
                if rs.get('lighthouse', 0) == 1 and rs.get('flow', 0) == 0:
                    if rs.get('lh_status', 0) == 0 or rs.get('bs_active', 0) == 0:
                        return False, (f"{uri}: Lighthouse NOT receiving base stations "
                                       f"(status={rs.get('lh_status',0)}, bsActive={hex(rs.get('bs_active',0))}, "
                                       f"bsGeo={hex(rs.get('bs_geo',0))}). Turn ON Lighthouse or pass --force-takeoff.")
                    if rs.get('varPX', 99.0) > 0.05:
                        return False, (f"{uri}: Kalman position variance still high (varPX={rs.get('varPX',99.0):.4f}). "
                                       f"Wait 2s for Lighthouse lock.")
        return True, ""

    def run_live(self):
        """Executes flight commands via cflib with UI TAKE OFF / LAND lifecycle."""
        if not CFLIB_AVAILABLE:
            print("[FATAL] cflib is not installed in this Python environment. Cannot run live mode.")
            return

        global _EVENT_LOG
        self.flog = FlightLog(self.flight_log_dir, enabled=self.flight_log_enabled, meta={
            'argv': sys.argv, 'stream': self.stream, 'vmax': self.vmax, 'max_goto_gap': self.max_goto_gap,
            'keep_out_cf': self.keep_out_cf, 'keep_out_bolt': self.keep_out_bolt, 'tripod_thrust': self.tripod_thrust,
            'cf_uris': self.cf_uris, 'bolt_uris': self.bolt_uris, 'tripod_uris': self.tripod_uris})
        if self.flog.enabled:
            _EVENT_LOG = self.flog
            print(f"[FLIGHT LOG] Recording commands, poses, twins and events to {self.flog.dir}")

        print("[LIVE MODE] Initializing Crazyflie radio drivers (SyncCrazyflie + HighLevelCommander)...")
        cflib.crtp.init_drivers()

        # Multi-Crazyradio PA auto-detection & round-robin dongle load balancing
        try:
            from cflib.drivers.crazyradio import _find_devices
            n_dongles = len(_find_devices())
            if n_dongles > 1:
                print(f"[RADIO] Detected {n_dongles} Crazyradio PA dongles -> auto-balancing fleet across dongles 0..{n_dongles - 1}!")
                balanced_map = {}
                for idx_u, orig_u in enumerate(self.bitcraze_uris):
                    if orig_u.startswith("radio://0/"):
                        dongle_id = idx_u % n_dongles
                        balanced_map[orig_u] = f"radio://{dongle_id}/" + orig_u[len("radio://0/"):]
                    else:
                        balanced_map[orig_u] = orig_u
                self.bitcraze_uris = [balanced_map[u] for u in self.bitcraze_uris]
                self.cf_uris = {k: balanced_map.get(v, v) for k, v in self.cf_uris.items()}
                self.bolt_uris = {k: balanced_map.get(v, v) for k, v in self.bolt_uris.items()}
                self.tripod_uris = [balanced_map.get(v, v) for v in self.tripod_uris]
        except Exception:
            pass

        print(f"[LIVE MODE] Connecting sequentially to Bitcraze fleet (no Swarm wrapper): {self.bitcraze_uris}")

        active_scfs = {}
        connected_uris = []
        failed_uris = []

        for idx, u in enumerate(list(self.bitcraze_uris), 1):
            print(f"  [{idx}/{len(self.bitcraze_uris)}] Connecting to {u}...", end=" ", flush=True)
            scf = SyncCrazyflie(u, cf=Crazyflie(rw_cache='./cache'))
            ok = False
            last_err = None
            for attempt in range(2):
                try:
                    scf.open_link()
                    ok = True
                    break
                except Exception as ue:
                    last_err = ue
                    try:
                        scf.close_link()
                    except Exception:
                        pass
                    time.sleep(0.35)
            if ok:
                print("OK!", flush=True)
                active_scfs[u] = scf
                self.flog.instrument(scf)  # every command to this drone is logged from here on
                connected_uris.append(u)
                time.sleep(0.15)
            else:
                print(f"FAILED ({last_err})", flush=True)
                failed_uris.append((u, last_err))

        if failed_uris and not self.skip_offline:
            for scf in active_scfs.values():
                try:
                    scf.close_link()
                except Exception:
                    pass
            print("[CONNECTION ERROR] Some drone(s) could not connect cleanly:")
            for u, ue in failed_uris:
                print(f"  [OFFLINE] {u} ({ue}) -> check power/battery, or run with --skip-offline")
            return

        if failed_uris and self.skip_offline:
            self.bitcraze_uris = connected_uris
            self.cf_uris = {cid: curi for cid, curi in self.cf_uris.items() if curi in self.bitcraze_uris}
            self.bolt_uris = {bid: buri for bid, buri in self.bolt_uris.items() if buri in self.bitcraze_uris}
            self.tripod_uris = [turi for turi in self.tripod_uris if turi in self.bitcraze_uris]
            if not connected_uris:
                print("[ERROR] No Crazyflies connected!")
                return

        try:
            print("[LIVE MODE] Initializing estimators (reset_estimator) & telemetry on all connected drones...")
            for u, scf in active_scfs.items():
                self._start_cf_telemetry(scf)
            time.sleep(0.4)

            fb_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            session_id = int(time.time()) & 0x7FFFFFFF
            last_fb_send = 0.0
            last_status_print = 0.0
            flight_phase = "GROUND"
            last_safety_reason = ""
            takeoff_pads = {}
            landed_single_uris = set()
            last_handled_land_one_seq = 0

            def broadcast_sync_pos():
                nonlocal last_fb_send
                last_fb_send = time.time()
                with self.lock:
                    fb_drones = []
                    tripod_info = None
                    cf_uris_sorted = [u for _, u in sorted(self.cf_uris.items())]
                    bolt_uris_sorted = [u for _, u in sorted(self.bolt_uris.items())]
                    for uri in self.bitcraze_uris:
                        rs = self.real_states.get(uri, {})
                        sx, sy, sz = self.lighthouse_to_sim(rs.get('x', 0.0), rs.get('y', 0.0), rs.get('z', 0.0))
                        lh_ok = 1 if (
                            (rs.get('lighthouse', 0) == 1 and rs.get('lh_status', 0) > 0 and rs.get('bs_active', 0) > 0 and rs.get('varPX', 99.0) < 0.25)
                            or rs.get('flow', 0) == 1
                        ) else 0
                        if uri in self.tripod_uris:
                            tripod_info = {
                                'label': f"0x{uri.split('/')[-1]}",
                                'x': round(sx, 4), 'y': round(max(0.40, sy), 4), 'z': round(sz, 4),
                                'lh_ok': lh_ok,
                                'motors_on': 1 if flight_phase in ("FLYING", "TAKING_OFF") else 0,
                                'vbat': round(float(rs.get('vbat', 0.0)), 2)
                            }
                            continue
                        is_bolt = uri in bolt_uris_sorted
                        dtype_str = 'BOLT' if is_bolt else 'CF'
                        slot = bolt_uris_sorted.index(uri) if is_bolt else (cf_uris_sorted.index(uri) if uri in cf_uris_sorted else 0)
                        fb_drones.append({
                            'type': dtype_str,
                            'slot': slot,
                            'label': f"0x{uri.split('/')[-1]}",
                            'x': round(sx, 4), 'y': round(sy, 4), 'z': round(sz, 4),
                            'vbat': round(float(rs.get('vbat', 0.0)), 2),
                            'lh_ok': lh_ok
                        })
                fb_obj = {
                    'cmd': 'SYNC_POS',
                    'phase': flight_phase,
                    'session': session_id,
                    'n_heavy_quad': 1 if self.heavy_quad_enabled else 0,
                    'n_bolt': len(self.bolt_uris),
                    'n_cf': len(self.cf_uris),
                    'drones': fb_drones
                }
                if last_safety_reason:
                    fb_obj['reason'] = last_safety_reason
                if tripod_info is not None:
                    fb_obj['tripod'] = tripod_info
                fb_pkt = json.dumps(fb_obj, separators=(',', ':'))
                for fb_port in (9091, 9092):
                    try:
                        fb_sock.sendto(fb_pkt.encode('utf-8'), (self.ip, fb_port))
                    except Exception:
                        pass

            def sleep_with_sync(duration_s):
                t_end = time.time() + duration_s
                while time.time() < t_end:
                    if time.time() - last_fb_send >= 0.10:
                        broadcast_sync_pos()
                    time.sleep(0.05)

            # ---- Streaming mode (--stream) helpers -------------------------------------------------------
            stream_trackers = {}   # uri -> StreamTracker (Lighthouse frame)
            stream_landing = set()  # uris currently landed by a streaming-landing thread (main loop skips them)
            last_stream_tick = [time.time()]
            last_mirror_warn = [0.0]

            def _keep_out_for(uri):
                """(tripod_xy, radius) for this drone, or (None, 0) when no tripod pose is available."""
                radius = self.keep_out_bolt if uri in self.bolt_uris.values() else self.keep_out_cf
                for tu in self.tripod_uris:
                    p_t, ok_t, _ = _pose_of(tu)
                    if ok_t:
                        return (p_t[0], p_t[1]), radius
                return None, 0.0

            def _pose_of(uri):
                """Latest Lighthouse pose, whether it is trustworthy, and its age in seconds (call under self.lock)."""
                rs = self.real_states.get(uri, {})
                valid = ((rs.get('lighthouse', 0) == 1 and rs.get('lh_status', 0) > 0 and rs.get('bs_active', 0) > 0
                          and rs.get('varPX', 99.0) < 0.25) or rs.get('flow', 0) == 1)
                age = time.time() - float(rs.get('t_log', 0.0))
                return (float(rs.get('x', 0.0)), float(rs.get('y', 0.0)), float(rs.get('z', 0.0))), valid, age

            def stream_keepalive():
                """Re-send each streaming drone's frozen reference. The firmware stops holding position when it gets
                no setpoint for ~0.5 s, so any blocking step during a streamed flight must keep calling this."""
                if not self.stream:
                    return
                for u, tr in list(stream_trackers.items()):
                    if u in stream_landing or u in landed_single_uris or not tr.started:
                        continue
                    scf = active_scfs.get(u)
                    sp = tr.hold()
                    if scf is None or sp is None:
                        continue
                    try:
                        scf.cf.commander.send_position_setpoint(sp[0], sp[1], sp[2], 0.0)
                    except Exception:
                        pass

            def pause_streaming(duration_s):
                """time.sleep() that keeps streamed drones holding (plain sleep when not streaming)."""
                if not self.stream:
                    time.sleep(duration_s)
                    return
                t_end = time.time() + duration_s
                while time.time() < t_end:
                    stream_keepalive()
                    time.sleep(min(1.0 / 30.0, max(0.0, t_end - time.time())))

            def stream_land(uris, pads, from_main_loop, timeout_s=16.0):
                """Land streamed drones with streamed setpoints: optional move to pad at the current height, then a
                ~0.15 m/s descent, motors stopped once Lighthouse reads z <= 8.5 cm (no hand-back to go_to/land)."""
                with self.lock:
                    for u in uris:
                        tr = stream_trackers.get(u)
                        if tr is None:
                            tr = StreamTracker(vmax_xy=self.vmax)
                            stream_trackers[u] = tr
                        if not tr.started:
                            tr.start(_pose_of(u)[0])
                        ko_xy, ko_r = _keep_out_for(u)
                        if ko_xy is not None:
                            tr.set_keep_out(ko_xy, ko_r)
                    # Own references to the trackers: another landing (all-drones) must never pull them away mid-air
                    trs = {u: stream_trackers[u] for u in uris}
                done, floor_since = set(), {}
                t0 = last = time.time()
                while len(done) < len(uris) and time.time() - t0 < timeout_s:
                    with self.lock:
                        if self.hil_cmd == "ESTOP":
                            break
                    now = time.time()
                    dt, last = now - last, now
                    for u in uris:
                        if u in done:
                            continue
                        with self.lock:
                            p, valid, age = _pose_of(u)
                        pose_ok = valid and age < 0.35
                        sp, phase = trs[u].land_step(dt, p, pose_ok, pad_xy=pads.get(u))
                        scf = active_scfs.get(u)
                        try:
                            scf.cf.commander.send_position_setpoint(sp[0], sp[1], sp[2], 0.0)
                        except Exception:
                            pass
                        if phase == "DESCEND" and sp[2] <= 0.0:
                            floor_since.setdefault(u, now)
                        if (pose_ok and p[2] <= 0.085) or (u in floor_since and now - floor_since[u] > 2.5):
                            done.add(u)
                            try:
                                scf.cf.commander.send_stop_setpoint()
                                scf.cf.supervisor.send_arming_request(False)
                            except Exception:
                                pass
                    if from_main_loop and time.time() - last_fb_send >= 0.10:
                        broadcast_sync_pos()
                    time.sleep(1.0 / 30.0)
                for u in uris:
                    if u not in done:
                        try:
                            scf = active_scfs.get(u)
                            scf.cf.commander.send_stop_setpoint()
                            scf.cf.supervisor.send_arming_request(False)
                        except Exception:
                            pass
                    if stream_trackers.get(u) is trs[u]:
                        stream_trackers.pop(u, None)

            RTH_CLEARANCE_M = 0.70  # straight return-to-home lines closer than this to the tripod HEAVY_QUAD are skipped

            def _rth_line_clear(p0, p1):
                """True if the straight segment p0->p1 stays RTH_CLEARANCE_M away (horizontally) from every tripod
                with a valid Lighthouse pose (call under self.lock)."""
                for tu in self.tripod_uris:
                    rs = self.real_states.get(tu, {})
                    if not (rs.get('lighthouse', 0) == 1 and rs.get('lh_status', 0) > 0 and rs.get('bs_active', 0) > 0):
                        continue
                    cx, cy = float(rs.get('x', 0.0)), float(rs.get('y', 0.0))
                    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
                    L2 = dx * dx + dy * dy
                    k = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((cx - p0[0]) * dx + (cy - p0[1]) * dy) / L2))
                    if math.hypot(p0[0] + k * dx - cx, p0[1] + k * dy - cy) < RTH_CLEARANCE_M:
                        return False
                return True

            def do_arm_and_takeoff_all():
                # Separate flying drones from anchored tripod HEAVY_QUAD (tripod NEVER gets takeoff/go_to!)
                flying_scfs = {u: s for u, s in active_scfs.items() if u not in self.tripod_uris}
                tripod_scfs = {u: s for u, s in active_scfs.items() if u in self.tripod_uris}
                landed_single_uris.clear()

                # Record exact takeoff home pads (x, y) for safe Return-to-Home landing
                with self.lock:
                    for u in flying_scfs:
                        rs = self.real_states.get(u, {})
                        if rs.get('lighthouse', 0) == 1 and rs.get('lh_status', 0) > 0 and rs.get('bs_active', 0) > 0:
                            takeoff_pads[u] = (float(rs.get('x', 0.0)), float(rs.get('y', 0.0)))

                # 1. Arm all drones (staggered so busy 4-5 drone links never drop CRTP packets)
                for u, scf in active_scfs.items():
                    lbl = u.split('/')[-1]
                    try:
                        scf.cf.commander.send_notify_setpoint_stop()
                    except Exception:
                        pass
                    if u in flying_scfs:
                        try:
                            scf.cf.param.set_value('commander.enHighLevel', '1')
                        except Exception as e:
                            print(f"[TAKEOFF WARN {lbl}] commander.enHighLevel=1 failed: {e}")
                    try:
                        scf.cf.supervisor.send_arming_request(True)
                    except Exception as e:
                        print(f"[TAKEOFF WARN {lbl}] send_arming_request(True) failed: {e}")
                    time.sleep(0.05)
                sleep_with_sync(0.4)
                for u, scf in active_scfs.items():
                    try:
                        scf.cf.supervisor.send_arming_request(True)
                    except Exception:
                        pass
                    if u in tripod_scfs:
                        try:
                            scf.cf.commander.send_setpoint(0.0, 0.0, 0.0, 0)  # Unlock thrust safety
                        except Exception:
                            pass
                    time.sleep(0.03)
                sleep_with_sync(0.5)

                # 2. Launch flying drones via HighLevelCommander.takeoff
                for u, scf in flying_scfs.items():
                    lbl = u.split('/')[-1]
                    try:
                        scf.cf.high_level_commander.takeoff(DEFAULT_TAKEOFF_ALTITUDE, 3.0)
                    except Exception as e:
                        print(f"[TAKEOFF WARN {lbl}] takeoff() failed: {e}")
                    time.sleep(0.05)

                # 3. Gently ramp anchored tripod HEAVY_QUAD motors to fixed safe open-loop thrust (no PID windup!)
                if tripod_scfs:
                    print(f"[TRIPOD] Ramping anchored HEAVY_QUAD {[u.split('/')[-1] for u in tripod_scfs]} to fixed safe thrust={self.tripod_thrust}...")
                    ramp_steps = 15
                    for step_i in range(1, ramp_steps + 1):
                        cur_thr = int(self.tripod_thrust * (step_i / float(ramp_steps)))
                        for u, scf in tripod_scfs.items():
                            try:
                                scf.cf.commander.send_setpoint(0.0, 0.0, 0.0, cur_thr)
                            except Exception:
                                pass
                        sleep_with_sync(0.10)
                else:
                    sleep_with_sync(1.5)

                # 4. Verify liftoff on flying drones; retry once for any flying drone still on the floor
                still_on_floor = []
                with self.lock:
                    for u in flying_scfs:
                        rs = self.real_states.get(u, {})
                        if float(rs.get('z', 0.0)) < 0.08:
                            still_on_floor.append(u)
                if still_on_floor:
                    print(f"[TAKEOFF RETRY] Still on floor after 1.5s: {[u.split('/')[-1] for u in still_on_floor]} -> re-arming & retrying takeoff...")
                    for u in still_on_floor:
                        scf = flying_scfs[u]
                        lbl = u.split('/')[-1]
                        try:
                            en_hl = scf.cf.param.get_value('commander.enHighLevel', timeout=0.8)
                        except Exception:
                            en_hl = '?'
                        print(f"  [DIAG {lbl}] enHighLevel={en_hl} | armed={getattr(scf.cf.supervisor, 'is_armed', '?')} | can_arm={getattr(scf.cf.supervisor, 'can_be_armed', '?')}")
                        try:
                            scf.cf.commander.send_notify_setpoint_stop()
                            scf.cf.param.set_value('commander.enHighLevel', '1')
                            scf.cf.supervisor.send_arming_request(True)
                            time.sleep(0.25)
                            scf.cf.high_level_commander.takeoff(DEFAULT_TAKEOFF_ALTITUDE, 3.0)
                        except Exception as e:
                            print(f"  [RETRY ERR {lbl}] {e}")
                # Keep streaming tripod thrust during remaining takeoff wait
                t_rem = time.time() + 2.0
                while time.time() < t_rem:
                    for u, scf in tripod_scfs.items():
                        try:
                            scf.cf.commander.send_setpoint(0.0, 0.0, 0.0, self.tripod_thrust)
                        except Exception:
                            pass
                    if time.time() - last_fb_send >= 0.10:
                        broadcast_sync_pos()
                    time.sleep(0.05)

            def do_safe_land_all():
                flying_scfs = {u: s for u, s in active_scfs.items() if u not in self.tripod_uris}
                tripod_scfs = {u: s for u, s in active_scfs.items() if u in self.tripod_uris}

                # Smoothly spin down anchored tripod HEAVY_QUAD motors first so downwash stops before landing
                if tripod_scfs:
                    print(f"[TRIPOD] Spinning down anchored HEAVY_QUAD {[u.split('/')[-1] for u in tripod_scfs]}...")
                    for step_i in range(10, -1, -1):
                        cur_thr = int(self.tripod_thrust * (step_i / 10.0))
                        for u, scf in tripod_scfs.items():
                            try:
                                scf.cf.commander.send_setpoint(0.0, 0.0, 0.0, cur_thr)
                            except Exception:
                                pass
                        pause_streaming(0.08)
                    for u, scf in tripod_scfs.items():
                        try:
                            scf.cf.commander.send_stop_setpoint()
                            scf.cf.supervisor.send_arming_request(False)
                        except Exception:
                            pass

                if not flying_scfs:
                    return

                # 1. Deconflict horizontal XY landing spots (Return-to-Home pad when enabled) so none land on top of another
                uris_list = [u for u in flying_scfs.keys() if u not in landed_single_uris]
                land_xy = {}
                cur_z = {}
                shifted_any = False
                with self.lock:
                    # Streaming: descend in place (only small anti-stacking shifts). A long return-to-home line at
                    # flight height can cross the tripod HEAVY_QUAD, which is how the 20/11 crash happened.
                    use_rth = self.rth_land and not self.stream
                    for u in uris_list:
                        rs = self.real_states.get(u, {})
                        cur_x, cur_y = float(rs.get('x', 0.0)), float(rs.get('y', 0.0))
                        pad_ok = use_rth and u in takeoff_pads
                        if pad_ok and not _rth_line_clear((cur_x, cur_y), takeoff_pads[u]):
                            pad_ok = False
                            print(f"[LAND] 0x{u.split('/')[-1]}: straight return-to-home would pass near HEAVY_QUAD -> landing in place")
                        if pad_ok:
                            px, py = takeoff_pads[u]
                            land_xy[u] = [max(-1.75, min(1.75, px)), max(-1.30, min(1.30, py))]
                            if math.hypot(px - cur_x, py - cur_y) > 0.12:
                                shifted_any = True
                        else:
                            land_xy[u] = [cur_x, cur_y]
                        cur_z[u] = max(0.20, min(float(rs.get('z', DEFAULT_TAKEOFF_ALTITUDE)), 1.45))

                for _ in range(8):
                    for i in range(len(uris_list)):
                        for j in range(i + 1, len(uris_list)):
                            ui, uj = uris_list[i], uris_list[j]
                            dx = land_xy[ui][0] - land_xy[uj][0]
                            dy = land_xy[ui][1] - land_xy[uj][1]
                            d_xy = math.hypot(dx, dy)
                            min_sep = 0.52 if (ui in self.bolt_uris.values() or uj in self.bolt_uris.values()) else 0.38
                            if d_xy < min_sep:
                                ang = math.atan2(dy, dx) if d_xy > 1e-3 else (i * 1.7 + j * 0.9)
                                push = 0.52 * (min_sep - d_xy)
                                land_xy[ui][0] = max(-1.75, min(1.75, land_xy[ui][0] + math.cos(ang) * push))
                                land_xy[ui][1] = max(-1.30, min(1.30, land_xy[ui][1] + math.sin(ang) * push))
                                land_xy[uj][0] = max(-1.75, min(1.75, land_xy[uj][0] - math.cos(ang) * push))
                                land_xy[uj][1] = max(-1.30, min(1.30, land_xy[uj][1] - math.sin(ang) * push))
                                shifted_any = True

                if self.stream:
                    pads = {u: land_xy[u] for u in uris_list} if shifted_any else {}
                    print(f"[LAND] Streaming landing ({'to deconflicted pads, then ' if pads else ''}descent at ~0.15 m/s)...")
                    stream_land(uris_list, pads, from_main_loop=True)  # drones landing alone keep their own trackers
                    return

                if shifted_any and len(uris_list) >= 1:
                    print("[LAND] Returning drones to deconflicted landing pads before gentle descent...")
                    t_rth = 1.8
                    with self.lock:
                        cur_xy = {u: (float(self.real_states.get(u, {}).get('x', 0.0)), float(self.real_states.get(u, {}).get('y', 0.0))) for u in uris_list}
                    for u in uris_list:
                        scf = flying_scfs[u]
                        # average speed <= vmax (was a fixed 1.8 s, i.e. ~1 m/s across the cage)
                        t_u = max(1.8, math.hypot(land_xy[u][0] - cur_xy[u][0], land_xy[u][1] - cur_xy[u][1]) / max(0.20, self.vmax))
                        t_rth = max(t_rth, t_u)
                        try:
                            scf.cf.high_level_commander.go_to(land_xy[u][0], land_xy[u][1], cur_z[u], yaw=0.0, duration_s=t_u, relative=False)
                        except Exception:
                            pass
                    sleep_with_sync(t_rth + 0.1)

                # 2. Slow, gentle descent (~0.15 m/s) down to floor
                max_z = max(cur_z.values()) if cur_z else DEFAULT_TAKEOFF_ALTITUDE
                descent_duration = max(3.8, min(7.5, max_z / 0.15))
                print(f"[LAND] Descending slowly over {descent_duration:.1f}s (waiting for physical touchdown <= 8cm before stopping motors)...")
                for u, scf in flying_scfs.items():
                    try:
                        scf.cf.high_level_commander.land(0.0, descent_duration)
                    except Exception:
                        pass
                sleep_with_sync(descent_duration)

                # 3. Closed-loop touchdown wait: do NOT cut motors until drones are genuinely down on the floor (<= 8cm)
                t_wait_start = time.time()
                while time.time() - t_wait_start < 4.5:
                    still_airborne = False
                    with self.lock:
                        for u in uris_list:
                            rs = self.real_states.get(u, {})
                            lh_ok = (rs.get('lighthouse', 0) == 1 and rs.get('lh_status', 0) > 0 and rs.get('bs_active', 0) > 0)
                            if lh_ok and float(rs.get('z', 0.0)) > 0.085:
                                still_airborne = True
                                break
                    if not still_airborne:
                        break
                    for u, scf in flying_scfs.items():
                        try:
                            scf.cf.high_level_commander.land(0.0, 1.2)
                        except Exception:
                            pass
                    sleep_with_sync(0.4)

                for u, scf in flying_scfs.items():
                    try:
                        scf.cf.high_level_commander.stop()
                    except Exception:
                        pass
                    try:
                        scf.cf.supervisor.send_arming_request(False)
                    except Exception:
                        pass

            def do_land_single_drone(target_uri):
                scf = active_scfs.get(target_uri)
                if scf is None:
                    return
                lbl = target_uri.split('/')[-1]
                print(f"[SINGLE LAND] Gently landing ONLY 0x{lbl} while rest of fleet keeps flying...")
                if self.stream:
                    stream_landing.add(target_uri)
                    stream_land([target_uri], {}, from_main_loop=False)  # in place, never a long line across HEAVY_QUAD
                    stream_landing.discard(target_uri)
                    print(f"[SINGLE LAND] 0x{lbl} landed (streamed) and disarmed.")
                    return
                with self.lock:
                    rs = self.real_states.get(target_uri, {})
                    cz = max(0.25, min(float(rs.get('z', DEFAULT_TAKEOFF_ALTITUDE)), 1.45))
                    cxy = (float(rs.get('x', 0.0)), float(rs.get('y', 0.0)))
                    pad = takeoff_pads.get(target_uri) if self.rth_land else None
                    if pad is not None and not _rth_line_clear(cxy, pad):
                        print(f"[SINGLE LAND] 0x{lbl}: straight return-to-home would pass near HEAVY_QUAD -> landing in place")
                        pad = None
                if pad is not None:
                    t_pad = max(1.8, math.hypot(pad[0] - cxy[0], pad[1] - cxy[1]) / max(0.20, self.vmax))
                    try:
                        scf.cf.high_level_commander.go_to(pad[0], pad[1], cz, yaw=0.0, duration_s=t_pad, relative=False)
                    except Exception:
                        pass
                    time.sleep(t_pad + 0.1)
                desc_t = max(3.5, min(6.5, cz / 0.15))
                try:
                    scf.cf.high_level_commander.land(0.0, desc_t)
                except Exception:
                    pass
                time.sleep(desc_t + 0.5)
                try:
                    scf.cf.high_level_commander.stop()
                    scf.cf.supervisor.send_arming_request(False)
                except Exception:
                    pass
                print(f"[SINGLE LAND] 0x{lbl} safely landed and disarmed.")

            last_handled_fly_seq = -1
            takeoff_complete_time = 0.0
            low_bat_since = {}
            last_goto_time = {u: 0.0 for u in self.bitcraze_uris}
            last_goto_target = {}
            goto_hold = set()       # drones held by the gap guard
            goto_gap_warn = {}
            last_safety_warn = 0.0
            if self.no_takeoff:
                print("[LIVE BENCH MODE (--no-takeoff)] Radio link ACTIVE, motors DISARMED. Waiting for simulator telemetry.")
            elif self.auto_takeoff:
                ok, reason = self._check_takeoff_safety()
                if ok:
                    print(f"[LIVE MODE (--auto-takeoff)] Initiating high_level_commander takeoff to {DEFAULT_TAKEOFF_ALTITUDE:.2f}m...")
                    flight_phase = "TAKING_OFF"
                    try:
                        do_arm_and_takeoff_all()
                    finally:
                        flight_phase = "FLYING"
                    takeoff_complete_time = time.time()
                else:
                    print(f"[SAFETY HOLD] {reason}")
            else:
                for s_idx, (bid, u) in enumerate(sorted(self.bolt_uris.items())):
                    print(f"  [ASSIGNED] Real BOLT   0x{u.split('/')[-1]} ({u}) -> Sim BOLT #{s_idx}")
                for s_idx, (cid, u) in enumerate(sorted(self.cf_uris.items())):
                    print(f"  [ASSIGNED] Real CF     0x{u.split('/')[-1]} ({u}) -> Sim CF #{s_idx}")
                for u in self.tripod_uris:
                    print(f"  [ASSIGNED] Real TRIPOD 0x{u.split('/')[-1]} ({u}) -> Anchored HEAVY_QUAD Obstacle (fixed thrust={self.tripod_thrust}, NO flight)")
                print("[READY ON GROUND] Motors DISARMED. Streaming fleet counts + real room pose (UDP 9091/9092). Click 'TAKE OFF' to launch.")

            # Ctrl+C ends the loop normally so the airborne landing below still runs.
            # A second Ctrl+C quits immediately.
            def request_stop(signum, frame):
                print("\n[LIVE MODE] Ctrl+C -> landing first (press Ctrl+C again to quit now)")
                self.running = False
                signal.signal(signal.SIGINT, signal.default_int_handler)
            signal.signal(signal.SIGINT, request_stop)

            while self.running:
                wd_state = self.watchdog_check()
                with self.lock:
                    req_cmd = self.hil_cmd
                    req_seq = self.hil_seq
                    req_land_one_seq = self.land_one_seq
                    req_land_one_lbl = self.land_one_label

                if (not self.no_takeoff and flight_phase == "FLYING" and
                        req_land_one_seq != last_handled_land_one_seq and req_land_one_lbl):
                    last_handled_land_one_seq = req_land_one_seq
                    norm_lbl = req_land_one_lbl.replace("0X", "").strip()
                    for u_cand in active_scfs:
                        if u_cand.split('/')[-1].upper() == norm_lbl and u_cand not in landed_single_uris and u_cand not in self.tripod_uris:
                            landed_single_uris.add(u_cand)
                            threading.Thread(target=do_land_single_drone, args=(u_cand,), daemon=True).start()
                            break

                if not self.no_takeoff:
                    if req_cmd == "ESTOP" and flight_phase == "FLYING":
                        print("[E-STOP] Emergency motor cut requested from Simulator -> Disarming immediately!")
                        for u, scf in active_scfs.items():
                            try:
                                scf.cf.high_level_commander.stop()
                                scf.cf.commander.send_stop_setpoint()
                                scf.cf.supervisor.send_arming_request(False)
                            except Exception:
                                pass
                        last_handled_fly_seq = req_seq
                        flight_phase = "GROUND"
                    elif flight_phase in ("GROUND", "SAFETY_LANDED") and req_cmd == "FLY" and req_seq != last_handled_fly_seq:
                        ok, reason = self._check_takeoff_safety()
                        if ok:
                            print(f"[TAKE OFF] Simulator requested TAKE OFF -> high_level_commander.takeoff({DEFAULT_TAKEOFF_ALTITUDE:.2f}m, 3.0s)...")
                            last_handled_fly_seq = req_seq
                            # SwarmLab keeps the twins on the real poses while this phase is reported, so no twin
                            # runs ahead of its drone during the ~6 s takeoff sequence (cause of the 20/11 crash)
                            flight_phase = "TAKING_OFF"
                            last_safety_reason = ""
                            try:
                                do_arm_and_takeoff_all()
                            finally:
                                flight_phase = "FLYING"
                            takeoff_complete_time = time.time()
                            stream_trackers.clear()  # streaming restarts from each drone's real pose
                            stream_landing.clear()
                            low_bat_since.clear()
                            last_goto_target.clear()
                            for u_k in last_goto_time:
                                last_goto_time[u_k] = 0.0
                            print("[FLYING] High-level takeoff complete. " + ("Streaming mirror-mode setpoints (--stream)." if self.stream else "Tracking simulator waypoints via high_level_commander.go_to!"))
                        else:
                            now_w = time.time()
                            if now_w - last_safety_warn >= 2.0:
                                last_safety_warn = now_w
                                print(f"[SAFETY HOLD - REFUSING BLIND TAKEOFF] {reason}")
                    elif flight_phase == "FLYING":
                        # Check outer emergency cage boundary and sustained low battery
                        safety_land_reason = None
                        now_chk = time.time()
                        with self.lock:
                            for uri in self.bitcraze_uris:
                                if uri in landed_single_uris:
                                    continue
                                rs = self.real_states.get(uri, {})
                                if uri not in self.tripod_uris:
                                    lh_valid = (rs.get('lighthouse', 0) == 1 and rs.get('lh_status', 0) > 0 and rs.get('bs_active', 0) > 0 and rs.get('varPX', 99.0) < 0.25)
                                    if lh_valid:
                                        rx, ry, rz = rs.get('x', 0.0), rs.get('y', 0.0), rs.get('z', 0.0)
                                        if (rx < -2.25 or rx > 2.25 or
                                            ry < -1.68 or ry > 1.68 or
                                            rz > 1.82):
                                            safety_land_reason = f"OUTER GEOFENCE BREACH on {uri.split('/')[-1]} ({rx:+.2f},{ry:+.2f},{rz:.2f}m)"
                                            break
                                vb = rs.get('vbat', 0.0)
                                if 1.5 < vb < 3.00:
                                    if uri not in low_bat_since:
                                        low_bat_since[uri] = now_chk
                                    elif now_chk - low_bat_since[uri] > 2.5:
                                        safety_land_reason = f"LOW BATTERY on {uri.split('/')[-1]} ({vb:.2f}V < 3.00V)"
                                        break
                                else:
                                    low_bat_since.pop(uri, None)

                        if safety_land_reason or req_cmd == "LAND" or wd_state == "LANDING":
                            reason = safety_land_reason or ("Watchdog UDP timeout (>1.0s)" if wd_state == "LANDING" else "Simulator LAND button")
                            print(f"[LAND] {reason} -> high_level_commander.land(0.0, 3.0s)...")
                            last_handled_fly_seq = req_seq
                            last_safety_reason = safety_land_reason or ""
                            flight_phase = "SAFETY_LANDED" if safety_land_reason else "GROUND"
                            do_safe_land_all()
                            print("[GROUND] Fleet safely landed and stopped. Click 'TAKE OFF' in Simulator for next flight.")

                now_cmd = time.time()
                dt_stream = now_cmd - last_stream_tick[0]
                last_stream_tick[0] = now_cmd
                if self.stream and flight_phase == "FLYING" and not self.sim_mirror and now_cmd - last_mirror_warn[0] > 2.0:
                    last_mirror_warn[0] = now_cmd
                    print("[STREAM] SwarmLab is not in --mirror-stream mode: holding every drone in place (no go_to fallback).")
                if not self.no_takeoff and flight_phase == "FLYING":
                    for uri, scf in active_scfs.items():
                        if uri in landed_single_uris:
                            continue
                        if uri in self.tripod_uris:
                            # Anchored tripod HEAVY_QUAD: stream fixed safe open-loop thrust (never takeoff/go_to!)
                            try:
                                scf.cf.commander.send_setpoint(0.0, 0.0, 0.0, self.tripod_thrust)
                            except Exception:
                                pass
                            continue
                        with self.lock:
                            matched_id, d_state = self._lookup_sim_drone(uri)
                            r_state = self.real_states.get(uri, {'x': 0.0, 'y': 0.0, 'z': DEFAULT_TAKEOFF_ALTITUDE, 'lighthouse': 1, 'lh_status': 0, 'bs_active': 0, 'varPX': 99.0})

                        if self.stream:
                            if uri in stream_landing:
                                continue
                            with self.lock:
                                p_real, pose_valid, pose_age = _pose_of(uri)
                                sim_mirror = self.sim_mirror
                            tr = stream_trackers.get(uri)
                            if tr is None:
                                tr = StreamTracker(vmax_xy=self.vmax)
                                stream_trackers[uri] = tr
                            if not tr.started:
                                tr.start(p_real)  # start from the real drone, never from the twin
                            with self.lock:
                                ko_xy, ko_r = _keep_out_for(uri)
                            if ko_xy is not None:
                                tr.set_keep_out(ko_xy, ko_r)
                            cmd_ok = (wd_state == "OK" and sim_mirror and d_state is not None
                                      and d_state.get('mir', 0) == 1 and d_state.get('mirror_cmd_vel') is not None)
                            v_cmd = d_state['mirror_cmd_vel'] if cmd_ok else (0.0, 0.0, 0.0)
                            sp, st_status = tr.step(now_cmd, dt_stream, p_real, pose_valid, pose_age, v_cmd, cmd_ok)
                            try:
                                scf.cf.commander.send_position_setpoint(sp[0], sp[1], sp[2], 0.0)
                            except Exception:
                                pass
                            if st_status == LAND_NO_POSE and uri not in landed_single_uris:
                                print(f"[STREAM] 0x{uri.split('/')[-1]}: no valid Lighthouse pose for {tr.lost_land_after_s:.1f}s -> landing it")
                                landed_single_uris.add(uri)
                                threading.Thread(target=do_land_single_drone, args=(uri,), daemon=True).start()
                            continue

                        if wd_state == "OK" and d_state:
                            cmd = d_state['cmd_vel']
                            raw_target_z = max(0.45, min(float(d_state['sim_pos'][1]), 1.35))
                            climb_alpha = min(1.0, max(0.0, (now_cmd - takeoff_complete_time) / 2.0))
                            target_z = DEFAULT_TAKEOFF_ALTITUDE + (raw_target_z - DEFAULT_TAKEOFF_ALTITUDE) * climb_alpha

                            # Convert sim XY target (x_sim, z_sim) -> Lighthouse ENU (x_lh = x_sim, y_lh = -z_sim)
                            tgt_x_lh = max(-1.75, min(1.75, float(d_state['sim_pos'][0])))
                            tgt_y_lh = max(-1.30, min(1.30, -float(d_state['sim_pos'][2])))

                            prev_tgt = last_goto_target.get(uri)
                            tgt_shift = 999.0 if prev_tgt is None else math.sqrt(
                                (tgt_x_lh - prev_tgt[0])**2 + (tgt_y_lh - prev_tgt[1])**2 + (target_z - prev_tgt[2])**2
                            )
                            elapsed_since_goto = now_cmd - last_goto_time.get(uri, 0.0)

                            rx_cur = float(r_state.get('x', tgt_x_lh))
                            ry_cur = float(r_state.get('y', tgt_y_lh))
                            rz_cur = float(r_state.get('z', target_z))
                            gap_xy = math.hypot(tgt_x_lh - rx_cur, tgt_y_lh - ry_cur)

                            # Gap guard: go_to flies a straight line to the target, whatever is in between. If the twin
                            # is far from its drone, do not chase it: hold where the drone is and warn the operator.
                            if self.max_goto_gap > 0.0 and gap_xy > self.max_goto_gap:
                                if uri not in goto_hold:
                                    goto_hold.add(uri)
                                    try:
                                        scf.cf.high_level_commander.go_to(rx_cur, ry_cur, max(0.45, min(rz_cur, 1.35)),
                                                                          yaw=0.0, duration_s=1.0, relative=False)
                                    except Exception:
                                        pass
                                    last_goto_time[uri] = now_cmd
                                    last_goto_target[uri] = (rx_cur, ry_cur, rz_cur)
                                if now_cmd - goto_gap_warn.get(uri, 0.0) >= 2.0:
                                    goto_gap_warn[uri] = now_cmd
                                    print(f"[GAP GUARD] 0x{uri.split('/')[-1]}: twin is {gap_xy:.2f} m from the drone "
                                          f"(> {self.max_goto_gap:.2f} m) -> holding instead of a straight go_to")
                                continue
                            goto_hold.discard(uri)

                            # Avoid overlapping go_to polynomials: only dispatch when previous segment completes or objective shifts
                            if (elapsed_since_goto >= 0.85 and tgt_shift > 0.04) or (elapsed_since_goto >= 0.35 and tgt_shift > 0.28):
                                dist_3d = math.sqrt((tgt_x_lh - rx_cur)**2 + (tgt_y_lh - ry_cur)**2 + (target_z - rz_cur)**2)
                                # No upper cap on the duration, so the segment never runs faster than --vmax
                                duration_s = max(0.85, dist_3d / max(0.20, self.vmax))

                                scf.cf.high_level_commander.go_to(
                                    tgt_x_lh, tgt_y_lh, target_z,
                                    yaw=0.0,
                                    duration_s=duration_s,
                                    relative=False
                                )
                                last_goto_time[uri] = now_cmd
                                last_goto_target[uri] = (tgt_x_lh, tgt_y_lh, target_z)

                if self.mavlink_conn and flight_phase == "FLYING" and wd_state == "OK":
                    with self.lock:
                        heavy_quad_state = next((v for v in self.drone_states.values() if v['type'] == 'HEAVY_QUAD'), None)
                    if heavy_quad_state:
                        vx, vy, vz = heavy_quad_state['cmd_vel']
                        self.mavlink_conn.mav.set_position_target_local_ned_send(
                            0, self.mavlink_conn.target_system, self.mavlink_conn.target_component,
                            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                            0b0000111111000111,
                            0, 0, 0,
                            vx, -vy, -vz,
                            0, 0, 0, 0, 0
                        )

                now = time.time()
                if now - last_fb_send >= 0.10:
                    broadcast_sync_pos()
                    if self.flog.enabled:  # twins as the bridge sees them, in the Lighthouse frame (10 Hz)
                        with self.lock:
                            tw = [(k, v) for k, v in self.drone_states.items()]
                        for sim_id, st in tw:
                            sx, sy, sz = (float(c) for c in st['sim_pos'])
                            self.flog.twin(sim_id, st.get('type', ''), (sx, -sz, sy), st.get('mir', ''), st.get('mirror_cmd_vel'))

                if now - last_status_print >= 0.5:
                    last_status_print = now
                    with self.lock:
                        parts = []
                        for uri in self.bitcraze_uris:
                            mid, st = self._lookup_sim_drone(uri)
                            rs = self.real_states.get(uri, {})
                            bat = rs.get('vbat', 0.0)
                            rx, ry, rz = rs.get('x', 0.0), rs.get('y', 0.0), rs.get('z', 0.0)
                            lh_tag = ""
                            if rs.get('lighthouse', 0) == 1:
                                lh_tag = f" LH={'OK' if (rs.get('lh_status',0) > 0 and rs.get('bs_active',0) > 0) else 'NO_SIG'}(bs={hex(rs.get('bs_active',0))})"
                            if uri in self.tripod_uris:
                                thr_str = f"THR={self.tripod_thrust}" if flight_phase == "FLYING" else "IDLE"
                                parts.append(f"{uri.split('/')[-1]}[TRIPOD {thr_str}] pos=({rx:+.2f},{ry:+.2f},{rz:.2f}) {bat:.2f}V{lh_tag}")
                            elif st:
                                cv = st['cmd_vel']
                                parts.append(f"{uri.split('/')[-1]}<-sim#{mid} cmd=({cv[0]:+.2f},{cv[1]:+.2f},{cv[2]:+.2f}) pos=({rx:+.2f},{ry:+.2f},{rz:.2f}) {bat:.2f}V{lh_tag}")
                            else:
                                parts.append(f"{uri.split('/')[-1]} pos=({rx:+.2f},{ry:+.2f},{rz:.2f}) {bat:.2f}V{lh_tag} (no sim match)")
                    print(f"[{flight_phase} | SIM={req_cmd} | UDP:{wd_state}] {self.packet_rate:4.1f}Hz | {' ; '.join(parts)}")

                time.sleep(1.0 / 30.0)

            if flight_phase == "FLYING" and not self.no_takeoff:
                print("[LIVE MODE] Shutdown requested while airborne -> Executing high_level_commander.land(0.0, 3.0)...")
                do_safe_land_all()
            else:
                for u, scf in active_scfs.items():
                    try:
                        scf.cf.high_level_commander.stop()
                        scf.cf.commander.send_stop_setpoint()
                        scf.cf.supervisor.send_arming_request(False)
                    except Exception:
                        pass
            fb_sock.close()
            print("[LIVE MODE] Bridge cleanup finished safely.")
        finally:
            for lg_c in self._active_log_confs:
                try:
                    lg_c.stop()
                    lg_c.delete()
                except Exception:
                    pass
            self._active_log_confs.clear()
            for u, scf in active_scfs.items():
                try:
                    scf.close_link()
                except Exception:
                    pass
            if self.flog.enabled:
                _builtin_print(f"[FLIGHT LOG] Saved to {self.flog.dir}")
            _EVENT_LOG = None
            self.flog.close()

    def run(self):
        self.running = True
        self.start_socket()

        recv_thread = threading.Thread(target=self.receive_loop, daemon=True)
        recv_thread.start()

        try:
            if self.dry_run:
                self.run_dry_run()
            else:
                self.run_live()
        except KeyboardInterrupt:
            print("\n[BRIDGE] Keyboard interrupt received. Shutting down bridge cleanly...")
        finally:
            self.running = False
            if self.sock:
                self.sock.close()
            print("[BRIDGE] Shutdown complete.")

LAST_FLEET_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "last_fleet.json")

def _format_uri(addr_token, default_channel=80):
    tok = addr_token.strip()
    if tok.startswith("radio://"):
        return tok
    if tok.lower().startswith("0x"):
        tok = tok[2:]
    if "/" in tok:
        ch, addr = tok.split("/", 1)
        addr = addr.lstrip("0x").lstrip("0X") or "0"
        return f"radio://0/{ch}/2M/{addr.upper()}"
    return f"radio://0/{default_channel}/2M/{tok.upper()}"

def load_last_fleet(config_path):
    if os.path.exists(LAST_FLEET_FILE):
        try:
            with open(LAST_FLEET_FILE, "r") as f:
                data = json.load(f)
                if data.get("drones") or data.get("heavy_quad"):
                    return data
        except Exception:
            pass
    # Seed from config.yaml if last_fleet.json does not exist yet
    drones = []
    heavy_quad = False
    if YAML_AVAILABLE and os.path.exists(config_path):
        try:
            with open(config_path, "r") as f:
                cfg = yaml.safe_load(f) or {}
            fl = cfg.get("fleet", {})
            for item in fl.get("crazyflies", []):
                if item.get("enabled", False) and item.get("uri"):
                    drones.append({"type": "CF", "uri": item["uri"]})
            for item in fl.get("bolts", []):
                if item.get("enabled", False) and item.get("uri"):
                    drones.append({"type": "BOLT", "uri": item["uri"]})
            for item in fl.get("tripods", []):
                if item.get("enabled", False) and item.get("uri"):
                    drones.append({"type": "TRIPOD", "uri": item["uri"]})
            b = fl.get("bolt", {})
            if isinstance(b, dict) and b.get("enabled", False) and b.get("uri"):
                drones.append({"type": "BOLT", "uri": b["uri"]})
            heavy_quad = bool(fl.get("heavy_quad", {}).get("enabled", False))
        except Exception:
            pass
    return {"drones": drones, "heavy_quad": heavy_quad}

def save_fleet_selection(drones, heavy_quad_enabled, config_path):
    os.makedirs(os.path.dirname(LAST_FLEET_FILE), exist_ok=True)
    with open(LAST_FLEET_FILE, "w") as f:
        json.dump({"drones": drones, "heavy_quad": heavy_quad_enabled}, f, indent=2)

    if YAML_AVAILABLE and os.path.exists(config_path):
        try:
            with open(config_path, "r") as f:
                cfg = yaml.safe_load(f) or {}
        except Exception:
            cfg = {}
    else:
        cfg = {}

    fleet = cfg.setdefault("fleet", {})
    cfs = [d for d in drones if d["type"] == "CF"]
    bolts = [d for d in drones if d["type"] == "BOLT"]
    tripods = [d for d in drones if d["type"] == "TRIPOD"]

    fleet["crazyflies"] = [
        {"id": i + 1, "uri": d["uri"], "enabled": True}
        for i, d in enumerate(cfs)
    ]
    fleet["bolts"] = [
        {"id": 10 + i, "uri": d["uri"], "enabled": True}
        for i, d in enumerate(bolts)
    ]
    fleet["tripods"] = [
        {"id": 20 + i, "uri": d["uri"], "enabled": True}
        for i, d in enumerate(tripods)
    ]
    if bolts:
        fleet["bolt"] = {"id": 10, "uri": bolts[0]["uri"], "enabled": True, "vmax": 0.45}
    else:
        fleet["bolt"] = {"id": 10, "uri": "radio://0/80/2M/10", "enabled": False, "vmax": 0.45}

    heavy_quad_cfg = fleet.setdefault("heavy_quad", {"id": 0, "mode": "virtual", "mavlink_connection": "udp:127.0.0.1:14550", "vmax": 0.35})
    heavy_quad_cfg["enabled"] = bool(heavy_quad_enabled)

    if YAML_AVAILABLE:
        with open(config_path, "w") as f:
            yaml.safe_dump(cfg, f, sort_keys=False)

def parse_interactive_fleet_input(raw_line, extra_flags):
    """Parses inputs like 'cf:12,3,5 bolt:10 --skip-offline' or '12 3 5'."""
    drones = []
    heavy_quad_enabled = False
    tokens = raw_line.strip().split()
    for tok in tokens:
        if tok.startswith("--"):
            extra_flags.add(tok)
            continue
        if ":" in tok:
            kind, vals = tok.split(":", 1)
            k = kind.strip().lower()
            if k in ("tripod", "anchor", "anchored"):
                for item in vals.split(","):
                    if item.strip():
                        drones.append({"type": "TRIPOD", "uri": _format_uri(item)})
                continue
            if k in ("heavy_quad", "heavy"):
                v_low = vals.strip().lower()
                if v_low in ("0", "off", "false", "no"):
                    continue
                elif v_low in ("1", "on", "true", "yes"):
                    heavy_quad_enabled = True
                else:
                    # e.g., heavy_quad:a3 -> real HEAVY_QUAD mounted on a tripod!
                    for item in vals.split(","):
                        if item.strip():
                            drones.append({"type": "TRIPOD", "uri": _format_uri(item)})
                continue
            dtype = "BOLT" if k in ("bolt", "b") else "CF"
            for item in vals.split(","):
                if item.strip():
                    drones.append({"type": dtype, "uri": _format_uri(item)})
        else:
            for item in tok.split(","):
                s = item.strip()
                if s:
                    addr_part = s.split("/")[-1].lstrip("0x").lstrip("0X").upper()
                    auto_type = "BOLT" if addr_part.startswith("B") else ("TRIPOD" if addr_part.startswith("A") else "CF")
                    drones.append({"type": auto_type, "uri": _format_uri(s)})
    return drones, heavy_quad_enabled

def _print_fleet_table(drones, heavy_quad_enabled):
    if drones or heavy_quad_enabled:
        print("  Current fleet:")
        for idx, d in enumerate(drones, 1):
            lbl = d["uri"].split("/")[-1]
            print(f"    [{idx}] {d['type']:<6} | 0x{lbl:<4} | {d['uri']}")
        if heavy_quad_enabled:
            print("    [+] HEAVY_QUAD (virtual/MAVLink heavy leader enabled)")
    else:
        print("  (Fleet is currently empty)")

def prompt_interactive_fleet(config_path, args):
    last = load_last_fleet(config_path)
    cur_drones = list(last.get("drones", []))
    cur_heavy_quad = bool(last.get("heavy_quad", False))

    print("=" * 74)
    print("  SwarmLab SWARM HIL BRIDGE — INTERACTIVE FLEET LAUNCHER")
    print("=" * 74)
    _print_fleet_table(cur_drones, cur_heavy_quad)

    print()
    print("  Commands:")
    print("    ENTER                  -> launch with the current fleet above")
    print("    add <drones>           -> add to list (e.g. 'add b3', 'add 9', 'add tripod:a3')")
    print("    rem <addrs>            -> remove from list (e.g. 'rem 5', 'rem b2,5', 'rem a3')")
    print("    clear                  -> clear the list")
    print("    <full fleet>           -> replace entire list & launch (e.g. 'cf:12,3 bolt:b2')")
    print("=" * 74)

    extra_flags = set()
    while True:
        raw = input("Fleet [ENTER = launch | add/rem ...] > ").strip()
        if raw == "":
            if cur_drones or cur_heavy_quad:
                chosen_drones, chosen_heavy_quad = cur_drones, cur_heavy_quad
                break
            print("  Fleet is empty — add at least one drone (e.g., add 12,3,9).")
            continue

        parts = raw.split(None, 1)
        cmd = parts[0].lower()
        rest = parts[1].strip() if len(parts) > 1 else ""

        if cmd in ("add", "+"):
            if not rest:
                print("  Usage: add <drones>  (e.g. add b3  or  add cf:9  or  add tripod:a3)")
                continue
            add_drones, add_heavy_quad = parse_interactive_fleet_input(rest, extra_flags)
            if add_heavy_quad:
                cur_heavy_quad = True
            existing_uris = {d["uri"].upper() for d in cur_drones}
            added_cnt = 0
            for nd in add_drones:
                u_key = nd["uri"].upper()
                if u_key not in existing_uris:
                    cur_drones.append(nd)
                    existing_uris.add(u_key)
                    added_cnt += 1
                else:
                    # Update type if user re-added with a new type (e.g. CF -> BOLT/TRIPOD)
                    for ex in cur_drones:
                        if ex["uri"].upper() == u_key:
                            ex["type"] = nd["type"]
            save_fleet_selection(cur_drones, cur_heavy_quad, config_path)
            print(f"  [ADDED {added_cnt} drone(s)]")
            _print_fleet_table(cur_drones, cur_heavy_quad)
            continue

        if cmd in ("rem", "rm", "remove", "del", "-"):
            if not rest:
                print("  Usage: rem <addrs>  (e.g. rem 5  or  rem b2,5  or  rem heavy_quad)")
                continue
            rem_tokens = []
            for tok in rest.replace(",", " ").split():
                t = tok.strip().lower()
                if t in ("heavy_quad", "heavy"):
                    cur_heavy_quad = False
                elif t:
                    if ":" in t:
                        t = t.split(":", 1)[1]
                    t = t.split("/")[-1].lstrip("0x").upper()
                    rem_tokens.append(t)
            before_n = len(cur_drones)
            cur_drones = [
                d for d in cur_drones
                if d["uri"].split("/")[-1].upper() not in rem_tokens
            ]
            removed_cnt = before_n - len(cur_drones)
            save_fleet_selection(cur_drones, cur_heavy_quad, config_path)
            print(f"  [REMOVED {removed_cnt} drone(s)]")
            _print_fleet_table(cur_drones, cur_heavy_quad)
            continue

        if cmd == "clear":
            cur_drones = []
            cur_heavy_quad = False
            save_fleet_selection(cur_drones, cur_heavy_quad, config_path)
            print("  [CLEARED]")
            _print_fleet_table(cur_drones, cur_heavy_quad)
            continue

        if cmd in ("go", "start", "run"):
            if cur_drones or cur_heavy_quad:
                chosen_drones, chosen_heavy_quad = cur_drones, cur_heavy_quad
                break
            print("  Fleet is empty — add at least one drone first.")
            continue

        # Full replacement line (e.g. "cf:12,3,9 bolt:b2")
        chosen_drones, chosen_heavy_quad = parse_interactive_fleet_input(raw, extra_flags)
        if not chosen_drones and not chosen_heavy_quad:
            print("  Could not parse any drones. Try: add b3  |  rem 5  |  cf:12,3 bolt:b2")
            continue
        break

    if "--no-takeoff" in extra_flags:
        args.no_takeoff = True
    if "--skip-offline" in extra_flags:
        args.skip_offline = True
    if "--dry-run" in extra_flags:
        args.dry_run = True

    save_fleet_selection(chosen_drones, chosen_heavy_quad, config_path)
    print(f"[SAVED] Fleet updated ({len(chosen_drones)} Bitcraze drone(s), HEAVY_QUAD={chosen_heavy_quad}) -> launching bridge...")

def _cleanup_stale_bridge_processes():
    """Cleanly terminates leftover swarm_hil_bridge.py processes and waits for Crazyradio USB release."""
    try:
        import psutil
        my_pid = os.getpid()
        parent_pid = os.getppid()
        stale = []
        for p in psutil.process_iter(["pid", "name", "cmdline"]):
            try:
                if p.info["pid"] in (my_pid, parent_pid):
                    continue
                cmd = " ".join(p.info.get("cmdline") or []).lower()
                if "swarm_hil_bridge.py" in cmd:
                    stale.append(p)
            except Exception:
                pass
        if stale:
            for p in stale:
                try:
                    p.terminate()
                except Exception:
                    pass
            _, alive = psutil.wait_procs(stale, timeout=2.0)
            for p in alive:
                try:
                    p.kill()
                except Exception:
                    pass
            time.sleep(0.35)  # Give Windows USB stack time to release Crazyradio PA handle
    except Exception:
        pass

def main():
    _cleanup_stale_bridge_processes()
    parser = argparse.ArgumentParser(description="SwarmLab Heterogeneous Swarm HIL Flight Bridge")
    parser.add_argument("--ip", type=str, default=DEFAULT_IP, help="UDP listening IP (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="UDP listening port (default: 9090)")
    parser.add_argument("--config", type=str, default="config.yaml", help="Path to config.yaml fleet configuration")
    parser.add_argument("--interactive", action="store_true", help="Prompt for drone IDs & types (with Enter to reuse last set)")
    parser.add_argument("--dry-run", action="store_true", help="Run in mock terminal dashboard mode without real hardware")
    parser.add_argument("--no-takeoff", action="store_true", help="Connect to Crazyflie(s) over Crazyradio WITHOUT spinning motors (safe bench test)")
    parser.add_argument("--auto-takeoff", action="store_true", help="Immediately take off on bridge startup without waiting for Simulator TAKE OFF button")
    parser.add_argument("--force-takeoff", action="store_true", help="Override Lighthouse pre-flight lock check (use with extreme caution)")
    parser.add_argument("--skip-offline", action="store_true", help="Automatically skip any offline/low-battery drones instead of aborting")
    parser.add_argument("--vmax", type=float, default=MAX_SAFE_VELOCITY, help="Maximum translational velocity clamp (default: 0.4 m/s)")
    parser.add_argument("--max-goto-gap", type=float, default=1.0, help="Hold a drone instead of a straight go_to when its twin is farther than this (m, horizontal; 0 disables)")
    parser.add_argument("--stream", action="store_true", help="Stream short-leash position setpoints from SwarmLab --mirror-stream (replaces go_to to the twin's position)")
    parser.add_argument("--keep-out-cf", type=float, default=0.60, help="--stream: horizontal keep-out radius (m) around the tripod HEAVY_QUAD for Crazyflies (0 disables)")
    parser.add_argument("--keep-out-bolt", type=float, default=0.65, help="--stream: horizontal keep-out radius (m) around the tripod HEAVY_QUAD for Bolts (0 disables)")
    parser.add_argument("--no-flight-log", action="store_true", help="Do not write the per-session flight log (hardware/flight_logs/)")
    parser.add_argument("--flight-log-dir", type=str, default=None, help="Folder for flight logs (default: hardware/flight_logs)")
    parser.add_argument("--tripod-thrust", type=int, default=20000, help="Fixed safe open-loop thrust (0..38000) for anchored tripod HEAVY_QUAD (default: 20000)")
    args = parser.parse_args()

    cfg_path = args.config
    if not os.path.exists(cfg_path):
        alt = os.path.join(os.path.dirname(os.path.abspath(__file__)), args.config)
        if os.path.exists(alt):
            cfg_path = alt

    if args.interactive:
        prompt_interactive_fleet(cfg_path, args)

    is_dry = args.dry_run or (not CFLIB_AVAILABLE)
    if not CFLIB_AVAILABLE and not args.dry_run:
        print("[NOTICE] cflib library not found in environment; running in DRY-RUN mock mode.")

    bridge = SwarmHILBridge(ip=args.ip, port=args.port, dry_run=is_dry, no_takeoff=args.no_takeoff, auto_takeoff=args.auto_takeoff, force_takeoff=args.force_takeoff, skip_offline=args.skip_offline, config_file=cfg_path, vmax=args.vmax, tripod_thrust=args.tripod_thrust, max_goto_gap=args.max_goto_gap, stream=args.stream, keep_out_cf=args.keep_out_cf, keep_out_bolt=args.keep_out_bolt, flight_log=not args.no_flight_log, flight_log_dir=args.flight_log_dir)
    bridge.run()

if __name__ == '__main__':
    main()
