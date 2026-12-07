"""End-to-end HIL test on a laptop: headless SwarmLab core + the real swarm_hil_bridge.py + fake cflib drones.

Starts from the 20/11 positions (3 Crazyflies, 1 Bolt, HEAVY_QUAD on its tripod at the cage centre, 1 m high),
takes off, flies, lands, then reports per drone: closest approach to HEAVY_QUAD, crashes, peak speed and the
twin-vs-real error. Compare the original chain (--chain goto) with the new one (--chain stream).

python3 run_e2e.py --chain goto|stream --sim-bin ../../simulator/build/swarmlab_live_headless --out DIR
         [--formation escort|vat|free] [--tripod-leader] [--fly-for 25] [--cmd-delay 0.25] [--log-delay 0.15]
         [--lh-loss URI_SUFFIX:T0:T1] [--no-wind]
Needs pyyaml (the bridge reads its fleet from yaml). Ports 9090-9092 on localhost must be free.
"""
import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
HW = os.path.dirname(HERE)

# 20/11 start positions (rec_20261120_160119.csv, first row), converted to the Lighthouse frame
START = {
    'radio://0/80/2M/E1': ('CF', [-1.2744, 0.1543, 0.05]),
    'radio://0/80/2M/E2': ('CF', [0.0218, 1.1577, 0.05]),
    'radio://0/80/2M/E3': ('CF', [0.8737, 0.3967, 0.05]),
    'radio://0/80/2M/EB': ('BOLT', [-0.1759, -1.0824, 0.05]),
}
TRIPOD_URI = 'radio://0/80/2M/A3'
TRIPOD_POS = [0.0, 0.0, 1.0]


def write_inputs(out, args):
    lh_loss = []
    if args.lh_loss:
        suf, t0, t1 = args.lh_loss.split(':')
        uri = next(u for u in START if u.endswith(suf))
        lh_loss.append({'uri': uri, 't0': float(t0), 't1': float(t1)})
    drones = {u: {'type': t, 'pos': p} for u, (t, p) in START.items()}
    drones[TRIPOD_URI] = {'type': 'TRIPOD', 'pos': TRIPOD_POS}
    world = {'drones': drones, 'cmd_delay_s': args.cmd_delay, 'log_delay_s': args.log_delay,
             'wind': {'A_down': 0.0 if args.no_wind else 4.0, 'A_out': 0.0 if args.no_wind else 2.0, 'R': 0.35},
             'lh_loss': lh_loss,
             'truth_csv': os.path.join(out, 'truth.csv'), 'events_json': os.path.join(out, 'events.json')}
    with open(os.path.join(out, 'world.json'), 'w') as f:
        json.dump(world, f, indent=1)
    cf = [u for u, (t, _) in START.items() if t == 'CF']
    bolts = [u for u, (t, _) in START.items() if t == 'BOLT']
    lines = ['fleet:', '  crazyflies:']
    lines += [f'  - id: {i + 1}\n    uri: {u}\n    enabled: true' for i, u in enumerate(cf)]
    lines += ['  bolts:'] + [f'  - id: {10 + i}\n    uri: {u}\n    enabled: true' for i, u in enumerate(bolts)]
    lines += ['  heavy_quad:\n    id: 0\n    mode: virtual\n    enabled: false',
              f'  tripods:\n  - uri: {TRIPOD_URI}\n    enabled: true']
    with open(os.path.join(out, 'fleet.yaml'), 'w') as f:
        f.write('\n'.join(lines) + '\n')


def run(args):
    out = os.path.abspath(args.out)
    os.makedirs(out, exist_ok=True)
    for name in ('truth.csv', 'events.json', 'sim.csv'):
        if os.path.exists(os.path.join(out, name)):
            os.remove(os.path.join(out, name))
    write_inputs(out, args)
    env = dict(os.environ)
    env['PYTHONPATH'] = os.path.join(HERE, 'fake_cflib') + os.pathsep + HW
    env['FAKE_CF_WORLD'] = os.path.join(out, 'world.json')
    env['PYTHONUNBUFFERED'] = '1'
    bridge_cmd = [sys.executable, os.path.join(HW, 'swarm_hil_bridge.py'), '--config', os.path.join(out, 'fleet.yaml'),
                  '--flight-log-dir', os.path.join(out, 'flight_logs')]
    sim_cmd = [os.path.abspath(args.sim_bin), '--mode', args.formation, '--fly-for', str(args.fly_for),
               '--out-csv', os.path.join(out, 'sim.csv')]
    if args.tripod_leader:
        sim_cmd.append('--tripod-leader')
    if args.chain == 'stream':
        bridge_cmd.append('--stream')
        sim_cmd.append('--mirror-stream')
        if args.keep_out_cf is not None:
            bridge_cmd += ['--keep-out-cf', str(args.keep_out_cf)]
        if args.keep_out_bolt is not None:
            bridge_cmd += ['--keep-out-bolt', str(args.keep_out_bolt)]
    blog = open(os.path.join(out, 'bridge.log'), 'w')
    slog = open(os.path.join(out, 'sim.log'), 'w')
    bridge = subprocess.Popen(bridge_cmd, cwd=os.path.join(out), env=env, stdout=blog, stderr=subprocess.STDOUT)
    time.sleep(2.5)
    sim = subprocess.Popen(sim_cmd, cwd=out, stdout=slog, stderr=subprocess.STDOUT)
    try:
        sim.wait(timeout=240)
    finally:
        time.sleep(1.0)
        bridge.send_signal(signal.SIGINT)
        try:
            bridge.wait(timeout=30)
        except subprocess.TimeoutExpired:
            bridge.kill()
        if sim.poll() is None:
            sim.kill()
    return out


def analyse(out):
    rows = list(csv.DictReader(open(os.path.join(out, 'truth.csv'))))
    events = json.load(open(os.path.join(out, 'events.json'))) if os.path.exists(os.path.join(out, 'events.json')) else []
    res = {}
    for u, (typ, _) in START.items():
        R = [r for r in rows if r['uri'] == u and float(r['t']) >= 0.0]
        best, vmax, first_move = 9.0, 0.0, None
        core_s, strict_t, core_t = 9.0, 0.0, 0.0
        r_core = 0.463 if typ == 'BOLT' else 0.409   # SwarmLab propeller core: tips + 0.04 m (Aerodynamics.cpp)
        prev_t = None
        for r in R:
            x, y, z = float(r['x']), float(r['y']), float(r['z'])
            t = float(r['t'])
            dtr = (t - prev_t) if prev_t is not None else 0.0
            prev_t = t
            rh = math.hypot(x - TRIPOD_POS[0], y - TRIPOD_POS[1])
            dz = z - TRIPOD_POS[2]
            if z > 0.3 and abs(dz) < 0.35:
                best = min(best, rh)
            if z > 0.3:
                s_core = math.hypot(rh / r_core, dz / 0.16)  # SwarmLab: z_coll_vert = 0.16 m for a heavy generator
                core_s = min(core_s, s_core)
                if s_core < 1.0:
                    core_t += dtr
                if rh < r_core and abs(dz) < 0.25:
                    strict_t += dtr
            sp = math.hypot(float(r['vx']), float(r['vy']))
            vmax = max(vmax, sp)
            if first_move is None and z > 0.3 and sp > 0.25:
                first_move = float(r['t'])
        crashed = any(e['uri'] == u and 'CRASH' in e['event'] for e in events)
        cut = any(e['uri'] == u and 'WATCHDOG' in e['event'] for e in events)
        res[u.split('/')[-1]] = {'type': typ, 'closest_to_HEAVY_QUAD_m': round(best, 3),
                                 'min_core_metric': round(core_s, 2), 'time_in_swarmlab_core_s': round(core_t, 2),
                                 'time_in_strict_zone_s': round(strict_t, 2), 'peak_speed_mps': round(vmax, 2),
                                 'first_horizontal_move_s': first_move, 'crash': crashed, 'watchdog_cut': cut}
    # twin vs real (SwarmLab's own columns) while flying
    sim_rows = list(csv.DictReader(open(os.path.join(out, 'sim.csv')))) if os.path.exists(os.path.join(out, 'sim.csv')) else []
    errs = {}
    for r in sim_rows:
        if r['type'] == 'HEAVY_QUAD' or float(r['real_z']) < 0.3:
            continue
        errs.setdefault(r['drone_id'], []).append(float(r['sim_real_err_m']))
    tw = {k: {'mean': round(sum(v) / len(v), 3), 'max': round(max(v), 3)} for k, v in errs.items() if v}
    summary = {'per_drone': res, 'twin_real_err_m_by_sim_id': tw, 'events': events}
    with open(os.path.join(out, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1, ensure_ascii=False)
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--chain', choices=['goto', 'stream'], required=True)
    ap.add_argument('--sim-bin', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--formation', default='escort')
    ap.add_argument('--tripod-leader', action='store_true')
    ap.add_argument('--fly-for', type=float, default=25.0)
    ap.add_argument('--cmd-delay', type=float, default=0.25)
    ap.add_argument('--log-delay', type=float, default=0.15)
    ap.add_argument('--lh-loss', default='')
    ap.add_argument('--no-wind', action='store_true')
    ap.add_argument('--keep-out-cf', type=float, default=None)
    ap.add_argument('--keep-out-bolt', type=float, default=None)
    ap.add_argument('--analyse-only', action='store_true')
    args = ap.parse_args()
    out = os.path.abspath(args.out) if args.analyse_only else run(args)
    print(json.dumps(analyse(out), indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
