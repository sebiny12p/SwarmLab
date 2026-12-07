#!/usr/bin/env python3
"""
SwarmLab - make Lighthouse config files without cfclient.

  estimate  Guided base-station geometry estimation with one Crazyflie/Bolt:
            origin, a point 1 m along +X, point(s) in the floor plane, then points
            around the flight space. Writes a config .yaml in the same format as
            cfclient's export (geometry + calibration), and can flash it to drones.
  save      Read the geometry and calibration stored in a drone and write them to a .yaml.
  compare   Compare two config files: base-station shift (cm) and rotation (deg).

Flashing reuses flash_lighthouse.py. Works with cflib 0.1.26-0.1.32 (pipeline API)
and cflib >= 0.1.33 (LhGeoEstimationManager). The solver itself is cflib's.

Examples:
  python lighthouse_geometry.py estimate --addr 9
  python lighthouse_geometry.py save --addr b2 --out lighthouse_configs/from_b2.yaml
  python lighthouse_geometry.py compare lighthouse_example.yaml lighthouse_configs/new.yaml
"""

import argparse
import json
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_OUT_DIR = os.path.join(HERE, "lighthouse_configs")
REFERENCE_DIST = 1.0  # m, the +X sample sets direction and scale
MIN_SPACE_SAMPLES = 6
NOT_CONVERGED_NOTE = ("note: the least-squares stopped at its iteration limit; cflib still uses the result. "
                      "Check the base-station positions below look right.")


# ---------------------------------------------------------------------------
# cflib compatibility (imported lazily so `compare` only needs pyyaml)
# ---------------------------------------------------------------------------

def _pose_sample_class():
    try:
        from cflib.localization.lighthouse_cf_pose_sample import LhCfPoseSample  # cflib >= 0.1.33
    except ImportError:
        from cflib.localization.lighthouse_types import LhCfPoseSample  # cflib <= 0.1.32
    return LhCfPoseSample


def _make_sample(angles):
    return _pose_sample_class()(angles_calibrated=angles)


def solve_geometry(origin, x_axis, xy_plane, space):
    """Returns (bs_poses {bs_id: Pose}, ok, info lines). Samples are LhCfPoseSample."""
    from cflib.localization.lighthouse_types import LhDeck4SensorPositions
    sensors = LhDeck4SensorPositions.positions
    try:
        from cflib.localization.lighthouse_geo_estimation_manager import (LhGeoEstimationManager,
                                                                         LhGeoInputContainer)
    except ImportError:
        LhGeoEstimationManager = None

    if LhGeoEstimationManager is not None:
        container = LhGeoInputContainer(sensors)
        container.set_origin_sample(origin)
        container.set_x_axis_sample(x_axis)
        container.set_xy_plane_samples(list(xy_plane))
        container.append_xyz_space_samples(list(space))
        sol = LhGeoEstimationManager.estimate_geometry(container.get_data_copy())
        info = [f"converged: {sol.has_converged}", f"step: {sol.progress_info}",
                f"origin: {sol.is_origin_sample_valid} {sol.origin_sample_info}".rstrip(),
                f"x-axis: {sol.is_x_axis_samples_valid} {sol.x_axis_samples_info}".rstrip(),
                f"xy-plane: {sol.is_xy_plane_samples_valid} {sol.xy_plane_samples_info}".rstrip(),
                f"space: {sol.xyz_space_samples_info}".rstrip(),
                f"errors: {sol.error_stats}"]
        if sol.general_failure_info:
            info.append(f"failure: {sol.general_failure_info}")
        if not sol.has_converged:
            info.append(NOT_CONVERGED_NOTE)
        # Same rule as cflib's own example: usable when every step passed; convergence is only a hint
        ok = bool(sol.progress_is_ok and sol.bs_poses)
        return dict(sol.bs_poses), ok, info

    # cflib <= 0.1.32: initial estimate -> least squares -> align -> scale (as cflib's own example)
    from cflib.localization.lighthouse_geometry_solver import LighthouseGeometrySolver
    from cflib.localization.lighthouse_initial_estimator import LighthouseInitialEstimator
    from cflib.localization.lighthouse_system_aligner import LighthouseSystemAligner
    from cflib.localization.lighthouse_system_scaler import LighthouseSystemScaler

    samples = [origin, x_axis] + list(xy_plane) + list(space)
    guess, cleaned = LighthouseInitialEstimator.estimate(samples, sensors)
    if len(cleaned) != len(samples):
        # The aligner needs origin/x-axis/xy-plane at fixed indices; an outlier there means a bad reference sample
        reference_ids = {id(s) for s in [origin, x_axis] + list(xy_plane)}
        if not reference_ids.issubset({id(s) for s in cleaned}):
            return {}, False, ["a reference sample (origin, +X or floor) was rejected as an outlier: record it again"]
    sol = LighthouseGeometrySolver.solve(guess, cleaned, sensors)
    n_xy = len(xy_plane)
    origin_pos = sol.cf_poses[0].translation
    x_pos = [sol.cf_poses[1].translation]
    xy_pos = [p.translation for p in sol.cf_poses[2:2 + n_xy]]
    bs_aligned, transform = LighthouseSystemAligner.align(origin_pos, x_pos, xy_pos, sol.bs_poses)
    cf_aligned = [transform.rotate_translate_pose(p) for p in sol.cf_poses]
    bs_scaled, _, scale = LighthouseSystemScaler.scale_fixed_point(bs_aligned, cf_aligned,
                                                                  [REFERENCE_DIST, 0, 0], cf_aligned[1])
    info = [f"converged: {sol.success}", f"samples used: {len(cleaned)}/{len(samples)}",
            f"scale factor: {scale:.3f}"]
    for bs_id, value in sorted(sol.error_info.get("bs", {}).items()):
        info.append(f"base station {bs_id + 1} error: {value}")
    if not sol.success:
        info.append(NOT_CONVERGED_NOTE)
    return bs_scaled, bool(bs_scaled), info


def poses_to_geos(bs_poses):
    from cflib.crazyflie.mem.lighthouse_memory import LighthouseBsGeometry
    geos = {}
    for bs_id, pose in bs_poses.items():
        geo = LighthouseBsGeometry()
        geo.origin = [float(v) for v in pose.translation]
        geo.rotation_matrix = [[float(v) for v in row] for row in pose.rot_matrix]
        geo.valid = True
        geos[int(bs_id)] = geo
    return geos


def check_geometry(geos):
    """Plain sanity checks on a solved geometry; returns warning strings."""
    warnings = []
    if len(geos) < 2:
        warnings.append(f"only {len(geos)} base station(s) in the solution")
    for bs_id, geo in sorted(geos.items()):
        x, y, z = geo.origin
        if not 0.5 < z < 5.0:
            warnings.append(f"base station {bs_id + 1} height {z:.2f} m looks wrong")
        if math.hypot(x, y) > 8.0:
            warnings.append(f"base station {bs_id + 1} is {math.hypot(x, y):.1f} m from the origin")
        r = geo.rotation_matrix
        det = (r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
               - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
               + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]))
        if abs(det - 1.0) > 0.01:
            warnings.append(f"base station {bs_id + 1} rotation is not a rotation (det {det:.3f})")
    return warnings


# ---------------------------------------------------------------------------
# Talking to the drone
# ---------------------------------------------------------------------------

def resolve(addr):
    sys.path.insert(0, HERE)
    import cflib.crtp
    from flash_lighthouse import resolve_uri
    cflib.crtp.init_drivers()
    return resolve_uri(addr)[0]


def record_average(cf, timeout=5.0):
    """Hold still: average ~50 sweeps per base station. Returns {bs_id: LighthouseBsVectors}."""
    from cflib.localization.lighthouse_sweep_angle_reader import LighthouseSweepAngleAverageReader
    done = threading.Event()
    box = {}

    def ready(averages):
        box["a"] = averages
        done.set()

    reader = LighthouseSweepAngleAverageReader(cf, ready)
    reader.start_angle_collection()
    if not done.wait(timeout):
        reader.stop_angle_collection()
        return {}
    return {bs_id: data[1] for bs_id, data in box["a"].items()}


def read_from_drone(cf, what):
    from cflib.crazyflie.mem import LighthouseMemHelper
    done = threading.Event()
    box = {}

    def cb(data):
        box["d"] = data
        done.set()

    helper = LighthouseMemHelper(cf)
    (helper.read_all_geos if what == "geos" else helper.read_all_calibs)(cb)
    if not done.wait(8.0):
        raise RuntimeError(f"timed out reading {what} from the drone")
    return {k: v for k, v in box["d"].items() if v.valid}


def write_config(path, geos, calibs):
    from cflib.localization import LighthouseConfigFileManager
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    LighthouseConfigFileManager.write(path, geos=geos, calibs=calibs,
                                      system_type=LighthouseConfigFileManager.SYSTEM_TYPE_V2)


def default_out(prefix):
    return os.path.join(DEFAULT_OUT_DIR, f"{prefix}_{time.strftime('%Y%m%d_%H%M%S')}.yaml")


# ---------------------------------------------------------------------------
# Samples on disk (so a session can be solved again offline)
# ---------------------------------------------------------------------------

def angles_to_json(angles):
    return {str(bs): [[v.lh_v1_horiz_angle, v.lh_v1_vert_angle] for v in vectors]
            for bs, vectors in angles.items()}


def angles_from_json(data):
    from cflib.localization.lighthouse_bs_vector import LighthouseBsVector, LighthouseBsVectors
    return {int(bs): LighthouseBsVectors([LighthouseBsVector(h, v) for h, v in sensors])
            for bs, sensors in data.items()}


def save_samples(path, rec):
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"version": 1, "origin": angles_to_json(rec["origin"]),
                   "x_axis": angles_to_json(rec["x_axis"]),
                   "xy_plane": [angles_to_json(a) for a in rec["xy_plane"]],
                   "space": [angles_to_json(a) for a in rec["space"]]}, f, indent=1)


def load_samples(path):
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    return {"origin": angles_from_json(d["origin"]), "x_axis": angles_from_json(d["x_axis"]),
            "xy_plane": [angles_from_json(a) for a in d["xy_plane"]],
            "space": [angles_from_json(a) for a in d["space"]]}


# ---------------------------------------------------------------------------
# estimate
# ---------------------------------------------------------------------------

def _ask(prompt):
    try:
        return input(prompt)
    except EOFError:
        return "q"


def _record_one(cf, label):
    while True:
        ans = _ask(f"  {label}: place the drone, hold it still, press Enter (q = abort) ").strip().lower()
        if ans == "q":
            raise KeyboardInterrupt
        angles = record_average(cf)
        seen = sorted(b + 1 for b in angles)
        if len(angles) >= 2:
            print(f"    recorded, base stations seen: {seen}")
            return angles
        print(f"    only base stations {seen or 'none'} seen, need at least 2. Try again.")


def _record_many(cf, label, minimum):
    out = []
    while True:
        hint = f"Enter = record #{len(out) + 1}" + (", d = done" if len(out) >= minimum else f" (need {minimum})")
        ans = _ask(f"  {label}: {hint}, q = abort: ").strip().lower()
        if ans == "q":
            raise KeyboardInterrupt
        if ans == "d" and len(out) >= minimum:
            return out
        if ans == "d":
            print(f"    need at least {minimum}")
            continue
        angles = record_average(cf)
        seen = sorted(b + 1 for b in angles)
        if len(angles) >= 2:
            out.append(angles)
            print(f"    #{len(out)} recorded, base stations seen: {seen}")
        else:
            print(f"    only base stations {seen or 'none'} seen, need at least 2. Move a bit and retry.")


def record_session(cf):
    print("\nThe drone is a measuring stick: put it on the floor (or a fixed stand), facing +X, motors OFF.")
    rec = {}
    print("\n1/4 ORIGIN: the point that becomes (0, 0, 0).")
    rec["origin"] = _record_one(cf, "origin")
    print(f"\n2/4 +X AXIS: exactly {REFERENCE_DIST:.1f} m from the origin along +X (this also sets the scale).")
    rec["x_axis"] = _record_one(cf, "+X")
    print("\n3/4 FLOOR: one or more points on the floor (z = 0), away from the X axis, e.g. 1 m along +Y.")
    rec["xy_plane"] = _record_many(cf, "floor", 1)
    print(f"\n4/4 SPACE: hold the drone at {MIN_SPACE_SAMPLES}+ points spread over the flight volume,"
          " different heights, corners and centre. More points = better fit.")
    rec["space"] = _record_many(cf, "space", MIN_SPACE_SAMPLES)
    return rec


def solve_session(rec):
    origin = _make_sample(rec["origin"])
    x_axis = _make_sample(rec["x_axis"])
    xy_plane = [_make_sample(a) for a in rec["xy_plane"]]
    space = [_make_sample(a) for a in rec["space"]]
    print("\n[SOLVE] Estimating base-station geometry (cflib solver)...")
    bs_poses, ok, info = solve_geometry(origin, x_axis, xy_plane, space)
    for line in info:
        print(f"  {line}")
    return poses_to_geos(bs_poses) if bs_poses else {}, ok


def print_geos(geos):
    for bs_id, g in sorted(geos.items()):
        print(f"  base station {bs_id + 1}: origin = ({g.origin[0]:+.3f}, {g.origin[1]:+.3f}, {g.origin[2]:+.3f}) m")


def cmd_estimate(args):
    out = args.out or default_out("lh_config")
    samples_out = os.path.splitext(out)[0] + "_samples.json"
    calibs = {}

    if args.from_samples:
        rec = load_samples(args.from_samples)
        if args.calibs_from:
            from cflib.localization import LighthouseConfigFileManager
            _, calibs, _ = LighthouseConfigFileManager.read(args.calibs_from)
        geos, ok = solve_session(rec)
    else:
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
        uri = resolve(args.addr)
        print(f"[CONNECT] {uri}")
        with SyncCrazyflie(uri, cf=Crazyflie(rw_cache=os.path.join(HERE, "cache"))) as scf:
            calibs = read_from_drone(scf.cf, "calibs")
            print(f"[CALIB] calibration received from base stations {sorted(b + 1 for b in calibs)}")
            try:
                rec = record_session(scf.cf)
            except KeyboardInterrupt:
                print("\n[ABORT] Nothing written.")
                return 1
        save_samples(samples_out, rec)
        print(f"[SAMPLES] raw angles saved to {samples_out} (solve again with --from-samples)")
        geos, ok = solve_session(rec)

    if not geos:
        print("[ERROR] No solution. Record the session again (more space points, all base stations in view).")
        return 2
    print("\n[RESULT]")
    print_geos(geos)
    for w in check_geometry(geos):
        print(f"  [WARNING] {w}")
    missing = sorted(b + 1 for b in geos if b not in calibs)
    if missing:
        print(f"  [WARNING] no calibration for base station(s) {missing}: the drone reads it from the air later")
    if not ok and not args.force:
        print("[ERROR] The solver rejected the samples; nothing written (use --force to write anyway).")
        return 3

    write_config(out, geos, {k: v for k, v in calibs.items() if k in geos})
    print(f"\n[SAVED] {out}")

    targets = [a.strip() for a in (args.flash or "").split(",") if a.strip()]
    if not targets and not args.from_samples and not args.no_prompt:
        ans = _ask("Flash this config now? Drone addresses separated by commas (Enter = skip): ").strip()
        targets = [a.strip() for a in ans.split(",") if a.strip()]
    return flash_many(targets, out)


def flash_many(targets, path):
    if not targets:
        print(f"[NEXT] To flash later: python flash_lighthouse.py --addr <drone> --config {path}")
        return 0
    sys.path.insert(0, HERE)
    from flash_lighthouse import flash_drone
    failed = []
    for addr in targets:
        print(f"\n===== FLASH {addr} =====")
        try:
            if flash_drone(addr, path) != 0:
                failed.append(addr)
        except Exception as exc:  # keep going with the other drones
            print(f"[ERROR] {addr}: {exc}")
            failed.append(addr)
    if failed:
        print(f"\n[SUMMARY] flashed {len(targets) - len(failed)}/{len(targets)}; failed: {', '.join(failed)}")
        return 4
    print(f"\n[SUMMARY] flashed {len(targets)}/{len(targets)}")
    return 0


# ---------------------------------------------------------------------------
# save / compare
# ---------------------------------------------------------------------------

def cmd_save(args):
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    out = args.out or default_out("lh_from_" + args.addr.replace("/", "_").replace(":", "_"))
    uri = resolve(args.addr)
    print(f"[CONNECT] {uri}")
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache=os.path.join(HERE, "cache"))) as scf:
        geos = read_from_drone(scf.cf, "geos")
        calibs = read_from_drone(scf.cf, "calibs")
    if not geos:
        print("[ERROR] The drone has no valid geometry stored.")
        return 2
    print_geos(geos)
    write_config(out, geos, calibs)
    print(f"[SAVED] {out}")
    return 0


def _read_yaml_geos(path):
    import yaml
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    return {int(k): (v["origin"], v["rotation"]) for k, v in (data.get("geos") or {}).items()}


def _rotation_angle_deg(ra, rb):
    # Angle between two rotations: ||ra - rb||_F = 2*sqrt(2)*sin(angle/2). Unlike acos of the trace,
    # this stays exact for identical (float32, not perfectly orthonormal) matrices and small angles.
    frob = math.sqrt(sum((ra[i][j] - rb[i][j]) ** 2 for i in range(3) for j in range(3)))
    return math.degrees(2.0 * math.asin(min(1.0, frob / (2.0 * math.sqrt(2.0)))))


def compare(path_a, path_b):
    a, b = _read_yaml_geos(path_a), _read_yaml_geos(path_b)
    rows = []
    for bs_id in sorted(set(a) | set(b)):
        if bs_id not in a or bs_id not in b:
            rows.append((bs_id, None, None))
            continue
        shift = math.dist(a[bs_id][0], b[bs_id][0])
        rows.append((bs_id, shift, _rotation_angle_deg(a[bs_id][1], b[bs_id][1])))
    return rows


def cmd_compare(args):
    rows = compare(args.a, args.b)
    print(f"A = {args.a}\nB = {args.b}")
    worst = 0.0
    for bs_id, shift, rot in rows:
        if shift is None:
            print(f"  base station {bs_id + 1}: only in one file")
            continue
        worst = max(worst, shift)
        print(f"  base station {bs_id + 1}: moved {shift * 100:5.1f} cm, turned {rot:4.2f} deg")
    print(f"largest shift: {worst * 100:.1f} cm")
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(description="Make Lighthouse config files without cfclient.")
    sub = p.add_subparsers(dest="cmd", required=True)

    e = sub.add_parser("estimate", help="guided geometry estimation -> config .yaml (+ optional flash)")
    e.add_argument("--addr", help="measuring drone: hex address or URI (e.g. 9, b2, 70/9, radio://0/80/2M/E7E7E7E709)")
    e.add_argument("--out", help=f"output .yaml (default: {os.path.relpath(DEFAULT_OUT_DIR, HERE)}/lh_config_<time>.yaml)")
    e.add_argument("--flash", help="after saving, flash these drones (comma separated addresses)")
    e.add_argument("--no-prompt", action="store_true", help="do not ask which drones to flash")
    e.add_argument("--force", action="store_true", help="write the file even if the solver rejects the samples")
    e.add_argument("--from-samples", help="solve a saved *_samples.json again instead of recording")
    e.add_argument("--calibs-from", help="with --from-samples: take calibration data from this .yaml")

    s = sub.add_parser("save", help="read geometry + calibration from a drone -> .yaml")
    s.add_argument("--addr", required=True, help="drone hex address or URI")
    s.add_argument("--out", help="output .yaml")

    c = sub.add_parser("compare", help="compare two config files")
    c.add_argument("a")
    c.add_argument("b")

    args = p.parse_args(argv)
    if args.cmd == "estimate" and not (args.addr or args.from_samples):
        p.error("estimate needs --addr (or --from-samples)")
    return {"estimate": cmd_estimate, "save": cmd_save, "compare": cmd_compare}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
