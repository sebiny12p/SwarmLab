#!/usr/bin/env python3
"""
Offline check of lighthouse_geometry.py with the real cflib (no radio, no drone).

Synthetic sweep angles are computed from a known geometry (lighthouse_example.yaml by default)
for a drone placed at the origin, 1 m along +X, on the floor and around the flight space.
The tool must solve them back to the same base-station poses and write a valid config file.

  python hardware/tests/test_lighthouse_geometry.py [reference.yaml]
"""
import json
import math
import os
import random
import subprocess
import sys
import tempfile

HW = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HW)

try:
    import numpy as np
    import yaml
    from cflib.localization.lighthouse_bs_vector import LighthouseBsVector
    from cflib.localization.lighthouse_types import LhDeck4SensorPositions
except ImportError as exc:
    print(f"SKIP: needs numpy, pyyaml and the real cflib ({exc})")
    sys.exit(0)

import lighthouse_geometry as lg

TOL_POS_M = 0.01
TOL_ROT_DEG = 0.5


def load_geos(path):
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    return {int(k): (np.array(v["origin"]), np.array(v["rotation"])) for k, v in data["geos"].items()}


def angles_at(geos, position, yaw, noise_rad, rng):
    """Sweep angles seen by the 4 deck sensors of a drone at `position` with heading `yaw` (rad)."""
    c, s = math.cos(yaw), math.sin(yaw)
    r_cf = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    out = {}
    for bs_id, (origin, rot) in geos.items():
        vectors = []
        for sensor in LhDeck4SensorPositions.positions:
            p_world = np.array(position) + r_cf @ sensor
            p_bs = rot.T @ (p_world - origin)
            v = LighthouseBsVector.from_cart(p_bs)
            vectors.append([v.lh_v1_horiz_angle + rng.gauss(0, noise_rad),
                            v.lh_v1_vert_angle + rng.gauss(0, noise_rad)])
        out[str(bs_id)] = vectors
    return out


def make_session(geos, noise_rad, seed=1):
    rng = random.Random(seed)
    space = []
    for x in (-1.2, 0.0, 1.2):
        for y in (-0.9, 0.9):
            for z in (0.4, 1.2):
                space.append(angles_at(geos, (x + rng.uniform(-0.1, 0.1), y + rng.uniform(-0.1, 0.1), z),
                                       rng.uniform(-0.6, 0.6), noise_rad, rng))
    return {"version": 1,
            "origin": angles_at(geos, (0.0, 0.0, 0.0), 0.0, noise_rad, rng),
            "x_axis": angles_at(geos, (lg.REFERENCE_DIST, 0.0, 0.0), 0.0, noise_rad, rng),
            "xy_plane": [angles_at(geos, (0.0, 1.0, 0.0), 0.0, noise_rad, rng),
                         angles_at(geos, (-1.0, -0.8, 0.0), 0.3, noise_rad, rng)],
            "space": space}


def run_case(ref, tmp, name, noise_rad):
    samples = os.path.join(tmp, f"{name}_samples.json")
    out = os.path.join(tmp, f"{name}.yaml")
    with open(samples, "w", encoding="utf-8") as f:
        json.dump(make_session(load_geos(ref), noise_rad), f)
    rc = lg.main(["estimate", "--from-samples", samples, "--calibs-from", ref, "--out", out, "--no-prompt"])
    assert rc == 0, f"{name}: estimate returned {rc}"
    worst_pos = worst_rot = 0.0
    for bs_id, shift, rot in lg.compare(ref, out):
        assert shift is not None, f"{name}: base station {bs_id + 1} missing in the result"
        worst_pos, worst_rot = max(worst_pos, shift), max(worst_rot, rot)
    with open(ref, encoding="utf-8") as f:
        ref_calibs = yaml.safe_load(f)["calibs"]
    with open(out, encoding="utf-8") as f:
        got = yaml.safe_load(f)
    assert got["calibs"] == ref_calibs, f"{name}: calibration data not copied unchanged"
    assert got["systemType"] == 2 and got["type"] == "lighthouse_system_configuration"
    print(f"  {name}: worst base-station error {worst_pos * 100:.2f} cm, {worst_rot:.3f} deg")
    assert worst_pos < TOL_POS_M and worst_rot < TOL_ROT_DEG, f"{name}: solution too far from the reference"


def main():
    ref = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HW, "lighthouse_example.yaml")
    with tempfile.TemporaryDirectory() as tmp:
        print(f"reference: {ref}")
        run_case(ref, tmp, "exact", 0.0)
        run_case(ref, tmp, "noisy", 2e-5)  # ~0.04 mm at 2 m: averaged-sample noise level

        # compare: identical file -> zero
        assert all(s == 0.0 and r == 0.0 for _, s, r in lg.compare(ref, ref))

        # A wrong scale sample must not be hidden: +X recorded at 0.9 m instead of 1.0 m -> solution 10% too large
        geos = load_geos(ref)
        sess = make_session(geos, 0.0)
        sess["x_axis"] = angles_at(geos, (0.9, 0.0, 0.0), 0.0, 0.0, random.Random(2))
        bad = os.path.join(tmp, "bad_scale_samples.json")
        with open(bad, "w", encoding="utf-8") as f:
            json.dump(sess, f)
        out = os.path.join(tmp, "bad_scale.yaml")
        lg.main(["estimate", "--from-samples", bad, "--out", out, "--no-prompt", "--force"])
        shifts = [s for _, s, _ in lg.compare(ref, out)]
        print(f"  wrong +X distance: base stations moved {min(shifts) * 100:.0f}-{max(shifts) * 100:.0f} cm (expected, ~10%)")
        assert max(shifts) > 0.1

    # the script also runs as a CLI
    rc = subprocess.call([sys.executable, os.path.join(HW, "lighthouse_geometry.py"), "compare", ref, ref],
                         stdout=subprocess.DEVNULL)
    assert rc == 0
    print("OK")


if __name__ == "__main__":
    main()
