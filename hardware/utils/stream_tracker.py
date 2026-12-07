"""Short-leash setpoint reference for streaming mode (swarm_hil_bridge.py --stream).

Why: with go_to, the bridge sends the digital twin's *position* as a far target. When the twin is ahead of the
real drone (about 6 s at every takeoff, ~1.6 s in steady flight on 20/11), the drone flies a straight line to
that target at up to ~1 m/s, whatever lies in between. On 20/11 this line went through the tripod HEAVY_QUAD.

What this does instead (all in the Lighthouse ENU frame, metres and seconds):
- SwarmLab computes a commanded velocity on the drone's *real* pose (mirror mode) and sends it.
- The tracker integrates that velocity into a reference point, ref += v * dt, and the bridge streams ref as a
  position setpoint at ~30 Hz. The onboard position controller keeps the drone on ref (fast local loop).
- Leash: ref is never more than `leash` metres from the measured drone, so a stale or wrong command can only
  pull the drone a short distance, never across the cage.
- No fresh, valid Lighthouse pose: ref is frozen (hold). After `lost_land_after_s` the status asks the bridge to
  land that drone.
- No valid command (twin not mirrored, simulator paused or silent): commanded velocity is treated as zero (hold).
- Keep-out (optional): a vertical cylinder around the tripod HEAVY_QUAD that the reference may never enter. If the
  simulator's (soft) avoidance asks to go inside, the reference is projected back onto the cylinder wall, so the
  drone slides around it. This is a hard geometric barrier on the reference, a simple position-level cousin of a
  CBF; it does not depend on the simulator's avoidance tuning.

This module has no cflib dependency so it can be unit-tested on any machine.
"""
import math

TRACK = "TRACK"
HOLD_NO_CMD = "HOLD_NO_CMD"
HOLD_NO_POSE = "HOLD_NO_POSE"
LAND_NO_POSE = "LAND_NO_POSE"


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


class StreamTracker:
    def __init__(self, vmax_xy=0.40, vmax_z=0.30, leash=0.30, cmd_filter=0.35,
                 box_x=1.75, box_y=1.30, z_min=0.45, z_max=1.35,
                 pose_timeout_s=0.35, lost_land_after_s=1.5):
        self.vmax_xy = vmax_xy
        self.vmax_z = vmax_z
        self.leash = leash
        self.cmd_filter = cmd_filter   # 0..1, weight of the new command in the low-pass filter
        self.box_x = box_x
        self.box_y = box_y
        self.z_min = z_min
        self.z_max = z_max
        self.pose_timeout_s = pose_timeout_s
        self.lost_land_after_s = lost_land_after_s
        self.ref = None
        self.v_filt = (0.0, 0.0, 0.0)
        self.lost_since = None
        self.keep_out = None  # (cx, cy, radius) in metres, or None

    def set_keep_out(self, center_xy, radius):
        """Vertical cylinder the reference may never enter; radius <= 0 or center None disables it."""
        self.keep_out = None if (center_xy is None or radius <= 0.0) else (center_xy[0], center_xy[1], radius)

    def _apply_keep_out(self, real_pos):
        if self.keep_out is None:
            return
        cx, cy, R = self.keep_out
        dx, dy = self.ref[0] - cx, self.ref[1] - cy
        n = math.hypot(dx, dy)
        if n >= R:
            return
        if n < 1e-6:  # reference exactly on the axis: push out on the drone's side
            dx, dy = real_pos[0] - cx, real_pos[1] - cy
            n = math.hypot(dx, dy)
            if n < 1e-6:
                dx, dy, n = 1.0, 0.0, 1.0
        self.ref[0] = cx + dx / n * R
        self.ref[1] = cy + dy / n * R

    @property
    def started(self):
        return self.ref is not None

    def start(self, real_pos):
        """Begin streaming from where the drone really is (never from where the twin is)."""
        self.ref = list(self._box(real_pos))
        self.v_filt = (0.0, 0.0, 0.0)
        self.lost_since = None

    def _box(self, p):
        return (_clamp(p[0], -self.box_x, self.box_x),
                _clamp(p[1], -self.box_y, self.box_y),
                _clamp(p[2], self.z_min, self.z_max))

    def _limit_cmd(self, v):
        vx, vy, vz = v
        n = math.hypot(vx, vy)
        if n > self.vmax_xy and n > 1e-9:
            vx, vy = vx * self.vmax_xy / n, vy * self.vmax_xy / n
        return vx, vy, _clamp(vz, -self.vmax_z, self.vmax_z)

    def _apply_leash(self, real_pos):
        d = [self.ref[i] - real_pos[i] for i in range(3)]
        n = math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2)
        if n > self.leash:
            k = self.leash / n
            self.ref = [real_pos[i] + d[i] * k for i in range(3)]

    def step(self, now, dt, real_pos, pose_valid, pose_age_s, v_cmd, cmd_valid):
        """Advance the reference by one bridge tick. Returns (setpoint_xyz, status)."""
        if self.ref is None:
            self.start(real_pos)
        dt = _clamp(dt, 0.0, 0.2)  # a long hiccup must not turn into one big jump
        pose_ok = bool(pose_valid) and pose_age_s <= self.pose_timeout_s

        if not pose_ok:
            if self.lost_since is None:
                self.lost_since = now
            self.v_filt = (0.0, 0.0, 0.0)
            status = LAND_NO_POSE if (now - self.lost_since) >= self.lost_land_after_s else HOLD_NO_POSE
            return tuple(self.ref), status
        self.lost_since = None

        target_v = self._limit_cmd(v_cmd) if cmd_valid else (0.0, 0.0, 0.0)
        a = self.cmd_filter
        self.v_filt = tuple(self.v_filt[i] * (1.0 - a) + target_v[i] * a for i in range(3))
        self.ref = [self.ref[i] + self.v_filt[i] * dt for i in range(3)]
        self._apply_leash(real_pos)
        self._apply_keep_out(real_pos)
        self.ref = list(self._box(self.ref))
        return tuple(self.ref), (TRACK if cmd_valid else HOLD_NO_CMD)

    def hold(self):
        """Setpoint to keep streaming while the bridge is busy elsewhere (no update)."""
        return tuple(self.ref) if self.ref is not None else None

    def land_step(self, dt, real_pos, pose_valid, pad_xy=None, xy_speed=0.25, descent_speed=0.15,
                  floor_z=0.0, pad_tol=0.06):
        """Streaming landing: optional move to pad at the current height, then a slow vertical descent.
        Returns (setpoint_xyz, phase) with phase in {"TO_PAD", "DESCEND"}. Leash keeps it gentle."""
        if self.ref is None:
            self.start(real_pos)
        dt = _clamp(dt, 0.0, 0.2)
        phase = "DESCEND"
        if pad_xy is not None:
            dx, dy = pad_xy[0] - self.ref[0], pad_xy[1] - self.ref[1]
            n = math.hypot(dx, dy)
            if n > pad_tol:
                step = min(n, xy_speed * dt)
                self.ref[0] += dx / n * step
                self.ref[1] += dy / n * step
                phase = "TO_PAD"
        if phase == "DESCEND":
            self.ref[2] = max(floor_z, self.ref[2] - descent_speed * dt)
        if pose_valid:
            self._apply_leash(real_pos)
        self._apply_keep_out(real_pos)
        self.ref[0] = _clamp(self.ref[0], -self.box_x, self.box_x)
        self.ref[1] = _clamp(self.ref[1], -self.box_y, self.box_y)
        return tuple(self.ref), phase
