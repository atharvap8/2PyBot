"""VL53L5CX 8x8 depth -> 3D points -> obstacle and drop-off (cliff) layers.

The lidar sees one horizontal plane at 0.265 m. The ToF adds what that plane
misses: low objects and edges below it, and floor that suddenly falls away.
This layer is kept apart from the lidar map so scan matching is unaffected.

Sensor frame (as in console/tof.py): zone row 0 = top, column 0..7 = left to
right, 45 deg square field of view. Robot frame: x forward, y left, z up.
The sensor's own down-tilt relative to the balanced robot is estimated from
floor returns in the bottom rows while the robot balances steadily.
"""
from __future__ import annotations

import math
import threading

import numpy as np

FOV_DEG = 45.0
_cols = (np.arange(64) % 8 - 3.5) * FOV_DEG / 8
_rows = (3.5 - np.arange(64) // 8) * FOV_DEG / 8
TAN_H = np.tan(np.radians(_cols))          # positive = right of the optical axis
TAN_V = np.tan(np.radians(_rows))          # positive = above the optical axis
BOTTOM = np.arange(64) // 8 >= 5           # rows that normally see the floor


class ToFLayer:
    def __init__(self, height=0.21, x_offset=0.0, y_offset=0.0, floor_band=0.04, cliff_drop=0.06,
                 max_obstacle_z=0.50, size_m=40.0, res=0.05, decay_s=3.0):
        self.h, self.x_off, self.y_off = height, x_offset, y_offset   # y: left of centreline
        self.floor_band, self.cliff_drop, self.max_z = floor_band, cliff_drop, max_obstacle_z
        self.res, self.n, self.origin = res, int(round(size_m / res)), -size_m / 2
        self.obstacle = np.zeros((self.n, self.n), np.float32)   # decaying hit evidence
        self.decay_s = decay_s
        self.tilt_deg = 0.0                # mount down-tilt vs. the balanced robot
        self.tilt_samples = 0
        self.last_seq = None
        self.last_t = None
        self.points = np.zeros((0, 3))     # latest frame, map frame, for display
        self.cliffs = np.zeros((0, 2))
        self.cliffs_robot = np.zeros((0, 2))   # latest frame, ROBOT frame (x fwd, y left): manual cliff-stop
        self.counts = {"frames": 0, "obstacles": 0, "cliffs": 0, "floor": 0}
        # Persistent 3D voxels (5 cm) from every valid return, for the 3D view.
        # key (ix, iy, iz) -> hit count; bounded so memory stays small.
        self.vres = 0.05
        self.voxels = {}
        self.max_voxels = 60000
        self.voxel_version = 0
        self.vlock = threading.Lock()

    # ------------------------------------------------------------------ geometry
    def _robot_points(self, d, tau_deg):
        """d: (64,) metres along the optical axis. tau: total down-tilt (deg)."""
        f, left, up = d, -d * TAN_H, d * TAN_V
        c, s = math.cos(math.radians(tau_deg)), math.sin(math.radians(tau_deg))
        fx = f * c + up * s
        uz = up * c - f * s
        return np.c_[self.x_off + fx, self.y_off + left, self.h + uz]

    def _estimate_tilt(self, d, valid, pitch_dev):
        sel = valid & BOTTOM
        if sel.sum() < 6:
            return
        taus = np.arange(-10.0, 30.5, 0.5)
        dd, tv = d[sel], TAN_V[sel]
        rad = np.radians(taus)[:, None]
        z = self.h + dd * tv * np.cos(rad) - dd * np.sin(rad)
        err = np.median(np.abs(z), axis=1)
        k = int(np.argmin(err))
        if err[k] > 0.02:
            return                          # bottom rows are not seeing open floor
        mount = taus[k] - pitch_dev
        a = 0.2 if self.tilt_samples < 20 else 0.03
        self.tilt_deg += a * (mount - self.tilt_deg)
        self.tilt_samples += 1

    def _find_cliffs(self, frame, d, tau_deg):
        """Drop-off zones and where the edge can be.

        A zone is a drop-off when its return lies below the floor plane even
        with the range shortened by 2 sigma. Long grazing returns from a lower
        floor are noisy, so the sigma limit used for obstacles is not applied.
        A zone must have a drop-off neighbour or repeat in the next frame.

        Returns (mask(64), cross_x, cross_y, edge_x) in the robot frame.
        cross: where the zone's ray meets the floor plane; the edge is at or
        before it. edge_x: the nearest the edge can be, i.e. the floor crossing
        of the row below (floor was still seen there). For the bottom row the
        edge is already inside the blind zone under the sensor: 0.
        """
        status = np.asarray(frame.get("status", [0] * 64))
        targets = np.asarray(frame.get("targets", [0] * 64))
        sigma = np.asarray(frame.get("sigma_mm", [0] * 64), float) / 1000.0
        seen = np.isin(status, (5, 9)) & (targets >= 1) & (d >= 0.05) & (d <= 4.0)
        z_near = self._robot_points(np.maximum(d - 2 * sigma, 0.0), tau_deg)[:, 2]
        raw = seen & (z_near < -self.cliff_drop)
        g = raw.reshape(8, 8)
        nb = np.zeros((8, 8), bool)
        nb[1:] |= g[:-1]; nb[:-1] |= g[1:]; nb[:, 1:] |= g[:, :-1]; nb[:, :-1] |= g[:, 1:]
        prev = getattr(self, "_cliff_prev", np.zeros(64, bool))
        mask = raw & (nb.ravel() | prev)
        self._cliff_prev = raw
        c, s = math.cos(math.radians(tau_deg)), math.sin(math.radians(tau_deg))
        down = s - TAN_V * c                              # ray descent per metre along the axis
        d0 = np.where(down > 1e-3, self.h / np.maximum(down, 1e-3), 1e3)
        cross_x = self.x_off + d0 * (c + TAN_V * s)
        cross_y = self.y_off - d0 * TAN_H
        edge_x = np.clip(np.minimum(np.r_[cross_x[8:], np.zeros(8)], cross_x), 0.0, None)
        return mask, cross_x, cross_y, edge_x

    # ------------------------------------------------------------------ update
    def update(self, frame, pose, pitch_dev, steady, t, accumulate=False):
        seq = frame.get("sequence")
        if seq is None or seq == self.last_seq or frame.get("state") != "ranging":
            return False
        self.last_seq = seq
        if self.last_t is not None:
            self.obstacle *= math.exp(-max(0.0, t - self.last_t) / self.decay_s)
        self.last_t = t
        d = np.asarray(frame["distance_mm"], float) / 1000.0
        valid = np.asarray(frame.get("valid", [False] * 64), bool)
        if steady:
            self._estimate_tilt(d, valid, pitch_dev)
        tau = pitch_dev + self.tilt_deg
        pts = self._robot_points(d, tau)[valid]
        floor = np.abs(pts[:, 2]) <= self.floor_band
        obstacle = (pts[:, 2] > self.floor_band) & (pts[:, 2] <= self.max_z)
        cliff, cross_x, cross_y, edge_x = self._find_cliffs(frame, d, tau)
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        world = np.c_[x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1], pts[:, 2]]
        if obstacle.any():
            r = np.floor((world[obstacle, 1] - self.origin) / self.res).astype(int)
            col = np.floor((world[obstacle, 0] - self.origin) / self.res).astype(int)
            ok = (r >= 0) & (r < self.n) & (col >= 0) & (col < self.n)
            np.add.at(self.obstacle, (r[ok], col[ok]), 1.0)
        if accumulate:
            keep = (world[:, 2] > -0.4) & (world[:, 2] < 1.2)
            keys = np.floor(world[keep] / self.vres).astype(int)
            with self.vlock:
             for k in map(tuple, keys):
                if k in self.voxels:
                    self.voxels[k] = min(255, self.voxels[k] + 1)
                elif len(self.voxels) < self.max_voxels:
                    self.voxels[k] = 1
            if len(keys):
                self.voxel_version += 1
        self.points = world[obstacle]
        # Map/display: where each drop-off ray leaves the floor plane (the edge
        # is at or before this), not where it lands on the lower floor.
        self.cliffs = np.c_[x + c * cross_x[cliff] - s * cross_y[cliff], y + s * cross_x[cliff] + c * cross_y[cliff]]
        # Cliff stop: nearest place the edge can be. Unarmed until the mount
        # tilt is learned, because an unknown down-tilt reads as a drop everywhere.
        armed = self.tilt_samples >= 10
        self.cliffs_robot = np.c_[edge_x[cliff], cross_y[cliff]] if armed else np.zeros((0, 2))
        self.counts["frames"] += 1
        self.counts["obstacles"] = int(obstacle.sum())
        self.counts["cliffs"] = int(cliff.sum())
        self.counts["floor"] = int(floor.sum())
        return True

    def clear_voxels(self):
        with self.vlock:
            self.voxels = {}
        self.voxel_version += 1

    def voxel_array(self, min_hits=2):
        """(N,4) int array: ix, iy, iz, hits — confirmed voxels only."""
        with self.vlock:
            items = [(*k, n) for k, n in self.voxels.items() if n >= min_hits]
        if not items:
            return np.zeros((0, 4), np.int32)
        return np.array(items, np.int32).reshape(-1, 4)

    def load_voxels(self, arr):
        with self.vlock:
            self.voxels = {(int(a), int(b), int(c)): int(n) for a, b, c, n in arr}
        self.voxel_version += 1

    def state(self):
        return {"height_m": self.h, "tilt_deg": round(self.tilt_deg, 2),
                "tilt_confident": self.tilt_samples >= 20, "cliff_armed": self.tilt_samples >= 10, **self.counts,
                "voxel_version": self.voxel_version, "voxels_total": len(self.voxels),
                "obstacles": self.points[:, :3].round(3).tolist()[:64],
                "cliffs": self.cliffs.round(3).tolist()[:64]}
