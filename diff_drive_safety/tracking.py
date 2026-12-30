"""Finds things that are walking, from successive lidar scans.

Points are grouped into person-sized blobs in the odometry frame and matched between
scans. Large shapes such as walls are ignored. A blob counts as walking only if its
front and back edges both move steadily the same way. A leg coming into view shifts the
centre and one edge but not the other, so a person standing still is not mistaken for one
walking.
"""
import math

import numpy as np

REACH = 2.5             # only look this far [m]
SPLIT = 0.15            # gap between neighbouring points that starts a new shape [m]
MAX_SIZE = 0.7          # wider shapes are not people [m]
STRIDE = 0.35           # shapes this close are the legs of one person [m]
MAX_SPEED = 2.5         # [m/s]
MIN_SPEED = 0.25
WINDOW = 0.35           # velocity is measured over this time [s]
MIN_SPAN = 0.18
STEADY = 0.7            # net distance / distance along the path


class Tracker:
    def __init__(self):
        self.tracks = []        # each is a list of (time, x, y, points)

    def update(self, points, pose, t):
        """Return one velocity per point, in the robot frame. Zero means not walking."""
        vel = np.zeros_like(points)
        blobs = self._blobs(points)
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        old, self.tracks = self.tracks, []
        world = np.column_stack((x + c * points[:, 0] - s * points[:, 1],
                                 y + s * points[:, 0] + c * points[:, 1]))
        centres = [(x + c * p[0] - s * p[1], y + s * p[0] + c * p[1])
                   for p, _ in blobs]
        pairs = sorted(
            (math.dist(ctr, tr[-1][1:3]), i, j)
            for i, ctr in enumerate(centres) for j, tr in enumerate(old)
            if math.dist(ctr, tr[-1][1:3]) <= MAX_SPEED * (t - tr[-1][0]) + 0.05)
        match, used = {}, set()
        for _, i, j in pairs:
            if i not in match and j not in used:
                match[i] = j
                used.add(j)
        for i, (_, index) in enumerate(blobs):
            track = [h for h in old[match[i]] if t - h[0] <= WINDOW] if i in match else []
            track.append((t, *centres[i], world[index]))
            self.tracks.append(track)
            u = self._velocity(track)
            if u:
                vel[index] = (c * u[0] + s * u[1], -s * u[0] + c * u[1])
        return vel

    @staticmethod
    def _velocity(track):
        span = track[-1][0] - track[0][0]
        if len(track) < 3 or span < MIN_SPAN:
            return None
        dx, dy = track[-1][1] - track[0][1], track[-1][2] - track[0][2]
        net = math.hypot(dx, dy)
        path = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(track, track[1:]))
        if not MIN_SPEED <= net / span <= MAX_SPEED or net < STEADY * path:
            return None
        ux, uy = dx / net, dy / net
        first, last = (np.dot(h[3], (ux, uy)) for h in (track[0], track[-1]))
        speed = min(last.max() - first.max(), last.min() - first.min()) / span
        return (speed * ux, speed * uy) if speed >= MIN_SPEED else None

    @staticmethod
    def _blobs(points):
        """[(centre, point indices)] for person-sized shapes."""
        if not len(points):
            return []
        near = np.hypot(points[:, 0], points[:, 1]) <= REACH
        gap = np.hypot(*np.diff(points, axis=0).T) > SPLIT
        shapes = []
        for index in np.split(np.arange(len(points)), np.nonzero(gap)[0] + 1):
            p = points[index]
            if len(index) >= 2 and near[index].all() and np.ptp(p, axis=0).max() <= MAX_SIZE:
                shapes.append([p.mean(axis=0), index, 1])
        merged = []
        for centre, index, _ in shapes:
            for m in merged:
                if np.hypot(*(m[0] - centre)) <= STRIDE:
                    m[0] = (m[0] * m[2] + centre) / (m[2] + 1)
                    m[1] = np.concatenate((m[1], index))
                    m[2] += 1
                    break
            else:
                merged.append([centre, index, 1])
        return [(m[0], m[1]) for m in merged]
