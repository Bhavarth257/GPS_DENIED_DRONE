"""Loop closure: when the drone comes back to a place, compare the two LiDAR scans, find the sideways drift, and correct the whole path.

Why: the floor manager fixes height only. Sideways drift reached 0.46 m on the first live flight (issues_faced.md #28).
How: 1. Keyframes: about once per metre, keep the LiDAR scan and the position (like taking a photo of the place).
     2. Candidates: an older keyframe on the SAME FLOOR (floors look alike, so the floor manager's number decides), close by, from at least 30 s ago.
     3. Check: slide the new scan onto the old scans until walls lie on walls (ICP). Accept only if most points fit.
        A corridor's walls say nothing about the position ALONG the corridor, so each match is trusted only in the directions its walls can show.
     4. Pose graph: keyframes are beads on a string. The string between neighbours is FAST-LIO2's movement, each accepted match is an extra string.
        Find the positions that stretch all strings the least. This moves the whole path, not only the last point.
     5. Wall heading (new): indoor walls run in two directions at right angles. Each keyframe measures which way its walls run;
        if they look turned against the walls seen at the start, the heading has drifted by that much. This works on the FIRST
        visit to a floor, where step 2 has nothing to compare with (val_00 search: 1.5 deg heading error after the stairs = 0.4 m at 15 m).
Only x, y and heading are changed here. Height stays with the floor manager.
Nothing here knows the building plan or the true position.   floor_manager_node.py runs it live.
Limit: if the drift is more than SEARCH_M when the drone comes back, the old place is not found.
"""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R

KEY_M, KEY_DEG = 1.0, 25.0          # a new keyframe after this much movement
MIN_GAP_S, MIN_GAP_M = 30.0, 8.0    # a "return" needs this much time and flying in between
SEARCH_M = 2.5                      # how far away (by the current estimate) an old keyframe may be
SUBMAP = 3                          # old scans joined on each side of the old keyframe
ABOVE_FLOOR = (0.2, 2.3)            # only match while flying over a floor, not on the stairs
MATCH_M = (1.2, 0.8, 0.5, 0.3, 0.2, 0.15, 0.15, 0.15)       # how far a point may look for its wall, round by round
FIT_M, MIN_FIT = 0.10, 0.70         # accept when 70 % of the points end up within 10 cm of a wall
MAX_SHIFT_M, MAX_TURN_DEG = 1.5, 8.0
MIN_SEEN = 0.04                     # a direction seen by less than this share of the points counts as not measured
ODOM_M, ODOM_DEG = 0.02, 0.10       # trust in FAST-LIO2's movement, per keyframe step
LOOP_M, LOOP_DEG = 0.03, 0.15       # trust in an accepted match
WALL_HEADING = True                 # step 5 on/off
WALL_DEG = 0.5                      # trust in one keyframe's wall heading
WALL_PTS, WALL_SHARP = 150, 0.5     # use a scan only with this many wall points, clearly in two right-angle directions (0 = any way, 1 = perfectly square)
WALL_MAX_DEG = 6.0                  # a bigger mismatch is not drift (a wall that is not square, clutter): ignored

wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
wrap90 = lambda a: (a + np.pi / 4) % (np.pi / 2) - np.pi / 4          # walls every 90 deg look the same
rot2 = lambda a: np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


def thin(p, cell):
    k = np.floor(p / cell).astype(np.int64) + 2048
    return p[np.unique(k[:, 0] | k[:, 1] << 12 | k[:, 2] << 24, return_index=True)[1]]


def wall_directions(p, tree):
    """The direction each point's surface faces, and whether its neighbourhood is flat enough to be a surface."""
    d, i = tree.query(p, k=10, workers=4); q = p[i] - p[i].mean(1, keepdims=True)
    w, v = np.linalg.eigh(np.einsum("nki,nkj->nij", q, q)); return v[:, :, 0], (w[:, 0] < 0.05 * w[:, 1]) & (d[:, -1] < 0.6)


def wall_angle(scan):
    """Which way the walls in a level scan run, from -45 to 45 deg (walls every 90 deg look the same), or None if the scan does not show it clearly."""
    n, flat = wall_directions(scan, cKDTree(scan)); keep = flat & (np.abs(n[:, 2]) < 0.2)          # upright surfaces only: walls, not floor and ceiling
    if keep.sum() < WALL_PTS: return None
    z = np.mean(np.exp(4j * np.arctan2(n[keep, 1], n[keep, 0])))                                   # x4: the four wall directions fall on one angle
    return float(np.angle(z) / 4) if abs(z) > WALL_SHARP else None


def match(scan, old):
    """Slide `scan` onto `old` (both in roughly the same frame). Returns (turn, shift, share of points that fit, 6x6 information) or None."""
    tree = cKDTree(old); n, flat = wall_directions(old, tree); c = scan.mean(0); p = scan - c; turn, shift = np.eye(3), np.zeros(3)
    for reach in MATCH_M:
        q = p @ turn.T + c + shift; d, i = tree.query(q, distance_upper_bound=reach, workers=4); ok = np.isfinite(d); ok[ok] &= flat[i[ok]]
        if ok.sum() < 200: return None
        m = n[i[ok]]; r = np.einsum("ij,ij->i", old[i[ok]] - q[ok], m); w = 1 / (1 + (r / (reach * 0.25)) ** 2)     # far-off points count less
        J = np.hstack([np.cross(q[ok] - c - shift, m), m]); H = (J * w[:, None]).T @ J
        # Directions the walls do not show stay where they are, instead of drifting off.
        step = np.linalg.solve(H + np.diag([1e-3 * len(r)] * 6), J.T @ (w * r)); turn = R.from_rotvec(step[:3]).as_matrix() @ turn; shift = shift + step[3:]
    q = p @ turn.T + c + shift; d, i = tree.query(q, distance_upper_bound=1.0, workers=4); ok = np.isfinite(d); ok[ok] &= flat[i[ok]]
    r = np.abs(np.einsum("ij,ij->i", old[i[ok]] - q[ok], n[i[ok]])); fit = float(np.mean(r < FIT_M)) * min(1.0, ok.mean() / 0.5)
    m = n[i[ok]][r < FIT_M]
    return turn, shift, c, fit, m


class LoopCloser:
    def __init__(self):
        self.t, self.raw, self.rot, self.scan, self.floor, self.up, self.z = [], [], [], [], [], [], []   # raw: x, y, heading from FAST-LIO2
        self.flown, self.pose, self.loops, self.tried, self.slope = [], [], [], 0, {}                                    # pose: corrected x, y, heading
        self.wall, self.wall_ref, self.walls_used = [], None, 0       # wall: each keyframe's wall angle without its heading (None: not clear); wall_ref: the walls at the start

    def wants(self, p, q):
        """Is it time for a new keyframe?"""
        if not self.t: return True
        turned = np.degrees((R.from_matrix(self.rot[-1]).inv() * R.from_quat(q)).magnitude())
        return np.hypot(*(np.asarray(p)[:2] - self.raw[-1][:2])) + 0.5 * abs(p[2] - self.up[-1][2]) > KEY_M or turned > KEY_DEG

    def correct(self, p, q):
        """The newest correction applied to a FAST-LIO2 position: returns corrected x, y and the heading change (radians)."""
        if not self.t: return p[0], p[1], 0.0
        a, b = self.raw[-1], self.pose[-1]; turn = wrap(b[2] - a[2]); xy = rot2(turn) @ (np.asarray(p)[:2] - a[:2]) + b[:2]; return xy[0], xy[1], turn

    def add(self, t, p, q, z, floor, level, slope, scan):
        """New keyframe. p, q: FAST-LIO2 position and rotation; z: height from the floor manager; floor: its floor number, with its level and slope
        (the tilt the floor manager found); scan: LiDAR points as seen from the drone's body. Returns True if a loop was closed."""
        r = R.from_quat(q).as_matrix(); yaw = np.arctan2(r[1, 0], r[0, 0])
        self.flown.append(self.flown[-1] + np.linalg.norm(np.asarray(p) - self.up[-1]) if self.t else 0.0)
        new = np.array([p[0], p[1], yaw]); x, y, turn = self.correct(p, q); self.pose.append(np.array([x, y, wrap(yaw + turn)]) if self.t else new.copy())
        self.t.append(t); self.raw.append(new); self.rot.append(R.from_quat(q).as_matrix()); self.up.append(np.asarray(p, float)); self.z.append(z)
        over = floor is not None and ABOVE_FLOOR[0] < z - level < ABOVE_FLOOR[1]; self.floor.append(floor if over else None)
        self.scan.append(thin(np.asarray(scan, float), 0.2)); self.slope[floor] = slope
        a = wall_angle(self.scan[-1] @ (rot2_3(-yaw) @ r).T) if WALL_HEADING else None; self.wall.append(a)   # scan turned level, heading taken out
        if a is not None and self.wall_ref is None: self.wall_ref = wrap90(a + self.pose[-1][2])
        if over and self.close(): return True
        if a is not None and abs(np.degrees(wrap90(a + self.pose[-1][2] - self.wall_ref))) > 0.2: self.solve()     # the heading has drifted: fix it now
        return False

    def placed(self, k, z0):
        """Scan k in the corrected map, heights counted from z0."""
        x, y, h = self.pose[k]; b, c = self.slope[self.floor[k]]; n = np.array([-b, -c, 1.0]); n /= np.linalg.norm(n)
        # Stand the tilted map upright by the shortest turn (tilts are 1-2 deg), then take the heading out: only the drone's lean is left.
        lean = rot2_3(-self.raw[k][2]) @ R.from_rotvec(np.cross(n, [0, 0, 1.0])).as_matrix() @ self.rot[k]; s = self.scan[k] @ lean.T
        return np.column_stack([s[:, :2] @ rot2(h).T + (x, y), s[:, 2] + self.z[k] - z0])

    def close(self):
        k = len(self.t) - 1; here = self.pose[k]
        near = [(np.hypot(*(self.pose[j][:2] - here[:2])), j) for j in range(k)
                if self.floor[j] == self.floor[k] and self.t[k] - self.t[j] > MIN_GAP_S and self.flown[k] - self.flown[j] > MIN_GAP_M]
        if not near or min(near)[0] > SEARCH_M: return False
        j = min(near)[1]; self.tried += 1; z0 = self.z[j]
        old = thin(np.vstack([self.placed(i, z0) for i in range(max(0, j - SUBMAP), min(k, j + SUBMAP + 1)) if self.floor[i] == self.floor[j]]), 0.1)
        got = match(self.placed(k, z0), old)
        if got is None: return False
        turn, shift, c, fit, walls = got; dyaw = np.arctan2(turn[1, 0], turn[0, 0])
        at = np.array([here[0], here[1], 0.0]); moved = (turn @ (at - c) + c + shift)[:2]                    # where the match puts the drone
        if fit < MIN_FIT or np.hypot(*(moved - here[:2])) > MAX_SHIFT_M or abs(np.degrees(dyaw)) > MAX_TURN_DEG: return False
        # What the match measured: keyframe k seen from keyframe j, and which directions its walls really show.
        a = self.pose[j]; back = rot2(-a[2]); w, v = np.linalg.eigh(walls[:, :2].T @ walls[:, :2] / len(walls)); w = np.where(w < MIN_SEEN, 0.0, np.minimum(1.0, w / 0.2))
        info = np.zeros((3, 3)); info[:2, :2] = back @ (v * w) @ v.T @ back.T / LOOP_M ** 2; info[2, 2] = 1 / np.radians(LOOP_DEG) ** 2
        self.loops.append((j, k, np.array([*(back @ (moved - a[:2])), wrap(here[2] + dyaw - a[2])]), info, fit)); self.solve(); return True

    def solve(self, rounds=6):
        """Pose graph: move all keyframes so that every string (neighbour or match) is stretched the least."""
        N = len(self.t); X = np.array(self.pose); W = np.array(self.raw)
        i = np.arange(N - 1); j = i + 1; rel = lambda A, a, b: np.column_stack([np.einsum("nij,nj->ni", np.array([rot2(-h) for h in A[a, 2]]), A[b, :2] - A[a, :2]), wrap(A[b, 2] - A[a, 2])])
        Z = rel(W, i, j); I = np.tile(np.diag([ODOM_M ** -2, ODOM_M ** -2, np.radians(ODOM_DEG) ** -2]), (N - 1, 1, 1))
        if self.loops:
            a, b, z, inf, _ = zip(*self.loops); i = np.r_[i, a]; j = np.r_[j, b]; Z = np.vstack([Z, z]); I = np.concatenate([I, inf])
        wk = np.array([k for k, a in enumerate(self.wall) if a is not None], int) if self.wall_ref is not None else np.zeros(0, int)
        wa = np.array([self.wall[k] for k in wk]); self.walls_used = 0
        for _ in range(rounds):
            e = rel(X, i, j) - Z; e[:, 2] = wrap(e[:, 2]); s = np.einsum("ni,nij,nj->n", e, I, e); w = 1 / (1 + s / 9.0)       # a string stretched far beyond its trust is doubted
            c, d = np.cos(X[i, 2]), np.sin(X[i, 2]); D = X[j, :2] - X[i, :2]; A = np.zeros((len(i), 3, 3)); B = np.zeros_like(A)
            B[:, 0, 0] = c; B[:, 0, 1] = d; B[:, 1, 0] = -d; B[:, 1, 1] = c; B[:, 2, 2] = 1; A[:, :2, :2] = -B[:, :2, :2]; A[:, 2, 2] = -1
            A[:, 0, 2] = -d * D[:, 0] + c * D[:, 1]; A[:, 1, 2] = -c * D[:, 0] - d * D[:, 1]
            wI = I * w[:, None, None]; rows, cols, vals, g = [], [], [], np.zeros(3 * N)
            for P, p in ((A, i), (B, j)):
                PtI = np.einsum("nki,nkj->nij", P, wI); np.add.at(g.reshape(N, 3), p, np.einsum("nij,nj->ni", PtI, e))
                for Q, q in ((A, i), (B, j)):
                    H = np.einsum("nij,njk->nik", PtI, Q); rows.append((3 * p[:, None, None] + np.arange(3)[None, :, None] + np.zeros((1, 1, 3), int)).ravel())
                    cols.append((3 * q[:, None, None] + np.arange(3)[None, None, :] + np.zeros((1, 3, 1), int)).ravel()); vals.append(H.ravel())
            if len(wk):                                                         # wall heading: one string from each keyframe's heading to where its walls say it is
                ew = wrap90(wa + X[wk, 2] - self.wall_ref); ok = np.abs(ew) < np.radians(WALL_MAX_DEG); kk, ew = wk[ok], ew[ok]; self.walls_used = int(ok.sum())
                iw = np.radians(WALL_DEG) ** -2 / (1 + (ew / np.radians(WALL_DEG)) ** 2 / 9.0)
                rows.append(3 * kk + 2); cols.append(3 * kk + 2); vals.append(iw); np.add.at(g, 3 * kk + 2, iw * ew)
            rows.append(np.arange(3)); cols.append(np.arange(3)); vals.append(np.full(3, 1e12))                                # the start stays where it is
            step = spsolve(coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(3 * N, 3 * N)).tocsc(), -g).reshape(N, 3)
            X += step; X[:, 2] = wrap(X[:, 2])
            if np.abs(step).max() < 1e-4: break
        self.pose = list(X)


def rot2_3(a):
    m = np.eye(3); m[:2, :2] = rot2(a); return m
