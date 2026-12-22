"""Hover hold: keeps FAST-LIO2 from sliding along a flat wall while the drone stands still (issues_faced.md #32).

Why: in front of one long flat wall, FAST-LIO2 slid up to 1 m along it. The drone then flies after the wrong position, which makes the slide worse.
How: when the drone has stayed in one place for 4 s, join a few scans: this is the anchor, "what it looks like from here".
     Twice a second, slide the newest scan onto the anchor (the same matching as loop closure). From the same spot the view is the same,
     so small things like window and door frames fix the position along the wall too: about 4 mm in the recorded hover.
     The slide that is found is taken off FAST-LIO2's position from then on.
In a corridor with nothing but smooth walls there is nothing to hold on to: then the match leaves the position along the corridor as FAST-LIO2 gives it.
Not used while flying: a scan from a few metres back shows other walls, and matching with it was worse than FAST-LIO2."""
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation as R
from loop_closure import match, rot2, thin, wrap

STILL_S, STILL_M = 4.0, 0.30        # standing still: this long within this distance of the middle
ANCHOR_SCANS, EVERY_S = 5, 0.5
LEAVE_M, LEAVE_Z = 0.8, 0.15        # further than this from the anchor (sideways, height): not a hover any more. From another height the view is different:
                                    # keeping the anchor during take-off and landing gave errors of 10-14 cm
FIT, MAX_STEP_M, MAX_TURN_DEG = 0.95, 1.0, 5.0


class HoverHold:
    def __init__(self): self.fix, self.recent, self.scans, self.map, self.last, self.at, self.moved, self.bad = np.zeros(3), deque(), [], None, 0.0, None, 0.0, 0

    def apply(self, p, q):
        """FAST-LIO2's position and rotation without the slides found so far."""
        turn = R.from_euler("z", self.fix[2]); return np.array([*(rot2(self.fix[2]) @ np.asarray(p, float)[:2] + self.fix[:2]), p[2]]), (turn * R.from_quat(q)).as_quat()

    def let_go(self): self.recent.clear(); self.scans, self.map, self.bad = [], None, 0

    def wants(self, t, p):
        """p: position from apply(). Does it need the scan of this moment?"""
        if self.map is not None:
            if abs(p[2] - self.at[2]) < LEAVE_Z: return t - self.last >= EVERY_S
            self.let_go()
        self.recent.append((t, *p))
        while t - self.recent[0][0] > STILL_S: self.recent.popleft()
        a = np.array(self.recent); still = t - a[0, 0] > .9 * STILL_S and np.linalg.norm(a[:, 1:] - a[:, 1:].mean(0), axis=1).max() < STILL_M
        if not still: self.scans = []
        return still

    def look(self, t, p, scan):
        """scan: LiDAR points placed with the position from apply(). Returns how far FAST-LIO2 slid since the last look (m)."""
        if self.map is None:
            self.scans.append(scan)
            if len(self.scans) == ANCHOR_SCANS: self.map, self.at, self.last = thin(np.vstack(self.scans), 0.1), np.array(p), t
            return 0.0
        self.last = t; got = match(thin(scan, 0.15), self.map)
        if got is not None:
            turn, shift, c, fit, _ = got; new = turn @ (p - c) + c + shift; h = np.arctan2(turn[1, 0], turn[0, 0]); step = np.hypot(*(new - p)[:2])
            if fit > FIT and step < MAX_STEP_M and abs(np.degrees(h)) < MAX_TURN_DEG:
                self.bad = 0; self.fix[:2] = rot2(h) @ (self.fix[:2] - p[:2]) + new[:2]; self.fix[2] = wrap(self.fix[2] + h)       # the same turn and shift, applied after the old fix
                self.moved += step
                if np.hypot(*(new - self.at)[:2]) > LEAVE_M: self.let_go()
                return step
        self.bad += 1
        if self.bad >= 3 or np.hypot(*(p - self.at)[:2]) > LEAVE_M: self.let_go()                # the view has changed: flown away
        return 0.0
