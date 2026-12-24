"""The drone's memory, drawn on the map picture the VLA sees: green floor = already seen by the camera, blue line = where it has flown.

The VLA answers from one moment only. Without marks it went into the same office four times (issues_faced.md #55): the recorded map
pictures show just the last 60 s of the path. Here both marks last for the whole flight, from take-off on.
During a look-around the green grows with the turn, so the picture also shows how much of the turn is left.

One Marks object per flight. For every frame in order:   picture = marks.add(crop, state)
  crop    the plain map picture (demo_recorder.map_crop), RGB, nose up, drone in the middle
  state   x, y, z, sin heading, cos heading, floor, battery
to_lerobot.py does this with the recorded videos, vla_commander.py in flight: the same code, so the VLA sees what it was trained on."""
import math
import cv2, numpy as np

RES, SIZE = 0.1, 1400                                     # the marks are kept on a grid of 0.1 m, 140 m x 140 m around the take-off point
HALF_VIEW, REACH = math.radians(87.0) / 2, 5.0            # the camera sees 87 degrees wide; counted as seen up to 5 m
GREEN, BLUE, WHITE = (110, 200, 120), (60, 140, 230), (255, 255, 255)
SEEN, PATH = 1, 2


class Marks:
    def __init__(self): self.grid, self.zero, self.last = {}, None, None

    def cells(self, x, y): return ((np.asarray(y) - self.zero[1]) / RES + SIZE / 2).astype(int).clip(0, SIZE - 1), ((np.asarray(x) - self.zero[0]) / RES + SIZE / 2).astype(int).clip(0, SIZE - 1)

    def add(self, crop, state):
        """Note down what this frame adds, and return the crop with all marks so far drawn on it."""
        x, y, sn, cs, floor = float(state[0]), float(state[1]), float(state[3]), float(state[4]), int(round(float(state[5])))
        if self.zero is None: self.zero = (x, y)
        g = self.grid.setdefault(floor, np.zeros((SIZE, SIZE), np.uint8)); n = crop.shape[0]; c = n / 2
        free = crop.min(2) > 150                                                   # light floor (walls are dark, unknown is grey, the old path is blue)
        old = (crop[..., 2].astype(int) - crop[..., 0] > 60)                       # the recorder's own 60 s path: free floor too
        # what the camera sees now: rays from the drone until the first wall
        a, r = np.linspace(-HALF_VIEW, HALF_VIEW, 90)[:, None], np.arange(0.3, REACH, 0.07)[None]
        fx, fy = np.cos(a) * r, np.sin(a) * r; col, row = (c - fy / RES).astype(int).clip(0, n - 1), (c - fx / RES).astype(int).clip(0, n - 1)
        nose = r < 0.8                                                             # the white arrow covers the cells next to the drone
        clear = np.logical_and.accumulate((free | old)[row, col] | nose, axis=1)
        i, j = self.cells(x + cs * fx - sn * fy, y + sn * fx + cs * fy); g[i[clear], j[clear]] |= SEEN
        # the path, as a line from the last frame
        i, j = self.cells(x, y); here = (int(j), int(i))
        if self.last and self.last[0] == floor and math.dist(self.last[1], here) < 2.0 / RES:
            k = max(abs(here[0] - self.last[1][0]), abs(here[1] - self.last[1][1]), 1)
            for q in range(k + 1): g[round(self.last[1][1] + (here[1] - self.last[1][1]) * q / k), round(self.last[1][0] + (here[0] - self.last[1][0]) * q / k)] |= PATH
        else: g[i, j] |= PATH
        self.last = (floor, here)
        # draw: for every pixel of the crop, the mark at its place in the building
        u, v = np.meshgrid(c - np.arange(n) - .5, c - np.arange(n) - .5); i, j = self.cells(x + (cs * v - sn * u) * RES, y + (sn * v + cs * u) * RES)
        m = g[i, j]; out = crop.copy(); out[(m & SEEN > 0) & (free | old)] = GREEN
        out[cv2.dilate((m & PATH), np.ones((2, 2), np.uint8)) > 0] = BLUE
        k = n // 2; cv2.fillPoly(out, [np.array([[k, k - 6], [k - 4, k + 4], [k + 4, k + 4]])], WHITE)
        return out
