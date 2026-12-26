"""Find people in the camera picture and put them on the building map.   Used by person_node.py and score_people.py.

Three steps for every picture:
  1. detect: YOLO draws a box around each person in the colour picture.
  2. locate: the depth picture says how far away every pixel in the box is. We turn those pixels into 3D points,
     throw away the floor (too low) and the wall behind the person (a jump in distance), and take the middle of what is left.
  3. Tracker: the same person is seen in many pictures. Sightings closer than GATE on the same floor are one person;
     the position is the median of the sightings, and a person counts as found after CONFIRM sightings.
The camera is a RealSense D455 class: 640x360, 87 deg wide, depth up to 10 m (see phase1/sensors.py)."""
import os
# YOLO's processor threads sleep between pictures instead of spinning: 2.3 cores instead of 5.3 at 12.5 pictures/s, 45 ms instead of 41 ms a picture (issues_faced.md #63).
os.environ.setdefault("OMP_WAIT_POLICY", "PASSIVE"); os.environ.setdefault("GOMP_SPINCOUNT", "0")      # read when torch loads, so set them before that
import numpy as np

W, H, FX = 640, 360, 640 / 2 / np.tan(np.radians(87.0 / 2))
CX, CY = W / 2, H / 2
CAM_POS = np.array([0.12, 0.0, -0.06])     # camera, in the body frame (x forward, y left, z up)
CONF = 0.15                                # YOLO keeps boxes this sure; the tracker asks for more (SURE)
FLOOR_CUT = 0.08                           # m above the floor: lower points are floor
JUMP = 0.35                                # m: a jump this big in distance is where the person ends and the background starts
HALF_BODY = 0.12                           # m: the camera sees the front of the body; the middle is about this much further
MAX_RANGE = 8.0                            # m: farther than this the depth is too noisy
MIN_POINTS = 30
TOP_PART = 0.55                            # use the top 55% of the box: what hides a person (desks, chairs) is usually below
LOCATE_MODE = "upright"                    # old: nearest group in the whole box; top: nearest in the top part; upright: top part only for boxes taller than wide; biggest: biggest group in the top part
UPRIGHT = 1.0                              # box height / width above this: standing, sitting or crouching (a lying person's box is wide: its top part is background)


class Detector:
    def __init__(self, weights, device="cpu", threads=4):
        import torch
        from ultralytics import YOLO
        torch.set_num_threads(threads)
        self.model, self.device = YOLO(weights), device
        self(np.zeros((H, W, 3), np.uint8))           # the first call is slow (about 1 s): do it now, not in flight

    def __call__(self, rgb):
        """rgb: HxWx3 uint8 picture. Returns N x 5 array: x1, y1, x2, y2 (pixels), how sure (0..1)."""
        r = self.model.predict(np.ascontiguousarray(rgb[..., ::-1]), imgsz=640, classes=[0], conf=CONF, verbose=False, device=self.device)[0]
        return r.boxes.data[:, :5].cpu().numpy()        # YOLO wants BGR, our camera gives RGB


def pixels_to_world(u, v, z, pos, rot):
    """Pixels (u, v) at depth z (m, along the camera's view) -> points in the map frame, with the body at pos turned by rot."""
    body = np.column_stack([z, -(u - CX) / FX * z, -(v - CY) / FX * z]) + CAM_POS     # optical frame: x right, y down, z forward
    return rot.apply(body) + pos


def locate(box, depth, pos, rot, level):
    """Where is the person in this box? depth: HxW metres (0 = no reading). level: height of this floor's ground, map frame.
    Returns dict(xy, dist, points, top) or (None, reason)."""
    x1, y1, x2, y2 = box[:4]
    w = x2 - x1; a, b = int(max(x1 + 0.2 * w, 0)), int(min(x2 - 0.2 * w, W))      # middle 60% across: less background at the sides
    c, d = int(max(y1, 0)), int(min(y2, H))
    upright = (y2 - y1) > UPRIGHT * w
    if LOCATE_MODE in ("top", "biggest") or (LOCATE_MODE == "upright" and upright): d = int(min(y1 + TOP_PART * (y2 - y1), H))   # top part: furniture hides people from below
    if b - a < 3 or d - c < 3: return None, "box too small"
    vv, uu = np.mgrid[c:d, a:b]; z = depth[c:d, a:b]; ok = (z > 0) & (z < MAX_RANGE)
    if ok.sum() < MIN_POINTS: return None, "no depth (too far)"
    P = pixels_to_world(uu[ok].astype(float), vv[ok].astype(float), z[ok].astype(float), pos, rot)
    P = P[P[:, 2] > level + FLOOR_CUT]
    if len(P) < MIN_POINTS: return None, "only floor in the box"
    eye = rot.apply(CAM_POS) + pos; r = np.hypot(*(P[:, :2] - eye[:2]).T)
    order = np.argsort(r); rs = r[order]; i0 = int(0.05 * len(rs))                 # skip the nearest 5%: noise and edges
    gap = np.nonzero(np.diff(rs[i0:]) > JUMP)[0]
    if LOCATE_MODE == "biggest":                                               # the biggest group at one distance: YOLO's box is mostly the person
        cuts = np.concatenate([[i0], i0 + gap + 1, [len(rs)]]); k = int(np.argmax(np.diff(cuts))); i0, i1 = cuts[k], cuts[k + 1]
    else: i1 = i0 + (gap[0] + 1 if len(gap) else len(rs) - i0)
    body = P[order[i0:i1]]
    if len(body) < MIN_POINTS: return None, "person not separated from the background"
    xy = np.median(body[:, :2], axis=0); ray = xy - eye[:2]; dist = np.linalg.norm(ray)
    xy = xy + ray / max(dist, 1e-6) * HALF_BODY
    return dict(xy=xy, dist=float(dist), points=len(body), top=float(np.percentile(body[:, 2], 95) - level)), "ok"


class Tracker:
    GATE = 1.2          # m: a sighting this close to a person already found is the same person
    CONFIRM = 3         # sightings before a person counts as found
    SURE = 0.5          # ...and at least one of them must be this sure
    MERGE = 1.0         # m: two found people this close on one floor are one person seen twice (7 saved flights: 28 found as before, false reports 7 -> 3)

    def __init__(self):
        self.people, self.next_id, self.gone = [], 0, []      # gone: (number that disappeared, number it became), for the ground station

    def add(self, floor, xy, conf, t):
        best, bd = None, self.GATE
        for p in self.people:
            if p["floor"] != floor: continue
            d = np.linalg.norm(self.position(p) - xy)
            if d < bd: best, bd = p, d
        if best is None:
            best = dict(id=self.next_id, floor=floor, xy=[], conf=[], t=[]); self.next_id += 1; self.people.append(best)
        best["xy"].append(np.asarray(xy, float)); best["conf"].append(float(conf)); best["t"].append(float(t))
        self._merge(best)
        return best

    def _merge(self, p):
        for q in self.people:
            if q is p or q["floor"] != p["floor"]: continue
            if np.linalg.norm(self.position(q) - self.position(p)) < self.MERGE:
                for k in ("xy", "conf", "t"): p[k] += q[k]
                keep, old = min(p["id"], q["id"]), max(p["id"], q["id"]); p["id"] = keep; self.gone.append((old, keep))      # the first number stays: the operator knows it
                self.people.remove(q); return

    @staticmethod
    def position(p):
        return np.median(np.array(p["xy"]), axis=0)

    def found(self, p):
        return len(p["xy"]) >= self.CONFIRM and max(p["conf"]) >= self.SURE

    def result(self):
        return [dict(id=p["id"], floor=p["floor"], x=float(self.position(p)[0]), y=float(self.position(p)[1]), sightings=len(p["xy"]),
                     best_conf=max(p["conf"]), first_seen=min(p["t"])) for p in self.people if self.found(p)]
