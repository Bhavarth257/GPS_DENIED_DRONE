"""Mid-360 class LiDAR by ray tracing the stage's own geometry with NVIDIA Warp.

Why not Isaac Sim 5.1's RTX LiDAR: on this machine it loses every third piece of the scan and repeats an old one, also through Isaac's own
scan collector. Here each ray uses the drone pose of its own 4 ms physics step, so fast motion distorts the scan as on real hardware.
The scene is read once, so walls and furniture must not move after start. Glass (prim attribute "lidar:glass") lets most rays through.
"""
import numpy as np
import warp as wp
from pxr import Gf, Usd, UsdGeom

LINES, FIRINGS_HZ, SCAN_HZ = 40, 5000, 10           # 200,000 rays/s
EL_MIN, EL_MAX, R_MIN, R_MAX = -7.0, 52.0, 0.1, 40.0
RANGE_NOISE, ANGLE_NOISE, GLASS_RETURN = 0.02, np.radians(0.05), 0.1
wp.init()


@wp.kernel
def _cast(mesh: wp.uint64, o: wp.array(dtype=wp.vec3), d: wp.array(dtype=wp.vec3), r: wp.array(dtype=wp.float32), c: wp.array(dtype=wp.float32), f: wp.array(dtype=wp.int32)):
    i = wp.tid()
    q = wp.mesh_query_ray(mesh, o[i], d[i], 1.0e3)
    if q.result:
        r[i] = q.t; c[i] = wp.abs(wp.dot(q.normal, d[i])); f[i] = q.face


CUBE_P = np.array([[x, y, z] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)])
CUBE_T = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])


def scene_triangles(stage, skip):
    """All visible meshes and cubes as (points, triangles, is_glass per triangle) in world coordinates."""
    P, T, G, n = [], [], [], 0
    xf = UsdGeom.XformCache()
    for prim in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        path = str(prim.GetPath())
        if any(path.startswith(s) for s in skip): continue
        if prim.IsA(UsdGeom.Cube): p, t = CUBE_P * (UsdGeom.Cube(prim).GetSizeAttr().Get() or 2.0), CUBE_T
        elif prim.IsA(UsdGeom.Mesh):
            m = UsdGeom.Mesh(prim); p = m.GetPointsAttr().Get(); cnt = m.GetFaceVertexCountsAttr().Get(); idx = m.GetFaceVertexIndicesAttr().Get()
            if not p or not cnt: continue
            p, cnt, idx = np.array(p, float), np.array(cnt), np.array(idx); s = np.cumsum(cnt) - cnt
            t = np.concatenate([np.stack([idx[s[cnt > k + 1]], idx[s[cnt > k + 1] + k], idx[s[cnt > k + 1] + k + 1]], 1) for k in range(1, cnt.max() - 1)])
        else: continue
        img = UsdGeom.Imageable(prim)
        if img.ComputeVisibility() == UsdGeom.Tokens.invisible or img.ComputePurpose() == UsdGeom.Tokens.guide: continue
        M = np.array(xf.GetLocalToWorldTransform(prim)); p = p @ M[:3, :3] + M[3, :3]
        a = prim.GetAttribute("lidar:glass"); P.append(p); T.append(t + n); G.append(np.full(len(t), bool(a and a.Get()))); n += len(p)
    g = 500.0; P.append(np.array([[-g, -g, 0], [g, -g, 0], [g, g, 0], [-g, g, 0]])); T.append(np.array([[0, 1, 2], [0, 2, 3]]) + n); G.append(np.zeros(2, bool))
    return np.concatenate(P), np.concatenate(T), np.concatenate(G)


class RaycastLidar:
    def __init__(self, stage, skip=("/World/quadrotor",), seed=0, device="cuda:0"):
        self.dev, self.rng = device, np.random.default_rng(seed)
        P, T, G = scene_triangles(stage, skip); solid, glass = T[~G], T[G]; mesh = lambda t: wp.Mesh(points=wp.array(P.astype(np.float32), dtype=wp.vec3, device=device), indices=wp.array(t.astype(np.int32).ravel(), dtype=wp.int32, device=device))
        self.solid, self.glass, self.triangles = mesh(solid), mesh(glass) if len(glass) else None, len(T)
        self.per_step = None; self.k = 0; self.buf = []
        self.el = np.linspace(EL_MIN, EL_MAX, LINES)

    def _trace(self, mesh, o, d):
        n = len(o); w = lambda a: wp.array(a.astype(np.float32), dtype=wp.vec3, device=self.dev)
        r = wp.full(n, np.inf, dtype=wp.float32, device=self.dev); c = wp.zeros(n, dtype=wp.float32, device=self.dev); f = wp.zeros(n, dtype=wp.int32, device=self.dev)
        wp.launch(_cast, n, [mesh.id, w(o), w(d), r, c, f], device=self.dev)
        return r.numpy(), c.numpy()

    def step(self, t, dt, pos, R):
        """Fire this physics step's rays from sensor position pos and rotation matrix R. Returns a finished scan or None."""
        n = int(round(FIRINGS_HZ * dt)); i = np.arange(self.k, self.k + n); self.k += n
        az = 2 * np.pi * ((i * SCAN_HZ / FIRINGS_HZ) % 1.0)
        el = np.radians(self.el[None, :] + ((i // (FIRINGS_HZ // SCAN_HZ)) % 5)[:, None] * (EL_MAX - EL_MIN) / (LINES - 1) / 5 * (self.el < EL_MAX))  # each turn shifts the lines a little, so gaps fill in over 5 scans
        az = np.repeat(az[:, None], LINES, 1)
        d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1).reshape(-1, 3)
        noisy = d + self.rng.normal(0, ANGLE_NOISE, d.shape)
        tt = np.repeat(t - dt + (np.arange(n) + 1) * dt / n, LINES)
        self.buf.append((tt, d, noisy @ R.T, np.repeat(np.asarray(pos)[None], len(d), 0), np.tile(np.arange(LINES), n)))
        if sum(len(b[0]) for b in self.buf) < LINES * FIRINGS_HZ // SCAN_HZ: return None
        tt, d, dw, o, ring = (np.concatenate(x) for x in zip(*self.buf)); self.buf = []
        dw /= np.linalg.norm(dw, axis=1, keepdims=True)
        r, c = self._trace(self.solid, o, dw)
        if self.glass:
            rg, cg = self._trace(self.glass, o, dw)
            seen = (rg < r) & ((self.rng.random(len(r)) < GLASS_RETURN) | (cg > 0.995)); r[seen], c[seen] = rg[seen], cg[seen]   # glass reflects mainly when hit straight on
        r = r + self.rng.normal(0, RANGE_NOISE, len(r)); ok = np.isfinite(r) & (r > R_MIN) & (r < R_MAX)
        return tt[ok], (d * np.where(ok, r, 0)[:, None])[ok].astype(np.float32), (100 * c[ok]).astype(np.float32), ring[ok]
