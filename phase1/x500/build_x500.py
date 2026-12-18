"""Build x500.usd for Pegasus from PX4's official Gazebo model (x500_base/model.sdf and its meshes)."""
import os, re, math, xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.expanduser("~/indoor_drone/sim/PX4-Autopilot-1.14.3/Tools/simulation/gz/models/x500/meshes")
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "enable_crashreporter": False})
import numpy as np, trimesh
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema, Sdf, Gf, Vt
tag = lambda e: e.tag.split("}")[-1]

def load_dae(path):
    """Minimal COLLADA reader: returns [(points Nx3, triangles Mx3, rgb)] with node transforms applied."""
    root = ET.parse(path).getroot(); ns = {"c": root.tag[1:].split("}")[0]}
    ids = {e.get("id"): e for e in root.iter() if e.get("id")}
    def colour(mat):
        try:
            fx = ids[ids[mat].find("c:instance_effect", ns).get("url")[1:]]
            return tuple(float(v) for v in fx.find(".//c:diffuse/c:color", ns).text.split()[:3])
        except Exception: return (.08, .08, .08)
    out = []
    def geom(g, T, binds):
        for prim in g.iter():
            if tag(prim) not in ("triangles", "polylist"): continue
            inp = prim.findall("c:input", ns); stride = max(int(i.get("offset")) for i in inp) + 1
            v = next(i for i in inp if i.get("semantic") == "VERTEX")
            src = ids[ids[v.get("source")[1:]].find("c:input[@semantic='POSITION']", ns).get("source")[1:]]
            pts = np.array(src.find("c:float_array", ns).text.split(), float).reshape(-1, 3)
            p = prim.find("c:p", ns)
            if p is None or not p.text: continue
            idx = np.array(p.text.split(), int).reshape(-1, stride)[:, int(v.get("offset"))]
            vc = prim.find("c:vcount", ns)
            if vc is not None:
                cnt = np.array(vc.text.split(), int); st = np.cumsum(cnt) - cnt
                tri = np.array([(idx[s], idx[s+k], idx[s+k+1]) for s, n in zip(st, cnt) for k in range(1, n-1)])
            else: tri = idx.reshape(-1, 3)
            out.append((pts @ T[:3, :3].T + T[:3, 3], tri, colour(binds.get(prim.get("material"), prim.get("material")))))
    def node(n, T):
        for c in n:
            if tag(c) == "matrix": T = T @ np.array(c.text.split(), float).reshape(4, 4)
            elif tag(c) == "translate": M = np.eye(4); M[:3, 3] = list(map(float, c.text.split())); T = T @ M
            elif tag(c) == "scale": T = T @ np.diag(list(map(float, c.text.split())) + [1])
            elif tag(c) == "rotate":
                a = list(map(float, c.text.split())); T = T @ trimesh.transformations.rotation_matrix(math.radians(a[3]), a[:3])
        for c in n:
            if tag(c) == "instance_geometry":
                geom(ids[c.get("url")[1:]], T, {m.get("symbol"): m.get("target")[1:] for m in c.iter() if tag(m) == "instance_material"})
            elif tag(c) == "node": node(c, T)
    for s in root.iter():
        if tag(s) == "visual_scene":
            for n in s: 
                if tag(n) == "node": node(n, np.eye(4))
    return out

stage = Usd.Stage.CreateNew(HERE + "/x500.usd") if not os.path.exists(HERE + "/x500.usd") else Usd.Stage.Open(HERE + "/x500.usd")
stage.GetRootLayer().Clear()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stage, 1.0)
root = UsdGeom.Xform.Define(stage, "/x500"); stage.SetDefaultPrim(root.GetPrim())
UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()).CreateEnabledSelfCollisionsAttr(False)
mats = {}
def material(rgb):
    key = tuple(round(c, 2) for c in rgb)
    if key not in mats:
        p = f"/x500/Looks/M{len(mats)}"; m = UsdShade.Material.Define(stage, p); s = UsdShade.Shader.Define(stage, p + "/S")
        s.CreateIdAttr("UsdPreviewSurface"); s.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
        s.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.5)
        m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(), "surface"); mats[key] = m
    return mats[key]
tris = 0
def visual(path, parts, xyz, yaw=0.0, scale=1.0):
    global tris
    R = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    by = {}
    for p, t, c in parts: by.setdefault(tuple(round(x, 2) for x in c), []).append((p, t, c))
    for i, grp in enumerate(by.values()):
        tm = trimesh.util.concatenate([trimesh.Trimesh(p, t, process=True) for p, t, _ in grp])
        pts = (tm.vertices * scale) @ R.T + np.array(xyz); f = tm.faces; tris += len(f)
        g = UsdGeom.Mesh.Define(stage, f"{path}_{i}")
        g.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts.astype(np.float32)))
        g.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f), 3, np.int32)))
        g.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.astype(np.int32).ravel()))
        g.CreateSubdivisionSchemeAttr("none"); g.CreateDoubleSidedAttr(True)
        g.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, pts.min(0))), Gf.Vec3f(*map(float, pts.max(0)))]))
        UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(material(grp[0][2]))
def body(path, xyz, mass, inertia):
    x = UsdGeom.Xform.Define(stage, path); x.AddTranslateOp().Set(Gf.Vec3d(*xyz)); x.AddOrientOp().Set(Gf.Quatf(1))
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim()); m = UsdPhysics.MassAPI.Apply(x.GetPrim())
    m.CreateMassAttr(mass); m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia)); m.CreateCenterOfMassAttr(Gf.Vec3f(0)); m.CreatePrincipalAxesAttr(Gf.Quatf(1))
def collider(path, xyz, size, roll=0.0):
    c = UsdGeom.Cube.Define(stage, path); c.CreateSizeAttr(1.0); c.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    c.AddRotateXOp().Set(math.degrees(roll)); c.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdGeom.Imageable(c).CreatePurposeAttr("guide"); UsdPhysics.CollisionAPI.Apply(c.GetPrim())

# Numbers below are from x500_base/model.sdf
body("/x500/body", (0, 0, 0), 2.0, (.0216667, .0216667, .04))
visual("/x500/body/frame", load_dae(SRC + "/NXP-HGD-CF.dae"), (0, 0, .025), math.pi)
base = load_dae(SRC + "/5010Base.dae"); bell = load_dae(SRC + "/5010Bell.dae")
for i, (x, y) in enumerate([(.174, .174), (-.174, .174), (.174, -.174), (-.174, -.174)]): visual(f"/x500/body/motor{i}", base, (x, y, .032), -.45)
collider("/x500/body/col_hull", (0, 0, .007), (.35355, .35355, .05))
for s, r in ((-1, -.35), (1, .35)):
    n = "l" if s > 0 else "r"
    collider(f"/x500/body/col_leg_{n}", (0, s * .098, -.123), (.015, .015, .21), r)
    collider(f"/x500/body/col_skid_{n}", (0, s * .132, -.2195), (.25, .015, .015))
props = {k: trimesh.load(f"{SRC}/1345_prop_{k}.stl") for k in ("ccw", "cw")}
for i, (x, y, d) in enumerate([(.174, -.174, "ccw"), (-.174, .174, "ccw"), (.174, .174, "cw"), (-.174, -.174, "cw")]):
    p = f"/x500/rotor{i}"; body(p, (x, y, .06), .0160769, (3.84649e-07, 2.61159e-05, 2.64986e-05))
    visual(p + "/prop", [(props[d].vertices, props[d].faces, (.15, .15, .15))], (-.022, -.146385, -.016), 0, .84615)
    visual(p + "/bell", bell, (0, 0, -.032))
    collider(p + "/col", (0, 0, 0), (.27923, .01692, .002))
    j = UsdPhysics.RevoluteJoint.Define(stage, f"{p}/joint{i}"); j.CreateAxisAttr("Z")
    j.CreateBody0Rel().SetTargets(["/x500/body"]); j.CreateBody1Rel().SetTargets([p])
    j.CreateLocalPos0Attr(Gf.Vec3f(x, y, .06)); j.CreateLocalPos1Attr(Gf.Vec3f(0)); j.CreateLocalRot0Attr(Gf.Quatf(1)); j.CreateLocalRot1Attr(Gf.Quatf(1))
stage.GetRootLayer().Save()
bb = UsdGeom.BBoxCache(0, ["default", "render"])
for q in ("/x500", "/x500/body", "/x500/rotor0", "/x500/rotor2"):
    r = bb.ComputeWorldBound(stage.GetPrimAtPath(q)).ComputeAlignedRange(); print("BUILT", q, "size", [round(v, 3) for v in r.GetSize()], "min", [round(v, 3) for v in r.GetMin()], flush=True)
print("BUILT triangles", tris, "file MB", round(os.path.getsize(HERE + "/x500.usd") / 1e6, 1), flush=True)
app.close()
