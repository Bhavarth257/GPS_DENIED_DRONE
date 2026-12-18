"""Turn Isaac's people models into fixed poses: standing, sitting, lying, crouching.   ./usdpy.sh make_people.py
Each result is a plain mesh (no skeleton), feet or body on z = 0, centred on x = y = 0, facing -y before placement."""
import glob, os
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, UsdSkel, Vt

HERE = os.path.dirname(os.path.abspath(__file__)) + "/people"
TEX = {"F_Business_02": "female_adult_business_02", "F_Medical_01": "female_adult_medical_01", "M_Medical_01": "male_adult_medical_01",
       "female_adult_police_01_new": "female_adult_police_01", "male_adult_construction_01_new": "male_adult_construction_01", "male_adult_construction_03": "male_adult_construction_03"}

def rot(axis, deg):
    a = np.radians(deg); c, s = np.cos(a), np.sin(a); i, j = {"x": (1, 2), "y": (2, 0), "z": (0, 1)}[axis]
    R = np.eye(3); R[i, i] = R[j, j] = c; R[i, j] = -s; R[j, i] = s
    return R

def arms(down, forward, elbow):      # the models stand with arms straight out; left is +x, forward is -y
    return {"L_Upperarm": rot("x", -forward) @ rot("y", down), "R_Upperarm": rot("x", -forward) @ rot("y", -down), "L_Forearm": rot("z", -elbow), "R_Forearm": rot("z", elbow)}

def legs(hip, knee, foot=None, sides="LR"):
    return {k: v for s in sides for k, v in {s + "_Thigh": rot("x", -hip), s + "_Calf": rot("x", knee), s + "_Foot": rot("x", (hip - knee) if foot is None else foot)}.items()}

POSES = {  # joint turns, then a turn of the whole body
    "standing": ({**arms(78, 4, 15)}, np.eye(3)),
    "sitting": ({**arms(72, 28, 50), **legs(88, 88)}, np.eye(3)),
    "lying": ({**arms(60, 5, 25), **legs(0, 0, 0, "L"), **legs(28, 50, 0, "R")}, rot("x", -90)),
    "crouching": ({**arms(62, 62, 60), **legs(112, 138), "Waist": rot("x", 18), "Spine01": rot("x", 14), "NeckTwist01": rot("x", 10)}, np.eye(3)),
}

def skin(stage, pose):
    """Meshes of the posed person: list of (name, points, counts, indices, uv, uv_interpolation)."""
    skel = next(UsdSkel.Skeleton(p) for p in stage.Traverse() if p.IsA(UsdSkel.Skeleton))
    joints = [str(j) for j in skel.GetJointsAttr().Get()]; bind = np.array([np.array(m) for m in skel.GetBindTransformsAttr().Get()])
    turns, body = pose; names = [j.split("/")[-1] for j in joints]; used = set()
    T = np.zeros((len(joints), 4, 4)); index = {j: i for i, j in enumerate(joints)}
    for i, j in enumerate(joints):       # parents come first
        D = np.eye(4); p = bind[i][3, :3]
        if names[i] in turns: used.add(names[i]); D[:3, :3] = turns[names[i]]; D[:3, 3] = p - turns[names[i]] @ p
        parent = j.rpartition("/")[0]; T[i] = (T[index[parent]] if parent in index else np.eye(4)) @ D
    assert used == set(turns), f"joints not found: {set(turns) - used}"
    out = []
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh): continue
        m, pv = UsdGeom.Mesh(prim), UsdGeom.PrimvarsAPI(prim); b = UsdSkel.BindingAPI(prim)
        G = np.array(b.GetGeomBindTransformAttr().Get() or Gf.Matrix4d(1)); v = np.array(m.GetPointsAttr().Get(), float); v = v @ G[:3, :3] + G[3, :3]
        n = b.GetJointIndicesPrimvar().GetElementSize(); idx = np.array(b.GetJointIndicesAttr().Get()).reshape(-1, n); w = np.array(b.GetJointWeightsAttr().Get(), float).reshape(-1, n)
        order = b.GetJointsAttr().Get()
        if order: idx = np.array([index[str(o)] for o in order])[idx]
        w /= w.sum(1, keepdims=True); M = np.einsum("vk,vkij->vij", w, T[idx]); v = np.einsum("vij,vj->vi", M[:, :3, :3], v) + M[:, :3, 3]
        uv = pv.GetPrimvar("st0"); out.append([prim.GetName(), v @ body.T, np.array(m.GetFaceVertexCountsAttr().Get()), np.array(m.GetFaceVertexIndicesAttr().Get()), np.array(uv.ComputeFlattened()), uv.GetInterpolation()])
    P = np.concatenate([o[1] for o in out]); c = np.array([*(P.min(0) + P.max(0))[:2] / 2, P[:, 2].min()])
    for o in out: o[1] = o[1] - c
    return out

def normals(v, cnt, idx):
    _, weld = np.unique(np.round(v, 5), axis=0, return_inverse=True); s = np.cumsum(cnt) - cnt; N = np.zeros((weld.max() + 1, 3))
    fn = np.cross(v[idx[s + 1]] - v[idx[s]], v[idx[s + 2]] - v[idx[s]]); np.add.at(N, weld.ravel()[idx], np.repeat(fn, cnt, 0)); N = N[weld.ravel()]
    return N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-9)

if __name__ == "__main__":
    for name, tex in TEX.items():
        src = Usd.Stage.Open(f"{HERE}/source/{name}.usd")
        for pose in POSES:
            parts = skin(src, POSES[pose]); st = Usd.Stage.CreateNew(f"{HERE}/{tex}_{pose}.usd") if not os.path.exists(f"{HERE}/{tex}_{pose}.usd") else Usd.Stage.Open(f"{HERE}/{tex}_{pose}.usd"); st.GetRootLayer().Clear()
            UsdGeom.SetStageUpAxis(st, "Z"); UsdGeom.SetStageMetersPerUnit(st, 1.0); root = UsdGeom.Xform.Define(st, "/Person"); st.SetDefaultPrim(root.GetPrim())
            mat = UsdShade.Material.Define(st, "/Person/Look"); sh = UsdShade.Shader.Define(st, "/Person/Look/S"); sh.CreateIdAttr("UsdPreviewSurface"); sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.8)
            rd = UsdShade.Shader.Define(st, "/Person/Look/UV"); rd.CreateIdAttr("UsdPrimvarReader_float2"); rd.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
            tx = UsdShade.Shader.Define(st, "/Person/Look/T"); tx.CreateIdAttr("UsdUVTexture"); tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(f"./textures/{tex}.jpg"); tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(rd.CreateOutput("result", Sdf.ValueTypeNames.Float2))
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)); mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput("surface", Sdf.ValueTypeNames.Token))
            for k, (_, v, cnt, idx, uv, interp) in enumerate(parts):
                m = UsdGeom.Mesh.Define(st, f"/Person/part{k}"); m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v.astype(np.float32))); m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(cnt.astype(np.int32))); m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(idx.astype(np.int32)))
                m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals(v, cnt, idx).astype(np.float32))); m.SetNormalsInterpolation("vertex"); m.CreateSubdivisionSchemeAttr("none"); m.CreateExtentAttr([Gf.Vec3f(*map(float, v.min(0))), Gf.Vec3f(*map(float, v.max(0)))])
                UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, interp).Set(Vt.Vec2fArray.FromNumpy(uv.astype(np.float32))); UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
            st.GetRootLayer().Save(); P = np.concatenate([p[1] for p in parts]); print(f"{tex:30s} {pose:10s} size x y z {np.round(np.ptp(P, axis=0), 2)}")
