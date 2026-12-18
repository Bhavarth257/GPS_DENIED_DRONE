"""Write a building (JSON from layout.py) as a USD scene.   ./usdpy.sh make_usd.py building.json [more.json ...]
Walls and slabs are merged per floor and material; each piece of furniture is its own object with a label. All surfaces collide."""
import json, os, sys
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

HERE = os.path.dirname(os.path.abspath(__file__))
F = [(0, ((0,0,0),(0,0,1),(0,1,1),(0,1,0))), (1, ((1,0,0),(1,1,0),(1,1,1),(1,0,1))), (2, ((0,0,0),(1,0,0),(1,0,1),(0,0,1))), (3, ((0,1,0),(0,1,1),(1,1,1),(1,1,0))), (4, ((0,0,0),(0,1,0),(1,1,0),(1,0,0))), (5, ((0,0,1),(1,0,1),(1,1,1),(0,1,1)))]   # -x +x -y +y -z +z
NORMAL = np.array([[-1,0,0],[1,0,0],[0,-1,0],[0,1,0],[0,0,-1],[0,0,1]], float); UV = [(1, 2), (1, 2), (0, 2), (0, 2), (0, 1), (0, 1)]
SIZE = dict(tiles=1.2, carpet=1.0, planks=1.2, concrete=2.0, plaster=2.0, grain=.8, crate=.6)      # metres covered by one picture
FLOORS = ["tiles", "carpet", "planks", "concrete"]

def palette(seed):
    g = np.random.default_rng([seed, 99]); pick = lambda *a: a[g.integers(len(a))]; floor = FLOORS[g.integers(4)]
    return {"wall": (pick((.86,.85,.80),(.80,.85,.87),(.88,.82,.74),(.82,.87,.80),(.9,.9,.9)), "plaster", .9), "outer_wall": (pick((.83,.82,.78),(.9,.9,.88),(.78,.8,.82)), "plaster", .9), "column": ((.7,.7,.7), "concrete", .9), "ceiling": ((.92,.92,.92), None, .9),
        "door_frame": (pick((.25,.35,.5),(.45,.28,.15),(.2,.2,.22),(.55,.15,.12),(.2,.42,.3)), None, .5), "floor": (pick((.75,.72,.66),(.6,.62,.65),(.68,.52,.38),(.45,.5,.58)), floor, .35 if floor == "tiles" else .85), "roof": ((.4,.4,.4), "concrete", .95), "stair": ((.62,.62,.6), "concrete", .85), "rail": (pick((.8,.8,.78),(.3,.4,.5),(.75,.6,.3)), None, .6),
        **{f"wood_{i}": (c, "grain", .5) for i, c in enumerate(((.62,.42,.25),(.8,.66,.46),(.9,.9,.88)))}, **{f"cloth_{i}": (c, "carpet", .95) for i, c in enumerate(((.2,.3,.5),(.45,.45,.47),(.55,.22,.18)))}, **{f"metal_{i}": (c, None, .35) for i, c in enumerate(((.25,.25,.27),(.55,.6,.63),(.7,.68,.6)))},
        "screen": ((.03,.03,.04), None, .15), "sheet": ((.88,.9,.95), "carpet", .9), "pillow": ((.95,.95,.95), None, .9), "crate": ((.72,.54,.33), "crate", .85), "glass": ((.75,.88,.9), None, .05)}

def build(path):
    d = json.load(open(path)); out = path[:-5] + ".usd"; os.path.exists(out) and os.remove(out); st = Usd.Stage.CreateNew(out); UsdGeom.SetStageUpAxis(st, "Z"); UsdGeom.SetStageMetersPerUnit(st, 1.0); root = UsdGeom.Xform.Define(st, "/Building"); st.SetDefaultPrim(root.GetPrim()); rel = os.path.relpath(HERE, os.path.dirname(os.path.abspath(path)))
    mats = {}; pal = palette(d["seed"])
    for n, (rgb, tex, rough) in pal.items():
        m = UsdShade.Material.Define(st, f"/Building/Looks/{n}"); s = UsdShade.Shader.Define(st, f"/Building/Looks/{n}/S"); s.CreateIdAttr("UsdPreviewSurface"); s.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough); m.CreateSurfaceOutput().ConnectToSource(s.CreateOutput("surface", Sdf.ValueTypeNames.Token)); c = s.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f); mats[n] = m
        if n == "glass": s.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(.18)
        if tex:
            r = UsdShade.Shader.Define(st, f"/Building/Looks/{n}/UV"); r.CreateIdAttr("UsdPrimvarReader_float2"); r.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st"); t = UsdShade.Shader.Define(st, f"/Building/Looks/{n}/T"); t.CreateIdAttr("UsdUVTexture"); t.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(f"{rel}/textures/{tex}.png")
            for w in ("wrapS", "wrapT"): t.CreateInput(w, Sdf.ValueTypeNames.Token).Set("repeat")
            t.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*rgb, 1)); t.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(r.CreateOutput("result", Sdf.ValueTypeNames.Float2)); c.ConnectToSource(t.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
        else: c.Set(Gf.Vec3f(*rgb))
    groups = {}
    for b in d["boxes"]:
        if b["kind"] == "person": continue
        where = f"/Building/F{b['floor']}/" + (f"furniture/{b['item']}/{b['mat']}" if b["item"] else f"{b['kind']}_{b['mat']}")
        if b["kind"] in ("slab", "ground"): groups.setdefault((where, b["mat"], None), []).append((b, (5,))); groups.setdefault((where + "_under", "ceiling", None), []).append((b, (0, 1, 2, 3, 4)))
        else: groups.setdefault((where, b["mat"], b["label"]), []).append((b, range(6)))
    labels = {}
    for (where, mat, label), boxes in groups.items():
        P, N, T = [], [], []; size = SIZE.get(pal[mat][1], 1.0)
        for b, faces in boxes:
            lo, hi = np.array(b["lo"]), np.array(b["hi"])
            for f in faces: q = lo + np.array(F[f][1]) * (hi - lo); P.append(q); N.append(np.repeat(NORMAL[f][None], 4, 0)); T.append(q[:, UV[f]] / size)
        P, N, T = (np.concatenate(a).astype(np.float32) for a in (P, N, T)); m = UsdGeom.Mesh.Define(st, where); n = len(P) // 4; m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(P)); m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(n, 4, np.int32))); m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.arange(4 * n, dtype=np.int32)))
        m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(N)); m.SetNormalsInterpolation("vertex"); m.CreateSubdivisionSchemeAttr("none"); m.CreateExtentAttr([Gf.Vec3f(*map(float, P.min(0))), Gf.Vec3f(*map(float, P.max(0)))]); UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, "vertex").Set(Vt.Vec2fArray.FromNumpy(T)); p = m.GetPrim()
        UsdShade.MaterialBindingAPI.Apply(p).Bind(mats[mat]); UsdPhysics.CollisionAPI.Apply(p); UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr("none"); name = label or where.split("/")[-1].split("_")[0]
        if mat == "glass": p.CreateAttribute("lidar:glass", Sdf.ValueTypeNames.Bool).Set(True); name = "glass"
        tag = p if not label else p.GetParent(); tag.AddAppliedSchema("SemanticsLabelsAPI:class") if tag.GetPath() not in labels else None; labels[tag.GetPath()] = name; tag.CreateAttribute("semantics:labels:class", Sdf.ValueTypeNames.TokenArray).Set([name])
    for q in d["people"]:
        x = UsdGeom.Xform.Define(st, f"/Building/People/{q['id']}"); x.GetPrim().GetReferences().AddReference(f"{rel}/people/{q['model']}_{q['pose']}.usd"); UsdGeom.XformCommonAPI(x).SetTranslate((q["x"], q["y"], q["z"])); UsdGeom.XformCommonAPI(x).SetRotate((0, 0, q["yaw_deg"])); x.GetPrim().AddAppliedSchema("SemanticsLabelsAPI:class"); x.GetPrim().CreateAttribute("semantics:labels:class", Sdf.ValueTypeNames.TokenArray).Set(["person"])
        b = next(b for b in d["boxes"] if b["item"] == q["id"]); c = UsdGeom.Cube.Define(st, f"/Building/People/{q['id']}_body"); c.CreateSizeAttr(1.0); UsdGeom.XformCommonAPI(c).SetTranslate(tuple((l + h) / 2 for l, h in zip(b["lo"], b["hi"]))); UsdGeom.XformCommonAPI(c).SetScale(tuple(h - l for l, h in zip(b["lo"], b["hi"]))); c.CreatePurposeAttr("guide"); UsdPhysics.CollisionAPI.Apply(c.GetPrim())      # simple invisible body for collisions
    for c in d["cells"]:                                       # ceiling lamps; dark rooms have none
        x0, y0, x1, y1 = c["rect"]; power = dict(bright=1.6, normal=1.0, dim=.25, dark=.03)[c["light"]]; stair = c["type"] == "stair"; top = d["levels"][c["floor"]] + d["floor_height"] - .23
        if not power: continue
        nx, ny = max(1, round((x1 - x0) / 5)), max(1, round((y1 - y0) / 5))
        spots = [(x0 + (i + .5) * (x1 - x0) / nx, y0 + (j + .5) * (y1 - y0) / ny, top) for i in range(nx) for j in range(ny)]
        if stair:                                              # one lamp over the landing, one over the half landing of each floor
            s = next(s for s in d["stairs"] if c["id"] in s["cells"]); spots = [((x0 + x1) / 2, y0 + .8, top)]
            if c["floor"] < len(d["levels"]) - 1: spots.append(((x0 + x1) / 2, (s["y_mid"] + s["iy1"]) / 2, top + d["floor_height"] / 2 if c["floor"] < len(d["levels"]) - 2 else top + d["floor_height"]))
        for i, p in enumerate(spots): l = UsdLux.RectLight.Define(st, f"/Building/F{c['floor']}/lamps/{c['id'].replace('-', '_')}_{i}"); l.CreateWidthAttr(1.2); l.CreateHeightAttr(.3); l.CreateIntensityAttr(LAMP * power); l.CreateColorAttr(Gf.Vec3f(1, .95, .88)); UsdGeom.XformCommonAPI(l).SetTranslate(p)
    st.GetRootLayer().Save(); return out, len(groups), len(d["boxes"])

LAMP = 40000.0
if __name__ == "__main__":
    for p in sys.argv[1:]: o, g, b = build(os.path.abspath(p)); print(f"{o}: {b} boxes in {g} objects, {os.path.getsize(o) / 1e6:.1f} MB", flush=True)
