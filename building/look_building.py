"""Open a building without the drone and photograph it: every person, then some rooms.
   <isaac>/python.sh look_building.py building.json outfolder [--stay]     (--stay keeps the window open so you can look around)"""
import json, math, os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": False, "width": 960, "height": 540, "enable_crashreporter": False})
import omni.usd
from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
from isaacsim.core.utils.viewports import set_camera_view
from pxr import UsdGeom, UsdLux
path, out = os.path.abspath(sys.argv[1]), sys.argv[2]; d = json.load(open(path)); os.makedirs(out, exist_ok=True)
omni.usd.get_context().new_stage(); st = omni.usd.get_context().get_stage(); UsdGeom.SetStageUpAxis(st, "Z"); UsdGeom.SetStageMetersPerUnit(st, 1.0); st.DefinePrim("/World/building", "Xform").GetReferences().AddReference(path[:-5] + ".usd"); UsdLux.DomeLight.Define(st, "/World/Dome").CreateIntensityAttr(400)
cells = {c["id"]: c for c in d["cells"]}; shots = []
for p in d["people"]:
    x0, y0, x1, y1 = cells[p["cell"]]["rect"]; best = None
    for i in range(24):                                       # a spot about 2.5 m away, inside the room, in front if possible
        a = math.radians(p["yaw_deg"] - 90 + (i + 1) // 2 * 15 * (-1) ** i); x, y = p["x"] + 2.4 * math.cos(a), p["y"] + 2.4 * math.sin(a)
        if x0 + .3 < x < x1 - .3 and y0 + .3 < y < y1 - .3: best = (x, y); break
    shots.append((f"{p['id']}_{p['pose']}", (*(best or ((x0 + x1) / 2, (y0 + y1) / 2)), p["z"] + 1.5), (p["x"], p["y"], p["z"] + p["height"] * .5)))
for c in [c for c in d["cells"] if c["type"] != "corridor"][:: max(1, len(d["cells"]) // 10)][:10]: x0, y0, x1, y1 = c["rect"]; z = d["levels"][c["floor"]]; shots.append((f"room_{c['id']}_{c['type']}_{c['light']}", (x0 + .4, y0 + .4, z + 1.9), (x1, y1, z + .4)))
for _ in range(60): app.update()
for n, eye, to in shots:
    set_camera_view(eye, to)
    for _ in range(40): app.update()
    capture_viewport_to_file(get_active_viewport(), f"{out}/{n}.png")
    for _ in range(5): app.update()
print("PHOTOS_DONE", len(shots), flush=True)
while "--stay" in sys.argv and app.is_running(): app.update()
app.close()
