import time,subprocess,resource,sys,traceback,random
S=sys.argv[1]
from isaacsim import SimulationApp
app=SimulationApp({"headless":True,"width":640,"height":480})
def out(*a): print("RESULT",*a,flush=True)
def mem(tag):
    v=subprocess.run(["nvidia-smi","--query-gpu=memory.used,utilization.gpu","--format=csv,noheader"],capture_output=True,text=True).stdout.strip()
    out(tag,"| VRAM,util",v,"| peak RAM GB %.1f"%(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1e6))
try:
    import numpy as np, omni.usd, omni.timeline
    import omni.replicator.core as rep
    from pxr import UsdGeom,UsdLux,UsdPhysics,Gf,UsdShade,Sdf
    from isaacsim.sensors.experimental.rtx import CameraSensor,RtxCamera,Lidar,LidarSensor,parse_generic_model_output_data
    omni.usd.get_context().new_stage(); app.update()
    st=omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(st,UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(st,1.0)
    UsdGeom.Xform.Define(st,"/World")
    random.seed(1); n=0
    mats=[]
    for i,c in enumerate([(.8,.78,.72),(.45,.45,.5),(.55,.35,.2),(.2,.35,.6),(.7,.2,.2)]):
        m=UsdShade.Material.Define(st,f"/World/M{i}"); s=UsdShade.Shader.Define(st,f"/World/M{i}/S")
        s.CreateIdAttr("UsdPreviewSurface"); s.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*c)); s.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(.7)
        m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(),"surface"); mats.append(m)
    def box(c,s,m):
        global n; n+=1
        q=UsdGeom.Cube.Define(st,f"/World/b{n}"); q.CreateSizeAttr(1.0)
        x=UsdGeom.XformCommonAPI(q); x.SetTranslate(Gf.Vec3d(*c)); x.SetScale(Gf.Vec3f(*s))
        UsdPhysics.CollisionAPI.Apply(q.GetPrim()); UsdShade.MaterialBindingAPI.Apply(q.GetPrim()).Bind(mats[m])
    L,H=30.,3.
    for f in range(5):
        z=f*H; box((L/2,0,z-.05),(L,12,.1),1)
        for y in (-6,6): box((L/2,y,z+H/2),(L,.1,H),0)
        for x in (0,L): box((x,0,z+H/2),(.1,12,H),0)
        for r in range(6):
            x0=r*5.
            for sy in (-1,1):
                box((x0+1.025,sy,z+H/2),(2.05,.1,H),0); box((x0+3.975,sy,z+H/2),(2.05,.1,H),0)
                box((x0+2.5,sy,z+2.55),(.9,.1,.9),0)
                if r: box((x0,sy*3.5,z+H/2),(.1,5,H),0)
                for k in range(5):
                    h=random.uniform(.4,1.6); box((x0+random.uniform(.8,4.2),sy*random.uniform(2.5,5.4),z+h/2),(.7,.6,h),random.randint(2,4))
                l=UsdLux.SphereLight.Define(st,f"/World/l{f}_{r}_{'a' if sy<0 else 'b'}"); l.CreateIntensityAttr(120000); l.CreateRadiusAttr(.1); UsdGeom.XformCommonAPI(l).SetTranslate(Gf.Vec3d(x0+2.5,sy*3.5,z+2.7))
            l=UsdLux.SphereLight.Define(st,f"/World/c{f}_{r}"); l.CreateIntensityAttr(80000); l.CreateRadiusAttr(.1); UsdGeom.XformCommonAPI(l).SetTranslate(Gf.Vec3d(x0+2.5,0,z+2.7))
    box((L/2,0,5*H),(L,12,.1),1)
    rig=UsdGeom.Xform.Define(st,"/World/rig"); rx=UsdGeom.XformCommonAPI(rig); rx.SetTranslate(Gf.Vec3d(1,0,7.2))
    out("boxes",n)
    cam=RtxCamera("/World/rig/cam",tick_rate=30.0,translations=np.array([0.,0.,0.]),orientations=np.array([.5,.5,-.5,-.5]))
    cam.camera.set_clipping_ranges(.05,100.)
    cp=[p for p in st.Traverse() if p.IsA(UsdGeom.Camera) and str(p.GetPath()).startswith("/World/rig/cam")][0]; uc=UsdGeom.Camera(cp)
    uc.GetFocalLengthAttr().Set(1.93); uc.GetHorizontalApertureAttr().Set(1.93*1.898); uc.GetVerticalApertureAttr().Set(1.93*1.898*.75)
    cs=CameraSensor(cam,resolution=(480,640),annotators=["rgb","distance_to_image_plane"])
    tl=omni.timeline.get_timeline_interface(); tl.play()
    def run(N,tag):
        t=time.time(); s0=tl.get_current_time()
        for i in range(N):
            rx.SetTranslate(Gf.Vec3d(1+(i/N)*20,0,7.2)); app.update()
        w=time.time()-t; sim=tl.get_current_time()-s0
        out(tag,"fps %.1f"%(N/w),"sim_s %.2f wall_s %.2f realtime x%.2f"%(sim,w,sim/w)); mem(tag)
    for i in range(80): app.update()
    run(300,"CAM")
    rx.SetTranslate(Gf.Vec3d(6,0,7.2))
    for i in range(30): app.update()
    rgb,_=cs.get_data("rgb"); d,_=cs.get_data("distance_to_image_plane")
    from PIL import Image
    a=rgb.numpy(); Image.fromarray(a[...,:3].astype(np.uint8)).save(S+"/rgb2.png")
    dn=np.squeeze(d.numpy()); fin=dn[np.isfinite(dn)]; out("depth range %.2f %.2f rgb mean %.1f"%(fin.min(),fin.max(),a[...,:3].mean()))
    Image.fromarray((np.clip(np.nan_to_num(dn,posinf=0)/25,0,1)*255).astype(np.uint8)).save(S+"/depth2.png")
    li=Lidar.create("/World/rig/lidar",config="Example_Rotary",translations=np.array([0.,0.,.1]))
    ls=LidarSensor(li,annotators=["generic-model-output"])
    for i in range(80): app.update()
    run(300,"CAM+LIDAR")
    best=0
    for i in range(20):
        app.update(); g,_=ls.get_data("generic-model-output")
        if g is not None:
            try: 
                q=g if hasattr(g,"numElements") else parse_generic_model_output_data(g)
                k=int(q.numElements)
                if k>best:
                    best=k; rg=np.array(q.z); rg=rg[rg>0]; out("lidar n",k,"range p5/p50/p95/max",np.round(np.percentile(rg,[5,50,95,100]),2))
            except Exception as e: err=repr(e)
    out("lidar points/frame",best)
    tl.stop(); out("DONE")
except Exception: traceback.print_exc(); out("FAILED")
app.close()
