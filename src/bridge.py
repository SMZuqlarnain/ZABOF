"""Isaac Sim physical wheel rollout with RGB and PhysX LiDAR."""
from lab import *
import sys
case='block'
headless=True
from isaacsim import SimulationApp
app=SimulationApp({'headless':headless,'hide_ui':True,'width':960,'height':540,'window_width':1280,'window_height':760,'multi_gpu':False,'active_gpu':0,'physics_gpu':0,'extra_args':['--/app/vulkan=false','--/app/asyncRendering=false','--/tasking/plugin/threadCount=6','--/renderer/asyncRendering=false']})
from isaacsim.core.api import SimulationContext
from isaacsim.core.utils.stage import open_stage
from isaacsim.core.prims import Articulation
from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
from pxr import Gf
import time
import omni.usd
from pxr import UsdPhysics,UsdGeom
import numpy as np
import omni.replicator.core as rep
from isaacsim.sensors.physx import _range_sensor
import omni.kit.commands

import cv2
from climate import sample
open_stage(str(ROOT/'Warehouse.usda'))
stage=omni.usd.get_context().get_stage()
robot=stage.GetPrimAtPath('/World/Robot')
robot.GetAttribute('xformOp:translate').Set((-4,LANES[case],.003))
marker=stage.GetPrimAtPath('/World/Target')
move=marker.GetAttribute('xformOp:translate')
show=UsdGeom.Imageable(marker).GetVisibilityAttr()

sim=SimulationContext(physics_dt=1/60,rendering_dt=1/60)
# Front bumper mount so the scan passes below the top of the 20 cm barrier.
path='/World/Robot/Base'
ok,lidar=omni.kit.commands.execute('RangeSensorCreateLidar',path='/Laser',parent=path,
    min_range=.025,max_range=6.,draw_points=False,draw_lines=False,
    horizontal_fov=180.,vertical_fov=1.,horizontal_resolution=.5,vertical_resolution=1.,
    rotation_rate=0.,high_lod=False,yaw_offset=0.)
assert ok
laser_path=str(lidar.GetPath())
lidar.GetPrim().GetAttribute('xformOp:translate').Set(Gf.Vec3d(.195,0,.02))
laser=_range_sensor.acquire_lidar_sensor_interface()
camera=UsdGeom.Camera(stage.GetPrimAtPath(path+'/Camera'))
fx=640*camera.GetFocalLengthAttr().Get()/camera.GetHorizontalApertureAttr().Get()
product=rep.create.render_product(path+'/Camera',(640,480))
rgb_sensor=rep.AnnotatorRegistry.get_annotator('rgb')
rgb_sensor.attach([product])
film='--film' in sys.argv
if film:
    folder=ROOT/'footage'
    folder.mkdir(exist_ok=True)
    cinema=UsdGeom.Camera.Define(stage,'/World/Showcase')
    cinema.CreateFocalLengthAttr(16.)
    cinema.CreateClippingRangeAttr((.02,100))
    view=cinema.AddTransformOp()
    def point(x,y):
        view.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(x-1.33,y-1.08,1.03),
            Gf.Vec3d(x+.96,y+.06,.37),Gf.Vec3d(0,0,1)).GetInverse())
    point(-4,0)
    wide=rep.create.render_product('/World/Showcase',(1280,720))
    movie=rep.AnnotatorRegistry.get_annotator('rgb')
    movie.attach([wide])
    index=0
    def record():
        global index
        img=movie.get_data()
        if img is not None and img.shape[:2]==(720,1280) and index<1500:
            cv2.imwrite(str(folder/f'f{index:04}.jpg'),cv2.cvtColor(img,cv2.COLOR_RGBA2BGR),[cv2.IMWRITE_JPEG_QUALITY,95])
            index+=1
barrier=stage.GetPrimAtPath('/World/Walls/B6')
cap=stage.GetPrimAtPath('/World/Walls/Cap6')

import http.client
from pxr import Vt
show.Set('invisible')
def actor(key,y):
    # Flat, photo-textured stand-ins in the 3D scene. No ground-truth inputs to YOLO.
    info=json.loads((ROOT/'actors.json').read_text())[str(key)]
    im=cv2.imread(str(ROOT/f'coco128/images/train2017/{key:012}.jpg'))
    mask=np.zeros(im.shape[:2],np.uint8)
    cv2.fillPoly(mask,[np.array(s,np.int32).reshape(-1,2) for s in info['segmentation']],255)
    x,z,w,h=map(int,info['bbox'])
    img=im[z:z+h,x:x+w,::-1]
    yy,xx=np.where(mask[z:z+h,x:x+w]>0)
    unit=1.5/h
    points=[]
    for a,b in [(0,0),(0,1),(1,1),(1,0)]:
        points.append(np.stack([xx*0,(w/2-xx-a)*unit,(h-yy-b)*unit],1))
    pts=np.stack(points,axis=1).reshape(-1,3).astype('f')
    mesh=UsdGeom.Mesh.Define(stage,'/World/Actor'+str(key))
    mesh.CreateSubdivisionSchemeAttr('none')
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(xx),4,'i')))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.arange(len(pts),dtype='i')))
    col=mesh.CreateDisplayColorPrimvar(UsdGeom.Tokens.uniform)
    col.Set(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray((img[yy,xx]/255.)**2.2,dtype='f')))
    op=mesh.AddTranslateOp()
    op.Set((-1.1,y,.01))
    return op
if (ROOT/'actors.json').exists():
    actors=[actor(510,.58),actor(536,-.58)]
else:
    actors=[UsdGeom.Xform.Define(stage,'/World/Actor'+str(k)).AddTranslateOp() for k in (510,536)]
camera.GetPrim().GetAttribute('xformOp:transform').Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(.17,0,.145),Gf.Vec3d(1.17,0,.35),Gf.Vec3d(0,0,1)).GetInverse())
def obstacle(on):
    for prim in [barrier,cap]:
        a=prim.GetAttribute('xformOp:translate')
        a.Set((-2.65 if on else 6.4,0,a.Get()[2]))
obstacle(False)
sim.initialize_physics()
art=Articulation('/World/Robot')
art.initialize()
sim.play()
ids=[art.get_dof_index('J'+n) for n in ('FL','FR','RL','RR')]
p0,q0=art.get_world_poses()
p0,q0=p0.copy(),q0.copy()
for _ in range(12):sim.step(render=True)
if '--benchmark' in sys.argv:
    from experiment import evaluate
    try:
        evaluate(sim,art,ids,p0,q0,laser,laser_path,rgb_sensor,actors,stage,barrier,cap)
    except Exception:
        import traceback
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        app.close()
        raise
    sim.stop()
    app.close()
    sys.exit(0)
epoch=0;blocked=False;travel=0;count=0;moving=False
key=(ROOT/'.simkey').read_text()
while app.is_running():
    tick=time.monotonic()
    recording=film and (folder/'record').exists()
    for j,op in enumerate(actors):
        op.Set((-1.1+travel,(.58 if j==0 else -.58)+.14*sin(travel*2),.01))
    for _ in range(2):
        if moving:sim.step(render=True)
        else:sim.render()
    if recording:record()
    cloud=np.array(laser.get_point_cloud_data(laser_path)).reshape(-1,3)
    x,y=cloud[:,:2].T
    front=float(np.min(x[(x>.005)&(np.abs(y)<.28)],initial=6)) if len(x)==360 and np.isfinite(cloud).all() and np.any(x>.025) else None
    image=rgb_sensor.get_data()
    pos,q=art.get_world_poses()
    a,b,c,d=map(float,q[0])
    yaw=atan2(2*(a*d+b*c),1-2*(c*c+d*d))
    scan=np.round(cloud[::4,:2].astype(float),3).tolist() if front is not None else []
    info=dict(front=front,weather=sample(float(pos[0,0]),float(pos[0,1]),count/10),scan=scan,yaw=yaw)
    jpg=cv2.imencode('.jpg',cv2.cvtColor(image,cv2.COLOR_RGBA2BGR),[cv2.IMWRITE_JPEG_QUALITY,92])[1].tobytes()
    conn=http.client.HTTPConnection('127.0.0.1',8765,timeout=10)
    try:
        conn.request('POST','/sim',jpg,{'X-Sim':key,'X-State':json.dumps(info)})
        reply=json.loads(conn.getresponse().read())
        v,w=reply['v'],reply['w']
    except TimeoutError:
        art.set_joint_velocity_targets(np.zeros((1,4),dtype='f'),joint_indices=ids)
        moving=False
        continue
    except Exception as exc:
        print(exc,flush=True)
        break
    finally:conn.close()
    for k in (510,536):
        stage.GetPrimAtPath('/World/Actor'+str(k)).GetAttribute('visibility').Set('inherited' if reply.get('show_people') else 'invisible')
    if count==18:
        cv2.imwrite(str(ROOT/'Warehouse-view.jpg'),cv2.cvtColor(image,cv2.COLOR_RGBA2BGR))
    if epoch!=reply['reset']:
        epoch=reply['reset'];travel=0;moving=True
        art.set_world_poses(p0.copy(),q0.copy())
        art.set_velocities(np.zeros((1,6),dtype='f'))
        art.set_joint_velocities(np.zeros((1,4),dtype='f'))
        v=w=0
    if blocked!=reply['barrier']:
        blocked=reply['barrier'];obstacle(blocked);v=w=0;moving=True
    if front is None or time.monotonic()-tick>.6:v=w=0
    elif reply.get('navigation'):
        if front<.16:v=0
    elif front<.65:v=w=0
    if v>0:travel=min(3.,travel+.014)
    art.set_joint_velocity_targets(np.array([wheels(v,w)*2],dtype='f'),joint_indices=ids)
    if film:point(float(pos[0,0]),float(pos[0,1]))
    if moving or v or w:
        for j in range(4):
            sim.step(render=recording and j%2==1)
            if recording and j%2==1:record()
    moving=bool(v or w)
    if count%25==0:print('pose',pos[0],'command',v,w,'front',front,flush=True)
    count+=1
    time.sleep(max(0,(.10 if reply['active'] else .65)-(time.monotonic()-tick)))
sim.stop()
app.close()


