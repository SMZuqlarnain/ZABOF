"""Isaac benchmark entry point. Loaded after the normal bridge sensor warm-up."""
import os, json, time, math, csv, random
from pathlib import Path
from multiprocessing.connection import Client
import numpy as np
import cv2
from lab import wheels
from navigation import route, steer, clearance, safe
from climate import sample

def evaluate(sim,art,ids,p0,q0,laser,laser_path,rgb_sensor,actors,stage,barrier,cap):
    out=Path(os.environ['ZABOF_RESULTS'])
    jobs=json.loads((out/'jobs.json').read_text())
    pipe=Client(os.environ['ZABOF_PIPE'],family='AF_PIPE',authkey=bytes.fromhex(os.environ['ZABOF_KEY']))
    def drive(v=0.,w=0.):
        art.set_joint_velocity_targets(np.array([wheels(v,w)*2],dtype='f'),joint_indices=ids)
    def gate(x,y):
        for prim in (barrier,cap):
            a=prim.GetAttribute('xformOp:translate')
            a.Set((x,y,a.Get()[2]))
    for job in jobs:
        name=job['id']
        result=out/(name+'.json')
        if result.exists():continue
        if (out/'STOP').exists():break
        print('START',name,flush=True)
        kind=job['suite']
        follow=kind=='follow'
        rng=random.Random(job['seed'])
        start,goal=job['start'],job['goal']
        moving=kind=='dynamic'
        noisy=job['variant']=='noisy'
        for j,k in enumerate((510,536)):
            stage.GetPrimAtPath('/World/Actor'+str(k)).GetAttribute('visibility').Set('inherited' if follow and j==0 else 'invisible')
        gate(6.4,0)
        if follow:
            actors[0].Set((start[0]+2.1,start[1]+.24*math.sin(job['phase']),.01))
        p=p0.copy()
        p[0,:2]=start
        drive()
        art.set_world_poses(p,q0.copy())
        art.set_velocities(np.zeros((1,6),dtype='f'))
        art.set_joint_velocities(np.zeros((1,4),dtype='f'))
        art.set_joint_positions(np.zeros((1,4),dtype='f'))
        for _ in range(12):sim.step(render=True)
        stats=dict(expanded=0)
        safe.cache_clear()
        before=time.perf_counter()
        path=[] if follow else route(start,goal,False,job['planner'],stats)
        stats.update(plan_ms=(time.perf_counter()-before)*1000 if not follow else None,waypoints=path.copy())
        last=None
        length=0.
        minimum=100.
        seen=tracked=0
        begin=time.perf_counter()
        status='timeout'
        with (out/(name+'.csv')).open('w',newline='') as f:
            log=csv.writer(f)
            log.writerow('t,x,y,yaw,front,reference_front,v,w,clearance,temperature_C,humidity_pct,pm25_ug_m3,gate_y,actor_x,actor_y,tracked'.split(','))
            for tick in range(81 if follow else 451):
                t=tick/10
                gy=ax=ay=None
                if moving:
                    gy=max(0.,1.25-job['speed']*t)
                    gate(-2.65,gy)
                if follow:
                    ax=start[0]+2.1+job['speed']*t
                    ay=start[1]+.24*math.sin(t+job['phase'])
                    actors[0].Set((ax,ay,.01))
                for j in range(6):
                    sim.step(render=(j==5 or (follow and j==4)))
                pos,q=art.get_world_poses()
                xy=tuple(map(float,pos[0,:2]))
                a,b,c,d=map(float,q[0])
                yaw=math.atan2(2*(a*d+b*c),1-2*(c*c+d*d))
                if not all(map(math.isfinite,(*xy,yaw))):raise RuntimeError('invalid pose')
                if last:length+=math.dist(xy,last)
                elif math.dist(xy,start)>.03:raise RuntimeError(('reset',xy,start))
                last=xy
                clear=clearance(xy,False)
                if moving:clear=min(clear,math.hypot(max(0,abs(xy[0]+2.65)-.275),max(0,abs(xy[1]-gy)-.6)))
                minimum=min(clear,minimum)
                env=sample(*xy,t)
                cloud=np.array(laser.get_point_cloud_data(laser_path)).reshape(-1,3)
                x,y=cloud[:,:2].T
                valid=len(x)==360 and np.isfinite(cloud).all() and np.any(x>.025)
                ref=float(np.min(x[(x>.005)&(np.abs(y)<.28)],initial=6)) if valid else None
                front=ref
                if noisy and valid:
                    front=None if rng.random()<.005 else max(0.,ref+rng.gauss(0,.035))
                v=w=0.
                lock=False
                if clear<.29:status='clearance'
                elif front is None:status='dropout' if valid else 'invalid_scan'
                elif follow:
                    frame=cv2.cvtColor(rgb_sensor.get_data(),cv2.COLOR_RGBA2BGR)
                    pipe.send_bytes(json.dumps([name,tick,front]).encode())
                    pipe.send_bytes(cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,92])[1].tobytes())
                    if not pipe.poll(60):raise TimeoutError('YOLO worker')
                    v,w,det,lock=json.loads(pipe.recv_bytes())
                    seen+=det
                    tracked+=lock
                    if front<.65:v=w=0.
                    if tick==80:status='tracked' if tracked>=65 and length>=.25 else 'follow_failed'
                else:
                    v,w,reason=steer(xy,yaw,path,front)
                    if reason in ('Arrived','LiDAR stop'):status=reason
                log.writerow([t,*xy,yaw,front,ref,v,w,clear,env['temperature_C'],env['humidity_pct'],env['pm25_ug_m3'],gy,ax,ay,int(lock)])
                if status!='timeout':break
                drive(v,w)
        drive()
        for _ in range(6):sim.step(render=False)
        success=status==('tracked' if follow else 'LiDAR stop' if moving else 'Arrived')
        stats.update(job,status=status,success=success,length_m=length,min_center_m=minimum,
                     error_m=None if follow else math.dist(xy,goal),sim_s=t,wall_s=time.perf_counter()-begin,
                     detections=seen,tracked=tracked,steps=tick+1)
        tmp=result.with_suffix('.tmp')
        tmp.write_text(json.dumps(stats,allow_nan=False))
        tmp.replace(result)
        print('RESULT',name,status,round(length,3),flush=True)
    pipe.close()
    (out/'finished').write_text('done')

