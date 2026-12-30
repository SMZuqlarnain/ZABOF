"""Reproducible paired mission schedule, GPU worker, checkpointing and telemetry."""
import argparse, csv, json, os, random, secrets, shutil, subprocess, sys, tempfile, threading, time
from pathlib import Path
from multiprocessing.connection import Listener
import hashlib, platform, psutil
from navigation import route
ROOT=Path(__file__).resolve().parent
os.chdir(ROOT)
counts={'navigation':250,'pallet':250,'dynamic':200,'survey':100,'noise':150,'follow':200,'switch':1000}
def schedule(full,seed,suites):
    for i,(suite,count) in enumerate(counts.items()):
        if suite not in suites or suite=='switch':continue
        for j in range(count if full else 2):
            key=seed+i*10000+j
            r=random.Random(key)
            start=[r.uniform(-4.65,-3.55),r.uniform(-.3,.3)]
            goal=[r.uniform(3.1,4.95),r.uniform(-.12,.05)]
            variants=['astar']
            speed=r.uniform(.65,1.2)
            if suite=='navigation':
                goal=[r.uniform(1.8,3.05),r.uniform(-.38,.38)]
                if j%2:start,goal=goal,start
                variants=['astar','dijkstra']
            if suite=='pallet':
                start=[r.uniform(-3.6,-2.55),r.uniform(-.13,.4)]
                goal=[r.uniform(-.46,.1),r.uniform(.02,.53)]
                variants=['astar','dijkstra']
            if suite=='dynamic':
                start=[r.uniform(-4.4,-3.9),0.]
                goal=[-2.15,-.25]
            if suite=='noise':variants=['clean','noisy']
            if suite=='follow':
                start=[r.uniform(-4.9,-4.35),r.uniform(-.15,.15)]
                speed=r.uniform(.09,.19)
            phase=r.uniform(0,6.283)
            if suite!='follow':route(start,goal,False)
            r.shuffle(variants)
            for variant in variants:
                yield dict(id=f'{suite}-{key}-{variant}',suite=suite,seed=key,variant=variant,
                    start=start,goal=goal,planner='dijkstra' if variant=='dijkstra' else 'astar',speed=speed,phase=phase)

def worker(listener,out,n):
    import numpy as np, cv2
    from hub import Hub,Library,center
    with tempfile.TemporaryDirectory() as folder:
        tmp=Path(folder)
        shutil.copytree('catalog',tmp/'catalog')
        h=Hub(Library(tmp))
        if n and not (out/'switch.csv').exists():
            with (out/'switch.tmp').open('w',newline='') as f:
                log=csv.writer(f)
                log.writerow(['trial','source','destination','latency_ms','cleared'])
                rng=random.Random(191)
                for i in range(n):
                    old=h.mode
                    mode=rng.choice([m for m in ('vision','monitor','follow') if m!=old])
                    h.v,h.w,h.path,h.confirmed=.2,.3,[(1.,0.)],True
                    tic=time.perf_counter_ns()
                    h.action(dict(op='mode',mode=mode))
                    ms=(time.perf_counter_ns()-tic)/1e6
                    log.writerow([i,old,mode,ms,int(h.mode==mode and not (h.v or h.w or h.path or h.confirmed))])
            (out/'switch.tmp').replace(out/'switch.csv')
        if not listener:return
        model=None
        with listener.accept() as conn:
            while True:
                try:name,tick,front=json.loads(conn.recv_bytes())
                except EOFError:break
                frame=cv2.imdecode(np.frombuffer(conn.recv_bytes(),np.uint8),1)
                if model is None:
                    from ultralytics import YOLO
                    model=YOLO('yolo11n.pt')
                if tick==0:
                    h=Hub(Library(tmp))
                    h.switch('follow')
                    token=h.action(dict(op='pair',code=h.code))['token']
                    selected=False
                res=model.predict(frame,imgsz=416,conf=.32,device=0,verbose=False)[0]
                boxes=[[int(x),int(y),int(r),int(t)] for x,y,r,t,s,k in res.boxes.data.cpu().tolist() if k==0 and r-x>14 and t-y>32]
                h.action(dict(op='beat',token=token))
                h.state()
                cmd=h.tick(frame,boxes,[],dict(front=front,weather={}))
                if not selected and len(boxes)==1:
                    x,y=center(boxes[0])
                    h.action(dict(op='select',x=x,y=y))
                    h.action(dict(op='approve',token=token,request=h.request))
                    selected=True
                with (out/(name+'.tracking.jsonl')).open('w' if tick==0 else 'a') as f:
                    print(json.dumps(dict(tick=tick,boxes=boxes,reason=h.reason,confirmed=h.confirmed)),file=f)
                conn.send_bytes(json.dumps([cmd['v'],cmd['w'],bool(boxes),bool(h.confirmed)]).encode())

def monitor(out,stop):
    with (out/'resources.csv').open('a',newline='') as f:
        log=csv.writer(f)
        if not f.tell():log.writerow(['unix_s','cpu_pct','ram_pct','gpu_pct','vram_MiB','gpu_W'])
        psutil.cpu_percent()
        while not stop.wait(1):
            gpu=subprocess.check_output(['nvidia-smi','-i','0','--query-gpu=utilization.gpu,memory.used,power.draw','--format=csv,noheader,nounits'],text=True)
            log.writerow([time.time(),psutil.cpu_percent(),psutil.virtual_memory().percent,*gpu.strip().split(',')])
            f.flush()

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('name',type=str)
    ap.add_argument('--full',action='store_true')
    ap.add_argument('--seed',type=int,default=41000)
    ap.add_argument('--suites',nargs='+',choices=counts,default=list(counts))
    ap.add_argument('--plan',action='store_true')
    ap.add_argument('--report',action='store_true')
    args=ap.parse_args()
    if not args.name.isidentifier():ap.error('Use letters, digits and underscores')
    out=ROOT/'research'/args.name
    if args.report:
        from figures import report
        return report(out)
    jobs=list(schedule(args.full,args.seed,args.suites))
    n=(1000 if args.full else 50) if 'switch' in args.suites else 0
    print(len(jobs),'missions and',n,'switches')
    if args.plan:return
    out.mkdir(parents=True,exist_ok=True)
    files=['benchmark.py','experiment.py','bridge.py','hub.py','modules.py','climate.py','navigation.py','lab.py','Warehouse.usda']
    if 'follow' in args.suites:
        files+=['yolo11n.pt','actors.json']+[f'coco128/images/train2017/{k:012}.jpg' for k in (510,536)]
        if not all(Path(f).is_file() for f in files):raise SystemExit('Missing follow assets. See README or select non-vision suites.')
    meta=dict(switches=n,seed=args.seed,full=args.full,python=sys.version,os=platform.platform(),
        gpu=subprocess.check_output(['nvidia-smi','--query-gpu=name,driver_version','--format=csv'],text=True),
        sha256={f:hashlib.sha256(Path(f).read_bytes()).hexdigest() for f in files})
    for file,value in [('manifest.json',meta),('jobs.json',jobs)]:
        p=out/file
        if p.exists() and json.loads(p.read_text())!=value:raise SystemExit('Different configuration. Use a fresh run name.')
        if not p.exists():p.write_text(json.dumps(value,indent=2))
    (out/'source').mkdir(exist_ok=True)
    for f in files+['figures.py','extension.py']:
        if f.endswith('.py') and not (out/'source'/f).exists():shutil.copy(f,out/'source'/f)
    if (out/'STOP').exists():raise SystemExit('Rename STOP to resume.')
    if any(not (out/(j['id']+'.json')).exists() for j in jobs):
        env=os.environ.copy()
        env.pop('PYTHONPATH',None)
        key=secrets.token_bytes(24)
        with Listener(family='AF_PIPE',authkey=key) as listener:
            env.update(ZABOF_PIPE=listener.address,ZABOF_KEY=key.hex(),ZABOF_RESULTS=str(out),
                       PYTHONUNBUFFERED='1')
            stop=threading.Event()
            threading.Thread(target=monitor,args=(out,stop),daemon=True).start()
            if n:worker(None,out,n)
            threading.Thread(target=worker,args=(listener,out,0),daemon=True).start()
            (out/'finished').unlink(missing_ok=True)
            with (out/'isaac.log').open('a') as log:
                code=subprocess.call([os.environ.get('ISAAC_PYTHON',r'C:\isaacsim\python.bat'),'bridge.py','--benchmark'],env=env,stdout=log,stderr=subprocess.STDOUT)
            stop.set()
            if code or not (out/'finished').exists():raise SystemExit('Check '+str(out/'isaac.log'))
            if not (out/'STOP').exists() and any(not (out/(j['id']+'.json')).exists() for j in jobs):
                raise SystemExit('Incomplete run. Check the Isaac log.')
    elif n:worker(None,out,n)
    from figures import report
    report(out)
if __name__=='__main__':main()


