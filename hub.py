"""Loopback-only ZABOF operator and paired presence client. Simulation outputs only."""
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
from pathlib import Path
from time import monotonic as now
import threading,secrets,json,math,sys,os
import cv2,numpy as np

from navigation import gps,layout,route,steer,clearance
from modules import Library, Instruments
from extension import run,validate_package
ROOT=Path(__file__).resolve().parent
PORT=8765
secret=secrets.token_hex(24)
lock=threading.RLock()
def appearance(frame,b):
    x,y,r,t=b
    crop=frame[y+(t-y)//6:t-(t-y)//6,x+(r-x)//5:r-(r-x)//5]
    h=cv2.calcHist([cv2.cvtColor(crop,cv2.COLOR_BGR2HSV)],[0,1,2],None,[12,4,6],[0,180,0,256,0,256])
    return cv2.normalize(h,h,1,0,cv2.NORM_L1)
def center(b):return ((b[0]+b[2])/2,(b[1]+b[3])/2)
class Hub:
    def __init__(self,library=None):
        self.library=library or Library()
        self.tools=Instruments()
        self.panel=None
        self.mode='idle';self.code=f'{secrets.randbelow(1000000):06d}'
        self.client=None;self.beat=0;self.last=0;self.frame=b'';self.people=[]
        self.pos=None;self.yaw=0;self.destination=None;self.reset=0;self.barrier=False;self.front=None;self.weather=None;self.objects=[]
        self.operator=0;self.stop('Standby');self.attempts=[]
    def stop(self,msg):
        self.survey=False;self.path=[];self.destination=None
        self.v=self.w=0.;self.reason=msg;self.target=None;self.confirmed=False
    def switch(self,key):
        if not isinstance(key,str) or (key!='idle' and key not in self.library.installed):
            raise ValueError('Install this module first')
        self.stop('Standby' if key=='idle' else 'Mode changed')
        self.mode=key
        self.panel=None
        self.tools.reset()
        self.people=[];self.objects=[]
    def expire(self):
        if self.client and now()-self.beat>3:
            self.client=None;self.stop('Companion disconnected')
        if (self.target or self.path) and (now()-self.last>1.5 or now()-self.operator>4):
            self.stop('Camera or dashboard timed out')
    def action(self,d):
        self.expire()
        op=d['op']
        if op in ('preview','import'):
            return self.library.import_file(d['package'],op=='import')
        if op=='pair':
            self.attempts=[t for t in self.attempts if now()-t<30]
            if len(self.attempts)>=8:raise ValueError('Wait 30 seconds')
            self.attempts.append(now())
            if self.client or not secrets.compare_digest(d.get('code',''),self.code):raise ValueError('Invalid code or already paired')
            self.client=secrets.token_urlsafe(24);self.beat=now()
            self.code=f'{secrets.randbelow(1000000):06d}'
            return {'token':self.client}
        if op in ('beat','approve','pause','leave'):
            if not self.client or not secrets.compare_digest(d.get('token',''),self.client):raise ValueError('Pair again')
            self.beat=now()
            if op=='approve':
                if not self.target or d.get('request')!=self.request:raise ValueError('No matching request')
                self.confirmed=True
            if op in ('pause','leave'):self.stop('Companion stopped follow')
            if op=='leave':self.client=None
            return dict(request=self.request if self.target else None,confirmed=self.confirmed,reason=self.reason,mode=self.mode)
        if op in ('install','remove'):
            if op=='remove' and self.mode==d['id'] and self.mode!='idle':self.switch('idle')
            self.library.change(d['id'],op)
            return {}
        if op=='mode':
            self.switch(d['mode'])
        elif op=='select':
            if self.mode!='follow' or not self.client or now()-self.last>1:raise ValueError('Pair first and check the camera')
            hit=[p for p in self.people if p[0][0]<=d['x']<=p[0][2] and p[0][1]<=d['y']<=p[0][3]]
            if len(hit)!=1:raise ValueError('Select one visible person')
            self.stop('Confirm on companion');self.target=hit[0];self.request=secrets.token_hex(3)
        elif op=='stop':self.switch('idle')
        elif op=='unpair':self.client=None;self.stop('Unpaired')
        elif op in ('survey','navigate'):
            if not self.pos or now()-self.last>1.5:raise ValueError('Wait for the simulator position')
            if op=='survey' and self.survey:self.stop('Survey paused')
            else:
                if 'monitor' not in self.library.installed:raise ValueError('Install Environment first')
                destination=(4.6,0.) if op=='survey' else (float(d['x']),float(d['y']))
                self.stop('No route · choose another point')
                path=route(self.pos,destination,self.barrier)
                self.switch('monitor')
                self.survey=op=='survey'
                self.path=path;self.destination=destination;self.started=now()
                self.reason='Navigating'
        elif op=='cancel':self.stop('Navigation cancelled')
        elif op=='reset':self.reset+=1;self.stop('Scene reset')
        elif op=='barrier':self.stop('Map changed');self.barrier=not self.barrier
        else:raise ValueError('Unknown action')
        return {}
    def tick(self,frame,boxes,objects,telemetry):
        self.expire();self.last=now()
        self.front=telemetry['front'];self.weather=telemetry['weather'];self.objects=objects
        if 'yaw' in telemetry:
            self.pos=(self.weather['x_m'],self.weather['y_m'])
            self.yaw=telemetry['yaw']
            self.weather.update(gps(*self.pos))
        self.people=[(b,appearance(frame,b)) for b in boxes]
        self.v=self.w=0.
        chosen=None
        if self.target:
            old,signature=self.target
            matches=[]
            for b,h in self.people:
                dist=math.dist(center(old),center(b))
                diff=cv2.compareHist(signature,h,cv2.HISTCMP_BHATTACHARYYA)
                if dist<max(65,.32*(old[3]-old[1])) and diff<.57:matches.append(b)
            if len(matches)!=1:self.stop('Track lost or ambiguous • select again')
            else:
                chosen=matches[0];self.target=(chosen,signature)
                if not self.confirmed:self.reason='Confirm on companion'
                elif self.front is None or not math.isfinite(self.front) or self.front<.65:self.reason='LiDAR stop'
                else:
                    error=(320-center(chosen)[0])/320
                    height=chosen[3]-chosen[1]
                    self.w=max(-.55,min(.55,error*1.2))
                    self.v=0. if abs(error)>.42 else max(0.,min(.32,(340-height)*.0035))
                    self.reason='Following' if self.v else 'Holding distance'
        elif self.mode=='monitor':
            if self.reason=='Mode changed':self.reason='Environmental sampling'
            if self.path:
                if self.front is None or not math.isfinite(self.front):self.stop('Missing scan')
                elif now()-self.started>180:self.stop('Route timed out')
                elif clearance(self.pos,self.barrier)<.29:self.stop('Clearance stop')
                else:
                    self.v,self.w,self.reason=steer(self.pos,self.yaw,self.path,self.front)
                    if self.reason=='Arrived':
                        self.reason='Survey complete' if self.survey else 'Arrived'
                        self.path=[];self.survey=False
                    elif self.reason=='LiDAR stop':self.stop(self.reason)
        elif self.mode=='vision':self.reason='Object detection'
        elif self.mode=='follow' and self.reason=='Mode changed':self.reason='Select a person'
        reading=self.tools.update(self.mode,boxes,telemetry,self.last)
        if reading:self.reason=reading
        custom=self.library.custom(self.mode)
        if custom:
            self.panel=run(custom,telemetry,boxes,objects)
            self.reason=self.panel['message']
        for i,(x,y,r,t) in enumerate(boxes):
            color=(89,226,153) if [x,y,r,t]==chosen else (50,197,255)
            cv2.rectangle(frame,(x,y),(r,t),color,2)
            cv2.putText(frame,'Person '+str(i+1),(x,max(20,y-6)),cv2.FONT_HERSHEY_SIMPLEX,.55,color,2)
        self.frame=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,86])[1].tobytes()
        return dict(v=self.v,w=self.w,navigation=bool(self.path),reset=self.reset,barrier=self.barrier,show_people=self.mode in ('follow','people','vision') or bool(custom and 'YOLO' in validate_package(custom)),active=now()-self.operator<6 and self.mode!='idle')
    def state(self):
        self.expire();self.operator=now()
        return dict(mode=self.mode,reason=self.reason,online=now()-self.last<1.5,paired=bool(self.client),
            code=None if self.client else self.code,request=self.request if self.target else None,
            speed=self.v,turn=self.w,front=self.front,weather=self.weather,objects=self.objects,
            barrier=self.barrier,confirmed=self.confirmed,seq=self.last,
            modules=self.library.listing(),peak=self.tools.peak,count=self.tools.count,
            position=self.pos,yaw=self.yaw,obstacles=layout(self.barrier),route=self.path,destination=self.destination,samples=len(self.tools.samples),scan=self.tools.scan,panel=self.panel,survey=self.survey)
hub=Hub()
class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def send(self,value,status=200,mime='application/json'):
        if not isinstance(value,bytes):value=json.dumps(value).encode()
        self.send_response(status);self.send_header('Content-Type',mime)
        self.send_header('Cache-Control','no-store');self.send_header('X-Frame-Options','DENY')
        self.send_header('Content-Length',str(len(value)));self.end_headers()
        try:self.wfile.write(value)
        except OSError:pass
    def local(self):
        return self.headers.get('Host') in ('127.0.0.1:8765','localhost:8765')
    def do_GET(self):
        if not self.local():return self.send({},403)
        path=self.path.split('?')[0]
        if path in ('/Clearance.zabof','/DEVELOPERS.md'):
            return self.send((ROOT/path[1:]).read_bytes(),200,'text/plain; charset=utf-8')
        if path in ('/','/phone','/modules'):return self.send((ROOT/'control.html').read_bytes(),200,'text/html; charset=utf-8')
        with lock:
            if path=='/telemetry.csv':data,mime=hub.tools.csv(),'text/csv; charset=utf-8'
            elif path=='/state':data,mime=hub.state(),'application/json'
            elif path=='/camera':data,mime=hub.frame,'image/jpeg'
            else:data=None
        if data is not None:return self.send(data,200,mime)
        self.send({},404)
    def do_POST(self):
        if not self.local():return self.send({},403)
        try:
            length=int(self.headers['Content-Length'])
            if not 0<length<1500000:raise ValueError('Invalid length')
            if self.path=='/sim' and secrets.compare_digest(self.headers.get('X-Sim',''),secret):
                frame=cv2.imdecode(np.frombuffer(self.rfile.read(length),np.uint8),cv2.IMREAD_COLOR)
                assert frame.shape==(480,640,3)
                boxes=[];objects=[]
                mode=hub.mode
                custom=hub.library.custom(mode)
                if model is not None and (mode in ('vision','follow','people') or (custom and 'YOLO' in validate_package(custom))):
                    result=model.predict(frame,imgsz=416,conf=.32,verbose=False,device=0)[0]
                    for x,y,r,t,score,k in result.boxes.data.cpu().tolist():
                        objects.append(result.names[int(k)])
                        if k==0 and r-x>14 and t-y>32:boxes.append([int(x),int(y),int(r),int(t)])
                with lock:
                    if hub.mode!=mode:boxes=[];objects=[]
                    reply=hub.tick(frame,boxes,objects,json.loads(self.headers['X-State']))
                return self.send(reply)
            if self.path!='/action' or self.headers.get('Origin')!='http://'+self.headers['Host'] or self.headers.get_content_type()!='application/json':return self.send({},403)
            if length>65536:raise ValueError('Request too large')
            d=json.loads(self.rfile.read(length))
            with lock:reply=hub.action(d)
            self.send(reply)
        except OSError:self.send({'error':'Could not save installed modules. Check disk access.'},500)
        except (ValueError,KeyError,TypeError,AssertionError,RecursionError) as e:self.send({'error':str(e)},400)
if __name__=='__main__':
    model=None
    if '--vision' in sys.argv:
        if not (ROOT/'yolo11n.pt').is_file():raise SystemExit('Provide local weights first')
        from ultralytics import YOLO
        model=YOLO(str(ROOT/'yolo11n.pt'))
        model.predict(np.zeros((480,640,3),np.uint8),imgsz=416,device=0,verbose=False)
    server=ThreadingHTTPServer(('127.0.0.1',PORT),Handler)
    (ROOT/'.simkey').write_text(secret)
    print('ZABOF ready at http://127.0.0.1:8765',flush=True)
    server.serve_forever()


