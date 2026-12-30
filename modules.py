"""Declarative local packages. Installation stores a snapshot, never executes uploads."""
from pathlib import Path
import json, re, os, tempfile, csv, io
from collections import deque
from datetime import datetime, timezone
from extension import validate_package

ROOT=Path(__file__).resolve().parent
DEFAULT=('vision','follow','monitor')
NEEDS={'vision':'Camera · YOLO','follow':'Camera · LiDAR · Companion','monitor':'Simulated climate',
       'radar':'LiDAR','people':'Camera · YOLO','logger':'LiDAR · Simulated climate'}
def validate(m):
    if isinstance(m,dict) and 'api' in m:
        validate_package(m)
        return m
    if not isinstance(m,dict) or set(m)!={'id','name','version','description'}:
        raise ValueError('Invalid module fields')
    if not all(isinstance(v,str) and v.strip() for v in m.values()) or m['id'] not in NEEDS:
        raise ValueError('Unknown module engine')
    if not re.fullmatch(r'\d+\.\d+\.\d+',m['version']): raise ValueError('Invalid version')
    return m

class Library:
    def __init__(self,root=ROOT):
        self.path=root/'installed_modules.json'
        self.catalog={}
        for p in sorted((root/'catalog').glob('*.json')):
            m=validate(json.loads(p.read_text(encoding='utf-8-sig')))
            if m['id'] in self.catalog: raise ValueError('Duplicate module')
            self.catalog[m['id']]=m
        if self.path.exists():
            self.installed={m['id']:m for m in map(validate,json.loads(self.path.read_text(encoding='utf8')))}
        else:
            self.save({k:self.catalog[k] for k in DEFAULT})
    def save(self,items):
        fd,path=tempfile.mkstemp(dir=self.path.parent)
        try:
            with os.fdopen(fd,'w',encoding='utf8') as f:
                json.dump(list(items.values()),f,indent=2,ensure_ascii=False)
            os.replace(path,self.path)
        finally:
            Path(path).unlink(missing_ok=True)
        self.installed=items
    def change(self,key,op):
        if not isinstance(key,str):raise ValueError('Invalid module')
        entries=self.installed.copy()
        if op=='install' and key in self.catalog and key not in entries: entries[key]=self.catalog[key]
        elif op=='remove' and key in entries: del entries[key]
        else: raise ValueError('Module unavailable or already changed')
        self.save(entries)
    def import_file(self,m,commit=False):
        needs=validate_package(m)
        if len(json.dumps(m,ensure_ascii=False).encode())>32768:raise ValueError('Maximum package size is 32 KB')
        if len(self.installed)>=64:raise ValueError('Module limit reached')
        if m['id'] in self.installed or m['id'] in self.catalog:raise ValueError('ID already installed. Remove the existing copy first.')
        if m['name'].casefold() in {'standby','stop','modules'}|{v['name'].casefold() for v in (self.catalog|self.installed).values()}:
            raise ValueError('Choose a unique module name')
        if commit:self.save(self.installed|{m['id']:m})
        return dict(needs=' · '.join(needs),cards=len(m['cards']),rules=len(m['rules']))
    def custom(self,key):
        m=self.installed.get(key)
        return m if m and 'api' in m else None
    def listing(self):
        return [dict({f:v for f,v in m.items() if f not in ('cards','rules')},installed=k in self.installed,
                     needs=NEEDS[k] if k in NEEDS else ' · '.join(validate_package(m))) for k,m in (self.catalog|self.installed).items()]

class Instruments:
    def __init__(self):
        self.samples=deque(maxlen=3600)
        self.reset()
    def reset(self):
        self.peak=0
        self.scan=[]
        self.count=0
        self.sample_time=None
    def update(self,mode,boxes,telemetry,t):
        if mode=='people':
            self.count=len(boxes)
            self.peak=max(self.peak,self.count)
            return f'{self.count} people visible' if self.count!=1 else '1 person visible'
        if mode=='radar':
            self.scan=telemetry.get('scan',[])
            return 'Live front scan' if self.scan else 'Waiting for LiDAR'
        if mode in ('logger','monitor'):
            if self.sample_time is None or t-self.sample_time>=1:
                env=telemetry.get('weather') or {}
                self.samples.append((datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
                    telemetry.get('front'),env.get('temperature_C'),env.get('humidity_pct'),env.get('pm25_ug_m3'),
                    env.get('zone'),env.get('x_m'),env.get('y_m'),env.get('sim_s'),env.get('latitude'),env.get('longitude')))
                self.sample_time=t
            if mode=='logger':return 'Recording telemetry'
    def csv(self):
        stream=io.StringIO()
        writer=csv.writer(stream)
        writer.writerow(['time_utc','front_m','sim_temperature_C','sim_humidity_pct','sim_pm25_ug_m3','zone','x_m','y_m','sim_s','sim_latitude','sim_longitude'])
        writer.writerows(self.samples)
        return stream.getvalue().encode('utf8')

