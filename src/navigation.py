"""Warehouse navigation in local metres. Geographic coordinates are illustrative."""
from math import *
from heapq import heappush,heappop
from functools import lru_cache
ORIGIN=(37.0,127.0)
CRATES=[(-1.4,.28,.64,.60),(.9,-.82,.72,.54),(3.85,.82,.52,.58),(4.85,-.9,.65,.6)]
def gps(x,y):
    return dict(latitude=round(ORIGIN[0]+degrees(y/6378137),8),
                longitude=round(ORIGIN[1]+degrees(x/(6378137*cos(radians(ORIGIN[0])))),8))
@lru_cache(None)
def layout(barrier):
    boxes=[(*r,'crate') for r in CRATES]+[(-2.65 if barrier else 6.4,0,.55,1.2,'barrier')]
    for side in [-1,1]:
        for y in (1.86,4.37):
            for x in (-3.775,2.075): boxes.append((x,side*y,2.4,1.15,'rack'))
        boxes.extend([(-5.8,side*2.55,1.1,2.5,'cold'),(-.83,side*2.6,2.35,1,'bench'),
                      (5.3,side*2.1,2.52,.86,'dock')])
        for y in (-5.05,-1.95,-1.55,1.55,1.95,5.05):boxes.append((6.88*side,y,.16,.16,'post'))
    return boxes
def clearance(p,barrier):
    x,y=p
    return min(7.2-abs(x),5.14-abs(y),*(hypot(max(0,abs(x-X)-w/2),max(0,abs(y-Y)-h/2)) for X,Y,w,h,_ in layout(barrier)))
@lru_cache(maxsize=40000)
def safe(i,j,b):
    return clearance((i/10,j/10),b)>=.413
def route(start,end,b,algorithm='astar',stats=None):
    if algorithm not in ('astar','dijkstra'):raise ValueError('Unknown planner')
    if not all(isfinite(v) for v in end) or clearance(end,b)<.42:
        raise ValueError('Choose open floor at least 42 cm from obstacles.')
    src,dst=[tuple(round(v*10) for v in p) for p in (start,end)]
    if not safe(*dst,b):raise ValueError('Select a point farther from the edge.')
    q=[(0,0,src)];cost={src:0};prev={}
    while q:
        _,g,p=heappop(q)
        if g!=cost[p]:continue
        if stats is not None:stats['expanded']+=1
        if p==dst:break
        for i,j in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,-1),(1,-1),(-1,1)):
            n=(p[0]+i,p[1]+j)
            val=g+hypot(i,j)
            if val>=cost.get(n,inf) or not safe(*n,b):continue
            if i*j and not (safe(p[0]+i,p[1],b) and safe(p[0],p[1]+j,b)):continue
            cost[n]=val;prev[n]=p;heappush(q,(val+(dist(n,dst) if algorithm=='astar' else 0),val,n))
    else:raise ValueError('No clear route. Select another point or reset the scene.')
    path=[end]
    while p!=src:
        p=prev[p]
        if p!=src:path.append((p[0]/10,p[1]/10))
    path.append(start)
    def clear(a,z):
        count=max(1,ceil(dist(a,z)/.05))
        return all(clearance((a[0]+(z[0]-a[0])*t/count,a[1]+(z[1]-a[1])*t/count),b)>=.407 for t in range(1,count))
    result=[]
    while len(path)>1:
        a=path.pop()
        k=next((i for i,v in enumerate(path) if clear(a,v)),len(path)-1)
        path=path[:k+1];result.append(path[-1])
    return result
def steer(pos,yaw,path,front):
    while len(path)>1 and dist(pos,path[0])<.095:path.pop(0)
    d=dist(pos,path[0])
    if d<.11 and len(path)==1:return 0.,0.,'Arrived'
    angle=atan2(path[0][1]-pos[1],path[0][0]-pos[0])-yaw
    e=atan2(sin(angle),cos(angle))
    w=max(-2.4,min(2.4,5*e))
    if abs(e)>.14:return 0.,w,'Turning'
    if front<.16:return 0.,0.,'LiDAR stop'
    return min(.45,max(.085,d*1.25)),w,'Navigating'
