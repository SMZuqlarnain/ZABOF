"""CPU-only stress test and off-route survey baselines. Run from repository root."""
from pathlib import Path
import tempfile, shutil, json
import numpy as np
from hub import Hub, Library
from navigation import clearance
from climate import sample

def interruptions(root):
    shutil.copytree('catalog',root/'catalog')
    h=Hub(Library(root))
    def act(op,**kw):return h.action(dict(op=op,**kw))
    token=act('pair',code=h.code)['token']
    def frame():
        h.state()
        return h.tick(np.full((480,640,3),128,np.uint8),[[220,40,380,270]],['person'],dict(front=3,weather={}))
    counts={}
    for i in range(120):
        mode=['vision','monitor','stop','remove'][i%4]
        act('beat',token=token)
        act('mode',mode='follow')
        frame()
        act('select',x=250,y=150)
        req=h.request
        act('approve',token=token,request=req)
        assert frame()['v']>0
        if mode=='remove':act('remove',id='follow')
        elif mode=='stop':act('stop')
        else:act('mode',mode=mode)
        assert not (h.target or h.confirmed or h.v or h.w or h.path)
        if mode=='remove':act('install',id='follow')
        act('mode',mode='follow')
        frame()
        act('select',x=250,y=150)
        try:act('approve',token=token,request=req)
        except ValueError:pass
        else:raise AssertionError('Stale authorization accepted')
        assert frame()['v']==0 and not h.confirmed
        counts[mode]=counts.get(mode,0)+1
    return counts

def survey(file):
    data=np.genfromtxt(file,delimiter=',',names=True)
    a=data[::10]
    xy=np.c_[a['x'],a['y']]
    g=np.array([(x,y) for y in np.arange(-4.8,4.81,.2) for x in np.arange(-6.6,6.61,.2) if clearance((x,y),False)>=.42])
    dist=np.linalg.norm(g[:,None]-xy,axis=2)
    mask=dist.min(1)>.25
    g,dist=g[mask],dist[mask]
    keys=['temperature_C','humidity_pct','pm25_ug_m3']
    truth=np.array([[sample(x,y,data['t'][-1])[k] for k in keys] for x,y in g])
    obs=np.column_stack([a[k] for k in keys])
    w=1/dist**2
    # Fixed 1 m bandwidth selected for this exploratory comparison.
    k=np.exp(-dist**2/2)
    pred=dict(mean=obs.mean(0),nearest=obs[dist.argmin(1)],
              gaussian=k@obs/k.sum(1,keepdims=True),idw=w@obs/w.sum(1,keepdims=True))
    return {m:np.sqrt(np.mean((v-truth)**2,axis=0)) for m,v in pred.items()}

if __name__=='__main__':
    if not __debug__:raise RuntimeError('Run with assertions enabled')
    with tempfile.TemporaryDirectory() as d:counts=interruptions(Path(d))
    scores=[survey(f) for f in sorted((Path(__file__).resolve().parents[1]/'evidence/pilot').glob('survey-*.csv'))]
    assert len(scores)==2
    print(json.dumps(dict(interruptions=counts,mean_survey_rmse={m:np.mean([v[m] for v in scores],axis=0).round(4).tolist() for m in scores[0]}),indent=2))

