"""Offline analysis of committed rollouts only."""
import csv,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from navigation import clearance, layout
from climate import sample
from collections import Counter

colors=['#006d77','#c35823','#405a92','#76658e']
fields=['temperature_C','humidity_pct','pm25_ug_m3']
labels=['Temperature (°C)','Relative humidity (%)','PM2.5 (µg/m³)']
def rows(p):
    with p.open() as f:return list(csv.DictReader(f))
def write(p,data):
    if not data:return
    with p.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]))
        w.writeheader()
        w.writerows(data)
def interval(x,n):
    z=1.959964
    p=x/n
    a=p+z*z/(2*n)
    b=z*(p*(1-p)/n+z*z/(4*n*n))**.5
    return [(a+i*b)/(1+z*z/n) for i in (-1,1)]
def report(out):
    jobs=json.loads((out/'jobs.json').read_text())
    meta=json.loads((out/'manifest.json').read_text())
    runs=[json.loads((out/(j['id']+'.json')).read_text()) for j in jobs if (out/(j['id']+'.json')).exists()]
    summary=dict(planned=len(jobs),completed=len(runs),groups=[],switches_planned=meta['switches'])
    plt.rcParams.update({'font.size':9,'axes.spines.top':False,'axes.spines.right':False,'axes.titlelocation':'left','axes.titleweight':'bold','text.color':'#183247','axes.labelcolor':'#183247','axes.prop_cycle':plt.cycler(color=colors)})
    def save(fig,key):
        for ext in ['png','pdf']:fig.savefig(out/(key+'.'+ext),dpi=220,bbox_inches='tight')
        plt.close(fig)
    def trace(r):return np.genfromtxt(out/(r['id']+'.csv'),delimiter=',',names=True,ndmin=1)
    write(out/'missions.csv',runs)
    for s,v in dict.fromkeys((r['suite'],r['variant']) for r in runs):
        group=[r for r in runs if (r['suite'],r['variant'])==(s,v)]
        ok=sum(r['success'] for r in group)
        lo,hi=interval(ok,len(group))
        g=dict(suite=s,variant=v,n=len(group),passed=ok,low95=lo,high95=hi,outcomes=dict(Counter(r['status'] for r in group)))
        for key in ['length_m','min_center_m','error_m','plan_ms','expanded','sim_s','wall_s']:
            vals=[r[key] for r in group if r[key]!=None and (key!='error_m' or r['status']=='Arrived')]
            if vals:g['median_'+key]=float(np.median(vals))
        summary['groups'].append(g)
    if runs:
        g=summary['groups']
        fig,ax=plt.subplots(figsize=(7,.43*len(g)+1))
        for i,row in enumerate(g):
            p=row['passed']/row['n']
            ax.plot([row['low95'],row['high95']],[i,i],lw=3,color='#adced0')
            ax.scatter(p,i,c=colors[0],zorder=3)
            ax.text(1.05,i,f"{row['passed']} / {row['n']}",va='center')
        ax.set(yticks=range(len(g)),yticklabels=['Follow  ·  YOLO' if r['suite']=='follow' else r['suite'].title()+'  ·  '+r['variant'].replace('astar','A*') for r in g],xlim=(-.03,1.27),xticks=np.arange(0,1.01,.2),xlabel='Fraction meeting each task criterion   (95% Wilson intervals)',title='Warehouse trials  /  '+out.name)
        ax.invert_yaxis()
        save(fig,'outcomes')
    pairs=[]
    for r in runs:
        if r['variant'] not in ('dijkstra','noisy'):continue
        ref=next((a for a in runs if a['seed']==r['seed'] and a['variant'] in ('astar','clean')),None)
        if ref:
            pairs.append(dict(suite=r['suite'],seed=r['seed'],contrast=r['variant']+' minus '+ref['variant'],
                delta_length_m=r['length_m']-ref['length_m'],delta_ms=r['plan_ms']-ref['plan_ms'],
                delta_expanded=r['expanded']-ref['expanded'],delta_success=int(r['success'])-int(ref['success'])))
    write(out/'paired.csv',pairs)
    nav=[r for r in runs if r['suite'] in ('navigation','pallet')]
    if nav:
        fig,(ax,b)=plt.subplots(2,1,figsize=(8,5),height_ratios=[1.3,1],layout='constrained')
        for x,y,w,h,k in layout(False):
            ax.add_patch(Rectangle((x-w/2,y-h/2),w,h,color='#e8a86e' if k=='crate' else '#d3dde4'))
        for i,s in enumerate(('navigation','pallet')):
            for j,r in enumerate([r for r in nav if r['planner']=='astar' and r['suite']==s][:8]):
                a=trace(r)
                ax.plot(a['x'],a['y'],color=colors[i*2],label=s.title() if not j else None)
                ax.scatter(*r['goal'],marker='x',c=colors[i*2])
        ax.set(xlim=(-5.4,4.5),ylim=(-1.75,1.75),aspect='equal',xlabel='East (m)',ylabel='North (m)',title='A   Recorded A* trajectories and targets (×)')
        if ax.lines:ax.legend(ncol=2,fontsize=8)
        for i,s in enumerate(('navigation','pallet')):
            for j,v in enumerate(('astar','dijkstra')):
                vals=[r['expanded'] for r in nav if r['suite']==s and r['variant']==v]
                if vals:b.barh(i+.33*j,np.median(vals),height=.29,color=colors[j],label=(['A*','Dijkstra'][j] if not i else None))
        b.set(yticks=[.165,1.165],yticklabels=['Navigation','Pallet'],xlabel='Median grid nodes expanded',title='B   Search effort before path smoothing')
        if any(r['suite']=='navigation' for r in nav):b.legend()
        save(fig,'routes')
    maps=[]
    grid=np.array([(x,y) for y in np.arange(-4.8,4.81,.2) for x in np.arange(-6.6,6.61,.2) if clearance((x,y),False)>=.42])
    for r in runs:
        if r['suite']!='survey' or not r['success']:continue
        a=trace(r)[::10]
        xy=np.c_[a['x'],a['y']]
        held=grid[np.linalg.norm(grid[:,None]-xy,axis=2).min(1)>.25]
        dist=np.linalg.norm(held[:,None]-xy,axis=2)
        weights=1/dist**2
        weights/=weights.sum(1,keepdims=True)
        truth=np.array([[sample(x,y,r['sim_s'])[k] for k in fields] for x,y in held])
        obs=np.column_stack([a[k] for k in fields])
        pred=weights@obs
        for i,k in enumerate(fields):
            maps.append(dict(id=r['id'],field=k,n=len(held),idw_rmse=float(np.mean((pred[:,i]-truth[:,i])**2)**.5),
                mean_rmse=float(np.mean((obs[:,i].mean()-truth[:,i])**2)**.5)))
        if len(maps)==3:
            fig,axes=plt.subplots(3,2,figsize=(8,8),layout='constrained')
            for i,k in enumerate(labels):
                for j,z in enumerate([truth,pred]):
                    ax=axes[i,j]
                    sc=ax.scatter(*held.T,c=z[:,i],vmin=min(truth[:,i]),vmax=max(truth[:,i]),s=7,marker='s',cmap='viridis')
                    ax.plot(*xy.T,color=colors[1],lw=1.3)
                    ax.set(aspect='equal',title=['Reference','Interpolated'][j]+'  ·  '+k,xlabel='East (m)',ylabel='North (m)')
                fig.colorbar(sc,ax=axes[i,:],shrink=.73)
            save(fig,'fields')
    write(out/'mapping.csv',maps)
    for k in fields:
        subset=[r for r in maps if r['field']==k]
        if subset:summary[k]={m:float(np.mean([r[m] for r in subset])) for m in ['idw_rmse','mean_rmse']}
    if (out/'switch.csv').exists():
        a=rows(out/'switch.csv')
        summary['switches']=dict(n=len(a),passed=sum(int(r['cleared']) for r in a),p95_us=float(np.percentile([float(r['latency_ms'])*1000 for r in a],95)))
    if (out/'resources.csv').exists():
        a=rows(out/'resources.csv')
        if a:
            fig,axes=plt.subplots(2,1,figsize=(7,4),sharex=True,layout='constrained')
            for i,k in enumerate(['gpu_pct','cpu_pct','vram_MiB']):
                v=np.array([float(r[k]) for r in a])
                summary[k]=dict(median=float(np.median(v)),peak=float(max(v)))
                axes[i//2].plot([float(r['unix_s'])-float(a[0]['unix_s']) for r in a],v,label=['GPU','CPU','GPU memory'][i],color=colors[i])
            for ax in axes:ax.legend(loc='upper right')
            axes[0].set(title='Host and device utilization including startup',ylabel='Utilization (%)')
            axes[1].set(ylabel='Allocated (MiB)',xlabel='Wall time (s)')
            save(fig,'resources')
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    print('Report:',out,len(runs),'of',len(jobs),'missions')


