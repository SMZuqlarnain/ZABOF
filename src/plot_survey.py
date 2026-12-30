from climate import sample
from navigation import clearance
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
from matplotlib.ticker import MaxNLocator
d=np.genfromtxt('../evidence/pilot/survey-71000-astar.csv',delimiter=',',names=True)
a=d[::10]
xy=np.c_[a['x'],a['y']]
x=np.arange(-6.6,6.61,.2)
y=np.arange(-4.8,4.81,.2)
g=np.array([(i,j) for j in y for i in x])
dist=np.linalg.norm(g[:,None]-xy,axis=2)
mask=(dist.min(1)>.25)&np.array([clearance(v,False)>=.42 for v in g])
assert mask.sum()==1055
fig,axs=plt.subplots(3,2,figsize=(7.8,7.4),layout='constrained')
plt.rcParams.update({'font.size':12})
for i,(key,label) in enumerate(zip(['temperature_C','humidity_pct','pm25_ug_m3'],['Temperature (°C)','Humidity (% RH)','PM₂.₅ (µg/m³)'])):
 t=np.array([sample(*v,d['t'][-1])[key] for v in g[mask]])
 w=1/dist[mask]**2
 q=w@a[key]/w.sum(1)
 norm=Normalize(min(t.min(),q.min()),max(t.max(),q.max()))
 for j,z in enumerate((t,q)):
  ax=axs[i,j]
  data=np.full(len(g),np.nan);data[mask]=z
  im=ax.imshow(data.reshape(len(y),len(x)),extent=[-6.7,6.7,-4.9,4.9],origin='lower',norm=norm,cmap='viridis',interpolation='nearest')
  ax.plot(*xy.T,color='#f66832',lw=2)
  ax.set(xticks=[-6,-3,0,3,6],yticks=[-4,0,4])
  if i==0:ax.set_title(['Reference at arrival','Route estimate'][j],weight='bold',fontsize=14)
  if i==2:ax.set_xlabel('East (m)',fontsize=12)
  if not j:ax.set_ylabel('North (m)',fontsize=12)
  ax.tick_params(labelsize=11)
 bar=fig.colorbar(im,ax=axs[i,:],shrink=.88,pad=.025)
 bar.locator=MaxNLocator(4);bar.update_ticks();bar.set_label(label,fontsize=12)
fig.savefig('../docs/survey.png',dpi=300)

