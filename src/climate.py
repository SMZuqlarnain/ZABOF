"""Analytic synthetic environmental fields in warehouse stage coordinates."""
from math import exp,sin
def sample(x,y,t):
    def influence(cx,cy,r):return exp(-((x-cx)**2+(y-cy)**2)/(2*r*r))
    cold=influence(-4.6,1,1.85)
    dust=influence(-.75,-.85,1.18)
    dock=influence(4.8,.45,1.88)
    return dict(zone='Cold storage' if x<-2.6 else 'Packing' if x<1.1 else 'Dry storage' if x<3.3 else 'Loading dock',
        x_m=round(x,3),y_m=round(y,3),sim_s=round(t,2),
        temperature_C=round(21.5-5.5*cold+4.6*dock+.2*sin(t*.37+x),2),
        humidity_pct=round(48+20*cold-10*dock+1.2*sin(t*.31-y),2),
        pm25_ug_m3=round(6+39*dust+16*dock+1.1*sin(t*.7+2*x)+.5*sin(3*t),2))
