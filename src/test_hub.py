"""No simulator or real hardware required."""
import numpy as np
from hub import Hub
h=Hub()
box=[220,40,380,270]
def frame(people,front=3):
    return h.tick(np.full((480,640,3),128,np.uint8),people,[],dict(front=front,weather={}))
h.state()
token=h.action(dict(op='pair',code=h.code))['token']
h.action(dict(op='mode',mode='follow'))
def select():
    frame([box])
    h.action(dict(op='select',x=250,y=140))
    assert frame([box])['v']==0
    h.action(dict(op='approve',token=token,request=h.request))
    assert frame([box])['v']>0
select()
assert frame([box],.4)['v']==0
assert frame([box],None)['v']==0
assert frame([box,box])['v']==0 and not h.target
select()
assert frame([])['v']==0 and not h.target
select()
h.beat-=4
assert frame([box])['v']==0 and not h.client
print('PASS confirmation, range stop, missing scan, ambiguous and lost tracks, heartbeat timeout')

