"""Exercise lifecycle and stop behavior with an isolated registry."""
from tempfile import TemporaryDirectory
from pathlib import Path
import shutil
import numpy as np
from hub import Hub
from modules import Library, ROOT, DEFAULT
with TemporaryDirectory() as temp:
    root=Path(temp)
    shutil.copytree(ROOT/'catalog',root/'catalog')
    h=Hub(Library(root))
    def act(op,**kw):return h.action(dict(op=op,**kw))
    def frame():
        data=dict(front=2.,weather=dict(temperature_C=23,humidity_pct=45),scan=[[1,.2]])
        return h.tick(np.full((480,640,3),128,np.uint8),[[220,40,380,270]],['person'],data)
    assert tuple(h.library.installed)==DEFAULT
    for key in ['radar','people','logger']:
        try:act('mode',mode=key)
        except ValueError:pass
        else:raise AssertionError('uninstalled mode accepted')
        act('install',id=key)
        act('mode',mode=key)
        assert frame()['v']==0
        if key=='people':assert h.tools.count==h.tools.peak==1
        if key=='radar':assert h.tools.scan==[[1,.2]]
        if key=='logger':assert b'2.0,23,45' in h.tools.csv()
    h=Hub(Library(root))
    assert h.mode=='idle' and len(h.library.installed)==6
    h.state()
    token=act('pair',code=h.code)['token']
    for op in ('mode','remove'):
        act('mode',mode='follow')
        frame()
        act('select',x=245,y=150)
        act('approve',token=token,request=h.request)
        assert frame()['v']>0
        if op=='mode':act('mode',mode='radar')
        else:act('remove',id='follow')
        assert h.v==h.w==0 and not h.target and not h.confirmed
    assert h.mode=='idle' and 'follow' not in Library(root).installed
    for key in ['../hub','idle','foo']:
        try:act('install',id=key)
        except ValueError:pass
        else:raise AssertionError(key)
    print('PASS install, persistence, all instruments, switching and removal while following')
