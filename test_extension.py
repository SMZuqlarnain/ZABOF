"""API 1 integration tests, stored in a separate temporary library."""
import json, tempfile, shutil
from modules import ROOT,Library
from hub import Hub
from extension import run
from pathlib import Path
import numpy as np
sample=json.loads((ROOT/'Clearance.zabof').read_text())
second=json.loads((ROOT/'DEVELOPERS.md').read_text(encoding='utf8').split('```json')[1].split('```')[0])
with tempfile.TemporaryDirectory() as d:
    root=Path(d)
    shutil.copytree(ROOT/'catalog',root/'catalog')
    h=Hub(Library(root))
    def op(name,m):return h.action({'op':name,'package':m})
    assert op('preview',sample)['needs']=='LiDAR' and not h.library.custom(sample['id'])
    for bad in [dict(sample,id='follow'),dict(sample,script='xyz'),dict(sample,api=2),dict(sample,cards=[dict(label='bad',unit='',value='unknown')]),dict(sample,id='../name')]:
        try:op('import',bad)
        except ValueError:pass
        else:raise AssertionError('Accepted invalid module')
    op('import',sample)
    op('import',second)
    assert h.mode=='idle'
    h=Hub(Library(root))
    h.switch(sample['id'])
    for x,level in [(None,'warning'),(2,'info'),(.88,'warning')]:
        r=h.tick(np.zeros((480,640,3),np.uint8),[],[],dict(front=x,weather={},scan=[[1,2],[1,-1]]))
        assert r['v']==r['w']==0 and h.panel['level']==level
    assert h.panel['cards'][1]['value']==-.32
    h.action({'op':'remove','id':sample['id']})
    assert h.mode=='idle' and not h.library.custom(sample['id'])
    assert run(second,dict(weather=dict(temperature_C=20,humidity_pct=66)),[],[])['cards'][0]['value']==68
    assert run(dict(second,cards=[dict(label='x',unit='',value=['/',1,0])]),{},[],[])['cards'][0]['value'] is None
    print('PASS API 1 validation, preview, persistence, alerts, arithmetic, zero motion, removal')
