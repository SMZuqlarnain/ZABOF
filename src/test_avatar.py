"""Exercise the approval UI input without photographs, detector weights or Isaac Sim."""
import json
import shutil
import tempfile
from pathlib import Path
import cv2
import numpy as np
from hub import Hub, Library, ROOT

def exercise(output=None):
    with tempfile.TemporaryDirectory() as d:
        root=Path(d)
        shutil.copytree(ROOT/'catalog',root/'catalog')
        h=Hub(Library(root))
        h.state()
        token=h.action(dict(op='pair',code=h.code))['token']
        h.action(dict(op='mode',mode='follow'))
        frame=np.full((480,640,3),(59,40,23),np.uint8)
        boxes=[]
        for x,color in [(244,(220,160,40)),(448,(100,100,220))]:
            # Geometric test targets with a known pixel extent.
            cv2.circle(frame,(x,155),34,color,-1)
            cv2.line(frame,(x,209),(x,265),color,58)
            for side in (-1,1):
                cv2.line(frame,(x+side*23,208),(x+side*48,270),color,19)
                cv2.line(frame,(x+side*17,274),(x+side*24,345),color,25)
            boxes.append([x-64,112,x+64,366])
        def tick():
            return h.tick(frame.copy(),boxes,['synthetic targets'],dict(front=3.,weather={}))
        tick()
        h.action(dict(op='select',x=244,y=210))
        assert tick()['v']==0
        h.action(dict(op='approve',token=token,request=h.request))
        assert tick()['v']>0 and h.confirmed
        if output:
            output.mkdir(exist_ok=True,parents=True)
            (output/'example.jpg').write_bytes(h.frame)
            for name in ('approval','alert'):
                if name=='alert':
                    h.action(dict(op='import',package=json.loads((ROOT/'Clearance.zabof').read_text())))
                    h.action(dict(op='mode',mode='workshop.clearance'))
                    h.tick(frame.copy(),[],[],dict(front=.88,weather={},scan=[[.88,.1],[.88,-.1]]))
                state=h.state()
                for k in ('code','request'):state.pop(k,None)
                (output/(name+'.json')).write_text(json.dumps(state))
        print('PASS synthetic selection, approval and command')

if __name__=='__main__':
    import sys
    exercise(Path(sys.argv[1]) if len(sys.argv)>1 else None)

