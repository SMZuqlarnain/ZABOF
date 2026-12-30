"""ZABOF v1 sensor programs. Fixed operators, bounded trees, no dynamic evaluation."""
import math,operator,re,json
SOURCES={'front_m':'LiDAR','left_m':'LiDAR','right_m':'LiDAR','temperature_c':'Climate','pm25_ug_m3':'Climate',
         'humidity_pct':'Climate','people':'YOLO','objects':'YOLO'}
OPS={'+':operator.add,'-':operator.sub,'*':operator.mul,'/':operator.truediv,
     'min':min,'max':max,'<':operator.lt,'>':operator.gt,'<=':operator.le,'>=':operator.ge,
     'and':lambda a,b:bool(a and b),'or':lambda a,b:bool(a or b)}
def require(ok,msg):
    if not ok:raise ValueError(msg)
def text(s,limit):
    require(isinstance(s,str) and s.strip() and len(s)<=limit and s.isprintable(),'Invalid or overlong text')
def validate_package(m):
    require(isinstance(m,dict) and set(m)=={'api','id','name','version','author','description','cards','rules'},'Use the ZABOF v1 package fields')
    require(type(m['api']) is int and m['api']==1,'Unsupported API version')
    for k,n in dict(id=48,name=40,version=24,author=50,description=160).items():text(m[k],n)
    require(re.fullmatch(r'[a-z][a-z0-9-]*\.[a-z][a-z0-9-]*',m['id']),'Use publisher.module as the ID')
    require(re.fullmatch(r'[0-9]{1,6}\.[0-9]{1,6}\.[0-9]{1,6}',m['version']),'Use a three-part numeric version')
    require(isinstance(m['cards'],list) and 1<=len(m['cards'])<=4,'Provide 1 to 4 cards')
    require(isinstance(m['rules'],list) and len(m['rules'])<=8,'Maximum 8 rules')
    sources=set()
    def check(e,level=0):
        require(level<=6,'Expression too deep')
        if type(e) in (float,int):
            require(abs(e)<=1e6,'Constant out of range')
        elif isinstance(e,str):
            require(e in SOURCES,'Unknown sensor')
            sources.add(SOURCES[e])
        else:
            require(isinstance(e,list) and len(e)==3 and isinstance(e[0],str) and e[0] in OPS,'Invalid expression')
            check(e[1],level+1);check(e[2],level+1)
    for card in m['cards']:
        require(isinstance(card,dict) and set(card)=={'label','unit','value'},'Invalid card')
        text(card['label'],32)
        if card['unit']!='': text(card['unit'],12)
        check(card['value'])
    for r in m['rules']:
        require(isinstance(r,dict) and set(r)=={'when','message','level'} and r['level'] in ('info','warning'),'Invalid rule')
        text(r['message'],96);check(r['when'])
    require(sources,'At least one sensor is required')
    return sorted(sources)
def run(m,t,people,objects):
    env=t.get('weather') or {}
    data=dict(front_m=t.get('front'),temperature_c=env.get('temperature_C'),humidity_pct=env.get('humidity_pct'),pm25_ug_m3=env.get('pm25_ug_m3'),people=len(people),objects=len(objects))
    for name,sign in [('left_m',1),('right_m',-1)]:
        data[name]=min((math.hypot(x,y) for x,y in t.get('scan',[]) if sign*y>0 and x>=0),default=None)
    def calc(e):
        if isinstance(e,str):return data[e]
        if not isinstance(e,list):return float(e)
        a,b=calc(e[1]),calc(e[2])
        if a is None or b is None:return None
        try:
            v=OPS[e[0]](a,b)
            return v if math.isfinite(v) else None
        except ArithmeticError:return None
    out=dict(cards=[],message='Monitoring',level='info')
    for c in m['cards']:
        v=calc(c['value'])
        out['cards'].append(dict(label=c['label'],unit=c['unit'],value=round(float(v),2) if v is not None else None))
    for rule in m['rules']:
        result=calc(rule['when'])
        if result is None:
            out.update(message='Sensor or calculation unavailable',level='warning')
            break
        if result:
            out.update(message=rule['message'],level=rule['level'])
            break
    return out
