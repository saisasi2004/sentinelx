# SPDX-License-Identifier: Apache-2.0
"""Bounded operator settings and per-map site edits, shared over one latched topic."""
import json,math,os,re
import yaml
from .common import DATA,F,SHARE

SPEC=yaml.safe_load((SHARE/'config/parameters.yaml').read_text())
DEFAULTS={k:float(v['default']) for k,v in SPEC.items()}
NAME=re.compile('[A-Za-z][A-Za-z0-9_-]{0,23}')

def bounded(values):
    """Reject unknown keys and out-of-range values instead of silently correcting them."""
    if not isinstance(values,dict):raise ValueError('Settings must be an object')
    out={}
    for k,v in values.items():
        if k not in SPEC:raise ValueError('Unknown setting '+str(k)[:40])
        if type(v) not in (int,float) or not math.isfinite(v) or not SPEC[k]['min']<=v<=SPEC[k]['max']:
            raise ValueError(f"{k} must be between {SPEC[k]['min']} and {SPEC[k]['max']} {SPEC[k]['unit']}")
        out[k]=float(v)
    merged={**DEFAULTS,**out}
    if merged['release_clearance']<merged['stop_clearance']+.05:raise ValueError('release_clearance must exceed stop_clearance by 0.05 m')
    return out

def write(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data,indent=2))
    os.replace(tmp,path)

def load(path=DATA):
    try:return {**DEFAULTS,**bounded(json.loads((path/'settings.json').read_text()))}
    except FileNotFoundError:return DEFAULTS.copy()

def store(values,path=DATA):
    """Merge a validated change with the saved values."""
    merged={**load(path),**bounded(values)}
    bounded(merged)
    write(path/'settings.json',merged)
    return merged

EMPTY=dict(waypoints={},keepouts={},route=[])

class Site:
    """Waypoints, keepouts and route an operator drew on one map revision."""
    def __init__(self,revision,path=DATA):
        self.file=path/'sites'/(revision+'.json')
        try:self.data={**EMPTY,**json.loads(self.file.read_text())}
        except FileNotFoundError:self.data=json.loads(json.dumps(EMPTY))
    def commit(self,edit,grid,robot):
        """Validate the whole edit against the occupancy map, then replace the site atomically."""
        if not isinstance(edit,dict) or set(edit)-set(EMPTY):raise ValueError('Invalid site edit')
        new=json.loads(json.dumps({**EMPTY,**edit}))
        if not isinstance(new['waypoints'],dict) or not isinstance(new['keepouts'],dict) or not isinstance(new['route'],list):raise ValueError('Invalid site edit')
        if len(new['waypoints'])>24 or len(new['keepouts'])>12 or len(new['route'])>32:raise ValueError('Too many site items')
        for name in [*new['waypoints'],*new['keepouts']]:
            if not NAME.fullmatch(name) or name in F['racks'] or name in F['zones']:raise ValueError('Invalid or reserved name '+name[:24])
        for name,r in new['keepouts'].items():
            if not numbers(r,4) or not (r[0]+.1<=r[2] and r[1]+.1<=r[3]):raise ValueError(name+' needs two corners at least 0.1 m apart')
            if robot and r[0]-.45<=robot[0]<=r[2]+.45 and r[1]-.45<=robot[1]<=r[3]+.45:raise ValueError(name+' would trap the robot')
            d=F['dock'];staging=(F.get('outer_x',(-.58,))[0],0)
            for p in (d,staging,(0,0)):
                if r[0]-.35<=p[0]<=r[2]+.35 and r[1]-.35<=p[1]<=r[3]+.35:raise ValueError(name+' would block the dock')
        for name,p in new['waypoints'].items():
            if not numbers(p,3):raise ValueError(name+' needs x, y and heading')
            if not grid.valid(p) or any(r[0]-.34<=p[0]<=r[2]+.34 and r[1]-.34<=p[1]<=r[3]+.34 for r in new['keepouts'].values()):
                raise ValueError(name+' is occupied, unknown, restricted or too close to an obstacle')
        if any(k not in F['route'] and k not in new['waypoints'] for k in new['route']):raise ValueError('Route refers to an unknown checkpoint')
        write(self.file,new)
        self.data=new

def numbers(v,n):return isinstance(v,list) and len(v)==n and all(type(x) in (int,float) and math.isfinite(x) and abs(x)<100 for x in v)
