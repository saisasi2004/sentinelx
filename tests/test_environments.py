# SPDX-License-Identifier: Apache-2.0
"""The warehouses that can be loaded, and the keeper that starts Gazebo again with another one."""
import json,math,shutil
import xml.etree.ElementTree as ET
import numpy as np,pytest
from conftest import occupancy
from sentinelx import session as S
from sentinelx.common import F,SHARE
from sentinelx.control import Graph,audit,facing,footprint,solids,wrap
from sentinelx.maps import Grid
from sentinelx.world import generate,overview
NAMES=sorted(S.catalogue())

def floor(f):
    """A perfect occupancy map of a warehouse."""
    a,b,c,d=f['bounds'];r=.05;grid=np.zeros((round((d-b)/r),round((c-a)/r)),int)
    for u,v,x,y in solids(f):grid[max(0,int((v-b)/r)):int((y-b)/r)+1,max(0,int((u-a)/r)):int((x-a)/r)+1]=100
    grid[[0,-1]]=100;grid[:,[0,-1]]=100
    return Grid(occupancy(grid,origin=(a,b,0)))

def test_the_list_has_different_warehouses():
    assert {'west','compact','rooms','islands','corner'}<=set(NAMES)
    found=[S.survey(k) for k in NAMES]
    assert len({f['id'] for f in found})==len({f['name'] for f in found})==len(NAMES)

@pytest.mark.parametrize('name',NAMES)
class TestEveryWarehouse:
    def test_file_has_no_faults(self,name):assert audit(S.survey(name))==[]
    def test_checkpoints_face_their_marker(self,name):
        f=S.survey(name);g=Graph(f)
        for k in f['route']:
            x,y,h=g.nodes[k];a=facing(f,k);u,v=f['racks'][k][:2];half=f['rack_size'][1]/2
            assert abs(wrap(h-a-math.pi))<.01,k
            assert .9<=math.dist((x,y),(u+half*math.cos(a),v+half*math.sin(a)))<=1.2,k
            assert (SHARE/f'resources/{int(k[1:])}.png').is_file()
    def test_every_checkpoint_can_be_reached(self,name,monkeypatch):
        f=S.survey(name);g=Graph(f);monkeypatch.setattr('sentinelx.maps.F',f);grid=floor(f)
        assert grid.reachable((0.,0.,0.),{k:g.nodes[k] for k in f['route']})==f['route']
        for k in [*f['route'],*f.get('survey',[]),'C0']:assert g.route((0.,0.,0.),k)[-1]==k
    def test_gazebo_world_has_every_rack_wall_and_marker(self,name):
        f=S.survey(name);w=ET.fromstring(generate(f,SHARE/'resources',[0,0,0]))[0]
        assert w.get('name')=='sentinel'
        assert {*f['racks'],'dock','restricted'}<={m.get('name') for m in w.findall('model')}
        assert {'inner_'+k for k in f.get('walls',{})}<={c.get('name') for c in w.iter('collision')}
        assert len(list(w.iter('albedo_map')))>=len(f['racks'])+2

def test_a_rack_turned_sideways_swaps_its_sides():
    f=dict(racks={'R01':[2,3],'R02':[2,-3],'R03':[2,3,180]},rack_size=[1.34,1.])
    assert facing(f,'R01')==-math.pi/2 and facing(f,'R02')==math.pi/2
    assert footprint(f,'R01')==pytest.approx((1.33,2.5,2.67,3.5)) and footprint(f,'R03')==pytest.approx((1.5,2.33,2.5,3.67))

@pytest.mark.parametrize('change,word',[(dict(racks=None),'cannot be read'),(dict(route=['R01','R09']),'no checkpoint'),(dict(spawn=[1,0,0]),'spawn'),
    (dict(checkpoints={'R01':[1.2,1.8,90],'R02':[3.6,.9,90],'R03':[3.6,-.9,-90],'R04':[1.2,-.9,-90]}),'too close'),(dict(lanes=[['C0','Q9']]),'unknown place'),
    (dict(scenarios={'red':[40,0]}),'outside')])
def test_a_faulty_file_is_refused_with_a_reason(monkeypatch,tmp_path,change,word):
    import yaml
    p=tmp_path/'bad.yaml';p.write_text(yaml.safe_dump({**S.survey('compact'),**change}))
    monkeypatch.setattr(S,'catalogue',lambda:{'bad':p})
    with pytest.raises(ValueError,match=word):S.survey('bad')

@pytest.mark.parametrize('name',['','../west','/etc/passwd','west.yaml',None,5,['west']])
def test_only_listed_names_load(name):
    with pytest.raises(ValueError,match='Unknown'):S.survey(name)

def test_gazebo_camera_follows_the_warehouse():
    text=(SHARE/'config/gazebo.config').read_text()
    assert '<camera_pose>4.00 -5.50 11.00 0 1.13 1.57</camera_pose>' in overview(F,text)
    corner=overview(S.survey('corner'),text);assert corner.count('<camera_pose>')==1 and '<camera_pose>2.60 ' in corner

@pytest.fixture
def keeper(monkeypatch):
    s=S.Session(dict(S.arguments(),gazebo='false',seed='3',port='8123',scenario='red',revision='mine'));s.calls=[]
    monkeypatch.setattr(s,'start',lambda:s.calls.append('start'));monkeypatch.setattr(s,'stop',lambda:s.calls.append('stop'))
    yield s
    shutil.rmtree(s.folder,ignore_errors=True)

def test_keeper_restarts_with_the_new_warehouse(keeper):
    keeper.switch('rooms');a=keeper.args
    assert keeper.calls==['stop','start']
    assert (a['environment'],a['explore'],a['navigation_mode'],a['revision'],a['scenario'])==('rooms','true','mapping','','clear')
    assert (a['gazebo'],a['seed'],a['port'])==('false','3','8123')
    assert 'environment:=rooms' in keeper.command() and not any(x.endswith(':=') for x in keeper.command())

def test_keeper_does_not_start_again_while_it_is_ending(keeper):
    keeper.finish();keeper.switch('rooms');assert keeper.calls==['stop']

@pytest.mark.parametrize('text,name',[('{"environment":"rooms"}','rooms'),('{"environment":"../x"}',None),('{"environment":["west"]}',None),('[]',None),('no',None)])
def test_a_request_counts_once_and_only_for_listed_names(keeper,text,name):
    assert keeper.requested() is None
    keeper.request.write_text(text);assert keeper.requested()==name and keeper.requested() is None
