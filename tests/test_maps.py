# SPDX-License-Identifier: Apache-2.0
import json,math
import cv2,numpy as np,pytest,yaml
from conftest import occupancy
from sentinelx.common import DATA,F
from sentinelx.maps import Grid,revision,valid_id,validate
from sentinelx.settings import DEFAULTS,Site,bounded,load,store

def world(unknown=None):
    """11.2 x 9 m free area at the facility origin with one wall."""
    a=np.zeros((180,224));a[:,:1]=100
    if unknown:a[unknown]=-1
    return Grid(occupancy(a,origin=(-1.6,-4.5,0)))

def test_cell_round_trip_with_rotated_origin():
    g=Grid(occupancy(np.zeros((40,60)),origin=(1,-2,.6)))
    for c in [(0,0),(59,39),(17,5)]:assert g.cell(g.point(*c))==c

def test_goal_validation(facility):
    g=world((slice(80,100),slice(100,120)))
    assert g.valid((0,0,0))
    for bad in [(4,0,0),(8,4,0),(-1.5,0,0),(50,0,0),(0,0,math.nan),(0,0)]:assert not g.valid(bad),bad

def test_mask_covers_zone_in_map_frame(facility):
    g=world();m=g.mask();x,y=g.cell((8,4,0));assert m[y,x]
    x,y=g.cell((0,0,0));assert not m[y,x]
    facility['keepouts']={'A':[1,1,2,2]};x,y=g.cell((1.5,1.5,0));assert g.mask()[y,x]

def test_mask_follows_rotated_map(facility):
    g=Grid(occupancy(np.zeros((300,300)),origin=(12,-3,math.pi/2)))
    x,y=g.cell((8,4,0));assert g.mask()[y,x]
    x,y=g.cell((8,0,0));assert not g.mask()[y,x]

def test_only_the_zone_itself_is_solid(facility):
    # Restricted starts at y=3.6. The body (0.16 m half width) must fit beside it without touching a solid cell.
    g=world();c=g.field();at=lambda y:c[g.cell((8,y,0))[1],g.cell((8,y,0))[0]]
    assert at(4.)==100 and at(3.4)==99 and 0<at(3.1)<90 and at(2.7)==0
    column=[at(y) for y in np.arange(2.6,4.,.1)];assert column==sorted(column)

class TestFrontier:
    def test_selects_a_reachable_boundary(self,facility):
        g=world((slice(None),slice(120,None)));p=(0,0,0)
        f=g.frontier(p,[]);assert f and g.valid(f) and f[0]<4.4
    def test_fully_known_map_ends(self,facility):assert world().frontier((0,0,0),[]) is None
    def test_blacklist(self,facility):
        g=world((slice(None),slice(120,None)));f=g.frontier((0,0,0),[])
        other=g.frontier((0,0,0),[f]);assert other is None or math.dist(other[:2],f[:2])>=.65
    def test_unreachable_pocket(self,facility):
        a=np.zeros((180,224));a[:,110:113]=100;a[:,160:]=-1
        assert Grid(occupancy(a,origin=(-1.6,-4.5,0))).frontier((0,0,0),[]) is None

def test_reachable_goals(facility):
    a=np.zeros((180,224));a[:,110:113]=100;g=Grid(occupancy(a,origin=(-1.6,-4.5,0)));goals=dict(near=(2,0,0),behind=(6,0,0),wall=(3.95,0,0),outside=(50,0,0))
    assert g.reachable((0,0,0),goals)==['near'] and g.reachable((6,0,0),goals)==['behind']
    assert g.reachable((3.65,0,0),goals)==['near'],'a robot close to the wall still counts as on its side'

@pytest.mark.parametrize('name',['../x','a/b','','.hidden','a'*49,None,'a b'])
def test_revision_names(name):
    with pytest.raises(ValueError):valid_id(name)

def write_map(name,facility_data=None,anchor=(0,0,0)):
    d=DATA/'maps'/name;d.mkdir(parents=True,exist_ok=True)
    im=np.full((40,40),254,np.uint8);im[0]=0;cv2.imwrite(str(d/'map.pgm'),im)
    info=dict(image='map.pgm',resolution=.05,origin=[0.,0.,0.]);(d/'map.yaml').write_text(yaml.safe_dump(info))
    for e in ('posegraph','data'):(d/('map.'+e)).write_bytes(b'x')
    (d/'revision.json').write_text(json.dumps(dict(revision=name,anchor=list(anchor),facility=facility_data or F,**info)))
    return d

def test_revision_must_match_facility(facility):
    assert revision_ok('good',write_map('good'))
    write_map('other',{**F,'id':'east'});write_map('moved',anchor=(1,0,0))
    for bad in ('other','moved'):
        with pytest.raises(ValueError):revision(bad)
def revision_ok(name,d):return revision(name)==d/'map.yaml'

def test_operator_keepouts_do_not_invalidate_a_map(facility):
    write_map('kept');facility['keepouts']={'A':[1,1,2,2]};revision('kept')

def test_validate_rejects_blank_and_partial_maps():
    d=write_map('blank');cv2.imwrite(str(d/'map.pgm'),np.full((40,40),205,np.uint8))
    with pytest.raises(ValueError):validate(d)
    d=write_map('partial');(d/'map.posegraph').write_bytes(b'')
    with pytest.raises(ValueError):validate(d)

class TestSettings:
    @pytest.mark.parametrize('bad',[dict(stop_clearance=.2),dict(speed_limit=9),dict(unknown=1),dict(linear_kp=math.nan),dict(linear_kp='1'),dict(linear_kp=True),[1],dict(stop_clearance=.6)])
    def test_rejects(self,bad):
        with pytest.raises(ValueError):bounded(bad)
    def test_persist_and_merge(self,tmp_path):
        assert load(tmp_path)==DEFAULTS
        store(dict(speed_limit=.1),tmp_path);store(dict(linear_kp=1),tmp_path)
        v=load(tmp_path);assert v['speed_limit']==.1 and v['linear_kp']==1
        with pytest.raises(ValueError):store(dict(stop_clearance=.1),tmp_path)
        assert load(tmp_path)==v

class TestSite:
    def test_commit_and_reload(self,tmp_path,facility):
        s=Site('r1',tmp_path);edit=dict(waypoints={'Bay':[3.,0.,0.]},keepouts={'Spill':[5,2.6,6,3.4]},route=['R01','Bay'])
        s.commit(edit,world(),(0,0,0));assert Site('r1',tmp_path).data==edit
        assert Site('r2',tmp_path).data['waypoints']=={}
    @pytest.mark.parametrize('edit',[dict(waypoints={'Bay':[8,4,0]}),dict(waypoints={'R01':[3,0,0]}),dict(waypoints={'../a':[3,0,0]}),dict(waypoints={'Bay':[3,0]}),
        dict(route=['Nope']),dict(keepouts={'A':[1,1,1,1]}),dict(keepouts={'A':[-.2,-.2,.2,.2]}),dict(other=1),
        dict(waypoints={'Bay':[3.,0.,0.]},keepouts={'A':[3.2,-.2,4,.2]})])
    def test_rejects_without_writing(self,tmp_path,facility,edit):
        s=Site('r1',tmp_path)
        with pytest.raises(ValueError):s.commit(edit,world(),(0,0,0))
        assert not s.file.exists()

def test_only_geometry_ties_a_map_to_its_facility(monkeypatch):
    from sentinelx import common
    before=common.surveyed()
    monkeypatch.setitem(common.F,'scenarios',{});monkeypatch.setitem(common.F,'route',['R01']);assert common.surveyed()==before
    monkeypatch.setitem(common.F,'racks',{});assert common.surveyed()!=before

class TestPushedRobot:
    """The LiDAR must reveal a position that AMCL still believes in."""
    @pytest.fixture(scope='class')
    def west(self):
        import cv2,yaml
        from sentinelx.common import SHARE
        d=SHARE/'resources/maps/west';info=yaml.safe_load((d/'map.yaml').read_text());img=cv2.imread(str(d/'map.pgm'),0)[::-1]
        return Grid(occupancy(np.where(img<60,100,np.where(img>245,0,-1)),origin=info['origin']))
    def scan(self,g,p,box=None):
        t=np.arange(360)*math.tau/360;r=np.arange(.12,3.5,.02)
        x=p[0]-.064*math.cos(p[2])+np.cos(t+p[2])[:,None]*r;y=p[1]-.064*math.sin(p[2])+np.sin(t+p[2])[:,None]*r
        u=np.clip(((x-g.origin[0])/g.r).astype(int),0,g.a.shape[1]-1);v=np.clip(((y-g.origin[1])/g.r).astype(int),0,g.a.shape[0]-1)
        hit=g.a[v,u]>=65
        if box:hit|=(abs(x-box[0])<box[2]/2)&(abs(y-box[1])<box[3]/2)
        d=r[hit.argmax(1)];return np.column_stack((-.064+d*np.cos(t),d*np.sin(t)))[hit.any(1)]
    def test_recorded_push_by_the_cart(self,west):
        import json
        from pathlib import Path
        d=json.loads((Path(__file__).parent/'data/pushed_scan.json').read_text())
        pts=np.array([(-.064+r*math.cos(d['angle_min']+i*d['angle_increment']),r*math.sin(d['angle_min']+i*d['angle_increment'])) for i,r in enumerate(d['ranges']) if r and .12<=r<=3.5])
        assert west.fit(pts,d['true'])>.95 and west.fit(pts,d['believed'])<.8
        q=west.locate(pts,d['believed']);assert math.dist(q[:2],d['true'][:2])<.1 and abs(q[2]-d['true'][2])<.05
        assert west.locate(pts,d['true']) is None
    @pytest.mark.parametrize('dx,dy',[(0,.9),(0,-.6),(.7,.3)])
    def test_push_is_corrected(self,west,dx,dy):
        true=(1.9,-.2,.4);q=west.locate(self.scan(west,true),(1.9+dx,-.2+dy,.5));assert math.dist(q[:2],true[:2])<.1 and abs(q[2]-true[2])<.05
    def test_new_object_is_not_a_wrong_position(self,west):
        p=(1.,0.,0.);pts=self.scan(west,p,box=(2.2,0,.32,1.72))
        assert west.through(pts,p)<.03 and west.locate(pts,p) is None
    def test_impossible_scan_shows_through_walls(self,west):
        pts=self.scan(west,(4.5,-3.,0.));assert west.through(pts,(4.5,3.9,0.))>=.2
