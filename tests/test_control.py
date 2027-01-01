# SPDX-License-Identifier: Apache-2.0
import math
from types import SimpleNamespace
import pytest
import numpy as np
from sentinelx.control import Ramp,Gate,Graph,PID,Pilot,ahead,cloud,intrusion,inverse,permitted,sectors,sighted_range,sweeps,transform,wrap,lean

def returns(front=3.,rear=3.,side=3.):
    """LiDAR returns in the base frame with a surface at each distance from the sensor."""
    strip=np.linspace(-.3,.3,25)
    return np.array([(front-.064,y) for y in strip]+[(-rear-.064,y) for y in strip]+[(x,s*side) for x in np.linspace(-3,3,121) for s in (-1,1)])
OPEN=returns()
START=(0.,0.,0.)

@pytest.mark.parametrize('angle,expected',[(0,0),(math.pi+.1,-math.pi+.1),(-math.pi-.1,math.pi-.1),(7*math.pi/2,-math.pi/2)])
def test_wrap(angle,expected):assert wrap(angle)==pytest.approx(expected)

def test_transform_inverse():
    t=(1.2,-3,.7)
    assert transform(t,inverse(t))==pytest.approx((0,0,0),abs=1e-9)
    assert transform((1,2,math.pi/2),(1,0,0))==pytest.approx((1,3,math.pi/2))

class TestPID:
    def test_first_step_has_no_derivative_kick(self):
        assert PID(1,0,5,10).step(1,.1)==pytest.approx(1)
    def test_saturates_and_does_not_wind_up(self):
        p=PID(1,1,0,.5)
        for _ in range(200):assert p.step(5,.1)==.5
        assert p.integral==0
        assert p.step(-.1,.1)<0
    def test_integral_is_bounded(self):
        p=PID(0,.1,0,100)
        for _ in range(500):p.step(1,.1)
        assert p.integral==1
    @pytest.mark.parametrize('dt',[0,-.1,.51,math.nan])
    def test_bad_time_step_resets(self,dt):
        p=PID(1,1,1,1);p.step(1,.1)
        assert p.step(1,dt)==0 and p.integral==0 and p.last is None
    def test_non_finite_error(self):assert PID(1,1,1,1).step(math.nan,.1)==0

def simulate(pilot,p,goal,seconds=60,dt=.05):
    for i in range(int(seconds/dt)):
        v,w,done=pilot.step(p,goal,dt)
        if done:return p,i*dt
        p=(p[0]+v*math.cos(p[2])*dt,p[1]+v*math.sin(p[2])*dt,wrap(p[2]+w*dt))
    return p,None

@pytest.mark.parametrize('goal',[(1,0,0),(-1,0,0),(.5,1,-2),(0,0,math.pi/2)])
def test_pilot_converges(goal):
    p,t=simulate(Pilot(),START,goal)
    assert t is not None
    assert math.dist(p[:2],goal[:2])<=.11 and abs(wrap(p[2]-goal[2]))<.13

def test_pilot_turns_before_driving():
    v,w,_=Pilot().step(START,(-2,.01,0),.05)
    assert v==0 and w!=0

def test_pilot_respects_configured_speed():
    p=Pilot(speed=.1);v=0
    for _ in range(100):v=max(v,p.step(START,(3,0,0),.05)[0])
    assert v<=.1+1e-9

class TestRamp:
    def run(self,commands,dt=.04):
        r=Ramp();out=[]
        for w in commands:r.w=r.step(w,dt);out.append(r.w)
        return out
    def test_turn_builds_up(self):
        out=self.run([.65]*20);assert out[0]==pytest.approx(.048) and out[-1]==.65
        assert all(b-a<=.0481 for a,b in zip(out,out[1:]))
    def test_turn_ends_gradually(self):
        out=self.run([.65]*20+[0.]*12);assert out[20]==pytest.approx(.59) and out[-1]==0.
    def test_reversal_rests_first(self):
        out=self.run([.65]*20+[-.65]*30);assert min(map(abs,out[20:]))<.06 and out[-1]==-.65
        assert all(abs(b-a)<=.0601 for a,b in zip(out,out[1:]))
    def test_pilot_passes_unchanged(self):
        p=Pilot();r=Ramp();at=[0.,0.,0.]
        for _ in range(60):
            v,w,_d=p.step(at,(0,0,2.),.04);out=r.step(w,.04);assert out==w;r.w=out;at[2]+=w*.04
    def test_long_pause_is_not_a_jump(self):assert Ramp().step(.65,30.)==pytest.approx(.24)
    def test_invalid_reaches_the_gate(self):assert math.isnan(Ramp().step(math.nan,.04))

class TestLean:
    def gap(self,left,right):
        x=np.linspace(0,.7,20);return np.concatenate([np.column_stack((x,0*x+left)),np.column_stack((x,0*x-right))])
    def test_centred_gap_needs_no_correction(self):assert abs(lean(self.gap(.33,.33)))<1e-9
    def test_steers_to_the_wider_side(self):
        assert lean(self.gap(.43,.23))>.2 and lean(self.gap(.23,.43))<-.2
        assert abs(lean(self.gap(.49,.25)))<=.35
    def test_open_aisle_and_wall_ahead(self):
        assert lean(self.gap(1.,1.))==0 and lean(np.empty((0,2)))==0
        y=np.linspace(-.5,.5,41);assert lean(np.column_stack((0*y+.5,y)))==0
    def test_pilot_follows_it(self):
        a=Pilot();b=Pilot()
        for _ in range(5):_,w0,_=a.step((0,0,0),(2,0,0),.1);_,w1,_=b.step((0,0,0),(2,0,0),.1,True,-.2)
        assert abs(w0)<1e-6 and w1<-.05

class TestGraph:
    def test_every_checkpoint_is_reachable_and_clear(self,facility):
        g=Graph(facility)
        for k in facility['route']:assert g.route(START,k)[-1]==k
        for a in g.adj:
            for b in g.adj[a]:assert g.clear(g.nodes[a],g.nodes[b]),(a,b)
    def test_obstacle_past_the_last_node_takes_another_aisle(self,facility):
        # Seen live: stopped at x=2.8, before R02, with a crate across the aisle at x=3.24.
        g=Graph(facility);r=g.route((2.8,0.,0.),'R04',[(3.24,0.)])
        assert r[0]=='C2' and r[-1]=='R04' and not {'R02','R07'}&set(r)
        assert max(abs(g.nodes[k][1]) for k in r)==3
        assert g.route((2.8,0.,0.),'R04')[0]!='C2'
    def test_obstacle_at_the_checkpoint(self,facility):
        assert Graph(facility).route((2.,0.,0.),'R02',[(3.1,0.)])==[]
    def test_leaving_an_obstacle_is_allowed(self,facility):
        g=Graph(facility);assert g.passes((2.8,0),(2,0),[(3.1,0.)]) and not g.passes((2,0),(4,0),[(3.1,0.)])
    def test_never_cuts_through_a_rack(self,facility):
        assert not Graph(facility).clear((1,0),(1,3))

def scan(value=2.,n=360,**over):
    m=dict(ranges=[value]*n,angle_min=0.,angle_increment=6.28/n,range_min=.12,range_max=3.5);m.update(over)
    return SimpleNamespace(**m)

class TestSectors:
    def test_front_and_left(self):
        r=[3.]*360;r[0]=.5;r[90]=.8
        s=sectors(scan(ranges=r));assert s[0]==.5 and s[2]==.8 and s[4]==3
    def test_rotated_scan_origin(self):
        r=[3.]*360;r[180]=.6
        assert sectors(scan(ranges=r,angle_min=-math.pi))[0]==.6
    def test_different_resolution(self):
        r=[3.]*720;r[360]=.7
        assert sectors(scan(ranges=r,n=720))[4]==.7
    def test_infinity_is_clear_but_needs_some_returns(self):
        r=[math.inf]*360;assert sectors(scan(ranges=r)) is None
        r[100:110]=[1.]*10;assert sectors(scan(ranges=r))[0]==3.5
    @pytest.mark.parametrize('bad',[-math.inf,.05])
    def test_impossible_reading_rejects_scan(self,bad):
        r=[3.]*360;r[5]=bad;assert sectors(scan(ranges=r)) is None
    def test_missing_sector_rejects_scan(self):
        r=[3.]*360;r[60:130]=[math.nan]*70;assert sectors(scan(ranges=r)) is None
    def test_partial_coverage(self):assert sectors(scan(angle_increment=.005)) is None
    def test_empty(self):assert sectors(scan(ranges=[])) is None

class TestGate:
    def run(self,facility,cmd=(.2,0),points=OPEN,now=10.,p=START,source='nav2',age=.1,healthy=True,gate=None):
        return (gate or Gate()).filter(now,healthy,source,age,cmd,points,p,facility)
    def test_clear(self,facility):assert self.run(facility)==(.2,0,'CLEAR','Path clear')
    @pytest.mark.parametrize('over,state',[(dict(healthy=False),'SENSOR_FAULT'),(dict(points=None),'SENSOR_FAULT'),(dict(p=None),'SENSOR_FAULT'),
        (dict(source=''),'CLEAR'),(dict(age=.4),'STOP'),(dict(age=-1),'STOP'),(dict(cmd=(math.nan,0)),'STOP'),(dict(cmd=(.1,math.inf)),'STOP')])
    def test_stops(self,facility,over,state):
        v,w,got,_=self.run(facility,**over);assert (v,w,got)==(0,0,state)
    def test_estop_latches_over_everything(self,facility):
        g=Gate();g.estop=True
        for source in ('nav2','manual','dock','tracking','recovery','patrol'):assert self.run(facility,gate=g,source=source)[:3]==(0,0,'E_STOP')
    def test_obstacle_hysteresis_and_dwell(self,facility):
        g=Gate();near=returns
        assert self.run(facility,gate=g,points=near(.42))[2]=='STOP'
        assert self.run(facility,gate=g,points=near(.49),now=11)[2]=='STOP'
        assert self.run(facility,gate=g,points=near(.9),now=11.1)[3]=='Clearance dwell'
        assert self.run(facility,gate=g,points=near(.9),now=12)[0]>0
    def test_turns_away_from_a_corner_without_driving(self,facility):
        assert self.run(facility,cmd=(.15,.5),points=returns(.42))==(0.,.5,'CAUTION','Turning only')
    def test_straight_at_an_obstacle_stays_a_full_stop(self,facility):
        for w in (0.,.05):assert self.run(facility,cmd=(.15,w),points=returns(.42))==(0.,0.,'STOP','Obstacle')
    def test_no_turn_when_the_body_would_touch(self,facility):
        points=np.vstack([returns(.42),[[-.22,.215]]])  # and one return beside the tail
        assert sweeps(points,0.,-.5) and self.run(facility,cmd=(.15,-.5),points=points)==(0.,0.,'STOP','Obstacle')
    def test_first_small_step_of_a_ramped_turn_is_allowed(self,facility):
        got=Gate().filter(10.,True,'nav2',.1,(.15,.03),returns(.42),START,facility,.4);assert got==(0.,.03,'CAUTION','Turning only')
    def test_slows_before_stopping(self,facility):
        v,_,state,_=self.run(facility,points=returns(.6));assert 0<v<.2 and state=='CAUTION'
    def test_reverse_checks_the_rear(self,facility):
        s=returns(rear=.3)
        assert self.run(facility,points=s,cmd=(-.1,0),p=(3,0,0))[2]=='STOP'
        assert self.run(facility,points=s,cmd=(.1,0))[0]>0
    def test_cross_aisle_between_racks_is_passable(self,facility):
        assert self.run(facility,points=returns(side=.33),p=(2,1.5,math.pi/2))[:3]==(.2,0,'CLEAR')
    def test_steering_into_a_rack_side_stops(self,facility):
        assert self.run(facility,points=returns(side=.25),cmd=(.2,.8),p=(2,1.5,math.pi/2))[3]=='Turn clearance'
    def test_turn_needs_swept_clearance(self,facility):
        assert self.run(facility,points=returns(side=.21),cmd=(0,.5))[3]=='Turn clearance'
        assert self.run(facility,points=returns(side=.4),cmd=(0,.5))[1]==.5
    def test_thin_pole_beside_the_sensor_axis_stops(self,facility):
        assert self.run(facility,points=np.vstack((OPEN,[(.3,.18)])))[3]=='Obstacle'
    def test_may_back_away_from_something_touching_the_padding(self,facility):
        s=np.vstack((OPEN,[(.11,0.)]))
        assert self.run(facility,points=s,cmd=(.1,0))[0]==0
        assert self.run(facility,points=s,cmd=(-.1,0),p=(3,0,0))[0]<0
    def test_speed_cap_keeps_curvature(self,facility):
        v,w,_,_=self.run(facility,cmd=(.4,.4));assert v==pytest.approx(.2) and w==pytest.approx(.2)
    def test_stop_clearance_has_a_floor(self):assert Gate(.1).stop==.4
    def test_keepout_ahead(self,facility):
        assert self.run(facility,p=(8,3.0,math.pi/2))[3]=='Keepout or boundary'
    def test_operator_keepout(self,facility):
        assert self.run(facility)[0]>0
        facility['keepouts']={'Spill':[.5,-.3,1,.3]}
        assert self.run(facility)[3]=='Keepout or boundary'
    def test_can_leave_a_margin_but_not_go_deeper(self,facility):
        inside=(8,3.35,-math.pi/2);assert not permitted(inside,facility,.34)
        assert self.run(facility,p=inside)[0]>0
        assert self.run(facility,p=(8,3.35,math.pi/2))[0]==0

def test_intrusion_depth(facility):
    assert intrusion((0,0),facility)==0
    assert intrusion((8,3.38),facility,.32)==pytest.approx(.1)

def test_cloud_is_in_the_base_frame():
    r=[math.inf]*360;r[0]=1.;r[90]=.5
    c=cloud(scan(ranges=r));assert c.shape==(2,2)
    assert c[0]==pytest.approx((.936,0)) and c[1]==pytest.approx((-.064,.5),abs=.01)
    assert ahead(c,1)==pytest.approx(1) and ahead(c,-1)==math.inf

def test_sighted_range_reads_the_prop_not_the_wall_behind():
    wall=[(3.,y) for y in np.linspace(-2,2,81)];prop=[(1.5,y) for y in np.linspace(.24,.56,9)]
    b=math.atan2(.4,1.5-.076);error=-math.tan(b)/.603;width=.32/1.424/.603/2
    d=sighted_range(np.array(wall+prop),error,width)
    assert .076+d*math.cos(b)==pytest.approx(1.66,abs=.08) and d*math.sin(b)==pytest.approx(.4,abs=.08)
    assert sighted_range(np.zeros((0,2)),0.,.1)==-1
