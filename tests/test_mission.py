"""State machine rules with the pipeline, Gazebo fixtures and Nav2 replaced. Live behavior is in scripts/acceptance."""
import json,math
import pytest,rclpy
from sentinelx import mission as M
from sentinelx.common import F,pose,wall
from sentinelx_interfaces.msg import Detection,SafetyStatus
from sentinelx_interfaces.srv import Command
from conftest import occupancy
import numpy as np

class FakeWatch:
    def __init__(self,*a):self.active=True;self.alive=wall();self.restarts=0
    def silence(self):return wall()-self.alive
class FakeNav:
    def __init__(self,node):self.reset();self.watch=FakeWatch()
    def reset(self):self.status='idle';self.goals=[];self.cancels=0;self.ready=True;self.reason='';self.goal=None;self.remaining=-1.;self.recoveries=0
    busy=property(lambda s:s.status in ('requesting','active','canceling'))
    def start(self,g):
        if self.busy:return False
        self.goals.append(g);self.status='active';return True
    def cancel(self):
        if self.busy:self.cancels+=1;self.status='canceling'
    handle=None
    def overdue(self):return False

@pytest.fixture
def m(monkeypatch,tmp_path):
    for k,v in dict(SX_MODE='nav2',SX_REV='unit',SX_SCENARIO='clear').items():monkeypatch.setenv(k,v)
    monkeypatch.setattr(M,'Watch',FakeWatch);monkeypatch.setattr(M,'Navigator',FakeNav);monkeypatch.setattr(M,'Ledger',lambda:__import__('sentinelx.records',fromlist=['Ledger']).Ledger(tmp_path))
    monkeypatch.setattr(M,'Fixtures',lambda:type('X',(),dict(tick=lambda *a:None,set=lambda *a:a[1]))())
    monkeypatch.setattr(M.Pipeline,'start',lambda *a:None)
    monkeypatch.setattr(M.Pipeline,'run',lambda *a:None)  # no test may launch real servers
    rclpy.init(domain_id=77);n=M.Mission();n.clock_s=100.
    monkeypatch.setattr(n,'sim',lambda:n.clock_s)
    n.loc.grid=M.__dict__.get('Grid') or __import__('sentinelx.maps',fromlist=['Grid']).Grid(occupancy(np.zeros((180,224)),origin=(-1.6,-4.5,0)))
    n.loc.tick=lambda:None;n.loc.base=(0.,0.,0.);n.loc.p=(0.,0.,0.);n.last=100.
    n.state='IDLE';fresh(n)
    yield n
    n.pool.shutdown();n.destroy_node();rclpy.try_shutdown()

def fresh(n,state='CLEAR',reason='Path clear'):
    n.safe=SafetyStatus(state=state,reason=reason,sectors=[3.]*8,source=n.source);n.last_safe=n.vision_time=wall()
def tick(n,count=1,dt=.1,**safe):
    for _ in range(count):n.clock_s+=dt;fresh(n,**safe);n.safe.source='';n.tick()
def ask(n,command,**a):return n.command(Command.Request(command=command,arguments=json.dumps(a)),Command.Response())
def finish(n,status):n.nav.status=status

def test_start_sends_one_goal(m):
    assert ask(m,'start').accepted;tick(m,3)
    assert m.state=='PATROLLING' and m.source=='nav2' and len(m.nav.goals)==1

@pytest.mark.parametrize('setup',[lambda m:setattr(m.loc,'p',None),lambda m:setattr(m.nav,'ready',False),lambda m:setattr(m,'vision_time',-9),lambda m:setattr(m.safe,'state','E_STOP')])
def test_start_needs_ready_inputs(m,setup):
    setup(m);r=ask(m,'start');assert not r.accepted and r.detail and m.state=='IDLE'

def test_checkpoint_needs_nav2_success_and_pose(m):
    # Nav2 says it arrived but the pose disagrees: ask again twice, then report a fault. Never count the checkpoint.
    ask(m,'start');tick(m,2);finish(m,'succeeded');tick(m,1)
    assert m.state=='RESUMING' and m.idx==0 and 'again' in m.reason
    for _ in range(40):
        if m.nav.status=='active':finish(m,'succeeded')
        tick(m,1)
    assert m.state=='FAULT' and 'tolerance' in m.reason and m.idx==0 and not m.done and len(m.nav.goals)==3

def test_nav2_failure_far_from_the_goal_is_a_fault(m):
    ask(m,'start');tick(m,2);finish(m,'failed');tick(m,1);assert m.state=='FAULT' and len(m.nav.goals)==1

def test_nav2_failure_at_the_goal_is_tried_again(m):
    ask(m,'start');tick(m,2);x,y,h=m.place('R01');m.loc.p=(x-.3,y,h);finish(m,'failed');tick(m,8)
    assert m.state=='PATROLLING' and len(m.nav.goals)==2

def test_second_attempt_can_still_arrive(m):
    ask(m,'start');tick(m,2);finish(m,'succeeded');tick(m,8);assert len(m.nav.goals)==2
    m.loc.p=m.place('R01');finish(m,'succeeded');tick(m,7);assert m.idx==1 and m.retries==0

def test_checkpoint_after_dwell(m):
    ask(m,'start');tick(m,2);m.loc.p=m.place('R01');finish(m,'succeeded');tick(m,3)
    assert m.idx==0;tick(m,4);assert m.idx==1 and m.done=={'R01'}

def confirmed(m,kind='package'):
    d=Detection(kind=kind,marker='',quality=.9,error=0.,range_m=-1.,box=[300,200,40,40],confirmed=True)
    m.hits=[d];m.frame_time=m.clock_s;m.images[m.clock_s]=b'jpeg';m.observe=lambda d:(dict(kind=d.kind,marker='',pose=[0,0,0],target=None,bearing=0,range_m=None,quality=.9,sim=1.,zone='A',revision='unit',severity='Medium',run=m.run_id),b'jpeg')

def test_incident_waits_for_cancellation_before_precision_control(m):
    ask(m,'start');tick(m,2);confirmed(m);tick(m)
    assert m.state=='RESUMING' and m.nav.cancels==1 and m.source==''
    tick(m,12);assert m.state=='RESUMING' and m.source==''
    finish(m,'canceled');tick(m);assert m.state=='INVESTIGATING'
    tick(m);assert m.source=='tracking' and m.idx==0 and m.run_id

def test_evidence_then_resume(m):
    ask(m,'start');tick(m,2);confirmed(m);tick(m);finish(m,'canceled');tick(m,7);fresh(m)
    m.safe.sectors=[.9]*8;m.precision(.1);assert m.state=='REPORTING'
    m.job.result(5);tick(m,8);assert m.state=='PATROLLING' and m.idx==0 and len(m.db.rows())==1

def test_failed_storage_is_a_fault(m,monkeypatch):
    ask(m,'start');tick(m,2);confirmed(m);tick(m);finish(m,'canceled');tick(m,7)
    monkeypatch.setattr(m.db,'record',lambda *a:(_ for _ in ()).throw(OSError('disk full')))
    m.report('x');m.job.exception(5);tick(m);assert m.state=='FAULT' and 'disk full' in m.reason

def test_hazard_first(m):
    ask(m,'start');tick(m,2);confirmed(m,'package');a=m.hits[0];confirmed(m,'hazard');m.hits=[a,m.hits[0]];tick(m)
    assert m.target==('hazard','')

def test_estop_keeps_progress_and_needs_resume(m):
    ask(m,'start');tick(m,2);m.idx=3;run=m.run_id
    tick(m,1,state='E_STOP',reason='Emergency stop latched');assert m.state=='PAUSED' and m.source==''
    finish(m,'canceled');tick(m,5);assert m.state=='PAUSED' and (m.idx,m.run_id)==(3,run)
    assert ask(m,'resume').accepted and m.state=='PATROLLING'

def test_brief_loss_holds_and_lasting_loss_pauses(m,monkeypatch):
    clock=[wall()];monkeypatch.setattr(M,'wall',lambda:clock[0])
    def step(s):clock[0]+=s;m.clock_s+=.1;m.last_safe=m.vision_time=clock[0];m.tick()
    ask(m,'start');step(.1);step(.1);m.loc.p=None
    step(.1);assert m.state=='PATROLLING' and m.source==''
    step(.5);assert m.state=='PATROLLING'
    step(1.2);assert m.state=='PAUSED' and m.reason.startswith('Lost')

def test_clock_jump_back_pauses_at_once(m):
    ask(m,'start');tick(m,2);m.clock_s=5.;fresh(m);m.tick();assert m.state=='PAUSED' and 'clock' in m.reason

def test_low_battery_saves_route(m):
    ask(m,'start');tick(m,2);m.idx=2;m.battery=.19;tick(m);finish(m,'canceled');tick(m,7)
    assert m.state=='RETURNING_TO_BASE' and m.resume and m.idx==2
    finish(m,'succeeded');m.transition('CHARGING');m.battery=.95;tick(m,8)
    assert m.state=='PATROLLING' and m.idx==2

def test_persistent_blockage_is_reported_once_then_faults(m):
    ask(m,'start')
    for _ in range(400):
        tick(m,1,state='STOP',reason='Obstacle' if m.state=='PATROLLING' else 'Stationary')
        if m.nav.status=='canceling':finish(m,'canceled')
        if m.job:m.job.result(5)
        if m.state=='FAULT':break
    assert m.state=='FAULT' and m.reason=='Persistent blockage'
    assert [(r['kind'],r['count']) for r in m.db.rows()]==[('blockage',1)]

def test_commands_refused_while_moving(m):
    ask(m,'start');tick(m,2)
    for c,a in [('mode',dict(mode='pid_baseline')),('scenario',dict(kind='red')),('configure',dict(speed_limit=.1)),('goal',dict(pose=[1,0,0])),('site',{})]:assert not ask(m,c,**a).accepted

@pytest.mark.parametrize('p',[[1,1.5,0],[8,4,0],[99,0,0],[1,0],[1,'0',0],None])
def test_bad_goals(m,p):
    if p==[1,1.5,0]:
        a=np.zeros((180,224));a[108:135,40:66]=100
        from sentinelx.maps import Grid
        m.loc.grid=Grid(occupancy(a,origin=(-1.6,-4.5,0)))
    assert not ask(m,'goal',pose=p).accepted

def test_operator_waypoint_is_nav2_only(m):
    m.site.data['waypoints']={'Bay':[3.,0.,0.]};assert 'Bay' in m.stops()
    m.mode='pid_baseline';assert 'Bay' not in m.stops()

@pytest.mark.parametrize('part,pick',[('navigation',lambda m:m.nav.watch),('map',lambda m:m.localizer)])
def test_hung_group_is_restarted_a_bounded_number_of_times(m,part,pick):
    calls=[];m.pipeline.restart=lambda *a:calls.append(a);w=pick(m);w.active=False
    for _ in range(12):
        w.alive=-1e6;m.loc.p=(0.,0.,0.);tick(m)
        if m.job:m.job.result(5)
    assert calls==[(part,'nav2','unit')]*3 and m.state=='FAULT'

def test_nav2_death_during_patrol_pauses_with_progress(m):
    ask(m,'start');tick(m,2);m.idx=2;m.nav.watch.active=False;m.nav.watch.alive=-1e6;tick(m)
    assert m.state=='PAUSED' and m.idx==2 and m.run_id and not m.nav.busy

def test_camera_loss_holds_then_pauses(m,monkeypatch):
    clock=[wall()];monkeypatch.setattr(M,'wall',lambda:clock[0])
    def step(s):clock[0]+=s;m.clock_s+=.1;m.last_safe=clock[0];m.tick()
    ask(m,'start');m.vision_time=clock[0];step(.1);step(.1)
    step(1.2);assert m.state=='PATROLLING' and m.source==''
    step(1.);assert m.state=='PATROLLING'
    step(.8);assert m.state=='PAUSED' and m.reason=='Lost camera'

def test_one_missed_frame_does_not_end_an_approach(m):
    ask(m,'start');tick(m,2);confirmed(m);tick(m);finish(m,'canceled');tick(m,7);m.safe.sectors=[3.]*8
    hits=m.hits
    for _ in range(50):tick(m)
    assert m.state=='INVESTIGATING';m.hits=[];tick(m,3);assert m.state=='INVESTIGATING'
    m.hits=hits;tick(m,2);assert m.state=='INVESTIGATING'
    m.hits=[]
    for _ in range(45):
        tick(m)
        if m.job:m.job.result(5)
    assert len(m.db.rows())==1 and 'Limited' in m.db.rows()[0]['note']

def test_second_prop_of_one_color_is_not_suppressed(m):
    def recent(kind,target,bearing=0.):return m.recent((kind,''),dict(target=target,pose=(0.,0.,0.),bearing=bearing))
    m.seen=[(('package',''),m.sim(),(2.4,-.6))]
    assert recent('package',(2.5,-.5)) and not recent('package',(3.8,.6)) and not recent('hazard',(2.4,-.6))
    # Without a range, direction decides.
    assert recent('package',None,-.24) and not recent('package',None,.3)
    m.clock_s+=40;assert recent('package',(2.4,-.6))
    m.clock_s+=10;assert not recent('package',(2.4,-.6))

def test_second_prop_in_view_is_investigated_next(m):
    ask(m,'start');tick(m,2)
    def see(kind,target):
        d=Detection(kind=kind,marker='',quality=.9,error=0.,range_m=-1.,box=[300,200,40,40],confirmed=True);return d,target
    props=dict(package=(2.4,-.6),hazard=(3.8,.6));confirmed(m)
    m.hits=[see(k,v)[0] for k,v in props.items()];base=m.observe
    def observe(d):
        o,i=base(d);return {**o,'target':props[d.kind]},i
    m.observe=observe;tick(m);assert m.target[0]=='hazard'
    finish(m,'canceled');tick(m,7);fresh(m);m.hits=[];m.report('x');m.job.result(5);tick(m)
    assert m.state=='RESUMING' and m.pending=='INVESTIGATING' and m.target[0]=='package'
    tick(m,8);assert m.state=='INVESTIGATING' and m.channels and m.source=='tracking'
    m.report('y');m.job.result(5);tick(m,8);assert m.state=='PATROLLING' and len(m.db.rows())==2

def test_saving_over_a_revision_is_refused_without_a_fault(m):
    m.mode='mapping';r=ask(m,'save',revision='west');assert not r.accepted and 'exists' in r.detail and m.state=='IDLE'

def test_exploration_waits_for_the_first_useful_map(m):
    m.mode='mapping';m.state='MAPPING';answers=[None]*5+[(2.,0.,0.)];m.loc.grid.frontier=lambda *a:answers.pop(0) if answers else None
    assert ask(m,'explore').accepted;tick(m,4);assert m.state=='EXPLORING' and not m.nav.goals
    tick(m,3);assert m.nav.goals==[(2.,0.,0.)]

def test_exploration_looks_around_before_giving_up(m):
    m.mode='mapping';m.state='MAPPING';m.loc.grid.frontier=lambda *a:None;turns=[];m.send=lambda k,v,w:turns.append((k,v,w)) or setattr(m,'source',k)
    assert ask(m,'explore').accepted;tick(m,15);assert not turns
    tick(m,100);assert turns and all(t==('recovery',.1,0.) for t in turns) and m.state=='EXPLORING'
    turns.clear()
    for _ in range(5):m.clock_s+=.1;fresh(m);m.safe.sectors=[.6]*8;m.safe.source='';m.tick()
    assert turns and all(t==('recovery',0.,.4) for t in turns)
    tick(m,120);assert m.state=='MAPPING' and 'frontier' in m.reason
    turns.clear();m.banned=[(1.,0.,0.)];m.transition('EXPLORING');tick(m,90);assert m.state=='MAPPING' and not turns

def test_pid_baseline_detours_around_a_remembered_obstacle(m):
    m.mode='pid_baseline';m.loc.mode='pid_baseline';assert ask(m,'start',route=['R04']).accepted,m.reason
    tick(m,2);m.loc.p=m.loc.base=(2.8,0.,0.);m.path=['R02','R04'];m.previous='C2'
    tick(m,16,state='STOP',reason='Obstacle')
    for _ in range(40):
        tick(m,1);__import__('time').sleep(.02)
        if m.state=='PATROLLING' and m.path and m.path[0]=='C2':break
    assert m.path[0]=='C2' and m.path[-1]=='R04' and 'R02' not in m.path,(m.state,m.reason,m.path)

def corner(y):
    """A scan with one rack corner at (0.25, y) in the base frame and open space elsewhere."""
    from sensor_msgs.msg import LaserScan
    from sentinelx.control import LIDAR
    n=360;a=math.atan2(y,.25-LIDAR);r=[3.]*n
    for k in range(-2,3):r[(round(a/(2*math.pi)*n)+k)%n]=math.hypot(.25-LIDAR,y)
    return LaserScan(angle_min=0.,angle_increment=2*math.pi/n,range_min=.12,range_max=3.5,ranges=r)

@pytest.mark.parametrize('side',[1,-1])
def test_pid_baseline_turns_away_from_a_corner(m,side):
    m.mode='pid_baseline';m.loc.mode='pid_baseline';assert ask(m,'start',route=['R04']).accepted;tick(m,2)
    sent=[];m.send=lambda c,v,w:sent.append((v,w));m.scan=corner(.16*side)
    tick(m,1,state='STOP',reason='Obstacle');assert sent[-1][0]==0 and sent[-1][1]*side<0
    for _ in range(12):tick(m,12,state='STOP',reason='Obstacle')
    assert m.swings<=6

def test_clearance_dwell_does_not_reset_the_blockage_timer(m):
    m.mode='pid_baseline';m.loc.mode='pid_baseline';assert ask(m,'start',route=['R04']).accepted;tick(m,2)
    for _ in range(10):
        if m.state!='PATROLLING':break
        tick(m,1,state='STOP',reason='Obstacle');tick(m,1,state='STOP',reason='Clearance dwell')
    assert m.state=='REPORTING' and m.metrics['blocked']==1

def test_manual_works_again_after_a_short_sensor_loss(m):
    assert ask(m,'manual').accepted;tick(m,1);assert m.source=='manual'
    tick(m,1,state='SENSOR_FAULT',reason='Check scan');assert m.source=='' and m.state=='MANUAL'
    tick(m,1);assert m.source=='manual'

def test_amcl_silence_counts_from_the_start_of_movement():
    from sentinelx.location import Location
    l=Location.__new__(Location);l.amcl_seen=wall()-60;l.speed=.2
    l.moved=wall();assert not l.silent()
    l.moved=wall()-6;assert l.silent()
    l.amcl_seen=wall();assert not l.silent()
    l.amcl_seen=wall()-60;l.speed=0.;assert not l.silent()

def test_rviz_goal_passes_the_same_checks(m):
    from geometry_msgs.msg import PoseStamped
    from sentinelx.common import pose
    def goal(x,y,frame='map'):
        g=PoseStamped(pose=pose(x,y,0.));g.header.frame_id=frame;m.pointed(g)
    goal(2.,0.,'odom');assert m.state=='IDLE' and 'declined' in m.reason
    m.loc.grid.valid=lambda *a:False;goal(1.,1.5);assert m.state=='IDLE' and 'declined' in m.reason
    m.loc.grid.valid=lambda *a:True;goal(2.,0.);assert m.state=='NAVIGATING' and m.single[:2]==(2.,0.)
    goal(3.,0.);assert m.state=='NAVIGATING' and m.single[:2]==(2.,0.)

@pytest.mark.parametrize('aim,first',[(.3,-1),(-.3,1)])
def test_lost_target_is_searched_where_it_was_last_seen(m,aim,first):
    import math
    ask(m,'start');tick(m,2);m.state='INVESTIGATING';m.target=('package','');m.spot=None;m.hits=[];m.aim=aim;m.entered=m.sighted=m.clock_s;m.reach=2.
    turns=[];m.send=lambda k,v,w:turns.append(w);tick(m,30)
    moved=[w for w in turns if w];assert math.copysign(1,moved[0])==first and math.copysign(1,moved[-1])==-first

@pytest.mark.parametrize('state,after',[('RETURNING_TO_BASE','RETURNING_TO_BASE'),('DOCKING','RETURNING_TO_BASE'),('IDLE','IDLE')])
def test_corrected_position_restarts_what_was_planned_from_the_wrong_one(m,state,after):
    sent=[];m.loc.seed=lambda p:sent.append(p);m.transition(state);found=[(0.,-.9,3.)];m.loc.verify=lambda scan:found.pop() if found else None
    tick(m,1);assert sent==[(0.,-.9,3.)] and 'corrected by 0.9 m' in m.reason and m.metrics['corrections']==1
    tick(m,8);assert m.state==after

def test_position_is_not_judged_while_it_is_being_set(m):
    asked=[];m.loc.verify=lambda scan:asked.append(1)
    for s in('LOCALIZING','REPORTING'):m.state=s;m.relocate()
    assert not asked

def test_position_check_runs_in_the_background(m):
    """Three poor matches start a search. The correction still holds after the robot has moved on."""
    import time
    from types import SimpleNamespace as N
    from sentinelx import location as L
    now=[500.];L_wall=L.wall;L.wall=lambda:now[0]
    try:
        loc=m.loc;loc.cov=.01;loc.spin=0.;loc.lookup=lambda *a:((1.,0.,0.),0.);loc.check_at=0.
        loc.grid=N(fit=lambda *a:.5,locate=lambda *a:(1.,-.9,0.),through=lambda *a:0.)
        from builtin_interfaces.msg import Time
        scan=N(ranges=[1.]*200,range_min=.1,range_max=3.,angle_min=0.,angle_increment=.03,header=N(stamp=Time(sec=100)))
        for _ in range(3):assert loc.verify(scan) is None;now[0]+=.6
        for _ in range(100):
            if loc.finding.done():break
            time.sleep(.01)
        loc.lookup=lambda *a:((1.5,0.,0.),0.);assert loc.verify(scan)==pytest.approx((1.5,-.9,0.))
        loc.grid=N(fit=lambda *a:.3,locate=lambda *a:None,through=lambda *a:.4);now[0]+=10
        for _ in range(4):loc.verify(scan);now[0]+=.6;time.sleep(.02)
        loc.odom_seen=now[0];assert loc.lost and 'does not match the map' in loc.missing()
    finally:L.wall=L_wall

def test_wedged_robot_drives_straight_out_before_it_turns(m):
    """Between racks the robot body does not fit a turn. Behind it is free, so it backs out and then tries again."""
    from types import SimpleNamespace as N
    import math
    def scan(side):
        r=[3.]*360;r[90]=side;r[0]=.5;return N(ranges=r,range_min=.1,range_max=3.5,angle_min=0.,angle_increment=math.pi/180)
    m.scan=scan(.19);assert ask(m,'home').accepted;tick(m,1);m.nav.status='active'
    tick(m,8,state='STOP',reason='Turn clearance');assert m.pending=='RECOVERY' or m.state=='RECOVERY'
    m.nav.status='canceled';tick(m,8);assert m.state=='RECOVERY'
    sent=[];m.send=lambda k,v,w:sent.append((k,round(v,2),w));tick(m,3);assert set(sent)=={('recovery',-.08,0)}
    m.scan=scan(.9);tick(m,30);assert m.state=='RETURNING_TO_BASE' and m.metrics['recoveries']==1
