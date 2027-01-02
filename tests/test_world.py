# SPDX-License-Identifier: Apache-2.0
import math
import xml.etree.ElementTree as ET
import pytest
from sentinelx.common import SHARE
from sentinelx.control import permitted
from sentinelx.evaluation import Drift,Episodes,other,spread
from sentinelx.world import generate,scenario

def test_world_matches_facility(facility):
    w=ET.fromstring(generate(facility,SHARE/'resources',[0,0,0]))[0]
    names=[m.get('name') for m in w.findall('model')]
    assert len(names)==len(set(names)) and {*facility['racks'],'dock','restricted','turtlebot3_waffle_pi'}<=set(names)
    plugins={p.get('name').split('::')[-1] for p in w.findall('plugin')}
    assert {'Physics','Sensors','Imu','Contact','UserCommands','SceneBroadcaster'}<=plugins
    for p in w.iter('albedo_map'):assert (SHARE/'resources'/p.text.split('/')[-1]).is_file()

def test_all_outer_robot_parts_report_contact(facility):
    w=ET.fromstring(generate(facility,SHARE/'resources',[0,0,0]))[0]
    robot=next(m for m in w.findall('model') if m.get('name')=='turtlebot3_waffle_pi')
    covered={s.find('contact/collision').text for s in robot.iter('sensor') if s.get('type')=='contact'}
    assert {'base_collision','wheel_left_collision','wheel_right_collision'}<=covered

@pytest.mark.parametrize('kind',['yellow','red','tagged','blocked','cart','pair'])
def test_scenarios_are_seeded(facility,kind):
    a=scenario(facility,kind,3,SHARE/'resources')
    assert a==scenario(facility,kind,3,SHARE/'resources')!=scenario(facility,kind,4,SHARE/'resources')
    assert ET.fromstring(a).find('.//collision') is not None

def test_scenarios_spawn_in_the_open(facility):
    for p in facility['scenarios'].values():assert permitted(p,facility)

def test_contact_episodes():
    e=Episodes()
    for t in (1,1.1,1.2,3):e.add('R01',t)
    e.add('cart',3);assert e.count==3

def test_floor_is_not_a_collision():
    assert other(('turtlebot3_waffle_pi::wheel_left_link::wheel_left_collision','facility::body::floor')) is None
    assert other(('R01::body::plinth','turtlebot3_waffle_pi::base_link::base_collision'))=='R01'
    assert other(('turtlebot3_waffle_pi::base_link::base_collision','facility::body::wall0'))=='facility'

def test_spread():
    assert spread([]) is None
    assert spread([3,4])['rmse']==pytest.approx(12.5**.5)

def test_drift_measures_position_and_heading():
    d=Drift();assert d.now()==(-1.,-1.)
    d.add((3.,4.,3.1),(0.,0.,-3.1));assert d.now()==pytest.approx((5.,2*math.pi-6.2))
