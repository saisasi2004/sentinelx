# SPDX-License-Identifier: Apache-2.0
import json,sqlite3
import pytest
from sentinelx.records import Ledger,summary

def sighting(**over):
    o=dict(kind='package',marker='',pose=[1,0,0],target=[2.,.5],bearing=0.,quality=.9,sim=5.,zone='Aisles',revision='m1',severity='Medium',run='r');o.update(over);return o

@pytest.fixture
def db(tmp_path):return Ledger(tmp_path)

def test_repeat_sighting_updates_one_record(db):
    a=db.record(sighting(),b'one');b=db.record(sighting(target=[2.1,.5]),b'two')
    assert a['id']==b['id'] and b['count']==2 and b['first']==a['first']
    assert len(db.rows())==1 and len(db.history(a['id']))==2
    assert (db.path/'evidence'/a['image']).read_bytes()==b'one'

@pytest.mark.parametrize('other',[dict(target=[2.9,.5]),dict(kind='hazard'),dict(revision='m2'),dict(target=None,zone='Loading'),dict(marker='30')])
def test_distinct_incidents_stay_separate(db,other):
    db.record(sighting());db.record(sighting(**other));assert len(db.rows())==2

def test_marker_identity_beats_distance(db):
    db.record(sighting(marker='30'));assert db.record(sighting(marker='30',target=[8,3]))['count']==2

def test_status_lifecycle(db):
    k=db.record(sighting())['id']
    assert db.update(k,'ACKNOWLEDGED')['status']=='ACKNOWLEDGED'
    assert db.record(sighting())['status']=='ACKNOWLEDGED'
    db.update(k,'RESOLVED')
    with pytest.raises(ValueError):db.update(k,'ACKNOWLEDGED')
    for bad in [('nope','RESOLVED'),(k,'NEW')]:
        with pytest.raises(ValueError):db.update(*bad)
    assert db.record(sighting())['id']!=k

def test_survives_restart(tmp_path):
    k=Ledger(tmp_path).record(sighting(),b'x')['id'];assert Ledger(tmp_path).rows()[0]['id']==k

def test_failed_evidence_leaves_no_record(db,monkeypatch):
    monkeypatch.setattr('pathlib.Path.write_bytes',lambda *a:(_ for _ in ()).throw(OSError('full')))
    with pytest.raises(OSError):db.record(sighting(),b'x')
    assert db.rows()==[]

def test_quotes_are_data(db):
    db.record(sighting(zone="x'; DROP TABLE incidents;--"));assert len(db.rows())==1

def test_opens_a_version_1_database(tmp_path):
    with sqlite3.connect(tmp_path/'sentinel.db') as c:
        c.execute('CREATE TABLE runs(id TEXT PRIMARY KEY, updated REAL, payload TEXT)')
        c.execute('INSERT INTO runs VALUES(?,?,?)',('a',1,json.dumps(dict(run='a',mode='nav2'))))
    r=Ledger(tmp_path).rows('runs');assert r[0]['run']=='a' and r[0]['contacts'] is None

def test_evaluation_joins_its_run(db):
    db.run(dict(run='a',mode='nav2'));db.run(dict(run='b',mode='nav2'))
    db.evaluate('a',dict(contacts=0,localization=dict(rmse=.05,max=.1),odometry=None))
    rows={r['run']:r for r in db.rows('runs')}
    assert rows['a']['contacts']==0 and rows['a']['localization_rmse']==.05 and rows['a']['odometry_rmse'] is None
    assert rows['b']['contacts'] is None

def test_summary_reports_samples_and_spread():
    runs=[dict(mode='nav2',test=True,result='success',elapsed=e,contacts=c) for e,c in [(100,0),(110,None)]]
    runs+=[dict(mode='nav2',test=False,result='success',elapsed=1),dict(mode='nav2',test=True,result='canceled',elapsed=1),dict(mode='nav2',test=True,result='failure',elapsed=60)]
    s=summary(runs)['nav2']
    assert s['n']==3 and s['success']==pytest.approx(2/3)
    assert s['elapsed']['mean']==90 and s['contacts']==dict(n=1,mean=0,sd=None)
    assert summary([])['pid_baseline']['success'] is None

def test_same_prop_from_the_other_side_is_one_incident(db):
    db.record(sighting(pose=[1,0,0],bearing=-.4,target=[2.4,-.6]))
    assert db.record(sighting(pose=[4,0,3.1],bearing=.3,target=[2.55,-.5]))['count']==2
    assert db.record(sighting(pose=[4,0,3.1],bearing=.3,target=[3.8,.6]))['count']==1
