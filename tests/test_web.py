# SPDX-License-Identifier: Apache-2.0
import json
import pytest
from fastapi.testclient import TestClient
from starlette.testclient import WebSocketDenialResponse
from starlette.websockets import WebSocketDisconnect
from sentinelx.records import Ledger
from sentinelx.web import create_app

ORIGIN={'origin':'http://127.0.0.1:8080'}
# With only '/ws' the test client would use the host name testserver, which the server refuses.
WS='ws://127.0.0.1:8080/ws'
class Link:
    """Stands in for the ROS side and records what would be requested."""
    grids={'map':dict(w=1,h=1)};frames={'raw':b'jpeg'}
    def __init__(self):self.sent=[];self.refuse=False
    def snapshot(self):return dict(age={},events=[],rates={})
    def get_logger(self):
        import logging;return logging.getLogger('test')
    async def command(self,c,args):
        if self.refuse:raise ValueError('Pause first')
        self.sent.append((c,args));return 'ok'

@pytest.fixture
def app(tmp_path):
    link=Link();db=Ledger(tmp_path)
    return link,db,TestClient(create_app(link,db,8080),base_url='http://127.0.0.1:8080')

def ask(ws,**m):
    ws.send_text(json.dumps(m))
    while True:
        r=ws.receive_json()
        if 'id' in r:return r

def test_pages_and_config(app):
    _,_,c=app
    for p in ('/','/app.js','/map.js','/charts.js','/style.css','/icons/map.svg'):assert c.get(p).status_code==200,p
    cfg=c.get('/api/config').json();assert cfg['parameters']['stop_clearance']['min']==.4 and 'R01' in cfg['nodes']
    assert cfg['environment']=='west' and {'west','rooms'}<={e['id'] for e in cfg['environments'] if e['ready'] and e['name'] and e['checkpoints']} and cfg['started']>0
    assert {'route','scenarios','zones','racks','bounds','dock'}<=set(cfg['facility']) and 'keepouts' not in cfg['facility']

def test_browser_asks_for_the_newest_page(app):
    _,_,c=app
    for p in ('/','/app.js','/map.js','/charts.js','/style.css','/api/config'):assert c.get(p).headers['cache-control']=='no-cache',p
    assert c.get('/api/camera/raw').headers['cache-control']=='no-store'

def test_foreign_host_and_origin_are_refused(app):
    link,_,c=app
    assert c.get('/api/config',headers={'host':'evil.example'}).status_code==400
    for h in ({},{'origin':'http://evil.example'}):
        with pytest.raises(WebSocketDisconnect) as refused:
            with c.websocket_connect(WS,headers=h) as ws:ws.receive_json()
        assert refused.value.code==1008,'refused because of its origin, not for another reason'
    with pytest.raises(WebSocketDenialResponse):
        with c.websocket_connect('ws://evil.example/ws',headers=dict(ORIGIN)) as ws:ws.receive_json()
    assert link.sent==[]

def test_command_acknowledgement(app):
    link,_,c=app
    with c.websocket_connect(WS,headers=ORIGIN) as ws:
        assert ask(ws,id=1,command='start',args={})==dict(id=1,ok=True,detail='ok')
        link.refuse=True;r=ask(ws,id=2,command='start');assert not r['ok'] and r['detail']=='Pause first'

@pytest.mark.parametrize('bad',['[]','{"id":1}','{"id":"x","command":"start"}','{"id":1,"command":5}','{"id":1,"command":"start","args":[]}','nope'])
def test_malformed_commands(app,bad):
    link,_,c=app
    with c.websocket_connect(WS,headers=ORIGIN) as ws:
        ws.send_text(bad)
        while True:
            r=ws.receive_json()
            if 'ok' in r:break
        assert not r['ok'] and link.sent==[]

def test_one_manual_operator_and_stop_on_disconnect(app):
    link,_,c=app
    with c.websocket_connect(WS,headers=ORIGIN) as a:
        assert ask(a,id=1,command='manual')['ok']
        with c.websocket_connect(WS,headers=ORIGIN) as b:
            assert not ask(b,id=1,command='manual')['ok'] and not ask(b,id=2,command='drive',args=dict(v=.1,w=0))['ok']
            assert ask(b,id=3,command='estop')['ok']
        assert not ask(a,id=2,command='drive',args=dict(v=.1,w=0))['ok']
        assert ask(a,id=3,command='manual')['ok']
    assert link.sent[-1][0]=='pause'

def test_incident_update_needs_local_origin(app):
    _,db,c=app
    k=db.record(dict(kind='package',marker='',pose=[0,0,0],target=None,bearing=0,revision='m',zone='A'))['id']
    url=f'/api/incidents/{k}/ACKNOWLEDGED'
    assert c.post(url).status_code==403 and c.post(url,headers={'x-sentinel':'local','origin':'http://evil.example'}).status_code==403
    h={**ORIGIN,'x-sentinel':'local'}
    assert c.post(url,headers=h).json()['status']=='ACKNOWLEDGED'
    assert c.post(f'/api/incidents/{k}/DELETED',headers=h).status_code==409

def test_exports_match_records_and_filters(app):
    _,db,c=app
    for kind in ('package','hazard'):db.record(dict(kind=kind,marker='',pose=[0,0,0],target=None,bearing=0,revision='m',zone='A'))
    assert len(c.get('/api/records/incidents').json())==2
    assert [r['kind'] for r in c.get('/api/records/incidents?kind=hazard').json()]==['hazard']
    lines=c.get('/api/records/incidents?format=csv').text.strip().splitlines();assert len(lines)==3 and 'kind' in lines[0]
    assert c.get('/api/records/secrets').status_code==404

@pytest.mark.parametrize('name',['../sentinel.db','%2e%2e%2fsentinel.db','a.jpg','0'*32+'.jpg'])
def test_evidence_paths(app,name):assert app[2].get('/api/image/'+name).status_code==404
