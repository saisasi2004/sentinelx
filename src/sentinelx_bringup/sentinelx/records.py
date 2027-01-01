# SPDX-License-Identifier: Apache-2.0
import sqlite3,json,uuid,time,math,statistics
from contextlib import contextmanager
from .common import DATA

def flatten(e):
    """Evaluator results as run columns. None means the quantity was not measured."""
    e=e or {}
    loc,odo=e.get('localization') or {},e.get('odometry') or {}
    return dict(contacts=e.get('contacts'),touched=e.get('touched',[]),localization_rmse=loc.get('rmse'),localization_max=loc.get('max'),
        odometry_rmse=odo.get('rmse'),odometry_max=odo.get('max'),realtime_factor=e.get('realtime_factor'))

class Ledger:
    def __init__(self,path=DATA):
        self.path=path
        (path/'evidence').mkdir(parents=True,exist_ok=True)
        with self.db() as db:
            db.executescript("""
            PRAGMA journal_mode=WAL;
            CREATE TABLE IF NOT EXISTS incidents(id TEXT PRIMARY KEY, kind TEXT, revision TEXT, status TEXT, updated REAL, payload TEXT);
            CREATE TABLE IF NOT EXISTS history(id TEXT, ts REAL, payload TEXT);
            CREATE INDEX IF NOT EXISTS by_id ON history(id,ts);
            CREATE TABLE IF NOT EXISTS runs(id TEXT PRIMARY KEY, updated REAL, payload TEXT);
            CREATE TABLE IF NOT EXISTS evaluations(id TEXT PRIMARY KEY, updated REAL, payload TEXT);
            PRAGMA user_version=2;
            """)
    @contextmanager
    def db(self):
        db=sqlite3.connect(self.path/'sentinel.db',timeout=4)
        try:
            with db:yield db
        finally:db.close()
    def rows(self,table='incidents'):
        if table not in ('incidents','runs'):raise ValueError('Invalid collection')
        with self.db() as db:
            rows=[json.loads(r[0]) for r in db.execute(f'SELECT payload FROM {table} ORDER BY updated DESC')]
            if table=='incidents':return rows
            truth={k:json.loads(v) for k,v in db.execute('SELECT id,payload FROM evaluations')}
        return [{**r,**flatten(truth.get(r['run']))} for r in rows]
    def evaluate(self,run,report):
        with self.db() as db:db.execute('INSERT OR REPLACE INTO evaluations VALUES(?,?,?)',(run,time.time(),json.dumps(report)))
    def run(self,r):
        with self.db() as db:db.execute('INSERT OR REPLACE INTO runs VALUES(?,?,?)',(r['run'],time.time(),json.dumps(r)))
    def history(self,key):
        with self.db() as db:return [json.loads(r[0]) for r in db.execute('SELECT payload FROM history WHERE id=? ORDER BY ts DESC',(key,))]
    def update(self,key,status):
        if status not in ['ACKNOWLEDGED','RESOLVED']:raise ValueError('Invalid status')
        with self.db() as db:
            db.execute('BEGIN IMMEDIATE')
            row=db.execute('SELECT payload FROM incidents WHERE id=?',(key,)).fetchone()
            if not row:raise ValueError('Unknown record')
            rec=json.loads(row[0])
            if rec['status']=='RESOLVED':raise ValueError('Already resolved')
            rec.update(status=status,operator='local',changed=time.time())
            db.execute('UPDATE incidents SET status=?,payload=? WHERE id=?',(status,json.dumps(rec),key))
            db.execute('INSERT INTO history VALUES(?,?,?)',(key,rec['changed'],json.dumps(dict(status=status,operator='local',changed=rec['changed']))))
            return rec
    def record(self,obs,image=None):
        now=time.time()
        with self.db() as db:
            db.execute('BEGIN IMMEDIATE')
            prev=None
            for row, in db.execute("SELECT payload FROM incidents WHERE kind=? AND revision=? AND status!='RESOLVED' ORDER BY updated DESC",(obs['kind'],obs['revision'])):
                r=json.loads(row)
                if obs['marker']:
                    match=obs['marker']==r['marker']
                elif obs['target'] and r['target']:
                    # Positions on the same map identify an unresolved incident from any side.
                    match=math.dist(obs['target'][:2],r['target'][:2])<.45
                else:
                    match=obs['zone']==r['zone'] and now-r['last']<300 and math.dist((obs['target'] or obs['pose'])[:2],(r['target'] or r['pose'])[:2])<.35 and abs(obs['bearing']-r['bearing'])<.35
                if match:prev=r;break
            key=prev['id'] if prev else uuid.uuid4().hex
            file=None
            if image:
                file=uuid.uuid4().hex+'.jpg'
                (self.path/'evidence'/file).write_bytes(image)
            rec={**(prev or {}),**obs,'id':key,'last':now,'image':file,'first':prev['first'] if prev else now,'count':prev['count']+1 if prev else 1,'status':prev['status'] if prev else 'NEW'}
            db.execute('INSERT OR REPLACE INTO incidents VALUES(?,?,?,?,?,?)',(key,obs['kind'],obs['revision'],rec['status'],now,json.dumps(rec)))
            db.execute('INSERT INTO history VALUES(?,?,?)',(key,now,json.dumps(rec)))
            return rec

def summary(runs):
    result={}
    for mode in ['nav2','pid_baseline']:
        samples=[r for r in runs if r['mode']==mode and r.get('test') and r.get('result') in ['success','failure','timeout']]
        group=dict(n=len(samples),success=sum(r['result']=='success' for r in samples)/len(samples) if samples else None)
        for k in ['distance','elapsed','error','contacts','recoveries','response','localization_rmse','odometry_rmse']:
            values=[r[k] for r in samples if r.get(k) is not None]
            group[k]=dict(n=len(values),mean=statistics.mean(values) if values else None,sd=statistics.stdev(values) if len(values)>1 else None)
        result[mode]=group
    return result
