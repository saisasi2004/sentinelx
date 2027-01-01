# SPDX-License-Identifier: Apache-2.0
"""Explore a warehouse first, then check its checkpoints on the map that came out of it.

It only gives the commands an operator could give, so every check in Mission.dispatch applies to them as well.
"""
from .common import DATA,F,SHARE,os,wall

# Seconds that a step may be refused, for example because Nav2 is still starting, before the sequence gives up.
PATIENCE=dict(explore=180,save=60,load=60,locate=90,patrol=150)
# After these requests the operator is in charge again. During the patrol the normal buttons apply, and setting the
# position only helps.
TAKEOVER={'pause','cancel','mode','manual','explore','survey','goal','start','home','save'}

class Inspection:
    def __init__(self,mission):
        self.m=mission
        self.step='';self.note='';self.map='';self.skipped=[];self.next=0.
    @property
    def active(self):return self.step in PATIENCE
    def status(self):return dict(step=self.step,note=self.note,map=self.map,skipped=self.skipped)
    def begin(self):
        if os.getenv('SX_FRONTIER','true')!='true':raise ValueError('Frontier disabled at launch')
        if self.m.mode!='mapping':raise ValueError('Load an environment first. Exploring needs the live map')
        self.map='';self.skipped=[];self.losses=self.rounds=0
        self.go('explore')
    def go(self,step):
        self.step=step;self.note='';self.begun=False;self.since=wall()
        self.m.get_logger().info('Inspection step: '+step)
    def stop(self,why):
        self.m.get_logger().warning(f'Inspection stopped at {self.step}: {why}')
        self.note=f'Stopped at the step "{self.step}". {why}';self.step='stopped'
    def takeover(self,command):
        if self.active and command in TAKEOVER and not (self.step=='patrol' and self.begun):self.stop('The operator took over')
    def tick(self):
        m=self.m
        if not self.active or m.job or m.switching or wall()<self.next:return
        self.next=wall()+.4
        if self.step!='patrol' and m.state in ('PAUSED','FAULT'):
            if self.step!='explore' or m.state=='FAULT' or not m.reason.startswith('Lost ') or self.losses>=3:return self.stop(m.reason)
            # A short sensor loss while exploring costs nothing: the live map is still there, so it explores on.
            self.losses+=1;self.begun=False;self.since=wall();m.transition('MAPPING',m.reason)
        try:getattr(self,self.step)()
        except ValueError as exc:
            self.note=str(exc)
            if wall()-self.since>PATIENCE[self.step]:self.stop(str(exc))
    def explore(self):
        m=self.m
        if not self.begun:
            if m.state=='INITIALIZING':raise ValueError('Waiting for Gazebo and the live map')
            m.dispatch('explore',{});self.begun=True;self.note='Driving to places it has not seen'
        elif m.state=='MAPPING':
            # Nothing is left to explore, or the time limit of one round ended it. Then more rounds look for the rest.
            if m.reason=='Exploration deadline' and self.rounds<2 and len(self.found())<len(F['route']):
                self.rounds+=1;self.begun=False;self.since=wall()
            else:self.go('save')
        else:self.since=wall()  # still driving, so its patience starts when it ends
    def save(self):
        if not self.begun:
            self.map=self.free_name()
            self.m.dispatch('save',dict(revision=self.map));self.begun=True
        elif (DATA/'maps'/self.map/'revision.json').is_file():self.go('load')
        else:raise ValueError('The map was not written')
    def load(self):
        m=self.m
        if not self.begun:
            pose=m.loc.p
            if pose is None:raise ValueError('Waiting for the position')
            # Same map frame, and the robot stands still until AMCL takes over, so this is also its place on the saved map.
            # The mission gives it to AMCL.
            m.dispatch('mode',dict(mode='nav2',revision=self.map));m.known=pose;self.begun=True
        elif m.mode=='nav2' and m.rev==self.map:self.go('locate')
        else:raise ValueError('The map was not loaded')
    def locate(self):
        if self.m.state!='IDLE':raise ValueError('Waiting for AMCL')
        self.go('patrol')
    def patrol(self):
        m=self.m
        if not self.begun:
            found=self.found()
            if not found:return self.stop('No checkpoint can be reached on the explored map')
            m.dispatch('start',dict(route=found))
            self.skipped=[k for k in F['route'] if k not in found];m.metrics['skipped']=self.skipped
            self.begun=True;self.note=''
        elif m.state=='MISSION_COMPLETE':
            tags=', '.join(f'R{int(t):02d}' for t in m.metrics.get('rack_tags',[]))
            self.note=f'Checked {len(set(m.route))} of {len(set(F["route"]))} checkpoints. Rack markers read: {tags or "none"}';self.step='done'
            m.get_logger().info('Inspection done. '+self.note)
        elif not m.run_id:self.stop(m.reason)
    def found(self):
        """The checkpoints, in route order, that the robot can reach on the map it has now."""
        m=self.m
        if m.loc.grid is None or m.loc.p is None:raise ValueError('Waiting for the position')
        return m.loc.grid.reachable(m.loc.p,{k:m.place(k) for k in F['route']})
    def free_name(self):
        """The next unused name, for example rooms-1. A saved map is never overwritten."""
        name=os.getenv('SX_ENVIRONMENT','') or 'map';n=1
        while any((d/'maps'/f'{name}-{n}').exists() for d in (DATA,SHARE/'resources')):n+=1
        return f'{name}-{n}'
