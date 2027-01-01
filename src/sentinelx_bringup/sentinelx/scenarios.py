# SPDX-License-Identifier: Apache-2.0
"""The scenario fixture never supplies robot observations."""
from gz.transport13 import Node
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.twist_pb2 import Twist
from .common import F,SHARE
from .world import scenario

class Fixtures:
    def __init__(self):
        self.transport=Node()
        self.cart=self.transport.advertise('/cart',Twist)
        self.active='clear'
        self.started=None
    def request(self,key,msg):
        ok,out=self.transport.request('/world/sentinel/'+key,msg,type(msg),Boolean,3500)
        if not ok or not out.data:raise RuntimeError('Gazebo '+key+' failed')
    def set(self,kind,seed):
        if kind not in ['clear',*F['scenarios']]:raise ValueError('Invalid scenario')
        if self.active!='clear':
            self.request('remove',Entity(name='sx_'+self.active,type=Entity.MODEL))
            self.active='clear'
        if kind!='clear':
            self.request('create',EntityFactory(sdf=scenario(F,kind,seed,SHARE/'resources')))
            self.active=kind
            self.started=None
        return kind
    def tick(self,now):
        if self.active!='cart':return
        if self.started is None:self.started=now
        m=Twist()
        m.linear.y=.26 if (now-self.started)%40<20 else -.26
        self.cart.publish(m)
