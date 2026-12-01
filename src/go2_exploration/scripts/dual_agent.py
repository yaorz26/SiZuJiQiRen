#!/usr/bin/env python3
"""Local-only ROS adapter; network replies contain maps/poses, never motor commands."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import http.client
import json
import math
import time
import uuid

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster, TransformException

from dual_core import ROLES, RES, Proximity, Site, fuse, inverse, raster, route, se2, steer, xyz_from_cloud
from dual_hub import pack, unpack


def angle(q):
    vals=(q.x,q.y,q.z,q.w)
    if not all(map(math.isfinite,vals)) or abs(sum(v*v for v in vals)-1)>.03:
        raise ValueError('Invalid orientation')
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def exchange(port, data):
    con=http.client.HTTPConnection('127.0.0.1',port,timeout=.55)
    try:
        con.request('POST','/v1/update',json.dumps(data,allow_nan=False),{'Content-Type':'application/json'})
        r=con.getresponse()
        payload=r.read(100001)
        if len(payload)>100000 or r.status!=200:
            raise ValueError(f'Hub returned {r.status}: {payload[:120]!r}')
        return json.loads(payload)
    finally:
        con.close()


class Agent(Node):
    def __init__(self):
        super().__init__('dual_field')
        param=lambda k,d: self.declare_parameter(k,d).value
        self.site=Site.load(param('site',''))
        self.role=param('role','')
        if self.role not in ROLES:
            raise ValueError('role must be r1 or r2')
        self.mode=param('mode','preview')
        if self.mode not in ('preview','probe','field'):
            raise ValueError('Invalid mode')
        self.floor=param('floor_z',-.34)
        if not -.65<self.floor<-.15:
            raise ValueError('Measure floor_z in base_link')
        self.probe_axis=param('probe_axis','crawl')
        if self.probe_axis not in ('crawl','forward','turn'):
            raise ValueError('Invalid commissioning axis')
        self.port=param('hub_port',8765)
        self.tf=Buffer()
        self.tf_listener=TransformListener(self.tf,self)
        self.static=StaticTransformBroadcaster(self)
        mq=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_sub=self.create_subscription(OccupancyGrid,'/map',self.map_cb,mq)
        self.cloud_sub=self.create_subscription(PointCloud2,'/go2/slam/cloud_base',self.cloud_cb,qos_profile_sensor_data)
        self.create_subscription(Bool,'/guarded_velocity_bridge/armed',self.armed_cb,1)
        self.fused=self.create_publisher(OccupancyGrid,'~/map',mq)
        self.path_pub=self.create_publisher(RosPath,'~/path',1)
        self.preview=self.create_publisher(Twist,'~/velocity_preview',1)
        self.drive=None if self.mode=='preview' else self.create_publisher(
            Twist,self.site.drive_topic(self.role,self.mode,self.probe_axis),1)
        self.diag=self.create_publisher(String,'~/status',1)
        self.create_service(Trigger,'~/anchor',self.anchor_cb)
        self.create_service(SetBool,'~/enable',self.enable_cb)
        self.raw=None
        self.grid=self.anchor=self.pose=self.other=self.session=None
        self.seq=0
        self.run=uuid.uuid4().hex
        self.pending=None
        self.pool=ThreadPoolExecutor(1)
        self.map_time=self.peer_until=self.arm_time=self.last_post=self.last_plan=-math.inf
        self.arm_ok=self.enabled=self.hub_changed=False
        self.probe_end=self.session_end=self.progress_time=0.
        self.progress_pose=None
        self.path=[]
        self.reached=[]
        self.goal=None
        self.last_cloud_stamp=-1
        self.prox=Proximity()
        self.extra=Proximity()
        self.extra_stamp=-1
        self.extra_topic=param('clearance_scan','')
        if self.extra_topic:
            if self.extra_topic=='/scan':
                raise ValueError('Mapping scan cannot be used as a fresh independent safety sensor')
            self.extra_sub=self.create_subscription(LaserScan,self.extra_topic,self.extra_cb,qos_profile_sensor_data)
        self.standing=deque(maxlen=25)
        self.reason='waiting for map, TF and local anchor'
        self.create_timer(.10,self.tick)

    def fresh(self, stamp, limit):
        age=(self.get_clock().now().nanoseconds-Time.from_msg(stamp).nanoseconds)*1e-9
        return -.10<=age<=limit and (stamp.sec!=0 or stamp.nanosec!=0)

    def local_pose(self):
        try:
            t=self.tf.lookup_transform('map','base_link',Time())
            if self.fresh(t.header.stamp,.40):
                v=t.transform.translation
                pose=(v.x,v.y,angle(t.transform.rotation))
                if all(map(math.isfinite,pose)):
                    return pose
        except (ValueError,TransformException):
            pass
        return None

    def anchor_cb(self,req,resp):
        if self.anchor or self.raw is None or len(self.standing)<8:
            resp.message='Need fresh stationary map/TF at mark; anchor once per process'
        else:
            poses=list(self.standing)
            now=time.monotonic()
            if (now-poses[-1][0]>.25 or now-poses[0][0]<.8 or now-self.map_time>5.
                or any(math.dist(v[:2],poses[-1][1][:2])>.035 or
                       abs(math.remainder(v[2]-poses[-1][1][2],2*math.pi))>.05 for _,v in poses)):
                resp.message='Hold stationary at the measured mark'
                return resp
            self.anchor=se2(self.site.starts[self.role],inverse(poses[-1][1]))
            t=TransformStamped()
            t.header.stamp=self.get_clock().now().to_msg()
            t.header.frame_id='field'
            t.child_frame_id='map'
            t.transform.translation.x,t.transform.translation.y,yaw=self.anchor
            t.transform.rotation.z,t.transform.rotation.w=math.sin(yaw/2),math.cos(yaw/2)
            self.static.sendTransform(t)
            self.project()
            resp.success=True
            resp.message='Anchored. Check common landmarks before enabling movement.'
        return resp

    def map_cb(self,msg):
        if (msg.header.frame_id!='map' or not self.fresh(msg.header.stamp,5.) or
                not 0<msg.info.width*msg.info.height==len(msg.data)<=2_000_000):
            self.raw=self.grid=None
            return
        self.raw=msg
        self.map_time=time.monotonic()
        if self.anchor:
            self.project()

    def project(self):
        m=self.raw
        o=m.info.origin
        try:
            origin=se2(self.anchor,(o.position.x,o.position.y,angle(o.orientation)))
            if not all(map(math.isfinite,origin)):
                raise ValueError('Invalid origin')
            self.grid=raster(self.site,np.asarray(m.data,dtype=np.int8).reshape(m.info.height,m.info.width),
                             m.info.resolution,origin)
        except (ValueError,TypeError):
            self.grid=None

    def cloud_cb(self,msg):
        ns=Time.from_msg(msg.header.stamp).nanoseconds
        if (msg.header.frame_id!='base_link' or ns<=self.last_cloud_stamp
                or not self.fresh(msg.header.stamp,.25) or not 0<msg.width*msg.height<=200000):
            self.prox.history.clear()
            return
        self.last_cloud_stamp=ns
        try:
            xyz=xyz_from_cloud(msg)
            if not len(xyz):
                self.prox.history.clear()
                return
            self.prox.observe(xyz,time.monotonic(),self.floor,self.site.radius)
        except (ValueError,KeyError,TypeError,AssertionError):
            self.prox.history.clear()

    def extra_cb(self,msg):
        # Dedicated horizontal clearance scanner; measurements with no echo remain unknown.
        stamp=Time.from_msg(msg.header.stamp)
        self.extra.history.clear()
        if (not self.fresh(msg.header.stamp,.20) or stamp.nanoseconds<=self.extra_stamp
                or not msg.header.frame_id or not 0<len(msg.ranges)<=10000):
            return
        self.extra_stamp=stamp.nanoseconds
        try:
            t=self.tf.lookup_transform('base_link',msg.header.frame_id,stamp).transform
            if abs(t.rotation.x)>.02 or abs(t.rotation.y)>.02:
                return  # mount must be horizontal and commissioned at obstacle height
            z=t.translation.z
            if not self.floor+.08<z<.9:
                return
            a=msg.angle_min+np.arange(len(msg.ranges))*msg.angle_increment+angle(t.rotation)
            r=np.asarray(msg.ranges)
            ok=np.isfinite(r)&(r>=msg.range_min)&(r<=msg.range_max)&(r>0)
            xyz=np.column_stack((t.translation.x+r[ok]*np.cos(a[ok]),
                                 t.translation.y+r[ok]*np.sin(a[ok]),np.full(np.sum(ok),z)))
            self.extra.observe(xyz,time.monotonic(),self.floor,self.site.radius)
        except (ValueError,TransformException):
            pass

    def clear(self,now,cmd):
        if not self.extra_topic:
            return self.prox.clear(now,cmd,self.site.radius)
        # Both live: concatenate evidence; obstacles from either always win.
        if (not self.extra.history or now-self.extra.history[-1][0]>.20
                or self.count_publishers(self.extra_topic)!=1 or not self.prox.history
                or now-self.prox.history[-1][0]>.20):
            return False
        combined=Proximity()
        combined.history=sorted([*self.prox.history,*self.extra.history],key=lambda x:x[0])
        return combined.clear(now,cmd,self.site.radius)

    def armed_cb(self,msg):
        self.arm_time=time.monotonic()
        self.arm_ok=msg.data
        if not msg.data and self.enabled:
            self.stop('local bridge disarmed')

    def stop(self,why):
        if self.enabled:
            self.get_logger().warn('Stopped: '+why+'; explicit local enable required')
        self.reason=why
        self.enabled=False
        if self.drive:
            self.drive.publish(Twist())

    def enable_cb(self,req,resp):
        if not req.data:
            self.stop('operator disabled')
            resp.success=True
        elif self.mode=='preview' or self.enabled:
            resp.message='Preview cannot drive; a running probe cannot be extended'
            return resp
        elif (not self.ready(time.monotonic()) or not self.arm_ok or time.monotonic()-self.arm_time>.30
              or not self.clear(time.monotonic(),(0.,.25) if self.mode=='probe' and self.probe_axis=='turn' else (.06,0.))
              or (not self.path and self.mode!='probe')):
            resp.message='Need fresh, anchored pair, local path, clear forward observations and armed bridge'
            return resp
        else:
            self.enabled=True
            self.progress_pose=self.pose
            self.progress_time=time.monotonic()
            self.session_end=self.progress_time+90.
            self.probe_end=self.progress_time+.5
            resp.success=True
        resp.message=f'{self.mode}: enabled={self.enabled}'
        return resp

    def ready(self, now):
        return (self.pose is not None and self.grid is not None and self.other is not None
                and not self.hub_changed and now<self.peer_until and now-self.map_time<5.
                and self.site.inside(self.role,self.pose)
                and self.count_publishers(self.map_sub.topic_name)==1
                and self.count_publishers(self.cloud_sub.topic_name)==1)

    def network(self,now):
        if self.pending is not None and self.pending.done():
            try:
                d=self.pending.result()
                if self.session and self.session!=d['session']:
                    self.hub_changed=True
                self.session=d['session']
                if d['run']!=self.run or d['seq']!=self.seq or not d['ready']:
                    raise ValueError('Waiting for two fresh anchored peers inside their zones')
                self.other=unpack(self.site,d['grid'])
                age=float(d['peer_age'])
                if not 0<=age<1.25:
                    raise ValueError('Expired peer')
                # Charge the complete request/response interval to peer age, no clock sync required.
                self.peer_until=self.last_post+1.25-age
            except (ValueError,KeyError,OSError,http.client.HTTPException) as exc:
                self.peer_until=-math.inf
                self.reason=str(exc)
            self.pending=None
        if (not self.hub_changed and self.pending is None and now-self.last_post>=.35
                and self.pose is not None and self.grid is not None and now-self.map_time<5.):
            self.seq+=1
            self.last_post=now
            self.pending=self.pool.submit(exchange,self.port,dict(role=self.role,id=self.site.ids[self.role],
                run=self.run,site=self.site.digest,seq=self.seq,pose=self.pose,grid=pack(self.grid)))

    def probe_space(self):
        if self.pose is None or self.grid is None or self.other is None:
            return False
        # Require the current swept disk plus the entire short test displacement
        # to be known free on our own map and inside our allocation.
        x,y,t=self.pose
        end=(x+.05*math.cos(t), y+.05*math.sin(t))
        if not self.site.inside(self.role,end):
            return False
        iy,ix=np.indices(self.site.shape)
        mask=np.hypot((ix+.5)*RES-x,(iy+.5)*RES-y)<self.site.radius+.05+RES/math.sqrt(2)
        return bool(np.all((self.grid[mask]==0)&(self.other[mask]<=0)))

    def plan(self,now):
        if self.goal and math.dist(self.pose[:2],((self.goal[1]+.5)*RES,(self.goal[0]+.5)*RES))<.18:
            self.reached.append(self.goal)
            self.reached=self.reached[-128:]
            self.goal=None
        self.path=route(self.site,self.role,self.grid,self.other,self.pose,self.goal,self.reached)
        self.goal=self.path[-1] if self.path else None
        header=OccupancyGrid().header
        header.frame_id='field'
        header.stamp=self.get_clock().now().to_msg()
        msg=OccupancyGrid()
        msg.header=header
        msg.info.width,msg.info.height=self.site.width,self.site.height
        msg.info.resolution=RES
        msg.info.origin.orientation.w=1.
        msg.data=fuse(self.grid,self.other).ravel().tolist()
        self.fused.publish(msg)
        path=RosPath()
        path.header=header
        for r,c in self.path:
            p=PoseStamped()
            p.header=header
            p.pose.position.x,p.pose.position.y=(c+.5)*RES,(r+.5)*RES
            p.pose.orientation.w=1.
            path.poses.append(p)
        self.path_pub.publish(path)
        self.last_plan=now

    def tick(self):
        now=time.monotonic()
        p=self.local_pose()
        if p is None:
            self.standing.clear()
        else:
            self.standing.append((now,p))
        prev=self.pose
        self.pose=se2(self.anchor,p) if self.anchor and p else None
        if self.pose and prev and (math.dist(prev[:2],self.pose[:2])>.20 or
                abs(math.remainder(prev[2]-self.pose[2],2*math.pi))>.35):
            self.hub_changed=True  # alignment suspect; requires new session/anchor
        self.network(now)
        cmd=(0.,0.)
        if self.ready(now):
            if now-self.last_plan>=.30:
                self.plan(now)
            cmd=steer(self.site,self.role,self.path,self.pose)
            self.reason='path available' if self.path else 'no locally reachable frontier'
            if self.mode=='probe' and self.enabled:
                if now>=self.probe_end or not self.probe_space():
                    self.stop('probe complete or route not straight ahead')
                    cmd=(0.,0.)
                else:
                    cmd={'crawl':(.06,0.),'forward':(.10,0.),'turn':(0.,.25)}[self.probe_axis]
            if self.enabled and self.mode=='field':
                if (math.dist(self.pose[:2],self.progress_pose[:2])>.05 or
                    abs(math.remainder(self.pose[2]-self.progress_pose[2],2*math.pi))>.10):
                    self.progress_time,self.progress_pose=now,self.pose
                if now>=self.session_end or now-self.progress_time>4.:
                    self.stop('run duration or progress limit')
                    cmd=(0.,0.)
            if not self.clear(now,cmd):
                self.stop('near obstacle or insufficient fresh angular coverage')
                cmd=(0.,0.)
            elif self.enabled and (not self.arm_ok or now-self.arm_time>.30 or (not self.path and self.mode!='probe')):
                self.stop('bridge heartbeat or path lost')
        else:
            self.path=[]
            self.stop('pair, pose or map stale/out of zone; check hub /status')
        msg=Twist()
        msg.linear.x,msg.angular.z=cmd
        self.preview.publish(msg)
        if self.drive:
            self.drive.publish(msg if self.enabled else Twist())
        status=String()
        status.data=json.dumps(dict(role=self.role,mode=self.mode,anchored=bool(self.anchor),
            team_ready=self.ready(now),enabled=self.enabled,goal_rc=self.goal,reason=self.reason))
        self.diag.publish(status)


def main():
    rclpy.init()
    n=Agent()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            n.stop('shutdown')
        n.pool.shutdown(wait=True,cancel_futures=True)
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
