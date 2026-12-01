"""Local synthetic map, cloud and TF for one ROS domain in the hardware-free smoke."""
import json
import math
from pathlib import Path
import struct
import sys
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import TransformBroadcaster


def main():
    role,folder=sys.argv[1:]
    root=Path(folder)
    rclpy.init()
    n=rclpy.create_node('fixture')
    tf=TransformBroadcaster(n)
    maps=n.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    clouds=n.create_publisher(PointCloud2,'/go2/slam/cloud_base',1)
    client=n.create_client(Trigger,'/dual_field/anchor')
    state={}
    vel=[]
    n.create_subscription(String,'/dual_field/status',lambda m:state.update(json.loads(m.data)),1)
    n.create_subscription(Twist,'/dual_field/velocity_preview',lambda m:vel.append((m.linear.x,m.angular.z)),1)
    got_map=[]
    n.create_subscription(OccupancyGrid,'/dual_field/map',lambda m:got_map.append(m.data.count(0)) if m.header.frame_id=='field' and len(m.data)==4800 else None,1)
    g=OccupancyGrid()
    g.header.frame_id='map'
    g.info.resolution=.1
    g.info.width,g.info.height=80,60
    g.info.origin.orientation.w=1.
    # Fixture reveals more of its own half as its virtual base advances.
    # It is deliberately not an independent SLAM accuracy benchmark.
    yaw=math.pi/2
    previous=time.monotonic()
    t=TransformStamped()
    t.header.frame_id='map'
    t.child_frame_id='base_link'
    t.transform.translation.x=1.5 if role=='r1' else 6.5
    t.transform.translation.y=1.5
    t.transform.rotation.z=t.transform.rotation.w=math.sqrt(.5)
    cloud=PointCloud2()
    cloud.header.frame_id='base_link'
    cloud.height,cloud.width=1,12
    cloud.point_step,cloud.row_step=12,144
    cloud.fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate('xyz')]
    cloud.data=b''.join(struct.pack('<fff',2*math.cos(math.radians(a)),2*math.sin(math.radians(a)),0.) for a in range(-165,180,30))
    pending=None
    count=0
    deadline=time.monotonic()+55.
    while time.monotonic()<deadline:
        now=time.monotonic()
        dt=min(.08,now-previous)
        previous=now
        if vel and state.get('team_ready'):
            v,w=vel[-1]
            yaw+=w*dt
            t.transform.translation.x+=math.cos(yaw)*v*dt
            t.transform.translation.y+=math.sin(yaw)*v*dt
            t.transform.rotation.z=math.sin(yaw/2)
            t.transform.rotation.w=math.cos(yaw/2)
        stamp=n.get_clock().now().to_msg()
        g.header.stamp=t.header.stamp=cloud.header.stamp=stamp
        tf.sendTransform(t)
        clouds.publish(cloud)
        if count%4==0:
            edge=int((t.transform.translation.y+1.8)*10)
            g.data=[100 if r==0 or c in (0,79) else
                    0 if r<edge and (c<=42 if role=='r1' else c>=37) else -1
                    for r in range(60) for c in range(80)]
            maps.publish(g)
        if not state.get('anchored') and client.service_is_ready() and (not pending or pending.done()) and count%8==0:
            pending=client.call_async(Trigger.Request())
        if (state.get('team_ready') and any(v!=(0.,0.) for v in vel[-5:]) and got_map and
                t.transform.translation.y>1.70 and got_map[-1]>=got_map[0]+50):
            assert n.count_publishers('/api/sport/request')==0
            assert not any(k.startswith('/dual_field/') and k.endswith('/cmd_vel') for k,_ in n.get_topic_names_and_types())
            (root/(role+'.ready')).touch()
        if (root/'peer-gone').exists() and not state.get('team_ready',True) and vel[-3:]==[(0.,0.)]*3:
            (root/(role+'.stopped')).touch()
        rclpy.spin_once(n,timeout_sec=.015)
        time.sleep(.035)
        count+=1


if __name__=='__main__':
    main()
