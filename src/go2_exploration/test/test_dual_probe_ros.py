"""Observe the commissioned bridge on isolated CycloneDDS loopback, no robot."""
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import time

import pytest

PKG=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PKG/'scripts'))
from dual_core import Site
from test_velocity_bridge import isolated_graph  # pins domain and interface before ROS init


def test_probe_deadline_wrong_role_and_manual_takeover(isolated_graph,tmp_path):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_srvs.srv import SetBool
    from unitree_api.msg import Request
    from unitree_go.msg import LowState

    assert os.environ['ROS_DOMAIN_ID']=='84' and 'name="lo"' in os.environ['CYCLONEDDS_URI']
    cfg=json.loads((PKG/'config/dual_site.example.json').read_text())
    cfg['robots']['r1']['id']='test-left'
    file=tmp_path/'site.json'
    file.write_text(json.dumps(cfg))
    site=Site.load(file)
    permit=tmp_path/'permit.json'
    permit.write_text(json.dumps(dict(site_hash=site.digest,role='r1',robot_id='test-left',
        host=socket.gethostname(),mode='probe',identity_and_handset=True,
        off_on_observed=True,independent_stop=True,marked_alignment=True)))
    rclpy.init()
    n=rclpy.create_node('isolated_probe_observer')
    expected=site.drive_topic('r1','probe','crawl')
    wrong=n.create_publisher(Twist,site.drive_topic('r2','probe','crawl'),1)
    cmd=n.create_publisher(Twist,expected,1)
    low=n.create_publisher(LowState,'/lf/lowstate',1)
    odom=n.create_publisher(Odometry,'/utlidar/robot_odom',1)
    messages=[]
    n.create_subscription(Request,'/api/sport/request',
        lambda m:messages.append((time.monotonic(),m.header.identity.api_id,m.parameter)),20)
    arm=n.create_client(SetBool,'/guarded_velocity_bridge/arm')
    child=subprocess.Popen([sys.executable,str(PKG/'scripts/guarded_velocity_bridge.py'),'--ros-args',
           '-p','hardware_output:=true','-p','handset_source:=lowstate_field','-p','field_mode:=probe',
           '-p','role:=r1','-p','site:='+str(file),'-p','permit:='+str(permit)])
    tick=0
    def pump(duration,send=False,manual=False):
        nonlocal tick
        until=time.monotonic()+duration
        while time.monotonic()<until:
            tick+=1
            m=LowState()
            m.tick=tick
            m.wireless_remote=list(struct.pack('<2sH5f16x',b'\x55\x51',0,.5 if manual else 0.,0.,0.,0.,0.))
            low.publish(m)
            odom.publish(Odometry())
            v=Twist()
            v.linear.x=.20
            wrong.publish(v)
            if send:
                cmd.publish(v)
            rclpy.spin_once(n,timeout_sec=.015)
            time.sleep(.01)
    def enable():
        pump(.75)
        future=arm.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(n,future,timeout_sec=2.)
        assert future.done() and future.result().success
    try:
        assert arm.wait_for_service(timeout_sec=10.)
        pump(.65,True)
        assert not messages
        enable()
        pump(.30)
        assert not messages  # live wrong-role commands cannot start the probe
        pump(1.2,True)
        ids=[m[1] for m in messages]
        assert 1008 in ids and ids[-1]==1003
        assert all(math.isclose(json.loads(p)['x'],.06) for _,kind,p in messages if kind==1008)
        t0=next(t for t,kind,_ in messages if kind==1008)
        t1=next(t for t,kind,_ in messages if kind==1003)
        assert 0 < t1-t0 < .8
        before=len(messages)
        pump(.4,True)
        assert len(messages)==before
        enable()
        pump(.15,True)
        assert messages[-1][1]==1008
        pump(.10,True,True)
        assert messages[-1][1]==1003
        before=len(messages)
        pump(.6,True)
        assert len(messages)==before
    finally:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=4)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
        n.destroy_node()
        rclpy.shutdown()
