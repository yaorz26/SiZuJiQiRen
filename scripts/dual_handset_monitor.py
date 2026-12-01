#!/usr/bin/env python3
"""Show paired LowState radio transitions on the local DDS link; no publishers."""
from pathlib import Path
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from unitree_go.msg import LowState

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/go2_exploration/scripts'))
from guarded_velocity_bridge import decode_lowstate_handset


def main():
    rclpy.init()
    n=rclpy.create_node('dual_handset_monitor', enable_rosout=False,
                        start_parameter_services=False)
    state={'last':float('-inf'),'tick':None,'status':'waiting for LowState'}
    def cb(m):
        state['last']=time.monotonic()
        tick=int(m.tick)
        prev=state['tick']
        state['tick']=tick
        try:
            keys,axes=decode_lowstate_handset(m.wireless_remote)
            if prev is not None and not 0<(tick-prev)%2**32<2**31:
                state['status']='invalid tick'
            else:
                active=keys or any(abs(v)>=.10 for v in axes)
                state['status']='manual input' if active else 'paired header, neutral'
        except ValueError:
            state['status']='no valid paired header'
    sub=n.create_subscription(LowState,'/lf/lowstate',cb,qos_profile_sensor_data)
    def report():
        status=state['status'] if time.monotonic()-state['last']<.5 else 'no fresh LowState'
        print(f"{status} | tick={state['tick']} publishers={n.count_publishers(sub.topic_name)}",flush=True)
    n.create_timer(.25,report)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
