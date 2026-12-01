#!/usr/bin/env python3
"""Read-only coverage audit; requires optional rosbags, no ROS graph or motor access."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sqlite3
import sys

import numpy as np
from rosbags.typesys import Stores, get_typestore

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/go2_exploration/scripts'))
from dual_core import Proximity, xyz_from_cloud


def audit(db, radius, floor):
    if Path(str(db)+'-wal').exists() and Path(str(db)+'-wal').stat().st_size:
        raise ValueError('Bag has an active WAL; require closed recording')
    store=get_typestore(Stores.ROS2_HUMBLE)
    prox=Proximity()
    counts=Counter()
    frames=Counter()
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as con:
        for ns,data in con.execute("select m.timestamp,m.data from messages m join topics t on t.id=m.topic_id where t.name='/utlidar/cloud_base' order by m.timestamp"):
            m=store.deserialize_cdr(data,'sensor_msgs/msg/PointCloud2')
            frames[m.header.frame_id]+=1
            pts=xyz_from_cloud(m)
            now=ns*1e-9
            prox.observe(pts,now,floor,radius)
            counts['frames']+=1
            for label,cmd in [('forward',(.10,0.)),('turn',(0.,.25))]:
                counts[label]+=int(prox.clear(now,cmd,radius))
            if np.any(np.min([a for t,a in prox.history if now-t<.45],axis=0)<=radius+.10):
                counts['near_return']+=1
    return dict(bag=db.parent.parent.name,frame_ids=frames,radius_m=radius,floor_z_m=floor,counts=counts)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('db',type=Path,nargs='+')
    p.add_argument('--radius',type=float,default=.65)
    p.add_argument('--floor',type=float,default=-.34)
    a=p.parse_args()
    print(json.dumps([audit(db,a.radius,a.floor) for db in a.db],indent=2))
