"""Metric geometry and conservative frontier navigation; independent of DDS."""
from collections import deque
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy import ndimage

ROLES = ('r1', 'r2')
RES = .10


def se2(a, b):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return (x+c*b[0]-s*b[1], y+s*b[0]+c*b[1], math.remainder(t+b[2], 2*math.pi))


def inverse(a):
    x, y, t = a
    return (-math.cos(t)*x-math.sin(t)*y, math.sin(t)*x-math.cos(t)*y, -t)


@dataclass
class Site:
    width: int
    height: int
    split: float
    radius: float
    starts: dict
    ids: dict
    digest: str

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text(encoding='utf-8'))
        if set(d) != {'width_m', 'height_m', 'split_x_m', 'clearance_m', 'robots'}:
            raise ValueError('Unexpected site configuration')
        w, h, cut, r = [float(d[k]) for k in ('width_m','height_m','split_x_m','clearance_m')]
        if not (2 <= w <= 25 and 2 <= h <= 25 and .40 <= r <= 1. and 2*r < cut < w-2*r):
            raise ValueError('Invalid dimensions, split or clearance (metres)')
        robots = d['robots']
        if set(robots) != set(ROLES):
            raise ValueError('Need two robot roles')
        starts, ids = {}, {}
        for role in ROLES:
            x, y, deg = map(float, robots[role]['start_xy_yaw_deg'])
            lo, hi = (0., cut) if role == 'r1' else (cut, w)
            if not (lo+r+.1 < x < hi-r-.1 and r+.1 < y < h-r-.1 and math.isfinite(deg)):
                raise ValueError('Start outside its work zone')
            starts[role] = (x, y, math.radians(deg))
            ids[role] = robots[role]['id']
            if not isinstance(ids[role], str) or not ids[role].strip():
                raise ValueError('Missing physical asset ID')
        if ids['r1'] == ids['r2']:
            raise ValueError('Duplicate robot ID')
        digest = hashlib.sha256(json.dumps(d,sort_keys=True).encode()).hexdigest()
        return cls(math.floor(w/RES+1e-6), math.floor(h/RES+1e-6), cut, r, starts, ids, digest)

    def drive_topic(self,role,mode,axis):
        if role not in ROLES or mode not in ('field','probe') or axis not in ('crawl','forward','turn'):
            raise ValueError('Unknown physical drive configuration')
        profile=axis if mode=='probe' else 'explore'
        return f'/dual_field/{role}/{mode}/{profile}/site_{self.digest[:24]}/cmd_vel'

    @property
    def shape(self):
        return self.height, self.width

    def inside(self, role, pose):
        x,y = pose[:2]
        lo,hi = (0.,self.split) if role=='r1' else (self.split,self.width*RES)
        # Body radius, measured braking reserve and positioning error belong in radius.
        return lo+self.radius < x < hi-self.radius and self.radius < y < self.height*RES-self.radius


def raster(site, raw, resolution, origin):
    """Rasterize measured cells into a fixed lab frame. Unknown stays unknown.
    Any occupied centre wins; free requires all sampled corners and centre free.
    """
    if not (.01 <= resolution <= .20) or raw.ndim != 2 or raw.size > 2_000_000:
        raise ValueError('Unsupported source grid')
    if np.any(raw < -1) or np.any(raw > 100):
        raise ValueError('Invalid occupancy')
    ox,oy,t = origin
    c,s = math.cos(t), math.sin(t)
    iy,ix = np.indices(site.shape)
    free = np.ones(site.shape, dtype=bool)
    occ = np.zeros_like(free)
    for dx,dy in ((.05,.05),(.95,.05),(.05,.95),(.95,.95),(.5,.5)):
        x,y=(ix+dx)*RES-ox,(iy+dy)*RES-oy
        u=np.floor((c*x+s*y)/resolution).astype(int)
        v=np.floor((-s*x+c*y)/resolution).astype(int)
        valid=(u>=0)&(v>=0)&(u<raw.shape[1])&(v<raw.shape[0])
        a=raw[v.clip(0,raw.shape[0]-1),u.clip(0,raw.shape[1]-1)]
        free &= valid & (a>=0) & (a<=20)
        occ |= valid & (a>20)
    v,u=np.nonzero(raw>20)
    x,y=(u+.5)*resolution,(v+.5)*resolution
    j=np.floor((ox+c*x-s*y)/RES).astype(int)
    i=np.floor((oy+s*x+c*y)/RES).astype(int)
    valid=(j>=0)&(i>=0)&(j<site.width)&(i<site.height)
    occ[i[valid],j[valid]]=True
    return np.where(occ,100,np.where(free,0,-1)).astype(np.int8)


def fuse(a,b):
    return np.maximum(a,b)  # canonical order: unknown -1, free 0, obstacle 100


def route(site, role, local, other, pose, previous=None, visited=()):
    """4-connected route through locally observed free cells to a shared frontier.
    Assign disjoint zones including the whole footprint, not only distinct endpoints.
    """
    if not site.inside(role,pose):
        return []
    joint=fuse(local,other)
    x,y,t=pose
    r,c=math.floor(y/RES),math.floor(x/RES)
    ix=(np.arange(site.width)+.5)*RES
    own=(ix<site.split) if role=='r1' else (ix>=site.split)
    free=(local==0)&(joint==0)&own
    margin=ndimage.distance_transform_edt(np.pad(free,1))[1:-1,1:-1]*RES
    safe=margin>=site.radius+RES/math.sqrt(2)
    if not safe[r,c]:
        return []
    frontier=(joint==0)&ndimage.binary_dilation(joint<0)&own
    if not frontier.any():
        return []
    adj=ndimage.distance_transform_edt(~frontier)*RES
    seen={(r,c):None}
    queue=deque([(r,c)])
    best=None
    while queue:
        cell=queue.popleft()
        row,col=cell
        if adj[cell]<=site.radius+.30 and (previous==cell or math.hypot(row-r,col-c)*RES>=.50):
            if previous==cell or all(math.dist(cell,v)*RES>.45 for v in visited):
                if best is None or previous==cell:
                    best=cell
                if previous is None or previous==cell:
                    break
        for nr,nc in ((row+1,col),(row,col+1),(row-1,col),(row,col-1)):
            if 0<=nr<site.height and 0<=nc<site.width and safe[nr,nc] and (nr,nc) not in seen:
                seen[nr,nc]=cell
                queue.append((nr,nc))
    if best is None:
        return []
    path=[]
    while best is not None:
        path.append(best)
        best=seen[best]
    return path[::-1]


def steer(site, role, path, pose):
    if not path or not site.inside(role,pose):
        return 0.,0.
    # Short straight lookahead only. Never shortcut an L-shaped corner.
    row,col=path[0]
    if len(path)<2 or math.dist((pose[1]/RES-.5,pose[0]/RES-.5),(row,col))>1.5:
        return 0.,0.
    dr,dc=path[1][0]-row,path[1][1]-col
    target=path[1]
    for i,p in enumerate(path[2:4],2):
        if p!=(row+i*dr,col+i*dc):
            break
        target=p
    tx,ty=(target[1]+.5)*RES,(target[0]+.5)*RES
    dx,dy=tx-pose[0],ty-pose[1]
    err=math.remainder(math.atan2(dy,dx)-pose[2],2*math.pi)
    return (min(.10,math.hypot(dx,dy)*.8) if abs(err)<.22 else 0.,
            max(-.25,min(.25,1.3*err)))


def xyz_from_cloud(m):
    """Humble and offline CDR readers expose the same PointCloud2 byte layout."""
    if not 0 < m.width*m.height <= 500_000:
        raise ValueError('Empty or oversized cloud')
    fields={f.name:f for f in m.fields}
    return np.stack([np.ndarray((m.height,m.width),dtype=('>' if m.is_bigendian else '<')+
                     {7:'f4',8:'f8'}[fields[k].datatype],buffer=m.data,offset=fields[k].offset,
                     strides=(m.row_step,m.point_step)).ravel() for k in 'xyz'],axis=1)


class Proximity:
    """Separate short-lived near-field evidence. Missing rays never certify free.
    Clearance is measured from base_link; turning requires evidence all around.
    """
    def __init__(self):
        self.history=deque(maxlen=12)

    def observe(self, xyz, now, floor_z, radius):
        good=xyz[np.isfinite(xyz).all(axis=1)]
        p=good[(good[:,2]>floor_z+.08)&(good[:,2]<.9)]
        dist=np.hypot(p[:,0],p[:,1])
        # Very close returns may be the dog itself; conservatively block rather
        # than removing an unverified body mask.
        ang=np.arctan2(p[:,1],p[:,0])
        sector=np.floor((ang+math.pi)/(math.pi/6)).astype(int)%12
        ranges=np.full(12,np.inf)
        np.minimum.at(ranges,sector,dist)
        self.history.append((now,ranges))

    def clear(self, now, cmd, radius):
        if cmd==(0.,0.):
            return True
        if not self.history or now-self.history[-1][0]>.20:
            return False
        recent=[a for t,a in self.history if 0<=now-t<.45]
        if not recent:
            return False
        m=np.min(recent,axis=0)
        # Swept disk and braking margin are configured in radius.
        if np.any(m<=radius+.10):
            return False
        needed=range(12) if cmd[0]==0. or abs(cmd[1])>.02 else (4,5,6,7)
        return all(np.isfinite(m[i]) for i in needed)
