#!/usr/bin/env python3
"""Two-host rendezvous. Listens on loopback only; use an SSH local forward on R2."""
import argparse
import base64
import json
import math
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
import time
import uuid

import numpy as np
from dual_core import ROLES, RES, Site, fuse


def pack(a):
    return base64.b64encode(a.astype(np.int8).tobytes()).decode('ascii')


def unpack(site, s):
    b=base64.b64decode(s,validate=True)
    if len(b)!=site.width*site.height:
        raise ValueError('Grid length mismatch')
    a=np.frombuffer(b,np.int8).reshape(site.shape)
    if not np.isin(a,(-1,0,100)).all():
        raise ValueError('Noncanonical occupancy')
    return a


class Team:
    def __init__(self, site, clock=time.monotonic):
        self.site,self.clock=site,clock
        self.session=uuid.uuid4().hex
        self.entries={}

    def update(self,d):
        role=d['role']
        if role not in ROLES or d['site']!=self.site.digest or d['id']!=self.site.ids[role]:
            raise ValueError('Wrong site, role or robot identity')
        run=uuid.UUID(hex=d['run']).hex
        seq=d['seq']
        if type(seq)!=int or seq<1:
            raise ValueError('Invalid sequence')
        prior=self.entries.get(role)
        if prior and (prior['run']!=run or seq<=prior['seq']):
            raise ValueError('Role already claimed or out-of-order packet; restart pair for a new run')
        pose=tuple(map(float,d['pose']))
        if len(pose)!=3 or not all(map(math.isfinite,pose)):
            raise ValueError('Invalid pose')
        a=unpack(self.site,d['grid'])
        now=self.clock()
        self.entries[role]=dict(run=run,seq=seq,pose=pose,grid=a,t=now)
        p=self.entries.get('r2' if role=='r1' else 'r1')
        age=now-p['t'] if p else math.inf
        reply=dict(session=self.session,seq=seq,run=run,ready=False)
        if (age<1.25 and self.site.inside(role,pose)
                and self.site.inside('r2' if role=='r1' else 'r1',p['pose'])
                and math.dist(pose[:2],p['pose'][:2])>2*self.site.radius):
            reply.update(ready=True,grid=pack(p['grid']),peer_pose=p['pose'],peer_age=age)
        return reply

    def status(self):
        return dict(session=self.session,robots={r:dict(age_s=round(self.clock()-v['t'],2),
                    pose=v['pose'],seq=v['seq']) for r,v in self.entries.items()})

    def joint(self):
        if set(self.entries)!=set(ROLES):
            raise ValueError('Need both maps')
        return fuse(*(self.entries[r]['grid'] for r in ROLES))


def pgm(grid):
    h,w=grid.shape
    return f'P5\n{w} {h}\n255\n'.encode()+np.where(grid[::-1]<0,205,
                         np.where(grid[::-1]>20,0,254)).astype(np.uint8).tobytes()


def server(team, port):
    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(2.)

        def log_message(self,*args):
            pass

        def send(self,body,kind='application/json',code=200):
            self.send_response(code)
            self.send_header('Content-Type',kind)
            self.send_header('Content-Length',str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            if self.path!='/v1/update':
                return self.send_error(404)
            try:
                n=int(self.headers.get('Content-Length','-1'))
                if not 0<n<=100_000:
                    raise ValueError('Invalid length')
                reply=team.update(json.loads(self.rfile.read(n)))
                self.send(json.dumps(reply,allow_nan=False).encode())
            except (ValueError,KeyError,TypeError,OverflowError) as exc:
                self.send(json.dumps({'error':str(exc)}).encode(),code=409)

        def do_GET(self):
            if self.path=='/status':
                return self.send(json.dumps(team.status()).encode())
            if self.path=='/map.pgm':
                try:
                    return self.send(pgm(team.joint()),'image/x-portable-graymap')
                except ValueError as exc:
                    return self.send_error(409,str(exc))
            self.send_error(404)
    return HTTPServer(('127.0.0.1',port),Handler)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--site',required=True,type=Path)
    p.add_argument('--port',type=int,default=8765)
    p.add_argument('--record',action='store_true',help='Save final common map on mounted Elements')
    args=p.parse_args()
    site=Site.load(args.site)
    team=Team(site)
    out=None
    if args.record:
        mount=Path('/media/yaorz/Elements')
        if not mount.is_mount():
            p.error('Elements is not mounted; no fallback')
        out=mount/'unitree_go2/experiments'/('dual_field_'+time.strftime('%Y%m%d_%H%M%S')+'_'+team.session[:8])
        out.mkdir(parents=True,exist_ok=False)
        (out/'site.json').write_bytes(args.site.read_bytes())
        import hashlib
        (out/'sources.json').write_text(json.dumps({name:hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
            for name in ('dual_hub.py','dual_core.py','dual_agent.py','guarded_velocity_bridge.py')},indent=2))
        print(out,flush=True)
    with server(team,args.port) as srv:
        print('Listening on loopback:',srv.server_port,'session:',team.session,flush=True)
        try:
            srv.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            if out:
                (out/'status.json').write_text(json.dumps(team.status(),indent=2))
                if len(team.entries)==2:
                    (out/'map.pgm').write_bytes(pgm(team.joint()))
                    (out/'map.yaml').write_text(f'image: map.pgm\nmode: trinary\nresolution: {RES}\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


if __name__=='__main__':
    main()
