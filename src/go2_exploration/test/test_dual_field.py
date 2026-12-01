import http.client
import json
import math
from pathlib import Path
import socket
import sys
import threading
import uuid

import numpy as np
import pytest

PKG=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PKG/'scripts'))
from dual_core import Site, RES, Proximity, fuse, inverse, raster, route, se2, steer
from dual_hub import Team, pack, pgm, server, unpack
from dual_permit import check_permit


@pytest.fixture
def site():
    return Site.load(PKG/'config/dual_site.example.json')


def test_orientation_unknown_and_fine_obstacle(site):
    a=np.full((4,5),-1,np.int8)
    a[2,3]=100
    a[1,1]=0
    lab=raster(site,a,.1,(1.,1.,math.pi/2))
    assert lab[13,7]==100 and lab[11,8]==0
    assert np.count_nonzero(lab==100)==1 and lab[0,0]==-1
    anchor=se2((3.,4.,1.2),inverse((10.,-.4,-.6)))
    np.testing.assert_allclose(se2(anchor,(10.,-.4,-.6)),(3.,4.,1.2))
    assert pgm(lab).split(b'255\n')[1][(site.height-1-13)*site.width+7]==0
    fine=np.zeros((100,100),np.int8)
    fine[34,32]=80
    mapped=raster(site,fine,.02,(0,0,0))
    assert fuse(mapped,np.zeros_like(mapped))[6,6]==100


def test_real_tcp_role_conflict_expiry_partition(site):
    t=[0.]
    team=Team(site,lambda:t[0])
    with server(team,0) as srv:
        worker=threading.Thread(target=srv.serve_forever,daemon=True)
        worker.start()
        try:
            runs={r:uuid.uuid4().hex for r in ('r1','r2')}
            def post(role,seq,**extra):
                g=np.full(site.shape,-1,np.int8)
                g[0,0 if role=='r1' else 1]=100
                d=dict(role=role,seq=seq,site=site.digest,run=runs[role],pose=site.starts[role],
                       id=site.ids[role],grid=pack(g))
                con=http.client.HTTPConnection('127.0.0.1',srv.server_port,timeout=1)
                con.request('POST','/v1/update',json.dumps({**d,**extra}))
                res=con.getresponse()
                status,body=res.status,json.loads(res.read())
                con.close()
                return status,body
            assert not post('r1',1)[1]['ready']
            assert post('r2',1)[1]['ready']
            assert unpack(site,post('r1',2)[1]['grid'])[0,1]==100
            assert post('r1',2)[0]==409
            assert post('r1',3,run=uuid.uuid4().hex)[0]==409
            assert post('r2',2,id='wrong')[0]==409
            t[0]=2.
            assert not post('r1',3)[1]['ready']
            assert not post('r2',2,pose=site.starts['r1'])[1]['ready']
        finally:
            srv.shutdown()
            worker.join()


def test_partition_and_unknown(site):
    a=np.full(site.shape,-1,np.int8)
    a[1:38,1:-1]=0
    b=a.copy()
    for role in ('r1','r2'):
        path=route(site,role,a,b,site.starts[role])
        assert len(path)>4 and all(site.inside(role,((c+.5)*RES,(r+.5)*RES)) for r,c in path)
        v,w=steer(site,role,path,site.starts[role])
        assert 0<=v<=.1 and abs(w)<=.25 and (v or w)
    a[:]=-1
    assert route(site,'r1',a,b,site.starts['r1'])==[]


def test_nearfield():
    angles=np.arange(-165,180,30)*math.pi/180
    pts=np.column_stack((2*np.cos(angles),2*np.sin(angles),np.zeros(len(angles))))
    p=Proximity()
    p.observe(pts[4:8],0.,-.34,.65)
    assert p.clear(.1,(.1,0.),.65) and not p.clear(.1,(0.,.2),.65)
    p.observe(pts,.11,-.34,.65)
    assert p.clear(.12,(0.,.2),.65)
    p.observe(np.array([[.3,0.,0.]]),.13,-.34,.65)
    assert not p.clear(.14,(.1,0.),.65) and not p.clear(.5,(0.,.2),.65)


def test_permit_bound_to_host_stage_and_clearance(tmp_path):
    d=json.loads((PKG/'config/dual_site.example.json').read_text())
    d['robots']['r1']['id']='test-a'
    sitefile=tmp_path/'site'
    sitefile.write_text(json.dumps(d))
    site=Site.load(sitefile)
    f=tmp_path/'permit'
    permit=dict(site_hash=site.digest,role='r1',host=socket.gethostname(),mode='field',robot_id='test-a',
        identity_and_handset=True,off_on_observed=True,independent_stop=True,marked_alignment=True,
        stop_and_takeover_trials=3,body_radius_m=.35,worst_stop_m=.12,alignment_allowance_m=.10,
        tested_speed_m_s=.10,tested_yaw_rad_s=.25)
    f.write_text(json.dumps(permit))
    assert check_permit(f,sitefile,'r1','field').digest==site.digest
    for patch in (dict(host='wrong'),dict(mode='probe'),dict(worst_stop_m=.28),dict(off_on_observed=False)):
        f.write_text(json.dumps({**permit,**patch}))
        with pytest.raises(ValueError):
            check_permit(f,sitefile,'r1','field')
