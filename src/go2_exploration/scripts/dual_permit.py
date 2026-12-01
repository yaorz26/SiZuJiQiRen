"""Operator's local per-host commissioning record; never inferred from replay."""
import json
import math
from pathlib import Path
import socket

from dual_core import Site, ROLES


def check_permit(filename,site_path,role,mode):
    site=Site.load(site_path)
    d=json.loads(Path(filename).read_text(encoding='utf-8'))
    if role not in ROLES or mode not in ('probe','field'):
        raise ValueError('Choose a robot role and commissioning stage')
    if (d.get('mode')!=mode or d.get('site_hash')!=site.digest or
            d.get('robot_id')!=site.ids[role] or d.get('role')!=role or
            d.get('host')!=socket.gethostname() or site.ids[role].startswith('EXAMPLE')):
        raise ValueError('Permit does not match robot, site, host or stage')
    for k in ('identity_and_handset','off_on_observed','independent_stop','marked_alignment'):
        if d.get(k) is not True:
            raise ValueError('Missing on-site check: '+k)
    if mode=='field':
        if type(d.get('stop_and_takeover_trials')) is not int or d['stop_and_takeover_trials']<3:
            raise ValueError('Need repeated local stop/takeover trials')
        a,b=(float(d[k]) for k in ('body_radius_m','worst_stop_m'))
        reserve=float(d['alignment_allowance_m'])
        if not (math.isfinite(a+b+reserve) and a>0 and b>0 and reserve>=.05
                and a+b+reserve+.05<=site.radius):
            raise ValueError('Insufficient measured body/stop/alignment clearance')
        v,w=(float(d[k]) for k in ('tested_speed_m_s','tested_yaw_rad_s'))
        if not (math.isfinite(v) and math.isfinite(w) and v>=.10 and w>=.25):
            raise ValueError('Clearance must be qualified at the requested speed/turn caps')
    return site
