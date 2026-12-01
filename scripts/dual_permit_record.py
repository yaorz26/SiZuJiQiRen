#!/usr/bin/env python3
"""Create a blank, per-host commissioning record or validate a completed one.
This offline helper never subscribes, publishes, arms, or changes an existing file.
"""
import argparse
import json
from pathlib import Path
import socket
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/go2_exploration/scripts'))
from dual_core import Site
from dual_permit import check_permit


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=['template', 'check'])
    p.add_argument('site', type=Path)
    p.add_argument('role', choices=['r1', 'r2'])
    p.add_argument('mode', choices=['probe', 'field'])
    p.add_argument('record', type=Path)
    a = p.parse_args()
    try:
        site = Site.load(a.site)
        if a.action == 'check':
            check_permit(a.record, a.site, a.role, a.mode)
            print('Record matches this host/site/robot. Hardware readiness still requires local verification.')
            return
        rec = dict(host=socket.gethostname(), robot_id=site.ids[a.role], site_hash=site.digest,
                   role=a.role, mode=a.mode, identity_and_handset=False, off_on_observed=False,
                   independent_stop=False, marked_alignment=False, evidence_notes='')
        if a.mode == 'field':
            rec.update(stop_and_takeover_trials=0, body_radius_m=None, worst_stop_m=None,
                       alignment_allowance_m=None, tested_speed_m_s=None, tested_yaw_rad_s=None)
        with a.record.open('x', encoding='utf-8') as f:
            json.dump(rec, f, indent=2)
            f.write('\n')
        print('Created blank record:', a.record)
    except (OSError, ValueError, TypeError, KeyError) as exc:
        p.exit(2, f'Cannot {a.action} record: {exc}\n')


if __name__ == '__main__':
    main()
