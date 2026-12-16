#!/usr/bin/env python3
"""Read-only example for a future autonomy adapter; sends no commands."""
import csv
import math
import sys
from collections import Counter

def read_reference(filename):
    with open(filename, newline='', encoding='utf-8') as stream:
        rows=list(csv.DictReader(stream))
    if not rows: raise ValueError('Empty reference')
    previous=-1.; fingerprint=rows[0]['config_sha256']
    numeric=('timestamp','x','y','z','yaw','vx','vy','vz','yaw_rate','ax','ay','az','map_error_m')
    for row in rows:
        if row['frame_id']!='arena' or row['status']!='REFERENCE_ONLY' or row['flight_authorized']!='False':
            raise ValueError('Unexpected reference contract')
        if row['config_sha256']!=fingerprint: raise ValueError('Mixed configuration revisions')
        for key in numeric:
            row[key]=float(row[key])
            if not math.isfinite(row[key]): raise ValueError('Nonfinite reference')
        if row['timestamp']<=previous: raise ValueError('Non-monotonic time')
        previous=row['timestamp'];row['segment_id']=int(row['segment_id'])
    return rows

if __name__=='__main__':
    rows=read_reference(sys.argv[1]);print('Reference samples:',len(rows));print('Duration:',rows[-1]['timestamp'],'s')
    print('Mission counts:',dict(Counter(r['mission_id'] for r in rows)))
    print('Events:',[(round(r['timestamp'],2),r['event_type'],r['object_id']) for r in rows if r['event_type']!='TRANSIT'])
    print('READ ONLY. Runtime registration, observation, replanning and control remain external.')
