#!/usr/bin/env python3
"""Summarize a read-only Radio capture. Passing is not flight authorization."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/cf_mission1'))
from cf_mission1.reference import load_settings
from cf_mission1.telemetry import HostEstimator


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture',type=Path)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[1]
    cfg=load_settings(root/'scenarios/marker0_approach/replanned_20261117/settings.field.json')
    cfg['require_motor_permission']=False
    cfg.pop('experimental',None)  # Diagnostic tool still reports actual sensor guard failures.
    estimator=HostEstimator(cfg)
    counts=Counter();reasons=Counter();latest=None;variance=None
    for line in args.capture.read_text().splitlines():
        row=json.loads(line)
        estimator.ingest(row)
        if row.get('event')!='sample' or not row.get('accepted',True):continue
        counts[row['block']]+=1
        now=row['host_monotonic_ns']/1e9
        state,reason=estimator.update(now)
        reasons[reason or 'TELEMETRY_VALID']+=1
        latest=reason or 'TELEMETRY_VALID'
        if row['block']=='F':variance={a:row['data'].get('kalman.var'+a) for a in 'XYZ'}
    print(json.dumps(dict(capture=str(args.capture),block_counts=counts,last_sample_guard=latest,
                         last_ekf_position_variances=variance,guard_counts=reasons,
                         flight_authorized=False,
                         note='Capture-time telemetry check only; camera/registration/command link not validated'),
                     indent=2,ensure_ascii=False))
    return 0 if latest=='TELEMETRY_VALID' else 2


if __name__=='__main__':sys.exit(main())
