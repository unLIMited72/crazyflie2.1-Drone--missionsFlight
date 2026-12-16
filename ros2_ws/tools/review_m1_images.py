#!/usr/bin/env python3
"""Offline raw-frame detector/PnP review. Does not infer flight pose or connect hardware."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/cf_mission1'))
import cv2
from cf_mission1.reference import Reference,load_settings
from cf_mission1.perception import Perception


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bundle',type=Path)
    parser.add_argument('images',type=Path)
    parser.add_argument('--marker-id',type=int,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    reference=Reference.load(args.bundle/'reference.json',mode='marker_sequence')
    target=next((m for m in reference.markers if m['marker_id']==args.marker_id),None)
    if target is None:parser.error('marker ID not in bundle')
    per=Perception(load_settings(args.bundle/'settings.json'))
    files=sorted(args.images.glob('*.png'))
    if not files:parser.error('no PNG frames')
    ids=Counter();reasons=Counter();poses=[];bearing_frames=[]
    for i,path in enumerate(files):
        image=cv2.imread(str(path),cv2.IMREAD_GRAYSCALE)
        if image is None:reasons['unreadable']+=1;continue
        if image.shape!=(160,160):reasons['wrong_shape']+=1;continue
        observations=per.detect(image,target,i,float(i),0)
        ids.update(per.diagnostics['detected_ids'])
        reasons[per.diagnostics['reason']]+=1
        if per.bearings:
            bearing_frames.append(dict(file=path.name,min_side_px=per.bearings[0].min_side_px,
                direction_body=per.bearings[0].direction_body.tolist(),pose_valid=bool(observations)))
        for obs in observations:
            poses.append(dict(file=path.name,relative_body_m=obs.relative_body.tolist(),error_px=obs.error_px))
    result=dict(frames=len(files),detected_ids=dict(ids),pose_frames=len(poses),bearing_frame_count=len(bearing_frames),bearing_frames=bearing_frames,reasons=dict(reasons),poses=poses,
        hardware_connected=False,scope='Raw detector/PnP only; no synchronized flight state or mission acceptance claims')
    with args.output.open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps({k:v for k,v in result.items() if k not in ('poses','bearing_frames')},indent=2))

if __name__=='__main__':main()
