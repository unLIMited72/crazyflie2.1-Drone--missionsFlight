"""Rotated, translated layouts and variable marker counts use the same controller."""
import copy
import json
import math
import numpy as np
import pytest
from cf_mission1.geometry import rz
from cf_mission1.reference import Reference
from cf_mission1.sequence import prepare
from .test_sequence import export_fixture, BASE, PLANNER
from .fixtures.trial_simulation import run


@pytest.mark.parametrize('count',[1,3,5])
def test_changed_layout_ids_and_count(tmp_path,count):
    source,policy=export_fixture(tmp_path)
    data=json.loads(source.read_text())['configuration']
    first=next(o for o in data['objects'] if o['kind']=='marker')
    data['objects']=[o for o in data['objects'] if o['kind']!='marker']
    ids=[7,11,23,31,42][:count]
    data['sequence']=[]
    for i,marker_id in enumerate(ids):
        marker=copy.deepcopy(first)
        marker.update(id='target_'+str(marker_id),marker_id=marker_id,
                      position=[5.+.15*(i%2),2.+.8*i,1.2+.1*(i%2)],measured=False)
        data['objects'].append(marker)
        data['sequence'].append(dict(mission='M1',object=marker['id']))
    # Rotate both positions and viewing directions; no privileged world axis/ID.
    rotation=rz(.7);offset=np.array([7.,2.,0.])
    for obj in data['objects']:
        obj['position']=(rotation@np.asarray(obj['position'])+offset).tolist()
        if 'normal' in obj:obj['normal']=(rotation@np.asarray(obj['normal'])).tolist()
        obj['yaw']=obj.get('yaw',0.)+.7
    lo,hi=np.asarray(data['bounds'])
    corners=np.array([[x,y,z] for x in [lo[0],hi[0]] for y in [lo[1],hi[1]] for z in [lo[2],hi[2]]])@rotation.T+offset
    data['bounds']=[corners.min(axis=0).tolist(),corners.max(axis=0).tolist()]
    data['limits']['speed']=.35
    from arena_planner.trajectory import generate
    source.write_text(json.dumps(generate(data)))
    policy.write_text(json.dumps(dict(defaults=dict(standoff_m=1.,trigger_radius_m=.1),markers={})))
    result,cfg,_=prepare(source,BASE/'settings.field.json',policy,PLANNER)
    assert cfg['speed']==.35
    log=tmp_path/'flight.jsonl'
    flight=run(log,rendered=True,prepared=(Reference(result,mode='marker_sequence'),cfg))
    assert flight['completed']==['target_'+str(i) for i in ids] and flight['disarmed']
    events=[e for e in flight['events'] if e['phase']=='MARKER_COMPLETE']
    assert [e['marker_id'] for e in events]==ids
    assert all(e['completion']=='visual_proximity_trigger' for e in events)
