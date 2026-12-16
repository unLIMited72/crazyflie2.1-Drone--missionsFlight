import json
import numpy as np
import pytest
from cf_mission1.trial import TrialRuntime
from cf_mission1.telemetry import State
from cf_mission1.geometry import rz
from cf_mission1.sequence import prepare
from .test_gate_sequence import prepared_gate,SOURCE,POLICY
from .test_sequence import BASE,PLANNER
from .fixtures.trial_simulation import run


def test_gate_search_reverses_and_retries_without_false_completion():
    ref,cfg,_=prepared_gate();m=TrialRuntime(ref,cfg).mission
    pos=np.array(m.point['position']);state=State(10.,pos.copy(),pos.copy(),np.zeros(3),rz(np.pi/2),1.1,.1,0)
    error,_=m.gate_guidance.guide(m,state,10.)
    assert m.gate_guidance.phase=='GATE_REACQUIRE'
    assert error@np.asarray(m.target['normal'])<0  # first search leg backs away
    for now in (41.,72.,103.):m.gate_guidance.guide(m,state,now)
    assert m.gate_guidance.search_cycles==3 and not m.failed
    assert not m.gate_guidance.done and not m.gate_guidance.crossed


def test_late_visual_recovery_survives_search_and_phase_timeout(tmp_path):
    ref,cfg,_=prepared_gate();cfg['trial']['phase_timeout_s']=12.
    log=tmp_path/'late_gate.jsonl'
    result=run(log,rendered=True,prepared=(ref,cfg),
               image_filter=lambda im,target,pos,now:np.full_like(im,255) if now<55. else im)
    rows=[json.loads(l) for l in log.read_text().splitlines()]
    assert result['disarmed'] and rows[-1]['mission_success']
    assert max((r.get('tracking') or {}).get('search_cycles',0) for r in rows)>=1
    assert any((r.get('tracking') or {}).get('guidance_phase')=='GATE_REACQUIRE' for r in rows)
    crossing=[r for r in rows if r['phase']=='APPROACH' and (r.get('tracking') or {}).get('guidance_phase')=='GATE_CROSS']
    height=ref.gate['position'][2]+cfg['gate_guidance']['aim_up_m']
    assert crossing and all(abs(r['truth'][2]-height)<.05 for r in crossing)


def test_upward_offset_cannot_exceed_physical_opening(tmp_path):
    policy=json.loads(POLICY.read_text());policy['gate_guidance']['aim_up_m']=.12
    p=tmp_path/'policy.json';p.write_text(json.dumps(policy))
    with pytest.raises(ValueError,match='clear aperture|offset crossing blocked'):
        prepare(SOURCE,BASE/'settings.field.json',p,PLANNER)


def test_json_multiple_markers_and_avoidance_before_gate(tmp_path):
    from .fixtures.trial_simulation import run
    from cf_mission1.reference import Reference
    # Initialise planner imports, then generate a different complete M1 sequence.
    prepared_gate()
    from cf_mission1.planner_adapter import generate
    data=json.loads(SOURCE.read_text())['configuration']
    markers=[]
    for marker_id,position in [(9,[2.,2.6,1.1]),(21,[1.4,3.4,1.1])]:
        marker=dict(id='route_marker_'+str(marker_id),kind='marker',marker_id=marker_id,
                    position=position,normal=[0.,-1.,0.],standoff=.5,code_size=.21,print_size=.21,measured=False)
        data['objects'].append(marker);markers.append(marker)
    data['objects'].append(dict(id='avoid_before_gate',kind='no_fly',position=[1.7,3.45,.8],size=[.25,.25,1.6]))
    data['sequence']=[dict(mission='M1',object=m['id']) for m in markers]+data['sequence']
    source=tmp_path/'whole_m1.json';source.write_text(json.dumps(generate(data)))
    result,cfg,_=prepare(source,BASE/'settings.field.json',POLICY,PLANNER)
    ref=Reference(result,mode='marker_sequence')
    assert any(p['event_type'] in ('TRANSIT','WAYPOINT') for p in ref.points)
    log=tmp_path/'whole_m1.jsonl';flight=run(log,rendered=True,prepared=(ref,cfg))
    assert flight['completed']==[m['id'] for m in markers]+[ref.gate['id']]
    events=[e['phase'] for e in flight['events']]
    assert events.count('MARKER_COMPLETE')==2 and events.index('GATE_COMPLETE')>max(i for i,e in enumerate(events) if e=='MARKER_COMPLETE')
    assert flight['disarmed']
