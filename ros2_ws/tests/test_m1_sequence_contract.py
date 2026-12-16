from types import SimpleNamespace
import numpy as np
import pytest
from cf_mission1.m1_sequence import M1Sequence
from cf_mission1.m1_runtime import M1Runtime
from cf_mission1.m1_guidance import M1Guidance
from cf_mission1.trial import TrialRuntime,MarkerApproach


def fixture(count):
    objects={f'm{i}':{'marker_id':i*7+3} for i in range(count)}
    objects['gate']={}
    points=[{'event_type':'START','object_id':'start'}]
    for i in range(count):
        points.extend([{'event_type':'TRANSIT','object_id':f'm{i}'},
                       {'event_type':'OBSERVE_MARKER','object_id':f'm{i}'}])
    points.extend([{'event_type':'APPROACH','object_id':'gate'},
                   {'event_type':'CROSS_GATE','object_id':'gate'},
                   {'event_type':'EXIT','object_id':'gate'}])
    state=SimpleNamespace(epoch=2,position=np.array([2.,6.,1.1]),odom=np.array([0.,5.,.1]))
    return M1Sequence(SimpleNamespace(points=points,objects=objects)),state


@pytest.mark.parametrize('count',[0,1,3,7])
def test_json_marker_count_and_ids_then_single_gate(count):
    seq,state=fixture(count)
    for i in range(count):
        assert seq.record(f'm{i}',{'qualified':True},10.+i,state) is None
    assert not seq.complete
    result=seq.record('gate',{'gate_complete':True,'plane_crossed':True},30.,state)
    assert result['tasks_complete'] and not result['handoff_ready']
    assert [t['marker_id'] for t in result['completed_tasks'][:-1]]==[i*7+3 for i in range(count)]
    assert seq.status('LAND','','')['flight_success'] is False
    assert seq.status('FAULT','','landing_negative_height_error')['tasks_complete']
    assert not seq.status('FAULT','','landing_negative_height_error')['flight_success']
    assert seq.status('DONE','','')['flight_success']
    with pytest.raises(ValueError):seq.record('gate',{'gate_complete':True,'plane_crossed':True},31.,state)


def test_order_and_evidence_cannot_be_skipped():
    seq,state=fixture(2)
    for task,evidence in [('gate',{'gate_complete':True,'plane_crossed':True}),('m1',{'qualified':True}),('m0',{'qualified':False})]:
        with pytest.raises(ValueError):seq.record(task,evidence,10.,state)
    assert seq.cursor==0


def test_legacy_imports_are_aliases_not_duplicate_controllers():
    assert TrialRuntime is M1Runtime and MarkerApproach is M1Guidance
