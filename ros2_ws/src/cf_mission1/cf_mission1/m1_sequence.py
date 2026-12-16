"""Mission-level task order and result, independent of flight/sensor controllers."""
import copy
import math


class M1Sequence:
    def __init__(self,reference):
        self.tasks=[dict(object_id=p['object_id'],kind='marker' if p['event_type']=='OBSERVE_MARKER' else 'gate',
                         marker_id=reference.objects[p['object_id']].get('marker_id'))
                    for p in reference.points if p['event_type'] in ('OBSERVE_MARKER','CROSS_GATE')]
        self.cursor=0;self.result=None
        self.frame_id=getattr(reference,'config',{}).get('frame_id')

    @property
    def complete(self):
        return bool(self.tasks) and self.cursor==len(self.tasks)

    def record(self,object_id,tracking,now,state):
        if self.complete or self.tasks[self.cursor]['object_id']!=object_id:
            raise ValueError('out-of-order M1 task completion')
        task=self.tasks[self.cursor]
        evidence=(tracking.get('qualified') is True if task['kind']=='marker' else
                  tracking.get('gate_complete') is True and tracking.get('plane_crossed') is True)
        if not evidence:raise ValueError('M1 completion requires visual/stop evidence')
        self.cursor+=1
        if self.complete:
            self.result=dict(schema_version=1,mission_id='M1',tasks_complete=True,
                completed_tasks=copy.deepcopy(self.tasks),completed_at=now,
                state_epoch=state.epoch,frame_id=self.frame_id,time_basis='host_monotonic_seconds',
                arena_position=state.position.tolist(),host_odom=state.odom.tolist(),
                yaw_rad=None if not hasattr(state,'R_arena_body') else math.atan2(state.R_arena_body[1,0],state.R_arena_body[0,0]),
                velocity_arena_mps=None if not hasattr(state,'velocity') else state.velocity.tolist(),
                height_onboard_m=getattr(state,'ekf_z',None),flow_valid=bool(getattr(state,'flow_valid',False)),
                sigma_heuristic_m=getattr(state,'sigma',None),
                position_evidence='estimated_not_independent_ground_truth',
                next_mission='M2' if task['kind']=='gate' else None,
                disposition='land',handoff_ready=False)
        return self.result

    def status(self,flight_phase,abort_reason,fault):
        return dict(schema_version=1,mission_id='M1',task_count=len(self.tasks),completed_count=self.cursor,
                    active_task=None if self.complete else self.tasks[self.cursor],tasks_complete=self.complete,
                    flight_phase=flight_phase,flight_success=flight_phase=='DONE' and self.complete and not abort_reason and not fault,
                    abort_reason=abort_reason,fault=fault,disposition='land',handoff_ready=False,result=self.result)
